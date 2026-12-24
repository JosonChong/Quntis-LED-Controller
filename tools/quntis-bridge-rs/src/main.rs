#![windows_subsystem = "windows"] // no console window; see the tray icon and log file
//! Quntis USB bridge: Home Assistant (MQTT) <-> ESP32 over USB serial.
//!
//! Rust port of tools/quntis_bridge/quntis_bridge.py, with the same config.ini,
//! MQTT topics and behaviour. The ESP32 runs arduino/Quntis Serial and replays
//! the remote's packets on command.
//!
//! Brightness and colour temperature are absolute (the remote's touch bar sets
//! a level directly), so every change puts the lamp exactly where HA says. Only
//! the on/off state is a guess: the lamp never reports back. "Power State
//! Override" fixes HA's idea of it without sending anything.
//!
//! Usage: quntis-bridge [config.ini]
//! Without an argument it looks for config.ini in the current folder, then next
//! to the exe. state.json and quntis-bridge.log are kept next to config.ini.
//! A tray icon shows the status (green: ready, orange: ESP32 not connected,
//! red: MQTT down) and has Open log / Quit in its menu.

use std::collections::{HashMap, VecDeque};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::fs::File;
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::sync::{Mutex, OnceLock};
use std::time::{Duration, Instant};
use std::{fs, thread};

use rumqttc::{Client, Event, LastWill, MqttOptions, Packet, QoS};
use serde_json::{json, Value};

mod tray;

static LOG_FILE: OnceLock<Mutex<File>> = OnceLock::new();

fn log_line(level: &str, msg: String) {
    let line = format!("{} {} {}\n", chrono::Local::now().format("%Y-%m-%d %H:%M:%S%.3f"), level, msg);
    print!("{line}");
    if let Some(f) = LOG_FILE.get() {
        if let Ok(mut f) = f.lock() {
            let _ = f.write_all(line.as_bytes());
        }
    }
}

macro_rules! log {
    ($lvl:expr, $($arg:tt)*) => { log_line($lvl, format!($($arg)*)) };
}

/// What the tray icon shows. Written by the bridge thread, read by the tray.
#[derive(Clone, Default, PartialEq)]
pub struct Status {
    pub mqtt: bool,
    pub esp: bool,
    pub last: String,
}
pub static STATUS: Mutex<Status> = Mutex::new(Status { mqtt: false, esp: false, last: String::new() });

// The light entity covers on/off, brightness and colour temperature. The only
// extra control: fix HA's on/off guess (the lamp never reports back).
const BUTTONS: &[(&str, &str, &str)] = &[("power_override", "Power State Override", "mdi:swap-horizontal")];
const REMOVED_BUTTONS: &[&str] = &["calibrate", "toggle", "brighter", "dimmer", "cooler", "warmer"];

// ---- config ----------------------------------------------------------------

type Ini = HashMap<String, HashMap<String, String>>;

/// Minimal INI reader matching Python's configparser for this file:
/// [sections], key = value (or key: value), ; and # comment lines.
fn parse_ini(text: &str) -> Ini {
    let mut out = Ini::new();
    let mut section = String::new();
    for raw in text.lines() {
        let line = raw.trim();
        if line.is_empty() || line.starts_with(';') || line.starts_with('#') {
            continue;
        }
        if line.starts_with('[') && line.ends_with(']') {
            section = line[1..line.len() - 1].trim().to_string();
            continue;
        }
        if let Some(i) = line.find(|c| c == '=' || c == ':') {
            let (k, v) = (line[..i].trim(), line[i + 1..].trim());
            out.entry(section.clone()).or_default().insert(k.to_lowercase(), v.to_string());
        }
    }
    out
}

struct Config {
    host: String,
    port: u16,
    username: String,
    password: String,
    node: String,
    discovery: String,
    device_name: String,
    serial_port: String,
    levels: i64,
    min_m: i64,
    max_m: i64,
}

impl Config {
    fn load(path: &Path) -> Result<Config, String> {
        let text = fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        let ini = parse_ini(text.trim_start_matches('\u{feff}'));
        let get = |sec: &str, key: &str| ini.get(sec).and_then(|s| s.get(key)).cloned();
        let need = |sec: &str, key: &str| get(sec, key).ok_or(format!("config: [{sec}] {key} is missing"));
        let num = |sec: &str, key: &str, default: i64| -> Result<i64, String> {
            match get(sec, key) {
                Some(v) => v.parse().map_err(|_| format!("config: [{sec}] {key} is not a number")),
                None => Ok(default),
            }
        };
        let cfg = Config {
            host: need("mqtt", "host")?,
            port: num("mqtt", "port", 1883)? as u16,
            username: get("mqtt", "username").unwrap_or_default(),
            password: get("mqtt", "password").unwrap_or_default(),
            node: get("mqtt", "node_id").unwrap_or("quntis_usb".into()),
            discovery: get("mqtt", "discovery_prefix").unwrap_or("homeassistant".into()),
            device_name: get("mqtt", "device_name").unwrap_or("Quntis Monitor Light".into()),
            serial_port: need("serial", "port")?,
            levels: num("light", "levels", 5)?,
            min_m: num("light", "min_mireds", 153)?,
            max_m: num("light", "max_mireds", 333)?,
        };
        if cfg.levels < 2 || cfg.max_m <= cfg.min_m {
            return Err("config: need levels >= 2 and max_mireds > min_mireds".into());
        }
        Ok(cfg)
    }
}

// ---- serial link to the ESP32 ------------------------------------------------

struct Lamp {
    port_name: String,
    port: Option<Box<dyn serialport::SerialPort>>,
}

impl Lamp {
    fn connected(&self) -> bool {
        self.port.is_some()
    }

    fn open(&mut self) -> Result<(), String> {
        let mut p = serialport::new(&self.port_name, 115200)
            .timeout(Duration::from_millis(200))
            .open()
            .map_err(|e| e.to_string())?;
        // Keep DTR/RTS low: toggling them resets the ESP32-C3.
        let _ = p.write_data_terminal_ready(false);
        let _ = p.write_request_to_send(false);
        let _ = p.clear(serialport::ClearBuffer::Input);
        self.port = Some(p);
        // If opening the port did reset the board, it answers once it has booted.
        let mut last = String::new();
        for _ in 0..3 {
            match self.ask("?", Duration::from_secs(2)) {
                Ok(_) => {
                    log!("INFO", "Connected to ESP32 on {}", self.port_name);
                    return Ok(());
                }
                Err(e) => last = e,
            }
        }
        self.close();
        Err(last)
    }

    fn close(&mut self) {
        self.port = None;
    }

    fn ask(&mut self, line: &str, timeout: Duration) -> Result<String, String> {
        let p = self.port.as_mut().ok_or("not connected")?;
        p.write_all(format!("{line}\n").as_bytes()).map_err(|e| e.to_string())?;
        let deadline = Instant::now() + timeout;
        let mut buf = Vec::new();
        let mut chunk = [0u8; 64];
        while Instant::now() < deadline {
            match p.read(&mut chunk) {
                Ok(n) => {
                    buf.extend_from_slice(&chunk[..n]);
                    while let Some(pos) = buf.iter().position(|&b| b == b'\n') {
                        let raw: Vec<u8> = buf.drain(..=pos).collect();
                        let reply = String::from_utf8_lossy(&raw).trim().to_string();
                        if reply.starts_with("ERR") {
                            return Err(format!("ESP32: {reply}"));
                        }
                        if reply.starts_with("OK") || reply.starts_with("QUNTIS READY") {
                            return Ok(reply);
                        }
                    }
                }
                Err(e) if e.kind() == std::io::ErrorKind::TimedOut => {}
                Err(e) => return Err(e.to_string()),
            }
        }
        Err(format!("No answer to {line:?}"))
    }

    /// Send one command (o, b<level>, k<level>); waits until the radio is done.
    fn send(&mut self, line: &str) -> Result<(), String> {
        log!("INFO", "-> {line}");
        if let Ok(mut st) = STATUS.lock() {
            st.last = format!("{} {line}", chrono::Local::now().format("%H:%M:%S"));
        }
        self.ask(line, Duration::from_secs(3)).map(|_| ())
    }
}

// ---- bridge ------------------------------------------------------------------

enum Job {
    Light(Value),
    Button(String),
    /// Dial steps: brightness (+ = brighter) or colour (+ = warmer).
    Step { color: bool, n: i64 },
    MqttUp,
    MqttDown,
    Shutdown,
}

#[derive(Clone, Copy)]
struct State {
    on: bool,
    bright: i64, // 1 = dimmest
    cool: i64,   // 1 = warmest
}

struct Bridge {
    cfg: Config,
    client: Client,
    lamp: Lamp,
    state: State,
    state_path: PathBuf,
    mqtt_ok: bool,
    online: Option<bool>,
}

impl Bridge {
    fn base(&self) -> &str {
        &self.cfg.node
    }

    fn load_state(path: &Path, levels: i64) -> State {
        let mid = (levels + 1) / 2;
        let fallback = State { on: true, bright: mid, cool: mid };
        let Ok(text) = fs::read_to_string(path) else { return fallback };
        let Ok(v) = serde_json::from_str::<Value>(&text) else { return fallback };
        let lvl = |k: &str| v[k].as_i64().filter(|l| (1..=levels).contains(l));
        match (v["on"].as_bool(), lvl("bright"), lvl("cool")) {
            (Some(on), Some(bright), Some(cool)) => State { on, bright, cool },
            _ => fallback,
        }
    }

    fn save_state(&self) {
        let s = self.state;
        let text = json!({"on": s.on, "bright": s.bright, "cool": s.cool}).to_string();
        if let Err(e) = fs::write(&self.state_path, text) {
            log!("WARNING", "Could not save {}: {e}", self.state_path.display());
        }
    }

    // Levels run 1..levels: brightness 1 = dimmest, colour 1 = warmest.
    fn bright_to_ha(&self, level: i64) -> i64 {
        (level as f64 * 255.0 / self.cfg.levels as f64).round() as i64
    }
    fn ha_to_bright(&self, value: f64) -> i64 {
        ((value * self.cfg.levels as f64 / 255.0).ceil() as i64).clamp(1, self.cfg.levels)
    }
    fn cool_to_mireds(&self, level: i64) -> i64 {
        let (min, max, n) = (self.cfg.min_m as f64, self.cfg.max_m as f64, self.cfg.levels as f64);
        (max - (level - 1) as f64 * (max - min) / (n - 1.0)).round() as i64
    }
    fn mireds_to_cool(&self, mireds: f64) -> i64 {
        let (min, max, n) = (self.cfg.min_m as f64, self.cfg.max_m as f64, self.cfg.levels as f64);
        let m = mireds.clamp(min, max);
        1 + ((max - m) * (n - 1.0) / (max - min)).round() as i64
    }

    fn publish(&self, topic: String, payload: String) {
        if let Err(e) = self.client.publish(topic, QoS::AtLeastOnce, true, payload) {
            log!("WARNING", "MQTT publish failed: {e}");
        }
    }

    fn publish_state(&self) {
        let s = self.state;
        let payload = json!({
            "state": if s.on { "ON" } else { "OFF" },
            "brightness": self.bright_to_ha(s.bright),
            "color_mode": "color_temp",
            "color_temp": self.cool_to_mireds(s.cool),
        });
        self.publish(format!("{}/light/state", self.base()), payload.to_string());
        self.save_state();
    }

    fn set_online(&mut self, online: bool) {
        let online = online && self.mqtt_ok;
        if self.online != Some(online) && self.mqtt_ok {
            let msg = if online { "online" } else { "offline" };
            self.publish(format!("{}/status", self.base()), msg.into());
        }
        self.online = Some(online);
    }

    fn device(&self) -> Value {
        json!({
            "identifiers": [self.cfg.node],
            "name": self.cfg.device_name,
            "manufacturer": "Quntis",
            "model": "Monitor light bar (USB bridge)",
        })
    }

    fn announce(&mut self) {
        let (base, disc, node) = (self.base().to_string(), self.cfg.discovery.clone(), self.cfg.node.clone());
        let light = json!({
            "name": null,
            "unique_id": format!("{node}_light"),
            "schema": "json",
            "command_topic": format!("{base}/light/set"),
            "state_topic": format!("{base}/light/state"),
            "brightness": true,
            "supported_color_modes": ["color_temp"],
            "min_mireds": self.cfg.min_m,
            "max_mireds": self.cfg.max_m,
            "device": self.device(),
            "availability_topic": format!("{base}/status"),
        });
        self.publish(format!("{disc}/light/{node}/light/config"), light.to_string());
        for (key, name, icon) in BUTTONS {
            let btn = json!({
                "name": name,
                "unique_id": format!("{node}_{key}"),
                "command_topic": format!("{base}/button/{key}"),
                "icon": icon,
                "device": self.device(),
                "availability_topic": format!("{base}/status"),
            });
            self.publish(format!("{disc}/button/{node}/{key}/config"), btn.to_string());
        }
        for key in REMOVED_BUTTONS {
            self.publish(format!("{disc}/button/{node}/{key}/config"), String::new());
        }
        for topic in [format!("{base}/light/set"), format!("{base}/button/+")] {
            if let Err(e) = self.client.subscribe(topic, QoS::AtLeastOnce) {
                log!("WARNING", "MQTT subscribe failed: {e}");
            }
        }
        self.online = None;
        let connected = self.lamp.connected();
        self.set_online(connected);
        self.publish_state();
    }

    fn set_bright(&mut self, level: i64) -> Result<(), String> {
        self.lamp.send(&format!("b{level}"))?;
        self.state.bright = level;
        Ok(())
    }

    fn set_cool(&mut self, level: i64) -> Result<(), String> {
        self.lamp.send(&format!("k{level}"))?;
        self.state.cool = level;
        Ok(())
    }

    fn do_light(&mut self, cmd: &Value) -> Result<(), String> {
        let want_on = cmd["state"].as_str().unwrap_or("ON") == "ON";
        if want_on != self.state.on {
            self.lamp.send("o")?;
            self.state.on = want_on;
        }
        if !self.state.on {
            return Ok(());
        }
        // Absolute, so always send what HA asked for (also fixes any drift)
        if let Some(b) = cmd["brightness"].as_f64() {
            self.set_bright(self.ha_to_bright(b))?;
        }
        if let Some(m) = cmd["color_temp"].as_f64() {
            self.set_cool(self.mireds_to_cool(m))?;
        }
        Ok(())
    }

    fn do_button(&mut self, key: &str) -> Result<(), String> {
        let clamp = |v: i64| v.clamp(1, self.cfg.levels);
        let s = self.state;
        match key {
            "toggle" => {
                self.lamp.send("o")?;
                self.state.on = !s.on;
            }
            "power_override" => {
                // fix HA's idea of the state, send nothing
                self.state.on = !s.on;
                log!("INFO", "Override: HA state is now {}", if self.state.on { "on" } else { "off" });
            }
            "brighter" => self.set_bright(clamp(s.bright + 1))?,
            "dimmer" => self.set_bright(clamp(s.bright - 1))?,
            "cooler" => self.set_cool(clamp(s.cool + 1))?,
            "warmer" => self.set_cool(clamp(s.cool - 1))?,
            other => log!("WARNING", "Unknown button {other:?}"),
        }
        Ok(())
    }

    /// Relative change from a dial. Turning brighter, or changing the colour,
    /// switches the lamp on when HA thinks it is off. Nothing here ever switches
    /// it off on purpose: dimming stops at the lowest level.
    fn do_step(&mut self, color: bool, n: i64) -> Result<(), String> {
        let n = n.clamp(-self.cfg.levels, self.cfg.levels);
        if !self.state.on && (color || n > 0) {
            self.lamp.send("o")?;
            self.state.on = true;
        }
        if color {
            self.set_cool((self.state.cool - n).clamp(1, self.cfg.levels))
        } else {
            self.set_bright((self.state.bright + n).clamp(1, self.cfg.levels))
        }
    }

    fn try_open(&mut self) {
        if self.lamp.connected() {
            return;
        }
        let was = self.online;
        match self.lamp.open() {
            Ok(()) => self.set_online(true),
            Err(e) => {
                if was != Some(false) {
                    log!("WARNING", "ESP32 not reachable on {}: {e}", self.lamp.port_name);
                }
                self.set_online(false);
            }
        }
    }

    fn run_job(&mut self, job: &Job) {
        if !self.lamp.connected() {
            log!("WARNING", "ESP32 not connected, dropping command");
            return;
        }
        // One retry after reconnecting: the first write after the port opens
        // sometimes fails on Windows. State is updated after every send, so the
        // retry only sends what is still missing.
        for attempt in 1..=2 {
            let result = match job {
                Job::Light(cmd) => self.do_light(cmd),
                Job::Button(key) => self.do_button(key),
                Job::Step { color, n } => self.do_step(*color, *n),
                _ => Ok(()),
            };
            let Err(e) = result else { break };
            log!("ERROR", "Serial error: {e}");
            self.lamp.close();
            if attempt == 2 {
                self.set_online(false);
                break;
            }
            thread::sleep(Duration::from_secs(1));
            if let Err(e2) = self.lamp.open() {
                log!("ERROR", "Reconnect failed: {e2}");
                self.set_online(false);
                break;
            }
        }
        self.publish_state();
    }

    fn work(mut self, rx: Receiver<Job>) {
        let mut pending: VecDeque<Job> = VecDeque::new();
        loop {
            if pending.is_empty() {
                match rx.recv_timeout(Duration::from_secs(3)) {
                    Ok(job) => pending.push_back(job),
                    Err(RecvTimeoutError::Timeout) => {}
                    Err(RecvTimeoutError::Disconnected) => return,
                }
            }
            pending.extend(rx.try_iter());
            self.try_open();
            let Some(mut job) = pending.pop_front() else { continue };
            // Merge queued light commands: only the newest target matters.
            if let Job::Light(cmd) = &mut job {
                while let Some(Job::Light(next)) = pending.front() {
                    if let (Some(a), Some(b)) = (cmd.as_object_mut(), next.as_object()) {
                        for (k, v) in b {
                            a.insert(k.clone(), v.clone());
                        }
                    }
                    pending.pop_front();
                }
            }
            match job {
                Job::MqttUp => {
                    self.mqtt_ok = true;
                    self.announce();
                }
                Job::MqttDown => self.mqtt_ok = false,
                Job::Shutdown => {
                    if self.mqtt_ok {
                        self.publish(format!("{}/status", self.base()), "offline".into());
                    }
                    log!("INFO", "Quit");
                    thread::sleep(Duration::from_millis(500));
                    std::process::exit(0);
                }
                job => self.run_job(&job),
            }
            if let Ok(mut st) = STATUS.lock() {
                st.mqtt = self.mqtt_ok;
                st.esp = self.lamp.connected();
            }
        }
    }
}

fn find_config() -> PathBuf {
    if let Some(arg) = std::env::args().nth(1) {
        return PathBuf::from(arg);
    }
    let here = PathBuf::from("config.ini");
    if here.exists() {
        return here;
    }
    std::env::current_exe()
        .ok()
        .and_then(|p| p.parent().map(|d| d.join("config.ini")))
        .unwrap_or(here)
}

fn open_log(cfg_path: &Path) -> PathBuf {
    let path = cfg_path.with_file_name("quntis-bridge.log");
    // Start over once the log passes 1 MB
    let big = fs::metadata(&path).map(|m| m.len() > 1_000_000).unwrap_or(false);
    let file = fs::OpenOptions::new().create(true).append(!big).write(true).truncate(big).open(&path);
    if let Ok(f) = file {
        let _ = LOG_FILE.set(Mutex::new(f));
    }
    path
}

fn main() {
    if !tray::single_instance() {
        tray::message_box("Quntis bridge is already running (see the tray icon).");
        return;
    }
    let cfg_path = find_config();
    let log_path = open_log(&cfg_path);
    let cfg = match Config::load(&cfg_path) {
        Ok(c) => c,
        Err(e) => {
            log!("ERROR", "{e}");
            tray::message_box(&format!("Quntis bridge cannot start:\n{e}\n\n(copy config.example.ini to config.ini and fill it in)"));
            std::process::exit(1);
        }
    };
    log!("INFO", "Starting with {}", cfg_path.display());
    let tx = start_bridge(cfg, &cfg_path);
    tray::run(&log_path, tx);
}

fn start_bridge(cfg: Config, cfg_path: &Path) -> Sender<Job> {
    let state_path = cfg_path.with_file_name("state.json");
    let mut opts = MqttOptions::new(cfg.node.clone(), cfg.host.clone(), cfg.port);
    opts.set_keep_alive(Duration::from_secs(30));
    if !cfg.username.is_empty() {
        opts.set_credentials(cfg.username.clone(), cfg.password.clone());
    }
    opts.set_last_will(LastWill::new(format!("{}/status", cfg.node), "offline", QoS::AtLeastOnce, true));
    let (client, connection) = Client::new(opts, 32);

    let base = cfg.node.clone();
    let (tx, rx) = mpsc::channel();
    let bridge = Bridge {
        state: Bridge::load_state(&state_path, cfg.levels),
        lamp: Lamp { port_name: cfg.serial_port.clone(), port: None },
        cfg,
        client,
        state_path,
        mqtt_ok: false,
        online: None,
    };
    thread::spawn(move || bridge.work(rx));

    let tx_mqtt = tx.clone();
    thread::spawn(move || mqtt_loop(connection, tx_mqtt, base));
    tx
}

fn mqtt_loop(mut connection: rumqttc::Connection, tx: Sender<Job>, base: String) {
    let light_topic = format!("{base}/light/set");
    let button_prefix = format!("{base}/button/");
    for event in connection.iter() {
        match event {
            Ok(Event::Incoming(Packet::ConnAck(_))) => {
                log!("INFO", "MQTT connected");
                let _ = tx.send(Job::MqttUp);
            }
            Ok(Event::Incoming(Packet::Publish(p))) => {
                if p.topic == light_topic {
                    match serde_json::from_slice::<Value>(&p.payload) {
                        Ok(cmd) => {
                            let _ = tx.send(Job::Light(cmd));
                        }
                        Err(_) => log!("WARNING", "Bad light command: {:?}", p.payload),
                    }
                } else if let Some(key) = p.topic.strip_prefix(&button_prefix) {
                    let job = match key {
                        "bright_step" | "warm_step" => {
                            let n = std::str::from_utf8(&p.payload).ok().and_then(|t| t.trim().parse::<i64>().ok());
                            let Some(n) = n.filter(|n| *n != 0) else {
                                log!("WARNING", "Bad {key} payload: {:?}", p.payload);
                                continue;
                            };
                            Job::Step { color: key == "warm_step", n }
                        }
                        _ => Job::Button(key.to_string()),
                    };
                    let _ = tx.send(job);
                }
            }
            Ok(_) => {}
            Err(e) => {
                log!("WARNING", "MQTT disconnected: {e}");
                let _ = tx.send(Job::MqttDown);
                thread::sleep(Duration::from_secs(3));
            }
        }
    }
}
