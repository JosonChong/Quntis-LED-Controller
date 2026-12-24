"""Quntis USB bridge: Home Assistant (MQTT) <-> ESP32 over USB serial.

The ESP32 runs arduino/Quntis Serial and replays the remote's packets on
command. This script announces a light (plus a few buttons) to Home Assistant
through MQTT discovery, keeps track of the lamp's assumed state, and turns
HA commands into step commands on the serial port.

Brightness and colour temperature are absolute (the remote's touch bar sets a
level directly), so every change puts the lamp exactly where HA says. Only the
on/off state is a guess: the lamp never reports back, and the remote, the radar
or the lamp's own button can switch it. Use "Power State Override" to fix it.

Usage:  python quntis_bridge.py [config.ini]
Needs:  pip install paho-mqtt pyserial
"""
import configparser
import json
import logging
import math
import os
import queue
import sys
import threading
import time

import paho.mqtt.client as mqtt
import serial

HERE = os.path.dirname(os.path.abspath(__file__))
log = logging.getLogger("quntis")

# The light entity covers on/off, brightness and colour temperature. The only
# extra control: fix HA's on/off guess (the lamp never reports back).
BUTTONS = {
    "power_override": ("Power State Override", "mdi:swap-horizontal"),
}
REMOVED_BUTTONS = ["calibrate", "toggle", "brighter", "dimmer", "cooler", "warmer"]


class Lamp:
    """Serial link to the ESP32 with reconnects."""

    def __init__(self, port):
        self.port = port
        self.ser = None

    def connected(self):
        return self.ser is not None

    def open(self):
        ser = serial.Serial()
        ser.port = self.port
        ser.baudrate = 115200
        ser.timeout = 0.2
        # Keep DTR/RTS low: toggling them resets the ESP32-C3.
        ser.dtr = False
        ser.rts = False
        ser.open()
        self.ser = ser
        try:
            ser.reset_input_buffer()
            self._ask("?", 3)
            log.info("Connected to ESP32 on %s", self.port)
        except Exception:
            self.close()
            raise

    def close(self):
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def _ask(self, line, timeout):
        self.ser.write((line + "\n").encode())
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            reply = self.ser.readline().decode(errors="replace").strip()
            if not reply:
                continue
            if reply.startswith("ERR"):
                raise IOError(f"ESP32: {reply}")
            if reply.startswith("OK") or reply.startswith("QUNTIS READY"):
                return reply
        raise IOError(f"No answer to {line!r}")

    def send(self, line):
        """Send one command (o, b<level>, k<level>); waits until the radio is done."""
        log.info("-> %s", line)
        self._ask(line, 3)


class Bridge:
    def __init__(self, cfg):
        self.cfg = cfg
        self.node = cfg.get("mqtt", "node_id", fallback="quntis_usb")
        self.base = self.node
        self.discovery = cfg.get("mqtt", "discovery_prefix", fallback="homeassistant")
        light = cfg["light"]
        self.levels = light.getint("levels", fallback=5)
        self.min_m = light.getint("min_mireds")
        self.max_m = light.getint("max_mireds")
        self.lamp = Lamp(cfg.get("serial", "port"))
        self.state_file = os.path.join(HERE, "state.json")
        self.state = self._load_state()
        self.jobs = queue.Queue()
        self.mqtt_ok = False
        self.online = None

        c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=self.node)
        user = cfg.get("mqtt", "username", fallback="")
        if user:
            c.username_pw_set(user, cfg.get("mqtt", "password", fallback=""))
        c.will_set(f"{self.base}/status", "offline", retain=True)
        c.on_connect = self._on_connect
        c.on_disconnect = self._on_disconnect
        c.on_message = self._on_message
        self.client = c

    # ---- state -----------------------------------------------------------
    def _load_state(self):
        try:
            with open(self.state_file) as f:
                s = json.load(f)
            st = {"on": bool(s["on"]), "bright": int(s["bright"]), "cool": int(s["cool"])}
            if all(1 <= st[k] <= self.levels for k in ("bright", "cool")):
                return st
        except Exception:
            pass
        # Unknown: assume on, middle level for both (fixed by the first change)
        mid = (self.levels + 1) // 2
        return {"on": True, "bright": mid, "cool": mid}

    def _save_state(self):
        with open(self.state_file, "w") as f:
            json.dump(self.state, f)

    # Levels run 1..levels: brightness 1 = dimmest, colour 1 = warmest.
    def _bright_to_ha(self, level):
        return round(level * 255 / self.levels)

    def _ha_to_bright(self, value):
        return min(self.levels, max(1, math.ceil(int(value) * self.levels / 255)))

    def _cool_to_mireds(self, level):
        return round(self.max_m - (level - 1) * (self.max_m - self.min_m) / (self.levels - 1))

    def _mireds_to_cool(self, mireds):
        m = min(self.max_m, max(self.min_m, int(mireds)))
        return 1 + round((self.max_m - m) * (self.levels - 1) / (self.max_m - self.min_m))

    def _publish_state(self):
        s = self.state
        payload = {
            "state": "ON" if s["on"] else "OFF",
            "brightness": self._bright_to_ha(s["bright"]),
            "color_mode": "color_temp",
            "color_temp": self._cool_to_mireds(s["cool"]),
        }
        self.client.publish(f"{self.base}/light/state", json.dumps(payload), retain=True)
        self._save_state()

    def _set_online(self, online):
        online = online and self.mqtt_ok
        if online != self.online and self.mqtt_ok:
            self.client.publish(f"{self.base}/status", "online" if online else "offline", retain=True)
        self.online = online

    # ---- MQTT ------------------------------------------------------------
    def _device(self):
        return {
            "identifiers": [self.node],
            "name": self.cfg.get("mqtt", "device_name", fallback="Quntis Monitor Light"),
            "manufacturer": "Quntis",
            "model": "Monitor light bar (USB bridge)",
        }

    def _on_connect(self, client, userdata, flags, reason, props):
        if reason.is_failure:
            log.error("MQTT connect failed: %s", reason)
            return
        log.info("MQTT connected")
        self.mqtt_ok = True
        avail = {"availability_topic": f"{self.base}/status"}
        light = {
            "name": None,
            "unique_id": f"{self.node}_light",
            "schema": "json",
            "command_topic": f"{self.base}/light/set",
            "state_topic": f"{self.base}/light/state",
            "brightness": True,
            "supported_color_modes": ["color_temp"],
            "min_mireds": self.min_m,
            "max_mireds": self.max_m,
            "device": self._device(),
            **avail,
        }
        client.publish(f"{self.discovery}/light/{self.node}/light/config", json.dumps(light), retain=True)
        for key, (name, icon) in BUTTONS.items():
            btn = {
                "name": name,
                "unique_id": f"{self.node}_{key}",
                "command_topic": f"{self.base}/button/{key}",
                "icon": icon,
                "device": self._device(),
                **avail,
            }
            client.publish(f"{self.discovery}/button/{self.node}/{key}/config", json.dumps(btn), retain=True)
        # Removed buttons
        for key in REMOVED_BUTTONS:
            client.publish(f"{self.discovery}/button/{self.node}/{key}/config", "", retain=True)
        client.subscribe(f"{self.base}/light/set")
        client.subscribe(f"{self.base}/button/+")
        self.online = None
        self._set_online(self.lamp.connected())
        self._publish_state()

    def _on_disconnect(self, client, userdata, flags, reason, props):
        log.warning("MQTT disconnected: %s", reason)
        self.mqtt_ok = False

    def _on_message(self, client, userdata, msg):
        topic = msg.topic
        if topic.endswith("/light/set"):
            try:
                self.jobs.put(("light", json.loads(msg.payload)))
            except ValueError:
                log.warning("Bad light command: %r", msg.payload)
        elif "/button/" in topic:
            self.jobs.put(("button", topic.rsplit("/", 1)[1]))

    # ---- commands --------------------------------------------------------
    def _set_bright(self, level):
        self.lamp.send(f"b{level}")
        self.state["bright"] = level

    def _set_cool(self, level):
        self.lamp.send(f"k{level}")
        self.state["cool"] = level

    def _do_light(self, cmd):
        s = self.state
        want_on = cmd.get("state", "ON") == "ON"
        if want_on != s["on"]:
            self.lamp.send("o")
            s["on"] = want_on
        if not s["on"]:
            return
        # Absolute, so always send what HA asked for (also fixes any drift)
        if "brightness" in cmd:
            self._set_bright(self._ha_to_bright(cmd["brightness"]))
        if "color_temp" in cmd:
            self._set_cool(self._mireds_to_cool(cmd["color_temp"]))

    def _do_button(self, key):
        s = self.state
        clamp = lambda v: min(self.levels, max(1, v))
        if key == "toggle":
            self.lamp.send("o")
            s["on"] = not s["on"]
        elif key == "power_override":
            s["on"] = not s["on"]  # fix HA's idea of the state, send nothing
        elif key == "brighter":
            self._set_bright(clamp(s["bright"] + 1))
        elif key == "dimmer":
            self._set_bright(clamp(s["bright"] - 1))
        elif key == "cooler":
            self._set_cool(clamp(s["cool"] + 1))
        elif key == "warmer":
            self._set_cool(clamp(s["cool"] - 1))

    def _worker(self):
        while True:
            kind, arg = self.jobs.get()
            # Merge queued light commands: only the newest target matters.
            if kind == "light":
                while True:
                    try:
                        nxt = self.jobs.queue[0]
                    except IndexError:
                        break
                    if nxt[0] != "light":
                        break
                    arg = {**arg, **self.jobs.get()[1]}
            if not self.lamp.connected():
                log.warning("ESP32 not connected, dropping %s %s", kind, arg)
                continue
            # One retry after reconnecting: the first write after the port opens
            # sometimes fails on Windows. State is updated after every send, so
            # the retry only sends what is still missing.
            for attempt in (1, 2):
                try:
                    if kind == "light":
                        self._do_light(arg)
                    else:
                        self._do_button(arg)
                    break
                except (IOError, serial.SerialException) as e:
                    log.error("Serial error: %s", e)
                    self.lamp.close()
                    if attempt == 2:
                        self._set_online(False)
                        break
                    try:
                        time.sleep(1)
                        self.lamp.open()
                    except Exception as e2:
                        log.error("Reconnect failed: %s", e2)
                        self._set_online(False)
                        break
            self._publish_state()

    def _serial_watchdog(self):
        while True:
            if not self.lamp.connected():
                try:
                    self.lamp.open()
                    self._set_online(True)
                except Exception as e:
                    log.debug("Serial open failed: %s", e)
                    self._set_online(False)
            time.sleep(3)

    def run(self):
        threading.Thread(target=self._serial_watchdog, daemon=True).start()
        threading.Thread(target=self._worker, daemon=True).start()
        host = self.cfg.get("mqtt", "host")
        port = self.cfg.getint("mqtt", "port", fallback=1883)
        self.client.connect_async(host, port)
        self.client.loop_forever(retry_first_connection=True)


def main():
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "config.ini")
    cfg = configparser.ConfigParser()
    if not cfg.read(path, encoding="utf-8"):
        sys.exit(f"Config not found: {path} (copy config.example.ini to config.ini)")
    Bridge(cfg).run()


if __name__ == "__main__":
    main()
