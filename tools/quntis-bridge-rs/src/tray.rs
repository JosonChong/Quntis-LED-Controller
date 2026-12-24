//! Tray icon (Windows): shows the bridge status and offers Open log / Quit.

use std::path::Path;
use std::sync::mpsc::Sender;

use tray_icon::menu::{Menu, MenuEvent, MenuItem, PredefinedMenuItem};
use tray_icon::{Icon, TrayIconBuilder};
use windows_sys::Win32::Foundation::{GetLastError, ERROR_ALREADY_EXISTS};
use windows_sys::Win32::System::Threading::CreateMutexW;
use windows_sys::Win32::UI::Shell::ShellExecuteW;
use windows_sys::Win32::UI::WindowsAndMessaging::{
    DispatchMessageW, MessageBoxW, MsgWaitForMultipleObjects, PeekMessageW, TranslateMessage, MB_ICONINFORMATION,
    MB_OK, MSG, PM_REMOVE, QS_ALLINPUT, SW_SHOWNORMAL, WM_QUIT,
};

use crate::{Job, Status, STATUS};

fn wide(s: &str) -> Vec<u16> {
    s.encode_utf16().chain(std::iter::once(0)).collect()
}

/// False if another copy is already running (two copies would fight over COM3).
pub fn single_instance() -> bool {
    let name = wide("Local\\QuntisBridge");
    unsafe {
        let handle = CreateMutexW(std::ptr::null(), 1, name.as_ptr());
        // The handle stays open (on purpose) until the process exits.
        !handle.is_null() && GetLastError() != ERROR_ALREADY_EXISTS
    }
}

pub fn message_box(text: &str) {
    let (text, title) = (wide(text), wide("Quntis bridge"));
    unsafe {
        MessageBoxW(std::ptr::null_mut(), text.as_ptr(), title.as_ptr(), MB_OK | MB_ICONINFORMATION);
    }
}

fn open_file(path: &Path) {
    let (verb, file) = (wide("open"), wide(&path.to_string_lossy()));
    unsafe {
        ShellExecuteW(std::ptr::null_mut(), verb.as_ptr(), file.as_ptr(), std::ptr::null(), std::ptr::null(), SW_SHOWNORMAL);
    }
}

/// Round status light with a small white "light bar" in the middle.
fn make_icon(rgb: (u8, u8, u8)) -> Icon {
    const N: usize = 32;
    let mut px = vec![0u8; N * N * 4];
    let c = (N as f32 - 1.0) / 2.0;
    for y in 0..N {
        for x in 0..N {
            let (dx, dy) = (x as f32 - c, y as f32 - c);
            let d = (dx * dx + dy * dy).sqrt();
            let i = (y * N + x) * 4;
            let color = if (9..=22).contains(&x) && (13..=18).contains(&y) {
                Some((255, 255, 255))
            } else if d <= 15.0 {
                Some(if d > 13.5 { (40, 40, 40) } else { rgb })
            } else {
                None
            };
            if let Some((r, g, b)) = color {
                px[i..i + 4].copy_from_slice(&[r, g, b, 255]);
            }
        }
    }
    Icon::from_rgba(px, N as u32, N as u32).expect("icon")
}

fn describe(st: &Status) -> (&'static str, (u8, u8, u8)) {
    if !st.mqtt {
        ("MQTT disconnected (Home Assistant cannot reach the lamp)", (220, 50, 47))
    } else if !st.esp {
        ("ESP32 not connected (check the USB cable)", (245, 150, 30))
    } else {
        ("Ready", (40, 180, 70))
    }
}

pub fn run(log_path: &Path, tx: Sender<Job>) {
    let status_item = MenuItem::new("Starting...", false, None);
    let last_item = MenuItem::new("Last command: none", false, None);
    let open_log = MenuItem::new("Open log", true, None);
    let quit = MenuItem::new("Quit", true, None);
    let menu = Menu::new();
    let _ = menu.append_items(&[&status_item, &last_item, &PredefinedMenuItem::separator(), &open_log, &quit]);

    let icons = [make_icon((220, 50, 47)), make_icon((245, 150, 30)), make_icon((40, 180, 70))];
    let tray = match TrayIconBuilder::new()
        .with_menu(Box::new(menu))
        .with_tooltip("Quntis bridge: starting")
        .with_icon(icons[0].clone())
        .build()
    {
        Ok(t) => t,
        Err(e) => {
            message_box(&format!("Could not create the tray icon: {e}"));
            return;
        }
    };

    let mut shown: Option<Status> = None;
    let mut msg: MSG = unsafe { std::mem::zeroed() };
    loop {
        unsafe {
            while PeekMessageW(&mut msg, std::ptr::null_mut(), 0, 0, PM_REMOVE) != 0 {
                if msg.message == WM_QUIT {
                    return;
                }
                TranslateMessage(&msg);
                DispatchMessageW(&msg);
            }
        }
        while let Ok(event) = MenuEvent::receiver().try_recv() {
            if event.id == open_log.id() {
                open_file(log_path);
            } else if event.id == quit.id() {
                let _ = tx.send(Job::Shutdown); // publishes "offline", then exits
            }
        }
        let st = STATUS.lock().map(|s| s.clone()).unwrap_or_default();
        if shown.as_ref() != Some(&st) {
            let (text, _) = describe(&st);
            let idx = if !st.mqtt { 0 } else if !st.esp { 1 } else { 2 };
            let _ = tray.set_icon(Some(icons[idx].clone()));
            let last = if st.last.is_empty() { "none".to_string() } else { st.last.clone() };
            let _ = tray.set_tooltip(Some(format!("Quntis bridge: {text}\nLast command: {last}")));
            status_item.set_text(text);
            last_item.set_text(format!("Last command: {last}"));
            shown = Some(st);
        }
        unsafe {
            MsgWaitForMultipleObjects(0, std::ptr::null(), 0, 250, QS_ALLINPUT);
        }
    }
}
