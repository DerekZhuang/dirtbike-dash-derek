mod can;
mod backend;
mod gps;
mod soc;
mod motor;

#[cfg(any(feature = "sim", feature = "fakesim"))]
mod sim;

use std::{
    env,
    thread,
    time::{Duration, Instant},
};

#[cfg(feature = "release")]
use std::sync::{Arc, Mutex};

#[cfg(feature = "release")]
slint::include_modules!();

// human-readable label for backend::Backend.bike_status
#[cfg(any(feature = "release", feature = "debug"))]
fn status_label(s: i32) -> &'static str {
    match s {
        0 => "OFF",
        1 => "Idle",
        2 => "Precharge",
        3 => "Ready",
        4 => "Active",
        5 => "FAULT",
        _ => "???",
    }
}

// Owns the Slint window and pumps the event loop. Every ~33 ms a UI-thread timer
// reads the shared backend snapshot and copies it into the window's `data` /
// `bms-errors` properties. The backend update thread (spawned in `backend::new`)
// keeps running independently; this just samples its latest output.
#[cfg(feature = "release")]
fn run_ui(backend: Arc<Mutex<backend::Backend>>, initial_time: Instant) {
    use slint::{ModelRc, SharedString, Timer, TimerMode, VecModel};

    let ui = MainWindow::new().expect("failed to create window");
    ui.window().set_fullscreen(true);

    // UI -> Rust: the 'q' key / shutdown callback quits the event loop
    ui.on_shutdown(|| {
        let _ = slint::quit_event_loop();
    });

    let ui_weak = ui.as_weak();
    let timer = Timer::default();
    timer.start(
        TimerMode::Repeated,
        Duration::from_millis(33),
        move || {
            let Some(ui) = ui_weak.upgrade() else { return };
            let b = backend.lock().unwrap().clone();

            ui.set_data(DashData {
                speed_mph: b.bike_speed_motor as f32,
                speed_gps: b.bike_speed_gps,
                soc: b.pack_soc as f32,
                pack_voltage: b.pack_voltage as f32,
                pack_current: b.pack_current as f32,
                aux_voltage: b.aux_voltage as f32,
                aux_percent: b.aux_percentage as f32,
                motor_temp: b.motor_temp as f32,
                mc_temp: b.mc_temp as f32,
                bms_temp: b.bms_temp as f32,
                high_cell_temp: b.high_cell_temp as f32,
                low_cell_temp: b.low_cell_temp as f32,
                motor_rpm: b.motor_speed as f32,
                throttle: b.throttle as f32,
                status: status_label(b.bike_status).into(),
                motor_on: b.motor_on,
                mc_fault: b.mc_fault,
                bms_fault: b.bms_fault,
                bms_warning: b.bms_warning,
                bms_error: b.bms_error,
                bms_error_codes: format!("0x{:06X}", b.bms_error_codes).into(),
                gps_pos: format!("{:.5}, {:.5}", b.lat, b.lon).into(),
                altitude_m: b.altitude_m as f32,
                heading: b
                    .heading_deg
                    .map(|h| format!("{h:.1}"))
                    .unwrap_or_else(|| "---".into())
                    .into(),
                gps_fix: b.gps_fix_valid,
                gps_fix_mode: b.gps_fix_mode as i32,
                gps_time_s: b.gps_timestamp_s as f32,
                time_active: initial_time.elapsed().as_secs_f32(),
            });

            let errs: Vec<SharedString> = b
                .bms_error_code_string
                .iter()
                .map(SharedString::from)
                .collect();
            ui.set_bms_errors(ModelRc::new(VecModel::from(errs)));
        },
    );

    ui.run().expect("event loop failed");
    drop(timer);
}

fn main() {
    // starts a system time clock
    let initial_time = Instant::now();

    // if simulating, check vcan. DO NOT pass sim an argument for deployment, this will cause it to break
    let iface = env::args().nth(1).unwrap_or_else(|| {
        if cfg!(feature = "sim") { "vcan0".to_string() }
        else                     { "can0".to_string() }
    });

    // just grabs gps data\
    // gps also was a lot of non-human code, probably why it doesn't work
    let gps = gps::new_gps_state();
    gps::spawn(std::sync::Arc::clone(&gps));

    // can error reader. can is optional so others can test build on windows but it really isn't functional without it.
    {
        let iface_clone = iface.clone();
        thread::spawn(move || {
            if let Err(e) = can::run(&iface_clone) {
                eprintln!("[CAN] Fatal: {e}");
            }
        });
    }

    // makes the sim thread if passed with sim
    #[cfg(any(feature = "sim", feature = "fakesim"))]
    {
        println!("[MAIN] Simulator mode");
        sim::spawn();
    }

    // assigns backend and adds the gps data. I may have done this wrong, this may also be why the gps data doesn't work but given the launch error I dont think so
    let backend = backend::new(gps, initial_time);

    // hands the shared snapshot to the Slint window; blocks on the event loop
    #[cfg(feature = "release")]
    run_ui(std::sync::Arc::clone(&backend), initial_time);


    // terminal readout. rows are collected first, then every one is padded to the
    // same width, so the right-hand border lines up no matter what the value is.
    #[cfg(feature = "debug")]
    loop {
        thread::sleep(Duration::from_secs(1));
        let b: backend::Backend = backend.lock().unwrap().clone();
        print!("{}", render_debug(&b, initial_time.elapsed().as_secs_f64()));
    }
}

// builds one frame of the terminal readout as a single string
#[cfg(feature = "debug")]
fn render_debug(b: &backend::Backend, time_active: f64) -> String {
    const W: usize = 42; // characters between the two ║ borders
    const SEP: &str = ""; // an empty row is drawn as a separator line

    let row = |label: &str, value: String| format!("  {label:<14}:  {value}");
    let num = |v: f64, unit: &str| format!("{v:>8.1} {unit}");
    let flag = |v: bool| format!("{v:>8}");

    let mut rows = vec![
        row("Time active",   num(time_active, "s")),
        row("Motor temp",    num(b.motor_temp, "°C")),
        row("MC temp",       num(b.mc_temp, "°C")),
        row("BMS temp",      num(b.bms_temp, "°C")),
        row("High cell T",   num(b.high_cell_temp, "°C")),
        row("Low  cell T",   num(b.low_cell_temp, "°C")),
        SEP.into(),
        row("Pack SOC",      num(b.pack_soc, "%")),
        row("Pack voltage",  num(b.pack_voltage, "V")),
        row("Pack current",  num(b.pack_current, "A")),
        row("Aux voltage",   num(b.aux_voltage, "V")),
        row("Aux %",         num(b.aux_percentage, "%")),
        SEP.into(),
        row("Motor speed",   num(b.motor_speed, "RPM")),
        row("Speed (motor)", num(b.bike_speed_motor, "mph")),
        row("Speed (GPS)",   num(b.bike_speed_gps as f64, "mph")),
        row("Motor on",      flag(b.motor_on)),
        row("Throttle",      num(b.throttle, "%")),
        SEP.into(),
        row("MC fault",      flag(b.mc_fault)),
        row("BMS fault",     flag(b.bms_fault)),
        row("BMS warning",   flag(b.bms_warning)),
        row("BMS error",     flag(b.bms_error)),
        row("BMS err codes", format!("{:>8}", format!("0x{:06X}", b.bms_error_codes))),
    ];
    // active BMS warnings/errors each get their own line
    rows.extend(b.bms_error_code_string.iter().map(|msg| format!("    ! {msg}")));
    rows.extend([
        SEP.into(),
        row("GPS",           format!("{:.5}, {:.5}", b.lat, b.lon)),
        row("Altitude",      num(b.altitude_m, "m")),
        row("Heading",       match b.heading_deg {
            Some(h) => num(h, "°"),
            None    => format!("{:>8} °", "---"),
        }),
        row("GPS fix",       format!("{:>8} (mode {})", b.gps_fix_valid, b.gps_fix_mode)),
        row("GPS time",      num(b.gps_timestamp_s, "s")),
    ]);

    // clear screen + whole box in one string, so the terminal doesn't flicker
    let bar = "═".repeat(W);
    let title = format!("DIRTBIKE DASH  —  {}", status_label(b.bike_status));
    let mut out = format!("\x1B[2J\x1B[H╔{bar}╗\n║{title:^W$}║\n╠{bar}╣\n");
    for text in rows {
        if text.is_empty() {
            out += &format!("╠{bar}╣\n");
        } else {
            let text: String = text.chars().take(W).collect(); // never overflow the box
            out += &format!("║{text:<W$}║\n");
        }
    }
    out += &format!("╚{bar}╝\n");
    out
}
