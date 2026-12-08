use std::{
    sync::{Arc, Mutex},
    thread,
    time::{Duration, Instant}
};

use crate::can::{self, bms_errors, bms_warnings};
use crate::gps::SharedGpsState;
use crate::soc::{self};
use crate::motor::{self, TorqueModel};


// scaler constants
const MOTOR_TEMPERATURE_SCALE: f64     = 0.1;   // → C
const AUX_VOLTAGE_SCALE: f64           = 0.1;   // → V
const AUX_PERCENT_SCALE: f64           = 1.0;   // → %
const PACK_STATE_OF_CHARGE_SCALE: f64  = 100.0;   // → %
const PACK_VOLTAGE_SCALE: f64          = 0.1;   // → V
const PACK_CURRENT_SCALE: f64          = 0.1;   // → A
const HIGH_CELL_TEMP_SCALE: f64        = 0.1;   // → C
const LOW_CELL_TEMP_SCALE: f64         = 0.1;   // → C
const BMS_TEMPERATURE_SCALE: f64       = 0.1;   // → C
const MOTOR_SPEED_SCALE: f64           = 1.0;   // → RPM
const BIKE_SPEED_SCALE: f64            = 0.00953; // RPM → mph
const MC_TEMPERATURE_SCALE: f64        = 0.1;   // → C
const MAX_PACK_CURRENT: f64            = 1.0/175.0;

// struct to contain all the can data
#[derive(Debug, Default, Clone)]
pub struct Backend {
    pub motor_temp: f64,           // C
    pub aux_voltage: f64,          // V
    pub aux_percentage: f64,       // %
    pub pack_soc: f64,             // %
    pub high_cell_temp: f64,       // C
    pub low_cell_temp: f64,        // C
    pub bms_temp: f64,             // C
    pub mc_temp: f64,              // C
    pub pack_voltage: f64,         // V
    pub motor_on: bool,
    pub bike_status: i32,
    pub pack_current: f64,         // A
    pub motor_speed: f64,          // rpm
    pub bike_speed_motor: f64,     // mph
    pub bike_speed_gps: f32,       // mph
    pub mc_fault: bool,
    pub bms_error_codes: u32,
    pub bms_error: bool,
    pub bms_error_code_string: Vec<String>,
    pub bms_warning: bool,
    pub bms_fault: bool,
    pub lat: f64,
    pub lon: f64,
    pub altitude_m: f64,
    pub heading_deg: Option<f64>,
    pub gps_timestamp_s: f64,
    pub gps_fix_valid: bool,
    pub gps_fix_mode: u8,
    pub throttle: f64,

    // EMRAX 268 MV model estimates (see motor.rs); motor-shaft torque, phase A_rms
    pub motor_current_model: f64,  // A
    pub motor_torque: f64,         // Nm
    pub motor_current_limit: f64,  // A
    pub motor_torque_limit: f64,   // Nm
    pub motor_thermal_used: f64,   // % of the I²t budget
    pub motor_voltage_limited: bool,
}

// check for errors as bool
pub fn get_error_code_strings(codes: u32) -> Vec<String> {
    let mut out = Vec::new();


    macro_rules! check {
        ($mask:expr, $label:expr) => {
            if codes & $mask != 0 {
                out.push($label.to_string());
            }
        };
    }

    // warnings
    check!(bms_warnings::DISCHARGE_LIMIT_ENFORCEMENT,  "Discharge Limit Enforcement");
    check!(bms_warnings::CELL_BALANCING_STUCK_OFF,     "Cell Balancing Stuck Off");
    check!(bms_warnings::WEAK_CELL,                    "Weak Cell");
    check!(bms_warnings::CURRENT_SENSOR,               "Current Sensor");
    check!(bms_warnings::WEAK_PACK,                    "Weak Pack");
    check!(bms_warnings::FAN_MONITOR,                  "Fan Monitor");
    check!(bms_warnings::CHARGER_SAFETY_RELAY,         "Charger Safety Relay");
    check!(bms_warnings::INTERNAL_HEATSINK_THERMISTOR, "Internal Heatsink Thermistor");
    check!(bms_warnings::OPEN_WIRING,                  "Open Wiring");
    check!(bms_warnings::THERMISTOR_FAULT,             "Thermistor Fault");
    check!(bms_warnings::EXTERNAL_COMMUNICATION,       "External Communication");
    check!(bms_warnings::CHARGE_LIMIT_ENFORCEMENT,     "Charge Limit Enforcement");

    // Errors
    check!(bms_errors::INTERNAL_HARDWARE,              "Internal Hardware");
    check!(bms_errors::INTERNAL_SOFTWARE,              "Internal Software");
    check!(bms_errors::HIGHEST_CELL_VOLTAGE_TOO_HIGH,  "Highest Cell Voltage Too High");
    check!(bms_errors::LOWEST_CELL_VOLTAGE_TOO_LOW,    "Lowest Cell Voltage Too Low");
    check!(bms_errors::PACK_TOO_HOT,                   "Pack Too Hot");
    check!(bms_errors::INTERNAL_COMMUNICATION,         "Internal Communication");
    check!(bms_errors::LOW_CELL_VOLTAGE,               "Low Cell Voltage");
    check!(bms_errors::HIGHEST_CELL_VOLTAGE_OVER_5V,   "Highest Cell Voltage Over 5v");
    check!(bms_errors::CELL_ASIC_FAULT,                "Cell ASIC Fault");
    check!(bms_errors::REDUNDANT_POWER_SUPPLY,         "Redundant Power Supply");
    check!(bms_errors::HIGH_VOLTAGE_ISOLATION,         "High Voltage Isolation");
    check!(bms_errors::INPUT_POWER_SUPPLY,             "Input Power Supply");

    out
}

// ── per-bike battery setup ──────────────────────────────────────────────────
// Pick the bike with one feature: `db`, `b6` or `bb`. Add a bike: add a feature in
// Cargo.toml, a line to battery_props.txt, and an entry in bike_profile().
struct BikeProfile {
    name: &'static str,
    props_line: usize,          // which line of battery_props.txt holds its capacity (mAh)
    cells_series: Option<f64>,  // cells in series in the main pack; None = not filled in yet
}

// only one bike per build: two would silently override each other
#[cfg(any(
    all(feature = "db", feature = "b6"),
    all(feature = "db", feature = "bb"),
    all(feature = "b6", feature = "bb"),
))]
compile_error!("enable only one bike feature: `db`, `b6` or `bb`");

fn bike_profile() -> Option<BikeProfile> {
    if cfg!(feature = "db") {
        // TODO: fill in the dirtbike's series cell count
        return Some(BikeProfile { name: "dirtbike (db)", props_line: 0, cells_series: None });
    }
    if cfg!(feature = "b6") {
        return Some(BikeProfile { name: "Bolt 6 (b6)", props_line: 1, cells_series: Some(141.0) });
    }
    if cfg!(feature = "bb") {
        // TODO: fill in the Baby Bolt's series cell count
        return Some(BikeProfile { name: "Baby Bolt (bb)", props_line: 2, cells_series: None });
    }
    None
}

// builds the SOC estimator for the selected bike, or explains why it can't
fn soc_estimator_for_bike(soc_data: &ndarray::Array2<f64>, battery_props: &[f64]) -> Option<soc::SocEstimator> {
    let Some(bike) = bike_profile() else {
        eprintln!("[SOC] No bike selected (build with `db`, `b6` or `bb`). SOC disabled.");
        return None;
    };
    let Some(cells) = bike.cells_series.filter(|&c| c > 0.0) else {
        eprintln!("[SOC] Series cell count for {} is not set in backend.rs bike_profile(). SOC disabled.", bike.name);
        return None;
    };
    let Some(&capacity_mah) = battery_props.get(bike.props_line).filter(|&&c| c > 0.0) else {
        eprintln!(
            "[SOC] battery_props.txt has no valid capacity on line {} for {}. SOC disabled.",
            bike.props_line + 1, bike.name
        );
        return None;
    };
    println!("[SOC] {}: {} cells in series, {} mAh", bike.name, cells, capacity_mah);
    Some(soc::SocEstimator::new(soc_data, capacity_mah, cells))
}

// updates all the variables
pub fn update_vars(shared: Arc<Mutex<Backend>>, gps: SharedGpsState, _initial_time: &Instant) {

    // read the data in the file to start
    let soc_data = soc::read_soctable();
    let battery_props = soc::read_battery_props();

    // SOC state carries across ticks (coulomb counting), so it lives out here.
    // None = SOC disabled (no bike selected or its battery setup is incomplete);
    // the rest of the dash keeps working and SOC reads 0.
    let mut soc_estimator = soc_estimator_for_bike(&soc_data, &battery_props);

    // torque model state carries across ticks (ramp + I²t), so it lives out here
    let mut torque_model = TorqueModel::new(&motor::EMRAX_268_MV);
    let mut last_tick = Instant::now();

    loop {
        // raw can data
        let raw = can::DATA.lock().unwrap().clone();

        // raw gps data
        let g = gps.lock().unwrap().clone();

        // earlier access to certain values for the soc calculations. Otherwise there would be delay
        let voltage = raw.pack_voltage as f64 * PACK_VOLTAGE_SCALE;
        let current = raw.pack_current as f64 * PACK_CURRENT_SCALE;

        // soc: set from voltage once, then coulomb counted (see soc.rs)
        let soc_value = soc_estimator.as_mut().map_or(0.0, |s| s.update(voltage, current));

        // torque model: throttle % (pack current / 175 A) + motor rpm + pack voltage
        let throttle = current * MAX_PACK_CURRENT * 100.0; // % of 175 A
        let motor_rpm = raw.motor_speed as f64 * MOTOR_SPEED_SCALE;
        let now = Instant::now();
        let dt = now.duration_since(last_tick).as_secs_f64();
        last_tick = now;
        let torque = torque_model.step(throttle, motor_rpm, voltage, dt);

        // builds backend
        let next = Backend {

            // Temperatures
            motor_temp:     raw.motor_temperature as f64 * MOTOR_TEMPERATURE_SCALE,
            mc_temp:        raw.mc_temperature    as f64 * MC_TEMPERATURE_SCALE,
            bms_temp:       raw.bms_temperature   as f64 * BMS_TEMPERATURE_SCALE,
            high_cell_temp: raw.high_cell_temp    as f64 * HIGH_CELL_TEMP_SCALE,
            low_cell_temp:  raw.low_cell_temp     as f64 * LOW_CELL_TEMP_SCALE,

            // Aux battery
            aux_voltage:    raw.aux_voltage as f64 * AUX_VOLTAGE_SCALE,
            aux_percentage: raw.aux_percent        * AUX_PERCENT_SCALE,

            // Main pack
            pack_soc:       soc_value * PACK_STATE_OF_CHARGE_SCALE,
            pack_voltage:   voltage,
            pack_current:   current,

            // motor speed / bike speed from motor
            motor_speed:      motor_rpm,
            bike_speed_motor: raw.motor_speed as f64 * BIKE_SPEED_SCALE,

            // status
            motor_on:    raw.motor_on,
            bike_status: raw.bike_status,

            // faults
            bms_fault:             raw.bms_fault != 0,
            mc_fault:              raw.mc_fault,
            bms_error:             raw.bms_error,
            bms_warning:           raw.bms_warning,
            bms_error_codes:       raw.bms_error_codes,
            bms_error_code_string: get_error_code_strings(raw.bms_error_codes),

            // gps data
            lat:             g.lat,
            lon:             g.lon,
            altitude_m:      g.altitude_m,
            bike_speed_gps:  g.speed_mph,
            heading_deg:     g.heading_deg,
            gps_timestamp_s: g.timestamp_s,
            gps_fix_valid:   g.fix_valid,
            gps_fix_mode:    g.fix_mode,

            // dedicated rider readout vars
            throttle,

            // torque model
            motor_current_model:   torque.current_a,
            motor_torque:          torque.torque_nm,
            motor_current_limit:   torque.current_limit_a,
            motor_torque_limit:    torque.torque_limit_nm,
            motor_thermal_used:    torque.thermal_used_pct,
            motor_voltage_limited: torque.voltage_limited,
        };

        *shared.lock().unwrap() = next;

        thread::sleep(Duration::from_millis(1));

        if 1==0 {
        if let Some(s) = &soc_estimator { soc::write_soc_table(&s.table_v, &s.table_c); } // writes the soc table on shutdown. Or, it will I just c=havent figured out implementation.
        }
    }
}

// builds a mutex for the gps data
pub fn new(gps: SharedGpsState, initial_time: Instant) -> Arc<Mutex<Backend>> {
    let shared: Arc<Mutex<Backend>> = Arc::new(Mutex::new(Backend::default()));
    let shared_clone = Arc::clone(&shared);

    thread::spawn(move || update_vars(shared_clone, gps, &initial_time));

    shared
}