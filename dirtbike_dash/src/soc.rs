use fs2::FileExt;
use ndarray::{Array2};
use polyfit_rs::polyfit_rs::polyfit;
use round::{round_up};

use std::{
    fs::{File, OpenOptions},
    io::{BufWriter, Write, Read},
    path::PathBuf,
    time::{Instant}
};

const POLY_DEGREE: usize = 3;

// a per-cell voltage outside this range means the reading isn't real yet
// (e.g. 0 V before the first CAN frame arrives), so SOC isn't initialised from it
const MIN_VALID_CELL_V: f64 = 2.0;
const MAX_VALID_CELL_V: f64 = 4.5;

// the SOC table is only updated when the pack is nearly at rest, because
// voltage under load sags below the true open-circuit voltage
const LEARN_MAX_CURRENT_A: f64 = 5.0;
// how close (as a fraction of capacity) SOC must be to a table point to record it
const LEARN_TOLERANCE: f64 = 0.005;

// mAh → A·s:  1 mAh = 3.6 A·s
const AS_PER_MAH: f64 = 3.6;

// creates a polynomial regression model to match the data points. Instead of using a standardized one, this should recalculate itself and generate a new one without need for update, at the cost of starup performance and some storage
// DEFAULT CURVE FALLBACK:
//y=4.1303−((1.8625)(10^(-4))(x))+((6.5547)(10^(−8))(x^2))−((1.9191)(10^(−11))(x^3))
pub fn ocv_curve(soc_data: &Array2<f64>) -> Vec<f64> {
    let voltage_data: Vec<f64> = soc_data.row(0).to_vec();
    let cap_data: Vec<f64> = soc_data.row(1).to_vec();

    let ocv_coeffs = polyfit(&voltage_data, &cap_data, POLY_DEGREE).expect("polyfit failed");

    // round each coefficient to 3 decimals to keep the curve readable / stable
    let ocv_round: Vec<f64> = ocv_coeffs.iter().map(|&n| round_up(n, 3)).collect();
    println!("[SOC] OCV curve coefficients: {ocv_round:?}");

    ocv_round
}

// evaluates the fitted curve: cell voltage → fraction of capacity used (0 = full, 1 = empty).
// coefficients are lowest power first, as polyfit returns them
fn depth_of_discharge(curve: &[f64], cell_v: f64) -> f64 {
    curve.iter().rev().fold(0.0, |acc, &c| acc * cell_v + c)
}

// State of charge tracker. Keeps its state between backend ticks:
//   1. the first time a believable pack voltage arrives, SOC is set from the
//      open-circuit-voltage curve (the pack is at rest right after power-on)
//   2. after that, SOC follows coulomb counting: the current is integrated over
//      time (trapezoidal rule) and subtracted from the remaining capacity
//   3. whenever SOC lands on one of the SOC table's points while the pack is
//      nearly at rest, the measured cell voltage is recorded for that point so
//      the table can be saved and the curve refit next start
pub struct SocEstimator {
    curve: Vec<f64>,
    capacity_mah: f64,
    cells_series: f64,
    soc: Option<f64>,     // fraction 0..1; None until the first valid voltage
    last_time: Instant,
    last_current: f64,    // A, positive = discharging
    pub table_v: Vec<f64>, // SOC table row 0: cell voltages
    pub table_c: Vec<f64>, // SOC table row 1: fraction of capacity used at each voltage
    last_learned: Option<usize>,
}

impl SocEstimator {
    pub fn new(soc_data: &Array2<f64>, capacity_mah: f64, cells_series: f64) -> Self {
        Self {
            curve: ocv_curve(soc_data),
            capacity_mah,
            cells_series,
            soc: None,
            last_time: Instant::now(),
            last_current: 0.0,
            table_v: soc_data.row(0).to_vec(),
            table_c: soc_data.row(1).to_vec(),
            last_learned: None,
        }
    }

    // advance to now; returns SOC as a fraction 0..1 (0.0 until initialised)
    pub fn update(&mut self, pack_voltage: f64, pack_current: f64) -> f64 {
        self.update_at(pack_voltage, pack_current, Instant::now())
    }

    // same as update(), with the time passed in so tests can control it
    fn update_at(&mut self, pack_voltage: f64, pack_current: f64, now: Instant) -> f64 {
        let cell_v = pack_voltage / self.cells_series;
        let dt = now.duration_since(self.last_time).as_secs_f64();
        self.last_time = now;

        match self.soc {
            // not initialised yet: wait for a believable voltage, then use the OCV curve
            None => {
                if (MIN_VALID_CELL_V..=MAX_VALID_CELL_V).contains(&cell_v) {
                    let soc = (1.0 - depth_of_discharge(&self.curve, cell_v)).clamp(0.0, 1.0);
                    println!("[SOC] initialised from voltage: {cell_v:.3} V/cell → {:.1} %", soc * 100.0);
                    self.soc = Some(soc);
                }
            }
            // coulomb counting
            Some(soc) => {
                let avg_current = (pack_current + self.last_current) / 2.0;
                let used = avg_current * dt / (self.capacity_mah * AS_PER_MAH);
                self.soc = Some((soc - used).clamp(0.0, 1.0));
            }
        }
        self.last_current = pack_current;

        if let Some(soc) = self.soc {
            self.learn(soc, cell_v, pack_current);
        }
        self.soc.unwrap_or(0.0)
    }

    // records the resting cell voltage when SOC sits on one of the table's points
    fn learn(&mut self, soc: f64, cell_v: f64, current: f64) {
        if current.abs() > LEARN_MAX_CURRENT_A {
            return;
        }
        let used = 1.0 - soc;
        let nearest = self
            .table_c
            .iter()
            .enumerate()
            .min_by(|a, b| (a.1 - used).abs().total_cmp(&(b.1 - used).abs()));
        if let Some((i, &c)) = nearest {
            if (c - used).abs() <= LEARN_TOLERANCE && self.last_learned != Some(i) {
                self.table_v[i] = cell_v;
                self.last_learned = Some(i);
            }
        }
    }
}

// folder holding soctable.txt / battery_props.txt.
// set DASH_DATA_DIR to override (e.g. `DASH_DATA_DIR=src cargo run ...` for testing)
fn data_path(name: &str) -> PathBuf {
    let dir = match std::env::var("DASH_DATA_DIR") {
        Ok(d) => PathBuf::from(d),
        #[cfg(not(feature = "laptop"))]
        Err(_) => PathBuf::from("/home/bolt/.local/share/dashboard"),
        #[cfg(feature = "laptop")]
        Err(_) => PathBuf::from("/home/aki/.local/share/dashboard"),
    };
    dir.join(name)
}

fn open_data_file(name: &str) -> File {
    let path = data_path(name);
    File::open(&path).unwrap_or_else(|e| {
        panic!("failed to open {} ({e}). Set DASH_DATA_DIR to the folder containing it.", path.display())
    })
}

// reads all the data on the file on startup. used for all initial calculations
pub fn read_soctable() -> Array2<f64> {
    let mut file = open_data_file("soctable.txt");


    // pulls the entire thing to a string
    let mut contents = String::new();
    file.read_to_string(&mut contents).expect("failed to retrieve file contents");

    // splits the string into a single vector
    let content_values: Vec<f64> = contents
        .split_whitespace()
        .map(|c| c.parse().expect("failed to parse"))
        .collect();

    // builds a 2xN array from the data in the string (row 0 = voltages, row 1 = capacities)
    let cols = content_values.len() / 2;
    assert!(cols > 0 && content_values.len() == 2 * cols, "soctable.txt must contain two equal-length rows of numbers");
    let data_array = Array2::from_shape_vec((2, cols), content_values).expect("failed to create array");

    return data_array;
}

// reads all the data on the file on startup. used for all initial calculations
pub fn read_battery_props() -> Vec<f64> {
    let mut file = open_data_file("battery_props.txt");


    let mut contents = String::new();
    file.read_to_string(&mut contents).expect("failed to retrieve file contents");

    // splits the string into a single vector
    let content_values: Vec<f64> = contents
        .split_whitespace()
        .map(|c| c.parse().expect("failed to parse"))
        .collect();

    return content_values;
}

pub fn write_soc_table(voltages: &Vec<f64>, capacities: &Vec<f64>) {
    // same folder it was read from (the old path was missing "share/")
    let file = OpenOptions::new().write(true).create(true).truncate(true).open(data_path("soctable.txt")).expect("failed read");

    let mut writer = BufWriter::new(file);
    writer.get_ref().lock_exclusive().expect("failed to lock");
    for v in voltages.iter() {
        write!(writer, "{} ", v).expect("failed to write");
    }
    writeln!(writer, "").expect("failed to write newline");

    for c in capacities.iter() {
        write!(writer, "{} ", c).expect("failed to write");
    }
    writeln!(writer, "").expect("failed to write newline");
    writer.flush().expect("failed to flush");
    writer.get_ref().unlock().expect("failed to unlock");

}
#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    // the table shipped in src/soctable.txt
    fn table() -> Array2<f64> {
        let v = [4.13030, 4.05116, 3.99041, 3.93364, 3.86646, 3.77448, 3.64332, 3.45856, 3.20583, 2.87072, 2.43885];
        let c = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0];
        Array2::from_shape_vec((2, 11), v.iter().chain(c.iter()).copied().collect()).unwrap()
    }

    const CELLS: f64 = 141.0;
    const CAP_MAH: f64 = 17500.0;

    #[test]
    fn waits_for_valid_voltage() {
        let mut s = SocEstimator::new(&table(), CAP_MAH, CELLS);
        // no CAN data yet: 0 V must not produce a bogus SOC
        assert_eq!(s.update(0.0, 0.0), 0.0);
        assert!(s.soc.is_none());
        // full pack at rest
        let soc = s.update(4.13 * CELLS, 0.0);
        assert!(soc > 0.9, "full pack reads {soc}");
    }

    #[test]
    fn coulomb_counting_drains() {
        let mut s = SocEstimator::new(&table(), CAP_MAH, CELLS);
        let t0 = Instant::now();
        s.last_time = t0;
        let start = s.update_at(4.13 * CELLS, 0.0, t0);

        // 17.5 A for 360 s = 1.75 Ah = 10 % of a 17.5 Ah pack.
        // voltage is held fixed so this checks counting, not the curve
        let mut t = t0;
        s.update_at(4.13 * CELLS, 17.5, t); // step current up
        for _ in 0..3600 {
            t += Duration::from_millis(100);
            s.update_at(4.13 * CELLS, 17.5, t);
        }
        let end = s.soc.unwrap();
        assert!(((start - end) - 0.10).abs() < 1e-3, "dropped {:.4}", start - end);
    }

    #[test]
    fn regen_charges_and_clamps() {
        let mut s = SocEstimator::new(&table(), CAP_MAH, CELLS);
        let t0 = Instant::now();
        s.last_time = t0;
        s.update_at(4.13 * CELLS, -500.0, t0);
        s.update_at(4.13 * CELLS, -500.0, t0 + Duration::from_secs(600));
        assert_eq!(s.soc.unwrap(), 1.0);
    }

    #[test]
    fn learns_resting_voltage_at_table_points() {
        let mut s = SocEstimator::new(&table(), CAP_MAH, CELLS);
        s.soc = Some(0.5); // exactly on the table's 0.5 point
        s.learn(0.5, 3.80, 0.0);
        assert_eq!(s.table_v[5], 3.80);
        // under load: not recorded
        s.learn(0.4, 3.70, 60.0);
        assert_eq!(s.table_v[6], table()[[0, 6]]);
    }
}
