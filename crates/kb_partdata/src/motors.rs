//! The motor catalogue (`data/motors.ron`, S07 §1): measured characteristics of LEGO motors, each
//! number with its source. Part data names a motor model by its id (`Motor` feature).

use crate::{Feature, PartDataStore};
use serde::{Deserialize, Serialize};
use smol_str::SmolStr;
use std::collections::BTreeMap;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MotorCatalogue {
    pub schema: u32,
    /// Source key → full reference.
    pub sources: BTreeMap<String, String>,
    pub motors: Vec<MotorEntry>,
}

fn yes() -> bool {
    true
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MotorFamily {
    NineVolt,
    PowerFunctions,
    PoweredUp,
    Mindstorms,
    Spike,
    Train,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MotorEntry {
    /// The model id part data uses (`pf_m`, `pup_l`, ...).
    pub id: SmolStr,
    pub name: String,
    pub family: MotorFamily,
    /// LDraw parts that are this motor (empty when the library has none).
    #[serde(default)]
    pub ldraw_parts: Vec<String>,
    /// The output is an axle or axle hole, so the part data drives it (false: a pulley, or wheels
    /// built into the part).
    #[serde(default = "yes")]
    pub axle_output: bool,
    #[serde(default)]
    pub weight_g: Option<f64>,
    pub no_load: NoLoad,
    #[serde(default)]
    pub stall: Option<Stall>,
    /// Speed and current lifting a fixed weight, at several voltages.
    #[serde(default)]
    pub loaded: Vec<LoadPoint>,
    /// Key into [`MotorCatalogue::sources`] for every number here (a load point may name its own).
    pub source: String,
    #[serde(default)]
    pub notes: Option<String>,
}

/// Speed and current with nothing on the shaft.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct NoLoad {
    pub volts: f64,
    pub rpm: f64,
    pub amps: f64,
}

/// Torque and current with the shaft held.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Stall {
    pub volts: f64,
    pub torque_ncm: f64,
    pub amps: f64,
    /// Not measured directly (a thermal fuse trips first) but extrapolated.
    #[serde(default)]
    pub extrapolated: bool,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LoadPoint {
    pub volts: f64,
    pub torque_ncm: f64,
    pub rpm: f64,
    pub amps: f64,
    /// A source other than the entry's.
    #[serde(default)]
    pub source: Option<String>,
}

impl LoadPoint {
    /// Mechanical power out (W).
    pub fn power_out_w(&self) -> f64 {
        self.torque_ncm / 100.0 * self.rpm * std::f64::consts::TAU / 60.0
    }

    /// Mechanical power out over electrical power in.
    pub fn efficiency(&self) -> f64 {
        self.power_out_w() / (self.volts * self.amps)
    }
}

impl MotorCatalogue {
    /// Reads `dir/motors.ron`.
    pub fn load(dir: &std::path::Path) -> Result<Self, String> {
        let path = dir.join("motors.ron");
        let text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        ron::from_str(text.trim_start_matches('\u{feff}')).map_err(|e| format!("{}: {e}", path.display()))
    }

    pub fn get(&self, id: &str) -> Option<&MotorEntry> {
        self.motors.iter().find(|m| m.id == id)
    }
}

/// A motor's mechanical time constant used to estimate its rotor inertia (s): no source publishes
/// the inertia of a LEGO motor, and small geared DC motors spin up in some tens of milliseconds.
pub const ROTOR_TIME_CONSTANT_S: f64 = 0.02;

/// The DC model of a motor at its output shaft, internal gearbox included (S07 §1):
/// `i = (V − k_v ω) / R`, `τ = η k_v (i − i0·sign ω)`. SI units: Ω, V·s/rad, A, N·m, kg·m².
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DcParams {
    pub r_ohm: f64,
    pub k_v: f64,
    pub i_noload_a: f64,
    /// Gearbox efficiency (torque out over `k_v·i`).
    pub gearbox_eff: f64,
    /// Rotor and gearbox inertia reflected to the output: an estimate from
    /// [`ROTOR_TIME_CONSTANT_S`] (`J = t·η·k_v²/R`).
    pub rotor_inertia: f64,
}

impl DcParams {
    /// Fits the model to a catalogue entry's no-load and stall measurements (taken at the same
    /// voltage): `R = V/i_stall`, `k_v = (V − i0·R)/ω0`, `η = τ_stall/(k_v·(i_stall − i0))`. It
    /// reproduces the no-load speed and the stall torque exactly. `None` without a stall
    /// measurement.
    pub fn fit(m: &MotorEntry) -> Option<Self> {
        let st = m.stall?;
        let v = st.volts;
        let w0 = m.no_load.rpm * std::f64::consts::TAU / 60.0;
        // The no-load point may be at another voltage than the stall: scale its speed to `v`.
        let w0 = w0 * v / m.no_load.volts;
        let r = v / st.amps;
        let i0 = m.no_load.amps;
        let k_v = (v - i0 * r) / w0;
        let eta = (st.torque_ncm / 100.0) / (k_v * (st.amps - i0));
        if !(r.is_finite() && k_v > 0.0 && eta > 0.0) {
            return None;
        }
        Some(Self { r_ohm: r, k_v, i_noload_a: i0, gearbox_eff: eta, rotor_inertia: ROTOR_TIME_CONSTANT_S * eta * k_v * k_v / r })
    }

    /// Current (A) at supply `v` (V) and output speed `w` (rad/s).
    pub fn current(&self, v: f64, w: f64) -> f64 {
        (v - self.k_v * w) / self.r_ohm
    }

    /// Output torque (N·m) at supply `v` and speed `w`. The no-load current's friction opposes the
    /// motion, or at rest the drive.
    pub fn torque(&self, v: f64, w: f64) -> f64 {
        let (t0, c) = self.line(v, w);
        t0 - c * w
    }

    /// The torque line at supply `v` around speed `w`: `τ = τ0 − c·ω`, with `τ0 = η k_v (V/R − i0·s)`
    /// (`s` the sign of `w`, or of `v` at rest) and `c = η k_v²/R` (S07 §3 step 3).
    pub fn line(&self, v: f64, w: f64) -> (f64, f64) {
        let s = if w.abs() > 1e-9 {
            w.signum()
        } else if v.abs() > 1e-12 {
            v.signum()
        } else {
            0.0
        };
        let eta_kv = self.gearbox_eff * self.k_v;
        (eta_kv * (v / self.r_ohm - self.i_noload_a * s), eta_kv * self.k_v / self.r_ohm)
    }

    /// Stall torque (N·m) at supply `v`.
    pub fn stall_torque(&self, v: f64) -> f64 {
        self.line(v, 0.0).0
    }

    /// No-load speed (rad/s) at supply `v`.
    pub fn no_load_speed(&self, v: f64) -> f64 {
        (v - self.i_noload_a * self.r_ohm * v.signum()) / self.k_v
    }

    /// Speed (rad/s) and current (A) at supply `v` with load torque `t` (N·m) on the shaft.
    pub fn operating_point(&self, v: f64, t: f64) -> (f64, f64) {
        let (t0, c) = self.line(v, 1.0);
        let w = (t0 - t) / c;
        (w, self.current(v, w))
    }
}

/// Problems between the catalogue and the part data: ids that are missing or repeated, unknown
/// sources, motor features naming a model the catalogue lacks or with a speed other than its
/// no-load speed, and catalogue parts that are not that motor in the part data.
pub fn check(cat: &MotorCatalogue, store: &PartDataStore) -> Vec<String> {
    let mut out = Vec::new();
    let mut seen = std::collections::HashSet::new();
    for m in &cat.motors {
        if !seen.insert(m.id.clone()) {
            out.push(format!("motor id {} appears twice", m.id));
        }
        let sources = std::iter::once(&m.source).chain(m.loaded.iter().filter_map(|l| l.source.as_ref()));
        for s in sources {
            if !cat.sources.contains_key(s) {
                out.push(format!("{}: source {s} is not listed", m.id));
            }
        }
    }
    // Every part with its own motor feature.
    let mut motor_parts: BTreeMap<String, (SmolStr, f64)> = BTreeMap::new();
    for (name, data) in store.files() {
        for f in &data.features {
            if let Feature::Motor(motor) = f {
                motor_parts.insert(name.as_str().to_ascii_lowercase(), (motor.model.clone(), motor.rpm));
                match cat.get(&motor.model) {
                    None => out.push(format!("{name}: motor model {} is not in the catalogue", motor.model)),
                    Some(m) if (m.no_load.rpm - motor.rpm).abs() > 0.5 => {
                        out.push(format!("{name}: rpm {} but the catalogue's no-load speed for {} is {}", motor.rpm, m.id, m.no_load.rpm))
                    }
                    Some(_) => {}
                }
            }
        }
    }
    for m in &cat.motors {
        let mut found = false;
        for p in &m.ldraw_parts {
            // A part with its own data must name this model (`c01` variants with a cable inherit
            // it from the part they reference).
            match motor_parts.get(&p.to_ascii_lowercase()) {
                Some((model, _)) if *model != m.id => out.push(format!("{}: {p} is motor model {model} in the part data", m.id)),
                Some(_) => found = true,
                None => {}
            }
        }
        if m.axle_output && !m.ldraw_parts.is_empty() && !found {
            out.push(format!("{}: none of its parts has a Motor feature in the part data", m.id));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn data_dir() -> std::path::PathBuf {
        std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    #[test]
    fn the_catalogue_reads_and_agrees_with_the_part_data() {
        let cat = MotorCatalogue::load(&data_dir()).unwrap();
        let store = PartDataStore::load(&data_dir());
        let problems = check(&cat, &store);
        assert!(problems.is_empty(), "{problems:#?}");
        // Spot values (Philo's page): PF Medium at 12 V lifts 3.63 N·cm at 405 rpm, about 40 %.
        let pf_m = cat.get("pf_m").unwrap();
        let p = pf_m.loaded.iter().find(|l| l.volts == 12.0).unwrap();
        assert!((p.efficiency() - 0.40).abs() < 0.01, "{}", p.efficiency());
        assert_eq!(cat.get("9v_71427").unwrap().no_load.rpm, 360.0);
    }

    #[test]
    fn the_check_reports_a_wrong_speed_and_an_unknown_model() {
        let cat = MotorCatalogue::load(&data_dir()).unwrap();
        let motor = |model: &str, rpm: f64| {
            ron::from_str::<crate::PartData>(&format!(
                "(schema: 1, features: [Motor((id: \"motor\", model: \"{model}\", outputs: [(0, 0, 0)], rpm: {rpm}))])"
            ))
            .unwrap()
        };
        let store = PartDataStore::from_entries([
            (kb_ldraw::PartName::new("58120.dat"), motor("pf_m", 999.0)),
            (kb_ldraw::PartName::new("x.dat"), motor("warp_drive", 1.0)),
        ]);
        let problems = check(&cat, &store);
        assert!(problems.iter().any(|p| p.contains("58120.dat: rpm 999")), "{problems:#?}");
        assert!(problems.iter().any(|p| p.contains("warp_drive is not in the catalogue")), "{problems:#?}");
        // Motors whose parts lost their data are reported too (PF L, among others).
        assert!(problems.iter().any(|p| p.starts_with("pf_l: none of its parts")), "{problems:#?}");
    }

    #[test]
    fn every_motor_fits_its_no_load_speed_and_stall_torque() {
        let cat = MotorCatalogue::load(&data_dir()).unwrap();
        for m in &cat.motors {
            let dc = DcParams::fit(m).unwrap_or_else(|| panic!("{} does not fit", m.id));
            let v = m.stall.unwrap().volts;
            let rpm = dc.no_load_speed(v) * 60.0 / std::f64::consts::TAU;
            assert!((rpm / m.no_load.rpm - 1.0).abs() < 0.02, "{}: {rpm} rpm", m.id);
            let t = dc.stall_torque(v) * 100.0;
            assert!((t / m.stall.unwrap().torque_ncm - 1.0).abs() < 0.02, "{}: {t} N·cm", m.id);
            assert!(dc.gearbox_eff > 0.0 && dc.rotor_inertia > 0.0, "{}: {dc:?}", m.id);
        }
    }

    #[test]
    fn the_pf_medium_fit_predicts_its_loaded_point() {
        let cat = MotorCatalogue::load(&data_dir()).unwrap();
        let m = cat.get("pf_m").unwrap();
        let dc = DcParams::fit(m).unwrap();
        // Philo's 9 V point: 3.63 N·cm at 275 rpm, 0.31 A.
        let (w, i) = dc.operating_point(9.0, 0.0363);
        let rpm = w * 60.0 / std::f64::consts::TAU;
        assert!((rpm / 275.0 - 1.0).abs() < 0.05, "{rpm} rpm");
        assert!((i / 0.31 - 1.0).abs() < 0.05, "{i} A");
        assert!((dc.gearbox_eff - 0.715).abs() < 0.01, "{dc:?}");
    }
}
