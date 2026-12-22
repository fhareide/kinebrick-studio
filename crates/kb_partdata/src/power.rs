//! Power units (`data/power.ron`, S07 §2): a supply and the controller its motors plug into, each
//! number with its source.

use serde::{Deserialize, Serialize};
use smol_str::SmolStr;
use std::collections::BTreeMap;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PowerTable {
    pub schema: u32,
    /// Source key → full reference (`estimate` gives the reasoning behind estimates).
    pub sources: BTreeMap<String, String>,
    pub units: Vec<PowerUnit>,
    /// The parts that are a power unit's controller in a model (plan `play-controls.md` §2): a
    /// motor wired to one by cables runs on that unit, at its setting.
    #[serde(default)]
    pub controllers: Vec<ControllerPart>,
}

/// How a controller part is worked.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ControlKind {
    /// A three-way switch: forward, off, reverse.
    Switch,
    /// A dial with this many steps each way of off.
    Dial(u32),
}

impl ControlKind {
    /// Steps each way of off.
    pub fn steps(self) -> u32 {
        match self {
            ControlKind::Switch => 1,
            ControlKind::Dial(n) => n.max(1),
        }
    }
}

/// LDraw parts that are one controller.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ControllerPart {
    /// The parts (`58119.dat`), any of them.
    pub parts: Vec<String>,
    /// Its power unit.
    pub unit: SmolStr,
    pub kind: ControlKind,
    /// What it is called in the Play pane.
    pub name: String,
    /// The piece of the part that is worked (the switch, the dial), when it is one of the part's
    /// own lines: it moves with the setting and takes the clicks.
    #[serde(default)]
    pub piece: Option<ControlPiece>,
}

/// A controller's moving piece: a `1` line of the part's own file, by its file name, and how it
/// moves one step of the setting (in the piece's own frame, as its line places it).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ControlPiece {
    pub file: String,
    pub motion: PieceMotion,
}

/// How a controller's piece moves one step.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum PieceMotion {
    /// Along `axis` by `step` LDU (a slide switch).
    Slide { axis: (f64, f64, f64), step: f64 },
    /// About `axis` through its origin by `step` degrees (a dial, a wheel).
    Turn { axis: (f64, f64, f64), step: f64 },
}

impl PieceMotion {
    /// The piece's move for setting `s` (in its own frame: post-multiplied to its line).
    pub fn at(self, s: i32) -> glam::DAffine3 {
        let k = f64::from(s);
        match self {
            PieceMotion::Slide { axis: (x, y, z), step } => {
                glam::DAffine3::from_translation(glam::DVec3::new(x, y, z).normalize_or_zero() * step * k)
            }
            PieceMotion::Turn { axis: (x, y, z), step } => {
                glam::DAffine3::from_axis_angle(glam::DVec3::new(x, y, z).normalize_or_zero(), (step * k).to_radians())
            }
        }
    }
}

/// How an output of a power unit sets its motor's voltage.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum Control {
    /// Full voltage forward, off or reverse.
    Direct,
    /// Power Functions IR receiver: 7 PWM steps each way.
    PfPwm,
    /// Powered Up hub port: −100…100 %.
    Percent,
    /// A dial: the voltage at each step (step 0 first).
    Steps(Vec<f64>),
    /// A PI loop on the motor's speed (SPIKE, EV3): the setting is a share of the motor's
    /// no-load speed at the unit's voltage.
    SpeedRegulated,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PowerUnit {
    pub id: SmolStr,
    pub name: String,
    /// Open-circuit voltage, fresh.
    pub volts: f64,
    pub r_int_ohm: f64,
    pub control: Control,
    /// Outputs with a motor each (None: no limit).
    #[serde(default)]
    pub outputs: Option<u32>,
    /// Current per output (A) above which it cuts out (`cutout`) or limits.
    #[serde(default)]
    pub output_limit_a: Option<f64>,
    #[serde(default)]
    pub cutout: bool,
    #[serde(default)]
    pub capacity_ah: Option<f64>,
    pub source: String,
}

/// The unit used when the model names none (plan p6-dynamics D5).
pub const DEFAULT_UNIT: &str = "lab_9v";

impl PowerTable {
    /// Reads `dir/power.ron`.
    pub fn load(dir: &std::path::Path) -> Result<Self, String> {
        let path = dir.join("power.ron");
        let text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        ron::from_str(text.trim_start_matches('\u{feff}')).map_err(|e| format!("{}: {e}", path.display()))
    }

    pub fn get(&self, id: &str) -> Option<&PowerUnit> {
        self.units.iter().find(|u| u.id == id)
    }

    /// The controller part `file` is (`58119.dat`, any case), if it is one.
    pub fn controller(&self, file: &str) -> Option<&ControllerPart> {
        self.controllers.iter().find(|c| c.parts.iter().any(|p| p.eq_ignore_ascii_case(file)))
    }
}

/// Problems in the table: repeated ids, unknown sources, numbers out of range, no default unit.
pub fn check(t: &PowerTable) -> Vec<String> {
    let mut out = Vec::new();
    let mut seen = std::collections::HashSet::new();
    for u in &t.units {
        if !seen.insert(u.id.clone()) {
            out.push(format!("power unit {} appears twice", u.id));
        }
        if !t.sources.contains_key(&u.source) {
            out.push(format!("{}: source {} is not listed", u.id, u.source));
        }
        if !(u.volts > 0.0 && u.r_int_ohm >= 0.0) {
            out.push(format!("{}: volts {} and r_int_ohm {} must be positive", u.id, u.volts, u.r_int_ohm));
        }
        if u.output_limit_a.is_some_and(|a| a <= 0.0) || u.outputs == Some(0) {
            out.push(format!("{}: an output limit or count of zero", u.id));
        }
        if let Control::Steps(s) = &u.control
            && (s.is_empty() || s.windows(2).any(|w| w[1] < w[0]))
        {
            out.push(format!("{}: steps must rise from step 0", u.id));
        }
    }
    if t.get(DEFAULT_UNIT).is_none() {
        out.push(format!("the default unit {DEFAULT_UNIT} is missing"));
    }
    let mut parts = std::collections::HashSet::new();
    for c in &t.controllers {
        if t.get(&c.unit).is_none() {
            out.push(format!("controller {}: unknown unit {}", c.name, c.unit));
        }
        if c.parts.is_empty() || c.kind == ControlKind::Dial(0) {
            out.push(format!("controller {}: no parts, or a dial of no steps", c.name));
        }
        for p in &c.parts {
            if !parts.insert(p.to_ascii_lowercase()) {
                out.push(format!("controller part {p} appears twice"));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_power_table_reads_and_checks() {
        let dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let t = PowerTable::load(&dir).unwrap();
        let problems = check(&t);
        assert!(problems.is_empty(), "{problems:#?}");
        let lab = t.get(DEFAULT_UNIT).unwrap();
        assert_eq!((lab.volts, lab.r_int_ohm, &lab.control), (9.0, 0.0, &Control::Direct));
        assert_eq!(t.get("pf_aa_ir").unwrap().outputs, Some(2));
        let reg = t.controller("2869C02.dat").unwrap();
        assert_eq!((reg.unit.as_str(), reg.kind), ("9v_speed_regulator", ControlKind::Dial(6)));
        assert_eq!(t.controller("58119.dat").unwrap().kind, ControlKind::Switch);
        assert!(t.controller("3001.dat").is_none());
    }
}
