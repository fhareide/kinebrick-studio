//! The static torque table (`data/torque.ron`, plan `docs/plans/static-torque.md`): mesh
//! efficiencies, part torque limits and friction-joint drag, each value with its source.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TorqueTable {
    pub schema: u32,
    /// Source key → full reference (`estimate` gives the reasoning behind estimates).
    pub sources: BTreeMap<String, String>,
    pub efficiency: Efficiencies,
    pub limits: Vec<PartLimit>,
    /// Drag (N·cm) of one turning joint on a friction pin or axle.
    pub friction_joint_ncm: Sourced,
    /// Drag (N·cm) of every other turning joint: an axle in its holes (S06 §3's `τ_0`).
    #[serde(default)]
    pub bushing_ncm: Option<Sourced>,
    /// A shock absorber's spring (S06 §7).
    #[serde(default)]
    pub shock: Option<ShockRate>,
}

/// A number and the key of its source.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Sourced {
    pub value: f64,
    pub source: String,
}

/// A shock absorber's spring: stiffness (N/mm) and damping (N·s/m).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ShockRate {
    pub k_n_per_mm: f64,
    pub c_ns_per_m: f64,
    pub source: String,
}

/// Power out over power in for one mesh.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Efficiency {
    pub eta: f64,
    pub source: String,
    #[serde(default)]
    pub note: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Efficiencies {
    pub spur: Efficiency,
    pub bevel: Efficiency,
    /// Driven by the worm (from the wheel it self-locks).
    pub worm: Efficiency,
    pub ujoint: Efficiency,
    /// A ratio coupling: a belt or rubber band.
    pub ratio: Efficiency,
    /// A chain or tread loop between its wheels.
    pub chain: Efficiency,
}

/// What happens past a part's limit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum LimitKind {
    /// A clutch slips (by design).
    Slip,
    /// Teeth skip over each other.
    Skip,
    /// Teeth or the axle hole give way.
    Break,
}

/// The torque a part takes on its shaft: below `low_ncm` it holds, above `high_ncm` it gives.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PartLimit {
    pub name: String,
    /// LDraw part stems (no `.dat`, lower case).
    pub parts: Vec<String>,
    pub kind: LimitKind,
    pub low_ncm: f64,
    pub high_ncm: f64,
    pub source: String,
}

impl TorqueTable {
    /// Reads `dir/torque.ron`.
    pub fn load(dir: &std::path::Path) -> Result<Self, String> {
        let path = dir.join("torque.ron");
        let text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        ron::from_str(text.trim_start_matches('\u{feff}')).map_err(|e| format!("{}: {e}", path.display()))
    }

    /// The limit of a part, by its LDraw name or stem (`76019.dat`, `76019`).
    pub fn limit(&self, part: &str) -> Option<&PartLimit> {
        let stem = part.trim().to_ascii_lowercase();
        let stem = stem.strip_suffix(".dat").unwrap_or(&stem);
        self.limits.iter().find(|l| l.parts.iter().any(|p| p == stem))
    }
}

/// Problems in the table: unknown sources, efficiencies outside (0, 1], limits out of order.
pub fn check(t: &TorqueTable) -> Vec<String> {
    let mut out = Vec::new();
    let e = &t.efficiency;
    for (name, eff) in
        [("spur", &e.spur), ("bevel", &e.bevel), ("worm", &e.worm), ("ujoint", &e.ujoint), ("ratio", &e.ratio), ("chain", &e.chain)]
    {
        if !(eff.eta > 0.0 && eff.eta <= 1.0) {
            out.push(format!("efficiency {name}: {} is not in (0, 1]", eff.eta));
        }
        if !t.sources.contains_key(&eff.source) {
            out.push(format!("efficiency {name}: source {} is not listed", eff.source));
        }
    }
    for l in &t.limits {
        if !(0.0 < l.low_ncm && l.low_ncm <= l.high_ncm) {
            out.push(format!("{}: limits {}..{} out of order", l.name, l.low_ncm, l.high_ncm));
        }
        if !t.sources.contains_key(&l.source) {
            out.push(format!("{}: source {} is not listed", l.name, l.source));
        }
    }
    if !t.sources.contains_key(&t.friction_joint_ncm.source) {
        out.push(format!("friction_joint_ncm: source {} is not listed", t.friction_joint_ncm.source));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_table_reads_and_checks() {
        let dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let t = TorqueTable::load(&dir).unwrap();
        assert!(check(&t).is_empty(), "{:#?}", check(&t));
        let clutch = t.limit("76019.dat").unwrap();
        assert_eq!((clutch.kind, clutch.low_ncm, clutch.high_ncm), (LimitKind::Slip, 2.5, 5.0));
        assert!(t.limit("3648b.dat").is_none());
    }
}
