//! Play in loop joints (`data/play.ron`, plan `docs/plans/sim-engine.md`, SE6): how far open a
//! joint that closes a loop may stay before its loop binds, by the kind of joint. Every number
//! names its source.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::sync::OnceLock;

/// One clearance (LDU) and where it comes from.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Clearance {
    pub ldu: f64,
    pub source: String,
    #[serde(default)]
    pub note: Option<String>,
}

/// The table: a clearance per kind of loop joint.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlayTable {
    pub schema: u32,
    pub sources: BTreeMap<String, String>,
    /// A pin in a hole, or an axle held in place.
    pub pin: Clearance,
    /// An axle that turns and slides in a round hole.
    pub axle: Clearance,
    /// A part guided along parallel axles.
    pub slide: Clearance,
    /// A universal joint's cross.
    pub ujoint: Clearance,
    /// A roller in a channel.
    pub channel: Clearance,
}

impl PlayTable {
    /// The table built into the app (`data/play.ron`).
    pub fn built_in() -> &'static Self {
        static TABLE: OnceLock<PlayTable> = OnceLock::new();
        TABLE.get_or_init(|| {
            ron::from_str(include_str!("../../../data/play.ron").trim_start_matches('\u{feff}')).expect("data/play.ron reads")
        })
    }
}

/// Problems in the table: unknown sources, clearances below zero.
pub fn check(t: &PlayTable) -> Vec<String> {
    let mut out = Vec::new();
    for (name, c) in [("pin", &t.pin), ("axle", &t.axle), ("slide", &t.slide), ("ujoint", &t.ujoint), ("channel", &t.channel)] {
        if !(c.ldu >= 0.0 && c.ldu.is_finite()) {
            out.push(format!("{name}: {} is not a clearance", c.ldu));
        }
        if !t.sources.contains_key(&c.source) {
            out.push(format!("{name}: source {} is not listed", c.source));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_table_reads_and_checks() {
        let t = PlayTable::built_in();
        assert!(check(t).is_empty(), "{:#?}", check(t));
        assert!(t.pin.ldu > 0.0 && t.pin.ldu <= t.axle.ldu);
    }
}
