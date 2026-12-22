//! `0 !KINEBRICK POWER` lines (S13): which power unit the model's motors run on.
//!
//! - `0 !KINEBRICK POWER unit=pf_aa_box`: the model's unit; every motor on its own output of it.
//! - `0 !KINEBRICK POWER p17 unit=pf_aa_ir supply=1 output=0`: motor part `p17` (an `ID` line) on
//!   output 0 of a second supply (`supply` numbers separate units of the same model; 0 is the
//!   model's own when the unit is the same).

use crate::Electrics;
use kb_partdata::motors::DcParams;
use kb_partdata::power::{DEFAULT_UNIT, PowerTable};

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PowerLine {
    /// The motor's part id (`p17`); `None` for the model's unit.
    pub part: Option<String>,
    pub unit: String,
    pub supply: u32,
    pub output: Option<u32>,
}

impl PowerLine {
    /// Reads the text after `!KINEBRICK` (`POWER p17 unit=...`), or `None` if it is not a POWER line.
    pub fn parse(text: &str) -> Option<Self> {
        let mut words = text.split_whitespace();
        if !words.next()?.eq_ignore_ascii_case("POWER") {
            return None;
        }
        let mut line = PowerLine { part: None, unit: String::new(), supply: 0, output: None };
        for w in words {
            match w.split_once('=') {
                Some(("unit", v)) => line.unit = v.trim_matches('"').to_string(),
                Some(("supply", v)) => line.supply = v.parse().ok()?,
                Some(("output", v)) => line.output = Some(v.parse().ok()?),
                Some(_) => {}
                None => line.part = Some(w.to_string()),
            }
        }
        (!line.unit.is_empty()).then_some(line)
    }

    /// The line as written after `0 !KINEBRICK `.
    pub fn format(&self) -> String {
        let mut s = String::from("POWER");
        if let Some(p) = &self.part {
            s += &format!(" {p}");
        }
        s += &format!(" unit={}", self.unit);
        if self.supply != 0 {
            s += &format!(" supply={}", self.supply);
        }
        if let Some(o) = self.output {
            s += &format!(" output={o}");
        }
        s
    }
}

/// Builds the electrics for motors with DC models `motors` and part ids `ids` from the model's
/// POWER lines. Returns the problems found (unknown units or parts), which leave the default.
pub fn electrics(
    motors: Vec<Option<DcParams>>,
    ids: &[Option<String>],
    lines: &[PowerLine],
    table: &PowerTable,
) -> (Electrics, Vec<String>) {
    let mut problems = Vec::new();
    let model = lines.iter().rev().find(|l| l.part.is_none()).map_or(DEFAULT_UNIT, |l| l.unit.as_str());
    let unit = table.get(model).or_else(|| {
        problems.push(format!("POWER: unknown unit {model}"));
        table.get(DEFAULT_UNIT)
    });
    let Some(unit) = unit else {
        problems.push(format!("POWER: the default unit {DEFAULT_UNIT} is missing"));
        return (Electrics { supplies: Vec::new(), ports: Vec::new() }, problems);
    };
    let mut e = Electrics::new(motors, unit.clone());
    // Supplies by (unit, number); the model's is (its unit, 0).
    let mut made: Vec<(String, u32, usize)> = vec![(unit.id.to_string(), 0, 0)];
    for l in lines.iter().filter(|l| l.part.is_some()) {
        let Some(m) = ids.iter().position(|id| id.as_deref() == l.part.as_deref()) else {
            problems.push(format!("POWER: no motor {}", l.part.as_deref().unwrap_or("")));
            continue;
        };
        let Some(u) = table.get(&l.unit) else {
            problems.push(format!("POWER: unknown unit {}", l.unit));
            continue;
        };
        let s = match made.iter().find(|x| x.0 == l.unit && x.1 == l.supply) {
            Some(x) => x.2,
            None => {
                let s = e.add_supply(u.clone());
                made.push((l.unit.clone(), l.supply, s));
                s
            }
        };
        e.assign(m, s, l.output.unwrap_or(m as u32));
    }
    (e, problems)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn power_lines_read_and_write_back() {
        for text in ["POWER unit=pf_aa_box", "POWER p17 unit=pf_aa_ir supply=1 output=0"] {
            let l = PowerLine::parse(text).unwrap();
            assert_eq!(l.format(), text);
        }
        assert_eq!(PowerLine::parse("LIMIT a=p1 b=p2"), None);
        assert_eq!(PowerLine::parse("POWER p3"), None);
    }

    #[test]
    fn lines_put_motors_on_their_supplies() {
        let table = PowerTable::load(&std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")).unwrap();
        let lines: Vec<PowerLine> =
            ["POWER unit=pf_aa_box", "POWER p2 unit=pf_aa_ir output=1", "POWER p3 unit=pf_aa_ir output=1", "POWER p9 unit=warp"]
                .iter()
                .map(|t| PowerLine::parse(t).unwrap())
                .collect();
        let ids = [Some("p1".to_string()), Some("p2".to_string()), Some("p3".to_string())];
        let (e, problems) = electrics(vec![None; 3], &ids, &lines, &table);
        assert_eq!(e.supplies.iter().map(|s| s.unit.id.as_str()).collect::<Vec<_>>(), ["pf_aa_box", "pf_aa_ir"]);
        assert_eq!(e.ports.iter().map(|p| (p.supply, p.output)).collect::<Vec<_>>(), [(0, 0), (1, 1), (1, 1)]);
        assert_eq!(problems, ["POWER: no motor p9"]);
        // No lines: the lab supply.
        let (e, _) = electrics(vec![None], &[None], &[], &table);
        assert_eq!(e.supplies[0].unit.id, DEFAULT_UNIT);
    }
}
