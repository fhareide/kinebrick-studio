//! The building grid (S12 §4): the steps a move and a turn land on, as a preset (Technic, Fine,
//! System, Free) or typed values. A move along a model axis lands its anchor on the grid (the
//! coordinate itself, not only the distance moved); along a part's own axis it moves in whole
//! steps. Turns go in whole turn steps. A turn step may be typed as an expression in degrees:
//! `asin(0.8)` (a 3-4-5 triangle), `atan(1/2)`, `360/7`.
//!
//! Model axes as the file has them: LDU, −Y up.

use glam::DVec3;
use kb_math::det::Det;
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum GridPreset {
    /// Half a stud across and up, 45°.
    #[default]
    Technic,
    /// 1 LDU, 15°.
    Fine,
    /// A stud across, a plate up, 90°.
    System,
    /// Half a stud across and up, 22.5° (the angles of Technic's angled connectors).
    Angled,
    /// No grid.
    Free,
    /// The typed values ([`Grid::across`], [`Grid::up`], [`Grid::turn`]).
    Custom,
}

impl GridPreset {
    /// The presets `[` and `]` step through (Custom joins them once typed).
    pub const ALL: [GridPreset; 6] =
        [GridPreset::Technic, GridPreset::Fine, GridPreset::System, GridPreset::Angled, GridPreset::Free, GridPreset::Custom];

    pub fn name(self) -> &'static str {
        match self {
            GridPreset::Technic => "Technic",
            GridPreset::Fine => "Fine",
            GridPreset::System => "System",
            GridPreset::Angled => "Angled",
            GridPreset::Free => "Free",
            GridPreset::Custom => "Custom",
        }
    }
}

/// The grid chosen, with the typed values (kept while another preset is in use).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Grid {
    pub preset: GridPreset,
    /// Custom steps: across (X and Z) and up (Y), LDU; 0 is free.
    pub across: f64,
    pub up: f64,
    /// The custom turn step as typed (degrees, or an expression; empty is free).
    pub turn: String,
}

impl Default for Grid {
    fn default() -> Self {
        Self { preset: GridPreset::Technic, across: 10.0, up: 8.0, turn: "15".into() }
    }
}

/// The steps in use: LDU across and up, degrees; 0 is free.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Steps {
    pub across: f64,
    pub up: f64,
    pub turn: f64,
}

impl Grid {
    pub fn steps(&self) -> Steps {
        match self.preset {
            GridPreset::Technic => Steps { across: 10.0, up: 10.0, turn: 45.0 },
            GridPreset::Fine => Steps { across: 1.0, up: 1.0, turn: 15.0 },
            GridPreset::System => Steps { across: 20.0, up: 8.0, turn: 90.0 },
            GridPreset::Angled => Steps { across: 10.0, up: 10.0, turn: 22.5 },
            GridPreset::Free => Steps { across: 0.0, up: 0.0, turn: 0.0 },
            GridPreset::Custom => Steps {
                across: self.across.max(0.0),
                up: self.up.max(0.0),
                turn: eval_degrees(&self.turn).filter(|v| v.is_finite() && *v > 0.0).unwrap_or(0.0),
            },
        }
    }

    /// The next or previous preset (`[` / `]`); Custom only once something was typed.
    pub fn cycle(&mut self, by: i32) {
        let d = Grid::default();
        let typed = self.preset == GridPreset::Custom || (self.across, self.up, &self.turn) != (d.across, d.up, &d.turn);
        let all: Vec<GridPreset> = GridPreset::ALL.into_iter().filter(|p| *p != GridPreset::Custom || typed).collect();
        let at = all.iter().position(|p| *p == self.preset).unwrap_or(0) as i32;
        let n = all.len() as i32;
        self.preset = all[(at + by).rem_euclid(n) as usize];
    }

    /// What the grid reads as: "Technic (10 LDU, 45°)", "System (20 × 8 LDU, 90°)", "Free".
    pub fn label(&self) -> String {
        let s = self.steps();
        if s.across == 0.0 && s.up == 0.0 && s.turn == 0.0 {
            return self.preset.name().into();
        }
        let ldu = |v: f64| if v == 0.0 { "free".to_string() } else { format!("{}", round3(v)) };
        let mv = if s.across == s.up { format!("{} LDU", ldu(s.across)) } else { format!("{} × {} LDU", ldu(s.across), ldu(s.up)) };
        let turn = if s.turn == 0.0 { "free turns".to_string() } else { format!("{}°", round3(s.turn)) };
        format!("{} ({mv}, {turn})", self.preset.name())
    }

    /// The move `d` from `start` (the anchor's position) landed on the grid. `along`: the move is
    /// along this one direction (an axis lock): along a model axis the anchor's coordinate on it
    /// lands on that axis's step, along any other direction the distance goes in whole across
    /// steps. `None`: each moved coordinate lands on its axis's step (across for X and Z, up for Y);
    /// a coordinate that does not move stays.
    pub fn land(&self, start: DVec3, d: DVec3, along: Option<DVec3>) -> DVec3 {
        let s = self.steps();
        let step_of = |k: usize| if k == 1 { s.up } else { s.across };
        let on = |v: f64, step: f64| if step > 0.0 { (v / step).round() * step } else { v };
        match along {
            Some(a) => {
                let a = a.normalize_or_zero();
                match (0..3).find(|&k| a[k].abs() > 1.0 - 1e-9) {
                    Some(k) => {
                        let mut out = DVec3::ZERO;
                        out[k] = on(start[k] + d[k], step_of(k)) - start[k];
                        out
                    }
                    None => a * on(d.dot(a), s.across),
                }
            }
            None => {
                let mut out = d;
                for k in 0..3 {
                    if d[k].abs() > 1e-9 {
                        out[k] = on(start[k] + d[k], step_of(k)) - start[k];
                    }
                }
                out
            }
        }
    }

    /// A turn (degrees) in whole turn steps.
    pub fn land_turn(&self, deg: f64) -> f64 {
        let s = self.steps().turn;
        if s > 0.0 { (deg / s).round() * s } else { deg }
    }
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

/// Evaluates a turn step typed in degrees: numbers, `+ - * /`, brackets, `sqrt`, `sin cos tan`
/// of degrees and `asin acos atan` giving degrees, `pi`. `None` if it does not read.
pub fn eval_degrees(text: &str) -> Option<f64> {
    let tokens = tokenize(text)?;
    let mut p = Parser { tokens, at: 0 };
    let v = p.sum()?;
    (p.at == p.tokens.len()).then_some(v)
}

#[derive(Debug, Clone, PartialEq)]
enum Tok {
    Num(f64),
    Name(String),
    Op(char),
}

fn tokenize(text: &str) -> Option<Vec<Tok>> {
    let mut out = Vec::new();
    let cs: Vec<char> = text.chars().collect();
    let mut i = 0;
    while i < cs.len() {
        let c = cs[i];
        if c.is_whitespace() || c == '°' {
            i += 1;
        } else if c.is_ascii_digit() || c == '.' {
            let s = i;
            while i < cs.len() && (cs[i].is_ascii_digit() || cs[i] == '.') {
                i += 1;
            }
            out.push(Tok::Num(cs[s..i].iter().collect::<String>().parse().ok()?));
        } else if c.is_ascii_alphabetic() {
            let s = i;
            while i < cs.len() && cs[i].is_ascii_alphabetic() {
                i += 1;
            }
            out.push(Tok::Name(cs[s..i].iter().collect::<String>().to_ascii_lowercase()));
        } else if "+-*/()".contains(c) {
            out.push(Tok::Op(c));
            i += 1;
        } else {
            return None;
        }
    }
    Some(out)
}

struct Parser {
    tokens: Vec<Tok>,
    at: usize,
}

impl Parser {
    fn peek(&self) -> Option<&Tok> {
        self.tokens.get(self.at)
    }

    fn eat(&mut self, op: char) -> bool {
        if self.peek() == Some(&Tok::Op(op)) {
            self.at += 1;
            true
        } else {
            false
        }
    }

    fn sum(&mut self) -> Option<f64> {
        let mut v = self.product()?;
        loop {
            if self.eat('+') {
                v += self.product()?;
            } else if self.eat('-') {
                v -= self.product()?;
            } else {
                return Some(v);
            }
        }
    }

    fn product(&mut self) -> Option<f64> {
        let mut v = self.unary()?;
        loop {
            if self.eat('*') {
                v *= self.unary()?;
            } else if self.eat('/') {
                v /= self.unary()?;
            } else {
                return Some(v);
            }
        }
    }

    fn unary(&mut self) -> Option<f64> {
        if self.eat('-') {
            return Some(-self.unary()?);
        }
        let tok = self.peek()?.clone();
        self.at += 1;
        match tok {
            Tok::Num(v) => Some(v),
            Tok::Op('(') => {
                let v = self.sum()?;
                self.eat(')').then_some(v)
            }
            Tok::Name(n) if n == "pi" => Some(std::f64::consts::PI),
            Tok::Name(n) => {
                if !self.eat('(') {
                    return None;
                }
                let x = self.sum()?;
                if !self.eat(')') {
                    return None;
                }
                let r = match n.as_str() {
                    "sqrt" => x.sqrt(),
                    "sin" => x.to_radians().dsin(),
                    "cos" => x.to_radians().dcos(),
                    "tan" => x.to_radians().dtan(),
                    "asin" => x.dasin().to_degrees(),
                    "acos" => x.dacos().to_degrees(),
                    "atan" => x.datan().to_degrees(),
                    _ => return None,
                };
                r.is_finite().then_some(r)
            }
            Tok::Op(_) => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn preset(p: GridPreset) -> Grid {
        Grid { preset: p, ..Grid::default() }
    }

    #[test]
    fn a_move_along_a_model_axis_lands_the_anchor_on_the_grid() {
        let g = preset(GridPreset::Technic);
        // From x = 3 (off the grid), dragged 26 along X: lands at 30, not at 3 + 30.
        let d = g.land(DVec3::new(3.0, 0.0, 0.0), DVec3::new(26.0, 0.0, 0.0), Some(DVec3::X));
        assert!((d - DVec3::new(27.0, 0.0, 0.0)).length() < 1e-9, "{d}");
        // System: across in studs, up in plates.
        let s = preset(GridPreset::System);
        assert!((s.land(DVec3::ZERO, DVec3::new(0.0, -13.0, 0.0), Some(DVec3::NEG_Y)) - DVec3::new(0.0, -16.0, 0.0)).length() < 1e-9);
        assert!((s.land(DVec3::ZERO, DVec3::new(0.0, 0.0, 13.0), Some(DVec3::Z)) - DVec3::new(0.0, 0.0, 20.0)).length() < 1e-9);
    }

    #[test]
    fn a_move_along_a_part_axis_goes_in_whole_steps() {
        let g = preset(GridPreset::Technic);
        let a = DVec3::new(1.0, 0.0, 1.0).normalize();
        let d = g.land(DVec3::new(3.0, 0.0, 0.0), a * 17.0, Some(a));
        assert!((d - a * 20.0).length() < 1e-9, "{d}");
    }

    #[test]
    fn a_free_move_lands_only_the_coordinates_that_moved() {
        let g = preset(GridPreset::System);
        let d = g.land(DVec3::new(5.0, 3.0, 0.0), DVec3::new(12.0, 0.0, -7.0), None);
        // x 5 + 12 = 17 → 20; y does not move; z −7 → 0.
        assert!((d - DVec3::new(15.0, 0.0, 0.0)).length() < 1e-9, "{d}");
        // Free: as dragged.
        let f = preset(GridPreset::Free);
        assert_eq!(f.land(DVec3::new(5.0, 3.0, 0.0), DVec3::new(12.3, 0.0, -7.1), None), DVec3::new(12.3, 0.0, -7.1));
    }

    #[test]
    fn turns_go_in_whole_steps() {
        assert_eq!(preset(GridPreset::Technic).land_turn(37.0), 45.0);
        assert_eq!(preset(GridPreset::Fine).land_turn(37.0), 30.0);
        assert_eq!(preset(GridPreset::Free).land_turn(37.0), 37.0);
        let c = Grid { preset: GridPreset::Custom, turn: "asin(0.8)".into(), ..Grid::default() };
        assert!((c.land_turn(50.0) - 53.130_102).abs() < 1e-5, "{}", c.land_turn(50.0));
    }

    #[test]
    fn turn_step_expressions() {
        let close = |s: &str, v: f64| assert!((eval_degrees(s).unwrap() - v).abs() < 1e-9, "{s}: {:?}", eval_degrees(s));
        close("15", 15.0);
        close("atan(1/2)", 0.5f64.datan().to_degrees());
        close("360 / 7", 360.0 / 7.0);
        close("90 - asin(3/5)", 90.0 - 0.6f64.dasin().to_degrees());
        close("acos(sqrt(2)/2)", 45.0);
        close("-(2+3)*2°", -10.0);
        assert_eq!(eval_degrees("asin(2)"), None);
        assert_eq!(eval_degrees("foo(1)"), None);
        assert_eq!(eval_degrees("1 +"), None);
        assert_eq!(eval_degrees("(1"), None);
    }

    #[test]
    fn brackets_cycle_the_presets_and_custom_joins_once_typed() {
        let mut g = Grid::default();
        let names = |g: &mut Grid| {
            (0..5)
                .map(|_| {
                    g.cycle(1);
                    g.preset
                })
                .collect::<Vec<_>>()
        };
        assert_eq!(names(&mut g), [GridPreset::Fine, GridPreset::System, GridPreset::Angled, GridPreset::Free, GridPreset::Technic]);
        g.across = 5.0;
        g.preset = GridPreset::Free;
        g.cycle(1);
        assert_eq!(g.preset, GridPreset::Custom);
        g.cycle(-3);
        assert_eq!(g.preset, GridPreset::System);
        assert_eq!(preset(GridPreset::Angled).label(), "Angled (10 LDU, 22.5°)");
        assert_eq!(preset(GridPreset::System).label(), "System (20 × 8 LDU, 90°)");
        assert_eq!(preset(GridPreset::Free).label(), "Free");
    }
}
