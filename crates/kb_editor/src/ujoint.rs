//! The universal joint helper: a complete universal joint (61903, 3712c01, 575c01) on an axle,
//! written as a `UJOINT` helper whose anchor is the part with that axle, its free end bent about
//! the cross and, when it is on one, held by a second axle.
//!
//! ```text
//! 0 !KINEBRICK UJOINT BEGIN id=u1
//! 0 !KINEBRICK UJOINT part=61903 colour=71 center=0,0,0 shaft_a=0,0,1 pin_a=1,0,0 shaft_b=0,0,-1 pin_b=0,-1,0 bend=20,0
//! 0 !KINEBRICK UJOINT piece=62520 colour=16 at=0,0,0 follows=a
//! 0 !KINEBRICK UJOINT piece=62520 colour=16 at=0,0,0 turn=0,-1,0,-1,0,0,0,0,-1 follows=b
//! 0 !KINEBRICK UJOINT piece=62519 colour=16 at=0,0,0 follows=cross
//! 0 !KINEBRICK UJOINT end=p3 at=0,0,-20 turn=1,0,0,0,1,0,0,0,1
//! 0 !KINEBRICK UJOINT end=p4 at=0,0,10 axis=0,0,1
//! 0 !KINEBRICK GENERATED BEGIN hash=…
//! 1 71 … 62520.dat
//! 1 71 … 62520.dat
//! 1 71 … 62519.dat
//! 0 !KINEBRICK GENERATED END
//! 0 !KINEBRICK UJOINT END
//! ```
//!
//! - **Part:** the complete joint in its own frame, straight: the cross's centre, each end's shaft
//!   (pointing away from the centre) and the cross pin its fork holds, and the pieces it is drawn
//!   from, each going with end A, the cross or end B.
//! - **End A** (the first `end=`, with `turn=`): where the joint's own frame is, in the frame of
//!   the part whose axle end A is on. End A goes where that part goes.
//! - **Bend:** the cross turned about end A's pin by the first angle, then end B about the cross's
//!   other pin by the second (degrees). Together they point end B anywhere within [`MAX_BEND`] of
//!   straight on, as the real cross lets it.
//! - **End B** (an `end=` with `axis=`): a point on the axle end B is on and its direction, in that
//!   axle's part's frame. With one, the bend is worked out so end B points along that axle, which
//!   must pass through the cross's centre; `bend=` is then only what it was last.

use crate::band::{get, parse_v3, v3};
use crate::chain::snap;
use crate::helpers::{Generated, Helper};
use glam::{DAffine3, DMat3, DVec3};
use kb_ldraw::{ColorCode, Line, PartName, format_line};
use smol_str::SmolStr;

/// The wrapper word.
pub const WORD: &str = "UJOINT";
/// How far from straight on end B can point (radians, 45°): what the cross lets the forks turn
/// before they meet, and what the simulation couples ([`kb_connect`]'s U-joint mesh).
pub const MAX_BEND: f64 = std::f64::consts::FRAC_PI_4;
/// End B's axle passes this near the cross's centre to hold it (LDU).
pub const ON_AXLE: f64 = 3.0;

/// What a piece goes with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Follows {
    A,
    Cross,
    B,
}

#[derive(Debug, Clone, PartialEq)]
pub struct UPiece {
    pub part: SmolStr,
    /// 16: the joint's own colour.
    pub colour: u32,
    pub at: DVec3,
    pub turn: DMat3,
    pub follows: Follows,
}

/// Where the joint is on end A's axle: its own frame in that part's frame.
#[derive(Debug, Clone, PartialEq)]
pub struct EndA {
    pub id: SmolStr,
    pub at: DVec3,
    pub turn: DMat3,
}

/// The axle end B is on: a point on it and its direction, in its part's frame.
#[derive(Debug, Clone, PartialEq)]
pub struct EndB {
    pub id: SmolStr,
    pub at: DVec3,
    pub axis: DVec3,
}

#[derive(Debug, Clone, PartialEq)]
pub struct UJoint {
    /// The complete part, without `.dat`.
    pub part: SmolStr,
    pub colour: u32,
    /// The cross's centre, each end's shaft (unit, away from the centre) and the pin its fork
    /// holds, straight, in its own frame.
    pub center: DVec3,
    pub shaft_a: DVec3,
    pub pin_a: DVec3,
    pub shaft_b: DVec3,
    pub pin_b: DVec3,
    pub pieces: Vec<UPiece>,
    pub end_a: EndA,
    pub end_b: Option<EndB>,
    /// The cross about end A's pin, then end B about the cross's other pin (radians).
    pub bend: [f64; 2],
}

/// A 3×3 matrix as LDraw writes it, row by row.
fn m9(m: DMat3) -> String {
    let r = |x: f64| {
        let r = (x * 1e6).round() / 1e6;
        if r == 0.0 { 0.0 } else { r }
    };
    m.transpose().to_cols_array().iter().map(|&x| r(x).to_string()).collect::<Vec<_>>().join(",")
}

fn parse_m9(s: &str) -> Option<DMat3> {
    let v: Vec<f64> = s.split(',').map(|t| t.trim().parse().ok()).collect::<Option<_>>()?;
    let a: [f64; 9] = v.try_into().ok()?;
    Some(DMat3::from_cols_array(&a).transpose())
}

fn deg(r: f64) -> String {
    let d = (r.to_degrees() * 1000.0).round() / 1000.0;
    (if d == 0.0 { 0.0 } else { d }).to_string()
}

/// Turning about `axis` through `c` by `angle`.
fn about(c: DVec3, axis: DVec3, angle: f64) -> DAffine3 {
    DAffine3::from_translation(c) * DAffine3::from_axis_angle(axis, angle) * DAffine3::from_translation(-c)
}

impl UJoint {
    /// Reads the intent lines of a `UJOINT` helper.
    pub fn parse(intent: &[String]) -> Option<UJoint> {
        let head = intent.iter().find(|l| get(l, "part").is_some())?;
        let vec = |k: &str| parse_v3(get(head, k)?).map(DVec3::normalize_or_zero);
        let pieces = intent
            .iter()
            .filter_map(|l| {
                Some(UPiece {
                    part: get(l, "piece")?.into(),
                    colour: get(l, "colour")?.parse().ok()?,
                    at: parse_v3(get(l, "at")?)?,
                    turn: match get(l, "turn") {
                        Some(t) => parse_m9(t)?,
                        None => DMat3::IDENTITY,
                    },
                    follows: match get(l, "follows")? {
                        f if f.eq_ignore_ascii_case("a") => Follows::A,
                        f if f.eq_ignore_ascii_case("b") => Follows::B,
                        f if f.eq_ignore_ascii_case("cross") => Follows::Cross,
                        _ => return None,
                    },
                })
            })
            .collect();
        let end_a = intent
            .iter()
            .find_map(|l| Some(EndA { id: get(l, "end")?.into(), at: parse_v3(get(l, "at")?)?, turn: parse_m9(get(l, "turn")?)? }))?;
        let end_b = intent.iter().find_map(|l| {
            Some(EndB { id: get(l, "end")?.into(), at: parse_v3(get(l, "at")?)?, axis: parse_v3(get(l, "axis")?)?.normalize_or_zero() })
        });
        let bend = match get(head, "bend") {
            Some(b) => {
                let v: Vec<f64> = b.split(',').map(|t| t.trim().parse::<f64>().ok().map(f64::to_radians)).collect::<Option<_>>()?;
                [*v.first()?, *v.get(1)?]
            }
            None => [0.0, 0.0],
        };
        Some(UJoint {
            part: get(head, "part")?.into(),
            colour: get(head, "colour").and_then(|c| c.parse().ok()).unwrap_or(16),
            center: parse_v3(get(head, "center")?)?,
            shaft_a: vec("shaft_a")?,
            pin_a: vec("pin_a")?,
            shaft_b: vec("shaft_b")?,
            pin_b: vec("pin_b")?,
            pieces,
            end_a,
            end_b,
            bend,
        })
    }

    /// Its own frame in the model, end A's axle part posed at `anchor`.
    pub fn frame(&self, anchor: &DAffine3) -> DAffine3 {
        *anchor * DAffine3::from_mat3_translation(self.end_a.turn, self.end_a.at)
    }

    /// End B's shaft (own frame) at a bend.
    pub fn shaft_b_at(&self, bend: [f64; 2]) -> DVec3 {
        let ra = DMat3::from_axis_angle(self.pin_a, bend[0]);
        let pin_b = ra * self.pin_b;
        DMat3::from_axis_angle(pin_b, bend[1]) * ra * self.shaft_b
    }

    /// How far a bend points end B from straight on (radians).
    pub fn bent_by(&self, bend: [f64; 2]) -> f64 {
        self.shaft_b_at(bend).angle_between(self.shaft_b)
    }

    /// The bend that points end B's shaft along `d` (own frame, unit): the cross about end A's
    /// pin, then end B about the cross's other pin. More than [`MAX_BEND`] off straight is an
    /// error saying by how much.
    pub fn bend_to(&self, d: DVec3) -> Result<[f64; 2], String> {
        let d = d.normalize_or_zero();
        if d == DVec3::ZERO {
            return Err("its end has no direction".into());
        }
        let off = d.angle_between(self.shaft_b);
        if off > MAX_BEND + 1e-6 {
            return Err(format!("that is {:.0}° from straight; it bends {:.0}° at most", off.to_degrees(), MAX_BEND.to_degrees()));
        }
        // The cross's other pin, turned about end A's pin, must lie across `d`.
        let across = self.pin_a.cross(self.pin_b);
        let k = across.dot(d);
        let alpha =
            if k.abs() < 1e-12 { -self.pin_b.dot(d).signum() * std::f64::consts::FRAC_PI_2 } else { (-self.pin_b.dot(d) / k).atan() };
        let ra = DMat3::from_axis_angle(self.pin_a, alpha);
        let (shaft, pin) = (ra * self.shaft_b, (ra * self.pin_b).normalize());
        let beta = shaft.cross(d).dot(pin).atan2(shaft.dot(d));
        Ok([alpha, beta])
    }

    /// End B's axle `point`, `axis` (own frame) as a bend: the direction along the axle away
    /// from the centre, if the axle passes through the centre.
    pub fn bend_onto(&self, point: DVec3, axis: DVec3) -> Result<[f64; 2], String> {
        let w = axis.normalize_or_zero();
        let off = (self.center - point).reject_from_normalized(w).length();
        if off > ON_AXLE {
            return Err(format!("its axle passes {off:.1} LDU from the joint's centre"));
        }
        let d = if w.dot(self.shaft_b) >= 0.0 { w } else { -w };
        self.bend_to(d)
    }

    /// The bend it takes with its anchors at `anchors` (end B on its axle, or as written).
    pub fn bend_at(&self, anchors: &[DAffine3]) -> Result<[f64; 2], String> {
        let (Some(b), Some(pb)) = (&self.end_b, anchors.get(1)) else { return Ok(self.bend) };
        let frame = self.frame(anchors.first().ok_or("it has no anchor")?).inverse();
        let point = frame.transform_point3(pb.transform_point3(b.at));
        let axis = frame.matrix3 * (pb.matrix3 * b.axis);
        self.bend_onto(point, axis)
    }

    /// How end A, the cross and end B move from straight at a bend (own frame).
    pub fn moves(&self, bend: [f64; 2]) -> [DAffine3; 3] {
        let cross = about(self.center, self.pin_a, bend[0]);
        let pin_b = (cross.matrix3 * self.pin_b).normalize();
        [DAffine3::IDENTITY, cross, about(self.center, pin_b, bend[1]) * cross]
    }

    /// Each piece's colour, transform (in the frame `frame` is in) and part, bent by `bend`.
    pub fn posed(&self, frame: &DAffine3, bend: [f64; 2]) -> Vec<(u32, DAffine3, &str)> {
        let [_, cross, b] = self.moves(bend);
        self.pieces
            .iter()
            .map(|p| {
                let colour = if p.colour == 16 { self.colour } else { p.colour };
                let local = DAffine3::from_mat3_translation(p.turn, p.at);
                let m = match p.follows {
                    Follows::A => DAffine3::IDENTITY,
                    Follows::Cross => cross,
                    Follows::B => b,
                };
                (colour, *frame * m * local, p.part.as_str())
            })
            .collect()
    }

    /// The cross's centre in the model, its own frame at `frame`.
    pub fn centre(&self, frame: &DAffine3) -> DVec3 {
        frame.transform_point3(self.center)
    }
}

impl Helper for UJoint {
    fn word(&self) -> &str {
        WORD
    }

    fn intent(&self) -> Vec<String> {
        let mut out = vec![format!(
            "part={} colour={} center={} shaft_a={} pin_a={} shaft_b={} pin_b={} bend={},{}",
            self.part,
            self.colour,
            v3(self.center),
            v3(self.shaft_a),
            v3(self.pin_a),
            v3(self.shaft_b),
            v3(self.pin_b),
            deg(self.bend[0]),
            deg(self.bend[1])
        )];
        for p in &self.pieces {
            let follows = match p.follows {
                Follows::A => "a",
                Follows::Cross => "cross",
                Follows::B => "b",
            };
            let turn = if p.turn.abs_diff_eq(DMat3::IDENTITY, 1e-9) { String::new() } else { format!(" turn={}", m9(p.turn)) };
            out.push(format!("piece={} colour={} at={}{turn} follows={follows}", p.part, p.colour, v3(p.at)));
        }
        out.push(format!("end={} at={} turn={}", self.end_a.id, v3(self.end_a.at), m9(self.end_a.turn)));
        if let Some(b) = &self.end_b {
            out.push(format!("end={} at={} axis={}", b.id, v3(b.at), v3(b.axis)));
        }
        out
    }

    fn anchors(&self) -> Vec<SmolStr> {
        std::iter::once(self.end_a.id.clone()).chain(self.end_b.as_ref().map(|b| b.id.clone())).collect()
    }

    fn generate(&self, anchors: &[DAffine3]) -> Result<Generated, String> {
        let bend = self.bend_at(anchors)?;
        let frame = self.frame(anchors.first().ok_or("it has no anchor")?);
        let lines = self
            .posed(&frame, bend)
            .into_iter()
            .map(|(colour, xform, part)| {
                format_line(&Line::Ref { color: ColorCode(colour), xform: snap(xform), file: PartName::new(&format!("{part}.dat")) })
            })
            .collect();
        Ok(Generated { lines, files: Vec::new() })
    }
}

/// Reads a `UJOINT` helper (for [`crate::helpers::Kinds`]).
pub fn parse(intent: &[String]) -> Option<Box<dyn Helper>> {
    UJoint::parse(intent).map(|u| Box::new(u) as Box<dyn Helper>)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 61903 as the library draws it: two 3L ends (the second turned to face the first) and the
    /// centre, on an axle part `p1` with its own frame there.
    fn joint() -> UJoint {
        let turn_b = DMat3::from_cols_array(&[0.0, -1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0]).transpose();
        UJoint {
            part: "61903".into(),
            colour: 71,
            center: DVec3::ZERO,
            shaft_a: DVec3::Z,
            pin_a: DVec3::X,
            shaft_b: turn_b * DVec3::Z,
            pin_b: turn_b * DVec3::X,
            pieces: vec![
                UPiece { part: "62520".into(), colour: 16, at: DVec3::ZERO, turn: DMat3::IDENTITY, follows: Follows::A },
                UPiece { part: "62520".into(), colour: 16, at: DVec3::ZERO, turn: turn_b, follows: Follows::B },
                UPiece { part: "62519".into(), colour: 16, at: DVec3::ZERO, turn: DMat3::IDENTITY, follows: Follows::Cross },
            ],
            end_a: EndA { id: "p1".into(), at: DVec3::new(0.0, 0.0, 10.0), turn: DMat3::IDENTITY },
            end_b: None,
            bend: [0.0, 0.0],
        }
    }

    #[test]
    fn reads_back_what_it_writes() {
        let mut u = joint();
        u.bend = [0.3, -0.2];
        u.end_b = Some(EndB { id: "p2".into(), at: DVec3::new(0.0, 0.0, 5.0), axis: DVec3::Z });
        let back = UJoint::parse(&u.intent()).expect("reads");
        assert_eq!(back.pieces, u.pieces);
        assert_eq!(back.end_a, u.end_a);
        assert_eq!(back.end_b, u.end_b);
        assert!((back.bend[0] - 0.3).abs() < 1e-4 && (back.bend[1] + 0.2).abs() < 1e-4);
        assert!(back.shaft_b.abs_diff_eq(u.shaft_b, 1e-9) && back.pin_b.abs_diff_eq(u.pin_b, 1e-9));
    }

    #[test]
    fn bends_end_b_where_it_is_pointed() {
        let u = joint();
        for d in [DVec3::new(0.3, 0.0, -1.0), DVec3::new(0.0, 0.5, -1.0), DVec3::new(-0.4, 0.6, -1.0), DVec3::NEG_Z] {
            let d = d.normalize();
            let bend = u.bend_to(d).expect("within its bend");
            assert!(u.shaft_b_at(bend).abs_diff_eq(d, 1e-9), "{d}: {}", u.shaft_b_at(bend));
            // End B's piece goes there too: its own shaft (+Z) along `d`.
            let posed = u.posed(&DAffine3::IDENTITY, bend);
            assert!((posed[1].1.matrix3 * DVec3::Z).abs_diff_eq(d, 1e-9));
            // End A stays, and the cross stays on end A's pin.
            assert!(posed[0].1.abs_diff_eq(DAffine3::IDENTITY, 1e-12));
            assert!((posed[2].1.matrix3 * DVec3::X).abs_diff_eq(DVec3::X, 1e-9));
        }
    }

    #[test]
    fn does_not_bend_past_its_limit() {
        let u = joint();
        let err = u.bend_to(DVec3::new(1.0, 0.0, -0.5)).unwrap_err();
        assert!(err.contains("45°"), "{err}");
    }

    #[test]
    fn end_b_follows_its_axle() {
        let mut u = joint();
        // An axle through the centre, 30° off straight, held by part p2 at (0, 0, -40) turned
        // about X.
        let pb = DAffine3::from_translation(DVec3::new(0.0, 0.0, 10.0)) * DAffine3::from_rotation_x(0.0);
        let dir = DVec3::new(0.0, 30f64.to_radians().sin(), -30f64.to_radians().cos());
        u.end_b = Some(EndB { id: "p2".into(), at: dir * -30.0 - DVec3::new(0.0, 0.0, 10.0), axis: dir });
        let pa = DAffine3::from_translation(DVec3::new(0.0, 0.0, -10.0));
        let bend = u.bend_at(&[pa, pb]).expect("on its axle");
        assert!(u.shaft_b_at(bend).abs_diff_eq(dir, 1e-9));
        let g = u.generate(&[pa, pb]).expect("generates");
        assert_eq!(g.lines.len(), 3);
        // An axle beside the centre does not hold it.
        u.end_b.as_mut().unwrap().at += DVec3::X * 5.0;
        assert!(u.bend_at(&[pa, pb]).unwrap_err().contains("from the joint's centre"));
    }
}
