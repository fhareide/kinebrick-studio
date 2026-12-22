//! The shock absorber helper (plan `build-helpers.md` B2): a telescoping part fitted between two
//! pins, written as a `SPRING` helper whose anchors are the parts with the pins.
//!
//! ```text
//! 0 !KINEBRICK SPRING BEGIN id=s1
//! 0 !KINEBRICK SPRING part=41838 colour=71 a=0,0,0 b=0,110,0 pin=0,0,1 min=90 max=110 rest=110
//! 0 !KINEBRICK SPRING piece=4255 colour=16 at=0,0,0 follows=a
//! 0 !KINEBRICK SPRING piece=4254 colour=0 at=0,110,0 follows=b
//! 0 !KINEBRICK SPRING piece=41837 colour=494 at=0,56,0 follows=stretch length=44
//! 0 !KINEBRICK SPRING end=p3 at=0,0,10 axis=0,0,1
//! 0 !KINEBRICK SPRING end=p4 at=0,0,10 axis=0,0,1
//! 0 !KINEBRICK GENERATED BEGIN hash=…
//! 1 71 … 4255.dat
//! 1 0 … 4254.dat
//! 1 494 … 41837.dat
//! 0 !KINEBRICK GENERATED END
//! 0 !KINEBRICK SPRING END
//! ```
//!
//! - **Part:** the complete shock and its `Telescope` data (ends `a` and `b` at rest, each end's
//!   pin axis, the way end B slides, the stroke and the rest length, and the pieces it is drawn
//!   from), so the shock regenerates from its pins' poses alone. `pin_b=` and `slide=` are only
//!   written when they differ from end A's pin and the line a→b; `turn=` only for a turned piece.
//! - **Ends:** a point on each pin's axis, level with the shock's hole (or the mouth of a hole
//!   along the shock), and the pin's axis, in that pin's part's frame. End A takes the cylinder,
//!   end B the rod. With both ends along the shock (studs), end A also keeps `roll=`: where the
//!   shock's own [`Shock::roll_ref`] points.
//! - **Pose:** end B slides until the holes are as far apart as the pins, and the shock lies with
//!   its holes on them, turned about its line by an end whose pin is across it. The pieces that
//!   follow an end go with it; the spring is scaled along the slide to span what is left.

use crate::band::{get, parse_v3, v3};
use crate::chain::snap;
use crate::helpers::{Generated, Helper};
use glam::{DAffine3, DMat3, DVec3};
use kb_ldraw::{ColorCode, Line, PartName, format_line};
use smol_str::SmolStr;

/// The wrapper word.
pub const WORD: &str = "SPRING";
/// A fitted length may be outside the stroke by this much (LDU, placement slop).
pub const SLOP: f64 = 0.5;
/// The two pins may differ in direction by this much (radians, about 3°).
const PARALLEL: f64 = 0.05;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Follows {
    A,
    B,
    /// Scaled along the slide; `length` at rest along its own Y. With its own Y away from end B
    /// its origin is on end B's side and goes with it (a pump's spring under its piston).
    Stretch(f64),
}

#[derive(Debug, Clone, PartialEq)]
pub struct Piece {
    pub part: SmolStr,
    /// 16: the shock's own colour.
    pub colour: u32,
    pub at: DVec3,
    /// Its turn in the complete part (the identity for most).
    pub turn: DMat3,
    pub follows: Follows,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ShockEnd {
    /// The pin part's `!KINEBRICK ID`.
    pub id: SmolStr,
    /// A point on the pin's axis level with the shock's hole, and the axis, in its part's frame.
    pub at: DVec3,
    pub axis: DVec3,
    /// With no pin across the shock: where its [`Shock::roll_ref`] points, in the same frame.
    pub roll: Option<DVec3>,
    /// The only end (a hand pump's base, its knob free): the way the shock runs from it to end
    /// B, in the same frame. It then rests at its rest length.
    pub along: Option<DVec3>,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Shock {
    /// The complete part, without `.dat`.
    pub part: SmolStr,
    pub colour: u32,
    /// Its ends at rest in its own frame, end A's and end B's pin axes, the way end B slides out
    /// (unit), the stroke and the rest length.
    pub a: DVec3,
    pub b: DVec3,
    pub pin: DVec3,
    pub pin_b: DVec3,
    pub slide: DVec3,
    pub min: f64,
    pub max: f64,
    pub rest: f64,
    pub pieces: Vec<Piece>,
    /// Whether it springs back to rest ([`Shock::springs`]).
    pub spring: bool,
    /// A linear actuator: its input piece's part and the lead (LDU end B slides out per turn of
    /// the input, right-handed about the slide). It has no spring and holds where it is.
    pub screw: Option<(SmolStr, f64)>,
    pub ends: Vec<ShockEnd>,
}

/// Where a shock goes between its pins.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ShockFit {
    /// The world ends (hole centres) and the length between them.
    pub a: DVec3,
    pub b: DVec3,
    pub length: f64,
    /// How far end B is slid out from rest (negative: in).
    pub slide: f64,
    /// The shock's frame: its own `a` maps to `a`, its ends at that slide onto the line between
    /// the world ends.
    pub frame: DAffine3,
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

impl Shock {
    /// Reads the intent lines of a `SPRING` helper.
    pub fn parse(intent: &[String]) -> Option<Shock> {
        let head = intent.iter().find(|l| get(l, "part").is_some())?;
        let num = |k: &str| get(head, k)?.parse::<f64>().ok();
        let pieces: Vec<Piece> = intent
            .iter()
            .filter_map(|l| {
                Some(Piece {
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
                        f if f.eq_ignore_ascii_case("stretch") => {
                            Follows::Stretch(get(l, "length")?.parse().ok().filter(|v: &f64| *v > 0.0)?)
                        }
                        _ => return None,
                    },
                })
            })
            .collect();
        let ends = intent
            .iter()
            .filter_map(|l| {
                Some(ShockEnd {
                    id: get(l, "end")?.into(),
                    at: parse_v3(get(l, "at")?)?,
                    axis: parse_v3(get(l, "axis")?)?.normalize_or_zero(),
                    roll: get(l, "roll").and_then(parse_v3).map(DVec3::normalize_or_zero),
                    along: get(l, "along").and_then(parse_v3).map(DVec3::normalize_or_zero),
                })
            })
            .collect();
        let (a, b) = (parse_v3(get(head, "a")?)?, parse_v3(get(head, "b")?)?);
        let pin = parse_v3(get(head, "pin")?)?.normalize_or_zero();
        let stretched = pieces.iter().any(|p: &Piece| matches!(p.follows, Follows::Stretch(_)));
        let spring = match get(head, "spring") {
            Some(v) => v.eq_ignore_ascii_case("yes"),
            None => stretched,
        };
        Some(Shock {
            part: get(head, "part")?.into(),
            colour: get(head, "colour").and_then(|c| c.parse().ok()).unwrap_or(16),
            a,
            b,
            pin,
            pin_b: get(head, "pin_b").and_then(parse_v3).map_or(pin, DVec3::normalize_or_zero),
            slide: get(head, "slide").and_then(parse_v3).unwrap_or(b - a).normalize_or_zero(),
            min: num("min")?,
            max: num("max")?,
            rest: num("rest")?,
            pieces,
            spring,
            screw: get(head, "screw").zip(get(head, "lead").and_then(|l| l.parse::<f64>().ok())).map(|(p, l)| (p.into(), l)),
            ends,
        })
    }

    /// Whether it springs back to rest: by default when a piece is stretched (a damper alone, or
    /// a pump without its spring, slides free), or with a spring inside it that isn't drawn.
    pub fn springs(&self) -> bool {
        self.spring
    }

    fn stretched(&self) -> bool {
        self.pieces.iter().any(|p| matches!(p.follows, Follows::Stretch(_)))
    }

    /// How far end B slides out from rest for its holes to be `length` apart (`None`: they
    /// can't come that close).
    pub fn slide_at(&self, length: f64) -> Option<f64> {
        let d = self.b - self.a;
        let k = d.dot(self.slide);
        let disc = k * k - d.length_squared() + length * length;
        (disc >= 0.0).then(|| disc.sqrt() - k)
    }

    /// The direction across the shock that end A's `roll` keeps, when neither pin is across it.
    pub fn roll_ref(&self) -> DVec3 {
        self.slide.any_orthonormal_vector()
    }

    /// Whether `p` (one of its pin axes) is across the shock at rest, not along it.
    fn across(&self, p: DVec3) -> bool {
        p.reject_from_normalized((self.b - self.a).normalize_or(self.slide)).length() > 0.5
    }

    /// The shock between pins posed at `poses` (in [`Shock::ends`] order).
    pub fn fit(&self, poses: &[DAffine3]) -> Result<ShockFit, String> {
        if let ([ea], [pa]) = (&self.ends[..], poses) {
            return self.fit_free(ea, pa);
        }
        let [ea, eb] = &self.ends[..] else { return Err("a shock needs two ends".into()) };
        let [pa, pb] = poses else { return Err("a shock needs two ends".into()) };
        let (a, b) = (pa.transform_point3(ea.at), pb.transform_point3(eb.at));
        let wa = (pa.matrix3 * ea.axis).normalize_or_zero();
        let wb = (pb.matrix3 * eb.axis).normalize_or_zero();
        self.fit_between(ea, pa, a, b, wa, wb)
    }

    /// Whether it has one end only (its end B free: a hand pump's knob).
    pub fn free(&self) -> bool {
        self.ends.len() == 1
    }

    /// The shock on its one pin, end B free at its rest length along [`ShockEnd::along`].
    fn fit_free(&self, ea: &ShockEnd, pa: &DAffine3) -> Result<ShockFit, String> {
        let along = ea.along.map(|d| (pa.matrix3 * d).normalize_or_zero()).filter(|d| *d != DVec3::ZERO);
        let along = along.ok_or("its free end has no way to point")?;
        let a = pa.transform_point3(ea.at);
        let wa = (pa.matrix3 * ea.axis).normalize_or_zero();
        self.fit_between(ea, pa, a, a + along * self.rest, wa, wa)
    }

    /// A free shock ([`Shock::free`]) on its pin posed at `pa`, its end B's hole at `b` (world):
    /// where its knob has slid to.
    pub fn fit_to(&self, pa: &DAffine3, b: DVec3) -> Result<ShockFit, String> {
        let [ea] = &self.ends[..] else { return Err("not a shock with one end".into()) };
        let a = pa.transform_point3(ea.at);
        let wa = (pa.matrix3 * ea.axis).normalize_or_zero();
        self.fit_between(ea, pa, a, b, wa, wa)
    }

    /// The shock with its holes at `a` and `b` (world), its pins' axes `wa` and `wb`.
    fn fit_between(&self, ea: &ShockEnd, pa: &DAffine3, a: DVec3, b: DVec3, wa: DVec3, wb: DVec3) -> Result<ShockFit, String> {
        if wa == DVec3::ZERO || wb == DVec3::ZERO {
            return Err("its pins have no axis".into());
        }
        let length = a.distance(b);
        let y = (b - a).normalize_or_zero();
        let Some(slide) = self.slide_at(length) else {
            return Err(format!("its pins are {:.1} LDU too close for its stroke", self.min - length));
        };
        let ly = (self.b + self.slide * slide - self.a).normalize_or_zero();
        if y == DVec3::ZERO || ly == DVec3::ZERO {
            return Err("its pins are on one point".into());
        }
        // Turned about its line by a pin across it (end A's first), else by end A's roll.
        let (lz, z) = if self.across(self.pin) {
            (self.pin, wa)
        } else if self.across(self.pin_b) {
            (self.pin_b, wb)
        } else {
            let roll = ea.roll.map(|r| pa.matrix3 * r).ok_or("it has no roll to keep")?;
            (self.roll_ref(), roll)
        };
        let lz = lz.reject_from_normalized(ly).normalize_or_zero();
        let z = z.reject_from_normalized(y);
        if lz == DVec3::ZERO || z.length() < 0.5 {
            return Err("its pins are not across the shock".into());
        }
        let z = z.normalize();
        // The shock's own axes (along it, across it, and the third) onto the world's.
        let own = DMat3::from_cols(ly.cross(lz), ly, lz);
        let world = DMat3::from_cols(y.cross(z), y, z);
        let r = world * own.transpose();
        // Both pins as the shock holds them: parallel to its holes' axes.
        let off = |p: DVec3, w: DVec3| {
            let q = (r * p).normalize();
            q.angle_between(w).min(q.angle_between(-w)) > PARALLEL
        };
        if off(self.pin, wa) || off(self.pin_b, wb) {
            let both = self.across(self.pin) && self.across(self.pin_b);
            return Err(if both { "its two pins are not parallel" } else { "its pins are not in line with it" }.into());
        }
        let frame = DAffine3::from_mat3_translation(r, a - r * self.a);
        Ok(ShockFit { a, b, length, slide, frame })
    }

    /// Whether a length is within the stroke (with [`SLOP`]); otherwise by how much it is out
    /// (negative: too short).
    pub fn out_of_stroke(&self, length: f64) -> Option<f64> {
        if length < self.min - SLOP {
            Some(length - self.min)
        } else if length > self.max + SLOP {
            Some(length - self.max)
        } else {
            None
        }
    }

    /// Each piece's colour and transform at a fit.
    pub fn posed(&self, fit: &ShockFit) -> Vec<(u32, DAffine3, &str)> {
        let u = self.slide;
        self.pieces
            .iter()
            .map(|p| {
                let colour = if p.colour == 16 { self.colour } else { p.colour };
                let local = match p.follows {
                    Follows::A => DAffine3::from_mat3_translation(p.turn, p.at),
                    Follows::B => DAffine3::from_mat3_translation(p.turn, p.at + u * fit.slide),
                    Follows::Stretch(length) => {
                        // Scaled along the slide from its foot, which stays with end A or goes
                        // with end B.
                        let k = (length + fit.slide).max(1.0) / length;
                        let scale = DMat3::IDENTITY + (k - 1.0) * outer(u, u);
                        let foot = if (p.turn * DVec3::Y).dot(u) < 0.0 { p.at + u * fit.slide } else { p.at };
                        DAffine3::from_mat3_translation(scale * p.turn, foot)
                    }
                };
                (colour, fit.frame * local, p.part.as_str())
            })
            .collect()
    }
}

fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}

impl Helper for Shock {
    fn word(&self) -> &str {
        WORD
    }

    fn intent(&self) -> Vec<String> {
        let mut head = format!("part={} colour={} a={} b={} pin={}", self.part, self.colour, v3(self.a), v3(self.b), v3(self.pin));
        if !self.pin_b.abs_diff_eq(self.pin, 1e-9) {
            head += &format!(" pin_b={}", v3(self.pin_b));
        }
        if !self.slide.abs_diff_eq((self.b - self.a).normalize_or_zero(), 1e-9) {
            head += &format!(" slide={}", v3(self.slide));
        }
        head += &format!(" min={} max={} rest={}", self.min, self.max, self.rest);
        if self.spring != self.stretched() {
            head += if self.spring { " spring=yes" } else { " spring=no" };
        }
        if let Some((piece, lead)) = &self.screw {
            head += &format!(" screw={piece} lead={lead}");
        }
        let mut out = vec![head];
        for p in &self.pieces {
            let follows = match p.follows {
                Follows::A => "follows=a".to_string(),
                Follows::B => "follows=b".to_string(),
                Follows::Stretch(l) => format!("follows=stretch length={l}"),
            };
            let turn = if p.turn.abs_diff_eq(DMat3::IDENTITY, 1e-9) { String::new() } else { format!(" turn={}", m9(p.turn)) };
            out.push(format!("piece={} colour={} at={}{turn} {follows}", p.part, p.colour, v3(p.at)));
        }
        for e in &self.ends {
            let roll = e.roll.map_or(String::new(), |r| format!(" roll={}", v3(r)));
            let along = e.along.map_or(String::new(), |r| format!(" along={}", v3(r)));
            out.push(format!("end={} at={} axis={}{roll}{along}", e.id, v3(e.at), v3(e.axis)));
        }
        out
    }

    fn anchors(&self) -> Vec<SmolStr> {
        self.ends.iter().map(|e| e.id.clone()).collect()
    }

    fn moved_to(&self, parts: &[DAffine3], anchors: &[DAffine3]) -> Option<Box<dyn Helper>> {
        // Its holes where the moved pieces put them: end A's with the first piece on end A, end
        // B's with the first on end B.
        let hole = |follows: Follows, p: DVec3| {
            let k = self.pieces.iter().position(|q| q.follows == follows)?;
            let piece = &self.pieces[k];
            let frame = *parts.get(k)? * DAffine3::from_mat3_translation(piece.turn, piece.at).inverse();
            Some(frame.transform_point3(p))
        };
        let holes = [hole(Follows::A, self.a)?, hole(Follows::B, self.b)?];
        // Each end slides along its pin to level with its hole (off the pin it can't go). The
        // ends are taken as the end A and end B pieces put them; with both moved alike, that is
        // the move along the pins.
        let mut ends = self.ends.clone();
        for ((e, pose), h) in ends.iter_mut().zip(anchors).zip(holes) {
            let (o, w) = (pose.transform_point3(e.at), (pose.matrix3 * e.axis).normalize_or_zero());
            e.at = pose.inverse().transform_point3(o + w * (h - o).dot(w));
        }
        // Even unchanged: the pieces are laid out again on its pins (a piece moved alone, or off
        // them, goes back).
        Some(Box::new(Shock { ends, ..self.clone() }))
    }

    fn generate(&self, anchors: &[DAffine3]) -> Result<Generated, String> {
        let fit = self.fit(anchors)?;
        if let Some(by) = self.out_of_stroke(fit.length) {
            let how = if by < 0.0 { "too close" } else { "too far apart" };
            return Err(format!("its pins are {:.1} LDU {how} for its stroke", by.abs()));
        }
        let lines = self
            .posed(&fit)
            .into_iter()
            .map(|(colour, xform, part)| {
                format_line(&Line::Ref { color: ColorCode(colour), xform: snap(xform), file: PartName::new(&format!("{part}.dat")) })
            })
            .collect();
        Ok(Generated { lines, files: Vec::new() })
    }
}

/// Reads a `SPRING` helper (for [`crate::helpers::Kinds`]).
pub fn parse(intent: &[String]) -> Option<Box<dyn Helper>> {
    Shock::parse(intent).map(|s| Box::new(s) as Box<dyn Helper>)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn piece(part: &str, colour: u32, at: DVec3, follows: Follows) -> Piece {
        Piece { part: part.into(), colour, at, turn: DMat3::IDENTITY, follows }
    }

    fn end(id: &str) -> ShockEnd {
        ShockEnd { id: id.into(), at: DVec3::ZERO, axis: DVec3::Z, roll: None, along: None }
    }

    /// The 6.5L shock 41838 between two pins along Z, end A at the origin.
    fn shock(b: DVec3) -> (Shock, [DAffine3; 2]) {
        let s = Shock {
            part: "41838".into(),
            colour: 71,
            a: DVec3::ZERO,
            b: DVec3::new(0.0, 110.0, 0.0),
            pin: DVec3::Z,
            pin_b: DVec3::Z,
            slide: DVec3::Y,
            min: 90.0,
            max: 110.0,
            rest: 110.0,
            pieces: vec![
                piece("4255", 16, DVec3::ZERO, Follows::A),
                piece("4254", 0, DVec3::new(0.0, 110.0, 0.0), Follows::B),
                piece("41837", 494, DVec3::new(0.0, 56.0, 0.0), Follows::Stretch(44.0)),
            ],
            spring: true,
            screw: None,
            ends: vec![end("p1"), end("p2")],
        };
        (s, [DAffine3::IDENTITY, DAffine3::from_translation(b)])
    }

    #[test]
    fn at_rest_the_pieces_are_the_complete_part() {
        let (s, poses) = shock(DVec3::new(0.0, 110.0, 0.0));
        let fit = s.fit(&poses).unwrap();
        let posed = s.posed(&fit);
        for ((_, x, _), p) in posed.iter().zip(&s.pieces) {
            assert!(x.abs_diff_eq(DAffine3::from_translation(p.at), 1e-9), "{x:?}");
        }
        assert_eq!(posed[0].0, 71, "16 takes the shock's colour");
        assert_eq!(posed[2].0, 494);
    }

    #[test]
    fn a_shock_one_stud_short_of_rest_fits_and_its_spring_shortens() {
        // Pins 90 LDU apart along X: the shock lies along X, fully in.
        let (s, poses) = shock(DVec3::new(90.0, 0.0, 0.0));
        let fit = s.fit(&poses).unwrap();
        assert!((fit.length - 90.0).abs() < 1e-9);
        assert!((fit.slide + 20.0).abs() < 1e-9);
        assert!(s.out_of_stroke(fit.length).is_none());
        let posed = s.posed(&fit);
        // The rod's hole is on pin B; the spring is 24 long along X, from 56 out.
        assert!(posed[1].1.transform_point3(DVec3::ZERO).abs_diff_eq(DVec3::new(90.0, 0.0, 0.0), 1e-9));
        let spring = posed[2].1;
        assert!(spring.transform_point3(DVec3::ZERO).abs_diff_eq(DVec3::new(56.0, 0.0, 0.0), 1e-9));
        assert!(spring.transform_point3(DVec3::new(0.0, 44.0, 0.0)).abs_diff_eq(DVec3::new(80.0, 0.0, 0.0), 1e-9));
        // Its holes keep their axis along the pins.
        assert!(posed[0].1.matrix3.z_axis.abs_diff_eq(DVec3::Z, 1e-9));
        assert!(s.generate(&poses).is_ok());
    }

    #[test]
    fn out_of_reach_says_by_how_much() {
        let (s, poses) = shock(DVec3::new(0.0, 125.0, 0.0));
        let e = s.generate(&poses).unwrap_err();
        assert!(e.contains("15.0 LDU too far apart"), "{e}");
        let (s, poses) = shock(DVec3::new(0.0, 80.0, 0.0));
        assert!(s.generate(&poses).unwrap_err().contains("10.0 LDU too close"));
        // Crossed pins don't take a shock.
        let mut s = s;
        s.ends[1].axis = DVec3::X;
        assert!(s.fit(&poses).unwrap_err().contains("not parallel"));
    }

    #[test]
    fn moved_along_its_pins_it_stays_there_and_a_piece_moved_alone_goes_back() {
        // Pins along Z, 100 apart along X: the shock lies along X. Its parts moved 10 along the
        // pins (Z) stay there; its ends slide along them.
        let (s, poses) = shock(DVec3::new(100.0, 0.0, 0.0));
        let parts: Vec<DAffine3> = s.posed(&s.fit(&poses).unwrap()).into_iter().map(|(_, x, _)| x).collect();
        let along = DAffine3::from_translation(DVec3::new(0.0, 0.0, 10.0));
        let moved: Vec<DAffine3> = parts.iter().map(|x| along * *x).collect();
        let h = s.moved_to(&moved, &poses).unwrap();
        let g = h.generate(&poses).unwrap();
        let again = Shock::parse(&h.intent()).unwrap();
        assert!(again.ends.iter().all(|e| (e.at.z - 10.0).abs() < 1e-9), "{:?}", again.ends);
        assert_eq!(g.lines, s.generate(&poses.map(|p| along * p)).unwrap().lines, "laid out where they were moved");
        // The rod moved alone, off the pin's line: laid out as before.
        let mut alone = parts.clone();
        alone[1] = DAffine3::from_translation(DVec3::new(0.0, 15.0, 0.0)) * alone[1];
        let h = s.moved_to(&alone, &poses).unwrap();
        assert_eq!(h.generate(&poses).unwrap().lines, s.generate(&poses).unwrap().lines);
    }

    #[test]
    fn the_intent_reads_back() {
        let (mut s, _) = shock(DVec3::ZERO);
        assert_eq!(Shock::parse(&s.intent()).unwrap(), s);
        // A linear actuator: no spring, a screw.
        let mut a = s.clone();
        a.pieces.pop();
        a.spring = false;
        a.screw = Some(("92695".into(), 3.0379746835443036));
        assert!(a.intent()[0].contains("screw=92695 lead=3.0379746835443036"), "{:?}", a.intent());
        assert_eq!(Shock::parse(&a.intent()).unwrap(), a);
        // With an end beside the line, an axle end, a turned piece and a roll.
        s.a = DVec3::new(-20.0, 30.0, 0.0);
        s.b = DVec3::new(0.0, 210.0, 0.0);
        s.rest = s.a.distance(s.b);
        s.pin_b = DVec3::Y;
        s.slide = DVec3::Y;
        s.pieces[1].turn = DMat3::from_cols(DVec3::Z, DVec3::Y, -DVec3::X);
        s.ends[0].roll = Some(DVec3::X);
        let text = s.intent();
        assert!(text[0].contains("pin_b=0,1,0") && text[0].contains("slide=0,1,0"), "{text:?}");
        assert_eq!(Shock::parse(&text).unwrap(), s);
    }

    #[test]
    fn an_end_beside_the_line_slides_along_the_rod() {
        // As the 11L shock 65151: end A's hole 20 beside the rod's line, end B on it, sliding
        // along Y.
        let (mut s, _) = shock(DVec3::ZERO);
        s.a = DVec3::new(-20.0, 30.0, 0.0);
        s.b = DVec3::new(0.0, 210.0, 0.0);
        s.slide = DVec3::Y;
        s.rest = s.a.distance(s.b);
        s.min = DVec3::new(20.0, 140.0, 0.0).length();
        s.max = s.rest;
        // End B pulled 30 in: the holes are as far apart as that makes them.
        let want = DVec3::new(20.0, 150.0, 0.0).length();
        let poses = [DAffine3::IDENTITY, DAffine3::from_translation(DVec3::new(want, 0.0, 0.0))];
        let fit = s.fit(&poses).unwrap();
        assert!((fit.slide + 30.0).abs() < 1e-9, "{}", fit.slide);
        // The cylinder's hole lands on pin A, the rod's (slid in with the rod) on pin B.
        assert!(fit.frame.transform_point3(s.a).abs_diff_eq(DVec3::ZERO, 1e-9));
        let rod = s.posed(&fit)[1].1;
        assert!(rod.transform_point3(DVec3::ZERO).abs_diff_eq(fit.frame.transform_point3(DVec3::new(0.0, 80.0, 0.0)), 1e-9));
        let rod_hole = fit.frame.transform_point3(s.b + s.slide * fit.slide);
        assert!(rod_hole.abs_diff_eq(DVec3::new(want, 0.0, 0.0), 1e-9), "{rod_hole}");
        assert!(s.generate(&poses).is_ok());
    }

    #[test]
    fn an_axle_end_lines_the_shock_up_with_its_axle() {
        // As the 9L shocks: end A an axle hole along the shock, end B a pin hole across it.
        let (mut s, _) = shock(DVec3::ZERO);
        s.pin = DVec3::NEG_Y;
        s.pin_b = DVec3::Z;
        // An axle along X at the origin, a pin along Z 100 out along X: it fits.
        let mut ends = [end("p1"), end("p2")];
        ends[0].axis = DVec3::X;
        s.ends = ends.to_vec();
        let poses = [DAffine3::IDENTITY, DAffine3::from_translation(DVec3::new(100.0, 0.0, 0.0))];
        let fit = s.fit(&poses).unwrap();
        assert!((fit.slide + 10.0).abs() < 1e-9);
        assert!((fit.frame.matrix3 * DVec3::Y).abs_diff_eq(DVec3::X, 1e-9));
        // The pin off the axle's line: not in line.
        let poses = [DAffine3::IDENTITY, DAffine3::from_translation(DVec3::new(80.0, 60.0, 0.0))];
        assert!(s.fit(&poses).unwrap_err().contains("not in line"), "{:?}", s.fit(&poses));
    }

    #[test]
    fn studs_at_both_ends_keep_the_roll() {
        let (mut s, _) = shock(DVec3::ZERO);
        s.pin = DVec3::Y;
        s.pin_b = DVec3::Y;
        let mut ends = [end("p1"), end("p2")];
        ends[0].axis = DVec3::Y;
        ends[1].axis = DVec3::Y;
        s.ends = ends.to_vec();
        let poses = [DAffine3::IDENTITY, DAffine3::from_translation(DVec3::new(0.0, 100.0, 0.0))];
        assert!(s.fit(&poses).unwrap_err().contains("roll"));
        let turned = DAffine3::from_rotation_y(0.5);
        s.ends[0].roll = Some(s.roll_ref());
        let fit = s.fit(&[turned, DAffine3::from_translation(DVec3::new(0.0, 100.0, 0.0))]).unwrap();
        assert!((fit.frame.matrix3 * s.roll_ref()).abs_diff_eq(turned.matrix3 * s.roll_ref(), 1e-9));
    }

    #[test]
    fn a_turned_piece_keeps_its_turn() {
        let (mut s, poses) = shock(DVec3::new(0.0, 100.0, 0.0));
        let turn = DMat3::from_cols(DVec3::Z, DVec3::Y, -DVec3::X);
        s.pieces[2].turn = turn;
        let fit = s.fit(&poses).unwrap();
        let spring = s.posed(&fit)[2].1;
        // Scaled along the slide after its turn: its own Y still runs up the shock, shorter.
        assert!((spring.matrix3 * DVec3::X).abs_diff_eq(turn * DVec3::X, 1e-9));
        assert!((spring.matrix3 * DVec3::Y).abs_diff_eq(DVec3::Y * (34.0 / 44.0), 1e-9));
        assert!(s.springs());
        // A damper alone slides free; one with its spring inside says so.
        s.pieces.pop();
        s.spring = false;
        assert_eq!(Shock::parse(&s.intent()).unwrap(), s);
        s.spring = true;
        assert!(s.intent()[0].contains("spring=yes"));
        assert_eq!(Shock::parse(&s.intent()).unwrap(), s);
    }

    #[test]
    fn a_shock_with_one_end_rests_at_its_rest_length_the_way_it_points() {
        let (mut s, _) = shock(DVec3::ZERO);
        // On its one pin, its free end pointing along +X.
        s.ends = vec![ShockEnd { along: Some(DVec3::X), ..end("p1") }];
        assert!(s.free());
        let fit = s.fit(&[DAffine3::IDENTITY]).unwrap();
        assert!(fit.b.distance(DVec3::new(110.0, 0.0, 0.0)) < 1e-9, "{}", fit.b);
        assert!(fit.slide.abs() < 1e-9);
        // Its pin's part turned a quarter about Z: it turns with it.
        let turned = DAffine3::from_rotation_z(std::f64::consts::FRAC_PI_2);
        assert!(s.fit(&[turned]).unwrap().b.distance(DVec3::new(0.0, 110.0, 0.0)) < 1e-9);
        // Its knob pushed 15 in.
        let pushed = s.fit_to(&DAffine3::IDENTITY, DVec3::new(95.0, 0.0, 0.0)).unwrap();
        assert!((pushed.slide + 15.0).abs() < 1e-9, "{}", pushed.slide);
        // Written and read back with its way.
        let again = Shock::parse(&s.intent()).unwrap();
        assert_eq!(again.ends, s.ends);
        assert_eq!(s.generate(&[DAffine3::IDENTITY]).unwrap().lines.len(), 3);
    }
}
