//! The rubber band helper (plan `build-helpers.md` B4): a round belt stretched round two or more
//! pulley grooves, written as a `BAND` helper whose anchors are the pulleys.
//!
//! ```text
//! 0 !KINEBRICK BAND BEGIN id=b1
//! 0 !KINEBRICK BAND part=85545 colour=0 length=204.204 thickness=2.031 stretch=1.5 file=kb-b1.dat
//! 0 !KINEBRICK BAND pulley=p3 r=38 at=0,0,0 axis=0,0,1 side=in
//! 0 !KINEBRICK BAND pulley=p4 r=6.75 at=0,0,0 axis=0,0,1 side=in
//! 0 !KINEBRICK GENERATED BEGIN hash=…
//! 1 0 0 0 0 1 0 0 0 1 0 0 0 1 kb-b1.dat
//! 0 !KINEBRICK GENERATED END
//! 0 !KINEBRICK BAND END
//! ```
//!
//! - **Path:** the pulleys round their centroid, as a chain's wheels ([`crate::chain`]), on
//!   circles at the groove radius plus the belt's thickness (its centreline in the groove).
//! - **Shape:** a tube swept along the path, written as an embedded MPD member (`file=`) whose
//!   header names the belt part, so other tools show it stretched and know what it is.
//! - **Stretch:** the path length over the belt's own length. Over `stretch` the belt is
//!   overstretched, under 1 it is slack; the app says so, the helper draws it anyway.
//! - **Mode:** `mode=belt` turns its pulleys together, `mode=spring` pulls its anchors together
//!   (plan `mechanism-coverage.md` phase 5); without one the simulation decides from the anchors:
//!   a belt when two or more of them turn freely, else a spring.

use crate::chain::{OFF_PLANE, Side};
use crate::helpers::{Generated, Helper};
use glam::{DAffine3, DVec3};
use kb_connect::{ChainPath, PathWheel};
use kb_math::det::Det;
use smol_str::SmolStr;

/// The wrapper word.
pub const WORD: &str = "BAND";
/// Pulley axes may differ by this much (radians, about 2°).
const PARALLEL: f64 = 0.035;
/// How far a band's grooves may be offset along their axles per LDU of its span (about 8°).
pub const SLANT: f64 = 0.14;
/// Segments per pulley circle for the path (smooth arcs).
const ARC_SEGMENTS: f64 = 512.0;
/// Most the tube's centreline is sampled apart (LDU), and the vertices round its section.
const SAMPLE: f64 = 3.0;
const SIDES: usize = 8;

#[derive(Debug, Clone, PartialEq)]
pub struct BandPulley {
    /// The pulley part's `!KINEBRICK ID`.
    pub id: SmolStr,
    /// Groove radius (LDU).
    pub r: f64,
    /// Groove centre and axis in the part's frame.
    pub at: DVec3,
    pub axis: DVec3,
    pub side: Side,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Band {
    /// The belt part, without `.dat`.
    pub part: SmolStr,
    pub colour: u32,
    /// The belt's own centreline length and cross-section radius (LDU).
    pub length: f64,
    pub thickness: f64,
    /// Most it may be stretched (factor of its length).
    pub stretch: f64,
    /// The embedded member holding its shape (`kb-b1.dat`).
    pub file: SmolStr,
    pub pulleys: Vec<BandPulley>,
    /// How it works, when set by hand (`mode=`); `None`: decided from its anchors.
    pub mode: Option<BandMode>,
}

/// What a band does: turns its pulleys together, or pulls its anchors together.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BandMode {
    Belt,
    Spring,
}

impl BandMode {
    pub fn word(self) -> &'static str {
        match self {
            BandMode::Belt => "belt",
            BandMode::Spring => "spring",
        }
    }

    pub fn parse(s: &str) -> Option<BandMode> {
        [BandMode::Belt, BandMode::Spring].into_iter().find(|m| m.word().eq_ignore_ascii_case(s))
    }
}

/// A band laid out round its pulleys.
#[derive(Debug, Clone)]
pub struct BandLayout {
    /// Its centreline, sampled closely round the loop (closed: the last point runs to the first),
    /// and at each sample a direction across it (for the tube's section).
    pub points: Vec<DVec3>,
    pub ups: Vec<DVec3>,
    /// The centreline's length (LDU).
    pub length: f64,
    /// Path length over the belt's length.
    pub stretch: f64,
    /// Each pulley's axis (in [`Band::pulleys`] order), turned so that the belt turns them
    /// together about these at the groove ratio. Flat, they are all the band's normal (a pulley
    /// the band runs against turns the other way, by its side); twisted, each its own.
    pub axes: Vec<DVec3>,
    /// The band twists between two pulleys that aren't parallel.
    pub twisted: bool,
}

pub(crate) fn v3(v: DVec3) -> String {
    let r = |x: f64| {
        let r = (x * 1e6).round() / 1e6;
        if r == 0.0 { 0.0 } else { r }
    };
    format!("{},{},{}", r(v.x), r(v.y), r(v.z))
}

pub(crate) fn parse_v3(s: &str) -> Option<DVec3> {
    let mut it = s.split(',').map(|t| t.trim().parse::<f64>().ok());
    let v = DVec3::new(it.next()??, it.next()??, it.next()??);
    it.next().is_none().then_some(v)
}

pub(crate) fn get<'a>(line: &'a str, key: &str) -> Option<&'a str> {
    line.split_whitespace().find_map(|w| w.split_once('=').filter(|(k, _)| k.eq_ignore_ascii_case(key)).map(|(_, v)| v))
}

impl Band {
    /// Reads the intent lines of a `BAND` helper.
    pub fn parse(intent: &[String]) -> Option<Band> {
        let head = intent.iter().find(|l| get(l, "part").is_some())?;
        let pulleys = intent
            .iter()
            .filter_map(|l| {
                Some(BandPulley {
                    id: get(l, "pulley")?.into(),
                    r: get(l, "r")?.parse().ok()?,
                    at: parse_v3(get(l, "at")?)?,
                    axis: parse_v3(get(l, "axis")?)?,
                    side: match get(l, "side")? {
                        s if s.eq_ignore_ascii_case("in") => Side::In,
                        s if s.eq_ignore_ascii_case("out") => Side::Out,
                        _ => return None,
                    },
                })
            })
            .collect();
        Some(Band {
            part: get(head, "part")?.into(),
            colour: get(head, "colour").and_then(|c| c.parse().ok()).unwrap_or(0),
            length: get(head, "length")?.parse().ok().filter(|l: &f64| *l > 0.0)?,
            thickness: get(head, "thickness")?.parse().ok().filter(|t: &f64| *t > 0.0)?,
            stretch: get(head, "stretch").and_then(|s| s.parse().ok()).unwrap_or(1.5),
            file: get(head, "file")?.into(),
            pulleys,
            mode: get(head, "mode").and_then(BandMode::parse),
        })
    }

    /// The band round its pulleys, given each pulley part's transform (in [`Band::pulleys`]
    /// order).
    pub fn layout(&self, poses: &[DAffine3]) -> Result<BandLayout, String> {
        if self.pulleys.len() < 2 || poses.len() != self.pulleys.len() {
            return Err("a band needs two pulleys or more".into());
        }
        let centres: Vec<DVec3> = self.pulleys.iter().zip(poses).map(|(p, x)| x.transform_point3(p.at)).collect();
        let axes: Vec<DVec3> = self.pulleys.iter().zip(poses).map(|(p, x)| (x.matrix3 * p.axis).normalize_or_zero()).collect();
        let mut normal = DVec3::ZERO;
        for (k, a) in axes.iter().enumerate() {
            let a = if a.dot(axes[0]) < 0.0 { -*a } else { *a };
            if a.angle_between(axes[0]) > PARALLEL {
                if self.pulleys.len() == 2 {
                    return self.twisted(&centres, &axes);
                }
                return Err(format!(
                    "pulley {} is not parallel to pulley {}: a twisted band goes round two pulleys only",
                    self.pulleys[k].id, self.pulleys[0].id
                ));
            }
            normal += a;
        }
        let normal = normal.normalize_or_zero();
        if normal == DVec3::ZERO {
            return Err("the pulleys have no axis".into());
        }
        let mid = centres.iter().map(|c| c.dot(normal)).sum::<f64>() / centres.len() as f64;
        // Rubber twists: a band takes grooves offset along their axles if it runs at a gentle
        // slant ([`SLANT`] across its span), unlike a chain. Its shape is laid out in the mid-plane.
        let span = centres.iter().flat_map(|a| centres.iter().map(move |b| (*b - *a).reject_from(normal).length())).fold(0.0, f64::max);
        let allowed = OFF_PLANE.max(span * SLANT * 0.5);
        for (k, c) in centres.iter().enumerate() {
            let off = c.dot(normal) - mid;
            if off.abs() > allowed {
                return Err(format!("pulley {} is {:.1} LDU out of the band's plane", self.pulleys[k].id, off.abs()));
            }
        }
        let flat: Vec<DVec3> = centres.iter().map(|c| *c - normal * (c.dot(normal) - mid)).collect();
        let centroid = flat.iter().sum::<DVec3>() / flat.len() as f64;
        let u = normal.any_orthonormal_vector();
        let v = normal.cross(u);
        let mut order: Vec<usize> = (0..flat.len()).collect();
        order.sort_by(|&a, &b| {
            let ang = |i: usize| (flat[i] - centroid).dot(v).datan2((flat[i] - centroid).dot(u));
            ang(a).total_cmp(&ang(b))
        });
        let wheels: Vec<PathWheel> = order
            .iter()
            .map(|&i| {
                let p = &self.pulleys[i];
                PathWheel {
                    centre: flat[i],
                    pin_radius: p.r + self.thickness,
                    links_per_rev: ARC_SEGMENTS,
                    outside: p.side == Side::Out,
                    wrap: None,
                }
            })
            .collect();
        let path = ChainPath::new(&wheels, normal);
        if !path.length.is_finite() || path.length <= 0.0 {
            return Err("the pulleys are too close for a band".into());
        }
        let n = (path.length / SAMPLE).ceil().max(12.0) as usize;
        let points: Vec<DVec3> = (0..n).map(|k| path.point(k as f64 * path.length / n as f64)).collect();
        Ok(BandLayout {
            ups: vec![normal; n],
            points,
            length: path.length,
            stretch: path.length / self.length,
            axes: vec![normal; self.pulleys.len()],
            twisted: false,
        })
    }

    /// Two pulleys that aren't parallel (a quarter-turn drive): each straight run leaves one
    /// groove along its tangent and meets the other groove along that one's, twisting on the way.
    /// The band wraps the far side of each groove and turns them at the groove ratio.
    fn twisted(&self, centres: &[DVec3], axes: &[DVec3]) -> Result<BandLayout, String> {
        let (ca, cb) = (centres[0], centres[1]);
        let na = axes[0];
        // The second axis one way round: as the first points, or (square to it) so that the
        // runs pass the line between the centres on one side each.
        let along = axes[1].dot(na);
        let flip = if along.abs() > 1e-6 { along } else { axes[1].dot((cb - ca).cross(na)) };
        let nb = if flip < 0.0 { -axes[1] } else { axes[1] };
        let (ra, rb) = (self.pulleys[0].r + self.thickness, self.pulleys[1].r + self.thickness);
        let (Some(a), Some(b)) = (Circle::new(ca, na, ra), Circle::new(cb, nb, rb)) else {
            return Err("a pulley has no axis".into());
        };
        let close = || "the pulleys are too close for a band".to_string();
        // A run's ends: on each groove, the point whose tangent passes the other end.
        let run = |sign: f64| -> Option<(f64, f64)> {
            let (mut ta, mut tb) = (a.towards(cb, sign)?, b.towards(ca, -sign)?);
            for _ in 0..60 {
                ta = a.towards(b.at(tb), sign)?;
                tb = b.towards(a.at(ta), -sign)?;
            }
            Some((ta, tb))
        };
        let (a1, b1) = run(1.0).ok_or_else(close)?;
        let (a2, b2) = run(-1.0).ok_or_else(close)?;
        // Round the loop: run 1 from A to B, back round B's far side, run 2 to A, back round A's.
        let back = |from: f64, to: f64| (from - to).rem_euclid(std::f64::consts::TAU);
        let (sweep_b, sweep_a) = (back(b1, b2), back(a2, a1));
        let mut points = Vec::new();
        let mut ups = Vec::new();
        let mut straight = |p: DVec3, q: DVec3, up_p: DVec3, up_q: DVec3| {
            let n = (p.distance(q) / SAMPLE).ceil().max(1.0) as usize;
            for k in 0..n {
                let t = k as f64 / n as f64;
                points.push(p.lerp(q, t));
                ups.push(up_p.lerp(up_q, t).normalize_or(up_p));
            }
            p.distance(q)
        };
        let run1 = straight(a.at(a1), b.at(b1), na, nb);
        let wrap_b = b.arc(b1, sweep_b);
        let run2_ends = (b.at(b2), a.at(a2));
        let length = run1 + rb * sweep_b + run2_ends.0.distance(run2_ends.1) + ra * sweep_a;
        if !length.is_finite() || length <= 0.0 {
            return Err(close());
        }
        let mut all_points = points;
        let mut all_ups = ups;
        all_points.extend(wrap_b.iter().copied());
        all_ups.extend(std::iter::repeat_n(nb, wrap_b.len()));
        let n = (run2_ends.0.distance(run2_ends.1) / SAMPLE).ceil().max(1.0) as usize;
        for k in 0..n {
            let t = k as f64 / n as f64;
            all_points.push(run2_ends.0.lerp(run2_ends.1, t));
            all_ups.push(nb.lerp(na, t).normalize_or(nb));
        }
        let wrap_a = a.arc(a2, sweep_a);
        all_ups.extend(std::iter::repeat_n(na, wrap_a.len()));
        all_points.extend(wrap_a);
        Ok(BandLayout { points: all_points, ups: all_ups, length, stretch: length / self.length, axes: vec![na, nb], twisted: true })
    }

    /// The tube along a layout, as the lines of an embedded member (after its `0 FILE` line).
    pub fn member(&self, layout: &BandLayout) -> Vec<String> {
        let (pts, n) = (&layout.points, layout.points.len());
        let rings: Vec<Vec<DVec3>> = (0..n)
            .map(|k| {
                let c = pts[k];
                let t = (pts[(k + 1) % n] - pts[(k + n - 1) % n]).normalize_or_zero();
                // Across the band, square to the way it runs.
                let up = layout.ups[k].reject_from(t).normalize_or(t.any_orthonormal_vector());
                let side = t.cross(up).normalize_or_zero();
                (0..SIDES)
                    .map(|j| {
                        let a = std::f64::consts::TAU * j as f64 / SIDES as f64;
                        c + (up * a.dcos() + side * a.dsin()) * self.thickness
                    })
                    .collect()
            })
            .collect();
        let fmt = |p: DVec3| format!("{:.3} {:.3} {:.3}", p.x, p.y, p.z);
        let mut lines = vec![
            format!("0 ~{} stretched round its pulleys (Kinebrick Studio)", self.part),
            format!("0 Name: {}", self.file),
            "0 !LDRAW_ORG Unofficial_Part".to_string(),
            format!("0 !KEYWORDS {}, rubber belt, generated", self.part),
            "0 BFC NOCERTIFY".to_string(),
        ];
        for k in 0..n {
            let (a, b) = (&rings[k], &rings[(k + 1) % n]);
            for j in 0..SIDES {
                let jn = (j + 1) % SIDES;
                lines.push(format!("4 16 {} {} {} {}", fmt(a[j]), fmt(b[j]), fmt(b[jn]), fmt(a[jn])));
            }
        }
        lines
    }
}

/// A groove's centreline circle: centre, axis, radius and a frame in its plane.
struct Circle {
    c: DVec3,
    n: DVec3,
    r: f64,
    e1: DVec3,
    e2: DVec3,
}

impl Circle {
    fn new(c: DVec3, n: DVec3, r: f64) -> Option<Circle> {
        let n = n.try_normalize()?;
        let e1 = n.any_orthonormal_vector();
        Some(Circle { c, n, r, e1, e2: n.cross(e1) })
    }

    /// The point at angle `t` about the axis (from `e1`).
    fn at(&self, t: f64) -> DVec3 {
        self.c + (self.e1 * t.dcos() + self.e2 * t.dsin()) * self.r
    }

    /// Points from angle `from` back by `sweep` (radians), about [`SAMPLE`] apart, the last
    /// one left out.
    fn arc(&self, from: f64, sweep: f64) -> Vec<DVec3> {
        let n = (self.r * sweep / SAMPLE).ceil().max(1.0) as usize;
        (0..n).map(|k| self.at(from - sweep * k as f64 / n as f64)).collect()
    }

    /// The angle of the point whose tangent (in the circle's plane) passes `p`'s foot in that
    /// plane: ahead of the line to it about the axis (`sign` 1) or behind (-1). `None` when the
    /// foot is inside the circle.
    fn towards(&self, p: DVec3, sign: f64) -> Option<f64> {
        let q = (p - self.c).reject_from(self.n);
        let len = q.length();
        if len <= self.r * 1.0001 {
            return None;
        }
        Some(q.dot(self.e2).datan2(q.dot(self.e1)) + sign * (self.r / len).dacos())
    }
}

impl Helper for Band {
    fn word(&self) -> &str {
        WORD
    }

    fn intent(&self) -> Vec<String> {
        let mut out = vec![format!(
            "part={} colour={} length={} thickness={} stretch={} file={}",
            self.part, self.colour, self.length, self.thickness, self.stretch, self.file
        )];
        if let Some(m) = self.mode {
            out[0].push_str(&format!(" mode={}", m.word()));
        }
        for p in &self.pulleys {
            let side = if p.side == Side::In { "in" } else { "out" };
            out.push(format!("pulley={} r={} at={} axis={} side={side}", p.id, p.r, v3(p.at), v3(p.axis)));
        }
        out
    }

    fn anchors(&self) -> Vec<SmolStr> {
        self.pulleys.iter().map(|p| p.id.clone()).collect()
    }

    fn generate(&self, anchors: &[DAffine3]) -> Result<Generated, String> {
        let layout = self.layout(anchors)?;
        // The shape is in the file's frame: the member is placed where it was made.
        let lines = vec![format!("1 {} 0 0 0 1 0 0 0 1 0 0 0 1 {}", self.colour, self.file)];
        Ok(Generated { lines, files: vec![(self.file.to_string(), self.member(&layout))] })
    }
}

/// Reads a `BAND` helper (for [`crate::helpers::Kinds`]).
pub fn parse(intent: &[String]) -> Option<Box<dyn Helper>> {
    Band::parse(intent).map(|b| Box::new(b) as Box<dyn Helper>)
}
