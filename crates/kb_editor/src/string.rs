//! The string helper (plan `mechanism-coverage.md` phase 6): a string from one end, over pulleys,
//! to the other end, written as a `STRING` helper whose anchors are its ends and pulleys in
//! order. An end is tied to its part (its end stud in a hole) or wound on a drum.
//!
//! ```text
//! 0 !KINEBRICK STRING BEGIN id=s1
//! 0 !KINEBRICK STRING part=71149 colour=0 length=800 file=kb-s1.dat
//! 0 !KINEBRICK STRING drum=p2 r=8 at=0,0,0 axis=0,0,1 side=left
//! 0 !KINEBRICK STRING pulley=p3 r=6.75 at=0,0,0 axis=0,0,1 side=right
//! 0 !KINEBRICK STRING end=p4 at=0,-8,0
//! 0 !KINEBRICK GENERATED BEGIN hash=…
//! 1 0 0 0 0 1 0 0 0 1 0 0 0 1 kb-s1.dat
//! 0 !KINEBRICK GENERATED END
//! 0 !KINEBRICK STRING END
//! ```
//!
//! - **Path:** straight runs touching each pulley on its `side` (the pulley's centre left or
//!   right of the string's way, seen along the pulley's `axis`), arcs round them. A drum end
//!   starts on the drum's rim; a tied end at its point.
//! - **Length:** the string part's own (stud to stud). Tied at both ends, what the path doesn't
//!   use sags; with a drum, the rest is wound on it.
//! - **Shape:** a thin tube along the path, written as an embedded member whose header names the
//!   string part, like a band's.

use crate::band::{get, parse_v3, v3};
use crate::helpers::{Generated, Helper};
use glam::{DAffine3, DVec3};
use kb_math::det::Det;
use smol_str::SmolStr;

/// The wrapper word.
pub const WORD: &str = "STRING";
/// The drawn string's radius (LDU).
pub const RADIUS: f64 = 0.8;
/// Most a drawn tube's centreline is sampled apart (LDU), and the vertices round its section.
const SAMPLE: f64 = 2.0;
const SIDES: usize = 6;
/// Segments per radian of a drawn arc.
const ARC_STEPS: f64 = 12.0;

/// What a point of the string is.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PointKind {
    /// A tied end: its end stud in a hole of the part.
    End,
    /// A pulley it runs over.
    Pulley,
    /// A drum an end is wound on.
    Drum,
}

#[derive(Debug, Clone, PartialEq)]
pub struct StringPoint {
    /// The part's `!KINEBRICK ID`.
    pub id: SmolStr,
    pub kind: PointKind,
    /// The tie point, or the groove's centre, in the part's frame.
    pub at: DVec3,
    /// Groove axis in the part's frame, and radius (an end: unused).
    pub axis: DVec3,
    pub r: f64,
    /// The pulley's centre lies left of the string's way (seen along `axis`).
    pub left: bool,
}

/// A string through its points.
#[derive(Debug, Clone, PartialEq)]
pub struct StringHelper {
    /// The string part, without `.dat`.
    pub part: SmolStr,
    pub colour: u32,
    /// Its own length, stud to stud (LDU).
    pub length: f64,
    /// The embedded member holding its shape (`kb-s1.dat`).
    pub file: SmolStr,
    pub points: Vec<StringPoint>,
}

/// A string laid out where its points are.
#[derive(Debug, Clone)]
pub struct StringLayout {
    /// Its centreline from end to end.
    pub path: Vec<DVec3>,
    /// The path's length (LDU).
    pub length: f64,
    /// Each point's tie point or groove centre (where its part is).
    pub centres: Vec<DVec3>,
    /// Each point's world groove axis and radius, signed: + with its centre left of the
    /// string's way seen along the string's plane normal.
    pub signed: Vec<f64>,
    /// The plane's normal (the first pulley's axis; any for a straight string).
    pub normal: DVec3,
}

impl StringLayout {
    /// Centre to centre, as the simulation measures a string.
    pub fn centre_length(&self) -> f64 {
        self.centres.windows(2).map(|p| p[0].distance(p[1])).sum()
    }
}

impl StringHelper {
    /// Reads the intent lines of a `STRING` helper.
    pub fn parse(intent: &[String]) -> Option<StringHelper> {
        let head = intent.iter().find(|l| get(l, "part").is_some())?;
        let points = intent
            .iter()
            .filter_map(|l| {
                let (kind, id) = if let Some(id) = get(l, "end") {
                    (PointKind::End, id)
                } else if let Some(id) = get(l, "pulley") {
                    (PointKind::Pulley, id)
                } else {
                    (PointKind::Drum, get(l, "drum")?)
                };
                let at = parse_v3(get(l, "at")?)?;
                if kind == PointKind::End {
                    return Some(StringPoint { id: id.into(), kind, at, axis: DVec3::Z, r: 0.0, left: true });
                }
                Some(StringPoint {
                    id: id.into(),
                    kind,
                    at,
                    axis: parse_v3(get(l, "axis")?)?,
                    r: get(l, "r")?.parse().ok()?,
                    left: match get(l, "side")? {
                        s if s.eq_ignore_ascii_case("left") => true,
                        s if s.eq_ignore_ascii_case("right") => false,
                        _ => return None,
                    },
                })
            })
            .collect::<Vec<_>>();
        (points.len() >= 2).then_some(())?;
        Some(StringHelper {
            part: get(head, "part")?.into(),
            colour: get(head, "colour").and_then(|c| c.parse().ok()).unwrap_or(0),
            length: get(head, "length")?.parse().ok().filter(|l: &f64| *l > 0.0)?,
            file: get(head, "file")?.into(),
            points,
        })
    }

    /// The string where its points' parts are (`poses`, in [`StringHelper::points`] order).
    pub fn layout(&self, poses: &[DAffine3]) -> Result<StringLayout, String> {
        if self.points.len() < 2 || poses.len() != self.points.len() {
            return Err("a string needs two ends".into());
        }
        let centres: Vec<DVec3> = self.points.iter().zip(poses).map(|(p, x)| x.transform_point3(p.at)).collect();
        let axes: Vec<DVec3> = self.points.iter().zip(poses).map(|(p, x)| (x.matrix3 * p.axis).normalize_or_zero()).collect();
        let normal = self
            .points
            .iter()
            .zip(&axes)
            .find(|(p, _)| p.kind != PointKind::End)
            .map(|(_, a)| *a)
            .unwrap_or_else(|| (centres[1] - centres[0]).normalize_or_zero().any_orthonormal_vector());
        let signed: Vec<f64> = self
            .points
            .iter()
            .zip(&axes)
            .map(|(p, a)| if p.kind == PointKind::End { 0.0 } else { p.r * if p.left { 1.0 } else { -1.0 } * a.dot(normal).signum() })
            .collect();
        let u = normal.any_orthonormal_vector();
        let v = normal.cross(u);
        let flat = |c: DVec3| (c.dot(u), c.dot(v));
        let lift = |(x, y): (f64, f64), z: f64| u * x + v * y + normal * z;
        // Each straight run: (start, end) touching the circles on their sides.
        let mut runs: Vec<(DVec3, DVec3)> = Vec::new();
        for i in 0..centres.len() - 1 {
            let ((x1, y1), (x2, y2)) = (flat(centres[i]), flat(centres[i + 1]));
            let (dx, dy) = (x2 - x1, y2 - y1);
            let len = (dx * dx + dy * dy).sqrt();
            let k = (signed[i + 1] - signed[i]) / len.max(1e-9);
            if len < 1e-6 || k.abs() >= 1.0 {
                return Err(format!("{} and {} are too close for the string", self.points[i].id, self.points[i + 1].id));
            }
            let h = (1.0 - k * k).sqrt();
            let (ex, ey) = (dx / len, dy / len);
            // Left normal of the run.
            let (nx, ny) = (k * ex - h * ey, k * ey + h * ex);
            let p1 = (x1 - signed[i] * nx, y1 - signed[i] * ny);
            let p2 = (x2 - signed[i + 1] * nx, y2 - signed[i + 1] * ny);
            runs.push((lift(p1, centres[i].dot(normal)), lift(p2, centres[i + 1].dot(normal))));
        }
        let mut path = vec![runs[0].0];
        let mut length = 0.0;
        for i in 0..runs.len() {
            if i > 0 {
                // Round pulley i from where the last run ended to where this one starts.
                let c = centres[i];
                let (a, b) = (runs[i - 1].1 - c, runs[i].0 - c);
                let (ta, tb) = (a.dot(v).datan2(a.dot(u)), b.dot(v).datan2(b.dot(u)));
                let ccw = signed[i] > 0.0;
                let sweep = if ccw { (tb - ta).rem_euclid(std::f64::consts::TAU) } else { -(ta - tb).rem_euclid(std::f64::consts::TAU) };
                let r = signed[i].abs();
                let steps = (sweep.abs() * ARC_STEPS).ceil().max(1.0) as usize;
                let z = c.dot(normal);
                for s in 1..=steps {
                    let t = ta + sweep * s as f64 / steps as f64;
                    path.push(lift((c.dot(u) + r * t.dcos(), c.dot(v) + r * t.dsin()), z));
                }
                length += r * sweep.abs();
            }
            length += runs[i].0.distance(runs[i].1);
            path.push(runs[i].1);
        }
        Ok(StringLayout { path, length, centres, signed, normal })
    }

    /// The string sagging by `slack` (LDU of string the path doesn't use): its longest straight
    /// run hangs down (+Y) in a curve that takes it up.
    pub fn sagged(path: &[DVec3], slack: f64) -> Vec<DVec3> {
        if slack <= 0.0 || path.len() < 2 {
            return path.to_vec();
        }
        let Some(i) = (0..path.len() - 1).max_by(|&a, &b| path[a].distance(path[a + 1]).total_cmp(&path[b].distance(path[b + 1]))) else {
            return path.to_vec();
        };
        let (a, b) = (path[i], path[i + 1]);
        let d = a.distance(b);
        let along = (b - a) / d.max(1e-9);
        let down = (DVec3::Y - along * along.y).normalize_or(along.any_orthonormal_vector());
        // A parabola of depth h is about 8h²/3d longer than its chord.
        let h = (3.0 * d * slack / 8.0).sqrt();
        let n = (d / SAMPLE).ceil().max(8.0) as usize;
        let mut out = path[..=i].to_vec();
        for s in 1..n {
            let t = s as f64 / n as f64;
            out.push(a + (b - a) * t + down * (4.0 * h * t * (1.0 - t)));
        }
        out.extend_from_slice(&path[i + 1..]);
        out
    }

    /// The tube's rings along `path`: resampled at most `SAMPLE` apart, each ring `SIDES` points
    /// round its centre, with each point's outward direction. The section's frame is carried
    /// along without turning about the string.
    fn rings(path: &[DVec3]) -> Vec<Vec<(DVec3, DVec3)>> {
        let mut pts: Vec<DVec3> = Vec::new();
        for w in path.windows(2) {
            let n = (w[0].distance(w[1]) / SAMPLE).ceil().max(1.0) as usize;
            for s in 0..n {
                pts.push(w[0] + (w[1] - w[0]) * (s as f64 / n as f64));
            }
        }
        pts.extend(path.last());
        pts.dedup_by(|a, b| a.distance(*b) < 1e-6);
        if pts.len() < 2 {
            return Vec::new();
        }
        let mut side = DVec3::ZERO;
        (0..pts.len())
            .map(|k| {
                let t = (pts[(k + 1).min(pts.len() - 1)] - pts[k.saturating_sub(1)]).normalize_or_zero();
                let mut s = side - t * side.dot(t);
                if s.length() < 1e-6 {
                    s = t.any_orthonormal_vector();
                }
                side = s.normalize();
                let up = t.cross(side);
                (0..SIDES)
                    .map(|j| {
                        let a = std::f64::consts::TAU * j as f64 / SIDES as f64;
                        let out = side * a.dcos() + up * a.dsin();
                        (pts[k] + out * RADIUS, out)
                    })
                    .collect()
            })
            .collect()
    }

    /// The tube along `path`, as the lines of an embedded member (after its `0 FILE` line).
    pub fn member(&self, path: &[DVec3]) -> Vec<String> {
        let mut lines = vec![
            format!("0 ~{} along its pulleys (Kinebrick Studio)", self.part),
            format!("0 Name: {}", self.file),
            "0 !LDRAW_ORG Unofficial_Part".to_string(),
            format!("0 !KEYWORDS {}, string, generated", self.part),
            "0 BFC NOCERTIFY".to_string(),
        ];
        let rings = Self::rings(path);
        let fmt = |p: DVec3| format!("{:.3} {:.3} {:.3}", p.x, p.y, p.z);
        for w in rings.windows(2) {
            let (a, b) = (&w[0], &w[1]);
            for j in 0..SIDES {
                let jn = (j + 1) % SIDES;
                lines.push(format!("4 16 {} {} {} {}", fmt(a[j].0), fmt(b[j].0), fmt(b[jn].0), fmt(a[jn].0)));
            }
        }
        lines
    }

    /// The same tube as [`StringHelper::member`] writes, as a mesh straight away (no LDraw text to
    /// parse and bake): shaded round, its faces outward, in the instance's colour.
    pub fn mesh(path: &[DVec3]) -> kb_mesh::PartMesh {
        use kb_mesh::{PartMesh, Vertex, vflags};
        let rings = Self::rings(path);
        let f3 = |v: DVec3| -> [f32; 3] { v.as_vec3().into() };
        let mut m = PartMesh::default();
        for r in &rings {
            m.vertices.extend(r.iter().map(|&(p, n)| Vertex { pos: f3(p), normal: f3(n), color: 0, flags: vflags::INHERIT_MAIN }));
        }
        for k in 0..rings.len().saturating_sub(1) {
            let (a, b) = ((k * SIDES) as u32, ((k + 1) * SIDES) as u32);
            for j in 0..SIDES as u32 {
                let jn = (j + 1) % SIDES as u32;
                // Wound counter-clockwise seen from outside.
                m.indices.extend([a + j, a + jn, b + jn, a + j, b + jn, b + j]);
            }
        }
        m.compute_bounds();
        m
    }

    /// It has a drum: the string not on its path is wound there (it never sags).
    pub fn wound(&self) -> bool {
        self.points.iter().any(|p| p.kind == PointKind::Drum)
    }
}

impl Helper for StringHelper {
    fn word(&self) -> &str {
        WORD
    }

    fn intent(&self) -> Vec<String> {
        let mut out = vec![format!("part={} colour={} length={} file={}", self.part, self.colour, self.length, self.file)];
        for p in &self.points {
            let side = if p.left { "left" } else { "right" };
            out.push(match p.kind {
                PointKind::End => format!("end={} at={}", p.id, v3(p.at)),
                PointKind::Pulley => format!("pulley={} r={} at={} axis={} side={side}", p.id, p.r, v3(p.at), v3(p.axis)),
                PointKind::Drum => format!("drum={} r={} at={} axis={} side={side}", p.id, p.r, v3(p.at), v3(p.axis)),
            });
        }
        out
    }

    fn anchors(&self) -> Vec<SmolStr> {
        self.points.iter().map(|p| p.id.clone()).collect()
    }

    fn generate(&self, anchors: &[DAffine3]) -> Result<Generated, String> {
        let layout = self.layout(anchors)?;
        let slack = if self.wound() { 0.0 } else { self.length - layout.length };
        let path = Self::sagged(&layout.path, slack);
        let lines = vec![format!("1 {} 0 0 0 1 0 0 0 1 0 0 0 1 {}", self.colour, self.file)];
        Ok(Generated { lines, files: vec![(self.file.to_string(), self.member(&path))] })
    }
}

/// Reads a `STRING` helper (for [`crate::helpers::Kinds`]).
pub fn parse(intent: &[String]) -> Option<Box<dyn Helper>> {
    StringHelper::parse(intent).map(|s| Box::new(s) as Box<dyn Helper>)
}
