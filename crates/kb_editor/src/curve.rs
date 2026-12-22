//! Flexible parts bent along a path (plans `build-helpers.md` B5, `flex-editing.md` §3.2–3.3):
//! flexible axles, hoses, tubes and strings, written as a `CURVE` helper whose anchors are the
//! parts its ends and guide points sit in.
//!
//! ```text
//! 0 !KINEBRICK CURVE BEGIN id=c1
//! 0 !KINEBRICK CURVE family=pneumatic_tube colour=0 handle=0.4 file=kb-c1.dat
//! 0 !KINEBRICK CURVE end=a on=p3 at=0,10,0 axis=0,1,0 hole=round w=1
//! 0 !KINEBRICK CURVE end=b at=120,-8,40 axis=1,0,0 up=0,1,0 w=1.4
//! 0 !KINEBRICK CURVE point at=60,-30,0 dir=1,0,0 in=1 out=0.8
//! 0 !KINEBRICK CURVE point on=p9 at=0,0,0 dir=0,0,1
//! 0 !KINEBRICK CURVE circle at=0,0,0 axis=0,1,0 r=25 wind=ccw
//! 0 !KINEBRICK GENERATED BEGIN hash=…
//! 1 0 0 0 0 1 0 0 0 1 0 0 0 1 kb-c1.dat
//! 0 !KINEBRICK GENERATED END
//! 0 !KINEBRICK CURVE END
//! ```
//!
//! - **Family** (`data/flex.ron`): how the part is drawn and bends. A fixed-length part names
//!   its `part` and has its `length`. A cut one has a `handle` scale, its shape giving its length;
//!   it may have a `length` instead, and is then fitted to it as B5 did.
//! - **Ends:** with `on=`, a point in that part (a hole's centre) and the way out of it towards
//!   the path, in its frame; `hole` says whether it keys a flexible axle's cross. Without, a free
//!   end, in the file frame. `w` weighs its handle. `up` is the way its part's top faces (a
//!   cable's plug, across the way out); a family that `twist`s keeps both ends facing so, the
//!   path rolling evenly between them. Without it, an end faces its part's Y (else X).
//! - **Guide points:** `point` is a Bézier point the path passes through, aimed along `dir`
//!   (along the path when it has none), its handles weighed `in` and `out`. `circle` wraps the path
//!   round a circle (LDCad's circle point), `wind` about `axis`. Either may sit in a part (`on=`).
//! - **Path:** straight out of each end for the family's `straight_end`, its `seat` behind the
//!   end's point; then Bézier spans between the knots, each handle `k · w` times its span's chord,
//!   and arcs round the circles. A fixed length is met by scaling `k` (a search, then bisection).
//!   Handles are never shorter than half the family's `min_bend`, so the path has no corners.
//! - **Version 1** (B5: `kind=axle|hose`, `end=<id>`, `via=`) reads as this: via points become
//!   guide points aimed along the path, and the length is kept. It is written as this when next
//!   edited.

use crate::band::{get, parse_v3, v3};
use crate::chain::snap;
use crate::helpers::{Generated, Helper};
use glam::{DAffine3, DMat3, DQuat, DVec3};
use kb_ldraw::{ColorCode, Line, PartName, format_line};
use kb_math::det::Det;
use kb_partdata::flex::{EndFit, FlexCatalogue, PathBody, PathFamily, PathLength, PathPart};
use kb_partdata::schema::PlugSystem;
use smol_str::SmolStr;
use std::sync::Arc;

/// The wrapper word.
pub const WORD: &str = "CURVE";
/// Stretched pieces are at most this long (LDU), so a tube follows the bend.
const PIECE: f64 = 4.0;
/// A cut part's handles, as a share of each span's chord, until it is shaped.
pub const CUT_HANDLE: f64 = 0.4;
/// Most the handles are scaled (as a share of each Bézier's chord) to reach a length.
const MAX_HANDLE: f64 = 6.0;
/// Steps of the handle scale searched before bisecting.
const HANDLE_STEPS: usize = 300;
/// Samples per Bézier span.
const SAMPLES: usize = 96;
/// How much longer a knot's handles may be made, so the path bends no tighter than its family
/// allows.
const ROUND_SCALES: [f64; 10] = [1.0, 1.25, 1.5, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0];
/// Arcs are sampled at most this far apart (LDU).
const ARC_STEP: f64 = 1.0;
/// A path within this of the length fits (LDU).
const TOLERANCE: f64 = 0.01;
/// Most free guide points [`Curve::through_shape`] lays a settled shape through.
const MAX_SHAPE_POINTS: usize = 16;
/// Places [`Curve::through_shape`] tries for each point it adds, furthest from the path first.
const SHAPE_TRIES: usize = 6;

/// The two-part commands (B5): a flexible axle, a Flex-System hose.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CurveKind {
    Axle,
    Hose,
    /// A pneumatic tube, over two nipples.
    Tube,
    /// An electric wire: a plug on a socket at each end, of that system (PF, 9V).
    Cable(PlugSystem),
    /// A device's own wire (a PF motor's, a Powered Up sensor's): fixed to it at the first end,
    /// its plug on a socket at the other.
    Lead(PlugSystem),
}

impl CurveKind {
    /// The Cable action, before it is known which plugs fit: the app takes the system the two
    /// parts' free sockets share.
    pub const CABLE: CurveKind = CurveKind::Cable(PlugSystem::Pf);

    /// Its path family in `data/flex.ron`.
    pub fn family(self) -> &'static str {
        match self {
            CurveKind::Axle => "technic_axle_flexible",
            CurveKind::Hose => "technic_flex_hose",
            // LDCad's tube with bulged ends (71533k01), the bulge over the nipple.
            CurveKind::Tube => "pneumatic_tube_bulged",
            CurveKind::Cable(PlugSystem::Pf) => "pf_cable",
            CurveKind::Cable(PlugSystem::NineV) => "9v_cable",
            CurveKind::Cable(PlugSystem::Pf2) => "pup_cable",
            CurveKind::Lead(PlugSystem::Pf) => "pf_lead",
            CurveKind::Lead(PlugSystem::NineV) => "9v_lead",
            CurveKind::Lead(PlugSystem::Pf2) => "pup_lead",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Hole {
    /// Keys the axle's cross: the axle turns the part.
    Axle,
    /// Lets the axle turn in it.
    Round,
}

#[derive(Debug, Clone, PartialEq)]
pub struct CurveEnd {
    /// The part it sits in (`!KINEBRICK ID`); `None`: free, in the file frame.
    pub on: Option<SmolStr>,
    /// Its point (a hole's centre) and the way out of it towards the path, in `on`'s frame.
    pub at: DVec3,
    pub axis: DVec3,
    pub hole: Hole,
    /// Its handle's weight.
    pub w: f64,
    /// The way its part's top faces, across `axis` (a cable's plug), in `on`'s frame.
    pub up: Option<DVec3>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wind {
    /// Right-handed about the circle's axis.
    Ccw,
    Cw,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Guide {
    /// A point the path passes through, aimed along `dir` (`None`: along the path), with its
    /// handles' weights. `up`: on a twisting family (a cable), the way its flat side faces there
    /// (`None`: it rolls evenly past the point).
    Point { on: Option<SmolStr>, at: DVec3, dir: Option<DVec3>, w_in: f64, w_out: f64, up: Option<DVec3> },
    /// A circle the path wraps round, `wind` about `axis`.
    Circle { on: Option<SmolStr>, at: DVec3, axis: DVec3, r: f64, wind: Wind },
}

impl Guide {
    pub fn on(&self) -> Option<&SmolStr> {
        match self {
            Guide::Point { on, .. } | Guide::Circle { on, .. } => on.as_ref(),
        }
    }
}

/// What sets the path's size.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Size {
    /// End to end along the path (LDU): the handles are scaled to meet it.
    Length(f64),
    /// The handles' scale: the shape gives the length (a cut part).
    Handle(f64),
}

#[derive(Debug, Clone, PartialEq)]
pub struct Curve {
    /// Its path family (`data/flex.ron`).
    pub family: SmolStr,
    /// The library part, without `.dat`: a fixed-length part's own; a cut part's names the stock
    /// it is cut from when known (else empty: [`Curve::stock`]).
    pub part: SmolStr,
    pub colour: u32,
    pub size: Size,
    /// The embedded member holding its shape (`kb-c1.dat`).
    pub file: SmolStr,
    pub ends: [CurveEnd; 2],
    pub guides: Vec<Guide>,
}

/// A path through space, sampled: points with their distance along it and a normal carried
/// along without twisting.
#[derive(Debug, Clone)]
pub struct CurvePath {
    pts: Vec<DVec3>,
    dist: Vec<f64>,
    normals: Vec<DVec3>,
    pub length: f64,
    /// The handle scale it was made with.
    pub handle: f64,
    /// Where it is twisted to face which way (as a share of its length), when it twists.
    twist: Vec<(f64, DVec3)>,
}

impl CurvePath {
    /// A path through `pts`, its normal starting as near `up` as it can.
    fn new(pts: Vec<DVec3>, up: DVec3, handle: f64) -> Self {
        let mut dist = Vec::with_capacity(pts.len());
        let mut acc = 0.0;
        for (k, p) in pts.iter().enumerate() {
            if k > 0 {
                acc += p.distance(pts[k - 1]);
            }
            dist.push(acc);
        }
        let n = pts.len();
        let tangent = |k: usize| (pts[(k + 1).min(n - 1)] - pts[k.saturating_sub(1)]).normalize_or_zero();
        let mut normals = Vec::with_capacity(n);
        let mut normal = up;
        for k in 0..n {
            let t = tangent(k);
            let r = normal.reject_from_normalized(t);
            normal = if r.length_squared() > 1e-12 { r.normalize() } else { t.any_orthonormal_vector() };
            normals.push(normal);
        }
        CurvePath { pts, dist, normals, length: acc, handle, twist: Vec::new() }
    }

    /// The path rolled about itself, evenly along its length, so its normal at the far end faces
    /// `up` (as near as it can across the path there). The roll goes the shorter way round.
    pub fn twisted_to(self, up: DVec3) -> CurvePath {
        let l = self.length;
        self.twisted_through(&[(l, up)])
    }

    /// The path rolled about itself so its normal faces each key's `up` at that key's distance
    /// along it, rolling evenly between keys (from none at the start), each the shorter way
    /// round from the one before. Past the last key the roll stays.
    pub fn twisted_through(mut self, keys: &[(f64, DVec3)]) -> CurvePath {
        let n = self.pts.len();
        if n < 2 || self.length <= 0.0 || keys.is_empty() {
            return self;
        }
        let mut keys: Vec<(f64, DVec3)> = keys.iter().map(|&(s, u)| (s.clamp(0.0, self.length), u)).collect();
        keys.sort_by(|a, b| a.0.total_cmp(&b.0));
        let pts = &self.pts;
        let tangent = |k: usize| (pts[(k + 1).min(n - 1)] - pts[k.saturating_sub(1)]).normalize_or_zero();
        let wrap = |a: f64| (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
        // The roll (radians) at each key, from none at the start.
        let mut rolls = vec![(0.0, 0.0)];
        for &(s, up) in &keys {
            let (k, f) = self.locate(s);
            let k = if f > 0.5 { k + 1 } else { k };
            let t = if k == n - 1 { (pts[n - 1] - pts[n - 2]).normalize_or_zero() } else { tangent(k) };
            let want = up.reject_from_normalized(t);
            let last = *rolls.last().unwrap_or(&(0.0, 0.0));
            if t == DVec3::ZERO || want.length_squared() < 1e-12 || s <= last.0 + 1e-6 {
                continue;
            }
            let (have, want) = (self.normals[k], want.normalize());
            let raw = have.cross(want).dot(t).atan2(have.dot(want));
            rolls.push((s, last.1 + wrap(raw - last.1)));
        }
        let roll_at = |s: f64| {
            let i = rolls.partition_point(|r| r.0 <= s);
            match (i.checked_sub(1).and_then(|j| rolls.get(j)), rolls.get(i)) {
                (Some(a), Some(b)) if b.0 > a.0 => a.1 + (b.1 - a.1) * (s - a.0) / (b.0 - a.0),
                (Some(a), _) => a.1,
                _ => 0.0,
            }
        };
        let rolled: Vec<DVec3> = (0..n)
            .map(|k| {
                let tk = tangent(k);
                if tk == DVec3::ZERO { self.normals[k] } else { DQuat::from_axis_angle(tk, roll_at(self.dist[k])) * self.normals[k] }
            })
            .collect();
        self.normals = rolled;
        let l = self.length;
        self.twist = keys.into_iter().map(|(s, u)| (s / l, u)).collect();
        self
    }

    /// How far along it its sample nearest `p` is.
    pub fn nearest(&self, p: DVec3) -> f64 {
        self.pts.iter().zip(&self.dist).min_by(|a, b| a.0.distance_squared(p).total_cmp(&b.0.distance_squared(p))).map_or(0.0, |(_, d)| *d)
    }

    /// How far `p` is from the path (from its nearest segment).
    pub fn distance_to(&self, p: DVec3) -> f64 {
        let k =
            self.pts.iter().enumerate().min_by(|a, b| a.1.distance_squared(p).total_cmp(&b.1.distance_squared(p))).map_or(0, |(k, _)| k);
        let seg = |a: DVec3, b: DVec3| {
            let ab = b - a;
            let t = if ab.length_squared() > 0.0 { ((p - a).dot(ab) / ab.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
            (a + ab * t).distance(p)
        };
        let mut d = self.pts.get(k).map_or(f64::INFINITY, |q| q.distance(p));
        if k > 0 {
            d = d.min(seg(self.pts[k - 1], self.pts[k]));
        }
        if k + 1 < self.pts.len() {
            d = d.min(seg(self.pts[k], self.pts[k + 1]));
        }
        d
    }

    /// The sample segment `s` falls in, and how far along it.
    fn locate(&self, s: f64) -> (usize, f64) {
        let s = s.clamp(0.0, self.length);
        let k = self.dist.partition_point(|d| *d <= s).clamp(1, self.pts.len() - 1) - 1;
        let span = self.dist[k + 1] - self.dist[k];
        (k, if span > 0.0 { (s - self.dist[k]) / span } else { 0.0 })
    }

    /// The point `s` along the path.
    pub fn point(&self, s: f64) -> DVec3 {
        let (k, f) = self.locate(s);
        self.pts[k].lerp(self.pts[k + 1], f)
    }

    /// The frame `s` along the path: +X along it, +Y its normal, at the point.
    pub fn frame(&self, s: f64) -> DAffine3 {
        let (k, f) = self.locate(s);
        let x = (self.pts[k + 1] - self.pts[k]).normalize_or_zero();
        let n = self.normals[k].lerp(self.normals[k + 1], f).reject_from_normalized(x);
        let y = if n.length_squared() > 1e-12 { n.normalize() } else { x.any_orthonormal_vector() };
        DAffine3::from_mat3_translation(DMat3::from_cols(x, y, x.cross(y)), self.point(s))
    }

    /// The frame `s` along the path as [`Self::frame`], but turning smoothly: its +X the tangent
    /// blended between the samples either side (not the chord between them), so a tube swept
    /// along it shades round its bends without facets.
    pub fn smooth_frame(&self, s: f64) -> DAffine3 {
        let n = self.pts.len();
        if n < 2 {
            return self.frame(s);
        }
        let (k, f) = self.locate(s);
        let tangent = |i: usize| (self.pts[(i + 1).min(n - 1)] - self.pts[i.saturating_sub(1)]).normalize_or_zero();
        let x = tangent(k).lerp(tangent(k + 1), f).normalize_or_zero();
        let y = self.normals[k].lerp(self.normals[k + 1], f).reject_from_normalized(x);
        if x == DVec3::ZERO || y.length_squared() < 1e-12 {
            return self.frame(s);
        }
        let y = y.normalize();
        DAffine3::from_mat3_translation(DMat3::from_cols(x, y, x.cross(y)), self.point(s))
    }

    /// The sampled points (for drawing the path).
    pub fn points(&self) -> &[DVec3] {
        &self.pts
    }

    /// How far along it each sampled point is.
    pub fn distances(&self) -> &[f64] {
        &self.dist
    }

    /// Where the path bends tightest, measured over chords about `step` LDU long: the point, the
    /// way out of the bend (away from its centre) and the bend's radius. `None` for a straight
    /// path.
    pub fn tightest(&self, step: f64) -> Option<(DVec3, DVec3, f64)> {
        let mut best: Option<(DVec3, DVec3, f64)> = None;
        let mut s = step;
        while s + step <= self.length {
            let (a, b, c) = (self.point(s - step), self.point(s), self.point(s + step));
            let cross = (b - a).cross(c - b);
            if cross.length() > 1e-9 {
                let r = (b - a).length() * (c - b).length() * (c - a).length() / (2.0 * cross.length());
                // Out of the bend: from the chord's middle through the bend's point.
                let out = (b - (a + c) * 0.5).normalize_or_zero();
                if best.is_none_or(|x| r < x.2) {
                    best = Some((b, out, r));
                }
            }
            s += step * 0.5;
        }
        best
    }

    /// The same path through other points (moved off parts in its way, say), its normal starting
    /// as this one's does.
    pub fn with_points(&self, pts: Vec<DVec3>) -> CurvePath {
        let up = self.normals.first().copied().unwrap_or(DVec3::Y);
        let path = CurvePath::new(pts, up, self.handle);
        let l = path.length;
        let keys: Vec<(f64, DVec3)> = self.twist.iter().map(|&(f, u)| (f * l, u)).collect();
        path.twisted_through(&keys)
    }

    /// The path turned about itself by `angle` (radians) all along, as a flexible axle turns: its
    /// pieces' cross ridges go round, the path stays where it is.
    pub fn rolled(mut self, angle: f64) -> CurvePath {
        let n = self.pts.len();
        if n < 2 || angle == 0.0 {
            return self;
        }
        let pts = &self.pts;
        let tangent = |k: usize| (pts[(k + 1).min(n - 1)] - pts[k.saturating_sub(1)]).normalize_or_zero();
        for (k, normal) in self.normals.iter_mut().enumerate().take(n) {
            let t = tangent(k);
            if t != DVec3::ZERO {
                *normal = DQuat::from_axis_angle(t, angle) * *normal;
            }
        }
        self
    }
}

/// The baked shape of a body piece by its file name (`axlehol8.dat`), to bend along a path: the
/// app bakes them from the library.
#[derive(Clone)]
pub struct PieceMeshes(pub Arc<PieceMeshFn>);

/// A body piece's baked shape by its file name.
pub type PieceMeshFn = dyn Fn(&str) -> Option<Arc<kb_mesh::PartMesh>> + Send + Sync;

impl std::fmt::Debug for PieceMeshes {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("PieceMeshes")
    }
}

/// Writes body piece `p` (its baked `mesh`) bent along `path`: a point `x` along the run in the
/// piece goes to the path `p.s + x` along, across it as it was. Triangles become type 3 lines,
/// edges type 2 and conditional lines type 5. Edges and conditional lines across the run at the
/// piece's ends are left out, so the bent body has no rings where its pieces meet.
fn bend_piece(lines: &mut Vec<String>, mesh: &kb_mesh::PartMesh, path: &CurvePath, p: &kb_partdata::flex::Piece) {
    let local = |v: [f32; 3]| p.local.transform_point3(DVec3::new(f64::from(v[0]), f64::from(v[1]), f64::from(v[2])));
    // Along the smooth frame, as the live sweep: the saved part turns round its bends as it does.
    let bend = |q: DVec3| path.smooth_frame(p.s + q.x).transform_point3(DVec3::new(0.0, q.y, q.z));
    let num = |x: f64| {
        let r = (x * 1e3).round() / 1e3;
        if r == 0.0 { "0".to_string() } else { r.to_string() }
    };
    let pt = |q: DVec3| {
        let w = bend(q);
        format!("{} {} {}", num(w.x), num(w.y), num(w.z))
    };
    // A mirrored placement turns the faces inside out: wind them the other way.
    let flip = p.local.matrix3.determinant() < 0.0;
    for t in mesh.indices.as_chunks::<3>().0 {
        let [a, b, c] = t.map(|i| local(mesh.vertices[i as usize].pos));
        let (b, c) = if flip { (c, b) } else { (b, c) };
        lines.push(format!("3 16 {} {} {}", pt(a), pt(b), pt(c)));
    }
    // Both ends on the same joint: a line across the run there.
    let at_joint = |a: DVec3, b: DVec3| [0.0, p.len].iter().any(|&x| (a.x - x).abs() < 1e-3 && (b.x - x).abs() < 1e-3);
    for e in mesh.edges.as_chunks::<2>().0 {
        let (a, b) = (local(e[0].pos), local(e[1].pos));
        if !at_joint(a, b) {
            lines.push(format!("2 24 {} {}", pt(a), pt(b)));
        }
    }
    for e in mesh.cond_edges.as_chunks::<2>().0 {
        let (a, b) = (local(e[0].pos), local(e[0].other));
        if !at_joint(a, b) {
            lines.push(format!("5 24 {} {} {} {}", pt(a), pt(b), pt(local(e[0].ctrl_a)), pt(local(e[0].ctrl_b))));
        }
    }
}

/// A body piece stretched along the run so that, on the outside of a bend, it reaches the next
/// one: straight pieces along a curve leave a wedge there, as wide as the part's radius times the
/// turn between them. The overlap on the inside is hidden.
fn close_gap(fam: &PathFamily, path: &CurvePath, p: &kb_partdata::flex::Piece) -> DAffine3 {
    if p.len <= 0.0 {
        return p.local;
    }
    let (a, b) = (path.frame(p.s).matrix3.x_axis, path.frame(p.s + p.len).matrix3.x_axis);
    let turn = a.dot(b).clamp(-1.0, 1.0).dacos();
    let gap = fam.radius * turn * GAP_MARGIN;
    DAffine3::from_scale(DVec3::new((p.len + gap) / p.len, 1.0, 1.0)) * p.local
}

/// How much more than the outside wedge a body piece is stretched by.
const GAP_MARGIN: f64 = 1.25;

/// A point on a cubic Bézier.
fn bezier(p: [DVec3; 4], t: f64) -> DVec3 {
    let u = 1.0 - t;
    p[0] * (u * u * u) + p[1] * (3.0 * u * u * t) + p[2] * (3.0 * u * t * t) + p[3] * (t * t * t)
}

/// The tightest bend a cut part is laid out with (LDU): a cable (a twisting family) no tighter
/// than its `min_bend`, which it bends round easily; a tube or hose no tighter than its own
/// radius, so it never folds into a kink but can still be bent tight on purpose (and warned
/// about).
fn roundest_bend(fam: &PathFamily) -> f64 {
    if fam.twist { fam.min_bend } else { fam.radius }
}

/// Rod steps settling a part in Build ([`Curve::settled`]): about 2.5 ms for a 200 LDU hose
/// (release), within about 1.5 LDU of where thousands of steps take it.
const SETTLE_STEPS: usize = 120;

/// It settles as an elastic rod in Build and Simulate: hoses, tubes and cables, not a flexible
/// axle (it carries turning, and stays on its points).
pub fn settles(fam: &PathFamily) -> bool {
    !fam.transmits
}

/// Its weight against its stiffness for the rod ([`crate::rod::Rod::sag`]): its family's `sag`
/// (`data/flex.ron`), else the floppier (the tighter it bends easily), the more it hangs: a thin
/// cable (bends easily round 10 LDU) 0.05, a pneumatic tube (20) a quarter of that, a rigid hose
/// (60) almost none.
pub fn weight(fam: &PathFamily) -> f64 {
    fam.sag.unwrap_or_else(|| 0.05 * (10.0 / fam.min_bend.max(10.0)).powi(2))
}

/// The tightest bend along `pts` (LDU): the smallest radius of a circle through three points
/// in a row; infinite when straight.
fn tightest(pts: &[DVec3]) -> f64 {
    pts.windows(3)
        .filter_map(|w| {
            let (a, b, c) = (w[1] - w[0], w[2] - w[1], w[2] - w[0]);
            let area2 = a.cross(b).length();
            (area2 > 1e-12).then(|| a.length() * b.length() * c.length() / (2.0 * area2))
        })
        .fold(f64::INFINITY, f64::min)
}

fn polyline_length(start: DVec3, pts: &[DVec3]) -> f64 {
    let mut prev = start;
    pts.iter().map(|p| std::mem::replace(&mut prev, *p).distance(*p)).sum()
}

/// Why a path can't be fitted.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FitError {
    /// Even the shortest path between the ends is this much longer than the part (LDU).
    Short(f64),
    /// The part is this much longer than the path can be made (LDU).
    Long(f64),
    /// A cut part's path is this much longer than its longest stock (LDU).
    Stock(f64),
}

impl std::fmt::Display for FitError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FitError::Short(by) => write!(f, "{by:.1} LDU too short to reach"),
            FitError::Long(by) => write!(f, "{by:.1} LDU too long for the gap"),
            FitError::Stock(by) => write!(f, "{by:.1} LDU longer than the longest stock"),
        }
    }
}

/// A knot of the bent middle: where the path passes, which way, its handles' weights, and
/// whether an arc (its samples, ending on the next knot) leads to the next knot instead of a
/// Bézier.
#[derive(Debug, Clone)]
struct Knot {
    p: DVec3,
    t: DVec3,
    w_in: f64,
    w_out: f64,
    arc: Option<Vec<DVec3>>,
}

/// The bent middle's knots, first and last the ends' bend points.
#[derive(Debug, Clone)]
struct Middle {
    knots: Vec<Knot>,
}

/// A path's pieces before it is sized: each end's point and way out, how far the straight runs
/// reach behind and in front of each end's point, the middle, and the first end's part pose.
struct Pieces {
    ends: [(DVec3, DVec3); 2],
    behind: f64,
    out: f64,
    middle: Middle,
    first: DAffine3,
    last: DAffine3,
}

impl Middle {
    /// The middle's samples (without its first point) for handle scale `k`.
    fn sample(&self, k: f64) -> Vec<DVec3> {
        let mut pts = Vec::with_capacity(self.knots.len() * SAMPLES);
        for w in self.knots.windows(2) {
            let (a, b) = (&w[0], &w[1]);
            if let Some(arc) = &a.arc {
                pts.extend_from_slice(arc);
                continue;
            }
            let c = a.p.distance(b.p);
            let ctrl = [a.p, a.p + a.t * (k * a.w_out * c), b.p - b.t * (k * b.w_in * c), b.p];
            pts.extend((1..=SAMPLES).map(|j| bezier(ctrl, j as f64 / SAMPLES as f64)));
        }
        pts
    }

    fn length(&self, k: f64) -> f64 {
        polyline_length(self.knots[0].p, &self.sample(k))
    }

    /// The smallest handle scale: every Bézier handle at least `bend` (LDU).
    fn floor(&self, bend: f64) -> f64 {
        self.knots
            .windows(2)
            .filter(|w| w[0].arc.is_none())
            .map(|w| {
                let c = w[0].p.distance(w[1].p);
                let w = w[0].w_out.min(w[1].w_in);
                if c * w > 1e-9 { bend / (c * w) } else { 0.0 }
            })
            .fold(0.0, f64::max)
    }

    /// The largest handle scale searched.
    fn ceiling(&self) -> f64 {
        let w = self.knots.iter().flat_map(|k| [k.w_in, k.w_out]).filter(|w| *w > 1e-9).fold(f64::MAX, f64::min);
        MAX_HANDLE / w.min(1.0)
    }

    /// The handle scales searched and the middle's length at each.
    fn search(&self, bend: f64) -> (Vec<f64>, Vec<f64>) {
        let (first, last) = (self.floor(bend), self.ceiling());
        let first = first.min(last);
        let scales: Vec<f64> = (0..=HANDLE_STEPS).map(|i| first + (last - first) * i as f64 / HANDLE_STEPS as f64).collect();
        let lengths = scales.iter().map(|k| self.length(*k)).collect();
        (scales, lengths)
    }

    /// The handle scale that makes the middle `target` long, starting from `near` (the last
    /// frame's): the crossing nearest it, found by walking out from it in growing steps and then
    /// bisecting. A part that moves a little then bends a little, never jumping to another fit,
    /// and it takes a few dozen lengths instead of the whole search. `None` when there is no
    /// crossing on the way it walks (it then turns back down past the shortest): use [`Self::fit`].
    fn fit_near(&self, target: f64, bend: f64, near: f64) -> Option<f64> {
        let (floor, ceil) = (self.floor(bend), self.ceiling());
        let floor = floor.min(ceil);
        let k0 = near.clamp(floor, ceil);
        let f0 = self.length(k0) - target;
        if f0.abs() <= 1e-9 {
            return Some(k0);
        }
        // Too short: longer handles; too long: shorter ones. Each step must keep moving the
        // length the same way, else it has passed the shortest (no crossing this way).
        let up = f0 < 0.0;
        let (mut a, mut fa) = (k0, f0);
        let mut step = (k0.abs() * 0.01).max(1e-4);
        for _ in 0..40 {
            let b = if up { (a + step).min(ceil) } else { (a - step).max(floor) };
            if b == a {
                return None;
            }
            let fb = self.length(b) - target;
            if fb.signum() != fa.signum() || fb == 0.0 {
                let (mut lo, mut hi) = if up { (a, b) } else { (b, a) };
                for _ in 0..50 {
                    let mid = 0.5 * (lo + hi);
                    if self.length(mid) < target {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                return Some(hi);
            }
            if fb.abs() >= fa.abs() {
                return None;
            }
            (a, fa) = (b, fb);
            step *= 2.0;
        }
        None
    }

    /// The handle scale that makes the middle `target` long.
    fn fit(&self, target: f64, bend: f64) -> Result<f64, FitError> {
        let (scales, lengths) = self.search(bend);
        let (min_at, min) = lengths.iter().copied().enumerate().min_by(|x, y| x.1.total_cmp(&y.1)).unwrap_or((0, 0.0));
        if target < min - TOLERANCE {
            return Err(FitError::Short(min - target));
        }
        let Some(hi) = (min_at..scales.len()).find(|&i| lengths[i] >= target) else {
            return Err(FitError::Long(target - lengths[scales.len() - 1]));
        };
        let (mut lo, mut hi) = (scales[if hi > min_at { hi - 1 } else { hi }], scales[hi]);
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if self.length(mid) < target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        Ok(hi)
    }

    /// The tightest bend radius of its Bézier spans at handle scale `k` (LDU; arcs round guide
    /// circles are left out: their radius is the guide's).
    fn tightest(&self, k: f64) -> f64 {
        let mut least = f64::INFINITY;
        for w in self.knots.windows(2) {
            let (a, b) = (&w[0], &w[1]);
            if a.arc.is_some() {
                continue;
            }
            let c = a.p.distance(b.p);
            let ctrl = [a.p, a.p + a.t * (k * a.w_out * c), b.p - b.t * (k * b.w_in * c), b.p];
            // A sample before the span, along the way in, so the bend at the knot counts too.
            let before = a.p - a.t * (c / SAMPLES as f64);
            let pts: Vec<DVec3> = std::iter::once(before).chain((0..=SAMPLES).map(|j| bezier(ctrl, j as f64 / SAMPLES as f64))).collect();
            least = least.min(tightest(&pts));
        }
        least
    }

    /// This middle with its knots' handles lengthened, each on its own, so that at handle scale
    /// `k` it bends no tighter than `radius`, as short as that allows; when no lengthening does,
    /// the roundest found. Unchanged when it already is that round.
    fn rounded(&self, k: f64, radius: f64) -> Middle {
        if self.tightest(k) >= radius {
            return self.clone();
        }
        // Better: round enough and shorter, else rounder.
        let score = |m: &Middle| {
            let r = m.tightest(k);
            if r >= radius { (1, -m.length(k)) } else { (0, r) }
        };
        let better = |a: (i32, f64), b: (i32, f64)| a.0 > b.0 || (a.0 == b.0 && a.1 > b.1);
        let mut best = self.clone();
        let mut best_score = score(&best);
        // All together first (a hairpin wants both ends' handles longer), then each on its own.
        for &m in &ROUND_SCALES[1..] {
            let mut t = self.clone();
            for kn in &mut t.knots {
                kn.w_in *= m;
                kn.w_out *= m;
            }
            let sc = score(&t);
            if better(sc, best_score) {
                best = t;
                best_score = sc;
            }
        }
        // Each knot's handles in turn, a few rounds (a knot's best depends on its neighbours').
        for _ in 0..3 {
            let mut changed = false;
            for i in 0..best.knots.len() {
                for &m in &ROUND_SCALES {
                    let mut t = best.clone();
                    let base = &self.knots[i];
                    t.knots[i].w_in = base.w_in * m;
                    t.knots[i].w_out = base.w_out * m;
                    if (t.knots[i].w_in - best.knots[i].w_in).abs() < 1e-12 {
                        continue;
                    }
                    let sc = score(&t);
                    if better(sc, best_score) {
                        best = t;
                        best_score = sc;
                        changed = true;
                    }
                }
            }
            if !changed {
                break;
            }
        }
        best
    }

    /// The shortest the middle can be.
    fn shortest(&self, bend: f64) -> f64 {
        self.search(bend).1.into_iter().fold(f64::MAX, f64::min)
    }
}

/// Where a path from `p` (projected onto the circle's plane) meets circle (`c`, `n`, `r`) going
/// round it with `sign` (+1 right-handed about `n`). `leaving`: the point where a path leaves the
/// circle towards `p` instead.
fn tangent_point(c: DVec3, n: DVec3, r: f64, sign: f64, p: DVec3, leaving: bool) -> DVec3 {
    let q = p - n * (p - c).dot(n);
    let d = q - c;
    let dist = d.length();
    if dist <= r + 1e-9 {
        let dir = if dist > 1e-9 { d / dist } else { n.any_orthonormal_vector() };
        return c + dir * r;
    }
    let a = (r / dist).dacos();
    let along = |e: DVec3| sign * n.cross(e - c);
    [a, -a]
        .into_iter()
        .map(|ang| c + DQuat::from_axis_angle(n, ang) * (d / dist) * r)
        .find(|e| if leaving { (q - *e).dot(along(*e)) > 0.0 } else { (*e - q).dot(along(*e)) > 0.0 })
        .unwrap_or(c + d / dist * r)
}

impl Curve {
    /// Part ids its ends and guide points sit in, in that order ([`Helper::anchors`]).
    pub fn anchors(&self) -> Vec<SmolStr> {
        self.ends.iter().filter_map(|e| e.on.clone()).chain(self.guides.iter().filter_map(|g| g.on().cloned())).collect()
    }

    /// Each end's and guide point's part pose, given the anchors' (in [`Curve::anchors`] order).
    pub fn poses(&self, anchors: &[DAffine3]) -> Result<(Vec<DAffine3>, Vec<DAffine3>), String> {
        let mut it = anchors.iter();
        let mut take = |on: Option<&SmolStr>| match on {
            Some(id) => it.next().copied().ok_or_else(|| format!("no pose for {id}")),
            None => Ok(DAffine3::IDENTITY),
        };
        let ends = self.ends.iter().map(|e| take(e.on.as_ref())).collect::<Result<_, _>>()?;
        let guides = self.guides.iter().map(|g| take(g.on())).collect::<Result<_, _>>()?;
        Ok((ends, guides))
    }

    /// The ends (point, way out) in the file frame.
    fn end_points(&self, ends: &[DAffine3]) -> Result<[(DVec3, DVec3); 2], String> {
        let at = |k: usize| {
            let (e, x) = (&self.ends[k], ends[k]);
            let d = (x.matrix3 * e.axis).normalize_or_zero();
            if d == DVec3::ZERO { Err("an end has no axis".to_string()) } else { Ok((x.transform_point3(e.at), d)) }
        };
        Ok([at(0)?, at(1)?])
    }

    /// Each end's straight run, given the anchors' poses (in [`Curve::anchors`] order, the file
    /// frame): where the part's very end is and the way the run goes out of it. The run is
    /// `fam.straight_end` long, as [`Curve::layout`] lays it.
    pub fn end_runs(&self, fam: &PathFamily, anchors: &[DAffine3]) -> Result<[(DVec3, DVec3); 2], String> {
        let (ends, _) = self.poses(anchors)?;
        let [(ca, da), (cb, db)] = self.end_points(&ends)?;
        Ok([(ca - da * fam.seat, da), (cb - db * fam.seat, db)])
    }

    /// The shape it takes as a real one would (plan `swept-curves.md`, "Settling in Drive mode"):
    /// laid out, then settled as an elastic rod ([`crate::rod`]) of the same length, bending as
    /// little as it can, a little under its weight, through its guide points (free to slide through
    /// them). Drive mode's rod starts from it; Build keeps the layout. A flexible axle (it carries
    /// turning) or a part wound round a circle keeps its layout.
    pub fn settled(&self, fam: &PathFamily, anchors: &[DAffine3]) -> Result<CurvePath, String> {
        let path = self.layout(fam, anchors)?;
        if !settles(fam) || self.guides.iter().any(|g| matches!(g, Guide::Circle { .. })) {
            return Ok(path);
        }
        let [(a, da), (b, db)] = self.end_runs(fam, anchors)?;
        let (_, guides) = self.poses(anchors)?;
        let ends = [crate::rod::EndRun { at: a, dir: da }, crate::rod::EndRun { at: b, dir: db }];
        let mut rod = crate::rod::Rod::new(path.points(), path.length, fam.straight_end, ends);
        rod.sag = DVec3::Y * weight(fam);
        for (g, x) in self.guides.iter().zip(&guides) {
            if let Guide::Point { at, .. } = g {
                rod.pin_near(x.transform_point3(*at));
            }
        }
        rod.settle(SETTLE_STEPS);
        Ok(path.with_points(rod.points().to_vec()))
    }

    /// The curve with its free guide points made anew so its layout runs along `pts` (a shape it
    /// settled to, end to end, in the file frame, for anchors at `anchors`): its ends and its
    /// guide points in parts (and circles) kept, and the fewest free points that lay it within
    /// `tol` of `pts` (LDU), each aimed along it. *Relax* and *Keep pose* save a settled shape so:
    /// it stays editable, and lays out the same wherever it is opened. Points are kept at least
    /// one and a half times the family's easy bend apart (its handles stay round) and out of its
    /// ends' straight runs. A cut part's handles are a third of each span, as a smooth curve's.
    pub fn through_shape(&self, fam: &PathFamily, anchors: &[DAffine3], pts: &[DVec3], tol: f64) -> Result<Curve, String> {
        if pts.len() < 3 {
            return Err("no shape to keep".into());
        }
        let mut c = self.clone();
        c.guides.retain(|g| g.on().is_some() || matches!(g, Guide::Circle { .. }));
        if let Size::Handle(_) = c.size {
            c.size = Size::Handle(1.0 / 3.0);
        }
        let mut dist = Vec::with_capacity(pts.len());
        let mut acc = 0.0;
        for (k, p) in pts.iter().enumerate() {
            if k > 0 {
                acc += p.distance(pts[k - 1]);
            }
            dist.push(acc);
        }
        let nearest = |p: DVec3| {
            pts.iter().zip(&dist).min_by(|a, b| a.0.distance_squared(p).total_cmp(&b.0.distance_squared(p))).map_or(0.0, |(_, d)| *d)
        };
        // Where along the shape each kept guide is.
        let (_, gx) = c.poses(anchors)?;
        let mut places: Vec<f64> = c
            .guides
            .iter()
            .zip(&gx)
            .map(|(g, x)| match g {
                Guide::Point { at, .. } | Guide::Circle { at, .. } => nearest(x.transform_point3(*at)),
            })
            .collect();
        let spacing = fam.min_bend;
        let ends_held = fam.straight_end + 0.5 * spacing;
        let mut path = c.layout(fam, anchors)?;
        let off = |p: &CurvePath| (1..pts.len() - 1).map(|k| p.distance_to(pts[k])).fold(0.0, f64::max);
        let mut was = off(&path);
        for _ in 0..MAX_SHAPE_POINTS {
            if was <= tol {
                break;
            }
            // The points of the shape furthest from the path that can take a point, worst first,
            // each a spacing from the others tried.
            let mut far: Vec<(usize, f64)> = (1..pts.len() - 1)
                .filter(|&i| dist[i] > ends_held && acc - dist[i] > ends_held && places.iter().all(|s| (s - dist[i]).abs() >= spacing))
                .map(|i| (i, path.distance_to(pts[i])))
                .collect();
            far.sort_by(|a, b| b.1.total_cmp(&a.1));
            let mut tried: Vec<f64> = Vec::new();
            let mut best: Option<(Curve, CurvePath, f64, usize, f64)> = None;
            for &(i, _) in &far {
                if tried.len() >= SHAPE_TRIES {
                    break;
                }
                if tried.iter().any(|s| (s - dist[i]).abs() < spacing) {
                    continue;
                }
                tried.push(dist[i]);
                let at = places.partition_point(|s| *s < dist[i]);
                let dir = (pts[i + 1] - pts[i - 1]).normalize_or_zero();
                let mut next = c.clone();
                next.guides.insert(
                    at,
                    Guide::Point { on: None, at: pts[i], dir: (dir != DVec3::ZERO).then_some(dir), w_in: 1.0, w_out: 1.0, up: None },
                );
                // A point the length can't be laid through is no use.
                let Ok(p) = next.layout(fam, anchors) else { continue };
                let o = off(&p);
                if best.as_ref().is_none_or(|b| o < b.2) {
                    best = Some((next, p, o, at, dist[i]));
                }
            }
            // No point brings it nearer: as near as it gets.
            let Some((next, p, o, at, s)) = best.filter(|b| b.2 < was) else { break };
            (c, path, was) = (next, p, o);
            places.insert(at, s);
        }
        Ok(c)
    }

    /// The bent middle's knots, between the ends' bend points `qa` (leaving along `da`) and `qb`
    /// (arriving along `-db`).
    fn middle(&self, qa: DVec3, da: DVec3, qb: DVec3, db: DVec3, guides: &[DAffine3]) -> Middle {
        enum Raw {
            Point { p: DVec3, t: Option<DVec3>, w_in: f64, w_out: f64 },
            Circle { c: DVec3, n: DVec3, r: f64, sign: f64 },
        }
        let raw: Vec<Raw> = self
            .guides
            .iter()
            .zip(guides)
            .map(|(g, x)| match g {
                Guide::Point { at, dir, w_in, w_out, .. } => Raw::Point {
                    p: x.transform_point3(*at),
                    t: dir.map(|d| (x.matrix3 * d).normalize_or_zero()).filter(|d| *d != DVec3::ZERO),
                    w_in: *w_in,
                    w_out: *w_out,
                },
                Guide::Circle { at, axis, r, wind, .. } => Raw::Circle {
                    c: x.transform_point3(*at),
                    n: (x.matrix3 * *axis).normalize_or_zero(),
                    r: *r,
                    sign: if *wind == Wind::Ccw { 1.0 } else { -1.0 },
                },
            })
            .collect();
        // Where each guide is, for its neighbours' tangents (a circle: its centre).
        let centre = |i: usize| match &raw[i] {
            Raw::Point { p, .. } => *p,
            Raw::Circle { c, .. } => *c,
        };
        let before = |i: usize| if i == 0 { qa } else { centre(i - 1) };
        let after = |i: usize| if i + 1 == raw.len() { qb } else { centre(i + 1) };
        let mut knots = vec![Knot { p: qa, t: da, w_in: 1.0, w_out: self.ends[0].w, arc: None }];
        for (i, g) in raw.iter().enumerate() {
            match g {
                Raw::Point { p, t, w_in, w_out } => {
                    knots.push(Knot { p: *p, t: t.unwrap_or(DVec3::ZERO), w_in: *w_in, w_out: *w_out, arc: None });
                }
                &Raw::Circle { c, n, r, sign } => {
                    let along = |e: DVec3| (sign * n.cross(e - c)).normalize_or_zero();
                    let e = tangent_point(c, n, r, sign, before(i), false);
                    let x = tangent_point(c, n, r, sign, after(i), true);
                    // The turn from e to x going round, in (0, 2π].
                    let (u, v) = (e - c, x - c);
                    let mut turn = sign * n.dot(u.cross(v)).datan2(u.dot(v));
                    if turn <= 1e-9 {
                        turn += std::f64::consts::TAU;
                    }
                    let steps = ((turn * r / ARC_STEP).ceil() as usize).max(2);
                    let arc = (1..=steps).map(|j| c + DQuat::from_axis_angle(n, sign * turn * j as f64 / steps as f64) * u).collect();
                    knots.push(Knot { p: e, t: along(e), w_in: 1.0, w_out: 1.0, arc: Some(arc) });
                    knots.push(Knot { p: x, t: along(x), w_in: 1.0, w_out: 1.0, arc: None });
                }
            }
        }
        knots.push(Knot { p: qb, t: -db, w_in: self.ends[1].w, w_out: 1.0, arc: None });
        // Points without a way: along the path, from the knot before to the one after.
        for i in 1..knots.len() - 1 {
            if knots[i].t == DVec3::ZERO {
                knots[i].t = (knots[i + 1].p - knots[i - 1].p).normalize_or_zero();
            }
        }
        Middle { knots }
    }

    /// The path's pieces, given its anchors' poses.
    fn pieces(&self, fam: &PathFamily, anchors: &[DAffine3]) -> Result<Pieces, String> {
        let (ends, guides) = self.poses(anchors)?;
        let [(ca, da), (cb, db)] = self.end_points(&ends)?;
        let (behind, out) = (fam.seat, fam.straight_end - fam.seat);
        let middle = self.middle(ca + da * out, da, cb + db * out, db, &guides);
        Ok(Pieces { ends: [(ca, da), (cb, db)], behind, out, middle, first: ends[0], last: ends[1] })
    }

    /// The path, given its anchors' poses (in [`Curve::anchors`] order, the file frame), sized by
    /// its own [`Curve::size`].
    pub fn layout(&self, fam: &PathFamily, anchors: &[DAffine3]) -> Result<CurvePath, String> {
        self.layout_sized(fam, anchors, self.size)
    }

    /// The path sized by `size` instead (a cut part in Simulate keeps the length it was cut to).
    pub fn layout_sized(&self, fam: &PathFamily, anchors: &[DAffine3], size: Size) -> Result<CurvePath, String> {
        self.layout_near(fam, anchors, size, None).map(|(path, _)| path)
    }

    /// The same, a length met from handle scale `near` (the one it had a frame ago: see
    /// `Middle::fit_near`), with the handle scale it has now. Simulate lays a moving curve out so,
    /// frame after frame, so its shape changes smoothly.
    pub fn layout_near(&self, fam: &PathFamily, anchors: &[DAffine3], size: Size, near: Option<f64>) -> Result<(CurvePath, f64), String> {
        let Pieces { ends: [(ca, da), (cb, db)], behind, out, mut middle, first, last } = self.pieces(fam, anchors)?;
        let straight = 2.0 * (behind + out);
        let bend = fam.min_bend / 2.0;
        let k = match size {
            Size::Length(l) => {
                if l - straight <= 0.0 {
                    return Err("the part is too short to bend".into());
                }
                match near.and_then(|k| middle.fit_near(l - straight, bend, k)) {
                    Some(k) => k,
                    None => match middle.fit(l - straight, bend) {
                        Ok(k) => k,
                        // A wire longer than its gap bows out, as a real one's slack does.
                        Err(FitError::Long(_)) if self.guides.is_empty() && matches!(fam.fit, EndFit::Plug(_)) => {
                            return self.bowed(fam, anchors, l, [(ca, da), (cb, db)], out);
                        }
                        Err(e) => return Err(e.to_string()),
                    },
                }
            }
            Size::Handle(k) => {
                // No kinks: the handles grow until it is round enough ([`roundest_bend`]).
                let k = k.max(middle.floor(bend));
                middle = middle.rounded(k, roundest_bend(fam));
                if fam.length == PathLength::Cut {
                    let over = middle.length(k) + straight - fam.longest();
                    if over > TOLERANCE {
                        return Err(FitError::Stock(over).to_string());
                    }
                }
                k
            }
        };
        let mut pts = vec![ca - da * behind, middle.knots[0].p];
        pts.extend(middle.sample(k));
        pts.push(cb - db * behind);
        // The cross turns with the first end's part: its normal starts on its `up`, else that
        // part's Y (or X).
        let up_of = |e: &CurveEnd, x: DAffine3, d: DVec3| {
            e.up.map(|u| x.matrix3 * u)
                .into_iter()
                .chain([x.matrix3.y_axis, x.matrix3.x_axis])
                .map(|v| v.reject_from_normalized(d))
                .find(|v| v.length() > 0.1)
                .unwrap_or(d.any_orthonormal_vector())
                .normalize()
        };
        let path = CurvePath::new(pts, up_of(&self.ends[0], first, da), k);
        if !fam.twist {
            return Ok((path, k));
        }
        // A twisting family: the far end faces its way too, and each point with an `up` its way,
        // the path rolling evenly between them.
        let (_, guides) = self.poses(anchors)?;
        let mut keys: Vec<(f64, DVec3)> = self
            .guides
            .iter()
            .zip(&guides)
            .filter_map(|(g, x)| match g {
                Guide::Point { at, up: Some(u), .. } => Some((path.nearest(x.transform_point3(*at)), x.matrix3 * *u)),
                _ => None,
            })
            .collect();
        keys.push((path.length, up_of(&self.ends[1], last, db)));
        Ok((path.twisted_through(&keys), k))
    }

    /// Laid out `length` long through a bow point when its ends are too close for that length
    /// (a wire's slack): the point is out to the side of the middle between the ends' bend
    /// points (the way both ends face, when they face the same way), as little as lets the
    /// length fit. The point is not kept: the layout makes it each time.
    fn bowed(
        &self,
        fam: &PathFamily,
        anchors: &[DAffine3],
        length: f64,
        ends: [(DVec3, DVec3); 2],
        out: f64,
    ) -> Result<(CurvePath, f64), String> {
        let [(ca, da), (cb, db)] = ends;
        let (qa, qb) = (ca + da * out, cb + db * out);
        let chord = qb - qa;
        let mid = (qa + qb) / 2.0;
        let together = da + db;
        let side = chord.cross(DVec3::Y);
        let way = if together.length() > 1.0 {
            together.normalize()
        } else if side.length() > 1e-6 {
            side.normalize()
        } else {
            chord.any_orthonormal_vector()
        };
        let step = (length / 40.0).max(1.0);
        (1..=40)
            .map(|i| f64::from(i) * step)
            .find_map(|h| {
                let mut c = self.clone();
                c.guides.push(Guide::Point { on: None, at: mid + way * h, dir: None, w_in: 1.0, w_out: 1.0, up: None });
                c.layout_near(fam, anchors, Size::Length(length), None).ok()
            })
            .ok_or_else(|| FitError::Long(length - chord.length()).to_string())
    }

    /// The shortest the path can be between where its ends and guide points are (LDU): a
    /// fixed-length part reaches when it is at least this long.
    pub fn shortest(&self, fam: &PathFamily, anchors: &[DAffine3]) -> Result<f64, String> {
        let Pieces { behind, out, middle, .. } = self.pieces(fam, anchors)?;
        Ok(middle.shortest(fam.min_bend / 2.0) + 2.0 * (behind + out))
    }

    /// Whether a part `length` long reaches between where its ends and guide points are.
    pub fn reaches(&self, fam: &PathFamily, anchors: &[DAffine3], length: f64) -> bool {
        self.shortest(fam, anchors).is_ok_and(|s| s <= length + TOLERANCE)
    }

    /// The stock a cut part `length` long is cut from: the shortest that long or longer.
    pub fn stock(fam: &PathFamily, length: f64) -> Option<&PathPart> {
        fam.parts.iter().find(|p| p.length >= length - TOLERANCE)
    }

    /// The bent part along a path, as the lines of an embedded member (after its `0 FILE` line).
    /// With `meshes`, the body pieces are bent along the path as plain geometry (as LDCad's
    /// `deform`): no wedges or steps on a bend. Without, they are placed straight, stretched to
    /// close the wedges ([`close_gap`]).
    pub fn member(&self, fam: &PathFamily, path: &CurvePath, meshes: Option<&PieceMeshes>) -> Vec<String> {
        let what = match fam.length {
            PathLength::Fixed => format!("0 ~{} bent between two holes (Kinebrick Studio)", self.part),
            // A wire sold in one length (8886): named so.
            PathLength::Cut if !self.part.is_empty() && fam.stock.iter().any(|s| s.name == self.part.as_str()) => {
                format!("0 ~{} wire {} LDU long, bent (Kinebrick Studio)", self.part, (path.length * 100.0).round() / 100.0)
            }
            // A device's own wire (a motor's lead): its length is the device's.
            PathLength::Cut if !fam.coiled.is_empty() => {
                format!("0 ~Device wire {} LDU long, bent (Kinebrick Studio)", (path.length * 100.0).round() / 100.0)
            }
            PathLength::Cut => {
                let from = Curve::stock(fam, path.length).map_or(self.family.as_str(), |p| p.part.as_str());
                format!("0 ~{from} cut to {} LDU and bent (Kinebrick Studio)", (path.length * 100.0).round() / 100.0)
            }
        };
        let mut lines = vec![
            what,
            format!("0 Name: {}", self.file),
            "0 !LDRAW_ORG Unofficial_Part".to_string(),
            format!("0 !KEYWORDS {}, {}, generated", self.part, self.family.replace('_', " ")),
            "0 BFC CERTIFY CCW".to_string(),
        ];
        for p in fam.pieces(path.length, PIECE) {
            // Our own donors stay references, so the file needs no triangles for them.
            if p.len > 0.0
                && !is_donor(&p.file)
                && let Some(mesh) = meshes.and_then(|m| (m.0)(&p.file))
            {
                bend_piece(&mut lines, &mesh, path, &p);
                continue;
            }
            let xform = path.frame(p.s) * close_gap(fam, path, &p);
            lines.push(format_line(&Line::Ref { color: ColorCode(16), xform: snap(xform), file: PartName::new(&p.file) }));
        }
        lines
    }

    /// A flexible axle turns both its ends' parts when both holes key it.
    pub fn couples(&self, fam: &PathFamily) -> bool {
        fam.transmits && self.ends.iter().all(|e| e.on.is_some() && e.hole == Hole::Axle)
    }

    /// Reads the intent lines of a `CURVE` helper (either version).
    pub fn parse(intent: &[String]) -> Option<Curve> {
        if intent.iter().any(|l| get(l, "family").is_some()) { Curve::parse_v2(intent) } else { Curve::parse_v1(intent) }
    }

    fn parse_v2(intent: &[String]) -> Option<Curve> {
        let head = intent.iter().find(|l| get(l, "family").is_some())?;
        let num = |l: &str, key: &str, or: f64| get(l, key).and_then(|v| v.parse::<f64>().ok()).unwrap_or(or);
        let on = |l: &str| get(l, "on").map(SmolStr::from);
        let mut ends = [None, None];
        let mut guides = Vec::new();
        for l in intent {
            if let Some(which) = get(l, "end") {
                let k = match which {
                    w if w.eq_ignore_ascii_case("a") => 0,
                    w if w.eq_ignore_ascii_case("b") => 1,
                    _ => return None,
                };
                ends[k] = Some(CurveEnd {
                    on: on(l),
                    at: parse_v3(get(l, "at")?)?,
                    axis: parse_v3(get(l, "axis")?)?.normalize_or_zero(),
                    hole: if get(l, "hole").is_some_and(|h| h.eq_ignore_ascii_case("axle")) { Hole::Axle } else { Hole::Round },
                    w: num(l, "w", 1.0),
                    up: get(l, "up").and_then(parse_v3).map(|u| u.normalize_or_zero()).filter(|u| *u != DVec3::ZERO),
                });
            } else if l.split_whitespace().next().is_some_and(|w| w.eq_ignore_ascii_case("point")) {
                guides.push(Guide::Point {
                    on: on(l),
                    at: parse_v3(get(l, "at")?)?,
                    dir: get(l, "dir").and_then(parse_v3).map(|d| d.normalize_or_zero()),
                    w_in: num(l, "in", 1.0),
                    w_out: num(l, "out", 1.0),
                    up: get(l, "up").and_then(parse_v3).map(|u| u.normalize_or_zero()).filter(|u| *u != DVec3::ZERO),
                });
            } else if l.split_whitespace().next().is_some_and(|w| w.eq_ignore_ascii_case("circle")) {
                guides.push(Guide::Circle {
                    on: on(l),
                    at: parse_v3(get(l, "at")?)?,
                    axis: parse_v3(get(l, "axis")?)?.normalize_or_zero(),
                    r: get(l, "r")?.parse().ok().filter(|r: &f64| *r > 0.0)?,
                    wind: if get(l, "wind").is_some_and(|w| w.eq_ignore_ascii_case("cw")) { Wind::Cw } else { Wind::Ccw },
                });
            }
        }
        let size = match (get(head, "length"), get(head, "handle")) {
            (Some(l), _) => Size::Length(l.parse().ok().filter(|l: &f64| *l > 0.0)?),
            (None, Some(k)) => Size::Handle(k.parse().ok().filter(|k: &f64| *k > 0.0)?),
            (None, None) => Size::Handle(CUT_HANDLE),
        };
        let [Some(a), Some(b)] = ends else { return None };
        Some(Curve {
            family: get(head, "family")?.into(),
            part: get(head, "part").unwrap_or("").into(),
            colour: get(head, "colour").and_then(|c| c.parse().ok()).unwrap_or(0),
            size,
            file: get(head, "file")?.into(),
            ends: [a, b],
            guides,
        })
    }

    /// B5's lines: `kind=axle|hose part= colour= length= file=`, two `end=<id> at= axis= hole=`,
    /// `via=` points.
    fn parse_v1(intent: &[String]) -> Option<Curve> {
        let head = intent.iter().find(|l| get(l, "kind").is_some())?;
        let kind = match get(head, "kind")? {
            k if k.eq_ignore_ascii_case("axle") => CurveKind::Axle,
            k if k.eq_ignore_ascii_case("hose") => CurveKind::Hose,
            _ => return None,
        };
        let ends: Vec<CurveEnd> = intent
            .iter()
            .filter_map(|l| {
                Some(CurveEnd {
                    on: Some(get(l, "end")?.into()),
                    at: parse_v3(get(l, "at")?)?,
                    axis: parse_v3(get(l, "axis")?)?.normalize_or_zero(),
                    hole: if get(l, "hole").is_some_and(|h| h.eq_ignore_ascii_case("round")) { Hole::Round } else { Hole::Axle },
                    w: 1.0,
                    up: None,
                })
            })
            .collect();
        let guides = intent
            .iter()
            .filter_map(|l| parse_v3(get(l, "via")?))
            .map(|at| Guide::Point { on: None, at, dir: None, w_in: 1.0, w_out: 1.0, up: None })
            .collect();
        Some(Curve {
            family: kind.family().into(),
            part: get(head, "part")?.into(),
            colour: get(head, "colour").and_then(|c| c.parse().ok()).unwrap_or(0),
            size: Size::Length(get(head, "length")?.parse().ok().filter(|l: &f64| *l > 0.0)?),
            file: get(head, "file")?.into(),
            ends: <[CurveEnd; 2]>::try_from(ends).ok()?,
            guides,
        })
    }

    /// The intent lines (version 2).
    /// The curve once its file's frame moves by `x`: what isn't on a part is in that frame.
    pub fn moved(&self, x: DAffine3) -> Curve {
        let mut c = self.clone();
        for e in c.ends.iter_mut().filter(|e| e.on.is_none()) {
            e.at = x.transform_point3(e.at);
            e.axis = x.transform_vector3(e.axis);
            e.up = e.up.map(|u| x.transform_vector3(u));
        }
        for g in &mut c.guides {
            match g {
                Guide::Point { on: None, at, dir, up, .. } => {
                    *at = x.transform_point3(*at);
                    *dir = dir.map(|d| x.transform_vector3(d));
                    *up = up.map(|u| x.transform_vector3(u));
                }
                Guide::Circle { on: None, at, axis, .. } => {
                    *at = x.transform_point3(*at);
                    *axis = x.transform_vector3(*axis);
                }
                _ => {}
            }
        }
        c
    }

    pub fn intent(&self) -> Vec<String> {
        let num = |x: f64| ((x * 1e6).round() / 1e6).to_string();
        let size = match self.size {
            Size::Length(l) => format!("length={}", num(l)),
            Size::Handle(k) => format!("handle={}", num(k)),
        };
        let part = if self.part.is_empty() { String::new() } else { format!(" part={}", self.part) };
        let mut out = vec![format!("family={}{part} colour={} {size} file={}", self.family, self.colour, self.file)];
        let on = |o: &Option<SmolStr>| o.as_ref().map(|id| format!(" on={id}")).unwrap_or_default();
        for (e, which) in self.ends.iter().zip(["a", "b"]) {
            let hole = if e.hole == Hole::Axle { "axle" } else { "round" };
            let up = e.up.map(|u| format!(" up={}", v3(u))).unwrap_or_default();
            out.push(format!("end={which}{} at={} axis={}{up} hole={hole} w={}", on(&e.on), v3(e.at), v3(e.axis), num(e.w)));
        }
        for g in &self.guides {
            out.push(match g {
                Guide::Point { on: o, at, dir, w_in, w_out, up } => {
                    let dir = dir.map(|d| format!(" dir={}", v3(d))).unwrap_or_default();
                    let up = up.map(|u| format!(" up={}", v3(u))).unwrap_or_default();
                    format!("point{} at={}{dir}{up} in={} out={}", on(o), v3(*at), num(*w_in), num(*w_out))
                }
                Guide::Circle { on: o, at, axis, r, wind } => {
                    let wind = if *wind == Wind::Ccw { "ccw" } else { "cw" };
                    format!("circle{} at={} axis={} r={} wind={wind}", on(o), v3(*at), v3(*axis), num(*r))
                }
            });
        }
        out
    }
}

/// A curve with the family it is drawn from: the `CURVE` helper.
#[derive(Debug, Clone)]
pub struct CurveHelper {
    pub curve: Curve,
    pub family: PathFamily,
    /// The body pieces' shapes, to bend them ([`Curve::member`]).
    pub meshes: Option<PieceMeshes>,
    /// The shape it settled to in Drive mode (Keep pose), in the file's frame: generated along
    /// it while its ends are where it was kept for, laid out again otherwise.
    pub kept: Option<Vec<DVec3>>,
}

impl CurveHelper {
    /// `curve` with its family from `cat`, if the catalogue has it.
    pub fn new(curve: Curve, cat: &FlexCatalogue) -> Option<Self> {
        let family = cat.get(&curve.family)?.path.clone()?;
        Some(CurveHelper { curve, family, meshes: None, kept: None })
    }

    /// The same, its body bent with `meshes`.
    pub fn with_meshes(self, meshes: Option<PieceMeshes>) -> Self {
        CurveHelper { meshes, ..self }
    }

    /// Its member's lines along `path`.
    pub fn member(&self, path: &CurvePath) -> Vec<String> {
        self.curve.member(&self.family, path, self.meshes.as_ref())
    }
}

impl Helper for CurveHelper {
    fn word(&self) -> &str {
        WORD
    }

    fn intent(&self) -> Vec<String> {
        self.curve.intent()
    }

    fn anchors(&self) -> Vec<SmolStr> {
        self.curve.anchors()
    }

    fn generate(&self, anchors: &[DAffine3]) -> Result<Generated, String> {
        // Build lays it out through its points; Keep pose in Drive mode saves it as it settled.
        let mut path = self.curve.layout(&self.family, anchors)?;
        if let Some(pts) = self.kept.as_ref().filter(|p| p.len() >= 2)
            && let Ok([(a, _), (b, _)]) = self.curve.end_runs(&self.family, anchors)
            && pts[0].distance(a) < KEPT_ENDS
            && pts[pts.len() - 1].distance(b) < KEPT_ENDS
        {
            path = path.with_points(pts.clone());
        }
        // The shape is in the file's frame: the member is placed where it was made.
        let lines = vec![format!("1 {} 0 0 0 1 0 0 0 1 0 0 0 1 {}", self.curve.colour, self.curve.file)];
        let mut files = vec![(self.curve.file.to_string(), self.member(&path))];
        // Our own donors it is made of go in with it, so any program draws it.
        files.extend(donors_of(&self.family));
        Ok(Generated { lines, files })
    }
}

/// Our own donors (`data/donors`: LDraw primitives, no library part draws these), embedded in a
/// model whose flexible part uses one.
const DONORS: &[(&str, &str)] = &[
    ("kb-pfcable-seg.dat", include_str!("../../../data/donors/kb-pfcable-seg.dat")),
    ("kb-rigid3mm-seg.dat", include_str!("../../../data/donors/kb-rigid3mm-seg.dat")),
    ("kb-rigid3mm-end.dat", include_str!("../../../data/donors/kb-rigid3mm-end.dat")),
    ("kb-9vcable-seg.dat", include_str!("../../../data/donors/kb-9vcable-seg.dat")),
    ("kb-pupcable-seg.dat", include_str!("../../../data/donors/kb-pupcable-seg.dat")),
];

/// `name` is one of our own donors.
pub fn is_donor(name: &str) -> bool {
    DONORS.iter().any(|(n, _)| n.eq_ignore_ascii_case(name))
}

/// The donor `name`'s lines, when it is one of ours.
pub fn donor(name: &str) -> Option<Vec<String>> {
    let (_, text) = DONORS.iter().find(|(n, _)| n.eq_ignore_ascii_case(name))?;
    Some(text.lines().map(|l| l.trim_end().to_string()).filter(|l| !l.is_empty()).collect())
}

/// The members for the donors of ours family `fam` is made of.
pub fn donors_of(fam: &PathFamily) -> Vec<(String, Vec<String>)> {
    let body = match &fam.body {
        PathBody::Pitch { file, .. } | PathBody::Stretch { file, .. } => file,
    };
    let mut names: Vec<&str> = fam.start.iter().chain(&fam.end).map(|p| p.file.as_str()).chain([body.as_str()]).collect();
    names.sort_unstable();
    names.dedup();
    names.into_iter().filter_map(|n| Some((n.to_string(), donor(n)?))).collect()
}

/// Reads `CURVE` helpers with their families from `cat`, their bodies bent with `meshes` (for
/// [`crate::helpers::Kinds`]).
pub fn parser(
    cat: Arc<FlexCatalogue>,
    meshes: Option<PieceMeshes>,
) -> impl Fn(&[String]) -> Option<Box<dyn Helper>> + Send + Sync + 'static {
    parser_keeping(cat, meshes, Arc::default())
}

/// Kept shapes by member file name (lower case): a curve's settled shape from Drive mode.
pub type KeptShapes = std::collections::HashMap<String, Vec<DVec3>>;

/// How near a kept shape's ends must be to where the curve's ends are now for it to be used.
const KEPT_ENDS: f64 = 1.0;

/// The same, curves generated along their shapes in `kept` (Keep pose in Drive mode).
pub fn parser_keeping(
    cat: Arc<FlexCatalogue>,
    meshes: Option<PieceMeshes>,
    kept: Arc<KeptShapes>,
) -> impl Fn(&[String]) -> Option<Box<dyn Helper>> + Send + Sync + 'static {
    move |intent| {
        let mut h = CurveHelper::new(Curve::parse(intent)?, &cat)?.with_meshes(meshes.clone());
        h.kept = kept.get(&h.curve.file.to_ascii_lowercase()).cloned();
        Some(Box::new(h) as Box<dyn Helper>)
    }
}

#[path = "curve_sweep.rs"]
mod sweep;
pub use sweep::{RING, sweep};

#[cfg(test)]
#[path = "curve_tests.rs"]
mod tests;
