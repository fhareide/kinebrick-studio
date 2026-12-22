//! Loose groups resting on the model (plan `sim-engine.md`, SE10).
//!
//! A group of parts attached to nothing that reaches the frame stays where it is built, unless
//! the model marks it to rest (`REST`): then it hangs on a free root joint of six coordinates
//! ([`crate::floor::free_root`], as a model on a floor), has weight from the start, and is held
//! up by what it rests on. What rests is a disc on a flat face: the model's discs (wheels, tyres,
//! dishes: [`kb_connect::RestSpec::discs`]) against the faces of the boxes of the parts of
//! another tree, where one of the two trees rests. A turntable's cage of rollers so rolls on the
//! ring under it, and the ring above lies on the rollers.
//!
//! The rows are the floor's ([`crate::floor::FloorContact`]): the lowest point of each rim of
//! the disc towards the face may not go into it, and rubs or grips it along and across its
//! rolling.
//!
//! Resting and rolling only: a group that goes further than [`WANDER`] from where it was built,
//! or tips over past [`TIP`], is stopped where it is ([`RestGroup::stopped`]).

use crate::floor::{FloorContact, FloorWheel, TYRE_GRIP, free_root};
use crate::solve::{Row, add};
use crate::{Body, BodyId, Mechanism};
use glam::{DMat3, DVec3};
use kb_connect::{PartInst, RestSpec};

/// A resting group that has gone this far from where it was built (LDU) is stopped.
pub const WANDER: f64 = 200.0;
/// So is one tipped further than this from how it was built (rad: 60°).
pub const TIP: f64 = 1.047;
/// A disc and a box closer than this where they are built (LDU, rim to face) may come to rest on
/// each other.
const NEAR: f64 = 30.0;
/// Rim points further off a face than this (LDU) are not looked at.
const REACH: f64 = 20.0;
/// A disc whose axis is nearer a face's normal than this (the sine of the angle between them:
/// 20°) lies flat on it: not handled.
const FLAT: f64 = 0.34;
/// A rim point counts as over a face this far past its edges (LDU).
const EDGE: f64 = 1.0;
/// A rim under a face comes back out at this share of its depth per second, at most
/// [`PUSH_MAX`] LDU/s.
const PUSH_RATE: f64 = 10.0;
const PUSH_MAX: f64 = 20.0;

/// The model's resting groups and what can rest on what.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Rest {
    pub groups: Vec<RestGroup>,
    pub pairs: Vec<RestPair>,
    /// Parts marked to rest that are joined to the frame (graph parts): they move by their
    /// joints, and the mark does nothing.
    pub held: Vec<u32>,
}

/// A group that rests: the tree under `root`.
#[derive(Debug, Clone, PartialEq)]
pub struct RestGroup {
    pub root: BodyId,
    /// The part that marks it (graph part).
    pub part: u32,
    /// The bodies of its root joint (`root` last) and their coordinates.
    pub chain: Vec<BodyId>,
    pub coords: Vec<usize>,
    /// It went too far or tipped over, and is held where it is until the model is reset.
    pub stopped: bool,
}

/// A disc and a box that can rest on each other: the box of `part` of `body` (rest
/// coordinates: its centre, its three axes as columns, its half sizes along them).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RestPair {
    pub disc: FloorWheel,
    pub body: BodyId,
    pub part: u32,
    pub centre: DVec3,
    pub axes: DMat3,
    pub half: DVec3,
}

/// The tree root of `b`.
fn root_of(bodies: &[Body], mut b: BodyId) -> BodyId {
    while let Some(p) = bodies[b as usize].parent {
        b = p;
    }
    b
}

/// Hangs each group `spec` marks on a free root joint and lists the discs and boxes of different
/// trees, one of them resting, that are near each other where built. Returns it (the root
/// joints' coordinates still to be numbered) and the bodies that slide.
pub(crate) fn build(
    bodies: &mut Vec<Body>,
    order: &mut Vec<BodyId>,
    ground: BodyId,
    spec: &RestSpec,
    parts: &[PartInst],
    cluster_of: &[u32],
) -> (Rest, Vec<BodyId>) {
    let mut rest = Rest::default();
    let mut slides = Vec::new();
    // Trees as they are before any root joint is added.
    let tree: Vec<BodyId> = (0..bodies.len() as BodyId).map(|b| root_of(bodies, b)).collect();
    let frame = tree[ground as usize];
    for &p in &spec.parts {
        let r = tree[cluster_of[p as usize] as usize];
        if r == frame {
            rest.held.push(p);
        } else if !rest.groups.iter().any(|g| g.root == r) {
            let (_, chain, s) = free_root(bodies, order, r);
            slides.extend(s);
            rest.groups.push(RestGroup { root: r, part: p, chain, coords: Vec::new(), stopped: false });
        }
    }
    let resting = |b: BodyId| rest.groups.iter().any(|g| g.root == tree[b as usize]);
    // Each part's box: its body, centre, axes and half sizes.
    let boxes: Vec<Option<(BodyId, DVec3, DMat3, DVec3)>> = parts
        .iter()
        .enumerate()
        .map(|(q, part)| {
            let (lo, hi) = part.bounds?;
            let m = part.xform.matrix3;
            let axes = DMat3::from_cols(m.x_axis.normalize_or_zero(), m.y_axis.normalize_or_zero(), m.z_axis.normalize_or_zero());
            let half = (hi - lo) * 0.5 * DVec3::new(m.x_axis.length(), m.y_axis.length(), m.z_axis.length());
            Some((cluster_of[q], part.xform.transform_point3((lo + hi) * 0.5), axes, half))
        })
        .collect();
    for d in &spec.discs {
        let a = cluster_of[d.part as usize];
        // The bodies with a box near the disc where it is built; the disc can come to rest on
        // any of such a body's boxes as the two move (a roller going round under a ring made of
        // quarters).
        let mut near: Vec<BodyId> = boxes
            .iter()
            .flatten()
            .filter(|(b, ..)| tree[a as usize] != tree[*b as usize] && (resting(a) || resting(*b)))
            .filter(|(_, centre, axes, half)| {
                let local = axes.transpose() * (d.axis.point - *centre);
                (local.abs() - *half).max(DVec3::ZERO).length() <= d.radius + NEAR
            })
            .map(|b| b.0)
            .collect();
        near.sort_unstable();
        near.dedup();
        let disc = FloorWheel {
            body: a,
            part: d.part,
            centre: d.axis.point,
            axis: d.axis.dir,
            radius: d.radius,
            half_width: d.half_width,
            tyre: d.tyre,
        };
        for (q, b) in boxes.iter().enumerate() {
            if let Some((body, centre, axes, half)) = *b
                && near.contains(&body)
            {
                rest.pairs.push(RestPair { disc, body, part: q as u32, centre, axes, half });
            }
        }
    }
    (rest, slides)
}

impl Mechanism {
    /// The coordinates on `body`'s way to its tree's root.
    fn way_up(&self, mut body: BodyId) -> Vec<usize> {
        let mut out = Vec::new();
        while let Some(p) = self.bodies[body as usize].parent {
            let b = &self.bodies[body as usize];
            out.extend([b.coord, b.slide_coord].into_iter().flatten());
            body = p;
        }
        out
    }

    /// The sets of coordinates resting ties into one island each: a group's root joint, and for
    /// each disc and box that can rest on each other what carries the two.
    pub(crate) fn rest_coords(&self) -> Vec<Vec<usize>> {
        let groups = self.rest.groups.iter().map(|g| g.coords.clone());
        let pairs = self.rest.pairs.iter().map(|p| {
            let mut ks = self.way_up(p.disc.body);
            ks.extend(self.way_up(p.body));
            ks
        });
        groups.chain(pairs).collect()
    }

    /// The rows of the discs resting on faces in island `ii`'s contact solve.
    pub(crate) fn rest_contacts(&self, ii: usize) -> Vec<FloorContact> {
        let dt = if self.spring_dt > 0.0 { self.spring_dt } else { self.contact_dt };
        let mut out = Vec::new();
        // The points taken: where the boxes of one body overlap, a rim point lies on both.
        let mut seen: Vec<(BodyId, BodyId, DVec3, DVec3)> = Vec::new();
        for p in &self.rest.pairs {
            let first = self.way_up(p.disc.body).first().copied().or_else(|| self.way_up(p.body).first().copied());
            if first.is_none_or(|k| self.island_of.get(k) != Some(&ii)) {
                continue;
            }
            for (x, n, gap) in self.rest_points(p) {
                if seen.iter().any(|&(a, b, y, m)| (a, b) == (p.disc.body, p.body) && y.distance(x) < 0.05 && m.dot(n) > 0.999) {
                    continue;
                }
                seen.push((p.disc.body, p.body, x, n));
                let (ja, jb) = (self.point_jacobian(p.disc.body, x), self.point_jacobian(p.body, x));
                let row = |dir: DVec3, rhs: f64| {
                    let mut coefs: Vec<(usize, f64)> = Vec::new();
                    for &(k, j) in &ja {
                        add(&mut coefs, k, dir.dot(j));
                    }
                    for &(k, j) in &jb {
                        add(&mut coefs, k, -dir.dot(j));
                    }
                    coefs.retain(|(_, v)| v.abs() > 1e-12);
                    Row { coefs, rhs }
                };
                let a = (self.poses[p.disc.body as usize].matrix3 * p.disc.axis).normalize_or_zero();
                let forward = a.cross(n).normalize_or_zero();
                let side = n.cross(forward);
                let target = if gap >= 0.0 { gap / dt } else { -(-gap * PUSH_RATE).min(PUSH_MAX) };
                let grip = if p.disc.tyre { TYRE_GRIP } else { crate::contact::RUB };
                out.push(FloorContact { normal: row(-n, target), across: [row(forward, 0.0), row(side, 0.0)], grip });
            }
        }
        out
    }

    /// Where the disc of `p` is nearest the faces of its box now: per rim and face it is over,
    /// the rim's point (model space), the face's normal out of the box, and the gap between them
    /// (LDU; negative: the rim is in the box).
    pub fn rest_points(&self, p: &RestPair) -> Vec<(DVec3, DVec3, f64)> {
        let (pa, pb) = (&self.poses[p.disc.body as usize], &self.poses[p.body as usize]);
        let (c, a) = (pa.transform_point3(p.disc.centre), (pa.matrix3 * p.disc.axis).normalize_or_zero());
        let (centre, axes) = (pb.transform_point3(p.centre), pb.matrix3 * p.axes);
        let local = axes.transpose() * (c - centre);
        let mut out = Vec::new();
        for i in 0..3 {
            // The face the disc's centre is outside of, if it is over it.
            let s = local[i].signum();
            if local[i].abs() <= p.half[i] {
                continue;
            }
            let n = axes.col(i) * s;
            // (A disc lying flat on the face, or nearly, has no rim towards it.)
            let across = n - a * a.dot(n);
            if across.length() < FLAT {
                continue;
            }
            let radial = across.normalize();
            for e in [-1.0, 1.0] {
                let x = c + a * (e * p.disc.half_width) - radial * p.disc.radius;
                let at = axes.transpose() * (x - centre);
                let over = (0..3).filter(|&j| j != i).all(|j| at[j].abs() <= p.half[j] + EDGE);
                let gap = at[i] * s - p.half[i];
                if over && gap <= REACH && gap > -p.disc.radius {
                    out.push((x, n, gap));
                }
            }
        }
        out
    }

    /// Stops the resting groups that went too far from where they were built or tipped over
    /// (after a step). Returns whether one was stopped now.
    pub(crate) fn stop_wanderers(&mut self) -> bool {
        let mut any = false;
        for gi in 0..self.rest.groups.len() {
            let g = &self.rest.groups[gi];
            if g.stopped {
                continue;
            }
            let pose = self.poses[g.root as usize];
            let c = self.bodies[g.root as usize].center;
            let far = pose.transform_point3(c).distance(c) > WANDER;
            let tipped = (pose.matrix3 * DVec3::Y).normalize_or_zero().dot(DVec3::Y) < TIP.cos();
            if far || tipped {
                self.rest.groups[gi].stopped = true;
                any = true;
            }
        }
        any
    }

    /// How many resting groups are stopped.
    pub fn rest_stopped(&self) -> usize {
        self.rest.groups.iter().filter(|g| g.stopped).count()
    }

    /// One row per coordinate of a stopped resting group in island `ii`: it stays where it is.
    pub(crate) fn stopped_rows(&self, ii: usize) -> Vec<Row> {
        self.rest
            .groups
            .iter()
            .filter(|g| g.stopped)
            .flat_map(|g| g.coords.iter().copied())
            .filter(|&k| self.island_of.get(k) == Some(&ii))
            .map(|k| Row { coefs: vec![(k, 1.0)], rhs: 0.0 })
            .collect()
    }
}
