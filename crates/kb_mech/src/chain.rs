//! Chains moving their links (plan `conveyors-chains.md` §3.4, C3). Each closed conveyor whose
//! wheels the chain couples (S05 rows from `MeshKind::Chain`) gets a drive: its first wheel's
//! turn, unwrapped, is the chain coordinate `s`, and the link bodies (free roots of the body
//! tree, with whatever is attached to them) are posed along the ideal path round the wheels.
//!
//! - **Even spacing:** link `k` sits at `s_0 + k L / n` along the path (length `L`, `n` links),
//!   so a chain a little shorter than its wheels need still runs (stretched). A longer one hangs
//!   its slack in a sag on the lowest run ([`ChainPath::sagged`]).
//! - **Fading rest offsets:** at `s = 0` each link is exactly where the model put it; its offset
//!   from the ideal pose fades out over the first pitch of travel.

use crate::{BodyId, Mechanism};
use glam::{DAffine3, DMat3, DQuat, DVec3};
use kb_connect::{ChainPath, ConnectivityGraph, PartInst, PathWheel};
use kb_math::det::Det;
use std::f64::consts::{PI, TAU};

/// One link body of a drive.
#[derive(Debug, Clone)]
struct DrivenLink {
    body: BodyId,
    /// Path parameter of the link's rear pin at rest, and +1 when its front pin is ahead.
    s_rear: f64,
    ahead: f64,
    /// The link part's pins and axis in its own frame.
    rear: DVec3,
    front: DVec3,
    axis: DVec3,
    /// The link's pin axis in model space at rest (± the loop normal).
    world_axis: DVec3,
    /// The link part's rest transform.
    rest: DAffine3,
    /// Rest pose relative to the ideal pose at `s = 0`: translation and rotation (identity
    /// rotation for a mirrored placement, whose offset is then dropped at once).
    offset_t: DVec3,
    offset_r: DQuat,
}

/// The links of one closed conveyor, driven by its first wheel.
#[derive(Debug, Clone)]
pub struct ChainDrive {
    /// Index into `ConnectivityGraph::conveyors`.
    pub conveyor: usize,
    /// The first wheel's body, its axis (model space, along the loop normal) and the path
    /// parameter one radian of it moves the links (`σ N (L / n) / 2π`).
    pub wheel: BodyId,
    axis: DVec3,
    per_radian: f64,
    /// The wheel's own joint coordinate and its sense about `axis`, when the wheel turns about
    /// its axis relative to its parent: `s` follows it exactly (any step size). Otherwise the
    /// wheel's turn is unwrapped step by step.
    coord: Option<(usize, f64)>,
    path: ChainPath,
    /// Spacing of the links along the path (`L / n`).
    spacing: f64,
    links: Vec<DrivenLink>,
    /// Chain coordinate (path parameter travelled since rest) and the wheel angle last seen.
    pub s: f64,
    last_angle: f64,
}

impl ChainDrive {
    /// Link bodies posed by this drive.
    pub fn bodies(&self) -> impl Iterator<Item = BodyId> + '_ {
        self.links.iter().map(|l| l.body)
    }

    /// The length of the path the links go round (LDU): the chain coordinate comes round again
    /// after this much.
    pub fn length(&self) -> f64 {
        self.path.length
    }

    /// The joint coordinate the chain coordinate follows and how far one unit of it moves the
    /// links along the path (`None`: the wheel's turn is unwrapped step by step).
    pub fn coef(&self) -> Option<(usize, f64)> {
        self.coord.map(|(q, sense)| (q, sense * self.per_radian))
    }

    /// Where link body `body` is with the chain coordinate at `s`, on the ideal path (the offsets
    /// the links start with faded out): its pose from rest.
    pub fn link_pose(&self, body: BodyId, s: f64) -> Option<DAffine3> {
        let l = self.links.iter().find(|l| l.body == body)?;
        Some(l.ideal(&self.path, self.spacing, l.s_rear + s) * l.rest.inverse())
    }
}

/// The rotation taking the local pin frame (`front − rear`, `axis`) to the world one.
fn frame(dir: DVec3, axis: DVec3) -> Option<DMat3> {
    let e1 = dir.normalize_or_zero();
    let e2 = axis.reject_from(e1).normalize_or_zero();
    (e1 != DVec3::ZERO && e2 != DVec3::ZERO).then(|| DMat3::from_cols(e1, e2, e1.cross(e2)))
}

impl DrivenLink {
    /// The link part's ideal transform with its rear pin at `s` along the path.
    fn ideal(&self, path: &ChainPath, spacing: f64, s: f64) -> DAffine3 {
        let r = path.point(s);
        let f = path.point(s + self.ahead * spacing);
        let (Some(world), Some(local)) = (frame(f - r, self.world_axis), frame(self.front - self.rear, self.axis)) else {
            return self.rest;
        };
        let m = world * local.transpose();
        DAffine3::from_mat3_translation(m, r - m * self.rear)
    }
}

/// The drives of the graph's closed conveyors whose first wheel can turn. Link bodies that are
/// not free roots (joined to something else) are left where they are.
pub(crate) fn drives(m: &Mechanism, graph: &ConnectivityGraph, parts: &[PartInst]) -> Vec<ChainDrive> {
    let mut out = Vec::new();
    let mut taken = vec![false; m.bodies.len()];
    for (ci, c) in graph.conveyors.iter().enumerate() {
        let Some(w0) = c.wheels.iter().find(|w| w.part.is_some()) else { continue };
        if !c.closed || c.wheels.len() < 2 {
            continue;
        }
        let wheel = graph.cluster_of[w0.part.unwrap_or_default() as usize];
        let wheels: Vec<PathWheel> = c.wheels.iter().map(PathWheel::from).collect();
        let n = c.links.len();
        // Links longer than the path round the wheels hang in a sag on the lowest run (as the
        // chain helper lays them out).
        let pitch = c.links.iter().find_map(|&p| parts.get(p as usize)?.data.link.as_ref().map(|l| l.pitch));
        let tight = ChainPath::new(&wheels, c.normal);
        let path = match pitch {
            Some(p) => tight.hang(n as f64 * p - tight.length, p, DVec3::Y),
            None => tight,
        };
        let spacing = path.length / n as f64;
        if spacing.is_nan() || spacing <= 0.0 {
            continue;
        }
        let sigma = if w0.outside { -1.0 } else { 1.0 };
        let per_radian = sigma * w0.links_per_rev * spacing / TAU;
        // Rest positions: the start pin of link k (pins[k − 1]) projected, evened out round the
        // loop by a circular mean of (projection − k L / n).
        let (mut cs, mut sn) = (0.0, 0.0);
        for k in 0..n {
            let start = c.pins[(k + n - 1) % n];
            let a = (path.project(start) - k as f64 * spacing) / path.length * TAU;
            (cs, sn) = (cs + a.dcos(), sn + a.dsin());
        }
        let s0 = sn.datan2(cs).rem_euclid(TAU) / TAU * path.length;
        let mut links = Vec::new();
        for (k, &p) in c.links.iter().enumerate() {
            let body = graph.cluster_of[p as usize];
            let part = &parts[p as usize];
            let Some(l) = &part.data.link else { continue };
            if taken[body as usize] || m.bodies[body as usize].parent.is_some() || body == m.ground {
                continue;
            }
            taken[body as usize] = true;
            // Which way the link points along the path: its rear pin on the start pin of its
            // span (front ahead), or on the end pin.
            let start = c.pins[(k + n - 1) % n];
            let rear_world = part.xform.transform_point3(l.rear);
            let front_world = part.xform.transform_point3(l.front);
            let ahead = if rear_world.distance(start) <= front_world.distance(start) { 1.0 } else { -1.0 };
            let base = s0 + k as f64 * spacing;
            let s_rear = if ahead > 0.0 { base } else { base + spacing };
            let mut link = DrivenLink {
                body,
                s_rear,
                ahead,
                rear: l.rear,
                front: l.front,
                axis: l.axis,
                world_axis: (part.xform.matrix3 * l.axis).normalize_or_zero(),
                rest: part.xform,
                offset_t: DVec3::ZERO,
                offset_r: DQuat::IDENTITY,
            };
            let off = link.ideal(&path, spacing, s_rear).inverse() * part.xform;
            link.offset_t = off.translation;
            if off.matrix3.determinant() > 0.0 {
                link.offset_r = DQuat::from_mat3(&off.matrix3).normalize();
            }
            links.push(link);
        }
        if links.is_empty() {
            continue;
        }
        let b = &m.bodies[wheel as usize];
        let coord = match (b.coord, b.axis) {
            (Some(q), Some(line)) if line.dir.dot(c.normal).abs() > 0.9998 => Some((q, line.dir.dot(c.normal).signum())),
            _ => None,
        };
        out.push(ChainDrive { conveyor: ci, wheel, axis: c.normal, per_radian, coord, path, spacing, links, s: 0.0, last_angle: 0.0 });
    }
    out
}

/// Bodies posed by the drives and everything below them in the tree, parents first.
pub(crate) fn flex_order(m: &Mechanism, order: &[BodyId]) -> Vec<BodyId> {
    let mut driven = vec![false; m.bodies.len()];
    for d in &m.chains {
        for b in d.bodies() {
            driven[b as usize] = true;
        }
    }
    let mut out = Vec::new();
    for &b in order {
        if driven[b as usize] || m.bodies[b as usize].parent.is_some_and(|p| driven[p as usize]) {
            driven[b as usize] = true;
            out.push(b);
        }
    }
    out
}

/// The angle (about `axis`) a pose has turned a direction across the axis.
fn turned(pose: &DAffine3, axis: DVec3) -> f64 {
    let u = axis.any_orthonormal_vector();
    let r = (pose.matrix3 * u).reject_from(axis);
    axis.cross(u).dot(r).datan2(u.dot(r))
}

impl Mechanism {
    /// Moves the chain coordinates with their wheels and poses the link bodies (and their
    /// descendants). Called at the end of [`Mechanism::update_poses`].
    pub(crate) fn pose_chains(&mut self) {
        if self.chains.is_empty() {
            return;
        }
        let mut chains = std::mem::take(&mut self.chains);
        for d in &mut chains {
            match d.coord {
                Some((q, sense)) => d.s = sense * self.q[q] * d.per_radian,
                None => {
                    let angle = turned(&self.poses[d.wheel as usize], d.axis);
                    let delta = (angle - d.last_angle + PI).rem_euclid(TAU) - PI;
                    d.last_angle = angle;
                    d.s += delta * d.per_radian;
                }
            }
            let fade = (1.0 - d.s.abs() / d.spacing).max(0.0);
            for l in &d.links {
                let ideal = l.ideal(&d.path, d.spacing, l.s_rear + d.s);
                let world = if fade > 0.0 {
                    let off = DAffine3::from_rotation_translation(DQuat::IDENTITY.slerp(l.offset_r, fade), l.offset_t * fade);
                    ideal * off
                } else {
                    ideal
                };
                // The body's pose maps the link part's rest transform to `world`.
                self.poses[l.body as usize] = world * l.rest.inverse();
            }
        }
        self.chains = chains;
        // The bodies below the links (pins in their holes and the like) follow their parents.
        for i in 0..self.flex_order.len() {
            let b = self.flex_order[i];
            if self.bodies[b as usize].parent.is_some() {
                self.pose_body(b);
            }
        }
    }

    /// The chain link body `b` is or rides on, and its drive (index into [`Mechanism::chains`]).
    pub fn chain_link_of(&self, b: BodyId) -> Option<(usize, BodyId)> {
        let mut at = Some(b);
        while let Some(x) = at {
            if let Some(d) = self.chains.iter().position(|d| d.bodies().any(|l| l == x)) {
                return Some((d, x));
            }
            at = self.bodies[x as usize].parent;
        }
        None
    }

    /// Drive `drive`'s chain coordinate now (LDU along its path since rest).
    pub fn chain_s(&self, drive: usize) -> Option<f64> {
        let d = self.chains.get(drive)?;
        Some(d.coef().map_or(d.s, |(q, per)| self.q[q] * per))
    }

    /// Poses link body `link` of drive `drive`, and what rides on it, with the chain coordinate
    /// at `s` (the rest of the mechanism stays as it is posed): for measuring a chain cam.
    pub fn pose_link_at(&mut self, drive: usize, link: BodyId, s: f64) {
        let Some(pose) = self.chains.get(drive).and_then(|d| d.link_pose(link, s)) else { return };
        self.poses[link as usize] = pose;
        for i in 0..self.flex_order.len() {
            let b = self.flex_order[i];
            if b != link && self.bodies[b as usize].parent.is_some() && self.chain_link_of(b).is_some_and(|(_, l)| l == link) {
                self.pose_body(b);
            }
        }
    }

    /// Back to rest: every chain coordinate 0.
    pub(crate) fn reset_chains(&mut self) {
        for d in &mut self.chains {
            d.s = 0.0;
            d.last_angle = 0.0;
        }
    }
}
