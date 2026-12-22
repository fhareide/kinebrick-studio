//! Swing gears (S05, *As built: swing gears*; plan `docs/plans/swing-gears.md`).
//!
//! A gear (the **planet**) on an arm that pivots freely on the shaft that drives it (the **sun**).
//! The sun drags the arm round until the planet meets a gear in the frame (a **target**) and
//! drives it; turned the other way, the arm swings out and the target stops. With a target on each
//! side it is a reverser. Tooth contact holds the arm while it drives, a one-sided constraint that
//! depends on the direction of drive, so the arm gets a state, and its angle is always prescribed:
//! held, swinging with the sun, or pinned at a mesh or clear angle. The planet–target mesh row is
//! active only while engaged.

use crate::{BodyId, COAXIAL_SLOP, Coupling, Mechanism};
use kb_connect::{ConnectivityGraph, Line3, MeshKind, PartInst, WorldGear};
use kb_math::det::Det;
use std::f64::consts::TAU;

/// Target angles count only this far from the modelled pose (decision D).
pub const REACH: f64 = 40.0 * std::f64::consts::PI / 180.0;
/// A target angle up to this far behind the modelled pose still counts (an arm modelled slightly
/// into its target, within the mesh test's tolerance).
const REACH_BACK: f64 = 3.0 * std::f64::consts::PI / 180.0;
/// Centre distance beyond mesh at which the planet's tips clear a target: one tooth depth (LDU).
const CLEAR_DEPTH: f64 = 6.0;
/// Clear angle from the other side's mesh angle when the clear distance is out of reach.
const CLEAR_FALLBACK: f64 = 15.0 * std::f64::consts::PI / 180.0;
/// Below this sun speed relative to the base (rad/s) the arm keeps its state.
const STILL: f64 = 1e-6;
/// An arm this close to its goal (rad) has reached it.
pub(crate) const AT_GOAL: f64 = 1e-9;

/// What the arm does now. Directions are ±1 about the pivot (rest direction), relative to the base.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SwingState {
    /// Where it was modelled (or last left), until the sun first turns (decision C).
    Held,
    /// Keeping pace with the sun towards the mesh or clear angle in this direction.
    Swinging(i8),
    /// Pinned at the target's mesh angle in this direction, the mesh row active.
    Engaged(i8),
    /// Pinned at the clear angle in this direction: no target that way.
    Clear(i8),
}

/// A frame gear the planet meets at one arm angle.
#[derive(Debug, Clone)]
pub struct SwingTarget {
    pub body: BodyId,
    /// Graph part and feature index of the target gear.
    pub gear: (u32, u32),
    /// Arm angle at mesh, from the modelled pose (rad, about the pivot).
    pub angle: f64,
    /// Angle between the arm and the pivot–target line at mesh (rad).
    pub line_angle: f64,
    /// Modelled centre distance minus the mesh distance (LDU): how far the model is off mesh.
    pub off_mesh: f64,
    /// The connectivity mesh between planet and target, if the arm was modelled in mesh: handed
    /// over to the swing and left out of [`Mechanism::couplings`].
    pub mesh: Option<usize>,
    /// The planet–target row while engaged, with the base as carrier. `mesh` is `usize::MAX`
    /// unless handed over.
    pub coupling: Coupling,
}

#[derive(Debug, Clone)]
pub struct SwingGear {
    pub arm: BodyId,
    /// Other bodies swinging with the arm: plates on the pivot tied to it by the planet's axle.
    pub partners: Vec<BodyId>,
    pub sun: BodyId,
    pub planet: BodyId,
    /// The body in which the pivot and the targets stand still (usually the frame).
    pub base: BodyId,
    /// Index into [`Mechanism::couplings`] of the sun–planet mesh.
    pub sun_coupling: usize,
    /// Graph part and feature of the sun and planet gears.
    pub sun_gear: (u32, u32),
    pub planet_gear: (u32, u32),
    /// Pivot line (rest coordinates); angles and directions are about its direction.
    pub pivot: Line3,
    /// Targets by engage direction: `[−, +]`.
    pub targets: [Option<SwingTarget>; 2],
    /// Clear angles by direction, for a direction without a target.
    pub clear: [Option<f64>; 2],
    pub state: SwingState,
    /// The angle the arm is pinned at (held, engaged or clear).
    pub hold: f64,
    /// The arm's angle and the sun's about the pivot relative to the base, as sums of coordinates.
    pub(crate) arm_coefs: Vec<(usize, f64)>,
    /// Slide coordinates of the bodies swinging with the arm (an arm loose on its shaft, the
    /// planet's axle in round holes): held where they were modelled. The bushes and gears that
    /// keep them in place in the real model are not modelled as stops.
    pub(crate) slides: Vec<usize>,
    pub(crate) sun_coefs: Vec<(usize, f64)>,
}

/// Index into `[−, +]` of direction `d`.
pub fn slot(d: i8) -> usize {
    usize::from(d > 0)
}

impl SwingGear {
    /// The angle the arm swings to when the sun turns in direction `d`, and the target it then
    /// drives.
    pub fn goal(&self, d: i8) -> Option<(f64, Option<&SwingTarget>)> {
        match &self.targets[slot(d)] {
            Some(t) => Some((t.angle, Some(t))),
            None => self.clear[slot(d)].map(|a| (a, None)),
        }
    }

    /// The sign of the sun body's own coordinate that turns it in direction `d` about the pivot.
    pub fn sun_sign(&self, m: &Mechanism, d: i8) -> f64 {
        let k = m.bodies[self.sun as usize].coord;
        let c = self.sun_coefs.iter().find(|(j, _)| Some(*j) == k).map_or(1.0, |&(_, c)| c);
        f64::from(d) * c.signum()
    }
}

impl Mechanism {
    /// The arm's current angle about the pivot relative to the base (rad from the modelled pose).
    pub fn swing_angle(&self, si: usize) -> f64 {
        self.swings[si].arm_coefs.iter().map(|&(k, c)| c * self.q[k]).sum()
    }

    /// The sun's current speed about the pivot relative to the base (rad/s).
    pub fn swing_sun_speed(&self, si: usize) -> f64 {
        self.swings[si].sun_coefs.iter().map(|&(k, c)| c * self.qd[k]).sum()
    }

    fn arm_driven(&self, si: usize) -> bool {
        self.drivers.iter().any(|d| d.body == self.swings[si].arm)
    }

    /// Before a step, from the velocities just solved: an arm whose sun turns towards a side it is
    /// not on (or heading for) starts swinging there, or engages at once if it is already at that
    /// side's angle. True if any state changed (the caller rebuilds the islands).
    pub(crate) fn update_swings(&mut self) -> bool {
        let mut changed = false;
        for si in 0..self.swings.len() {
            let w = self.swing_sun_speed(si);
            if w.abs() < STILL || self.arm_driven(si) {
                continue;
            }
            let d: i8 = if w > 0.0 { 1 } else { -1 };
            let theta = self.swing_angle(si);
            let s = &mut self.swings[si];
            if matches!(s.state, SwingState::Swinging(e) | SwingState::Engaged(e) | SwingState::Clear(e) if e == d) {
                continue;
            }
            let Some((goal, target)) = s.goal(d).map(|(g, t)| (g, t.is_some())) else { continue };
            s.state = if (goal - theta).abs() < AT_GOAL {
                s.hold = goal;
                if target { SwingState::Engaged(d) } else { SwingState::Clear(d) }
            } else {
                SwingState::Swinging(d)
            };
            changed = true;
        }
        changed
    }

    /// After integrating: an arm that reached or passed its goal this step is pinned there
    /// (engaged or clear); the loop projection then puts it exactly on the angle. True if any
    /// state changed.
    pub(crate) fn finish_swings(&mut self, before: &[f64]) -> bool {
        let mut changed = false;
        for (si, &theta0) in before.iter().enumerate() {
            let SwingState::Swinging(d) = self.swings[si].state else { continue };
            let Some((goal, target)) = self.swings[si].goal(d).map(|(g, t)| (g, t.is_some())) else { continue };
            let theta = self.swing_angle(si);
            if (goal - theta) * (goal - theta0) <= 0.0 || (goal - theta).abs() < AT_GOAL {
                let s = &mut self.swings[si];
                s.hold = goal;
                s.state = if target { SwingState::Engaged(d) } else { SwingState::Clear(d) };
                changed = true;
            }
        }
        changed
    }
}

/// `x` is `anc` or below it in the tree.
fn under(m: &Mechanism, mut x: BodyId, anc: BodyId) -> bool {
    loop {
        if x == anc {
            return true;
        }
        match m.bodies[x as usize].parent {
            Some(p) => x = p,
            None => return false,
        }
    }
}

/// The coordinates turning `body` about the pivot relative to `base` (an ancestor), with signs.
/// `None` unless every joint on the way turns about the pivot line.
fn angle_coefs(m: &Mechanism, mut body: BodyId, base: BodyId, pivot: &Line3) -> Option<Vec<(usize, f64)>> {
    let mut out = Vec::new();
    while body != base {
        let b = &m.bodies[body as usize];
        let p = b.parent?;
        match (b.axis, b.coord) {
            (Some(axis), Some(k)) if axis.same_as(pivot, COAXIAL_SLOP) => out.push((k, axis.dir.dot(pivot.dir).signum())),
            (Some(axis), None) if axis.same_as(pivot, COAXIAL_SLOP) => {}
            (None, _) if b.slide.is_none() || b.coord.is_none() => {}
            _ => return None,
        }
        body = p;
    }
    Some(out)
}

/// Where the planet centre (circle of radius `r` about the pivot, at `phi` from its modelled
/// position) is `dist` from the target centre (`d` from the pivot at angle `phi_t`): the two
/// angles, with the direction that brings them closer there.
fn meet(r: f64, d: f64, phi_t: f64, dist: f64) -> Option<[(f64, i8); 2]> {
    let c = (r * r + d * d - dist * dist) / (2.0 * r * d);
    (c.abs() <= 1.0).then(|| {
        let a = c.dacos();
        // |c_P − c_T|² = r² + d² − 2rd·cos(φ − φ_t) grows with φ above φ_t.
        [(wrap(phi_t + a), -1), (wrap(phi_t - a), 1)]
    })
}

fn wrap(a: f64) -> f64 {
    let x = a.rem_euclid(TAU);
    if x > std::f64::consts::PI { x - TAU } else { x }
}

/// Finds the swing gears (plan §2.1). Returns them and the couplings they take over.
pub(crate) fn detect(m: &Mechanism, graph: &ConnectivityGraph, parts: &[PartInst]) -> (Vec<SwingGear>, Vec<usize>) {
    let mut gears: Option<Vec<WorldGear>> = None;
    let mut swings = Vec::new();
    let mut handed = Vec::new();
    for (ci, c) in m.couplings.iter().enumerate() {
        let Some(arm) = c.carrier else { continue };
        // One swing per arm (a double gear gives one sun mesh per planet).
        if swings.iter().any(|s: &SwingGear| s.arm == arm) {
            continue;
        }
        let ab = &m.bodies[arm as usize];
        let (Some(pivot), Some(_), Some(arm_parent)) = (ab.axis, ab.coord, ab.parent) else { continue };
        let mesh = &graph.meshes[c.mesh];
        if !c.carrier_exact || mesh.kind != MeshKind::Spur {
            continue;
        }
        let (sun, planet, sun_line, sun_gear, planet_gear) = if c.b != arm && under(m, c.b, arm) && !under(m, c.a, arm) {
            (c.a, c.b, c.a_line, mesh.a, mesh.b)
        } else if c.a != arm && under(m, c.a, arm) && !under(m, c.b, arm) {
            (c.b, c.a, c.b_line, mesh.b, mesh.a)
        } else {
            continue;
        };
        if !sun_line.same_as(&pivot, COAXIAL_SLOP) {
            continue;
        }
        // The base: up from the arm past bodies turning about the pivot (the sun shaft).
        let mut base = arm_parent;
        while let (Some(l), Some(p)) = (m.bodies[base as usize].axis, m.bodies[base as usize].parent) {
            if !l.same_as(&pivot, COAXIAL_SLOP) {
                break;
            }
            base = p;
        }
        let (Some(arm_coefs), Some(sun_coefs)) = (angle_coefs(m, arm, base, &pivot), angle_coefs(m, sun, base, &pivot)) else {
            continue;
        };
        if sun_coefs.is_empty() || !under(m, sun, base) {
            continue;
        }
        // Plates on the pivot tied to the arm by loop joints swing with it; anything else that
        // holds the arm makes it no swing (a linkage).
        let mut partners: Vec<BodyId> = Vec::new();
        let mut ok = true;
        for cl in &m.closures {
            let (ia, ib) = (under(m, cl.a, arm), under(m, cl.b, arm));
            if ia == ib {
                continue;
            }
            let y = if ia { cl.b } else { cl.a };
            let on_pivot = y != base && under(m, y, base) && angle_coefs(m, y, base, &pivot).is_some_and(|k| !k.is_empty());
            if on_pivot && !under(m, sun, y) {
                partners.push(y);
            } else {
                ok = false;
            }
        }
        let in_group = |x: BodyId| under(m, x, arm) || partners.iter().any(|&p| under(m, x, p));
        ok &= m.closures.iter().all(|cl| in_group(cl.a) == in_group(cl.b));
        ok &= !m.motors.iter().any(|mo| in_group(mo.housing) || in_group(mo.output));
        ok &= !in_group(sun);
        if !ok {
            continue;
        }
        // Other meshes on the arm. A second mesh between the same sun and planet bodies (a double
        // gear: two planets on one axle, each on its own sun) is the same drive, not a target.
        let same_drive = |d: &Coupling| (d.a == sun && d.b == planet) || (d.a == planet && d.b == sun);
        let touching: Vec<usize> = m
            .couplings
            .iter()
            .enumerate()
            .filter(|&(cj, d)| cj != ci && (in_group(d.a) || in_group(d.b)) && !same_drive(d))
            .map(|(cj, _)| cj)
            .collect();

        // Targets: parallel spur gears overlapping the planet axially, standing still in the base.
        let gears = gears.get_or_insert_with(|| kb_connect::world_gears(parts));
        let find = |(p, f): (u32, u32)| gears.iter().find(|g| g.part == p && g.feat == f);
        let Some(wp) = find(planet_gear) else { continue };
        let u = pivot.dir;
        let rel = |x: glam::DVec3| (x - pivot.point).reject_from(u);
        let e1 = rel(wp.center);
        let r = e1.length();
        if r < 1.0 {
            continue;
        }
        let e1 = e1 / r;
        let e2 = u.cross(e1);
        let mut best: [Option<SwingTarget>; 2] = [None, None];
        let mut branch = [0.0f64; 2];
        for g in gears.iter() {
            let body = graph.cluster_of[g.part as usize];
            if in_group(body) || body == sun || !g.spur_capable() || g.axis.dot(u).abs() < 0.9994 {
                continue;
            }
            if (g.center - wp.center).dot(u).abs() > (wp.width + g.width) * 0.5 - 0.5 {
                continue;
            }
            let line = Line3 { point: g.center, dir: g.axis };
            if !crate::stationary(&m.bodies, &m.closures, &line, body, base) {
                continue;
            }
            let t = rel(g.center);
            let (d, phi_t) = (t.length(), t.dot(e2).datan2(t.dot(e1)));
            let dist = wp.radius + g.radius;
            let Some(sols) = meet(r, d, phi_t, dist) else { continue };
            for (theta, e) in sols {
                if f64::from(e) * theta < -REACH_BACK || theta.abs() > REACH {
                    continue;
                }
                if best[slot(e)].as_ref().is_some_and(|b| b.angle.abs() <= theta.abs()) {
                    continue;
                }
                let held = touching.iter().copied().find(|&cj| {
                    let mm = &graph.meshes[m.couplings[cj].mesh];
                    (mm.a == planet_gear && mm.b == (g.part, g.feat)) || (mm.b == planet_gear && mm.a == (g.part, g.feat))
                });
                branch[slot(e)] = phi_t;
                best[slot(e)] = Some(SwingTarget {
                    body,
                    gear: (g.part, g.feat),
                    angle: theta,
                    line_angle: wrap(theta - phi_t).abs(),
                    off_mesh: (wp.center - g.center).reject_from(u).length() - dist,
                    mesh: held,
                    coupling: Coupling {
                        mesh: held.map_or(usize::MAX, |cj| m.couplings[cj].mesh),
                        a: planet,
                        b: body,
                        a_axis: wp.axis,
                        b_axis: g.axis,
                        a_line: Line3 { point: wp.center, dir: wp.axis },
                        b_line: line,
                        ratio: -f64::from(wp.teeth) / f64::from(g.teeth) * wp.axis.dot(g.axis).signum(),
                        carrier: Some(base),
                        carrier_exact: true,
                        worm: false,
                        clutch: false,
                    },
                });
            }
        }
        if best.iter().all(Option::is_none) {
            continue;
        }
        // Every other mesh on the arm must be one of its targets, handed over.
        let mine: Vec<usize> = best.iter().flatten().filter_map(|t| t.mesh).collect();
        if touching.iter().any(|cj| !mine.contains(cj)) {
            continue;
        }
        // Clear angles: towards a side without a target, until the planet's tips clear the
        // other side's target by a tooth depth.
        let mut clear = [None, None];
        for d in [-1i8, 1] {
            if best[slot(d)].is_some() {
                continue;
            }
            let Some(t) = &best[slot(-d)] else { continue };
            let tg = find(t.gear).expect("target gear");
            let dt = rel(tg.center).length();
            let a = meet(r, dt, branch[slot(-d)], wp.radius + tg.radius + CLEAR_DEPTH)
                .map(|s| s[slot(-d)].0)
                .filter(|&a| f64::from(d) * (a - t.angle) > 0.0)
                .unwrap_or(t.angle + f64::from(d) * CLEAR_FALLBACK);
            clear[slot(d)] = Some(a);
        }
        handed.extend(mine);
        let slides: Vec<usize> =
            (0..m.bodies.len() as BodyId).filter(|&b| in_group(b)).filter_map(|b| m.bodies[b as usize].slide_coord).collect();
        swings.push(SwingGear {
            arm,
            partners,
            sun,
            planet,
            base,
            sun_coupling: ci,
            sun_gear,
            planet_gear,
            pivot,
            targets: best,
            clear,
            state: SwingState::Held,
            hold: 0.0,
            arm_coefs,
            sun_coefs,
            slides,
        });
    }
    (swings, handed)
}
