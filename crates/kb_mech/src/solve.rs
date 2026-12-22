//! Islands of coupled coordinates, the per-step velocity solve, and loop closure (S05 §6–§7).

use crate::cod::Cod;
use crate::diagnose::{IslandReport, IslandState, find_conflict};
use crate::timing::{self, Stage};
use crate::{BodyId, Mechanism};
use glam::DVec3;
use nalgebra::{DMatrix, DVector};

/// Adds `v` to the coefficient of coordinate `k`.
pub(crate) fn add(coefs: &mut Vec<(usize, f64)>, k: usize, v: f64) {
    match coefs.iter_mut().find(|(i, _)| *i == k) {
        Some(e) => e.1 += v,
        None => coefs.push((k, v)),
    }
}

pub(crate) fn find(p: &mut [usize], mut x: usize) -> usize {
    while p[x] != x {
        p[x] = p[p[x]];
        x = p[x];
    }
    x
}

/// An island's springs in its velocity solve.
pub(crate) enum Springs {
    /// Each length goes back towards its rest at the row's rate (kinematic springs), or keeps its
    /// length (rate 0: sensitivity solves).
    Return(Vec<Row>),
    /// Real physics ([`Mechanism::spring_physics`]): the springs, as how fast each length grows
    /// per coordinate and in `rhs` how far it is from rest (LDU); each one's stiffness and
    /// damping (N/m, N·s/m); and whether the island moves by momentum even with no spring
    /// pulling (its parts have weight, or a slack band left them moving).
    Physical(Vec<Row>, Vec<(f64, f64, f64)>, bool),
}

impl Springs {
    fn is_empty(&self) -> bool {
        match self {
            Springs::Return(r) => r.is_empty(),
            Springs::Physical(r, _, weight) => r.is_empty() && !weight,
        }
    }
}

/// One linear constraint `Σ coef·x = rhs` (x is q̇, or a position correction Δq).
#[derive(Clone)]
pub(crate) struct Row {
    pub(crate) coefs: Vec<(usize, f64)>,
    pub(crate) rhs: f64,
}

/// Loops count as closed below this mismatch (LDU).
const CLOSED: f64 = 1e-6;
/// A loop that cannot get closer than this after projection is binding (LDU).
pub const BINDING: f64 = 0.05;
/// An island only springs move is at rest below this speed (rad/s, LDU/s).
const SPRING_SETTLED: f64 = 1e-4;
/// Inertia every coordinate has in a real spring's motion (kg·m² per rad², kg·m² per LDU²: a
/// thousandth of a gram on a slide), so a direction nothing with mass moves still has a finite
/// speed.
const SPRING_MIN_INERTIA: f64 = 1e-16;
/// A turning coordinate that moves less than this share of its island's largest inertia is a
/// pin or a bare axle to a contact's push: it stays with what carries it.
const SPECTATOR: f64 = 1e-3;
/// A free swing on a turning joint loses half its sway in this long (s), besides its rubbing.
const SWING_HALF_LIFE: f64 = 5.0;
/// Fixed drag on every turning joint (N·m·s/rad): stops a pin's own spin (its inertia is about
/// 1e-9 kg·m²), not a beam's swing (1e-6 and up).
const PIN_DRAG: f64 = 1e-7;
/// A contact moving its parts into each other faster than this (LDU/s) after the contacts are
/// solved is one nothing free can give way to.
/// How long (s) a slip clutch that could not grip slips on before it tries again: a frame.
const REGRIP: f64 = 1.0 / 60.0;
const CONTACT_TOLERANCE: f64 = 0.5;
/// Sweeps of the contact solve at most.
const CONTACT_SWEEPS: usize = 200;
/// Parts at a contact sliding past each other slower than this (LDU/s) are gripped by friction.
const GRIP_SPEED: f64 = 2.0;
/// Below this speed (rad/s) a joint's friction holds it ([`SpringPhysics::coulomb`]): the
/// friction is a stiff drag up to its torque, so what it holds creeps at most this fast.
const STICK_SPEED: f64 = 1e-4;
const JOINT_DRAG_SLIDE: f64 = 0.1;
/// How hard a stopped motor's gear train holds against a real spring: N·m·s/rad on a turning
/// coordinate, N·s/m on a sliding one (a 0.04 N·m spring torque turns it 0.004 rad/s).
const MOTOR_HOLD: f64 = 10.0;
const MOTOR_HOLD_SLIDE: f64 = 1e5;
/// A spring this near its rest length (LDU) is at rest.
const SPRING_AT_REST: f64 = 0.01;
/// A spring closes its gap to rest in about this long (s), at most this fast (LDU/s).
const SPRING_TIME: f64 = 0.15;
const SPRING_SPEED: f64 = 400.0;
/// Singular values below this are coordinate noise, not constraints: model positions are rounded
/// to ~1e-3 LDU, so a loop joint that only differs from a tree axis by rounding gives rows this
/// weak. Genuine rows have lever arms of LDU or gear ratios of order 1.
const NOISE: f64 = 1e-3;
/// A limited value within this of a bound is at the bound.
const AT_BOUND: f64 = 1e-6;
/// What a one-sided row of [`Mechanism::one_sided`] stands for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Side {
    /// A contact stop (`Mechanism::stops`).
    Stop(usize),
    /// A limit at one of its bounds (`Mechanism::limits`).
    Limit(usize),
    /// A taut string, by its limit.
    Rope(usize),
    /// A cam its follower rests on (its place among the island's resting cams).
    Cam(usize),
    /// A wheel's rim on the floor (its place among the island's floor contacts).
    Floor(usize),
}

impl Side {
    fn limit(self) -> Option<usize> {
        match self {
            Self::Limit(li) | Self::Rope(li) => Some(li),
            _ => None,
        }
    }

    fn stop(self) -> Option<usize> {
        match self {
            Self::Stop(si) => Some(si),
            _ => None,
        }
    }
}

/// A fixed row moves with a pin's turning when its coefficient there is over this (on a floor,
/// [`Mechanism::one_sided`]): a pin on a loop's axis is in the loop's rows by rounding alone.
const PIN_NAMED: f64 = 1e-6;
/// A part whose weight hangs this far (LDU) off its joint's axis swings by it: however light, it
/// is no pin (a pin's weight is on its axis).
const SWUNG_BY_WEIGHT: f64 = 1.0;
/// How one pass over an island ended ([`Mechanism::solve_once`]).
enum Solved {
    /// Its speeds and state are set.
    Done,
    /// A linear actuator started or stopped slipping at an end of its stroke: solve again.
    Screw,
    /// It would jam or stop with slip clutches gripping: they should slip.
    Stuck,
}
/// Relative velocity residual accepted for islands with linkage loops. Model coordinate noise
/// alone gives ~5e-4, and twice that near a pose where a pin lines up with its bar (ZigZagFlag
/// stuck there when driven slowly); a linkage that really binds is of order 0.1–1, and the
/// position projection catches it anyway.
const LINKAGE_VELOCITY_TOLERANCE: f64 = 1e-2;
/// Relative residual accepted for gear, swing and driver rows, which are exact.
const EXACT_TOLERANCE: f64 = 1e-6;
/// Distance between the two points that pin a closure joint's axis (LDU).
const AXIS_SPAN: f64 = 20.0;
/// A gear is on its rack this far past the ends of the teeth, and this far from mesh distance
/// (LDU).
const RACK_SLACK: f64 = 1.5;

impl Mechanism {
    /// Whether gravity swings coordinate `k`'s turning body: it weighs ([`Mechanism::weighs`])
    /// and its weight hangs [`SWUNG_BY_WEIGHT`] or more off the joint's axis.
    pub(crate) fn swung_by_weight(&self, k: usize) -> bool {
        let Some(p) = &self.spring_physics else { return false };
        if p.gravity == DVec3::ZERO {
            return false;
        }
        let b = self.coord_body[k];
        let body = &self.bodies[b as usize];
        let (Some(axis), Some(parent)) = (body.axis, body.parent) else { return false };
        let Some(bm) = p.masses.get(b as usize).filter(|m| m.mass_kg > 0.0) else { return false };
        if !self.weighs(b) {
            return false;
        }
        let pose = &self.poses[parent as usize];
        let (at, dir) = (pose.transform_point3(axis.point), (pose.matrix3 * axis.dir).normalize_or_zero());
        let off = self.poses[b as usize].transform_point3(bm.com) - at;
        (off - dir * off.dot(dir)).length() >= SWUNG_BY_WEIGHT
    }

    /// Whether coordinate `k` turns a body (a pin) whose every child turns on the same line: its
    /// turning moves nothing its children's own joints could not, so friction keeps it still.
    pub(crate) fn spins_under_its_children(&self, k: usize) -> bool {
        let Some((b, line)) =
            self.bodies.iter().enumerate().find(|(_, x)| x.coord == Some(k)).and_then(|(b, x)| x.axis.map(|l| (b as BodyId, l)))
        else {
            return false;
        };
        let mut children = self.bodies.iter().filter(|x| x.parent == Some(b)).peekable();
        children.peek().is_some() && children.all(|x| x.coord.is_some() && x.axis.is_some_and(|l| l.same_as(&line, 0.5)))
    }

    /// [`Mechanism::spins_under_its_children`] for each of `coords`, in one pass over the bodies.
    pub(crate) fn pins_among(&self, coords: &[usize]) -> Vec<bool> {
        let n = coords.len();
        let mut slot = vec![usize::MAX; coords.iter().max().map_or(0, |&k| k + 1)];
        for (j, &k) in coords.iter().enumerate() {
            slot[k] = j;
        }
        // The body each coordinate turns (the first with it, as `spins_under_its_children` finds
        // it) and the line it turns on.
        let mut owner: Vec<Option<(BodyId, Option<kb_connect::Line3>)>> = vec![None; n];
        let mut owned = vec![usize::MAX; self.bodies.len()];
        for (b, x) in self.bodies.iter().enumerate() {
            if let Some(&j) = x.coord.and_then(|k| slot.get(k)).filter(|&&j| j != usize::MAX)
                && owner[j].is_none()
            {
                owner[j] = Some((b as BodyId, x.axis));
                owned[b] = j;
            }
        }
        let (mut any, mut all) = (vec![false; n], vec![true; n]);
        for x in &self.bodies {
            let Some(&j) = x.parent.and_then(|p| owned.get(p as usize)).filter(|&&j| j != usize::MAX) else { continue };
            let Some((_, Some(line))) = owner[j] else { continue };
            any[j] = true;
            all[j] &= x.coord.is_some() && x.axis.is_some_and(|l| l.same_as(&line, 0.5));
        }
        let pins: Vec<bool> = (0..n).map(|j| matches!(owner[j], Some((_, Some(_)))) && any[j] && all[j]).collect();
        debug_assert_eq!(pins, coords.iter().map(|&k| self.spins_under_its_children(k)).collect::<Vec<_>>());
        pins
    }

    /// Coordinates on the tree path from `body` up to (excluding) `stop`, with the current world
    /// axis of each joint.
    pub(crate) fn path_axes(&self, mut body: BodyId, stop: Option<BodyId>) -> Vec<(usize, DVec3)> {
        let mut out = Vec::new();
        while Some(body) != stop {
            let b = &self.bodies[body as usize];
            let Some(p) = b.parent else { break };
            if let (Some(axis), Some(c)) = (b.axis, b.coord) {
                out.push((c, self.poses[p as usize].matrix3 * axis.dir));
            }
            body = p;
        }
        out
    }

    /// World velocity of the point `x` (model space) fixed to `body`, LDU/s.
    pub fn point_velocity(&self, body: BodyId, x: DVec3) -> DVec3 {
        self.point_jacobian(body, x).into_iter().map(|(k, j)| j * self.qd[k]).sum()
    }

    /// How a world point fixed to `body` moves per unit of each coordinate on its root path.
    pub(crate) fn point_jacobian(&self, mut body: BodyId, x: DVec3) -> Vec<(usize, DVec3)> {
        let mut out = Vec::new();
        loop {
            let b = &self.bodies[body as usize];
            let Some(p) = b.parent else { break };
            let pose = &self.poses[p as usize];
            match (b.axis, b.slide, b.coord) {
                (Some(axis), _, Some(k)) if b.swing.is_some() => {
                    // A hanging load: it turns about the pulley's axis, then slides out along the
                    // string (turned with it).
                    let u = pose.matrix3 * axis.dir;
                    out.push((k, u.cross(x - pose.transform_point3(axis.point))));
                    if let (Some(s), Some(d)) = (b.slide_coord, b.swing) {
                        out.push((s, self.poses[body as usize].matrix3 * d));
                    }
                }
                (Some(axis), _, Some(k)) => {
                    // The axis in the world: a cylindrical joint's slide moves it along itself.
                    let u = pose.matrix3 * axis.dir;
                    let along = b.slide_coord.map_or(0.0, |s| self.q[s]);
                    let c = pose.transform_point3(axis.point + axis.dir * along);
                    out.push((k, u.cross(x - c)));
                    if let Some(s) = b.slide_coord {
                        out.push((s, u));
                    }
                }
                (None, Some(d), Some(k)) => out.push((k, pose.matrix3 * d)),
                _ => {}
            }
            body = p;
        }
        out
    }

    /// For a coupling without an exact carrier: whether a gear axis now moves relative to the
    /// fallback carrier (the approximation matters). Loose frame pieces between them that nothing
    /// moves, or an arm held still while its shaft turns, do not count.
    pub fn coupling_axes_move(&self, ci: usize) -> bool {
        let c = &self.couplings[ci];
        let (false, Some(carrier)) = (c.carrier_exact, c.carrier) else { return false };
        let moves = |body: BodyId, line: &crate::Line3| {
            let Some(parent) = self.bodies[body as usize].parent else { return false };
            [line.point, line.point + line.dir * AXIS_SPAN].into_iter().any(|p| {
                // The axis is fixed in the gear's parent; its velocity there minus the carrier's.
                let x = self.poses[parent as usize].transform_point3(p);
                let speed = |b: BodyId| self.point_jacobian(b, x).into_iter().fold(DVec3::ZERO, |v, (k, j)| v + j * self.qd[k]);
                (speed(parent) - speed(carrier)).length() > 1e-6
            })
        };
        moves(c.a, &c.a_line) || moves(c.b, &c.b_line)
    }

    /// The six scalar rows of closure `ci` (two axis points × xyz): `J·x = rhs`. With
    /// `position == true` the rhs is the current mismatch (for Newton), otherwise 0 (velocities).
    /// How far open closure `ci` is now (LDU).
    pub fn closure_gap(&self, ci: usize) -> f64 {
        self.closure_rows(ci, true).1
    }

    pub(crate) fn closure_rows(&self, ci: usize, position: bool) -> (Vec<Row>, f64) {
        let _t = timing::scope(Stage::Assemble);
        let crate::Closure { a, b, line, kind, planar, to, .. } = self.closures[ci];
        if let crate::ClosureKind::Cardan { yoke_a, yoke_b, at_a, at_b } = kind {
            let (mut rows, mut worst) = self.cardan_row(a, b, yoke_a, yoke_b, position);
            worst = worst.max(self.held_rows(a, b, at_a, at_b, position, &mut rows));
            return (rows, worst);
        }
        let ball = kind == crate::ClosureKind::Ball;
        if !ball && (kind != crate::ClosureKind::Revolute || (planar && to.is_none())) {
            return self.slide_rows(ci, position);
        }
        let mut rows = Vec::with_capacity(6);
        let mut worst: f64 = 0.0;
        let end = to.unwrap_or(line);
        // A revolute joint: two points of its axis stay together. A ball: its centre.
        let points = [(line.point, end.point), (line.point + line.dir * AXIS_SPAN, end.point + end.dir * AXIS_SPAN)];
        for (p, q) in points.into_iter().take(if ball { 1 } else { 2 }) {
            let xa = self.poses[a as usize].transform_point3(p);
            let xb = self.poses[b as usize].transform_point3(q);
            let r = xa - xb;
            worst = worst.max(r.length());
            let (ja, jb) = (self.point_jacobian(a, xa), self.point_jacobian(b, xb));
            for axis in 0..3 {
                let mut coefs: Vec<(usize, f64)> = Vec::new();
                for &(k, v) in &ja {
                    add(&mut coefs, k, v[axis]);
                }
                for &(k, v) in &jb {
                    add(&mut coefs, k, -v[axis]);
                }
                coefs.retain(|(_, v)| v.abs() > 1e-12);
                rows.push(Row { coefs, rhs: if position { -r[axis] } else { 0.0 } });
            }
        }
        (rows, worst)
    }

    /// The row of a universal joint's cross: `g = u_a·u_b` with the fork pins `u = R·yoke` of
    /// both ends, kept at 90° (`g = 0`). `ġ = (ω_a − ω_b)·(u_a × u_b)`.
    fn cardan_row(&self, a: crate::BodyId, b: crate::BodyId, yoke_a: DVec3, yoke_b: DVec3, position: bool) -> (Vec<Row>, f64) {
        let ua = self.poses[a as usize].matrix3 * yoke_a;
        let ub = self.poses[b as usize].matrix3 * yoke_b;
        let g = ua.dot(ub);
        let n = ua.cross(ub);
        let mut coefs: Vec<(usize, f64)> = Vec::new();
        for (k, u) in self.path_axes(a, None) {
            add(&mut coefs, k, u.dot(n));
        }
        for (k, u) in self.path_axes(b, None) {
            add(&mut coefs, k, -u.dot(n));
        }
        coefs.retain(|(_, v)| v.abs() > 1e-12);
        // The mismatch in LDU-like units for the binding test: the angle error times a 20 LDU arm.
        (vec![Row { coefs, rhs: if position { -g } else { 0.0 } }], g.abs() * AXIS_SPAN)
    }

    /// Adds the three rows that hold a universal joint's ends together: `at_a` (fixed in `a`)
    /// moves as `at_b` (fixed in `b`) does, seen from the nearest body both hang on (so turning
    /// that body, which carries the whole joint, does not count). Returns how far apart they are
    /// (LDU).
    fn held_rows(&self, a: crate::BodyId, b: crate::BodyId, at_a: DVec3, at_b: DVec3, position: bool, rows: &mut Vec<Row>) -> f64 {
        let line_up = |mut x: crate::BodyId| {
            let mut out = vec![x];
            while let Some(p) = self.bodies[x as usize].parent {
                out.push(p);
                x = p;
            }
            out
        };
        let above_a = line_up(a);
        let common = line_up(b).into_iter().find(|x| above_a.contains(x));
        let turned = common.map_or(glam::DMat3::IDENTITY, |c| self.poses[c as usize].matrix3);
        let shared: Vec<usize> =
            common.map_or_else(Vec::new, |c| self.point_jacobian(c, DVec3::ZERO).into_iter().map(|(k, _)| k).collect());
        let xa = self.poses[a as usize].transform_point3(at_a);
        let xb = self.poses[b as usize].transform_point3(at_b);
        let r = xa - xb - turned * (at_a - at_b);
        let (ja, jb) = (self.point_jacobian(a, xa), self.point_jacobian(b, xb));
        for axis in 0..3 {
            let mut coefs: Vec<(usize, f64)> = Vec::new();
            for &(k, v) in ja.iter().filter(|(k, _)| !shared.contains(k)) {
                add(&mut coefs, k, v[axis]);
            }
            for &(k, v) in jb.iter().filter(|(k, _)| !shared.contains(k)) {
                add(&mut coefs, k, -v[axis]);
            }
            // A centre on its shaft line leaves rounding only.
            coefs.retain(|(_, v)| v.abs() > 1e-9);
            rows.push(Row { coefs, rhs: if position { -r[axis] } else { 0.0 } });
        }
        r.length()
    }

    /// The rows of a slide, cylindrical or channel closure. Slide: three points of `b` may only
    /// move along the slide relative to `a`, all by the same amount. Cylindrical: two points on the
    /// axis of `b` stay on the axis of `a` (turning and sliding are free). Channel: two points on
    /// the roller axis of `b` stay on the mid-plane of `a`. A revolute joint on a planar loop: one
    /// point of the axis of `b` stays on the axis of `a`, in the plane only.
    /// Each row is `g = w·(x_b − x_a)` with `w` fixed in `a`, so
    /// `ġ = w·(ẋ_b − ẋ_a) + ω_a·(w × (x_b − x_a))`.
    /// With `to` (a cylindrical joint being closed, [`Mechanism::nudge`]) the points of `b` are on
    /// its axis `to` instead (at rest), as a revolute joint's are.
    fn slide_rows(&self, ci: usize, position: bool) -> (Vec<Row>, f64) {
        let crate::Closure { a, b, line, kind, planar, to, .. } = self.closures[ci];
        let cylindrical = kind == crate::ClosureKind::Cylindrical;
        let channel = match kind {
            crate::ClosureKind::Channel { normal } => Some(normal),
            _ => None,
        };
        let d = line.dir;
        let n1 = d.any_orthonormal_vector();
        let n2 = d.cross(n1);
        let points = if cylindrical || channel.is_some() || planar {
            [line.point, line.point + d * AXIS_SPAN, line.point]
        } else {
            [line.point, line.point + n1 * AXIS_SPAN, line.point + n2 * AXIS_SPAN]
        };
        // Where each point is in `b` (at rest): the same, or on `to` for a cylindrical joint closing.
        let in_b = |i: usize, p: DVec3| match to.filter(|_| cylindrical) {
            Some(t) if i == 1 => t.point + t.dir * AXIS_SPAN,
            Some(t) => t.point,
            None => p,
        };
        let xs: Vec<(DVec3, DVec3)> = points
            .iter()
            .enumerate()
            .map(|(i, &p)| (self.poses[a as usize].transform_point3(p), self.poses[b as usize].transform_point3(in_b(i, p))))
            .collect();
        let jac: Vec<_> = xs.iter().map(|&(xa, xb)| (self.point_jacobian(a, xa), self.point_jacobian(b, xb))).collect();
        let turn_a = self.path_axes(a, None);
        // (point, sign) terms and the direction they are measured along (in `a`).
        let mut specs: Vec<(Vec<(usize, f64)>, DVec3)> = Vec::new();
        if let Some(normal) = channel {
            specs.push((vec![(0, 1.0)], normal));
            specs.push((vec![(1, 1.0)], normal));
        } else if planar {
            specs.push((vec![(0, 1.0)], n1));
            specs.push((vec![(0, 1.0)], n2));
        } else {
            for i in 0..if cylindrical { 2 } else { 3 } {
                specs.push((vec![(i, 1.0)], n1));
                specs.push((vec![(i, 1.0)], n2));
            }
        }
        if !cylindrical && channel.is_none() && !planar {
            for i in 1..3 {
                specs.push((vec![(i, 1.0), (0, -1.0)], d));
            }
        }
        let mut rows = Vec::with_capacity(specs.len());
        let mut worst: f64 = 0.0;
        for (terms, w) in specs {
            let ww = self.poses[a as usize].matrix3 * w;
            let v = terms.iter().fold(DVec3::ZERO, |acc, &(i, s)| acc + (xs[i].1 - xs[i].0) * s);
            let g = ww.dot(v);
            worst = worst.max(g.abs());
            let mut coefs: Vec<(usize, f64)> = Vec::new();
            for &(i, s) in &terms {
                for &(k, j) in &jac[i].1 {
                    add(&mut coefs, k, s * ww.dot(j));
                }
                for &(k, j) in &jac[i].0 {
                    add(&mut coefs, k, -s * ww.dot(j));
                }
            }
            for &(k, u) in &turn_a {
                add(&mut coefs, k, u.dot(ww.cross(v)));
            }
            coefs.retain(|(_, v)| v.abs() > 1e-12);
            rows.push(Row { coefs, rhs: if position { -g } else { 0.0 } });
        }
        (rows, worst)
    }

    /// The velocity rows of closure `ci` (diagnostics).
    pub fn closure_coefs(&self, ci: usize) -> Vec<Vec<(usize, f64)>> {
        self.closure_rows(ci, false).0.into_iter().map(|r| r.coefs).collect()
    }

    /// The coordinates and coefficients of coupling `ci`'s velocity row (diagnostics).
    pub fn coupling_coefs(&self, ci: usize) -> Vec<(usize, f64)> {
        self.coupling_row(ci).coefs
    }

    /// Driver `d` as an equation over the coordinates: `Σ coef·q̇ = speed` (for exporting it).
    pub fn driver_coefs(&self, d: &crate::Driver) -> Option<(Vec<(usize, f64)>, f64)> {
        self.driver_row(d).map(|r| (r.coefs, r.rhs))
    }

    pub(crate) fn coupling_row(&self, ci: usize) -> Row {
        self.gear_row(&self.couplings[ci])
    }

    /// Slip clutch `ci` slipping under a load past its rating: its gear held where it is (turning
    /// only with what its axle turns in) while its axle turns on. (The load would really turn it
    /// back, against the clutch's drag; held is near enough while the motor runs.)
    pub(crate) fn clutch_hold_row(&self, ci: usize) -> Row {
        let c = &self.couplings[ci];
        self.gear_row(&crate::Coupling { ratio: 0.0, carrier: self.bodies[c.a as usize].parent, ..*c })
    }

    /// The rows of island `ii`'s couplings as they hold now: each gear pair's, a slipping clutch's
    /// none (or, slipping under load, its gear held).
    pub(crate) fn coupling_rows(&self, ii: usize) -> Vec<Row> {
        self.islands[ii]
            .couplings
            .iter()
            .filter_map(|&ci| match (self.is_slipping(ci), self.hold_slip.get(ci).copied().unwrap_or(false)) {
                (false, _) => Some(self.coupling_row(ci)),
                (true, true) => Some(self.clutch_hold_row(ci)),
                (true, false) => None,
            })
            .collect()
    }

    /// Where rack coupling `ri`'s gear touches its rack now, how far along the teeth that is
    /// (LDU from their start), and whether it is on them: within the toothed length, with the
    /// gear still about a pitch radius from the pitch line.
    pub fn rack_contact(&self, ri: usize) -> (DVec3, f64, bool) {
        let r = &self.racks[ri];
        let (gp, rp) = (&self.poses[r.gear as usize], &self.poses[r.rack as usize]);
        let c = gp.transform_point3(r.center);
        let (o, t, n) = (rp.transform_point3(r.line.point), rp.matrix3 * r.line.dir, rp.matrix3 * r.normal);
        let p = c - n * r.radius;
        let s = (p - o).dot(t);
        let on = (-RACK_SLACK..=r.length + RACK_SLACK).contains(&s) && ((c - o).dot(n) - r.radius).abs() <= RACK_SLACK;
        (p, s, on)
    }

    /// Rack coupling `ri`'s rolling row: at the contact, the gear's pitch point and the rack
    /// move alike along the rack, `(v_gear(p) − v_rack(p))·t = 0`.
    fn rack_row(&self, ri: usize) -> Row {
        let r = &self.racks[ri];
        let (p, _, _) = self.rack_contact(ri);
        let t = self.poses[r.rack as usize].matrix3 * r.line.dir;
        let mut coefs: Vec<(usize, f64)> = Vec::new();
        for (k, j) in self.point_jacobian(r.gear, p) {
            add(&mut coefs, k, t.dot(j));
        }
        for (k, j) in self.point_jacobian(r.rack, p) {
            add(&mut coefs, k, -t.dot(j));
        }
        coefs.retain(|(_, v)| v.abs() > 1e-12);
        Row { coefs, rhs: 0.0 }
    }

    /// Rack coupling `ri`'s mesh row: the gear's centre stays as far from the rack's pitch line as
    /// built, `g = n·(c − o) − r − gap = 0` with `n` and `o` fixed in the rack, so
    /// `ġ = n·(v_gear(c) − v_rack(c))`. With `position == true` the rhs is `−g` (for Newton).
    /// A rack resting on its gear (a saw frame on its pinion) then tilts and slides over it but
    /// stays in mesh; where something else already sets the distance (a rack on its own slide)
    /// the row only repeats it.
    pub(crate) fn rack_hold_row(&self, ri: usize, position: bool) -> Row {
        let r = &self.racks[ri];
        let (gp, rp) = (&self.poses[r.gear as usize], &self.poses[r.rack as usize]);
        let c = gp.transform_point3(r.center);
        let (o, n) = (rp.transform_point3(r.line.point), rp.matrix3 * r.normal);
        let g = (c - o).dot(n) - r.radius - r.gap;
        let mut coefs: Vec<(usize, f64)> = Vec::new();
        for (k, j) in self.point_jacobian(r.gear, c) {
            add(&mut coefs, k, n.dot(j));
        }
        for (k, j) in self.point_jacobian(r.rack, c) {
            add(&mut coefs, k, -n.dot(j));
        }
        coefs.retain(|(_, v)| v.abs() > 1e-12);
        Row { coefs, rhs: if position { -g } else { 0.0 } }
    }

    /// The rows of island `ii`'s gears that are on their racks now: each rolls along its rack and
    /// stays in mesh with it. With `position == true` the mesh rows' rhs is how far off they are.
    pub(crate) fn rack_rows(&self, ii: usize, position: bool) -> Vec<Row> {
        let on: Vec<usize> = self.islands[ii].racks.iter().copied().filter(|&ri| self.rack_contact(ri).2).collect();
        let mut rows: Vec<Row> = on.iter().map(|&ri| self.rack_row(ri)).collect();
        rows.extend(
            on.iter().filter(|&&ri| self.racks[ri].holds).map(|&ri| self.rack_hold_row(ri, position)).filter(|r| !r.coefs.is_empty()),
        );
        rows
    }

    /// Rack couplings whose gear has rolled off the teeth.
    pub fn off_racks(&self) -> Vec<usize> {
        (0..self.racks.len()).filter(|&ri| !self.rack_contact(ri).2).collect()
    }

    /// Worms of island `ii` that nothing drives from their own side, held still against their
    /// carrier: a worm cannot be turned by its wheel, so an undriven worm train locks the wheel
    /// (a differential's case on a worm stays put). One row each, `(ω_worm − ω_carrier)·â = 0`,
    /// with the worm's coupling.
    fn worm_holds(&self, ii: usize) -> Vec<(usize, Row)> {
        let isl = &self.islands[ii];
        let worms: Vec<usize> = isl.couplings.iter().copied().filter(|&ci| self.couplings[ci].worm).collect();
        if worms.is_empty() {
            return Vec::new();
        }
        // The island's coordinates linked by everything but the worm meshes: those a driver
        // reaches are driven.
        let mut uf: Vec<usize> = (0..self.coord_count()).collect();
        let mut link = |row: &Row| {
            for w in row.coefs.windows(2) {
                let (a, b) = (find(&mut uf, w[0].0), find(&mut uf, w[1].0));
                uf[a] = b;
            }
        };
        for &ci in isl.couplings.iter().filter(|&&ci| !self.couplings[ci].worm) {
            link(&self.coupling_row(ci));
        }
        for row in self.rack_rows(ii, false) {
            link(&row);
        }
        for &ci in &isl.closures {
            self.closure_rows(ci, false).0.iter().for_each(&mut link);
        }
        for &si in &isl.swings {
            self.swing_rows(si, false).iter().for_each(&mut link);
        }
        for &ri in &isl.shifts {
            self.shift_rows(ri).iter().for_each(&mut link);
        }
        for &si in &isl.sliding {
            self.sliding_rows(si).iter().for_each(&mut link);
        }
        let mut driven: Vec<usize> = Vec::new();
        for row in self.driver_rows(ii, false) {
            driven.extend(row.coefs.iter().map(|&(k, _)| find(&mut uf, k)));
        }
        let mut out = Vec::new();
        for ci in worms {
            let c = &self.couplings[ci];
            let axis = self.poses[c.a as usize].matrix3 * c.a_axis;
            let carrier: Vec<usize> = c.carrier.map_or_else(Vec::new, |b| self.path_axes(b, None).into_iter().map(|(k, _)| k).collect());
            let own: Vec<(usize, DVec3)> = self.path_axes(c.a, None).into_iter().filter(|(k, _)| !carrier.contains(k)).collect();
            if own.iter().any(|&(k, _)| driven.contains(&find(&mut uf, k))) {
                continue;
            }
            let mut coefs: Vec<(usize, f64)> = Vec::new();
            for (k, u) in self.path_axes(c.a, None) {
                add(&mut coefs, k, u.dot(axis));
            }
            if let Some(b) = c.carrier {
                for (k, u) in self.path_axes(b, None) {
                    add(&mut coefs, k, -u.dot(axis));
                }
            }
            coefs.retain(|(_, v)| v.abs() > 1e-12);
            if !coefs.is_empty() {
                out.push((ci, Row { coefs, rhs: 0.0 }));
            }
        }
        out
    }

    /// The Willis row of a gear mesh.
    pub(crate) fn gear_row(&self, c: &crate::Coupling) -> Row {
        let a_axis = self.poses[c.a as usize].matrix3 * c.a_axis;
        let b_axis = self.poses[c.b as usize].matrix3 * c.b_axis;
        let mut coefs: Vec<(usize, f64)> = Vec::new();
        let mut add = |k: usize, v: f64| add(&mut coefs, k, v);
        // (ω_B − ω_C)·b̂ − ratio·(ω_A − ω_C)·â = 0, with every ω summed over its full root path
        // (shared ancestors cancel).
        for (k, u) in self.path_axes(c.b, None) {
            add(k, u.dot(b_axis));
        }
        for (k, u) in self.path_axes(c.a, None) {
            add(k, -c.ratio * u.dot(a_axis));
        }
        if let Some(carrier) = c.carrier {
            for (k, u) in self.path_axes(carrier, None) {
                add(k, -u.dot(b_axis) + c.ratio * u.dot(a_axis));
            }
        }
        coefs.retain(|(_, v)| v.abs() > 1e-12);
        Row { coefs, rhs: 0.0 }
    }

    /// Driver `d`'s velocity row: its own coordinate, or with a reference
    /// `(ω_body − ω_reference)·axis = speed` (shared ancestors cancel). None if nothing can turn.
    pub(crate) fn driver_row(&self, d: &crate::Driver) -> Option<Row> {
        let Some((reference, axis)) = d.reference else {
            let c = self.bodies[d.body as usize].coord?;
            return Some(Row { coefs: vec![(c, 1.0)], rhs: d.speed });
        };
        let axis = self.poses[reference as usize].matrix3 * axis;
        let mut coefs: Vec<(usize, f64)> = Vec::new();
        for (k, u) in self.path_axes(d.body, None) {
            add(&mut coefs, k, u.dot(axis));
        }
        for (k, u) in self.path_axes(reference, None) {
            add(&mut coefs, k, -u.dot(axis));
        }
        coefs.retain(|(_, v)| v.abs() > 1e-12);
        (!coefs.is_empty()).then_some(Row { coefs, rhs: d.speed })
    }

    /// Driver rows of island `ii` (`Δ = 0` when projecting positions).
    pub(crate) fn driver_rows(&self, ii: usize, position: bool) -> Vec<Row> {
        self.drivers
            .iter()
            .filter_map(|d| self.driver_row(d))
            .filter(|r| self.island_of[r.coefs[0].0] == ii)
            .map(|r| if position { Row { rhs: 0.0, ..r } } else { r })
            .collect()
    }

    /// The rows of island `ii`'s springs that are off their rest length: the rate the length
    /// changes at, asked to close the gap in about [`SPRING_TIME`] (at most [`SPRING_SPEED`]).
    /// Only the island's own coordinates count; others are taken as they are.
    pub(crate) fn spring_rows(&self, ii: usize) -> Vec<Row> {
        self.spring_lengths(ii, false)
            .into_iter()
            .map(|r| Row { rhs: (-r.rhs / SPRING_TIME).clamp(-SPRING_SPEED, SPRING_SPEED), ..r })
            .collect()
    }

    /// Spring `si`'s length now (LDU): round all its points.
    pub fn spring_length(&self, si: usize) -> f64 {
        let w: Vec<DVec3> = self.springs[si].points().map(|(b, p)| self.poses[b as usize].transform_point3(p)).collect();
        w.windows(2).map(|p| p[0].distance(p[1])).sum()
    }

    /// How fast spring `si`'s length grows (LDU/s) at the bodies' speeds now.
    pub fn spring_speed(&self, si: usize) -> f64 {
        self.spring_jacobian(si, |_| true).iter().map(|&(k, c)| c * self.qd.get(k).copied().unwrap_or(0.0)).sum()
    }

    /// How fast spring `si`'s length grows per unit of each coordinate `keep` takes (LDU): each
    /// straight piece grows by its far end moving away from its near one.
    pub fn spring_jacobian(&self, si: usize, keep: impl Fn(usize) -> bool) -> Vec<(usize, f64)> {
        let pts: Vec<(BodyId, DVec3)> = self.springs[si].points().map(|(b, p)| (b, self.poses[b as usize].transform_point3(p))).collect();
        let mut coefs: Vec<(usize, f64)> = Vec::new();
        for w in pts.windows(2) {
            let u = (w[1].1 - w[0].1).normalize_or_zero();
            if u == DVec3::ZERO {
                continue;
            }
            for (sign, (body, p)) in [(1.0, w[1]), (-1.0, w[0])] {
                for (k, v) in self.point_jacobian(body, p) {
                    if keep(k) {
                        add(&mut coefs, k, sign * u.dot(v));
                    }
                }
            }
        }
        coefs.retain(|(_, c)| c.abs() > 1e-12);
        coefs
    }

    /// Island `ii`'s springs that its coordinates stretch, as rows: how fast each length grows
    /// per unit of each coordinate (LDU), and in `rhs` how far it pulls from rest (LDU), with the
    /// spring's index. With `all == false` only those off their rest length. A slack band is left
    /// out: it neither pulls nor holds.
    pub(crate) fn spring_lengths_of(&self, ii: usize, all: bool) -> Vec<(usize, Row)> {
        let mut out = Vec::new();
        for (si, s) in self.springs.iter().enumerate() {
            let len = self.spring_length(si);
            let off = s.stretch(len);
            if s.slack && len <= s.rest {
                continue;
            }
            if !all && off.abs() < SPRING_AT_REST {
                continue;
            }
            let coefs = self.spring_jacobian(si, |k| self.island_of.get(k) == Some(&ii));
            if !coefs.is_empty() {
                out.push((si, Row { coefs, rhs: off }));
            }
        }
        out
    }

    /// [`Self::spring_lengths_of`] without the indices.
    pub(crate) fn spring_lengths(&self, ii: usize, all: bool) -> Vec<Row> {
        self.spring_lengths_of(ii, all).into_iter().map(|(_, r)| r).collect()
    }

    /// Island `ii`'s springs for its velocity solve: physical ones while the mechanism steps
    /// ([`Springs::Physical`], with each one's stiffness and damping), held at their length for a
    /// sensitivity solve (`only`), else returning to rest.
    fn springs_for(&self, ii: usize, sensitivity: bool) -> Springs {
        match &self.spring_physics {
            Some(_) if sensitivity => Springs::Return(self.spring_lengths(ii, true).into_iter().map(|r| Row { rhs: 0.0, ..r }).collect()),
            Some(p) => {
                let (rates, rows) = self
                    .spring_lengths_of(ii, true)
                    .into_iter()
                    .map(|(si, r)| {
                        let (k, c) = self.springs[si].rate.unwrap_or((p.stiffness, p.damping));
                        ((k, c, self.springs[si].push), r)
                    })
                    .unzip();
                // A slack band still leaves what it flung moving: the island keeps its momentum.
                let springy =
                    (0..self.springs.len()).any(|si| !self.spring_jacobian(si, |k| self.island_of.get(k) == Some(&ii)).is_empty());
                Springs::Physical(rows, rates, self.has_weight(ii) || springy)
            }
            None => Springs::Return(self.spring_rows(ii)),
        }
    }

    /// What falls as soon as the model plays: per linkage that moves by its weight (nothing
    /// drives it, no gear train or loop ties it), the joint whose friction cannot hold what hangs
    /// on it where it is built, as the body that turns there and the heaviest body that turns with
    /// it.
    pub fn falls_when_played(&self) -> Vec<(BodyId, BodyId)> {
        use crate::dynamics::LDU_M;
        let Some(p) = &self.spring_physics else { return Vec::new() };
        if p.gravity == DVec3::ZERO {
            return Vec::new();
        }
        let under = |mut x: BodyId, top: BodyId| loop {
            if x == top {
                return true;
            }
            match self.bodies[x as usize].parent {
                Some(q) => x = q,
                None => return false,
            }
        };
        let mut out = Vec::new();
        for (ii, isl) in self.islands.iter().enumerate() {
            if isl.driven || !isl.closures.is_empty() || !isl.couplings.is_empty() || !isl.cams.is_empty() || !self.has_weight(ii) {
                continue;
            }
            for &k in &isl.coords {
                // (A frame on a floor stands on its wheels: its root joint holds nothing up.)
                if !self.weighted_coord.get(k).copied().unwrap_or(false) || self.floor_root(k) {
                    continue;
                }
                let top = self.coord_body[k];
                let (mut torque, mut heaviest) = (0.0, (0.0, top));
                for b in (0..self.bodies.len() as BodyId).filter(|&b| under(b, top)) {
                    let Some(m) = p.masses.get(b as usize).filter(|m| m.mass_kg > 0.0 && self.weighs(b)) else { continue };
                    let com = self.poses[b as usize].transform_point3(m.com);
                    for (kk, v) in self.point_jacobian(b, com) {
                        if kk == k {
                            torque += (v * LDU_M).dot(p.gravity) * m.mass_kg;
                        }
                    }
                    if m.mass_kg > heaviest.0 {
                        heaviest = (m.mass_kg, b);
                    }
                }
                let holds = p.coulomb.get(k).copied().unwrap_or(0.0);
                if torque.abs() > holds * 1.05 + 1e-9 {
                    out.push((top, heaviest.1));
                    break;
                }
            }
        }
        out
    }

    /// Whether gravity moves island `ii`: real physics with gravity on, and a part with mass that
    /// one of its coordinates moves.
    pub(crate) fn has_weight(&self, ii: usize) -> bool {
        let Some(p) = &self.spring_physics else { return false };
        p.gravity != DVec3::ZERO
            && self.islands[ii].moved_bodies.iter().any(|&b| self.weighs(b) && p.masses.get(b as usize).is_some_and(|m| m.mass_kg > 0.0))
    }

    /// The rows of swing gear `si` (plan `swing-gears.md` §2.2): its arm's angle is always
    /// prescribed (pinned at `hold`, or keeping pace with the sun towards its goal), and while
    /// engaged the planet–target mesh row joins in. With `position == true` the pinned arm row's
    /// rhs is the angle error (the mesh row is left out: a newly engaged target's train belongs to
    /// another island until the islands are rebuilt). A driven arm has no swing rows.
    pub(crate) fn swing_rows(&self, si: usize, position: bool) -> Vec<Row> {
        let s = &self.swings[si];
        if self.drivers.iter().any(|d| d.body == s.arm) {
            return Vec::new();
        }
        let theta = self.swing_angle(si);
        let mut coefs = s.arm_coefs.clone();
        let mut rhs = 0.0;
        match s.state {
            crate::SwingState::Swinging(d) => {
                // θ̇_arm = sign(goal − θ)·|θ̇_sun|, and the sun turns in direction d.
                let goal = s.goal(d).map_or(theta, |(g, _)| g);
                let k = if (goal - theta).abs() < crate::swing::AT_GOAL { 0.0 } else { (goal - theta).signum() * f64::from(d) };
                for &(j, c) in &s.sun_coefs {
                    add(&mut coefs, j, -k * c);
                }
            }
            _ if position => rhs = s.hold - theta,
            _ => {}
        }
        coefs.retain(|(_, v)| v.abs() > 1e-12);
        let mut rows = vec![Row { coefs, rhs }];
        // Nothing swinging with the arm slides along its shaft (back to the model if it did).
        for &k in &s.slides {
            rows.push(Row { coefs: vec![(k, 1.0)], rhs: if position { -self.q[k] } else { 0.0 } });
        }
        if let crate::SwingState::Engaged(d) = s.state
            && let Some(t) = &s.targets[crate::swing::slot(d)]
            && !position
        {
            rows.push(self.gear_row(&t.coupling));
        }
        rows
    }

    /// The rows of driving ring `ri`: while engaged, its clutch gear turns with the axle.
    pub(crate) fn shift_rows(&self, ri: usize) -> Vec<Row> {
        let r = &self.shifts[ri];
        match r.state {
            crate::ShiftState::Engaged(k) => r.sides[k].as_ref().map(|s| self.gear_row(&s.coupling)).into_iter().collect(),
            crate::ShiftState::Neutral => Vec::new(),
        }
    }

    /// Recomputes islands and their DOF report (call after drivers or topology change).
    pub fn rebuild_islands(&mut self) {
        let _t = timing::scope(Stage::Rebuild);
        let n = self.coord_count();
        let mut uf: Vec<usize> = (0..n).collect();
        let link = |uf: &mut Vec<usize>, rows: &[Row]| {
            let ks: Vec<usize> = rows.iter().flat_map(|r| r.coefs.iter().map(|&(k, _)| k)).collect();
            for w in ks.windows(2) {
                let (a, b) = (find(uf, w[0]), find(uf, w[1]));
                uf[a] = b;
            }
        };
        let rows_of_coupling: Vec<Row> = (0..self.couplings.len()).map(|ci| self.coupling_row(ci)).collect();
        for row in &rows_of_coupling {
            link(&mut uf, std::slice::from_ref(row));
        }
        // A slip clutch's gear may be held still while its axle turns (`clutch_hold_row`): one
        // island with the axle.
        for ci in (0..self.couplings.len()).filter(|&ci| self.couplings[ci].clutch) {
            link(&mut uf, &[self.clutch_hold_row(ci)]);
        }
        let rows_of_rack: Vec<Row> = (0..self.racks.len()).map(|ri| self.rack_row(ri)).collect();
        // Its rolling and mesh rows together: at some poses one alone misses a joint that moves it.
        let rows_of_hold: Vec<Row> = (0..self.racks.len()).map(|ri| self.rack_hold_row(ri, false)).collect();
        for (roll, hold) in rows_of_rack.iter().zip(&rows_of_hold) {
            link(&mut uf, &[roll.clone(), hold.clone()]);
        }
        let rows_of_screw: Vec<Row> = (0..self.screws.len()).map(|si| self.screw_row(si)).collect();
        for row in &rows_of_screw {
            link(&mut uf, std::slice::from_ref(row));
        }
        let rows_of_cam = self.all_cam_rows();
        for row in rows_of_cam.iter().flatten() {
            link(&mut uf, std::slice::from_ref(row));
        }
        let rows_of_closure: Vec<Vec<Row>> = (0..self.closures.len()).map(|ci| self.closure_rows(ci, false).0).collect();
        for rows in &rows_of_closure {
            link(&mut uf, rows);
        }
        let rows_of_driver: Vec<Row> = self.drivers.iter().filter_map(|d| self.driver_row(d)).collect();
        for row in &rows_of_driver {
            link(&mut uf, std::slice::from_ref(row));
        }
        let rows_of_swing: Vec<Vec<Row>> = (0..self.swings.len()).map(|si| self.swing_rows(si, false)).collect();
        for rows in &rows_of_swing {
            link(&mut uf, rows);
        }
        let rows_of_shift: Vec<Vec<Row>> = (0..self.shifts.len()).map(|ri| self.shift_rows(ri)).collect();
        for rows in &rows_of_shift {
            link(&mut uf, rows);
        }
        let rows_of_sliding: Vec<Vec<Row>> = (0..self.sliding.len()).map(|si| self.sliding_rows(si)).collect();
        for rows in &rows_of_sliding {
            link(&mut uf, rows);
        }
        // A stop between two moving bodies joins their islands: one pushes the other.
        // (Linked below, once the linkages are known without them.)
        let rows_of_stop: Vec<Row> = (0..self.stops.len()).map(|si| self.stop_row(si)).collect();
        // A limit on two coaxial joints together holds them in one island.
        for l in &self.limits {
            if let crate::LimitOn::Coaxial(a, b, _) | crate::LimitOn::Cone(a, b) = l.on {
                let (ra, rb) = (find(&mut uf, a), find(&mut uf, b));
                uf[ra] = rb;
            }
        }
        // An arm keeping pace with its sun has a row without the sun's coordinates (when it turns on
        // the sun shaft), but it still belongs with the sun.
        for s in &self.swings {
            let ks: Vec<usize> = s.arm_coefs.iter().chain(&s.sun_coefs).map(|&(k, _)| k).collect();
            for w in ks.windows(2) {
                let (a, b) = (find(&mut uf, w[0]), find(&mut uf, w[1]));
                uf[a] = b;
            }
        }
        // Real springs move what they pull by its momentum, both ends together: one island
        // (plan `mechanism-coverage.md` phase 5: a band between a lever and the frame).
        if self.spring_physics.is_some() {
            for si in 0..self.springs.len() {
                let coefs = self.spring_jacobian(si, |_| true);
                link(&mut uf, &[Row { coefs, rhs: 0.0 }]);
            }
        }
        // With gravity or real springs, a joint nothing constrains (a pin spinning in its hole, an
        // arm hanging on it) moves with what it hangs from: a weight or a spring on it turns the
        // joints above it too, so they are solved as one island.
        if self.spring_physics.as_ref().is_some_and(|p| p.gravity != DVec3::ZERO || !self.springs.is_empty()) {
            let mut constrained = vec![false; n];
            let all_rows = rows_of_coupling
                .iter()
                .chain(&rows_of_rack)
                .chain(&rows_of_hold)
                .chain(&rows_of_screw)
                .chain(rows_of_cam.iter().flatten())
                .chain(rows_of_closure.iter().flatten())
                .chain(&rows_of_driver)
                .chain(rows_of_swing.iter().flatten())
                .chain(rows_of_shift.iter().flatten())
                .chain(rows_of_sliding.iter().flatten())
                .chain(&rows_of_stop);
            for row in all_rows {
                for &(k, _) in &row.coefs {
                    let r = find(&mut uf, k);
                    constrained[r] = true;
                }
            }
            for s in &self.swings {
                for &(k, _) in s.arm_coefs.iter().chain(&s.sun_coefs) {
                    let r = find(&mut uf, k);
                    constrained[r] = true;
                }
            }
            // Without gravity only a spring moves a free joint: one no spring pulls (a claw hung
            // below a cylinder-driven boom) stays where it is put, held by what it hangs from,
            // rather than swinging on with nothing to slow it (its friction is from its weight).
            let weight = self.spring_physics.as_ref().is_some_and(|p| p.gravity != DVec3::ZERO);
            let mut sprung = vec![weight; n];
            if !weight {
                // Every joint a spring's end hangs on (a band hooked on its axle's axis too).
                for sp in &self.springs {
                    for (b, _) in sp.points() {
                        let mut at = Some(b);
                        while let Some(x) = at {
                            let body = &self.bodies[x as usize];
                            for c in [body.coord, body.slide_coord].into_iter().flatten() {
                                sprung[c] = true;
                            }
                            at = body.parent;
                        }
                    }
                }
            }
            let free: Vec<bool> = (0..n).map(|k| !constrained[find(&mut uf, k)] && sprung[k]).collect();
            for k in (0..n).filter(|&k| free[k]) {
                let mut b = self.bodies[self.coord_body[k] as usize].parent;
                while let Some(x) = b {
                    // (Not with a frame on a floor: what hangs on it is a linkage of its own, as
                    // on a fixed frame.)
                    if self.vehicle_frame(x) || self.rest.groups.iter().any(|g| g.root == x) {
                        break;
                    }
                    let body = &self.bodies[x as usize];
                    if let Some(a) = body.coord.or(body.slide_coord) {
                        let (ra, rk) = (find(&mut uf, a), find(&mut uf, k));
                        uf[rk] = ra;
                        break;
                    }
                    b = body.parent;
                }
            }
        }
        // Which linkage each coordinate belongs to, before stops join any: parts of one linkage
        // move by their joints, so live contacts between them are near-misses in the build.
        self.linkage_of = (0..n).map(|k| find(&mut uf, k)).collect();
        // Which linkages move by their weight: gravity on, nothing driving them, no gear train
        // tying them (live contacts count where one side does).
        let gravity = self.spring_physics.as_ref().is_some_and(|p| p.gravity != DVec3::ZERO);
        let mut held = vec![false; n];
        for row in rows_of_driver.iter().chain(&rows_of_coupling).chain(&rows_of_rack).chain(&rows_of_screw) {
            for &(k, _) in &row.coefs {
                held[self.linkage_of[k]] = true;
            }
        }
        self.weighted_coord = (0..n).map(|k| gravity && !held[self.linkage_of[k]]).collect();
        for row in &rows_of_stop {
            link(&mut uf, std::slice::from_ref(row));
        }
        // A floor ties the frame's root joint and what carries each wheel into one island: the
        // wheels hold the frame up and push it along.
        // (Each vehicle its own.)
        for ks in self.floor_coords() {
            for w in ks.windows(2) {
                let (a, b) = (find(&mut uf, w[0]), find(&mut uf, w[1]));
                uf[a] = b;
            }
        }
        // So does resting: a group's root joint, and what carries a disc and the face under it.
        for ks in self.rest_coords() {
            for w in ks.windows(2) {
                let (a, b) = (find(&mut uf, w[0]), find(&mut uf, w[1]));
                uf[a] = b;
            }
        }
        // A string ties what it runs over, its drums and its load into one island. It pulls one
        // way only, like a contact: what hangs on it is a linkage of its own, moving by its
        // weight, and stops against what it lands on.
        for ri in 0..self.ropes.len() {
            let ks = self.rope_coords(ri);
            for w in ks.windows(2) {
                let (a, b) = (find(&mut uf, w[0]), find(&mut uf, w[1]));
                uf[a] = b;
            }
        }
        // Gears that mesh when pressed together: their stop and, pressed, their gear row tie the
        // lever and both trains into one island. Like a contact, they press one way only.
        for pi in 0..self.presses.len() {
            let ks = self.press_coords(pi);
            for w in ks.windows(2) {
                let (a, b) = (find(&mut uf, w[0]), find(&mut uf, w[1]));
                uf[a] = b;
            }
        }
        let mut island_index = vec![usize::MAX; n];
        let mut islands: Vec<IslandReport> = Vec::new();
        for k in 0..n {
            let r = find(&mut uf, k);
            if island_index[r] == usize::MAX {
                island_index[r] = islands.len();
                islands.push(IslandReport::default());
            }
            let i = island_index[r];
            islands[i].coords.push(k);
        }
        self.island_of = (0..n).map(|k| island_index[find(&mut uf, k)]).collect();
        for (ci, row) in rows_of_coupling.iter().enumerate() {
            if let Some(&(k, _)) = row.coefs.first() {
                islands[self.island_of[k]].couplings.push(ci);
            }
        }
        for (ri, (roll, hold)) in rows_of_rack.iter().zip(&rows_of_hold).enumerate() {
            if let Some(&(k, _)) = roll.coefs.first().or(hold.coefs.first()) {
                islands[self.island_of[k]].racks.push(ri);
            }
        }
        for (si, row) in rows_of_screw.iter().enumerate() {
            if let Some(&(k, _)) = row.coefs.first() {
                islands[self.island_of[k]].screws.push(si);
            }
        }
        for (ci, row) in rows_of_cam.iter().enumerate() {
            if let Some(&(k, _)) = row.as_ref().and_then(|r| r.coefs.first()) {
                islands[self.island_of[k]].cams.push(ci);
            }
        }
        for (ci, rows) in rows_of_closure.iter().enumerate() {
            if let Some(&(k, _)) = rows.iter().find_map(|r| r.coefs.first()) {
                islands[self.island_of[k]].closures.push(ci);
            }
        }
        for (si, rows) in rows_of_swing.iter().enumerate() {
            if let Some(&(k, _)) = rows.iter().find_map(|r| r.coefs.first()) {
                islands[self.island_of[k]].swings.push(si);
            }
        }
        for (ri, rows) in rows_of_shift.iter().enumerate() {
            if let Some(&(k, _)) = rows.iter().find_map(|r| r.coefs.first()) {
                islands[self.island_of[k]].shifts.push(ri);
            }
        }
        for (si, rows) in rows_of_sliding.iter().enumerate() {
            if let Some(&(k, _)) = rows.iter().find_map(|r| r.coefs.first()) {
                islands[self.island_of[k]].sliding.push(si);
            }
        }
        for row in &rows_of_driver {
            islands[self.island_of[row.coefs[0].0]].driven = true;
        }
        for (si, row) in rows_of_stop.iter().enumerate() {
            if let Some(&(k, _)) = row.coefs.first() {
                islands[self.island_of[k]].stops.push(si);
            }
        }
        // Bodies each island moves: those with one of its coordinates on their root path.
        for b in 0..self.bodies.len() {
            let mut seen: Vec<usize> = Vec::new();
            let mut x = b;
            while let Some(p) = self.bodies[x].parent {
                for k in [self.bodies[x].coord, self.bodies[x].slide_coord].into_iter().flatten() {
                    let ii = island_index[find(&mut uf, k)];
                    if !seen.contains(&ii) {
                        seen.push(ii);
                        islands[ii].moved_bodies.push(b as crate::BodyId);
                    }
                }
                x = p as usize;
            }
        }
        for (li, l) in self.limits.iter().enumerate() {
            let ii = match l.on {
                crate::LimitOn::Coord(k) | crate::LimitOn::Coaxial(k, ..) | crate::LimitOn::Cone(k, _) => Some(self.island_of[k]),
                crate::LimitOn::Closure(ci) => islands.iter().position(|isl| isl.closures.contains(&ci)),
                crate::LimitOn::Rope(ri) => self.rope_coords(ri).first().map(|&k| self.island_of[k]),
                crate::LimitOn::Spring(si) => self.spring_jacobian(si, |_| true).first().map(|&(k, _)| self.island_of[k]),
                crate::LimitOn::Press(pi) => self.press_coords(pi).first().map(|&k| self.island_of[k]),
            };
            if let Some(ii) = ii {
                islands[ii].limits.push(li);
            }
        }
        // Freedom without drivers: rank of the gear and loop rows.
        let on_rack: Vec<bool> = (0..self.racks.len()).map(|ri| self.rack_contact(ri).2).collect();
        for isl in &mut islands {
            let cols = isl.coords.len();
            // A swing's rows count as gear rows: they prescribe the arm like a mesh would. So do
            // racks.
            let mut gear_rows: Vec<&Row> = isl.couplings.iter().map(|&ci| &rows_of_coupling[ci]).collect();
            gear_rows.extend(isl.swings.iter().flat_map(|&si| rows_of_swing[si].iter()));
            gear_rows.extend(isl.racks.iter().map(|&ri| &rows_of_rack[ri]));
            gear_rows.extend(isl.screws.iter().map(|&si| &rows_of_screw[si]));
            gear_rows.extend(isl.cams.iter().filter_map(|&ci| rows_of_cam[ci].as_ref()));
            gear_rows.extend(isl.shifts.iter().flat_map(|&ri| rows_of_shift[ri].iter()));
            gear_rows.extend(isl.sliding.iter().flat_map(|&si| rows_of_sliding[si].iter()));
            let geared = !isl.couplings.is_empty()
                || !isl.racks.is_empty()
                || !isl.screws.is_empty()
                || !isl.cams.is_empty()
                || !isl.shifts.is_empty()
                || !isl.sliding.is_empty();
            let ranks = timing::scope(Stage::Decompose);
            let rank_of = |rows: &[&Row]| if rows.is_empty() { 0 } else { Cod::new(&dense(rows, &isl.coords).0, |_| NOISE).rank };
            let mut rows = gear_rows.clone();
            rows.extend(isl.closures.iter().flat_map(|&ci| rows_of_closure[ci].iter()));
            let mut rank = rank_of(&rows);
            // Racks stay in mesh, unless that would leave nothing to move: such a rack lifts off.
            let holds: Vec<usize> = isl.racks.iter().copied().filter(|&ri| on_rack[ri]).collect();
            if !holds.is_empty() {
                rows.extend(holds.iter().map(|&ri| &rows_of_hold[ri]));
                let held = rank_of(&rows);
                let stays = held < cols || rank == cols;
                if stays {
                    rank = held;
                    gear_rows.extend(holds.iter().map(|&ri| &rows_of_hold[ri]));
                }
                for &ri in &isl.racks {
                    self.racks[ri].holds = stays;
                }
            }
            isl.free_dof = cols - rank;
            let gear_rank = rank_of(&gear_rows);
            drop(ranks);
            isl.state = if !geared && isl.closures.is_empty() {
                IslandState::Idle
            } else if geared && gear_rank == cols {
                IslandState::Locked
            } else if isl.free_dof == 0 && geared {
                // A gear train held by its linkage. (Bars alone with no freedom are a rigid truss.)
                IslandState::Bound
            } else {
                IslandState::Idle
            };
        }
        self.islands = islands;
        for i in 0..self.islands.len() {
            if self.islands[i].state == IslandState::Locked || self.islands[i].free_dof < self.islands[i].coords.len() {
                self.islands[i].conflict = find_conflict(self, i);
            }
        }
        self.solve_velocities();
    }

    /// Island `ii`'s exact velocity rows: gears, racks and screws, held worms and screws, driving
    /// rings, swing arms and drivers.
    fn exact_rows(&self, ii: usize) -> Vec<Row> {
        let _t = timing::scope(Stage::Assemble);
        let mut exact: Vec<Row> = self.coupling_rows(ii);
        exact.extend(self.rack_rows(ii, false));
        exact.extend(self.screw_rows(ii));
        exact.extend(self.worm_holds(ii).into_iter().map(|(_, r)| r));
        exact.extend(self.screw_holds(ii));
        for &ri in &self.islands[ii].shifts {
            exact.extend(self.shift_rows(ri));
        }
        for &si in &self.islands[ii].sliding {
            exact.extend(self.sliding_rows(si));
        }
        for &si in &self.islands[ii].swings {
            exact.extend(self.swing_rows(si, false));
        }
        exact.extend(self.driver_rows(ii, false));
        // Gears pressed into mesh turn together.
        exact.extend(self.press_rows(ii));
        // A resting group that wandered off stays where it is.
        exact.extend(self.stopped_rows(ii));
        // Taut strings roll their pulleys.
        let coords = &self.islands[ii].coords;
        for ri in 0..self.ropes.len() {
            exact.extend(self.roll_rows(ri).into_iter().filter(|r| r.coefs.iter().any(|(k, _)| coords.contains(k))));
        }
        exact
    }

    /// Solves `q̇` for every driven island from gears, loops and drivers.
    pub fn solve_velocities(&mut self) {
        self.solve_islands(None);
    }

    /// Solves `q̇` for every driven island, or with `only` for those islands alone: their speeds
    /// and reports change, nothing else does (free parts are not hung). The
    /// dynamics' sensitivity solves use that.
    pub(crate) fn solve_islands(&mut self, only: Option<&[usize]>) {
        let _t = timing::scope(if only.is_some() { Stage::Sensitivity } else { Stage::Velocity });
        if only.is_none() {
            self.qd_prev.clone_from(&self.qd);
        }
        match only {
            None => self.qd.fill(0.0),
            Some(o) => {
                for &ii in o {
                    for &k in &self.islands[ii].coords {
                        self.qd[k] = 0.0;
                    }
                }
            }
        }
        for ii in 0..self.islands.len() {
            if only.is_some_and(|o| !o.contains(&ii)) {
                continue;
            }
            // A spring off its rest length (or, as a real spring, any spring) moves an island
            // nothing drives.
            let soft = self.springs_for(ii, only.is_some());
            if !self.islands[ii].driven && soft.is_empty() {
                // Undriven islands hold still in kinematic mode.
                if !matches!(self.islands[ii].state, IslandState::Locked | IslandState::Bound) {
                    self.islands[ii].state = IslandState::Idle;
                }
                continue;
            }
            let _island = timing::island(self.islands[ii].coords.len());
            self.solve_island(ii, &soft);
        }
        if only.is_some() {
            return;
        }
        // A bounce is one knock.
        for s in &mut self.stops {
            s.bounce = 0.0;
        }
        self.hang_free_parts();
    }

    /// Solves island `ii`'s velocities (part of [`Mechanism::solve_islands`]; plan
    /// `sim-engine.md`, SE5). One pass ([`Mechanism::solve_once`]) finds the motion its gears,
    /// drivers and loops give and changes it as little as possible so that nothing one-sided is
    /// crossed. What can let go does so one at a time, and the island is solved again: a linear
    /// actuator at an end of its stroke, then, if the island would stop or jam, its slip
    /// clutches.
    fn solve_island(&mut self, ii: usize, soft: &Springs) {
        let clutches = self.island_clutches(ii);
        for &ci in &clutches {
            // A clutch that could not grip a moment ago slips on (while stepping).
            let tried = self.slip_tried.get(ci).copied().unwrap_or(f64::NEG_INFINITY);
            let lately = self.stepping && (0.0..REGRIP).contains(&(self.t - tried));
            self.set_slipping(ci, lately || self.hold_slip.get(ci).copied().unwrap_or(false));
        }
        let mut screws = self.islands[ii].screws.len();
        loop {
            let gripping = clutches.iter().any(|&ci| !self.is_slipping(ci));
            match self.solve_once(ii, soft, screws > 0, gripping) {
                Solved::Done => break,
                Solved::Screw => screws -= 1,
                Solved::Stuck => {
                    if self.slip_tried.len() < self.couplings.len() {
                        self.slip_tried.resize(self.couplings.len(), f64::NEG_INFINITY);
                    }
                    for &ci in &clutches {
                        self.set_slipping(ci, true);
                        if self.stepping {
                            self.slip_tried[ci] = self.t;
                        }
                    }
                    screws = self.islands[ii].screws.len();
                }
            }
        }
    }

    /// One pass of [`Mechanism::solve_island`]. With `screws`, a linear actuator driven past an
    /// end of its stroke starts slipping (its input turns on), and one driven back in engages
    /// again: [`Solved::Screw`]. With `may_slip`, an island that would jam or stop is left as it
    /// is: [`Solved::Stuck`].
    fn solve_once(&mut self, ii: usize, soft: &Springs, screws: bool, may_slip: bool) -> Solved {
        let coords = self.islands[ii].coords.clone();
        // Gears, swing arms and drivers are exact; loop rows are fitted within what they leave.
        let mut exact = self.exact_rows(ii);
        let mut rows: Vec<Row> = Vec::new();
        for &ci in &self.islands[ii].closures {
            rows.extend(self.closure_rows(ci, false).0);
        }
        let (x, residual, exact_residual, mut free) = self.solve_least_motion(ii, &exact, &rows, soft, &coords);
        if screws && let Some(xv) = &x {
            let rate =
                |row: &Row| row.coefs.iter().map(|&(k, c)| c * coords.iter().position(|&q| q == k).map_or(0.0, |j| xv[j])).sum::<f64>();
            if self.update_screw_slip(ii, &rate) {
                return Solved::Screw;
            }
        }
        self.islands[ii].velocity_residual = residual;
        self.islands[ii].at_limit.clear();
        self.islands[ii].at_stop.clear();
        // Gear rows are exact. Loop rows inherit the model's coordinate noise (~1e-3 LDU), so
        // linkages get a looser velocity test and the position projection decides binding.
        let linkage = !self.islands[ii].closures.is_empty();
        let tolerance = if linkage { LINKAGE_VELOCITY_TOLERANCE } else { EXACT_TOLERANCE };
        // Forcing drives on past a binding linkage, never past gears that contradict. So does
        // play in the loop's joints: the speeds are fitted as closely as they can be, and whether
        // the loop binds is decided where it is closed, by how far open it stays.
        // (Not while a slip clutch still grips: it slips before anything is strained.)
        let slack = linkage && (self.force || (!may_slip && self.islands[ii].closures.iter().all(|&ci| self.closures[ci].play > 0.0)));
        let ok = |residual: f64, exact_residual: f64| (residual <= tolerance || slack) && exact_residual <= EXACT_TOLERANCE;
        let Some(mut x) = x.filter(|_| ok(residual, exact_residual)) else {
            if may_slip {
                return Solved::Stuck;
            }
            // Gears and drivers that contradict each other jam, whatever the loops do.
            self.islands[ii].state = if exact_residual <= EXACT_TOLERANCE && linkage { IslandState::Bound } else { IslandState::Jammed };
            return Solved::Done;
        };
        // The one-sided rows: each may hold the motion back, none pulls it on.
        let stops = self.islands[ii].stops.clone();
        let mut pulls: Vec<(Side, Row)> = Vec::new();
        for &li in &self.islands[ii].limits {
            let l = self.limits[li];
            match l.on {
                // Taut strings (a hair short of their length counts): they pull, never push.
                crate::LimitOn::Rope(ri) => {
                    if self.rope_value(ri) >= -crate::rope::TAUT {
                        pulls.push((Side::Rope(li), Row { rhs: 0.0, ..self.rope_row(ri) }));
                    }
                }
                // A value at a bound may not move further out.
                _ => {
                    let (value, row) = self.limit_row(li);
                    if value <= l.lo + AT_BOUND {
                        pulls.push((Side::Limit(li), Row { coefs: row.coefs.iter().map(|&(k, c)| (k, -c)).collect(), rhs: 0.0 }));
                    }
                    if value >= l.hi - AT_BOUND {
                        pulls.push((Side::Limit(li), row));
                    }
                }
            }
        }
        // Cams whose followers rest on them: the follower may not move into the cam.
        for (c, (row, side)) in self.resting_cams(ii).into_iter().enumerate() {
            pulls.push((Side::Cam(c), Row { coefs: row.coefs.iter().map(|&(k, c)| (k, -side * c)).collect(), rhs: -side * row.rhs }));
        }
        // Where nothing has mass, the motion closest to the one found is the least motion with
        // the rows that hold kept as equalities: those the loop finds pushing are held, and the
        // island solved again (a few rounds: holding one can bring the motion up against
        // another). With masses, the loop's own answer is the closest in the mass metric.
        let massless = self.spring_physics.is_none();
        let mut pinned: Vec<Side> = Vec::new();
        let mut round = 0;
        let (xc, held, into) = loop {
            // Joints their friction holds still stay still while a string stops what carries them, and
            // so do the bushes and axles a band is hooked round while a contact stops what carries
            // them (they would spin on). Joints the string or contact pushes on itself move with it.
            // What a band is hooked round: the band's grip holds it in its hole.
            let ropes = || pulls.iter().filter(|(s, _)| matches!(s, Side::Rope(_)));
            let roped = ropes().next().is_some();
            let pulled: Vec<usize> = ropes()
                .flat_map(|(_, r)| r.coefs.iter().map(|&(k, _)| k))
                .chain(stops.iter().flat_map(|&si| self.stop_row(si).coefs.into_iter().map(|(k, _)| k)))
                .collect();
            let banded: Vec<usize> = self
                .springs
                .iter()
                .filter(|sp| sp.slack)
                .flat_map(|sp| sp.points().filter_map(|(b, _)| self.bodies[b as usize].axis.and(self.bodies[b as usize].coord)))
                .collect();
            let gripped: Vec<Row> = match &self.spring_physics {
                Some(p) if roped || !stops.is_empty() => coords
                    .iter()
                    .enumerate()
                    .filter(|&(j, &k)| {
                        (roped || banded.contains(&k))
                            && !pulled.contains(&k)
                            && p.coulomb.get(k).is_some_and(|&c| c > 0.0)
                            && x[j].abs() < STICK_SPEED
                    })
                    .map(|(j, &k)| Row { coefs: vec![(k, 1.0)], rhs: x[j] })
                    .collect(),
                _ => Vec::new(),
            };
            // First with what a band is hooked round kept still, even where a contact pushes on it
            // (an axle's end pressed off its centre: the band's grip holds it); if the contacts can't
            // be met so, they move it as before.
            let gripped_all: Vec<Row> = match &self.spring_physics {
                Some(p) if !stops.is_empty() => coords
                    .iter()
                    .enumerate()
                    .filter(|&(j, &k)| {
                        banded.contains(&k) && pulled.contains(&k) && p.coulomb.get(k).is_some_and(|&c| c > 0.0) && x[j].abs() < STICK_SPEED
                    })
                    .map(|(j, &k)| Row { coefs: vec![(k, 1.0)], rhs: x[j] })
                    .collect(),
                _ => Vec::new(),
            };
            let fast = (!gripped_all.is_empty())
                .then(|| {
                    let fixed: Vec<&Row> = exact.iter().chain(&rows).chain(&gripped).chain(&gripped_all).collect();
                    self.one_sided(ii, &fixed, None, &coords, &x, &stops, &pulls, tolerance)
                })
                .filter(|(_, _, into)| into.is_empty());
            let found = fast.unwrap_or_else(|| {
                let fixed: Vec<&Row> = exact.iter().chain(&rows).chain(&gripped).collect();
                // (Without rows gripped, the freedom is the one the solve above found.)
                let known = gripped.is_empty().then_some(&free);
                self.one_sided(ii, &fixed, known, &coords, &x, &stops, &pulls, tolerance)
            });
            let new: Vec<Side> =
                found.1.iter().copied().filter(|s| matches!(s, Side::Limit(_) | Side::Cam(_)) && !pinned.contains(s)).collect();
            if !massless || round == 3 || !found.2.is_empty() || new.is_empty() {
                break found;
            }
            round += 1;
            for (side, row) in pulls.iter().filter(|(s, _)| new.contains(s)) {
                match side {
                    Side::Cam(_) => exact.push(row.clone()),
                    _ => rows.push(row.clone()),
                }
            }
            pinned.extend(new);
            let (again, residual, exact_residual, again_free) = self.solve_least_motion(ii, &exact, &rows, soft, &coords);
            self.islands[ii].velocity_residual = residual;
            free = again_free;
            let Some(again) = again.filter(|_| ok(residual, exact_residual)) else {
                // What holds leaves the drive no way on.
                if may_slip {
                    return Solved::Stuck;
                }
                let at_limit: Vec<usize> = pinned.iter().filter_map(|s| s.limit()).collect();
                self.islands[ii].state = if at_limit.is_empty() { IslandState::Jammed } else { IslandState::AtLimit };
                self.islands[ii].at_limit = at_limit;
                return Solved::Done;
            };
            x = again;
        };
        let held_limits = || held.iter().chain(&pinned).filter_map(|s| s.limit());
        let held_stops: Vec<usize> = held.iter().filter_map(|s| s.stop()).collect();
        if !into.is_empty() {
            // Something one-sided is still crossed (a drive pushing a part into the frame, a
            // value past its limit, a winch stretching its string): a slip clutch slips first,
            // or the island stops there.
            if may_slip {
                return Solved::Stuck;
            }
            // Only stops with a gap still to close are crossed (plan `sim-engine.md`, SE8: the
            // parts are not touching yet): the island goes on this step just as far as closes
            // the nearest gap, at that share of its speed, and stops there in the next.
            let rate = |si: usize, x: &DVector<f64>| {
                self.stop_row(si).coefs.iter().map(|&(k, c)| c * coords.iter().position(|&q| q == k).map_or(0.0, |j| x[j])).sum::<f64>()
            };
            if into.iter().all(|s| s.stop().is_some_and(|si| self.stops[si].gap > 0.0)) {
                let share = into.iter().filter_map(|s| s.stop()).map(|si| self.stop_target(si) / rate(si, &x)).fold(1.0_f64, f64::min);
                let slowed = &x * share;
                let fits = share > 0.0 && stops.iter().all(|&si| rate(si, &slowed) <= self.stop_target(si) + CONTACT_TOLERANCE);
                if fits {
                    for (j, &k) in coords.iter().enumerate() {
                        self.qd[k] = slowed[j];
                    }
                    self.islands[ii].state = IslandState::Moving;
                    return Solved::Done;
                }
            }
            let mut at_limit: Vec<usize> = into.iter().filter_map(|s| s.limit()).chain(held_limits()).collect();
            at_limit.sort_unstable();
            at_limit.dedup();
            let mut at_stop: Vec<usize> = into.iter().filter_map(|s| s.stop()).collect();
            if at_stop.is_empty() {
                at_stop = held_stops;
            }
            // Only a cam in the way of what it lifts: the cam and its drive contradict.
            self.islands[ii].state = if at_limit.is_empty() && at_stop.is_empty() { IslandState::Jammed } else { IslandState::AtLimit };
            self.islands[ii].at_limit = at_limit;
            self.islands[ii].at_stop = at_stop;
            return Solved::Done;
        }
        x = xc;
        // A pair wedged where its shapes meet (`wedged`): held, unless this motion parts it.
        let rate = |si: usize| {
            self.stop_row(si).coefs.iter().map(|&(k, c)| c * coords.iter().position(|&q| q == k).map_or(0.0, |j| x[j])).sum::<f64>()
        };
        let wedged: Vec<usize> =
            self.islands[ii].stops.iter().copied().filter(|&si| self.wedged.contains(&self.stops[si].items())).collect();
        let stuck: Vec<usize> = wedged.iter().copied().filter(|&si| rate(si) > -CONTACT_TOLERANCE).collect();
        if !wedged.is_empty() {
            // Only what moves the wedged parts against each other is held: what carries them both
            // (a cart's travel under a bucket and its handle) goes on. Where that takes in a drive
            // or what the island rests on, the island stops there.
            let held_coords: Vec<usize> = {
                let mut ks: Vec<usize> = stuck.iter().flat_map(|&si| self.pair_coords(self.stops[si].a, self.stops[si].b)).collect();
                ks.sort_unstable();
                ks.dedup();
                ks
            };
            let driven: Vec<usize> = self.driver_rows(ii, false).iter().flat_map(|r| r.coefs.iter().map(|&(k, _)| k)).collect();
            let alone = !held_coords.is_empty()
                && held_coords.iter().all(|k| coords.contains(k) && !driven.contains(k) && !self.floor_root(*k))
                && coords.iter().any(|k| !held_coords.contains(k));
            if !stuck.is_empty() && !alone {
                self.islands[ii].at_limit = held_limits().collect();
                self.islands[ii].at_stop = wedged;
                self.islands[ii].state = IslandState::AtLimit;
                return Solved::Done;
            }
            for (j, k) in coords.iter().enumerate() {
                if held_coords.contains(k) && !stuck.is_empty() {
                    x[j] = 0.0;
                }
            }
            let parted: Vec<(u32, u32)> = wedged.iter().filter(|si| !stuck.contains(si)).map(|&si| self.stops[si].items()).collect();
            self.wedged.retain(|p| !parted.contains(p));
        }
        for (j, &k) in coords.iter().enumerate() {
            self.qd[k] = x[j];
        }
        // An island only its springs move, settled: at rest.
        let settled = !self.islands[ii].driven && x.amax() < SPRING_SETTLED;
        self.islands[ii].state = if settled { IslandState::Idle } else { IslandState::Moving };
        self.islands[ii].at_stop = held_stops;
        Solved::Done
    }

    /// The island's velocities `x` changed as little as its masses allow (within what the `fixed`
    /// rows leave free) so that nothing one-sided is crossed: no contact of `stops` moves its
    /// parts into each other faster than its target ([`Mechanism::stop_target`]), and no row of
    /// `pulls` (a limit at its bound, a taut string, a cam under its follower) goes faster than
    /// its `rhs`. With real physics, each touching point also rubs with friction up to
    /// [`crate::contact::RUB`] of what it carries. `free`: the freedom the `fixed` rows leave,
    /// where the caller has it already. Solved by projected Gauss–Seidel on the rows'
    /// pushes, so points of one face that ask slightly different things share the load, and a
    /// row the motion leaves carries nothing. Returns the new velocities, the rows that push,
    /// and those still crossed (nothing free can give: a drive pushing into the frame), contacts
    /// and strings by more than [`CONTACT_TOLERANCE`], the others by more than `tolerance`.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn one_sided(
        &self,
        ii: usize,
        fixed: &[&Row],
        free: Option<&DMatrix<f64>>,
        coords: &[usize],
        x: &DVector<f64>,
        stops: &[usize],
        pulls: &[(Side, Row)],
        tolerance: f64,
    ) -> (DVector<f64>, Vec<Side>, Vec<Side>) {
        let mut floor = self.floor_contacts(ii);
        floor.extend(self.rest_contacts(ii));
        let on_floor = !floor.is_empty();
        if stops.is_empty() && pulls.is_empty() && floor.is_empty() {
            return (x.clone(), Vec::new(), Vec::new());
        }
        let _t = timing::scope(Stage::Contacts);
        let n = coords.len();
        // One row per contact into its normal, and two across it where friction grips (parts
        // nearly at rest against each other; parts already sliding slide on).
        let friction = self.spring_physics.as_ref().is_some_and(|p| p.gravity != DVec3::ZERO);
        let rate_of = |r: &Row| r.coefs.iter().map(|&(k, c)| c * coords.iter().position(|&q| q == k).map_or(0.0, |j| x[j])).sum::<f64>();
        let mut normal: Vec<(Side, Row)> = Vec::new();
        let mut sides: Vec<[Row; 2]> = Vec::new();
        let mut across: Vec<(usize, Row)> = Vec::new();
        // How much of its normal's push each row across may carry.
        let mut grip: Vec<f64> = Vec::new();
        for &si in stops {
            let nrm = self.stop_frame(si).1;
            let t1 = nrm.any_orthonormal_vector();
            let t2 = nrm.cross(t1);
            let side = [self.stop_row_along(si, t1), self.stop_row_along(si, t2)];
            normal.push((Side::Stop(si), Row { rhs: self.stop_target(si), ..self.stop_row(si) }));
            // (A stop with a gap still to close is not yet rubbing.)
            let rubs = friction && self.stops[si].bounce == 0.0 && self.stops[si].push == 0.0 && self.stops[si].gap == 0.0;
            if rubs && rate_of(&side[0]).hypot(rate_of(&side[1])) < GRIP_SPEED {
                for r in &side {
                    across.push((normal.len() - 1, Row { rhs: 0.0, ..r.clone() }));
                    grip.push(crate::contact::RUB);
                }
            }
            sides.push(side);
        }
        // Wheels on a floor (plan `sim-engine.md`, SE9): each rim point may not go under it, and
        // grips it along and across its rolling, sliding or not (a spinning wheel still pushes).
        let floor_coords: Vec<usize> =
            floor.iter().flat_map(|f| f.normal.coefs.iter().chain(f.across.iter().flat_map(|r| &r.coefs)).map(|&(k, _)| k)).collect();
        for (fi, f) in floor.into_iter().enumerate() {
            normal.push((Side::Floor(fi), f.normal));
            // (A path's guide rows carry no grip.)
            if friction && f.grip > 0.0 {
                for r in &f.across {
                    across.push((normal.len() - 1, r.clone()));
                    grip.push(f.grip);
                }
            }
            sides.push(f.across);
        }
        // The rest hold one way only, without rubbing.
        for (side, row) in pulls {
            normal.push((*side, row.clone()));
            sides.push([Row { coefs: Vec::new(), rhs: 0.0 }, Row { coefs: Vec::new(), rhs: 0.0 }]);
        }
        let tol: Vec<f64> = normal
            .iter()
            .map(|(s, _)| if matches!(s, Side::Stop(_) | Side::Rope(_) | Side::Floor(_)) { CONTACT_TOLERANCE } else { tolerance })
            .collect();
        let limits: Vec<&Row> = normal.iter().map(|(_, r)| r).chain(across.iter().map(|(_, r)| r)).collect();
        let (c, t) = dense(&limits, coords);
        // Nothing is crossed: nothing pushes.
        let b = &t - &c * x;
        if (0..normal.len()).all(|i| b[i] >= 0.0) {
            return (x.clone(), Vec::new(), Vec::new());
        }
        let into = |x: &DVector<f64>| -> Vec<Side> {
            let rate = &c * x;
            // (A rim still going under the floor stops nothing: it is pushed back up.)
            (0..normal.len()).filter(|&i| rate[i] - t[i] > tol[i] && !matches!(normal[i].0, Side::Floor(_))).map(|i| normal[i].0).collect()
        };
        let null = match free {
            Some(free) => free.clone(),
            None if fixed.is_empty() => DMatrix::identity(n, n),
            None => null_space(&dense(fixed, coords).0, NOISE),
        };
        if null.ncols() == 0 {
            return (x.clone(), Vec::new(), into(x));
        }
        let mut metric = self.coord_metric(ii, coords);
        // On a floor (or what a group rests on) the push carries the model's weight step after
        // step, so it must meet the same inertia as the weight solve did: that one takes the
        // springs implicitly (`spring_motion`: M + dt·(c + dt·k)·SᵀS), and a shock's dt²·k is as
        // much as the mass it carries. Pushed back through M alone, a sprung car came to rest
        // with its springs holding nearly twice its weight.
        if on_floor && let Springs::Physical(rows, rates, _) = self.springs_for(ii, false) {
            let l2 = crate::dynamics::LDU_M * crate::dynamics::LDU_M;
            let s = dense(&rows.iter().collect::<Vec<_>>(), coords).0;
            let gain = DMatrix::from_diagonal(&DVector::from_iterator(rates.len(), rates.iter().map(|&(k, c, _)| c + self.spring_dt * k)));
            metric += s.transpose() * gain * &s * (l2 * self.spring_dt);
        }
        // Against contacts, a pin stays with the part it sits in (its rubbing holds it, as in the
        // weight solve): a push that stops that part would else leave the pin, which weighs next
        // to nothing, turning on at the speed the part lost, step after step. Pins: a coordinate
        // no limit, string or cam here asks anything of (a string's pulley is as light), that
        // turns a body whose parts all turn on it, or moves next to no mass (a pin through two
        // parts that are one body, an axle with nothing on it).
        // (So against a floor or what a group rests on: a sprung arm's pivot pin would spin on while
        // the model stands.)
        if !stops.is_empty() || on_floor {
            let most = metric.diagonal().amax();
            // (What the rows name, gathered once: each coordinate asks of them all.)
            let pins = self.pins_among(coords);
            let names = |rows: &mut dyn Iterator<Item = &Row>, strong: bool| {
                let mut named = vec![false; n];
                for &(q, c) in rows.flat_map(|r| &r.coefs) {
                    if let Some(j) = coords.iter().position(|&k| k == q)
                        && (!strong || c.abs() > PIN_NAMED)
                    {
                        named[j] = true;
                    }
                }
                named
            };
            let in_pulls = names(&mut pulls.iter().map(|(_, r)| r), false);
            let in_fixed = names(&mut fixed.iter().copied(), false);
            let moves_fixed = names(&mut fixed.iter().copied(), true);
            for (j, &k) in coords.iter().enumerate() {
                let body = &self.bodies[self.coord_body[k] as usize];
                let turns = body.axis.is_some() && body.coord == Some(k);
                // (A wheel on the floor rolls by its grip, however light it is.)
                let asked = in_pulls[j] || in_fixed[j] || floor_coords.contains(&k);
                // On a floor every pin of a suspension is in a loop (the shock closes one) or under
                // a wheel, so being named in those rows says nothing. A pin under its children is
                // held whatever names it (they turn in its place); a light one unless a limit,
                // string, cam or wheel does, or a fixed row really moves with it (a pin a shock's
                // end sits on is in the loop's rows with nothing to its name).
                let asked_on_floor = || in_pulls[j] || (!pins[j] && (floor_coords.contains(&k) || moves_fixed[j]));
                let asked = if on_floor { asked_on_floor() } else { asked };
                // (Nor is a part its weight swings, however light: a 2L beam hanging off a cart.)
                let asked = asked || (turns && self.swung_by_weight(k));
                if !asked && (pins[j] || (turns && metric[(j, j)] < most * SPECTATOR)) {
                    metric[(j, j)] += most;
                }
            }
        }
        let h = null.transpose() * &metric * &null;
        let h_inv = easiest(&h, &DMatrix::identity(h.nrows(), h.ncols()));
        let a = &c * &null;
        let k = &a * &h_inv * a.transpose();
        // A contact whose push can only move its parts within the friction angle of its plane
        // (a pawl's tooth pushing almost through the pawl's pin) is locked by rubbing: its push
        // makes no way, and what drives into it stops there.
        let lock_sin = crate::contact::RUB / (1.0 + crate::contact::RUB * crate::contact::RUB).sqrt();
        // Against a drive, rubbing slides (the drive wins); only weight is held by it.
        let driven = self.islands[ii].driven;
        let locked: Vec<bool> = (0..normal.len())
            .map(|i| {
                let Side::Stop(si) = normal[i].0 else { return false };
                if !friction || driven {
                    return false;
                }
                let (s1, s2) = (dense(&[&sides[i][0]], coords).0, dense(&[&sides[i][1]], coords).0);
                let (b1, b2) = (&s1 * &null, &s2 * &null);
                let ai = a.row(i);
                let resp = &h_inv * ai.transpose();
                let (kn, k1, k2) = (k[(i, i)], (&b1 * &resp)[(0, 0)], (&b2 * &resp)[(0, 0)]);
                self.stops[si].bounce == 0.0 && self.stops[si].gap == 0.0 && kn < lock_sin * (kn * kn + k1 * k1 + k2 * k2).sqrt()
            })
            .collect();
        let m = limits.len();
        let mut lambda = DVector::<f64>::zeros(m);
        let scale = k.diagonal().amax().max(1e-300);
        // What each row's push would move with nothing fixed: a row the fixed rows leave no
        // real freedom (a limit the gears drive into) answers with rounding only, and is left
        // crossed rather than pushed on.
        let alone: Vec<f64> = (0..m).map(|i| (0..n).map(|j| c[(i, j)] * c[(i, j)] / metric[(j, j)].max(1e-300)).sum::<f64>()).collect();
        for _ in 0..CONTACT_SWEEPS {
            let mut change = 0.0_f64;
            for i in 0..m {
                let kii = k[(i, i)];
                let row_of = if i < normal.len() { i } else { across[i - normal.len()].0 };
                if kii <= 1e-9 * scale.max(alone[i]) || locked[row_of] {
                    continue;
                }
                // (`k` is symmetric: its column is its row, without a copy.)
                let r = b[i] + k.column(i).dot(&lambda);
                let old = lambda[i];
                lambda[i] = if i < normal.len() {
                    (old - r / kii).max(0.0)
                } else {
                    let limit = grip[i - normal.len()] * lambda[across[i - normal.len()].0];
                    (old - r / kii).clamp(-limit, limit)
                };
                change = change.max(((lambda[i] - old) * kii).abs() / tol[row_of]);
            }
            if change < 1e-3 {
                break;
            }
        }
        let z = -(&h_inv * a.transpose() * &lambda);
        let xn = x + &null * z;
        let held = (0..normal.len())
            .filter(|&i| lambda[i] > 0.0 && !matches!(normal[i].0, Side::Rope(_) | Side::Floor(_)))
            .map(|i| normal[i].0)
            .collect();
        let left = into(&xn);
        (xn, held, left)
    }

    /// How hard each motion of island `ii`'s coordinates is to make: its bodies' masses and
    /// inertias as seen through those coordinates (real physics), with a floor so that every
    /// coordinate counts; without masses, each coordinate alike.
    fn coord_metric(&self, ii: usize, coords: &[usize]) -> DMatrix<f64> {
        let n = coords.len();
        let Some(p) = &self.spring_physics else { return DMatrix::identity(n, n) };
        let col = |k: usize| coords.iter().position(|&c| c == k);
        let mut mass = DMatrix::<f64>::zeros(n, n);
        for &b in &self.islands[ii].moved_bodies {
            let Some(bm) = p.masses.get(b as usize).filter(|m| m.mass_kg > 0.0 || m.inertia != glam::DMat3::ZERO) else { continue };
            self.add_body_mass(b, bm, &col, &mut mass);
        }
        let floor = mass.diagonal().amax();
        if floor <= 0.0 {
            return DMatrix::identity(n, n);
        }
        mass + DMatrix::identity(n, n) * (floor * 1e-6)
    }

    /// Adds body `b`'s mass and inertia `bm` to `mass`, the mass matrix over the coordinates `col`
    /// places. Only the coordinates that move the body take part (a few, of an island's many).
    /// Returns how its centre of mass moves per unit of each (m, per column).
    fn add_body_mass(
        &self,
        b: BodyId,
        bm: &crate::dynamics::BodyMass,
        col: &dyn Fn(usize) -> Option<usize>,
        mass: &mut DMatrix<f64>,
    ) -> Vec<(usize, DVec3)> {
        use crate::dynamics::LDU_M;
        let gather = |pairs: Vec<(usize, DVec3)>, scale: f64| {
            let mut out: Vec<(usize, DVec3)> = Vec::new();
            for (k, v) in pairs {
                if let Some(j) = col(k) {
                    match out.iter_mut().find(|(c, _)| *c == j) {
                        Some((_, x)) => *x += v * scale,
                        None => out.push((j, v * scale)),
                    }
                }
            }
            out
        };
        let com = self.poses[b as usize].transform_point3(bm.com);
        let jv = gather(self.point_jacobian(b, com), LDU_M);
        let jw = gather(self.path_axes(b, None), 1.0);
        let rot = self.poses[b as usize].matrix3;
        let i_w = rot * bm.inertia * rot.transpose();
        for &(r, vr) in &jv {
            for &(c, vc) in &jv {
                mass[(r, c)] += vr.dot(vc) * bm.mass_kg;
            }
        }
        for &(r, wr) in &jw {
            for &(c, wc) in &jw {
                mass[(r, c)] += wr.dot(i_w * wc);
            }
        }
        jv
    }

    /// Island `ii`'s slip clutches (couplings).
    fn island_clutches(&self, ii: usize) -> Vec<usize> {
        self.islands[ii].couplings.iter().copied().filter(|&ci| self.couplings[ci].clutch).collect()
    }

    fn set_slipping(&mut self, ci: usize, on: bool) {
        if self.slipping.len() < self.couplings.len() {
            self.slipping.resize(self.couplings.len(), false);
        }
        self.slipping[ci] = on;
    }

    /// Whether coupling `ci` is a slip clutch slipping now.
    pub fn is_slipping(&self, ci: usize) -> bool {
        self.slipping.get(ci).copied().unwrap_or(false)
    }

    /// Free joints with no constraint at all (a step hanging from a crank pin on one joint, a
    /// pin free to spin) form islands of their own that nothing drives. If an ancestor moves, such
    /// a part would turn with it; instead its free coordinates are chosen so its bodies turn least
    /// in the world (weighted by part count, like inertia), as gravity and inertia would keep a
    /// hanging part level.
    fn hang_free_parts(&mut self) {
        let _t = timing::scope(Stage::Hang);
        for ii in 0..self.islands.len() {
            if !self.hangs_free(ii) {
                continue;
            }
            let isl = &self.islands[ii];
            // Only if something above it moves: walk up from its joints.
            let ancestor_moves = isl.coords.iter().any(|&k| {
                let mut b = self.bodies[self.coord_body[k] as usize].parent;
                while let Some(x) = b {
                    let body = &self.bodies[x as usize];
                    if [body.coord, body.slide_coord].into_iter().flatten().any(|c| self.qd[c] != 0.0) {
                        return true;
                    }
                    b = body.parent;
                }
                false
            });
            if !ancestor_moves {
                continue;
            }
            if let [k] = isl.coords[..] {
                if let Some(x) = self.hang_one(ii, k) {
                    self.qd[k] = x;
                    self.islands[ii].state = IslandState::Moving;
                }
                continue;
            }
            let coords = isl.coords.clone();
            let col = |k: usize| coords.iter().position(|&c| c == k);
            // World motion of each moved body: the part other islands give it, plus the free part.
            let motion = self.motion_rows(&isl.moved_bodies.clone(), coords.len(), &|k| col(k));
            if motion.rot_known.iter().chain(motion.trans_known.iter()).all(|&v| v == 0.0) {
                continue;
            }
            let n = coords.len();
            let x = Self::least_motion(&motion, &DVector::zeros(n), &DMatrix::identity(n, n));
            for (j, &k) in coords.iter().enumerate() {
                self.qd[k] = x[j];
            }
            self.islands[ii].state = IslandState::Moving;
        }
    }

    /// [`Mechanism::hang_free_parts`] for an island of the one coordinate `k` (most are: a pin
    /// free to spin, a part hanging on one joint), without the matrices: the speed that turns its
    /// bodies least in the world, `None` if nothing above it moves them. It is what
    /// [`Mechanism::least_motion`] gives for one unknown: `-(r·known) / r·r` over the bodies'
    /// turning rows `r`, or no speed when `k` hardly turns them (a slide, or `|r|` within
    /// [`NOISE`]): translation then has nothing of the island's own to cancel.
    fn hang_one(&self, ii: usize, k: usize) -> Option<f64> {
        let (mut rr, mut rk, mut any) = (0.0, 0.0, false);
        for &b in &self.islands[ii].moved_bodies {
            let weight = (self.bodies[b as usize].parts.len() as f64).sqrt();
            let (mut own, mut known) = (DVec3::ZERO, DVec3::ZERO);
            for (c, u) in self.path_axes(b, None) {
                if c == k {
                    own += u * weight;
                } else {
                    known += u * weight * self.qd[c];
                }
            }
            rr += own.length_squared();
            rk += own.dot(known);
            any |= known != DVec3::ZERO;
        }
        // Nothing turns them: they may still be carried along (then the joint counts as moving,
        // at no speed of its own, as the general solve has it).
        if !any {
            let carried = self.islands[ii].moved_bodies.iter().any(|&b| {
                let c = self.poses[b as usize].transform_point3(self.bodies[b as usize].center);
                self.point_jacobian(b, c).into_iter().any(|(c, v)| c != k && v * self.qd[c] != DVec3::ZERO)
            });
            return carried.then_some(0.0);
        }
        Some(if rr.sqrt() > NOISE { -rk / rr } else { 0.0 })
    }

    /// Whether island `ii` is a free joint with no constraint at all, whose speeds
    /// [`Mechanism::hang_free_parts`] chooses once the driven islands are solved.
    fn hangs_free(&self, ii: usize) -> bool {
        let isl = &self.islands[ii];
        !isl.driven
            && isl.couplings.is_empty()
            && isl.racks.is_empty()
            && isl.closures.is_empty()
            && isl.swings.is_empty()
            && isl.shifts.is_empty()
            && isl.sliding.is_empty()
            && isl.stops.is_empty()
            && !isl.coords.is_empty()
            && !self.has_weight(ii)
    }

    /// How far swing gear `si`'s pinned arm is from its angle, as LDU at the closure span.
    fn swing_error(&self, si: usize) -> f64 {
        match self.swings[si].state {
            crate::SwingState::Swinging(_) => 0.0,
            _ => (self.swings[si].hold - self.swing_angle(si)).abs() * AXIS_SPAN,
        }
    }

    /// Newton projection after a step: pulls every moving linkage loop exactly closed again while
    /// keeping drivers and gear ratios, and puts swing arms that reached their angle on it. An
    /// island that cannot close is put back (binding).
    pub(crate) fn close_loops(&mut self, before: &[f64]) {
        let _t = timing::scope(Stage::Loops);
        let active: Vec<usize> = (0..self.islands.len())
            .filter(|&ii| {
                let isl = &self.islands[ii];
                isl.state == IslandState::Moving
                    && (!isl.closures.is_empty()
                        || isl.swings.iter().any(|&si| self.swing_error(si) >= CLOSED)
                        || self.rack_rows(ii, true).iter().any(|r| r.rhs.abs() >= CLOSED)
                        || self.cam_rows(ii, true).iter().any(|r| r.rhs.abs() >= CLOSED))
            })
            .collect();
        if active.is_empty() {
            return;
        }
        let mut worst = vec![f64::INFINITY; self.islands.len()];
        // Each island's coordinates before its last move, and the islands that are done moving.
        let mut last: Vec<Option<Vec<f64>>> = vec![None; self.islands.len()];
        let mut settled = vec![false; self.islands.len()];
        for _ in 0..10 {
            let mut done = true;
            for &ii in &active {
                if settled[ii] {
                    continue;
                }
                let coords = self.islands[ii].coords.clone();
                let mut rows: Vec<Row> = Vec::new();
                let mut w: f64 = 0.0;
                for &ci in &self.islands[ii].closures {
                    let (r, e) = self.closure_rows(ci, true);
                    rows.extend(r);
                    w = w.max(e);
                }
                let mut exact: Vec<Row> = self.coupling_rows(ii);
                // Racks back in mesh with their gears.
                for row in self.rack_rows(ii, true) {
                    w = w.max(row.rhs.abs());
                    exact.push(row);
                }
                exact.extend(self.screw_rows(ii));
                exact.extend(self.screw_holds(ii));
                exact.extend(self.worm_holds(ii).into_iter().map(|(_, r)| r));
                for &si in &self.islands[ii].swings {
                    exact.extend(self.swing_rows(si, true));
                    w = w.max(self.swing_error(si));
                }
                // Followers back onto their cams.
                for row in self.cam_rows(ii, true) {
                    w = w.max(row.rhs.abs());
                    exact.push(row);
                }
                for &ri in &self.islands[ii].shifts {
                    exact.extend(self.shift_rows(ri));
                }
                for &si in &self.islands[ii].sliding {
                    exact.extend(self.sliding_rows(si));
                }
                // Limits: values past a bound are pulled back, values at a bound are held.
                for &li in &self.islands[ii].limits.clone() {
                    let (value, mut row) = self.limit_row(li);
                    let l = self.limits[li];
                    let target = value.clamp(l.lo, l.hi);
                    if (value - target).abs() > CLOSED || value <= l.lo + AT_BOUND || value >= l.hi - AT_BOUND {
                        w = w.max((value - target).abs());
                        row.rhs = target - value;
                        rows.push(row);
                    }
                }
                // Closed, or no longer closing: with gears held exactly, model noise can leave a
                // loop open by ~1e-5 LDU for good, and a binding one stops closing too (the test
                // below tells them apart). Newton converges far faster than halving otherwise.
                // A loop open by more than noise that still closes a little each round (one that
                // does not fit, settling into its joints' play) goes on to where it is closest.
                let stalled = w > 0.5 * worst[ii] && (w < BINDING || w > 0.98 * worst[ii]);
                // A move that left it further open (a loop that cannot close, against a limit):
                // taken back, and the island stays where it was closest.
                if w > worst[ii] {
                    if let Some(q) = last[ii].take() {
                        for (&k, v) in coords.iter().zip(q) {
                            self.q[k] = v;
                        }
                        done = false;
                    }
                    settled[ii] = true;
                    continue;
                }
                worst[ii] = w;
                if w < CLOSED || stalled {
                    continue;
                }
                done = false;
                exact.extend(self.driver_rows(ii, true));
                // Least squares even if inconsistent: it moves towards closure as far as possible,
                // without slipping a gear or a driver (model noise in the loops must not pull
                // geared cranks out of phase).
                if let Some((dx, _)) = exact_then_fit(&exact, &rows, &coords) {
                    last[ii] = Some(coords.iter().map(|&k| self.q[k]).collect());
                    for (j, &k) in coords.iter().enumerate() {
                        self.q[k] += dx[j];
                    }
                }
            }
            self.pose_islands(&active);
            if done {
                break;
            }
        }
        // Still open (also when the projection stopped because it no longer closed): binding or a
        // dead point. Restore those islands and stop them.
        let mut restored = false;
        if self.strain.len() != self.closures.len() {
            self.strain = vec![0.0; self.closures.len()];
        }
        for &ii in &active {
            // Each joint may stay open by its play: what counts is how far past it.
            let mut still: f64 = 0.0;
            let open: Vec<(usize, f64)> = self.islands[ii].closures.iter().map(|&ci| (ci, self.closure_rows(ci, true).1)).collect();
            for &(ci, e) in &open {
                still = still.max(e - self.closures[ci].play);
            }
            self.islands[ii].loop_error = still;
            if still <= BINDING {
                for &(ci, e) in &open {
                    self.strain[ci] = self.strain[ci].max(e);
                }
            }
            if still > BINDING && !self.force {
                for &k in &self.islands[ii].coords.clone() {
                    self.q[k] = before[k];
                    self.qd[k] = 0.0;
                }
                self.islands[ii].state = IslandState::Bound;
                restored = true;
            }
        }
        if restored {
            self.pose_islands(&active);
        }
    }
}

impl Mechanism {
    /// Rows keeping body `h` where it is (its turn and the move of its origin, over `coords`).
    fn hold_rows(&self, h: BodyId, coords: &[usize]) -> Vec<Row> {
        let p = self.poses[h as usize].translation;
        let (turn, slide) = (self.path_axes(h, None), self.point_jacobian(h, p));
        let mut out = Vec::new();
        for e in [DVec3::X, DVec3::Y, DVec3::Z] {
            for coefs in [
                turn.iter().map(|&(k, a)| (k, a.dot(e))).collect::<Vec<_>>(),
                slide.iter().map(|&(k, v)| (k, v.dot(e))).collect::<Vec<_>>(),
            ] {
                let coefs: Vec<(usize, f64)> = coefs.into_iter().filter(|(k, v)| v.abs() > 1e-12 && coords.contains(k)).collect();
                if !coefs.is_empty() {
                    out.push(Row { coefs, rhs: 0.0 });
                }
            }
        }
        out
    }

    /// Makes a revolute joint between `a` and `b` that is open in the model (a linkage being
    /// closed): `b`'s axis `to` is brought onto `a`'s axis `line` (both at rest, pointing the same
    /// way). The coordinates of their island move as little as possible (least squares), the
    /// other loops stay closed and gears stay in mesh. The joint stays, as a closure. Returns the
    /// gap left (LDU): about 0 when it closed; the pose is the nearest it got otherwise.
    pub fn close_gap(&mut self, a: BodyId, b: BodyId, line: kb_connect::Line3, to: kb_connect::Line3) -> f64 {
        self.close_gap_holding(a, b, line, to, &[])
    }

    /// [`Mechanism::close_gap`] with bodies `hold` kept where they are (only the rest of the
    /// island moves): Connect's "move the first" or "move the second".
    pub fn close_gap_holding(&mut self, a: BodyId, b: BodyId, line: kb_connect::Line3, to: kb_connect::Line3, hold: &[BodyId]) -> f64 {
        self.close_gap_as(a, b, line, to, hold, crate::ClosureKind::Revolute)
    }

    /// [`Mechanism::close_gap_holding`] with a joint of `kind` (Revolute or Cylindrical).
    fn close_gap_as(
        &mut self,
        a: BodyId,
        b: BodyId,
        line: kb_connect::Line3,
        to: kb_connect::Line3,
        hold: &[BodyId],
        kind: crate::ClosureKind,
    ) -> f64 {
        self.closures.push(crate::Closure { a, b, line, kind, planar: false, to: Some(to), play: 0.0 });
        let ci = self.closures.len() - 1;
        self.rebuild_islands();
        let Some(ii) = self.islands.iter().position(|i| i.closures.contains(&ci)) else { return self.closure_rows(ci, true).1 };
        let coords = self.islands[ii].coords.clone();
        // The island's worst loop error.
        let error = |m: &Self| m.islands[ii].closures.iter().map(|&c| m.closure_rows(c, true).1).fold(0.0, f64::max);
        let mut w = error(self);
        for _ in 0..40 {
            if w < CLOSED {
                break;
            }
            let mut rows: Vec<Row> = Vec::new();
            for &c in &self.islands[ii].closures {
                rows.extend(self.closure_rows(c, true).0);
            }
            let mut exact: Vec<Row> = self.islands[ii].couplings.iter().map(|&c| self.coupling_row(c)).collect();
            exact.extend(self.rack_rows(ii, true));
            exact.extend(self.screw_rows(ii));
            exact.extend(self.screw_holds(ii));
            exact.extend(self.cam_rows(ii, true));
            exact.extend(hold.iter().flat_map(|&h| self.hold_rows(h, &coords)));
            let Some((dx, _)) = exact_then_fit(&exact, &rows, &coords) else { break };
            // Far from closed a full Newton step can overshoot: halve it until the error shrinks.
            let start: Vec<f64> = coords.iter().map(|&k| self.q[k]).collect();
            let mut step = 1.0;
            let mut better = false;
            for _ in 0..12 {
                for (j, &k) in coords.iter().enumerate() {
                    self.q[k] = start[j] + step * dx[j];
                }
                self.update_poses();
                let e = error(self);
                if e < w * (1.0 - 1e-6) {
                    w = e;
                    better = true;
                    break;
                }
                step *= 0.5;
            }
            if !better {
                // Out of reach: the pose stays as near as it came.
                for (j, &k) in coords.iter().enumerate() {
                    self.q[k] = start[j];
                }
                self.update_poses();
                break;
            }
        }
        self.clamp_coord_limits();
        self.update_poses();
        self.closure_rows(ci, true).1
    }

    /// Moves body `b` by `shift` (model space) through its linkage: the coordinates of its island
    /// move as little as possible to carry it there (a piston block nudged into the middle of its
    /// opening, the rod and crank following), the loops staying closed and gears in mesh, as
    /// [`Mechanism::close_gap`] does. It may turn only about `along` (the line it is about to
    /// slide on: a planar linkage does not turn that way). Nothing is left joined. Returns how far
    /// from the goal it stayed (LDU): about 0 when it got there; the pose is the nearest it got.
    pub fn nudge(&mut self, b: BodyId, shift: DVec3, along: DVec3) -> f64 {
        if b == self.ground || shift.length() < 1e-9 {
            return 0.0;
        }
        // A hold to the frame about and along `along`, open by the shift: closing it carries the
        // body across to the line it is to slide on (where along it is the linkage's business).
        // Any point of the body will do: the frame's pose is fixed.
        let dir = along.normalize();
        let at = self.poses[b as usize].transform_point3(DVec3::ZERO);
        let rest = self.poses[b as usize].inverse();
        let to = kb_connect::Line3 { point: rest.transform_point3(at), dir: rest.transform_vector3(dir).normalize() };
        let goal = self.poses[self.ground as usize].inverse();
        let line = kb_connect::Line3 { point: goal.transform_point3(at + shift), dir: goal.transform_vector3(dir).normalize() };
        let gap = self.close_gap_as(self.ground, b, line, to, &[], crate::ClosureKind::Cylindrical);
        self.closures.pop();
        self.rebuild_islands();
        gap
    }

    /// A driven linkage that cannot start where it stands (a dead point: its drive and its loops
    /// contradict there): turns the driven joint a little, in growing steps (0.5° up to 30°, the
    /// driven way first), each time closing the loops with the gears held, until it can move.
    /// Returns the body turned and by how much (rad); `None` leaves the pose as it was.
    pub fn off_dead_point(&mut self) -> Option<(BodyId, f64)> {
        self.solve_velocities();
        let ii = (0..self.islands.len()).find(|&ii| self.islands[ii].driven && self.islands[ii].state == IslandState::Bound)?;
        let d = *self.drivers.iter().find(|d| self.bodies[d.body as usize].coord.is_some_and(|k| self.island_of[k] == ii))?;
        let k = self.bodies[d.body as usize].coord?;
        let saved = self.q.clone();
        let way = if d.speed < 0.0 { -1.0 } else { 1.0 };
        for deg in [0.5, 1.0, 2.0, 3.0, 5.0, 8.0, 12.0, 20.0, 30.0] {
            for sign in [way, -way] {
                let dq = sign * f64::to_radians(deg);
                self.q.copy_from_slice(&saved);
                self.update_poses();
                if self.settle(ii, k, saved[k] + dq) > BINDING {
                    continue;
                }
                self.solve_velocities();
                if self.islands[ii].state == IslandState::Moving {
                    return Some((d.body, dq));
                }
            }
        }
        self.q.copy_from_slice(&saved);
        self.update_poses();
        self.solve_velocities();
        None
    }

    /// Brings coordinate `pinned` of island `ii` to `target`, the gears and racks turning with it,
    /// and closes the island's loops on the way (least squares, Newton with a halving line search).
    /// Returns the worst loop error left (LDU).
    fn settle(&mut self, ii: usize, pinned: usize, target: f64) -> f64 {
        let coords = self.islands[ii].coords.clone();
        let loops = |m: &Self| m.islands[ii].closures.iter().map(|&c| m.closure_rows(c, true).1).fold(0.0, f64::max);
        // The pinned coordinate's miss counts as LDU at the closure span.
        let error = |m: &Self| loops(m).max((m.q[pinned] - target).abs() * AXIS_SPAN);
        let mut w = error(self);
        for _ in 0..40 {
            if w < CLOSED {
                break;
            }
            let rows: Vec<Row> = self.islands[ii].closures.clone().into_iter().flat_map(|c| self.closure_rows(c, true).0).collect();
            let mut exact: Vec<Row> = self.islands[ii].couplings.iter().map(|&c| self.coupling_row(c)).collect();
            exact.extend(self.rack_rows(ii, true));
            exact.extend(self.screw_rows(ii));
            exact.extend(self.screw_holds(ii));
            exact.extend(self.cam_rows(ii, true));
            exact.extend(self.worm_holds(ii).into_iter().map(|(_, r)| r));
            exact.push(Row { coefs: vec![(pinned, 1.0)], rhs: target - self.q[pinned] });
            let Some((dx, _)) = exact_then_fit(&exact, &rows, &coords) else { break };
            let start: Vec<f64> = coords.iter().map(|&k| self.q[k]).collect();
            let mut step = 1.0;
            let mut better = false;
            for _ in 0..12 {
                for (j, &k) in coords.iter().enumerate() {
                    self.q[k] = start[j] + step * dx[j];
                }
                self.update_poses();
                let e = error(self);
                if e < w * (1.0 - 1e-6) {
                    w = e;
                    better = true;
                    break;
                }
                step *= 0.5;
            }
            if !better {
                for (j, &k) in coords.iter().enumerate() {
                    self.q[k] = start[j];
                }
                self.update_poses();
                break;
            }
        }
        loops(self).max((self.q[pinned] - target).abs() * AXIS_SPAN)
    }

    /// The current value of limit `li` (relative to the model pose).
    pub fn limit_value(&self, li: usize) -> f64 {
        self.limit_row(li).0
    }

    /// Limit `li`'s value and its velocity row (rhs 0).
    fn limit_row(&self, li: usize) -> (f64, Row) {
        match self.limits[li].on {
            crate::LimitOn::Coord(k) => (self.q[k], Row { coefs: vec![(k, 1.0)], rhs: 0.0 }),
            crate::LimitOn::Rope(ri) => (self.rope_value(ri), self.rope_row(ri)),
            crate::LimitOn::Spring(si) => (self.spring_length(si), Row { coefs: self.spring_jacobian(si, |_| true), rhs: 0.0 }),
            crate::LimitOn::Press(pi) => (self.press_gap(pi), self.press_row(pi)),
            crate::LimitOn::Coaxial(k1, k2, sign) => {
                let s = f64::from(sign);
                (self.q[k1] + s * self.q[k2], Row { coefs: vec![(k1, 1.0), (k2, s)], rhs: 0.0 })
            }
            crate::LimitOn::Cone(k1, k2) => {
                // Two turns at right angles: the stem points cos q1 · cos q2 along where it did.
                let (c1, c2) = (self.q[k1].cos(), self.q[k2].cos());
                let angle = (c1 * c2).clamp(-1.0, 1.0).acos();
                let s = angle.sin().max(1e-9);
                (angle, Row { coefs: vec![(k1, self.q[k1].sin() * c2 / s), (k2, c1 * self.q[k2].sin() / s)], rhs: 0.0 })
            }
            crate::LimitOn::Closure(ci) => {
                // How far `b` has slid along the joint relative to `a`: `s = w·(x_b − x_a)` at the
                // joint's axis point, with `w` the axis fixed in `a` (same derivative as slide rows).
                // Along a channel (a pin in a slot) that is across the pin's axis.
                let crate::Closure { a, b, line, kind, .. } = self.closures[ci];
                let (xa, xb) = (self.poses[a as usize].transform_point3(line.point), self.poses[b as usize].transform_point3(line.point));
                let dir = match kind {
                    crate::ClosureKind::Channel { normal } => line.dir.cross(normal),
                    _ => line.dir,
                };
                let w = self.poses[a as usize].matrix3 * dir;
                let v = xb - xa;
                let mut coefs: Vec<(usize, f64)> = Vec::new();
                for (k, j) in self.point_jacobian(b, xb) {
                    add(&mut coefs, k, w.dot(j));
                }
                for (k, j) in self.point_jacobian(a, xa) {
                    add(&mut coefs, k, -w.dot(j));
                }
                for (k, u) in self.path_axes(a, None) {
                    add(&mut coefs, k, u.dot(w.cross(v)));
                }
                coefs.retain(|(_, c)| c.abs() > 1e-12);
                (w.dot(v), Row { coefs, rhs: 0.0 })
            }
        }
    }

    /// After integrating: if a moving island's limited value overshot a bound, shorten the
    /// island's step so it lands on the bound.
    pub(crate) fn stop_at_limits(&mut self, before: &[f64], values_before: &[f64]) {
        let mut changed = false;
        for ii in 0..self.islands.len() {
            if self.islands[ii].state != IslandState::Moving || self.islands[ii].limits.is_empty() {
                continue;
            }
            let mut alpha: f64 = 1.0;
            for &li in &self.islands[ii].limits {
                let (vb, va, l) = (values_before[li], self.limit_value(li), self.limits[li]);
                // Strings are pulled back to their length after the step instead.
                if matches!(l.on, crate::LimitOn::Rope(_)) {
                    continue;
                }
                // Going past a bound it already rests on is not an overshoot of this island's step:
                // the active set held its own motion there, so the push came from elsewhere
                // (another island's free slide on a loop it shares, rounding, the loop projection).
                // Shortening would give 0 and stop the island dead for good; the clamp below takes
                // it back instead.
                if va > l.hi + AT_BOUND && va > vb && vb < l.hi - AT_BOUND {
                    alpha = alpha.min(((l.hi - vb) / (va - vb)).max(0.0));
                } else if va < l.lo - AT_BOUND && va < vb && vb > l.lo + AT_BOUND {
                    alpha = alpha.min(((l.lo - vb) / (va - vb)).max(0.0));
                }
            }
            if alpha < 1.0 {
                for &k in &self.islands[ii].coords {
                    self.q[k] = before[k] + alpha * (self.q[k] - before[k]);
                }
                changed = true;
            }
        }
        if changed {
            self.update_poses();
        }
        self.clamp_coord_limits();
    }

    /// Keeps limited coordinates within their bounds (loop-joint slides are held by the Newton
    /// projection instead).
    pub(crate) fn clamp_coord_limits(&mut self) {
        let mut changed = false;
        for l in &self.limits {
            if let crate::LimitOn::Coord(k) = l.on {
                let c = self.q[k].clamp(l.lo, l.hi);
                if c != self.q[k] {
                    self.q[k] = c;
                    changed = true;
                }
            }
        }
        if changed {
            self.update_poses();
        }
    }
}

/// The bodies' world motion over some coordinates: rotation rows (angular velocity) and
/// translation rows (velocity of each body's centroid), each body weighted by √(part count) like
/// inertia, plus the motion the other coordinates give them now (from `qd`).
struct MotionRows {
    rot: DMatrix<f64>,
    rot_known: DVector<f64>,
    trans: DMatrix<f64>,
    trans_known: DVector<f64>,
}

/// Basis of the null space of `a` (columns, orthonormal): the directions it sees by `tol` or less.
fn null_space(a: &DMatrix<f64>, tol: f64) -> DMatrix<f64> {
    Cod::new(a, |_| tol).null()
}

/// What counts as seen when solving: directions a matrix hardly sees (under [`NOISE`]) get no
/// motion, since dividing by them would turn a trace of the right-hand side into a huge answer.
fn seen(largest: f64) -> f64 {
    (1e-9 * largest).max(NOISE)
}

/// `a` decomposed for solving ([`seen`]): its minimum-norm least-squares solutions and the
/// freedom it leaves come from the one decomposition.
fn solver(a: &DMatrix<f64>) -> Cod {
    Cod::new(a, seen)
}

impl Mechanism {
    fn motion_rows(&self, bodies: &[crate::BodyId], n: usize, col: &dyn Fn(usize) -> Option<usize>) -> MotionRows {
        let _t = timing::scope(Stage::Assemble);
        let m = bodies.len() * 3;
        let mut r = MotionRows {
            rot: DMatrix::zeros(m, n),
            rot_known: DVector::zeros(m),
            trans: DMatrix::zeros(m, n),
            trans_known: DVector::zeros(m),
        };
        for (i, &b) in bodies.iter().enumerate() {
            let body = &self.bodies[b as usize];
            let weight = (body.parts.len() as f64).sqrt();
            for (k, u) in self.path_axes(b, None) {
                for axis in 0..3 {
                    match col(k) {
                        Some(j) => r.rot[(i * 3 + axis, j)] += u[axis] * weight,
                        None => r.rot_known[i * 3 + axis] += u[axis] * weight * self.qd[k],
                    }
                }
            }
            let c = self.poses[b as usize].transform_point3(body.center);
            for (k, v) in self.point_jacobian(b, c) {
                for axis in 0..3 {
                    match col(k) {
                        Some(j) => r.trans[(i * 3 + axis, j)] += v[axis] * weight,
                        None => r.trans_known[i * 3 + axis] += v[axis] * weight * self.qd[k],
                    }
                }
            }
        }
        r
    }

    /// Among `x0 + N·z`, the velocities that turn the bodies least in the world; among those, the
    /// ones that move them least (lexicographic: keeping orientation always wins, translation only
    /// decides what rotation leaves open, such as how far a dangling part slides on its axle).
    /// `N` may hold near-null directions of the rows (a slide along loop joints a hair out of
    /// parallel): one that barely turns anything is left to translation, and one that barely
    /// moves anything at all gets no speed, instead of racing off to cancel a trace of motion.
    /// Translation is the island's own: what carries it (a turntable another motor turns) is left
    /// out, or a free slide would run along its axle to cancel the sweep, into its end stop.
    fn least_motion(m: &MotionRows, x0: &DVector<f64>, null: &DMatrix<f64>) -> DVector<f64> {
        let turning = solver(&(&m.rot * null));
        let x1 = x0 + null * turning.solve(&(-(&m.rot * x0 + &m.rot_known)));
        let rest = null * turning.null();
        if rest.ncols() == 0 {
            return x1;
        }
        let z2 = solver(&(&m.trans * &rest)).solve(&(-(&m.trans * &x1)));
        x1 + rest * z2
    }

    /// Solves island `ii`'s velocity rows. Where they leave freedom (a part hanging on one joint,
    /// a pin free to spin), the solution is the one that moves the island's bodies least in the
    /// world ([`Mechanism::least_motion`]) instead of the smallest joint speeds: a step hanging
    /// from a crank pin stays level rather than turning with the crank.
    ///
    /// `exact` rows (gears, drivers) hold exactly and `fit` rows (loops, limits) are fitted
    /// within them ([`exact_then_fit`]). `soft` rows (springs) are met as well as what those
    /// leave allows, before the least motion. Returns the velocities, the relative residual of
    /// the exact and fit rows, and that of the exact rows alone (non-zero only when gears and
    /// drivers contradict).
    fn solve_least_motion(
        &self,
        ii: usize,
        exact: &[Row],
        fit: &[Row],
        soft: &Springs,
        coords: &[usize],
    ) -> (Option<DVector<f64>>, f64, f64, DMatrix<f64>) {
        // (The freedom the rows leave comes with the solution: what the fit rows leave within
        // what the exact rows leave.)
        let (x0, exact_residual, null) = exact_fit(exact, fit, coords);
        let refs: Vec<&Row> = exact.iter().chain(fit).collect();
        let (a, b) = dense(&refs, coords);
        let residual = (&a * &x0 - &b).norm() / b.norm().max(1.0);
        let n = coords.len();
        let null = null.into_basis(n);
        if (refs.is_empty() && soft.is_empty()) || n == 0 || null.ncols() == 0 {
            return (Some(x0), residual, exact_residual, null);
        }
        let free = null.clone();
        // Springs, within what the rows leave: each length goes back towards its rest, or moves
        // as a real spring.
        let (x0, null) = match soft {
            Springs::Return(rows) if !rows.is_empty() => {
                let (s, sb) = dense(&rows.iter().collect::<Vec<_>>(), coords);
                let springs = solver(&(&s * &null));
                let z = springs.solve(&(sb - &s * &x0));
                (&x0 + &null * z, &null * springs.null())
            }
            Springs::Physical(rows, rates, weight) if !rows.is_empty() || *weight => {
                self.spring_motion(ii, rows, rates, *weight, coords, x0, null)
            }
            _ => (x0, null),
        };
        if null.ncols() == 0 {
            return (Some(x0), residual, exact_residual, free);
        }
        let col = |k: usize| coords.iter().position(|&c| c == k);
        // Bodies hanging on a free joint below this island are left out: their own speeds are
        // still zero here, so they would seem to turn with whatever carries them, and the island
        // would slide a shaft to make up for it (a plate hanging on a turning axle). They are
        // chosen afterwards to move least themselves.
        let bodies: Vec<BodyId> = self.islands[ii]
            .moved_bodies
            .iter()
            .copied()
            .filter(|&b| {
                let mut x = b;
                while let Some(p) = self.bodies[x as usize].parent {
                    let body = &self.bodies[x as usize];
                    if [body.coord, body.slide_coord]
                        .into_iter()
                        .flatten()
                        .any(|k| self.island_of[k] != ii && self.hangs_free(self.island_of[k]))
                    {
                        return false;
                    }
                    x = p;
                }
                true
            })
            .collect();
        let motion = self.motion_rows(&bodies, n, &|k| col(k));
        (Some(Self::least_motion(&motion, &x0, &null)), residual, exact_residual, free)
    }
}

/// Least squares that keeps the `exact` rows exact: their minimum-norm solution, then the `fit`
/// rows solved as closely as possible within the freedom the exact rows leave. Gear ratios and
/// drivers are exact while loop rows carry the model's coordinate noise; solved together, that
/// noise slips the gears (two geared cranks drift out of phase until a parallelogram binds at
/// its change point). Also returns the exact rows' own relative residual.
fn exact_then_fit(exact: &[Row], fit: &[Row], coords: &[usize]) -> Option<(DVector<f64>, f64)> {
    let (x, exact_residual, _) = exact_fit(exact, fit, coords);
    Some((x, exact_residual))
}

/// The freedom some rows leave: every direction, or the columns of an orthonormal basis.
enum Freedom {
    All,
    Within(DMatrix<f64>),
}

impl Freedom {
    fn into_basis(self, n: usize) -> DMatrix<f64> {
        match self {
            Self::All => DMatrix::identity(n, n),
            Self::Within(basis) => basis,
        }
    }
}

/// [`exact_then_fit`], and the freedom the rows leave: what the fit rows leave within what the
/// exact rows leave. Each set of rows is decomposed once, for its solution and its freedom.
fn exact_fit(exact: &[Row], fit: &[Row], coords: &[usize]) -> (DVector<f64>, f64, Freedom) {
    let n = coords.len();
    let (xe, exact_residual, free) = if exact.is_empty() || n == 0 {
        (DVector::zeros(n), 0.0, Freedom::All)
    } else {
        let exact_refs: Vec<&Row> = exact.iter().collect();
        let (ea, eb) = dense(&exact_refs, coords);
        // The exact rows' minimum-norm solution and null space, through the ties among them.
        let (xe, free) = match Ties::find(exact, coords) {
            None => {
                let whole = solver(&ea);
                (whole.solve(&eb), whole.null())
            }
            Some(t) if t.rest.is_empty() => (DVector::zeros(n), t.basis),
            Some(t) => {
                let rest: Vec<&Row> = t.rest.iter().map(|&r| &exact[r]).collect();
                let (ra, rb) = dense(&rest, coords);
                let reduced = solver(&(&ra * &t.basis));
                (&t.basis * reduced.solve(&rb), &t.basis * reduced.null())
            }
        };
        let exact_residual = (&ea * &xe - &eb).norm() / eb.norm().max(1.0);
        (xe, exact_residual, Freedom::Within(free))
    };
    if fit.is_empty() || n == 0 {
        return (xe, exact_residual, free);
    }
    let fit_refs: Vec<&Row> = fit.iter().collect();
    let (fa, fb) = dense(&fit_refs, coords);
    match free {
        Freedom::All => {
            let fitted = solver(&fa);
            (fitted.solve(&fb), exact_residual, Freedom::Within(fitted.null()))
        }
        Freedom::Within(null) if null.ncols() == 0 => (xe, exact_residual, Freedom::Within(null)),
        Freedom::Within(null) => {
            let fitted = solver(&(&fa * &null));
            let z = fitted.solve(&(fb - &fa * &xe));
            (xe + &null * z, exact_residual, Freedom::Within(&null * fitted.null()))
        }
    }
}

/// The ties among a set of exact rows: rows that set one coordinate's speed to a fixed multiple
/// of another's (a gear mesh on fixed axes, `a·ẋᵢ + b·ẋⱼ = 0`). Chains of them leave one freedom
/// per group of tied coordinates, so the rows need not be decomposed to be solved: every motion
/// that keeps them is `basis · y`, one `y` per group (plan `sim-engine.md`, SE3b). A gear train
/// of 35 meshes on 80 coordinates leaves 45 columns to decompose instead of 80.
struct Ties {
    /// Columns: per group, its coordinates' speeds per unit of the group's (over the island's
    /// coordinates). The columns do not overlap and have unit length, so `basis` is orthonormal:
    /// the shortest `y` gives the shortest motion, as the minimum-norm solutions downstream need.
    basis: DMatrix<f64>,
    /// The exact rows that are not ties, or that contradict the ties before them (two gear
    /// paths asking for different ratios): solved within `basis`.
    rest: Vec<usize>,
}

impl Ties {
    /// The ties among `rows` over `coords`; `None` if there are none (nothing to gain).
    fn find(rows: &[Row], coords: &[usize]) -> Option<Self> {
        let n = coords.len();
        let col = |k: usize| coords.iter().position(|&c| c == k);
        // Each coordinate's speed is `ratio` times its parent's (roots: their own).
        let mut parent: Vec<usize> = (0..n).collect();
        let mut ratio = vec![1.0_f64; n];
        fn root(parent: &mut [usize], ratio: &mut [f64], mut x: usize) -> (usize, f64) {
            let mut r = 1.0;
            let mut at = x;
            while parent[at] != at {
                r *= ratio[at];
                at = parent[at];
            }
            // Straight to the root from here on.
            let total = r;
            while parent[x] != x {
                let (next, step) = (parent[x], ratio[x]);
                (parent[x], ratio[x]) = (at, r);
                r /= step;
                x = next;
            }
            (at, total)
        }
        let mut rest = Vec::new();
        let mut tied = false;
        for (ri, row) in rows.iter().enumerate() {
            let two = match row.coefs[..] {
                [(i, a), (j, b)] if row.rhs == 0.0 && i != j && a.abs() > 1e-9 && b.abs() > 1e-9 => {
                    col(i).zip(col(j)).map(|(i, j)| (i, a, j, b))
                }
                _ => None,
            };
            let Some((i, a, j, b)) = two else {
                rest.push(ri);
                continue;
            };
            let ((gi, wi), (gj, wj)) = (root(&mut parent, &mut ratio, i), root(&mut parent, &mut ratio, j));
            if gi == gj {
                // Already tied: the same ratio again says nothing new, another one contradicts.
                if (a * wi + b * wj).abs() > 1e-9 * (a * wi).abs().max((b * wj).abs()) {
                    rest.push(ri);
                }
                continue;
            }
            // ẋⱼ = −(a/b)·ẋᵢ, each in terms of its group: group `gj` now follows group `gi`.
            parent[gj] = gi;
            ratio[gj] = -(a / b) * wi / wj;
            tied = true;
        }
        if !tied {
            return None;
        }
        let mut group = vec![usize::MAX; n];
        let mut groups = 0;
        let mut entries = Vec::with_capacity(n);
        for x in 0..n {
            let (g, w) = root(&mut parent, &mut ratio, x);
            if group[g] == usize::MAX {
                group[g] = groups;
                groups += 1;
            }
            entries.push((group[g], w));
        }
        let mut length = vec![0.0_f64; groups];
        for &(g, w) in &entries {
            length[g] += w * w;
        }
        let mut basis = DMatrix::zeros(n, groups);
        for (x, &(g, w)) in entries.iter().enumerate() {
            basis[(x, g)] = w / length[g].sqrt();
        }
        Some(Self { basis, rest })
    }
}

/// `W⁻¹·v` for a matrix `W` (symmetric, positive) whose scales span many orders (a stopped
/// motor's hold beside a free pin's trace of mass): solved scaled to a unit diagonal, its weakest
/// directions floored, so the light ones are not lost to rounding.
fn easiest(w: &DMatrix<f64>, v: &DMatrix<f64>) -> DMatrix<f64> {
    let _t = timing::scope(Stage::Decompose);
    let scale = DVector::from_iterator(w.nrows(), w.diagonal().iter().map(|&d| 1.0 / d.max(1e-300).sqrt()));
    let ws = DMatrix::from_fn(w.nrows(), w.ncols(), |r, c| w[(r, c)] * scale[r] * scale[c]);
    let eig = ws.symmetric_eigen();
    let floor = 1e-12 * eig.eigenvalues.amax();
    let inv = DMatrix::from_diagonal(&eig.eigenvalues.map(|l| if l > floor { 1.0 / l } else { 0.0 }));
    let solved = &eig.eigenvectors * inv * eig.eigenvectors.transpose();
    let sv = DMatrix::from_fn(v.nrows(), v.ncols(), |r, c| v[(r, c)] * scale[r]);
    let x = solved * sv;
    DMatrix::from_fn(x.nrows(), x.ncols(), |r, c| x[(r, c)] * scale[r])
}

/// Minimum-norm least-squares solution of the rows over `coords`.
fn least_squares(rows: &[Row], coords: &[usize]) -> Option<DVector<f64>> {
    let refs: Vec<&Row> = rows.iter().collect();
    let (a, b) = dense(&refs, coords);
    Some(solver(&a).solve(&b))
}

/// Where a group of constraint rows comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Origin {
    Coupling(usize),
    /// A gear on a rack (index into [`Mechanism::racks`]).
    Rack(usize),
    Closure(usize),
    Driver(BodyId),
    /// A swing gear's arm row and, while engaged, its mesh with the target.
    Swing(usize),
    /// A driving ring's lock of its engaged clutch gear to the axle.
    Shift(usize),
    /// A sliding gear's mesh, while engaged (index into [`Mechanism::sliding`]).
    Sliding(usize),
}

impl Mechanism {
    /// For a driven island whose constraints contradict: a minimal set of gear meshes, loop joints,
    /// swing gears and drivers that still contradict (deletion filtering). Empty if consistent.
    pub fn conflicting_constraints(&self, ii: usize) -> Vec<Origin> {
        let isl = &self.islands[ii];
        let mut groups: Vec<(Origin, Vec<Row>)> = Vec::new();
        for &ci in &isl.couplings {
            groups.push((Origin::Coupling(ci), vec![self.coupling_row(ci)]));
        }
        // A worm nothing drives holds still: that is part of its mesh.
        for (ci, row) in self.worm_holds(ii) {
            if let Some(g) = groups.iter_mut().find(|g| g.0 == Origin::Coupling(ci)) {
                g.1.push(row);
            }
        }
        for &ri in isl.racks.iter().filter(|&&ri| self.rack_contact(ri).2) {
            let mut rows = vec![self.rack_row(ri)];
            if self.racks[ri].holds {
                rows.push(self.rack_hold_row(ri, false));
            }
            groups.push((Origin::Rack(ri), rows));
        }
        for &ci in &isl.closures {
            groups.push((Origin::Closure(ci), self.closure_rows(ci, false).0));
        }
        for &si in &isl.swings {
            groups.push((Origin::Swing(si), self.swing_rows(si, false)));
        }
        for &ri in &isl.shifts {
            groups.push((Origin::Shift(ri), self.shift_rows(ri)));
        }
        for &si in &isl.sliding {
            groups.push((Origin::Sliding(si), self.sliding_rows(si)));
        }
        for d in &self.drivers {
            if let Some(row) = self.driver_row(d)
                && self.island_of[row.coefs[0].0] == ii
            {
                groups.push((Origin::Driver(d.body), vec![row]));
            }
        }
        let tolerance = if isl.closures.is_empty() { 1e-6 } else { LINKAGE_VELOCITY_TOLERANCE };
        let consistent = |gs: &[(Origin, Vec<Row>)]| {
            let rows: Vec<Row> = gs.iter().flat_map(|(_, r)| r.iter().map(|r| Row { coefs: r.coefs.clone(), rhs: r.rhs })).collect();
            solve_with_residual(&rows, &isl.coords).1 <= tolerance
        };
        if consistent(&groups) {
            return Vec::new();
        }
        let mut i = 0;
        while i < groups.len() {
            let mut without = groups.clone_rows();
            without.remove(i);
            if consistent(&without) {
                i += 1; // needed for the contradiction
            } else {
                groups = without;
            }
        }
        groups.into_iter().map(|(o, _)| o).collect()
    }
}

trait CloneRows {
    fn clone_rows(&self) -> Self;
}

impl CloneRows for Vec<(Origin, Vec<Row>)> {
    fn clone_rows(&self) -> Self {
        self.iter().map(|(o, rs)| (*o, rs.iter().map(|r| Row { coefs: r.coefs.clone(), rhs: r.rhs }).collect())).collect()
    }
}

/// Least squares plus its relative residual (how badly the rows contradict each other).
fn solve_with_residual(rows: &[Row], coords: &[usize]) -> (Option<DVector<f64>>, f64) {
    let refs: Vec<&Row> = rows.iter().collect();
    let (a, b) = dense(&refs, coords);
    let Some(x) = least_squares(rows, coords) else { return (None, f64::INFINITY) };
    let residual = (&a * &x - &b).norm() / b.norm().max(1.0);
    (Some(x), residual)
}

/// Dense matrix of `rows` over the island's coordinate columns.
fn dense(rows: &[&Row], coords: &[usize]) -> (DMatrix<f64>, DVector<f64>) {
    let _t = timing::scope(Stage::Assemble);
    let col = |k: usize| coords.iter().position(|&c| c == k);
    let mut a = DMatrix::zeros(rows.len(), coords.len());
    let mut b = DVector::zeros(rows.len());
    for (r, row) in rows.iter().enumerate() {
        for &(k, v) in &row.coefs {
            if let Some(c) = col(k) {
                a[(r, c)] += v;
            }
        }
        b[r] = row.rhs;
    }
    (a, b)
}

impl Mechanism {
    /// The coordinates of the gear trains of motors that are not running, where nothing else
    /// turns them either (a drag on one of their gears turns the motor by hand): each motor's
    /// output and every body geared to it.
    fn held_by_motors(&self) -> Vec<usize> {
        self.held_motor_trains()
            .into_iter()
            .flatten()
            .flat_map(|b| [self.bodies[b as usize].coord, self.bodies[b as usize].slide_coord])
            .flatten()
            .collect()
    }

    /// The outputs of the motors [`Mechanism::held_by_motors`] holds.
    fn held_motor_outputs(&self) -> Vec<BodyId> {
        self.held_motor_trains().into_iter().map(|t| t[0]).collect()
    }

    /// Each held motor's train: its output first, then every body geared to it.
    fn held_motor_trains(&self) -> Vec<Vec<BodyId>> {
        let driven = |b: BodyId| self.drivers.iter().any(|d| d.body == b);
        let mut out = Vec::new();
        for m in &self.motors {
            let mut train = vec![m.output];
            let mut i = 0;
            while i < train.len() {
                let b = train[i];
                for c in &self.couplings {
                    let other = if c.a == b {
                        c.b
                    } else if c.b == b {
                        c.a
                    } else {
                        continue;
                    };
                    if !train.contains(&other) {
                        train.push(other);
                    }
                }
                i += 1;
            }
            if !train.iter().any(|&b| driven(b)) {
                out.push(train);
            }
        }
        out
    }

    /// Island `ii`'s real springs ([`Mechanism::spring_physics`]) in its velocity solve: `x0`
    /// meets the drives and loops and `null` is the freedom they leave. Within that freedom, the
    /// directions that stretch a spring (`rows`: rate of each length per coordinate, `rhs` its
    /// stretch in LDU) move by momentum: the island's bodies keep their motion from the last
    /// step, gravity pulls them and the springs push and damp, implicitly in the springs (a stiff
    /// spring on a light part stays stable at any step). Returns `x0` with that motion and the
    /// freedom left (directions no spring sees, for the least-motion choice).
    #[allow(clippy::too_many_arguments)]
    fn spring_motion(
        &self,
        ii: usize,
        rows: &[Row],
        rates: &[(f64, f64, f64)],
        weight: bool,
        coords: &[usize],
        x0: DVector<f64>,
        null: DMatrix<f64>,
    ) -> (DVector<f64>, DMatrix<f64>) {
        use crate::dynamics::LDU_M;
        let Some(p) = &self.spring_physics else { return (x0, null) };
        let n = coords.len();
        let (s, stretch) = dense(&rows.iter().collect::<Vec<_>>(), coords);
        // The island's mass matrix over its coordinates, and gravity's generalized force.
        let col = |k: usize| coords.iter().position(|&c| c == k);
        let mut mass = DMatrix::<f64>::identity(n, n) * SPRING_MIN_INERTIA;
        let mut gravity = DVector::<f64>::zeros(n);
        for &b in &self.islands[ii].moved_bodies {
            let Some(bm) = p.masses.get(b as usize).filter(|m| m.mass_kg > 0.0 || m.inertia != glam::DMat3::ZERO) else { continue };
            let jv = self.add_body_mass(b, bm, &col, &mut mass);
            if self.weighs(b) {
                for (j, v) in jv {
                    gravity[j] += v.dot(p.gravity) * bm.mass_kg;
                }
            }
        }
        // Pushes from outside (balls), on the island's bodies: N at a point, as generalized force.
        for f in self.ext_forces.iter().filter(|f| self.islands[ii].moved_bodies.contains(&f.body)) {
            for (k, v) in self.point_jacobian(f.body, f.point) {
                if let Some(j) = col(k) {
                    gravity[j] += (v * LDU_M).dot(f.force);
                }
            }
        }
        // Spring force −k·stretch along each spring, damping −c·rate, in N on LDU-rate rows.
        let (dt, l2) = (self.spring_dt, LDU_M * LDU_M);
        let qd_prev = DVector::from_iterator(n, coords.iter().map(|&k| self.qd_prev.get(k).copied().unwrap_or(0.0)));
        // Momentum along the spring directions, with the spring (and stopped motors' hold H)
        // implicit in the new speed: Dᵀ(M + dt·((c + dt·k)·SᵀS + H))·D z =
        // Dᵀ M (q̇₀ − x0) + dt·Dᵀ(G − k·Sᵀ·stretch − ((c + dt·k)·SᵀS + H)·x0)
        // Each spring with its own stiffness k and damping c.
        let gain = DMatrix::from_diagonal(&DVector::from_iterator(rates.len(), rates.iter().map(|&(k, c, _)| c + dt * k)));
        let stiff = DVector::from_iterator(rates.len(), rates.iter().map(|&(k, _, _)| k));
        // Steady pushes (air in cylinders), N along each spring.
        let pushes = DVector::from_iterator(rates.len(), rates.iter().map(|&(_, _, f)| f));
        let sts = s.transpose() * gain * &s * l2;
        // A gear train whose motor is not running holds (a geared motor does not turn back): it
        // gives only as slowly as a stiff brake would, so a spring it holds an end of compresses.
        // (Each hold is on one coordinate: the diagonal of the hold matrix.)
        let mut hold = DVector::<f64>::zeros(n);
        for k in self.held_by_motors() {
            if let Some(j) = col(k) {
                let body = &self.bodies[self.coord_body[k] as usize];
                let turns = body.axis.is_some() && body.coord == Some(k);
                hold[j] = if turns { MOTOR_HOLD } else { MOTOR_HOLD_SLIDE * l2 };
            }
        }
        // A stopped motor's train stays put if the springs can move without it; only a spring
        // that can move no other way turns it, as slowly as the hold allows.
        let held: Vec<usize> = self.held_motor_outputs().into_iter().filter_map(|b| self.bodies[b as usize].coord.and_then(col)).collect();
        let (x0, null, mut hold) = if held.is_empty() {
            (x0, null, hold)
        } else {
            let rows = DMatrix::from_fn(held.len(), n, |r, c| if c == held[r] { 1.0 } else { 0.0 });
            let holding = solver(&(&rows * &null));
            let still = &null * holding.null();
            let sees = (&s * &still).iter().any(|v| v.abs() > NOISE);
            // What the drives and loops ask, with the train as still as they let it be.
            // Held exactly, the train needs no brake as well (it would only slow the springs by
            // the trace its gears' play lets it move).
            if sees { (&x0 + &null * holding.solve(&-(&rows * &x0)), still, DVector::zeros(n)) } else { (x0, null, hold) }
        };
        // The whole freedom moves by momentum: the springs push and the masses answer, so a
        // light rocker swings where a stiff spring would have to give. Joints drag a little, so
        // what nothing pushes comes to rest.
        if !weight && !(&s * &null).iter().any(|v| v.abs() > NOISE) {
            return (x0, null);
        }
        for j in 0..n {
            let body = &self.bodies[self.coord_body[coords[j]] as usize];
            let turns = body.axis.is_some() && body.coord == Some(coords[j]);
            // A turning joint loses a little each swing (plan `mechanism-coverage.md`, phase
            // 4b): a free swing halves in `SWING_HALF_LIFE`, whatever hangs on it, on top of the
            // joint's rubbing. (A fixed drag would stop a light part at once: a beam on a pin
            // weighs a few grams.) A slide drags as before.
            // A pin turning between two holes on one axis with the part it carries would spin
            // freely against it (the turn splits either way): a hair of fixed drag stops that,
            // too little to slow a beam (a few grams) at all.
            // (A floor's root joint is no joint: nothing rubs in it.)
            if self.floor_root(coords[j]) {
                continue;
            }
            hold[j] += if turns { mass[(j, j)] * 2.0 * std::f64::consts::LN_2 / SWING_HALF_LIFE + PIN_DRAG } else { JOINT_DRAG_SLIDE * l2 };
        }
        // What does not change as the joints' holds do is worked out once: the friction rounds
        // below only change the diagonal holds (`Nᵀ·diag(h)·N`, and `h·x0` in the force).
        let null_t = null.transpose();
        let lhs_fixed = &null_t * (&mass + &sts * dt) * &null;
        let force_fixed = &gravity - s.transpose() * stretch.component_mul(&stiff) * l2 + s.transpose() * &pushes * LDU_M - &sts * &x0;
        let rhs_fixed = &null_t * (&mass * (&qd_prev - &x0) + force_fixed * dt);
        let solve = |hold: &DVector<f64>, extra: &DVector<f64>| {
            let mut held = null.clone();
            for (j, mut row) in held.row_iter_mut().enumerate() {
                row *= hold[j] * dt;
            }
            let lhs = &lhs_fixed + &null_t * held;
            let rhs = &rhs_fixed + &null_t * ((extra - hold.component_mul(&x0)) * dt);
            let z = easiest(&lhs, &DMatrix::from_column_slice(rhs.len(), 1, rhs.as_slice()));
            &x0 + &null * z.column(0)
        };
        // Joint friction: each joint first held (a stiff drag up to its torque); one the load
        // turns faster than a hold allows slips instead, with its torque against the motion.
        let coulomb: Vec<f64> =
            coords.iter().map(|&k| if self.floor_root(k) { 0.0 } else { p.coulomb.get(k).copied().unwrap_or(0.0) }).collect();
        let none = DVector::zeros(n);
        if coulomb.iter().all(|&c| c <= 0.0) {
            return (solve(&hold, &none), DMatrix::zeros(n, 0));
        }
        let mut slipping = vec![false; n];
        let mut v: DVector<f64> = DVector::zeros(n);
        // A pin whose parts all turn on it slips only after they do: the part's own joint gives
        // first, and the pin's hold then has only that joint's rubbing to take (less than its own,
        // since the pin carries the part), so it stays still rather than spin on.
        let pin = self.pins_among(coords);
        // Once one of them has given, the pin has that joint's rubbing to take and no more: it is
        // held from then on. (Its hold creeps at that rubbing's share of `STICK_SPEED`, which a
        // model in free fall between a floor's pushes takes a hair past it: a suspension arm's
        // pivot pin then spun on while the car stood.)
        let turns_on: Vec<Vec<usize>> = coords
            .iter()
            .enumerate()
            .map(|(j, &k)| {
                if !pin[j] {
                    return Vec::new();
                }
                let b = self.coord_body[k];
                self.bodies
                    .iter()
                    .filter(|x| x.parent == Some(b))
                    .filter_map(|x| x.coord.and_then(|c| coords.iter().position(|&q| q == c)))
                    .collect()
            })
            .collect();
        for _ in 0..4 {
            let (mut h, mut extra) = (hold.clone(), none.clone());
            for j in (0..n).filter(|&j| coulomb[j] > 0.0) {
                if slipping[j] {
                    extra[j] -= coulomb[j] * v[j].signum();
                } else {
                    h[j] += coulomb[j] / STICK_SPEED;
                }
            }
            v = solve(&h, &extra);
            let gives: Vec<usize> = (0..n).filter(|&j| coulomb[j] > 0.0 && !slipping[j] && v[j].abs() > STICK_SPEED).collect();
            let parts_first = gives.iter().any(|&j| !pin[j]);
            let mut changed = false;
            for j in gives {
                if !(pin[j] && (parts_first || turns_on[j].iter().any(|&c| slipping[c]))) {
                    slipping[j] = true;
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        (v, DMatrix::zeros(n, 0))
    }
}

#[cfg(test)]
mod ties_tests {
    use super::*;

    fn row(coefs: &[(usize, f64)], rhs: f64) -> Row {
        Row { coefs: coefs.to_vec(), rhs }
    }

    /// `exact_then_fit` as it was before ties: the exact rows decomposed whole.
    fn whole(exact: &[Row], fit: &[Row], coords: &[usize]) -> Option<(DVector<f64>, f64)> {
        let (xe, exact_residual) = solve_with_residual(exact, coords);
        let xe = xe?;
        let exact_refs: Vec<&Row> = exact.iter().collect();
        let null = null_space(&dense(&exact_refs, coords).0, NOISE);
        if fit.is_empty() || null.ncols() == 0 {
            return Some((xe, exact_residual));
        }
        let fit_refs: Vec<&Row> = fit.iter().collect();
        let (fa, fb) = dense(&fit_refs, coords);
        let z = solver(&(&fa * &null)).solve(&(fb - &fa * &xe));
        Some((xe + null * z, exact_residual))
    }

    #[test]
    fn a_gear_chain_is_one_group_with_its_ratios() {
        // 0 —(1:-3)— 1 —(1:2)— 2, and 3 on its own; coordinates numbered 10, 11, 12, 13.
        let coords = [10, 11, 12, 13];
        let rows = [row(&[(11, 1.0), (10, 3.0)], 0.0), row(&[(12, 1.0), (11, -2.0)], 0.0), row(&[(10, 1.0)], 5.0)];
        let t = Ties::find(&rows, &coords).unwrap();
        assert_eq!(t.rest, vec![2], "the driver is not a tie");
        assert_eq!(t.basis.ncols(), 2);
        // The chain's column: speeds 1 : -3 : -6, at unit length; the fourth has its own.
        let c = t.basis.column(0);
        assert!((c[1] / c[0] + 3.0).abs() < 1e-12 && (c[2] / c[0] + 6.0).abs() < 1e-12 && c[3] == 0.0, "{c}");
        assert!((c.norm() - 1.0).abs() < 1e-12 && (t.basis[(3, 1)] - 1.0).abs() < 1e-12);
        let (x, residual) = exact_then_fit(&rows, &[], &coords).unwrap();
        assert!(residual < 1e-12);
        assert!((x[0] - 5.0).abs() < 1e-9 && (x[1] + 15.0).abs() < 1e-9 && (x[2] + 30.0).abs() < 1e-9 && x[3].abs() < 1e-12, "{x}");
    }

    #[test]
    fn a_second_path_with_the_same_ratio_is_dropped_and_another_ratio_contradicts() {
        let coords = [0, 1, 2];
        let chain = [row(&[(1, 1.0), (0, -2.0)], 0.0), row(&[(2, 1.0), (1, -2.0)], 0.0)];
        let same: Vec<Row> =
            chain.iter().map(|r| row(&r.coefs, 0.0)).chain([row(&[(2, 0.5), (0, -2.0)], 0.0), row(&[(0, 1.0)], 1.0)]).collect();
        let t = Ties::find(&same, &coords).unwrap();
        assert_eq!(t.rest, vec![3], "2 = 4 × 0 again is nothing new");
        assert!(exact_then_fit(&same, &[], &coords).unwrap().1 < 1e-12);
        let other: Vec<Row> =
            chain.iter().map(|r| row(&r.coefs, 0.0)).chain([row(&[(2, 1.0), (0, -5.0)], 0.0), row(&[(0, 1.0)], 1.0)]).collect();
        let t = Ties::find(&other, &coords).unwrap();
        assert_eq!(t.rest, vec![2, 3], "2 = 5 × 0 contradicts 2 = 4 × 0");
        let (_, residual) = exact_then_fit(&other, &[], &coords).unwrap();
        assert!(residual > 1e-3, "the driven train is jammed: residual {residual}");
        assert!((residual - whole(&other, &[], &coords).unwrap().1).abs() < 0.5, "as jammed as before");
    }

    #[test]
    fn solving_through_the_ties_gives_what_decomposing_every_row_gave() {
        // A made-up island: two gear trains, a three-term row (gears on a moving carrier), a
        // driver, and loop rows to fit that leave freedom and carry a little noise.
        let coords: Vec<usize> = (0..12).collect();
        let exact = [
            row(&[(1, 1.0), (0, 3.0)], 0.0),
            row(&[(2, 1.0), (1, -0.6)], 0.0),
            row(&[(3, 24.0), (2, 8.0)], 0.0),
            row(&[(5, 1.0), (4, 1.0)], 0.0),
            row(&[(6, 1.0), (5, -5.0)], 0.0),
            row(&[(7, 1.0), (6, -2.0), (4, 1.0)], 0.0),
            row(&[(0, 1.0)], 2.5),
        ];
        let mut seed = 12345_u64;
        let mut next = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((seed >> 33) as f64 / (1u64 << 31) as f64) - 1.0
        };
        let fit: Vec<Row> =
            (0..7).map(|r| row(&(0..12).filter(|k| (k + r) % 3 != 0).map(|k| (k, next())).collect::<Vec<_>>(), 1e-3 * next())).collect();
        let (new, new_residual) = exact_then_fit(&exact, &fit, &coords).unwrap();
        let (old, old_residual) = whole(&exact, &fit, &coords).unwrap();
        assert!((&new - &old).amax() < 1e-9, "{new} against {old}");
        assert!(new_residual < 1e-9 && old_residual < 1e-9);
        // The gears hold exactly, driver included.
        assert!((new[1] + 3.0 * new[0]).abs() < 1e-12 && (new[0] - 2.5).abs() < 1e-12);
    }
}
