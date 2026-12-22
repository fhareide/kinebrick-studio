//! Motor dynamics (S06; plan `docs/plans/p6-dynamics.md` §2.1): motors as torque sources whose
//! speed follows from what they drive.
//!
//! The kinematic solver stays the constraint engine. Per island the motors are sorted into
//! **leads**, whose speeds are free, and **followers**, whose speeds the leads decide (two motors
//! on one train). Each lead's speed `u_k` is integrated from the reduced equation
//!
//! ```text
//! (M + dt·C) u⁺ = M u + dt·Q₀
//! M_kl = Σ_b m_b v_bk·v_bl + ω_bkᵀ I_b ω_bl + Σ_motors J_rotor ω_mk ω_ml
//! Q₀_k = Σ_motors τ0_m ω_mk + Σ_b m_b g·v_bk + Σ_ext F·v_k(x),   C_kl = Σ_motors c_m ω_mk ω_ml
//! ```
//!
//! where `v_bk`, `ω_bk`, `ω_mk` are body and motor speeds per unit speed of lead `k` (one quiet
//! velocity solve each), and each motor's torque line `τ = τ0 − c·ω` comes from the electrics
//! (S07). The motor slope sits in the matrix, so the step is implicit in the motors. The leads'
//! ideal drivers are then set to `u⁺` and the kinematic step runs as before: swing gears, driving
//! rings, limits, stops, chains and loop projection all apply. An island the solver cannot move
//! in a lead's direction holds that lead at rest: its motors stall.

use crate::{BodyId, Coupling, Driver, IslandState, Mechanism, SwingState};
use glam::{DMat3, DVec3};
use kb_connect::{ConnectivityGraph, JointKind, MeshKind};
use kb_partdata::torque::TorqueTable;
use std::collections::VecDeque;

/// One LDraw unit in metres.
pub const LDU_M: f64 = 0.0004;

/// Gravity in model axes (m/s²): LDraw's −Y is up.
pub const GRAVITY: DVec3 = DVec3::new(0.0, 9.81, 0.0);

/// Inertia given to a lead with nothing else to move (kg·m²), so its speed stays finite.
const MIN_INERTIA: f64 = 1e-9;

/// The speed a held lead's driver pushes with (rad/s): the solver refuses it, and says why.
const PUSH: f64 = 1e-3;

/// A lead turning slower than this (rad/s) with its motors pushing counts as stalled. A hair
/// above [`PUSH`]: a held lead that the solver does let creep at its token speed is stalled
/// whichever way that speed rounds (at exactly `PUSH` the last bit decided the stall flag and
/// whether the motor's own friction was taken off its torque).
const STALL_SPEED: f64 = 1.001e-3;

/// A body's mass properties.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BodyMass {
    pub mass_kg: f64,
    /// Centre of mass (model LDU, rest pose).
    pub com: DVec3,
    /// Inertia about the centre of mass (kg·m², rest axes).
    pub inertia: DMat3,
}

impl Default for BodyMass {
    fn default() -> Self {
        Self { mass_kg: 0.0, com: DVec3::ZERO, inertia: DMat3::ZERO }
    }
}

/// Shock absorbers as real springs in the kinematic solver ([`Mechanism::spring_physics`]): the
/// motions that change a spring's length are not chosen to close its gap, they are integrated from
/// the bodies' masses under gravity, the springs' stiffness and damping, and whatever the drives
/// and loops do to them. Drives, loops, limits and stops still hold exactly.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SpringPhysics {
    /// Per body (missing ones have no mass).
    pub masses: Vec<BodyMass>,
    /// N/m and N·s/m, for every spring of [`Mechanism::springs`].
    pub stiffness: f64,
    pub damping: f64,
    /// Model axes, m/s² ([`GRAVITY`]).
    pub gravity: DVec3,
    /// Per coordinate: the friction torque of its joint (N·m; turning joints only): it holds the
    /// joint still below that load and drags against its motion above it. Missing: none.
    pub coulomb: Vec<f64>,
}

/// A motor's torque for one step, at its output (S07 §3 step 3): `τ = torque0 − slope·ω`
/// (N·m, N·m·s/rad), less a Coulomb `friction` (N·m, the no-load current's: `η·k_v·i0`) that
/// opposes motion and holds the shaft at rest below it, plus the rotor inertia reflected to the
/// output (kg·m²).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorDrive {
    pub torque0: f64,
    pub slope: f64,
    pub friction: f64,
    pub rotor_inertia: f64,
}

impl MotorDrive {
    /// An unpowered motor with no known rotor.
    pub const FREE: Self = Self { torque0: 0.0, slope: 0.0, friction: 0.0, rotor_inertia: 0.0 };

    /// The torque at speed `w` (friction against the motion; at rest none is counted).
    pub fn torque(&self, w: f64) -> f64 {
        let f = if w.abs() > STALL_SPEED { self.friction * w.signum() } else { 0.0 };
        self.torque0 - self.slope * w - f
    }
}

/// A force on a body (from a ball, a hanging weight): `force` (N, model axes) at the current
/// model point `point` (LDU).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ExtForce {
    pub body: BodyId,
    pub point: DVec3,
    pub force: DVec3,
}

/// What a step needs from outside.
#[derive(Debug, Clone, Copy)]
pub struct DynInputs<'a> {
    /// Per motor of [`Mechanism::motors`] (missing ones are [`MotorDrive::FREE`]).
    pub motors: &'a [MotorDrive],
    pub forces: &'a [ExtForce],
    /// Model axes, m/s² ([`GRAVITY`]).
    pub gravity: DVec3,
}

/// Friction and mesh losses (S06 §3, plan §2.2), from `data/torque.ron`. The default has none.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Losses {
    /// Efficiency per mesh of the connectivity graph (missing ones: 1). A worm passes power only
    /// from the worm: driven from the wheel it self-locks.
    pub mesh_eta: Vec<f64>,
    /// Turning joints on friction pins or axles: the two bodies and the axis (rest coordinates).
    pub friction_joints: Vec<(BodyId, BodyId, DVec3)>,
    /// Drag of each friction joint (N·m).
    pub joint_drag: f64,
    /// Drag of every other turning joint (N·m).
    pub bushing_drag: f64,
    /// Stiffness (N/m) and damping (N·s/m) of every spring of [`Mechanism::springs`] in a motor's
    /// island (S06 §7); `None` leaves springs to the kinematic return to rest.
    pub springs: Option<(f64, f64)>,
}

impl Losses {
    /// The losses of a mechanism built from `graph`, with the table's numbers.
    pub fn from_table(graph: &ConnectivityGraph, table: &TorqueTable) -> Self {
        let e = &table.efficiency;
        let mesh_eta = graph
            .meshes
            .iter()
            .map(|m| match m.kind {
                MeshKind::Spur => e.spur.eta,
                MeshKind::Bevel | MeshKind::Knob => e.bevel.eta,
                MeshKind::Worm => e.worm.eta,
                MeshKind::UJoint | MeshKind::Cv => e.ujoint.eta,
                MeshKind::Ratio | MeshKind::Friction => e.ratio.eta,
                MeshKind::Chain(_) => e.chain.eta,
                MeshKind::Clutch => 1.0,
            })
            .collect();
        let friction_joints = graph
            .relations
            .iter()
            .filter_map(|&(a, b, k)| match k {
                JointKind::Revolute { friction: true, axis, .. } => Some((a, b, axis.dir)),
                _ => None,
            })
            .collect();
        Self {
            mesh_eta,
            friction_joints,
            joint_drag: table.friction_joint_ncm.value / 100.0,
            bushing_drag: table.bushing_ncm.as_ref().map_or(0.0, |b| b.value / 100.0),
            springs: table.shock.as_ref().map(|s| (s.k_n_per_mm * 1000.0, s.c_ns_per_m)),
        }
    }
}

/// The smallest efficiency a path counts with: a train driven the wrong way through a worm is
/// held by the solver, and this keeps the arithmetic finite.
const MIN_ETA: f64 = 1e-3;

/// What a step reports (S06 §8).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct DynReport {
    /// Per motor: output speed against its housing (rad/s), torque (N·m), stalled.
    pub motor_omega: Vec<f64>,
    pub motor_torque: Vec<f64>,
    pub stalled: Vec<bool>,
    /// Kinetic energy of the leads' motion and potential energy of the bodies with mass (J).
    pub kinetic: f64,
    pub potential: f64,
    /// Work the motors and external forces put in during the step (J).
    pub work_in: f64,
    /// Work lost in meshes and joints during the step (J), apart from the motors' own friction.
    pub loss: f64,
}

/// A dynamics engine: advances a mechanism by `dt` under motor torques and loads. The seam lets
/// a second engine (S06's full solver, plan phase P6.10) sit beside the first.
pub trait Engine {
    fn step(&mut self, mech: &mut Mechanism, inputs: &DynInputs, dt: f64) -> DynReport;
}

/// Speeds of everything per unit speed of one lead.
#[derive(Debug, Clone, Default)]
struct Sensitivity {
    /// Bodies with mass that move: (body, ω (rad/s), centre-of-mass velocity (m/s)).
    bodies: Vec<(BodyId, DVec3, DVec3)>,
    /// Per motor: output speed against the housing.
    motors: Vec<f64>,
    /// Per external force: its point's velocity (m/s).
    forces: Vec<DVec3>,
    /// Joint drag (N·m) per unit lead speed: friction joints and bushings.
    drag: f64,
    /// Per spring: how fast its length grows (m/s).
    springs: Vec<f64>,
}

/// The first engine: motor-coordinate dynamics on the kinematic solver.
#[derive(Debug, Clone, Default)]
pub struct MotorDynamics {
    /// Per body (missing ones have no mass).
    pub masses: Vec<BodyMass>,
    pub losses: Losses,
    /// Lead motors (indices into [`Mechanism::motors`]) and their speeds (rad/s).
    leads: Vec<usize>,
    u: Vec<f64>,
    /// Drivers that are not motors' (the user's ideal drivers): kept exact.
    others: Vec<Driver>,
    /// Each motor's driver (direction and reference), at speed 1.
    drivers: Vec<Option<Driver>>,
    /// Which island each motor's driver row was in when the leads were chosen.
    islands: Vec<Option<usize>>,
    prepared: bool,
}

impl MotorDynamics {
    pub fn new(masses: Vec<BodyMass>, losses: Losses) -> Self {
        Self { masses, losses, ..Self::default() }
    }

    /// The lead motors (indices into [`Mechanism::motors`]).
    pub fn leads(&self) -> &[usize] {
        &self.leads
    }

    /// Takes over the mechanism's motors: their ideal drivers are replaced by the leads'
    /// (at their current dynamic speeds); other drivers stay. Called by the first step, and again
    /// when the islands the motors sit in change.
    pub fn prepare(&mut self, mech: &mut Mechanism) {
        let n = mech.motors.len();
        self.drivers = (0..n).map(|i| mech.motor_driver(i, 1.0)).collect();
        let outputs: Vec<BodyId> = mech.motors.iter().map(|m| m.output).collect();
        if !self.prepared {
            self.others = mech.drivers.iter().copied().filter(|d| !outputs.contains(&d.body)).collect();
        }
        let old: Vec<(usize, f64)> = self.leads.iter().copied().zip(self.u.iter().copied()).collect();
        self.leads.clear();
        // A motor leads unless the leads before it decide its speed: with them at test speeds,
        // driving it at any other speed than the one they give it jams its island.
        let test = |k: usize| 1.0 + 0.37 * k as f64;
        for i in 0..n {
            let Some(d) = self.drivers[i] else { continue };
            mech.drivers = self.others.clone();
            mech.drivers.extend(self.leads.iter().enumerate().map(|(k, &j)| Driver { speed: test(k), ..self.drivers[j].unwrap() }));
            mech.rebuild_islands();
            let Some(row) = mech.driver_row(&d) else { continue };
            let ii = mech.island_of[row.coefs[0].0];
            let driven = mech.islands[ii].driven;
            let all: Vec<usize> = (0..mech.islands.len()).collect();
            mech.solve_islands(Some(&all));
            let implied: f64 = row.coefs.iter().map(|&(k, c)| c * mech.qd[k]).sum();
            if driven && mech.islands[ii].state == IslandState::Moving {
                mech.drivers.push(Driver { speed: implied + 1.0, ..d });
                mech.rebuild_islands();
                mech.solve_islands(Some(&all));
                let jj = mech.island_of[row.coefs[0].0];
                if mech.islands[jj].state == IslandState::Jammed {
                    continue; // a follower
                }
            }
            self.leads.push(i);
        }
        self.u = self.leads.iter().map(|i| old.iter().find(|(j, _)| j == i).map_or(0.0, |&(_, u)| u)).collect();
        self.set_drivers(mech);
        self.islands = self.motor_islands(mech);
        self.prepared = true;
    }

    /// The island of each motor's driver row now.
    fn motor_islands(&self, mech: &Mechanism) -> Vec<Option<usize>> {
        self.drivers.iter().map(|d| d.and_then(|d| mech.driver_row(&d)).map(|r| mech.island_of[r.coefs[0].0])).collect()
    }

    /// The leads' drivers at `self.u`, after the other drivers.
    fn set_drivers(&self, mech: &mut Mechanism) {
        mech.drivers = self.others.clone();
        mech.drivers.extend(self.leads.iter().zip(&self.u).map(|(&i, &u)| Driver { speed: u, ..self.drivers[i].unwrap() }));
        mech.rebuild_islands();
    }

    /// Whether the mechanism still has the drivers [`MotorDynamics::prepare`] gave it (the user
    /// may have run the motors or set a driver since).
    fn in_place(&self, mech: &Mechanism) -> bool {
        self.drivers.len() == mech.motors.len()
            && mech.drivers.len() == self.others.len() + self.leads.len()
            && mech
                .drivers
                .iter()
                .zip(self.others.iter().map(|d| d.body).chain(self.leads.iter().map(|&i| mech.motors[i].output)))
                .all(|(d, b)| d.body == b)
    }

    /// Motor `i`'s output speed against its housing from the current `q̇`.
    fn motor_speed(&self, mech: &Mechanism, i: usize) -> f64 {
        self.drivers[i].and_then(|d| mech.driver_row(&d)).map_or(0.0, |r| r.coefs.iter().map(|&(k, c)| c * mech.qd[k]).sum())
    }

    /// Body `b`'s centre of mass now (model LDU).
    fn com(&self, mech: &Mechanism, b: usize) -> DVec3 {
        mech.poses[b].transform_point3(self.masses[b].com)
    }

    /// Speeds per unit speed of lead `k` (the others at rest), and whether the solver let it move.
    fn sensitivity(&self, mech: &mut Mechanism, k: usize, sign: f64, islands: &[usize], forces: &[ExtForce]) -> (Sensitivity, bool) {
        let base = mech.drivers.len() - self.leads.len();
        for j in 0..self.leads.len() {
            mech.drivers[base + j].speed = if j == k { sign } else { 0.0 };
        }
        mech.solve_islands(Some(islands));
        // Per unit lead speed nothing outside the leads' islands moves: other coordinates hold
        // the last step's speeds (a free pin hung level, turning against the beam it sits in,
        // whose friction would really carry it round).
        let mut solved = vec![false; mech.islands.len()];
        for &ii in islands {
            solved[ii] = true;
        }
        for (c, qd) in mech.qd.iter_mut().enumerate() {
            if !solved[mech.island_of[c]] {
                *qd = 0.0;
            }
        }
        let ii = self.drivers[self.leads[k]].and_then(|d| mech.driver_row(&d)).map(|r| mech.island_of[r.coefs[0].0]);
        let free = ii.is_some_and(|ii| mech.islands[ii].state == IslandState::Moving);
        let mut s = Sensitivity::default();
        if free {
            let mut moved: Vec<BodyId> = islands.iter().flat_map(|&ii| mech.islands[ii].moved_bodies.iter().copied()).collect();
            moved.sort_unstable();
            moved.dedup();
            for b in moved {
                if !self.masses.get(b as usize).is_some_and(|m| m.mass_kg > 0.0 || m.inertia != DMat3::ZERO) {
                    continue;
                }
                let w = mech.angular_velocity(b) * sign;
                let v = mech.point_velocity(b, self.com(mech, b as usize)) * LDU_M * sign;
                s.bodies.push((b, w, v));
            }
            s.motors = (0..self.drivers.len()).map(|i| self.motor_speed(mech, i) * sign).collect();
            s.forces = forces.iter().map(|f| mech.point_velocity(f.body, f.point) * LDU_M * sign).collect();
            if self.losses.springs.is_some() {
                s.springs = (0..mech.springs.len()).map(|si| mech.spring_speed(si) * LDU_M * sign).collect();
            }
            let l = &self.losses;
            if l.joint_drag > 0.0 {
                for &(a, b, axis) in &l.friction_joints {
                    let w = mech.angular_velocity(a) - mech.angular_velocity(b);
                    s.drag += l.joint_drag * w.dot(mech.poses[a as usize].matrix3 * axis).abs();
                }
            }
            if l.bushing_drag > 0.0 {
                for &ii in islands {
                    for &k in &mech.islands[ii].coords {
                        let body = &mech.bodies[mech.coord_body[k] as usize];
                        if body.axis.is_some() && body.coord == Some(k) {
                            s.drag += l.bushing_drag * mech.qd[k].abs();
                        }
                    }
                }
            }
        } else {
            s.motors = vec![0.0; self.drivers.len()];
            s.forces = vec![DVec3::ZERO; forces.len()];
            s.springs = vec![0.0; if self.losses.springs.is_some() { mech.springs.len() } else { 0 }];
        }
        (s, free)
    }

    /// Makes slip (`Mechanism::hold_slip`) each slip clutch in `islands` whose torque would pass
    /// `Mechanism::clutch_torque`: per lead, the load the clutch carries (what gravity and outside
    /// forces take from the lead's power with it gripping, less what they take with it slipping)
    /// over how fast the clutch gear turns.
    fn slip_clutches(&self, mech: &mut Mechanism, islands: &[usize], inputs: &DynInputs) {
        mech.hold_slip = vec![false; mech.couplings.len()];
        let Some(limit) = mech.clutch_torque else { return };
        let clutches: Vec<usize> =
            islands.iter().flat_map(|&ii| mech.islands[ii].couplings.iter().copied()).filter(|&ci| mech.couplings[ci].clutch).collect();
        if clutches.is_empty() {
            return;
        }
        let weighs: Vec<bool> = (0..mech.bodies.len() as BodyId).map(|b| mech.weighs(b)).collect();
        let load = |s: &Sensitivity| -> f64 {
            let g: f64 = s
                .bodies
                .iter()
                .map(|&(b, _, v)| if weighs[b as usize] { self.masses[b as usize].mass_kg * inputs.gravity.dot(v) } else { 0.0 })
                .sum();
            g + inputs.forces.iter().zip(&s.forces).map(|(f, v)| f.force.dot(*v)).sum::<f64>()
        };
        let mut slip = vec![false; mech.couplings.len()];
        for k in 0..self.leads.len() {
            // With every clutch gripping (the same whichever clutch is tried next: once per lead).
            let (grip, free) = self.sensitivity(mech, k, 1.0, islands, inputs.forces);
            if !free {
                continue;
            }
            let turns: Vec<f64> = clutches
                .iter()
                .map(|&ci| {
                    let c = &mech.couplings[ci];
                    mech.angular_velocity(c.b).dot(mech.poses[c.b as usize].matrix3 * c.b_axis)
                })
                .collect();
            for (&ci, &turn) in clutches.iter().zip(&turns) {
                mech.hold_slip[ci] = true;
                let (slipping, _) = self.sensitivity(mech, k, 1.0, islands, inputs.forces);
                mech.hold_slip[ci] = false;
                if turn.abs() > 1e-9 && ((load(&grip) - load(&slipping)) / turn).abs() > limit {
                    slip[ci] = true;
                }
            }
        }
        mech.hold_slip = slip;
    }

    /// Each body's path efficiency from `start` through the active meshes: forward (power from
    /// `start` to the body) and back (from the body to `start`, none through a worm from its
    /// wheel). Bodies no mesh reaches take their tree parent's, else 1.
    fn path_eta(&self, mech: &Mechanism, start: BodyId) -> Vec<(f64, f64)> {
        let n = mech.bodies.len();
        let mut edges: Vec<Coupling> = mech.couplings.clone();
        for s in &mech.swings {
            if let SwingState::Engaged(d) = s.state
                && let Some(t) = &s.targets[crate::swing::slot(d)]
            {
                edges.push(t.coupling);
            }
        }
        let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
        for (e, c) in edges.iter().enumerate() {
            adj[c.a as usize].push(e);
            adj[c.b as usize].push(e);
        }
        let mut eta: Vec<Option<(f64, f64)>> = vec![None; n];
        eta[start as usize] = Some((1.0, 1.0));
        let mut queue = VecDeque::from([start]);
        while let Some(b) = queue.pop_front() {
            let (f, bk) = eta[b as usize].unwrap_or((1.0, 1.0));
            for &e in &adj[b as usize] {
                let c = &edges[e];
                let other = if c.a == b { c.b } else { c.a };
                if eta[other as usize].is_some() {
                    continue;
                }
                let k = self.losses.mesh_eta.get(c.mesh).copied().unwrap_or(1.0);
                // From the worm (`a`) to its wheel: the wheel cannot drive back.
                let back = if c.worm && c.a == b { 0.0 } else { k };
                let fwd = if c.worm && c.b == b { MIN_ETA } else { k };
                eta[other as usize] = Some(((f * fwd).max(MIN_ETA), bk * back));
                queue.push_back(other);
            }
        }
        // Bodies hanging on a reached body (a crank's rod, a gear's axle-mate) share its path.
        let mut out = vec![(1.0, 1.0); n];
        for (b, o) in out.iter_mut().enumerate() {
            let mut x = b;
            *o = loop {
                if let Some(e) = eta[x] {
                    break e;
                }
                match mech.bodies[x].parent {
                    Some(p) => x = p as usize,
                    None => break (1.0, 1.0),
                }
            };
        }
        out
    }
}

/// Adds the mesh loss of a generalized force `q` on a lead (path efficiencies `fwd`, `back`) to
/// the Coulomb terms for moving forward and backward: a load the motion works against costs
/// `|q|/η` (the loss is the excess), one that helps the motion gives only `|q|·η_back`.
fn mesh_loss(q: f64, (fwd, back): (f64, f64), plus: &mut f64, minus: &mut f64) {
    let (against, helping) = (q.abs() * (1.0 / fwd - 1.0), q.abs() * (1.0 - back));
    if q < 0.0 {
        *plus += against;
        *minus += helping;
    } else {
        *plus += helping;
        *minus += against;
    }
}

impl Engine for MotorDynamics {
    fn step(&mut self, mech: &mut Mechanism, inputs: &DynInputs, dt: f64) -> DynReport {
        let _t = crate::timing::scope(crate::timing::Stage::Dynamics);
        if !self.prepared || !self.in_place(mech) || self.motor_islands(mech) != self.islands {
            self.prepare(mech);
        }
        let n = self.leads.len();
        let drive = |i: usize| inputs.motors.get(i).copied().unwrap_or(MotorDrive::FREE);
        let islands: Vec<usize> = {
            let mut v: Vec<usize> = self.leads.iter().filter_map(|&i| self.islands[i]).collect();
            v.sort_unstable();
            v.dedup();
            v
        };
        // Slip clutches the load would turn against their rating slip this step.
        self.slip_clutches(mech, &islands, inputs);
        // Sensitivities: a lead the solver will not move one way is tried the other way.
        let mut sens: Vec<Sensitivity> = Vec::with_capacity(n);
        let mut blocked: Vec<Option<f64>> = vec![None; n]; // Some(sign) of the blocked direction; Some(0) both
        for (k, blocked) in blocked.iter_mut().enumerate() {
            let (s, free) = self.sensitivity(mech, k, 1.0, &islands, inputs.forces);
            if free {
                sens.push(s);
                continue;
            }
            let (s, free) = self.sensitivity(mech, k, -1.0, &islands, inputs.forces);
            *blocked = Some(if free { 1.0 } else { 0.0 });
            sens.push(s);
        }
        // The reduced matrices.
        let mut a = vec![vec![0.0; n]; n];
        let mut mass = vec![vec![0.0; n]; n];
        let mut b = vec![0.0; n];
        // Coulomb torques on each lead moving forward and backward: the motors' friction, and
        // mesh and joint losses (apart, for the report).
        let mut motor_friction = vec![0.0; n];
        let (mut loss_plus, mut loss_minus) = (vec![0.0; n], vec![0.0; n]);
        let any_loss = self.losses != Losses::default();
        for k in 0..n {
            for l in 0..n {
                let mut m_kl = 0.0;
                // Free leads' sensitivities list the same bodies (every lead island's moving
                // bodies with mass); a held lead's lists none.
                for (&(bk, wk, vk), &(_, wl, vl)) in sens[k].bodies.iter().zip(&sens[l].bodies) {
                    let bm = &self.masses[bk as usize];
                    let rot = mech.poses[bk as usize].matrix3;
                    let i_w = rot * bm.inertia * rot.transpose();
                    m_kl += bm.mass_kg * vk.dot(vl) + wk.dot(i_w * wl);
                }
                let mut c_kl = 0.0;
                if let Some(rate) = self.losses.springs {
                    c_kl += mech
                        .springs
                        .iter()
                        .zip(sens[k].springs.iter().zip(&sens[l].springs))
                        .map(|(sp, (a, b))| sp.rate.unwrap_or(rate).1 * a * b)
                        .sum::<f64>();
                }
                for i in 0..mech.motors.len() {
                    let d = drive(i);
                    let (wk, wl) = (sens[k].motors[i], sens[l].motors[i]);
                    m_kl += d.rotor_inertia * wk * wl;
                    c_kl += d.slope * wk * wl;
                }
                if k == l {
                    m_kl = m_kl.max(MIN_INERTIA);
                }
                mass[k][l] = m_kl;
                a[k][l] = m_kl + dt * c_kl;
            }
            // Each motor's line is the caller's, linearized at the motor's present speed. Every
            // term but the lead's own motor passes meshes on its way to the lead.
            let eta = if any_loss { self.path_eta(mech, mech.motors[self.leads[k]].output) } else { Vec::new() };
            let eta_at = |b: BodyId| eta.get(b as usize).copied().unwrap_or((1.0, 1.0));
            let (lp, lm) = (&mut loss_plus[k], &mut loss_minus[k]);
            let mut q = 0.0;
            for i in 0..mech.motors.len() {
                let qi = drive(i).torque0 * sens[k].motors[i];
                q += qi;
                if any_loss && i != self.leads[k] {
                    mesh_loss(qi, eta_at(mech.motors[i].output), lp, lm);
                }
            }
            for &(bk, _, vk) in &sens[k].bodies {
                let qb = if mech.weighs(bk) { self.masses[bk as usize].mass_kg * inputs.gravity.dot(vk) } else { 0.0 };
                q += qb;
                if any_loss {
                    mesh_loss(qb, eta_at(bk), lp, lm);
                }
            }
            for (f, v) in inputs.forces.iter().zip(&sens[k].forces) {
                let qf = f.force.dot(*v);
                q += qf;
                if any_loss {
                    mesh_loss(qf, eta_at(f.body), lp, lm);
                }
            }
            // Springs pull towards their rest length (their damping is in the matrix).
            if let Some(shock) = self.losses.springs {
                for (si, (sp, rate)) in mech.springs.iter().zip(&sens[k].springs).enumerate() {
                    q -= sp.rate.unwrap_or(shock).0 * sp.stretch(mech.spring_length(si)) * LDU_M * rate;
                    q += sp.push * rate;
                }
            }
            *lp += sens[k].drag;
            *lm += sens[k].drag;
            b[k] = q;
            motor_friction[k] = (0..mech.motors.len()).map(|i| drive(i).friction * sens[k].motors[i].abs()).sum();
        }
        let plus: Vec<f64> = (0..n).map(|k| motor_friction[k] + loss_plus[k]).collect();
        let minus: Vec<f64> = (0..n).map(|k| motor_friction[k] + loss_minus[k]).collect();
        let rhs: Vec<f64> = (0..n).map(|k| (0..n).map(|l| mass[k][l] * self.u[l]).sum::<f64>() + dt * b[k]).collect();
        // Active set: leads blocked both ways are held; leads blocked one way are held when they
        // would move that way.
        let mut held: Vec<bool> = blocked.iter().map(|x| *x == Some(0.0)).collect();
        let mut u = vec![0.0; n];
        for _ in 0..=n {
            u = solve_held(&a, &rhs, &held);
            coulomb_pass(&a, &rhs, &held, (&plus, &minus), dt, &mut u);
            let mut changed = false;
            for k in 0..n {
                if let Some(s) = blocked[k]
                    && !held[k]
                    && s != 0.0
                    && u[k] * s > 0.0
                {
                    held[k] = true;
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        self.u = u;
        // Kinetic energy at the new speeds (with this step's matrix).
        let kinetic = 0.5 * (0..n).map(|k| (0..n).map(|l| self.u[k] * mass[k][l] * self.u[l]).sum::<f64>()).sum::<f64>();
        let force_power: f64 =
            (0..n).map(|k| self.u[k] * inputs.forces.iter().zip(&sens[k].forces).map(|(f, v)| f.force.dot(*v)).sum::<f64>()).sum();
        // A held lead keeps pushing the way it is blocked, at a token speed, so the solver goes on
        // reporting the jam, binding or limit that holds it (and does not move it).
        let base = mech.drivers.len() - n;
        for k in 0..n {
            mech.drivers[base + k].speed = if held[k] {
                PUSH * match blocked[k] {
                    Some(s) if s != 0.0 => s,
                    _ => drive(self.leads[k]).torque0.signum(),
                }
            } else {
                self.u[k]
            };
        }
        mech.step(dt);
        // A lead whose island stopped during the step (a limit, a stop, a jam) is at rest.
        for (k, &i) in self.leads.iter().enumerate() {
            let ii = self.drivers[i].and_then(|d| mech.driver_row(&d)).map(|r| mech.island_of[r.coefs[0].0]);
            if !ii.is_some_and(|ii| mech.islands[ii].state == IslandState::Moving) {
                self.u[k] = 0.0;
            }
        }
        let loss = (0..n).map(|k| self.u[k].abs() * if self.u[k] > 0.0 { loss_plus[k] } else { loss_minus[k] }).sum::<f64>() * dt;
        let mut out = DynReport { kinetic, loss, ..DynReport::default() };
        for i in 0..mech.motors.len() {
            let d = drive(i);
            let w = self.motor_speed(mech, i);
            let t = d.torque(w);
            out.motor_omega.push(w);
            out.motor_torque.push(t);
            out.stalled.push(w.abs() < STALL_SPEED && d.torque0.abs() > d.friction);
            out.work_in += t * w * dt;
        }
        out.work_in += force_power * dt;
        for (bi, m) in self.masses.iter().enumerate().take(mech.bodies.len()) {
            if m.mass_kg > 0.0 && mech.weighs(bi as BodyId) {
                out.potential -= m.mass_kg * inputs.gravity.dot(self.com(mech, bi) * LDU_M);
            }
        }
        if let Some(shock) = self.losses.springs {
            for (si, sp) in mech.springs.iter().enumerate() {
                let d = sp.stretch(mech.spring_length(si));
                out.potential += 0.5 * sp.rate.unwrap_or(shock).0 * (d * LDU_M).powi(2);
            }
        }
        out
    }
}

/// Coulomb friction on the leads by projected Gauss–Seidel from the frictionless `u`: each free
/// lead's friction (`plus` moving forward, `minus` backward, N·m) opposes what the rest of its
/// row would do, and holds it at rest when that is less (static friction, S06 §3).
fn coulomb_pass(a: &[Vec<f64>], rhs: &[f64], held: &[bool], (plus, minus): (&[f64], &[f64]), dt: f64, u: &mut [f64]) {
    if plus.iter().chain(minus).all(|&c| c == 0.0) {
        return;
    }
    for _ in 0..20 {
        for k in 0..u.len() {
            if held[k] {
                continue;
            }
            let r = rhs[k] - (0..u.len()).filter(|&l| l != k).map(|l| a[k][l] * u[l]).sum::<f64>();
            u[k] = if r > dt * plus[k] {
                (r - dt * plus[k]) / a[k][k]
            } else if r < -dt * minus[k] {
                (r + dt * minus[k]) / a[k][k]
            } else {
                0.0
            };
        }
    }
}

/// Solves `a·x = rhs` with the `held` unknowns fixed at 0 (Gaussian elimination with partial
/// pivoting on the rest; n is the number of leads, a handful).
fn solve_held(a: &[Vec<f64>], rhs: &[f64], held: &[bool]) -> Vec<f64> {
    let free: Vec<usize> = (0..rhs.len()).filter(|&k| !held[k]).collect();
    let m = free.len();
    let mut x = vec![0.0; rhs.len()];
    if m == 0 {
        return x;
    }
    let mut g: Vec<Vec<f64>> = free.iter().map(|&r| free.iter().map(|&c| a[r][c]).chain(std::iter::once(rhs[r])).collect()).collect();
    for col in 0..m {
        let p = (col..m).max_by(|&i, &j| g[i][col].abs().total_cmp(&g[j][col].abs())).unwrap_or(col);
        g.swap(col, p);
        let d = g[col][col];
        if d.abs() < 1e-300 {
            continue;
        }
        let pivot = g[col].clone();
        for (r, row) in g.iter_mut().enumerate() {
            let f = row[col] / d;
            if r != col && f != 0.0 {
                for (x, p) in row[col..].iter_mut().zip(&pivot[col..]) {
                    *x -= f * p;
                }
            }
        }
    }
    for (i, &k) in free.iter().enumerate() {
        let d = g[i][i];
        x[k] = if d.abs() < 1e-300 { 0.0 } else { g[i][m] / d };
    }
    x
}
