//! Island reports and jam explanations (S05 §6).

use crate::{BodyId, Mechanism};
use std::collections::{HashMap, VecDeque};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum IslandState {
    /// Not driven: holds still (kinematic mode).
    #[default]
    Idle,
    /// Driven and turning.
    Moving,
    /// The gear couplings leave no freedom at all: the train cannot turn.
    Locked,
    /// Driven, but the drivers contradict the couplings.
    Jammed,
    /// A linkage that cannot move: its bars form a rigid shape, or it reached a position it
    /// cannot pass (a dead point / binding).
    Bound,
    /// Driven into a joint limit (the end of a slide) or against a part it touches: it holds
    /// there.
    AtLimit,
}

/// A group of coordinates linked by gear meshes (and drivers).
#[derive(Debug, Clone, Default)]
pub struct IslandReport {
    pub coords: Vec<usize>,
    /// Indices into [`Mechanism::couplings`].
    pub couplings: Vec<usize>,
    /// Indices into [`Mechanism::racks`].
    pub racks: Vec<usize>,
    /// Indices into [`Mechanism::closures`].
    pub closures: Vec<usize>,
    /// Indices into [`Mechanism::swings`] of the swing gears whose arms are in this island.
    pub swings: Vec<usize>,
    /// Indices into [`Mechanism::shifts`] of the driving rings whose engaged lock is in this island.
    pub shifts: Vec<usize>,
    /// Indices into [`Mechanism::sliding`] of the engaged sliding meshes in this island.
    pub sliding: Vec<usize>,
    /// Degrees of freedom left by the couplings alone.
    pub free_dof: usize,
    pub driven: bool,
    pub state: IslandState,
    /// For locked trains: a loop of couplings (indices into `couplings`) whose ratios disagree.
    pub conflict: Option<Vec<usize>>,
    /// Relative residual of the last velocity solve (0 when consistent).
    pub velocity_residual: f64,
    /// Largest loop-closure mismatch after the last projection (LDU).
    pub loop_error: f64,
    /// Indices into [`Mechanism::limits`] of this island's limits.
    pub limits: Vec<usize>,
    /// The limits that stopped it (state `AtLimit`).
    pub at_limit: Vec<usize>,
    /// Indices into [`Mechanism::stops`] of the contact stops on this island's bodies.
    pub stops: Vec<usize>,
    /// The contact stops holding it in the last solve (those that stopped it, when `AtLimit`).
    pub at_stop: Vec<usize>,
    /// Indices into [`crate::Mechanism::screws`] of this island's linear actuators.
    pub screws: Vec<usize>,
    /// Indices into [`crate::Mechanism::cams`] of this island's cams.
    pub cams: Vec<usize>,
    /// Bodies moved by this island's coordinates (for the least-motion choice of free motion).
    pub moved_bodies: Vec<crate::BodyId>,
}

/// Finds a loop of gear couplings whose ratio product is inconsistent.
///
/// Speeds are propagated breadth-first through the island's couplings (each body's speed about
/// its own joint axis); a coupling that disagrees with the propagated speeds closes a bad loop.
/// This is exact for gears on axes fixed in a common carrier, the common case; other islands
/// return `None`.
pub(crate) fn find_conflict(m: &Mechanism, island: usize) -> Option<Vec<usize>> {
    let isl = &m.islands[island];
    // Speed of a body about its joint axis per unit speed about each gear axis it carries.
    let sign = |body: BodyId, gear_axis: glam::DVec3| -> Option<f64> {
        let axis = m.bodies[body as usize].axis?;
        let d = axis.dir.dot(gear_axis);
        (d.abs() > 0.999).then_some(d.signum())
    };
    // body -> [(other body, factor: q̇_other = factor · q̇_body, coupling)]
    let mut adj: HashMap<BodyId, Vec<(BodyId, f64, usize)>> = HashMap::new();
    for &ci in &isl.couplings {
        let c = &m.couplings[ci];
        if c.carrier != m.bodies[c.a as usize].parent || c.carrier != m.bodies[c.b as usize].parent {
            return None; // not a simple fixed-axis pair
        }
        let (sa, sb) = (sign(c.a, c.a_axis)?, sign(c.b, c.b_axis)?);
        let f = c.ratio * sa / sb;
        adj.entry(c.a).or_default().push((c.b, f, ci));
        adj.entry(c.b).or_default().push((c.a, 1.0 / f, ci));
    }
    let start = *adj.keys().min()?;
    let mut speed: HashMap<BodyId, f64> = HashMap::from([(start, 1.0)]);
    let mut via: HashMap<BodyId, (BodyId, usize)> = HashMap::new();
    let mut queue = VecDeque::from([start]);
    while let Some(b) = queue.pop_front() {
        let sb = speed[&b];
        for &(o, f, ci) in &adj[&b] {
            match speed.get(&o) {
                None => {
                    speed.insert(o, sb * f);
                    via.insert(o, (b, ci));
                    queue.push_back(o);
                }
                Some(&so) if (so - sb * f).abs() > 1e-6 * so.abs().max(1.0) => {
                    // Loop: path from start to b, the offending coupling, back from o to start.
                    let trail = |mut x: BodyId| {
                        let mut v = Vec::new();
                        while let Some(&(p, c)) = via.get(&x) {
                            v.push(c);
                            x = p;
                        }
                        v
                    };
                    let (mut pb, po) = (trail(b), trail(o));
                    pb.retain(|c| !po.contains(c));
                    let mut po2: Vec<usize> = trail(o).into_iter().filter(|c| !trail(b).contains(c)).collect();
                    po2.reverse();
                    let mut cycle = pb;
                    cycle.reverse();
                    cycle.push(ci);
                    cycle.extend(po2);
                    return Some(cycle);
                }
                _ => {}
            }
        }
    }
    None
}
