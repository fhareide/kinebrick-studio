//! Gears pressed into mesh (a tensioner, a gear on a sprung lever, a gear dropped in by its
//! weight): two parallel spur gears on bodies that can move towards each other, modelled apart.
//!
//! - **Found** at build: parallel spur-capable gears whose faces overlap axially and whose centres
//!   are a little further apart than they mesh at ([`REACH`]), on two bodies some joint moves
//!   towards or away from each other. Pairs modelled in mesh are ordinary couplings already.
//! - **A one-sided limit** ([`crate::LimitOn::Press`]) keeps their centres at least the mesh
//!   distance apart: the teeth stop each other. A spring, a weight or a drive presses one gear up
//!   to the other and it stays there; moving apart is free.
//! - **While pressed** (within [`ENGAGED`] of the mesh distance) their Willis row is on, like a
//!   gear over a rack's teeth: the gears turn together at the tooth ratio. Pulled apart they turn
//!   freely again. The phase is not checked: pressed together, the teeth find a gap.

use crate::limits::{Limit, LimitOn, LimitSource};
use crate::solve::{Row, add};
use crate::{Coupling, Mechanism};
use glam::DVec3;
use kb_connect::{ConnectivityGraph, Line3, PartInst};

/// How much further apart than their mesh distance two gears may be modelled and still count
/// (LDU): two studs, well past a lever's swing in a tensioner.
pub const REACH: f64 = 40.0;
/// Within this of the mesh distance (LDU) the gears are in mesh. Well above what the step's
/// clamp at the limit leaves, well below a tooth's depth.
pub const ENGAGED: f64 = 0.1;
/// Gears modelled closer than this past their mesh distance (LDU) are the connectivity graph's
/// meshes (its tolerance), not ours.
const MESHED: f64 = 1.0;

/// Two gears that mesh when pressed together.
#[derive(Debug, Clone)]
pub struct PressMesh {
    /// Graph part and feature of each gear (of `coupling.a`, of `coupling.b`).
    pub gears: [(u32, u32); 2],
    /// Their row while in mesh: bodies, axis lines through the gear centres (rest coordinates),
    /// ratio and carrier.
    pub coupling: Coupling,
    /// Centre distance at mesh: the pitch radii added (LDU).
    pub dist: f64,
}

impl Mechanism {
    /// The two gear centres now and gear `a`'s axis (world).
    fn press_world(&self, pi: usize) -> (DVec3, DVec3, DVec3) {
        let c = &self.presses[pi].coupling;
        let (pa, pb) = (&self.poses[c.a as usize], &self.poses[c.b as usize]);
        (pa.transform_point3(c.a_line.point), pb.transform_point3(c.b_line.point), (pa.matrix3 * c.a_axis).normalize_or_zero())
    }

    /// How far press mesh `pi`'s centres are past the mesh distance (LDU; 0 in mesh).
    pub fn press_gap(&self, pi: usize) -> f64 {
        let (a, b, axis) = self.press_world(pi);
        (b - a).reject_from(axis).length() - self.presses[pi].dist
    }

    /// Press mesh `pi`'s gears are pressed together now: they turn together.
    pub fn press_engaged(&self, pi: usize) -> bool {
        self.press_gap(pi) <= ENGAGED
    }

    /// Press mesh `pi`'s limit row: how fast the centre distance grows per unit of each
    /// coordinate.
    pub(crate) fn press_row(&self, pi: usize) -> Row {
        let (a, b, axis) = self.press_world(pi);
        let u = (b - a).reject_from(axis).normalize_or_zero();
        let c = &self.presses[pi].coupling;
        let mut coefs: Vec<(usize, f64)> = Vec::new();
        for (sign, body, x) in [(1.0, c.b, b), (-1.0, c.a, a)] {
            for (k, v) in self.point_jacobian(body, x) {
                add(&mut coefs, k, sign * u.dot(v));
            }
        }
        coefs.retain(|(_, v)| v.abs() > 1e-12);
        Row { coefs, rhs: 0.0 }
    }

    /// The coordinates press mesh `pi` ties together (for islands): its distance's, and both
    /// gears' turning.
    pub(crate) fn press_coords(&self, pi: usize) -> Vec<usize> {
        let mut ks: Vec<usize> = self.press_row(pi).coefs.iter().map(|&(k, _)| k).collect();
        ks.extend(self.gear_row(&self.presses[pi].coupling).coefs.iter().map(|&(k, _)| k));
        ks.sort_unstable();
        ks.dedup();
        ks
    }

    /// The Willis rows of the press meshes in mesh now whose gears turn in island `ii`.
    pub(crate) fn press_rows(&self, ii: usize) -> Vec<Row> {
        let coords = &self.islands[ii].coords;
        (0..self.presses.len())
            .filter(|&pi| self.press_engaged(pi))
            .map(|pi| self.gear_row(&self.presses[pi].coupling))
            .filter(|r| r.coefs.iter().any(|(k, _)| coords.contains(k)))
            .collect()
    }
}

/// Finds the gear pairs that mesh when pressed together, and adds each one's limit.
pub(crate) fn detect(m: &mut Mechanism, graph: &ConnectivityGraph, parts: &[PartInst]) {
    let gears = kb_connect::world_gears(parts);
    // Gears a swing arm carries (every gear on its planet's axle: a double gear), drives it by or
    // swings to: the swing decides when they mesh.
    let swung_bodies: Vec<crate::BodyId> =
        m.swings.iter().flat_map(|s| [s.arm, s.sun, s.planet].into_iter().chain(s.partners.iter().copied())).collect();
    let swung: Vec<(u32, u32)> = m.swings.iter().flat_map(|s| s.targets.iter().flatten().map(|t| t.gear)).collect();
    let meshed = |a: (u32, u32), b: (u32, u32)| graph.meshes.iter().any(|x| (x.a == a && x.b == b) || (x.a == b && x.b == a));
    for (i, ga) in gears.iter().enumerate() {
        for gb in &gears[i + 1..] {
            let (a, b) = (graph.cluster_of[ga.part as usize], graph.cluster_of[gb.part as usize]);
            let (ka, kb) = ((ga.part, ga.feat), (gb.part, gb.feat));
            if a == b || !ga.spur_capable() || !gb.spur_capable() || ga.axis.dot(gb.axis).abs() < 0.9994 {
                continue;
            }
            if swung_bodies.contains(&a) || swung_bodies.contains(&b) || swung.contains(&ka) || swung.contains(&kb) || meshed(ka, kb) {
                continue;
            }
            let delta = gb.center - ga.center;
            if delta.dot(ga.axis).abs() > (ga.width + gb.width) * 0.5 - 0.5 {
                continue;
            }
            let dist = ga.radius + gb.radius;
            let gap = delta.reject_from(ga.axis).length() - dist;
            if !(MESHED..=REACH).contains(&gap) {
                continue;
            }
            let (a_line, b_line) = (Line3 { point: ga.center, dir: ga.axis }, Line3 { point: gb.center, dir: gb.axis });
            let (carrier, carrier_exact) = crate::find_carrier(&m.bodies, &m.closures, a, &a_line, b, &b_line);
            let pi = m.presses.len();
            m.presses.push(PressMesh {
                gears: [ka, kb],
                coupling: Coupling {
                    mesh: usize::MAX,
                    a,
                    b,
                    a_axis: ga.axis,
                    b_axis: gb.axis,
                    a_line,
                    b_line,
                    ratio: -f64::from(ga.teeth) / f64::from(gb.teeth) * ga.axis.dot(gb.axis).signum(),
                    carrier,
                    carrier_exact,
                    worm: false,
                    clutch: false,
                },
                dist,
            });
            // Nothing moves them towards each other: they never meet.
            if m.press_row(pi).coefs.is_empty() {
                m.presses.pop();
                continue;
            }
            // For messages: the gear that moves, stopped by the other one's teeth.
            let (body, other) = if a == m.ground { (b, ga.part) } else { (a, gb.part) };
            m.limits.push(Limit {
                on: LimitOn::Press(pi),
                lo: 0.0,
                hi: f64::INFINITY,
                source: (LimitSource::Teeth(other), LimitSource::Teeth(other)),
                body,
            });
        }
    }
}
