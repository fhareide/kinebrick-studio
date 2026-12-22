//! Static torque readout (plan: `docs/plans/static-torque.md`), ahead of P6 dynamics (S06).
//!
//! Quasi-static virtual work over the kinematic solve: power in equals power out, so a shaft
//! turning at `ω_b` carries `T_s · ω_s · η / ω_b` from a source of torque `T_s` at speed `ω_s`,
//! with `η` the product of the mesh efficiencies on the power path. Each shaft gets the source's
//! **whole** output (an upper bound: what it carries when everything past it jams), which is the
//! number that matters for strain. Linkages, loads and inertia are not covered.

use crate::{BodyId, Coupling, Mechanism, SwingState};
use kb_connect::{ConnectivityGraph, JointKind, MeshKind, PartInst};
use kb_partdata::FeatureR;
use kb_partdata::torque::{LimitKind, TorqueTable};
use std::collections::VecDeque;

/// Below this (rad/s) a body counts as still.
const STILL: f64 = 1e-9;

/// The ideal torque on a shaft turning at `w_out` when `t_in` drives at `w_in` (virtual work).
pub fn ideal_torque(t_in: f64, w_in: f64, w_out: f64) -> f64 {
    t_in * w_in.abs() / w_out.abs()
}

/// The torque out of a mesh (or a path) of efficiency `eta`.
pub fn through(t_in: f64, w_in: f64, w_out: f64, eta: f64) -> f64 {
    ideal_torque(t_in, w_in, w_out) * eta
}

/// A torque put into the mechanism: a motor's output, or a test driver.
#[derive(Debug, Clone, PartialEq)]
pub struct TorqueSource {
    pub body: BodyId,
    /// Worst case: the motor's stall torque (N·cm).
    pub stall_ncm: f64,
    /// A typical running torque (N·cm): the motor's loaded point.
    pub working_ncm: f64,
    pub label: String,
}

/// How a shaft's torque compares with the limit of a part on it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Strain {
    Ok,
    /// Between the part's low and high limit: may slip, skip or break.
    Near,
    /// Above the high limit.
    Over,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ShaftLimit {
    pub part: u32,
    pub name: String,
    pub kind: LimitKind,
    pub low_ncm: f64,
    pub high_ncm: f64,
    /// The limit is an estimate, not a measurement.
    pub estimate: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ShaftTorque {
    pub body: BodyId,
    pub rpm: f64,
    /// Meshes from the nearest source.
    pub meshes: usize,
    /// Product of the mesh efficiencies on the path from the source.
    pub eta: f64,
    /// At the sources' stall torque: without and with mesh losses.
    pub ideal_ncm: f64,
    pub stall_ncm: f64,
    /// At the sources' working torque, with losses.
    pub working_ncm: f64,
    /// The stall torque arriving, before a slip clutch on this shaft caps it.
    pub demand_ncm: f64,
    /// The shaft whose slip clutch caps this one's torque (itself, or one upstream).
    pub limited_by: Option<BodyId>,
    /// The weakest part limit on the shaft, and how the arriving stall and working torques
    /// compare with it.
    pub limit: Option<ShaftLimit>,
    pub strain: Strain,
    pub working_strain: Strain,
}

/// Power (N·cm·rad/s) one source passes on from a body.
#[derive(Debug, Clone, Copy)]
struct Passed {
    /// Product of the mesh efficiencies from the source.
    eta: f64,
    ideal: f64,
    stall: f64,
    work: f64,
    /// The shaft whose slip clutch capped it.
    from: Option<BodyId>,
    /// Meshes from the source.
    depth: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub struct MeshTorque {
    /// Index into [`Mechanism::couplings`], or `None` for an engaged swing gear's mesh.
    pub coupling: Option<usize>,
    pub kind: MeshKind,
    pub driver: BodyId,
    pub driven: BodyId,
    /// Teeth (worm: starts) on the driver's and the driven side, when known.
    pub teeth: (Option<u32>, Option<u32>),
    pub eta: f64,
    /// Stall torque on the driver shaft, and on the driven shaft without and with this mesh's loss.
    pub in_ncm: f64,
    pub ideal_out_ncm: f64,
    pub out_ncm: f64,
    /// A worm driven from its wheel: it self-locks, and nothing passes.
    pub self_locking: bool,
}

/// A turning joint on a friction pin or axle.
#[derive(Debug, Clone, PartialEq)]
pub struct FrictionJoint {
    pub a: BodyId,
    pub b: BodyId,
    pub rpm: f64,
    pub drag_ncm: f64,
    /// The drag as torque at the sources (power `drag · ω_rel` over the sources' speed).
    pub at_source_ncm: f64,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct TorqueReport {
    pub sources: Vec<TorqueSource>,
    pub shafts: Vec<ShaftTorque>,
    pub meshes: Vec<MeshTorque>,
    pub friction: Vec<FrictionJoint>,
}

/// The torque on every turning shaft and mesh reached from `sources`, from the mechanism's current
/// velocities (solve or step first). `stem` gives a part's LDraw stem, for the part limits.
pub fn analyse(
    mech: &Mechanism,
    graph: &ConnectivityGraph,
    parts: &[PartInst],
    table: &TorqueTable,
    sources: &[TorqueSource],
    stem: &dyn Fn(u32) -> String,
) -> TorqueReport {
    let n = mech.bodies.len();
    let speed = |b: BodyId| mech.angular_velocity(b).length();
    // Every active mesh: the couplings and the swing gears' engaged meshes.
    let mut edges: Vec<(Option<usize>, Coupling)> = mech.couplings.iter().copied().enumerate().map(|(i, c)| (Some(i), c)).collect();
    for s in &mech.swings {
        if let SwingState::Engaged(d) = s.state
            && let Some(t) = &s.targets[crate::swing::slot(d)]
        {
            edges.push((None, t.coupling));
        }
    }
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
    for (e, (_, c)) in edges.iter().enumerate() {
        adj[c.a as usize].push(e);
        adj[c.b as usize].push(e);
    }
    let kind_of = |c: &Coupling| graph.meshes.get(c.mesh).map_or(MeshKind::Spur, |m| m.kind);
    let eta_of = |k: MeshKind| {
        let e = &table.efficiency;
        match k {
            MeshKind::Spur => e.spur.eta,
            MeshKind::Bevel | MeshKind::Knob => e.bevel.eta,
            MeshKind::Worm => e.worm.eta,
            MeshKind::UJoint | MeshKind::Cv => e.ujoint.eta,
            MeshKind::Ratio | MeshKind::Friction => e.ratio.eta,
            MeshKind::Chain(_) => e.chain.eta,
            MeshKind::Clutch => 1.0,
        }
    };
    let feature = |c: &Coupling, side: usize| {
        let m = graph.meshes.get(c.mesh)?;
        let (p, f) = if side == 0 { m.a } else { m.b };
        parts.get(p as usize)?.data.features.get(f as usize)
    };
    let teeth = |c: &Coupling, side: usize| match feature(c, side)? {
        FeatureR::Gear { teeth, .. } => Some(*teeth),
        FeatureR::Worm { starts, .. } => Some(*starts),
        _ => None,
    };
    let is_worm = |c: &Coupling, side: usize| matches!(feature(c, side), Some(FeatureR::Worm { .. }));

    // The weakest part limit on each body, and the torque a slip clutch on it passes at most.
    let limits: Vec<Option<ShaftLimit>> = mech
        .bodies
        .iter()
        .map(|body| {
            body.parts
                .iter()
                .filter_map(|&p| {
                    table.limit(&stem(p)).map(|l| ShaftLimit {
                        part: p,
                        name: l.name.clone(),
                        kind: l.kind,
                        low_ncm: l.low_ncm,
                        high_ncm: l.high_ncm,
                        estimate: l.source == "estimate",
                    })
                })
                .min_by(|x, y| x.low_ncm.total_cmp(&y.low_ncm))
        })
        .collect();
    let slip_cap = |b: usize| match &limits[b] {
        Some(l) if l.kind == LimitKind::Slip => l.high_ncm * speed(b as BodyId),
        _ => f64::INFINITY,
    };

    // Per body, summed over the sources (powers in N·cm·rad/s): the stall and working power
    // arriving (before a slip clutch on the body), and what it passes on without losses, with
    // losses and at working torque.
    let (mut demand, mut demand_work) = (vec![0.0; n], vec![0.0; n]);
    let (mut p_ideal, mut p_stall, mut p_work) = (vec![0.0; n], vec![0.0; n], vec![0.0; n]);
    let mut hops = vec![usize::MAX; n];
    let mut path_eta = vec![0.0f64; n];
    let mut limited_by: Vec<Option<BodyId>> = vec![None; n];
    // Each mesh's driving side (first source to reach it), and whether it self-locks.
    let mut drive: Vec<Option<(BodyId, BodyId, bool)>> = vec![None; edges.len()];
    for s in sources {
        let ws = speed(s.body);
        if ws < STILL {
            continue;
        }
        // Per body reached: what it passes on (path η, ideal, stall and working power, the
        // slipping clutch upstream) and its depth in meshes.
        let mut at: Vec<Option<Passed>> = vec![None; n];
        let mut arrive = |b: usize, p: Passed, at: &mut Vec<Option<Passed>>| {
            let cap = slip_cap(b);
            demand[b] += p.stall;
            demand_work[b] += p.work;
            let from = if p.stall > cap { Some(b as BodyId) } else { p.from };
            let p = Passed { ideal: p.ideal.min(cap), stall: p.stall.min(cap), work: p.work.min(cap), from, ..p };
            p_ideal[b] += p.ideal;
            p_stall[b] += p.stall;
            p_work[b] += p.work;
            if p.depth < hops[b] {
                (hops[b], path_eta[b], limited_by[b]) = (p.depth, p.eta, p.from);
            }
            at[b] = Some(p);
        };
        let power = |t: f64| t * ws;
        let start =
            Passed { eta: 1.0, ideal: power(s.stall_ncm), stall: power(s.stall_ncm), work: power(s.working_ncm), from: None, depth: 0 };
        arrive(s.body as usize, start, &mut at);
        let mut queue = VecDeque::from([s.body]);
        while let Some(b) = queue.pop_front() {
            let Some(p) = at[b as usize] else { continue };
            for &e in &adj[b as usize] {
                let c = &edges[e].1;
                let (side, other) = if c.a == b { (0, c.b) } else { (1, c.a) };
                if at[other as usize].is_some() || speed(other) < STILL {
                    continue;
                }
                let kind = kind_of(c);
                // A worm passes power only from the worm to the wheel.
                let locks = kind == MeshKind::Worm && is_worm(c, 1 - side) && !is_worm(c, side);
                drive[e].get_or_insert((b, other, locks));
                if locks {
                    continue;
                }
                let k = eta_of(kind);
                let next = Passed { eta: p.eta * k, stall: p.stall * k, work: p.work * k, depth: p.depth + 1, ..p };
                arrive(other as usize, next, &mut at);
                queue.push_back(other);
            }
        }
    }

    let mut shafts = Vec::new();
    for b in 0..n {
        if hops[b] == usize::MAX || b == mech.ground as usize {
            continue;
        }
        let w = speed(b as BodyId);
        let limit = limits[b].clone();
        let strain_at = |t: f64| match &limit {
            Some(l) if t > l.high_ncm => Strain::Over,
            Some(l) if t > l.low_ncm => Strain::Near,
            _ => Strain::Ok,
        };
        let (strain, working_strain) = (strain_at(demand[b] / w), strain_at(demand_work[b] / w));
        shafts.push(ShaftTorque {
            body: b as BodyId,
            rpm: w * 60.0 / std::f64::consts::TAU,
            meshes: hops[b],
            eta: path_eta[b],
            ideal_ncm: p_ideal[b] / w,
            stall_ncm: p_stall[b] / w,
            working_ncm: p_work[b] / w,
            demand_ncm: demand[b] / w,
            limited_by: limited_by[b],
            limit,
            strain,
            working_strain,
        });
    }
    shafts.sort_by_key(|s| (s.meshes, s.body));

    let shaft_stall = |b: BodyId| shafts.iter().find(|s| s.body == b).map_or(0.0, |s| s.stall_ncm);
    let mut meshes = Vec::new();
    for (e, (ci, c)) in edges.iter().enumerate() {
        let Some((driver, driven, self_locking)) = drive[e] else { continue };
        let kind = kind_of(c);
        let eta = if self_locking { 0.0 } else { eta_of(kind) };
        let in_ncm = shaft_stall(driver);
        let ideal_out_ncm = ideal_torque(in_ncm, speed(driver), speed(driven));
        let side = |b: BodyId| usize::from(c.a != b);
        meshes.push(MeshTorque {
            coupling: *ci,
            kind,
            driver,
            driven,
            teeth: (teeth(c, side(driver)), teeth(c, side(driven))),
            eta,
            in_ncm,
            ideal_out_ncm,
            out_ncm: ideal_out_ncm * eta,
            self_locking,
        });
    }
    // Along the power path, as the shafts.
    meshes.sort_by_key(|m| (hops[m.driver as usize], m.driver, m.driven));

    // Friction joints turning: their drag, and what it costs at the sources.
    let source_power: f64 = sources.iter().map(|s| speed(s.body)).sum();
    let mut friction = Vec::new();
    for &(a, b, kind) in &graph.relations {
        let JointKind::Revolute { friction: true, .. } = kind else { continue };
        let (wa, wb) = (mech.angular_velocity(a), mech.angular_velocity(b));
        let w = (wa - wb).length();
        if w < STILL {
            continue;
        }
        let drag = table.friction_joint_ncm.value;
        friction.push(FrictionJoint {
            a,
            b,
            rpm: w * 60.0 / std::f64::consts::TAU,
            drag_ncm: drag,
            at_source_ncm: if source_power > STILL { drag * w / source_power } else { 0.0 },
        });
    }
    TorqueReport { sources: sources.to_vec(), shafts, meshes, friction }
}

impl TorqueReport {
    /// One line per source, mesh, shaft and turning friction joint. `name` labels a body.
    pub fn lines(&self, name: &dyn Fn(BodyId) -> String) -> Vec<String> {
        let mut out = Vec::new();
        for s in &self.sources {
            out.push(format!("source  {}: {} — stall {:.2} N·cm, working {:.2} N·cm", name(s.body), s.label, s.stall_ncm, s.working_ncm));
        }
        let t = |x: Option<u32>| x.map_or("?".to_string(), |n| n.to_string());
        for m in &self.meshes {
            let kind = format!("{:?}", m.kind).to_lowercase();
            if m.self_locking {
                out.push(format!(
                    "mesh    {kind} {} → {}: worm driven from its wheel, self-locks (nothing passes)",
                    name(m.driver),
                    name(m.driven)
                ));
                continue;
            }
            out.push(format!(
                "mesh    {kind} {}T→{}T {} → {}: η {:.2}, {:.2} → {:.2} N·cm (ideal {:.2}, loss {:.2})",
                t(m.teeth.0),
                t(m.teeth.1),
                name(m.driver),
                name(m.driven),
                m.eta,
                m.in_ncm,
                m.out_ncm,
                m.ideal_out_ncm,
                m.ideal_out_ncm - m.out_ncm
            ));
        }
        for s in &self.shafts {
            let est = |l: &ShaftLimit| if l.estimate { " (estimated limit)" } else { "" };
            let at = if s.working_strain == s.strain { "at stall and working" } else { "at stall" };
            let strain = match (&s.limit, s.strain) {
                (Some(l), Strain::Near) => format!("  ! {at} {} {}–{} N·cm{}: may {}", l.name, l.low_ncm, l.high_ncm, est(l), verb(l.kind)),
                (Some(l), Strain::Over) => {
                    let what = if l.estimate { format!("may {}", verb(l.kind)) } else { verb_past(l.kind).to_string() };
                    format!("  !! {at} over {} limit {} N·cm{}: {what}", l.name, l.high_ncm, est(l))
                }
                (Some(l), Strain::Ok) => format!("  ({} ok up to {} N·cm{})", l.name, l.low_ncm, est(l)),
                (None, _) => String::new(),
            };
            let capped = match s.limited_by {
                Some(b) if b == s.body => format!(" (slip clutch: {:.2} arrives)", s.demand_ncm),
                Some(b) => format!(" (capped by the slip clutch on {})", name(b)),
                None => String::new(),
            };
            out.push(format!(
                "shaft   {}: {:.1} rpm, {} mesh(es), η {:.2}: stall {:.2} N·cm{capped} (ideal {:.2}), working {:.2} N·cm{strain}",
                name(s.body),
                s.rpm,
                s.meshes,
                s.eta,
                s.stall_ncm,
                s.ideal_ncm,
                s.working_ncm
            ));
        }
        for f in &self.friction {
            out.push(format!(
                "drag    friction joint {} / {}: {:.1} rpm, {:.2} N·cm (≈ {:.3} N·cm at the source)",
                name(f.a),
                name(f.b),
                f.rpm,
                f.drag_ncm,
                f.at_source_ncm
            ));
        }
        out
    }
}

fn verb(k: LimitKind) -> &'static str {
    match k {
        LimitKind::Slip => "slip",
        LimitKind::Skip => "skip teeth",
        LimitKind::Break => "break",
    }
}

fn verb_past(k: LimitKind) -> &'static str {
    match k {
        LimitKind::Slip => "slips",
        LimitKind::Skip => "skips teeth",
        LimitKind::Break => "breaks",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ideal_torque_is_the_inverse_speed_ratio() {
        // 8T driving 24T: a third of the speed, three times the torque.
        assert!((ideal_torque(2.0, 3.0, 1.0) - 6.0).abs() < 1e-12);
        // Gearing up: 24T driving 8T.
        assert!((ideal_torque(6.0, 1.0, 3.0) - 2.0).abs() < 1e-12);
        // Direction does not matter.
        assert!((ideal_torque(2.0, -3.0, 1.0) - 6.0).abs() < 1e-12);
    }

    #[test]
    fn losses_multiply_along_a_path() {
        // Two spur stages at 0.95, each 1:3: 9 × 0.9025.
        let one = through(1.0, 9.0, 3.0, 0.95);
        let two = through(one, 3.0, 1.0, 0.95);
        assert!((two - 9.0 * 0.95 * 0.95).abs() < 1e-12);
        assert!((two - through(1.0, 9.0, 1.0, 0.95 * 0.95)).abs() < 1e-12);
    }
}
