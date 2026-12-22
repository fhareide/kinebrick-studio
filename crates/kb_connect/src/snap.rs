//! Placement check (P4S T9.2, S04): near misses between connectors, and the small moves that
//! would close them ("snap proposals"). Nothing here changes the graph: the app shows the
//! proposals and the user decides.

use crate::matching::{self, NEAR_MAX, NearMiss};
use crate::{ClusterId, ConnectivityGraph, PartInst};
use glam::{DMat3, DVec3};
use std::collections::HashMap;

/// After a move, every near miss it closes must be at most this far off (LDU): well inside the
/// 0.5 LDU contact tolerance.
const FIT_TOL: f64 = 0.25;
/// How far a move may stray across an exact contact the moving body keeps (LDU).
const KEEP_TOL: f64 = 0.25;
/// Moves are rounded to this (LDU): part positions carry noise around 1e-4.
const ROUND: f64 = 1e-3;

/// A proposed rigid move of one body, or of a group of joined bodies not attached to the frame,
/// that closes some near misses.
#[derive(Debug, Clone)]
pub struct SnapProposal {
    /// The bodies that move together.
    pub clusters: Vec<ClusterId>,
    /// Their parts.
    pub parts: Vec<u32>,
    /// The move (model space, LDU).
    pub delta: DVec3,
    /// The near misses it closes (indices into [`PlacementCheck::misses`]).
    pub fixes: Vec<usize>,
    /// The parts it snaps onto (the other side of each closed near miss).
    pub onto: Vec<u32>,
    /// The largest distance left on a closed near miss after the move (LDU).
    pub residual: f64,
    /// Earlier proposals this one assumes (it was fitted after they moved a body it touches).
    pub after: Vec<usize>,
    /// The exact contact or gear mesh the move pulls apart, if any: a body pulled two ways may
    /// leave one to close several near misses (see [`placement_check`]).
    pub breaks: Option<Break>,
    /// Bodies moved along (also in `clusters`) so their gears stay in mesh: each slides on its
    /// axle the same way.
    pub carried: Vec<ClusterId>,
}

/// An exact contact or a gear mesh a proposal pulls apart.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Break {
    pub kind: BreakKind,
    /// The parts: male and female for a contact, the moving gear and its partner for a mesh.
    pub male: u32,
    pub female: u32,
    /// How far apart the axes end up (contact), or how far the gear moves (mesh), in LDU.
    pub apart: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BreakKind {
    Contact,
    Mesh,
}

/// The near misses of a model and the proposals for them.
#[derive(Debug, Clone, Default)]
pub struct PlacementCheck {
    pub misses: Vec<NearMiss>,
    /// In the order they were found; a proposal may assume earlier ones (see `after`).
    pub proposals: Vec<SnapProposal>,
    /// Near misses no translation of one body closes (a body pulled two ways, a move that
    /// would break an exact contact, an angle error).
    pub unresolved: Vec<usize>,
}

/// Finds near misses and proposes translations, one unit at a time.
///
/// A unit is one body that keeps its exact contacts with the others (a step sliding on guide
/// axles moves along them), or a whole group of joined bodies that does not reach the frame (a
/// crank throw: axle and cross block, held only by the near misses). The frame never moves.
/// Greedily, the move that closes the most near misses goes first (ties: the smaller unit, then
/// the shorter move); the near misses it touches are then updated as if it had been accepted, so
/// a cascade resolves in one check: a crank throw 2 LDU off moves onto its four liftarms, then
/// the step hanging on that throw follows it.
///
/// A body pulled two ways (exact in one part, near misses with several others along a different
/// line) may leave that one exact contact when the move closes at least two near misses: the
/// contact it leaves becomes the one near miss, recorded in [`SnapProposal::breaks`]. Moves that
/// keep every contact win ties.
///
/// Gear meshes are kept like contacts. A move that would pull a gear out of mesh carries the
/// other gear's body along when that body can make the same move (it slides on its axle that
/// way, and its other meshes hold); otherwise the mesh counts as a contact the move breaks.
pub fn placement_check(parts: &[PartInst], graph: &ConnectivityGraph) -> PlacementCheck {
    let conns = matching::instance_connectors(parts);
    let misses: Vec<NearMiss> = matching::near_misses(parts, &conns)
        .into_iter()
        .filter(|m| graph.cluster_of[m.male as usize] != graph.cluster_of[m.female as usize])
        .collect();
    let frame = graph.largest_cluster();
    let body_of = |p: u32| graph.cluster_of[p as usize];
    // Groups of bodies joined by exact contacts (union-find over the joints between bodies).
    let n = graph.clusters.len();
    let mut root: Vec<usize> = (0..n).collect();
    fn find(root: &mut [usize], mut x: usize) -> usize {
        while root[x] != x {
            root[x] = root[root[x]];
            x = root[x];
        }
        x
    }
    for (a, b, _) in &graph.relations {
        let (ra, rb) = (find(&mut root, *a as usize), find(&mut root, *b as usize));
        root[ra] = rb;
    }
    let group_of: Vec<usize> = (0..n).map(|c| find(&mut root, c)).collect();
    let frame_group = frame.map(|f| group_of[f as usize]);
    let mut members: HashMap<usize, Vec<ClusterId>> = HashMap::new();
    for (c, &g) in group_of.iter().enumerate() {
        members.entry(g).or_default().push(c as ClusterId);
    }
    // Exact contacts each body has with other bodies: their axes and parts.
    let mut external: HashMap<ClusterId, Vec<(DVec3, u32, u32)>> = HashMap::new();
    for k in &graph.contacts {
        let (a, b) = (body_of(k.male), body_of(k.female));
        if a != b {
            external.entry(a).or_default().push((k.dir, k.male, k.female));
            external.entry(b).or_default().push((k.dir, k.male, k.female));
        }
    }
    // Gear meshes by body (each touches two bodies).
    let mut meshes_of: HashMap<ClusterId, Vec<usize>> = HashMap::new();
    for (mi, m) in graph.meshes.iter().enumerate() {
        meshes_of.entry(body_of(m.a.0)).or_default().push(mi);
        meshes_of.entry(body_of(m.b.0)).or_default().push(mi);
    }
    // The other gear of mesh `mi` when `inside` holds exactly one of its gears: (moving gear, other).
    let split = |mi: usize, inside: &dyn Fn(ClusterId) -> bool| {
        let m = &graph.meshes[mi];
        match (inside(body_of(m.a.0)), inside(body_of(m.b.0))) {
            (true, false) => Some((m.a.0, m.b.0)),
            (false, true) => Some((m.b.0, m.a.0)),
            _ => None,
        }
    };
    // Whether body `o` can make move `t` along with `moving` (the bodies already moving): it keeps
    // its exact contacts with the bodies staying put, and its other meshes hold.
    let can_carry = |o: ClusterId, t: DVec3, moving: &[ClusterId]| {
        let stays = |c: ClusterId| c != o && !moving.contains(&c);
        let keeps = external
            .get(&o)
            .into_iter()
            .flatten()
            .all(|&(dir, male, female)| !(stays(body_of(male)) || stays(body_of(female))) || t.reject_from(dir).length() <= KEEP_TOL);
        let meshes = meshes_of.get(&o).into_iter().flatten().all(|&mi| {
            let mine = |c: ClusterId| c == o || moving.contains(&c);
            split(mi, &mine).is_none_or(|(gear, _)| crate::gears::mesh_holds_after(parts, &graph.meshes[mi], gear, t))
        });
        Some(o) != frame && keeps && meshes
    };
    // Near misses by body.
    let mut misses_of: HashMap<ClusterId, Vec<usize>> = HashMap::new();
    for (i, m) in misses.iter().enumerate() {
        misses_of.entry(body_of(m.male)).or_default().push(i);
        misses_of.entry(body_of(m.female)).or_default().push(i);
    }
    // A unit: one body (keeping its exact contacts), or a whole group not reaching the frame
    // (nothing outside it is joined to it, so it keeps everything by moving as one).
    #[derive(Clone, Copy, PartialEq, Eq, Hash)]
    enum Unit {
        Body(ClusterId),
        Group(usize),
    }
    let bodies_of = |u: Unit| -> Vec<ClusterId> {
        match u {
            Unit::Body(c) => vec![c],
            Unit::Group(g) => members[&g].clone(),
        }
    };
    let units_of = |c: ClusterId| -> Vec<Unit> {
        let g = group_of[c as usize];
        let mut out = Vec::new();
        if Some(c) != frame {
            out.push(Unit::Body(c));
        }
        if Some(g) != frame_group && members[&g].len() > 1 {
            out.push(Unit::Group(g));
        }
        out
    };
    let size = |unit: &[ClusterId]| unit.iter().map(|&c| graph.clusters[c as usize].parts.len()).sum::<usize>();

    // The remaining move each near miss asks of its male side (updated as proposals are made).
    let mut need: Vec<DVec3> = misses.iter().map(|m| m.offset).collect();
    let mut open: Vec<bool> = vec![true; misses.len()];
    // Closed near misses, by body: later moves keep them closed.
    let mut closed_of: HashMap<ClusterId, Vec<usize>> = HashMap::new();
    // Which proposal last moved each body (for `after`).
    let mut moved_by: HashMap<ClusterId, usize> = HashMap::new();
    let mut proposals: Vec<SnapProposal> = Vec::new();

    // The best move of one unit: (score, move, closed near misses, residual, broken contact or
    // mesh, bodies carried along). Score: near misses closed less contacts broken, then keeping
    // every contact, the smaller unit, the shorter move.
    type Candidate = ((i64, bool, i64, i64), DVec3, Vec<usize>, f64, Option<Break>, Vec<ClusterId>);
    let candidate = |u: Unit, need: &[DVec3], open: &[bool], closed_of: &HashMap<ClusterId, Vec<usize>>| -> Option<Candidate> {
        let unit = bodies_of(u);
        let inside = |c: ClusterId| unit.contains(&c);
        let mut seen = std::collections::HashSet::new();
        let asked: Vec<(usize, DVec3)> = unit
            .iter()
            .flat_map(|c| misses_of.get(c).into_iter().flatten().copied())
            .filter(|&i| open[i] && seen.insert(i))
            .filter_map(|i| match (inside(body_of(misses[i].male)), inside(body_of(misses[i].female))) {
                (true, false) => Some((i, need[i])),
                (false, true) => Some((i, -need[i])),
                _ => None,
            })
            .collect();
        // Axes the unit must not move across: near misses already closed with bodies outside it.
        // Exact contacts leaving it (none for a group) are checked per move: one may break.
        let contacts: &[(DVec3, u32, u32)] = match u {
            Unit::Body(c) => external.get(&c).map_or(&[], Vec::as_slice),
            Unit::Group(_) => &[],
        };
        let mut kept: Vec<DVec3> = Vec::new();
        for c in &unit {
            for &i in closed_of.get(c).into_iter().flatten() {
                if inside(body_of(misses[i].male)) != inside(body_of(misses[i].female)) {
                    kept.push(misses[i].dir);
                }
            }
        }
        let mut best: Option<Candidate> = None;
        // Seed with each near miss's own ask, gather the ones it agrees with, fit them.
        for &(_, seed) in &asked {
            let group: Vec<(usize, DVec3)> =
                asked.iter().copied().filter(|&(i, d)| (seed.reject_from(misses[i].dir) - d).length() <= FIT_TOL).collect();
            let Some((t, residual)) = fit(&group, &misses) else { continue };
            if kept.iter().any(|a| t.reject_from(*a).length() > KEEP_TOL) {
                continue;
            }
            // Exact contacts the move pulls apart, one per pair of parts (a pin in two holes of
            // the same beam is one contact).
            let mut broken: Vec<Break> = Vec::new();
            for &(dir, male, female) in contacts {
                let apart = t.reject_from(dir).length();
                if apart > KEEP_TOL && !broken.iter().any(|b| (b.male, b.female) == (male, female)) {
                    broken.push(Break { kind: BreakKind::Contact, male, female, apart });
                }
            }
            // Gear meshes the move pulls apart: carry the other gear's body along, or break.
            let mut carried: Vec<ClusterId> = Vec::new();
            let mut pending: Vec<usize> = unit.iter().flat_map(|c| meshes_of.get(c).into_iter().flatten().copied()).collect();
            while let Some(mi) = pending.pop() {
                let moving: Vec<ClusterId> = unit.iter().chain(&carried).copied().collect();
                let Some((gear, other)) = split(mi, &|c| moving.contains(&c)) else { continue };
                if crate::gears::mesh_holds_after(parts, &graph.meshes[mi], gear, t) {
                    continue;
                }
                let o = body_of(other);
                if can_carry(o, t, &moving) {
                    carried.push(o);
                    pending.extend(meshes_of.get(&o).into_iter().flatten().copied());
                } else if !broken.iter().any(|b| (b.male, b.female) == (gear, other)) {
                    broken.push(Break { kind: BreakKind::Mesh, male: gear, female: other, apart: t.length() });
                }
            }
            let breaks = match broken.as_slice() {
                [] => None,
                [b] if group.len() >= 2 && b.apart <= NEAR_MAX => Some(*b),
                _ => continue,
            };
            let net = group.len() as i64 - i64::from(breaks.is_some());
            let score = (net, breaks.is_none(), -(size(&unit) as i64), -((t.length() * 1e3) as i64));
            if best.as_ref().is_none_or(|b| score > b.0) {
                best = Some((score, t, group.iter().map(|g| g.0).collect(), residual, breaks, carried));
            }
        }
        best
    };
    let mut cache: HashMap<Unit, Option<Candidate>> = HashMap::new();
    let mut all_units: Vec<Unit> = misses.iter().flat_map(|m| [body_of(m.male), body_of(m.female)]).flat_map(units_of).collect();
    all_units.sort_unstable_by_key(|u| match u {
        Unit::Body(c) => (0, *c as usize),
        Unit::Group(g) => (1, *g),
    });
    all_units.dedup();
    for &u in &all_units {
        cache.insert(u, candidate(u, &need, &open, &closed_of));
    }
    // Highest score first; ties go to the earlier unit, so the result does not depend on hashing.
    while let Some((_, u, (_, t, fixes, residual, breaks, carried))) = all_units
        .iter()
        .enumerate()
        .filter_map(|(k, u)| cache[u].clone().map(|c| (k, *u, c)))
        .max_by(|a, b| a.2.0.cmp(&b.2.0).then(b.0.cmp(&a.0)))
    {
        let mut unit = bodies_of(u);
        unit.extend(&carried);
        // Update every open near miss the unit takes part in, as if the move were accepted.
        let mut after: Vec<usize> = Vec::new();
        let mut touched: Vec<ClusterId> = Vec::new();
        let mut seen = std::collections::HashSet::new();
        let involved: Vec<usize> =
            unit.iter().flat_map(|c| misses_of.get(c).into_iter().flatten().copied()).filter(|&i| seen.insert(i)).collect();
        for i in involved {
            let m = &misses[i];
            let (male, female) = (body_of(m.male), body_of(m.female));
            let (mi, fi) = (unit.contains(&male), unit.contains(&female));
            if fixes.contains(&i) {
                open[i] = false;
                closed_of.entry(male).or_default().push(i);
                closed_of.entry(female).or_default().push(i);
                for b in [male, female] {
                    if !unit.contains(&b)
                        && let Some(&p) = moved_by.get(&b)
                    {
                        after.push(p);
                    }
                }
            } else if open[i] && mi && !fi {
                need[i] -= t.reject_from(m.dir);
            } else if open[i] && fi && !mi {
                need[i] += t.reject_from(m.dir);
            }
            touched.extend([male, female]);
        }
        after.sort_unstable();
        after.dedup();
        let onto = fixes.iter().map(|&i| if unit.contains(&body_of(misses[i].male)) { misses[i].female } else { misses[i].male }).collect();
        for &c in &unit {
            moved_by.insert(c, proposals.len());
        }
        let parts = unit.iter().flat_map(|&c| graph.clusters[c as usize].parts.iter().copied()).collect();
        proposals.push(SnapProposal { clusters: unit, parts, delta: t, fixes, onto, residual, after, breaks, carried });
        // Re-score the units whose near misses changed.
        touched.sort_unstable();
        touched.dedup();
        let mut dirty: Vec<Unit> = touched.into_iter().flat_map(units_of).collect();
        dirty.push(u);
        dirty.sort_unstable_by_key(|u| match u {
            Unit::Body(c) => (0, *c as usize),
            Unit::Group(g) => (1, *g),
        });
        dirty.dedup();
        for d in dirty {
            if cache.contains_key(&d) {
                cache.insert(d, candidate(d, &need, &open, &closed_of));
            }
        }
    }
    let unresolved = (0..misses.len()).filter(|&i| open[i]).collect();
    PlacementCheck { misses, proposals, unresolved }
}

/// Least-squares translation for a group of near misses, each asking for `d` across its axis:
/// minimise Σ |P_i t − d_i|² with P_i the projection across axis i. A small ridge keeps the move
/// at zero along axes no near miss constrains. Returns the rounded move and its residual, or
/// `None` if some near miss stays further off than [`FIT_TOL`].
fn fit(group: &[(usize, DVec3)], misses: &[NearMiss]) -> Option<(DVec3, f64)> {
    let mut m = DMat3::ZERO;
    let mut b = DVec3::ZERO;
    for &(i, d) in group {
        let a = misses[i].dir;
        let p = DMat3::IDENTITY - DMat3::from_cols(a * a.x, a * a.y, a * a.z);
        m += p;
        b += p * d;
    }
    let t = (m + DMat3::IDENTITY * 1e-6).inverse() * b;
    let t = (t / ROUND).round() * ROUND;
    let residual = group.iter().map(|&(i, d)| (t.reject_from(misses[i].dir) - d).length()).fold(0.0, f64::max);
    (residual <= FIT_TOL && t.length() > 0.0).then_some((t, residual))
}
