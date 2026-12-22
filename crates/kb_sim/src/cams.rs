//! Cams, found and measured (plan: grilled 2026-11-04): a part turning on its axle whose turn runs
//! it into a part of another body that turns or slides on the same carrier (the frame, or one
//! moving part carrying both) becomes a cam, and that body its follower.
//!
//! - **Found** by turning each candidate cam a full turn, with its follower where it is built,
//!   against the collision shapes of the interference check: a pair of parts that cuts in
//!   somewhere is a contact. Parts overlapping the same way all round (a pin in its hole) and
//!   gears (their meshes are coupled already) are left out, and so are bodies a joint, gear or
//!   loop already couples (a crank and its rocker).
//! - **Measured** at every degree of the cam: how far the follower must turn or slide, the way it
//!   was pushed first, to clear the cam; never less than where it is built (between lobes it
//!   rests there). Several lobes on one follower: the one pushing furthest decides.
//! - **Indexing drives** (a Geneva: a crank's pin turning a slotted star a step each turn) are
//!   found first, for a follower that turns: the cam is turned three times round with the follower
//!   moved only as far as the cam pushes it. If each turn leaves it a step further on (a quarter
//!   turn, say), the same each turn, it is an indexing drive: two cams, the walls either side of
//!   the follower at every degree of the second turn, which repeat a step on each turn.
//! - **Saved** pairs (`0 !KINEBRICK CAM a=<cam id> b=<follower id>`, from **Find cams** or picked
//!   by hand with **Make cam**) are the only ones measured when a model loads, the driver `a`
//!   always the cam ([`why_not`] says why a pair cannot be one).
//! - A link of a chain that shoves a part beside it is a chain cam ([`crate::chain_cams`]), a
//!   ramp beside a track a track cam ([`crate::track_cams`]): saved pairs too, made by hand.
//! - A model's `0 !KINEBRICK CAM a=<cam id> b=<follower id> off` line keeps a pair from being a
//!   cam (`kb_connect::Overrides::cams_off`).

use crate::conn_view::ConnView;
use crate::interference::{Interference, LowMesh, WorldInput};
use crate::loader::LoadedScene;
use kb_mech::cam::Cam;
use kb_mech::{BodyId, Mechanism};

/// Like [`Hits`], for a test that keeps state between calls.
type HitsMut<'a> = dyn FnMut(&mut Mechanism, f64, f64) -> Option<(u32, u32)> + 'a;
use kb_partdata::FeatureR;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

/// Samples round the cam's turn (1°).
const SAMPLES: usize = 360;
/// The first try and the farthest a follower is moved to clear a cam (rad turning, LDU sliding).
pub(crate) const FIRST_TURN: f64 = 0.02;
pub(crate) const MAX_TURN: f64 = 1.6;
pub(crate) const FIRST_SLIDE: f64 = 0.5;
pub(crate) const MAX_SLIDE: f64 = 160.0;
/// The fall search's steps, in first tries: coarse enough to be quick, fine enough not to step
/// over a hub (a 10 LDU hub 100 LDU from the follower's pin is 0.2 rad across).
const FALL_STEP: f64 = 4.0;
/// Halvings of the bracket that clears (to about 1e-6 of it).
const BISECT: usize = 20;
/// A surface that moves the follower less than this over the turn (rad turning, LDU sliding) is
/// no cam: a part it would only run into (a pin, an axle) is a stop, not a cam.
const LIFT_TURN: f64 = 0.07;
const LIFT_SLIDE: f64 = 1.0;
/// Nor is one under the follower for less than this share of the turn.
const UNDER: f64 = 0.25;

/// The bodies at and below `top`.
pub(crate) fn subtree(mech: &Mechanism, top: BodyId) -> Vec<BodyId> {
    (0..mech.bodies.len() as BodyId).filter(|&b| under(mech, b, top)).collect()
}

/// Pairs (cam, follower) that could be a cam: the cam turns on a joint of its own (not by its
/// weight alone: `driven` are the bodies the timeline turns), the follower turns or slides on one, both on the same carrier, in different
/// islands (nothing couples them yet), neither the frame.
pub fn candidates(mech: &Mechanism, driven: &[BodyId]) -> Vec<(BodyId, BodyId)> {
    let coord = |b: BodyId| mech.bodies[b as usize].coord;
    let island = |b: BodyId| coord(b).map(|k| mech.island_of[k]);
    let mut out = Vec::new();
    for c in 0..mech.bodies.len() as BodyId {
        let cb = &mech.bodies[c as usize];
        let Some(carrier) = cb.parent else { continue };
        // A part that only its weight turns (a lever on its catch) meets what it touches as a
        // live contact, sliding and all; a cam is a part something drives round.
        if c == mech.ground || cb.axis.is_none() || cb.coord.is_none() || (mech.weighted_body(c) && !driven.contains(&c)) {
            continue;
        }
        for f in 0..mech.bodies.len() as BodyId {
            let fb = &mech.bodies[f as usize];
            if f == c || f == mech.ground || fb.parent != Some(carrier) || fb.coord.is_none() || island(f) == island(c) {
                continue;
            }
            out.push((c, f));
        }
    }
    out
}

/// Whether body `b` is `top` or rides on it.
pub fn under(mech: &Mechanism, b: BodyId, top: BodyId) -> bool {
    let mut x = Some(b);
    while let Some(y) = x {
        if y == top {
            return true;
        }
        x = mech.bodies[y as usize].parent;
    }
    false
}

/// The cam (index into `mech.cams`) whose cam and follower graph parts `a` and `b` belong to,
/// either way round.
pub fn cam_of_parts(mech: &Mechanism, cluster_of: &[BodyId], a: u32, b: u32) -> Option<usize> {
    let (ba, bb) = (*cluster_of.get(a as usize)?, *cluster_of.get(b as usize)?);
    mech.cams
        .iter()
        .position(|c| (under(mech, ba, c.cam) && under(mech, bb, c.follower)) || (under(mech, bb, c.cam) && under(mech, ba, c.follower)))
}

/// Whether graph part `p` is a gear or rack (its contacts are meshes, not cams).
fn geared(conn: &ConnView, p: u32) -> bool {
    conn.parts[p as usize].data.features.iter().any(|f| matches!(f, FeatureR::Gear { .. } | FeatureR::Worm { .. } | FeatureR::Rack { .. }))
}

/// The parts of the bodies `bodies`.
fn parts_of(mech: &Mechanism, bodies: &[BodyId]) -> Vec<u32> {
    bodies.iter().flat_map(|&b| mech.bodies[b as usize].parts.iter().copied()).collect()
}

/// The model's cams, from the Low LOD meshes `low` (by mesh key), less those the model switches
/// off.
pub fn find(low: &[Option<Arc<LowMesh>>], loaded: &LoadedScene, conn: &ConnView, mech: &Mechanism, driven: &[BodyId]) -> Vec<Cam> {
    match Search::new(low, loaded, conn, mech, driven, Some(&conn.overrides.cams)) {
        Some(s) => s.run(&AtomicBool::new(false)),
        None => Vec::new(),
    }
}

/// What finding the cams needs, gathered cheaply on the UI thread so the measuring
/// ([`Search::run`]) can go on a worker.
#[derive(Debug)]
pub struct Search {
    input: WorldInput,
    mech: Mechanism,
    off: Vec<(u32, u32)>,
    /// The (cam, follower) bodies to look at.
    pairs: Vec<(BodyId, BodyId)>,
    /// The saved track cams ([`crate::track_cams`]).
    track: Vec<crate::track_cams::TrackPair>,
    /// The saved chain cams ([`crate::chain_cams`]).
    chain: Vec<crate::chain_cams::ChainPair>,
}

impl Search {
    /// `None` when nothing could be a cam. `only`: the part pairs (cam, follower) the model saves
    /// as cams, measured alone; `None` looks at every candidate (**Find cams**).
    pub fn new(
        low: &[Option<Arc<LowMesh>>],
        loaded: &LoadedScene,
        conn: &ConnView,
        mech: &Mechanism,
        driven: &[BodyId],
        only: Option<&[(u32, u32)]>,
    ) -> Option<Self> {
        let pairs = pairs_to_measure(conn, mech, driven, only);
        let track = only.map_or_else(Vec::new, |o| crate::track_cams::saved_track_pairs(mech, &conn.graph.cluster_of, o));
        let chain = only.map_or_else(Vec::new, |o| crate::chain_cams::saved_chain_pairs(mech, &conn.graph.cluster_of, o));
        if pairs.is_empty() && track.is_empty() && chain.is_empty() {
            return None;
        }
        let mut wanted: Vec<u32> =
            pairs.iter().flat_map(|&(c, f)| parts_of(mech, &[subtree(mech, c), subtree(mech, f)].concat())).collect();
        wanted.extend(track.iter().flat_map(|t| crate::track_cams::parts_needed(mech, t)));
        wanted.extend(chain.iter().flat_map(|t| crate::chain_cams::parts_needed(mech, t)));
        wanted.retain(|&p| !geared(conn, p));
        wanted.sort_unstable();
        wanted.dedup();
        let mut mech = mech.clone();
        mech.cams.clear();
        Some(Search {
            input: WorldInput::gather(low, loaded, conn).only(&wanted),
            mech,
            off: conn.overrides.cams_off.clone(),
            pairs,
            track,
            chain,
        })
    }

    /// Builds the collision world and measures; stops early (with what it has) once `cancel` is set.
    pub fn run(self, cancel: &AtomicBool) -> Vec<Cam> {
        let ix = self.input.build();
        let mut out = find_pairs(&ix, &self.mech, &self.off, &self.pairs, cancel);
        for t in &self.track {
            if cancel.load(Ordering::Relaxed) {
                return Vec::new();
            }
            let off = self.off.iter().any(|&(a, b)| (a, b) == t.parts || (b, a) == t.parts);
            out.extend((!off).then(|| crate::track_cams::measure(&ix, &self.mech, t)).flatten());
        }
        for t in &self.chain {
            if cancel.load(Ordering::Relaxed) {
                return Vec::new();
            }
            let off = self.off.iter().any(|&(a, b)| (a, b) == t.parts || (b, a) == t.parts);
            if !off {
                out.extend(crate::chain_cams::measure(&ix, &self.mech, t));
            }
        }
        out
    }
}

/// [`find`] in the collision world `ix`.
#[cfg(test)]
pub(crate) fn find_in(ix: &Interference, mech: &Mechanism, off: &[(u32, u32)], driven: &[BodyId], cancel: &AtomicBool) -> Vec<Cam> {
    find_pairs(ix, mech, off, &candidates(mech, driven), cancel)
}

/// The (cam, follower) body pairs to measure: every candidate, or (`only`) those the model's saved
/// part pairs name. A saved cam is a cam whatever turns it.
fn pairs_to_measure(conn: &ConnView, mech: &Mechanism, driven: &[BodyId], only: Option<&[(u32, u32)]>) -> Vec<(BodyId, BodyId)> {
    match only {
        Some(only) => saved_pairs(mech, &conn.graph.cluster_of, driven, only),
        None => candidates(mech, driven),
    }
}

/// The (cam, follower) body pairs the saved part pairs `only` name, the driver first: `a` (or a
/// part riding on it) is the cam, `b` the follower, never the other way round.
fn saved_pairs(mech: &Mechanism, cluster_of: &[BodyId], driven: &[BodyId], only: &[(u32, u32)]) -> Vec<(BodyId, BodyId)> {
    let saved: Vec<(BodyId, BodyId)> =
        only.iter().filter_map(|&(a, b)| Some((*cluster_of.get(a as usize)?, *cluster_of.get(b as usize)?))).collect();
    let driven: Vec<BodyId> = driven.iter().copied().chain(saved.iter().map(|p| p.0)).collect();
    candidates(mech, &driven).into_iter().filter(|&(c, f)| saved.iter().any(|&(a, b)| under(mech, a, c) && under(mech, b, f))).collect()
}

/// Why graph part `a` turning cannot push part `b` as a cam (a [`Mechanism`] that has none
/// measured from them), or `None` when it can be measured. `name` names a part.
pub fn why_not(mech: &Mechanism, cluster_of: &[BodyId], a: u32, b: u32, name: &dyn Fn(u32) -> String) -> Option<String> {
    let (Some(&ca), Some(&cb)) = (cluster_of.get(a as usize), cluster_of.get(b as usize)) else {
        return Some("a part is missing".into());
    };
    if ca == cb {
        return Some(format!("{} and {} move together", name(a), name(b)));
    }
    // A ramp beside a track and a follower on a vehicle on it: a track cam.
    if crate::track_cams::track_pair(mech, cluster_of, a, b).is_some() {
        return None;
    }
    // A link of a chain (or a part on one) and a part beside it that turns or slides: a chain cam.
    if crate::chain_cams::can_pair(mech, cluster_of, a, b) {
        return None;
    }
    if mech.chain_link_of(ca).is_some() {
        return Some(if mech.chain_link_of(cb).is_some() {
            format!("{} goes round with a chain too", name(b))
        } else {
            format!("{} doesn't turn or slide (it is part of the frame)", name(b))
        });
    }
    if saved_pairs(mech, cluster_of, &[], &[(a, b)]).is_empty() {
        let turns = |x: BodyId| {
            let mut y = Some(x);
            while let Some(z) = y.filter(|&z| z != mech.ground) {
                let body = &mech.bodies[z as usize];
                if body.axis.is_some() && body.coord.is_some() {
                    return true;
                }
                y = body.parent;
            }
            false
        };
        let moves = |x: BodyId| {
            let mut y = Some(x);
            while let Some(z) = y.filter(|&z| z != mech.ground) {
                if mech.bodies[z as usize].coord.is_some() {
                    return true;
                }
                y = mech.bodies[z as usize].parent;
            }
            false
        };
        // A follower that slides on its guides but is held still for now (nothing moves it yet):
        // saved as a cam's follower it slides freely, and the pair is measured then.
        let held_slide = |x: BodyId| {
            let mut y = Some(x);
            while let Some(z) = y.filter(|&z| z != mech.ground) {
                if mech.bodies[z as usize].slide.is_some() {
                    return true;
                }
                y = mech.bodies[z as usize].parent;
            }
            false
        };
        if turns(ca) && !moves(cb) && held_slide(cb) {
            return None;
        }
        return Some(if !turns(ca) {
            format!("{} doesn't turn on an axle or pin", name(a))
        } else if !moves(cb) {
            format!("{} doesn't turn or slide (it is part of the frame)", name(b))
        } else {
            format!("{} and {} aren't on the same carrier, or a joint, gear or loop already links them", name(a), name(b))
        });
    }
    None
}

/// [`find_in`] for the (cam, follower) body `pairs`.
fn find_pairs(ix: &Interference, mech: &Mechanism, off: &[(u32, u32)], pairs: &[(BodyId, BodyId)], cancel: &AtomicBool) -> Vec<Cam> {
    let pairs = pairs.to_vec();
    // Measured on a copy with everything where it is built.
    let mut m = mech.clone();
    m.q.iter_mut().for_each(|q| *q = 0.0);
    m.update_poses();
    let mut out: Vec<Cam> = Vec::new();
    let report = std::env::var_os("KB_CAM_REPORT").is_some();
    if report {
        let near = pairs.iter().filter(|&&(c, f)| in_reach(ix, &m, c, f)).count();
        println!("cam pairs: {} to look at, {near} in reach", pairs.len());
    }
    // Each pair measured on its own copy (one per worker thread), in order.
    let near: Vec<(BodyId, BodyId)> = pairs.into_iter().filter(|&(c, f)| in_reach(ix, &m, c, f)).collect();
    let measured: Vec<Vec<Cam>> = {
        use rayon::prelude::*;
        near.par_iter()
            .map_init(|| m.clone(), |m, &(c, f)| if cancel.load(Ordering::Relaxed) { Vec::new() } else { measure(ix, m, mech, c, f, off) })
            .collect()
    };
    if cancel.load(Ordering::Relaxed) {
        return Vec::new();
    }
    out.extend(measured.into_iter().flatten());
    // Found both ways round (an arm swung a full turn would hit the wheel too): the cam is the
    // one that can turn round, out of any linkage loop, on gears or a motor before one without.
    let can_turn = |b: BodyId| {
        let isl = mech.bodies[b as usize].coord.map(|k| &mech.islands[mech.island_of[k]]);
        let free = isl.is_some_and(|i| i.closures.is_empty());
        let driven = isl.is_some_and(|i| !i.couplings.is_empty())
            || mech.motors.iter().any(|m| m.output == b)
            || mech.drivers.iter().any(|d| d.body == b);
        (free, driven)
    };
    let both: Vec<(BodyId, BodyId)> =
        out.iter().filter(|x| out.iter().any(|y| (y.cam, y.follower) == (x.follower, x.cam))).map(|x| (x.cam, x.follower)).collect();
    // An indexing drive one way wins over a plain cam the other.
    let index = |c: BodyId, f: BodyId| out.iter().any(|y| (y.cam, y.follower) == (c, f) && y.step != 0.0);
    let keep: Vec<bool> = out
        .iter()
        .map(|x| {
            let (fwd, back) = (index(x.cam, x.follower), index(x.follower, x.cam));
            !both.contains(&(x.cam, x.follower))
                || (fwd && !back)
                || (fwd == back
                    && (can_turn(x.cam) > can_turn(x.follower) || (can_turn(x.cam) == can_turn(x.follower) && x.cam < x.follower)))
        })
        .collect();
    let mut keep = keep.into_iter();
    out.retain(|_| keep.next().unwrap_or(true));
    out
}

/// Whether anything of `f` (where it is built) comes within reach of `c` turning on its axle: the
/// boxes of `c`'s parts swept round the axle against `f`'s parts' boxes. `m` is at rest.
fn in_reach(ix: &Interference, m: &Mechanism, c: BodyId, f: BodyId) -> bool {
    let (Some(axis), Some(parent)) = (m.bodies[c as usize].axis, m.bodies[c as usize].parent) else { return false };
    let pose = m.poses[parent as usize];
    let (o, d) = (pose.transform_point3(axis.point), (pose.matrix3 * axis.dir).normalize());
    let corners = |(lo, hi): (glam::DVec3, glam::DVec3)| {
        (0..8).map(move |k| {
            glam::DVec3::new(
                if k & 1 == 0 { lo.x } else { hi.x },
                if k & 2 == 0 { lo.y } else { hi.y },
                if k & 4 == 0 { lo.z } else { hi.z },
            )
        })
    };
    // How far out the cam reaches from its axle, and its span along it.
    let (mut reach, mut lo, mut hi) = (0.0f64, f64::INFINITY, f64::NEG_INFINITY);
    let (cs, fs) = (subtree(m, c), subtree(m, f));
    let mut any = false;
    for i in (0..ix.world.len() as u32).filter(|&i| cs.contains(&ix.world.body(i))) {
        let at = m.poses[ix.world.body(i) as usize];
        for p in corners(ix.world.rest_box(i)).map(|p| at.transform_point3(p)) {
            let t = (p - o).dot(d);
            reach = reach.max((p - o - d * t).length());
            (lo, hi) = (lo.min(t), hi.max(t));
            any = true;
        }
    }
    if !any {
        return false;
    }
    // Each follower part as a ball round its box: near enough the axle, and alongside the cam.
    (0..ix.world.len() as u32).filter(|&i| fs.contains(&ix.world.body(i))).any(|i| {
        let (a, b) = ix.world.rest_box(i);
        let (mid, r) = (m.poses[ix.world.body(i) as usize].transform_point3((a + b) * 0.5), (b - a).length() * 0.5);
        let t = (mid - o).dot(d);
        (mid - o - d * t).length() - r < reach && t + r > lo && t - r < hi
    })
}

/// The poses of `m` with the cam's coordinate at `theta` and the follower's at `s`, posing only
/// `moving` (the cam's and follower's bodies; the rest stay where they are built).
fn posed<'a>(m: &'a mut Mechanism, moving: &[BodyId], (kc, kf): (usize, usize), theta: f64, s: f64) -> &'a [glam::DAffine3] {
    m.q[kc] = theta;
    m.q[kf] = s;
    m.pose_only(moving);
    &m.poses
}

/// The angle of sample `i`.
fn angle(i: usize) -> f64 {
    std::f64::consts::TAU * i as f64 / SAMPLES as f64
}

/// The least the follower must move along `dir` (from its first try, up to `max`) for no pair of
/// `touching` to cut in, at cam angle `theta` (`None`: more than `max`).
#[allow(clippy::too_many_arguments)]
fn clear(
    m: &mut Mechanism,
    moving: &[BodyId],
    ix: &Interference,
    k: (usize, usize),
    touching: &kb_collide::Pairs,
    theta: f64,
    dir: f64,
    (first, max): (f64, f64),
) -> Option<f64> {
    let mut hits = |s: f64| {
        let p = posed(m, moving, k, theta, s);
        ix.world.first_intersecting(touching, p).is_some()
    };
    if !hits(0.0) {
        return Some(0.0);
    }
    let (mut lo, mut hi) = (0.0, first);
    while hits(dir * hi) {
        lo = hi;
        hi *= 2.0;
        if hi > max {
            return None;
        }
    }
    for _ in 0..BISECT {
        let mid = 0.5 * (lo + hi);
        if hits(dir * mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    Some(hi)
}

/// [`find`], with the Low LOD meshes of the parts that could be cams and followers taken from the
/// mesh cache on this thread (headless: `--report`).
pub fn find_cached(
    lib: &kb_ldraw::Library,
    cache: &kb_mesh::MeshCache,
    loaded: &LoadedScene,
    conn: &ConnView,
    mech: &Mechanism,
    driven: &[BodyId],
) -> Vec<Cam> {
    let pairs = pairs_to_measure(conn, mech, driven, Some(&conn.overrides.cams));
    let track = crate::track_cams::saved_track_pairs(mech, &conn.graph.cluster_of, &conn.overrides.cams);
    let chain = crate::chain_cams::saved_chain_pairs(mech, &conn.graph.cluster_of, &conn.overrides.cams);
    if pairs.is_empty() && track.is_empty() && chain.is_empty() {
        return Vec::new();
    }
    let mut wanted = vec![false; loaded.keys.len()];
    let needed = pairs
        .iter()
        .flat_map(|&(c, f)| parts_of(mech, &[subtree(mech, c), subtree(mech, f)].concat()))
        .chain(track.iter().flat_map(|t| crate::track_cams::parts_needed(mech, t)))
        .chain(chain.iter().flat_map(|t| crate::chain_cams::parts_needed(mech, t)));
    for p in needed {
        if let Some(&inst) = conn.inst_of.get(p as usize) {
            wanted[loaded.instance_key[inst as usize] as usize] = true;
        }
    }
    let settings = kb_mesh::BakeSettings { lod: kb_mesh::Lod::Low, ..Default::default() };
    let low: Vec<Option<Arc<LowMesh>>> = loaded
        .keys
        .iter()
        .enumerate()
        .map(|(k, key)| match key {
            kb_mesh::MeshKey::Library(n) if wanted[k] => cache.get(lib, n, &settings).map(|m| Arc::new(LowMesh::from_mesh(&m))),
            _ => None,
        })
        .collect();
    find(&low, loaded, conn, mech, driven)
}

/// Whether follower `f` can move up and down from where it is built, the rest of its linkage
/// following (driven slowly for a few steps: it gets most of the way).
pub(crate) fn free_ways(mech: &Mechanism, f: BodyId) -> (bool, bool) {
    let Some(kf) = mech.bodies[f as usize].coord else { return (false, false) };
    let way = |sign: f64| {
        let mut m = mech.clone();
        m.cams.clear();
        m.drivers.clear();
        m.reset();
        if !m.set_driver(f, sign * 0.5) {
            return false;
        }
        for _ in 0..4 {
            m.step(0.01);
        }
        // Most of the way it was driven (not just the slack before a stop).
        sign * m.q[kf] > 0.75 * 0.5 * 0.04
    };
    (way(1.0), way(-1.0))
}

/// The cam `c` makes of follower `f`, if its turn runs it into `f`.
/// `m` is a copy of `mech` at rest, posed while measuring and left at rest again.
fn measure(ix: &Interference, m: &mut Mechanism, mech: &Mechanism, c: BodyId, f: BodyId, off: &[(u32, u32)]) -> Vec<Cam> {
    let (cs, fs) = (subtree(mech, c), subtree(mech, f));
    let items = |bodies: &[BodyId]| -> Vec<u32> { (0..ix.world.len() as u32).filter(|&i| bodies.contains(&ix.world.body(i))).collect() };
    // Switched off: any part of the one against any of the other.
    let (cp, fp) = (parts_of(mech, &cs), parts_of(mech, &fs));
    if off.iter().any(|(a, b)| cp.contains(a) && fp.contains(b)) {
        return Vec::new();
    }
    let (ci, fi) = (items(&cs), items(&fs));
    let (Some(kc), Some(kf)) = (mech.bodies[c as usize].coord, mech.bodies[f as usize].coord) else { return Vec::new() };
    if ci.is_empty() || fi.is_empty() {
        return Vec::new();
    }
    let k = (kc, kf);
    let turns = mech.bodies[f as usize].axis.is_some();
    let range = if turns { (FIRST_TURN, MAX_TURN) } else { (FIRST_SLIDE, MAX_SLIDE) };
    let moving: Vec<BodyId> = cs.iter().chain(&fs).copied().collect();
    let pairs = meeting_pairs(ix, m, &moving, k, &ci, &fi);
    let mut cams =
        if turns && !pairs.is_empty() { measure_index(ix, m, &moving, k, &kb_collide::Pairs::new(&pairs), c, f) } else { Vec::new() };
    if cams.is_empty() {
        cams.extend(measure_posed(ix, m, &moving, k, range, mech, c, f, &ci, &fi).into_iter().flatten());
    }
    m.q[k.0] = 0.0;
    m.q[k.1] = 0.0;
    m.pose_only(&moving);
    cams
}

/// Item pairs that can meet: all of the cam's `ci` against all of the follower's `fi`, less those
/// overlapping all round with the follower where it is built (joined by design).
fn meeting_pairs(ix: &Interference, m: &mut Mechanism, moving: &[BodyId], k: (usize, usize), ci: &[u32], fi: &[u32]) -> Vec<(u32, u32)> {
    let all: Vec<(u32, u32)> = ci.iter().flat_map(|&a| fi.iter().map(move |&b| (a, b))).collect();
    let mut always: Option<Vec<(u32, u32)>> = None;
    for i in (0..SAMPLES).step_by(4) {
        let p = posed(m, moving, k, angle(i), 0.0);
        let now: Vec<(u32, u32)> = all.iter().copied().filter(|&(a, b)| ix.world.intersecting(a, b, p)).collect();
        always = Some(match always {
            None => now,
            Some(a) => a.into_iter().filter(|x| now.contains(x)).collect(),
        });
    }
    let always = always.unwrap_or_default();
    all.into_iter().filter(|x| !always.contains(x)).collect()
}

/// Turns of the cam traced to find an indexing drive: the first may start between steps.
const INDEX_TURNS: usize = 3;
/// The least step a turn that is an indexing drive (rad), and how closely the turns must repeat.
const INDEX_STEP: f64 = 0.1;
const INDEX_REPEAT: f64 = 0.01;

/// An indexing drive (a Geneva) `c` makes of follower `f` ([`INDEX_TURNS`] turns traced, the
/// follower moved only as far as `c` pushes it): its two walls, or none if the follower does not
/// move on by the same step each turn, or moves on more than the cam turns.
fn measure_index(
    ix: &Interference,
    m: &mut Mechanism,
    moving: &[BodyId],
    k: (usize, usize),
    pairs: &kb_collide::Pairs,
    c: BodyId,
    f: BodyId,
) -> Vec<Cam> {
    let mut hits = |m: &mut Mechanism, theta: f64, s: f64| {
        let p = posed(m, moving, k, theta, s);
        ix.world.first_intersecting(pairs, p)
    };
    // How far the follower must move from `s` along `dir` to clear the cam at `theta`.
    let clear_from = |m: &mut Mechanism, hits: &mut HitsMut<'_>, theta: f64, s: f64, dir: f64| {
        let (mut lo, mut hi) = (0.0, FIRST_TURN);
        while hits(m, theta, s + dir * hi).is_some() {
            lo = hi;
            hi *= 2.0;
            if hi > MAX_TURN {
                return None;
            }
        }
        for _ in 0..BISECT {
            let mid = 0.5 * (lo + hi);
            if hits(m, theta, s + dir * mid).is_some() {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        Some(hi)
    };
    let mut named = None;
    let mut s = 0.0;
    let mut trace: Vec<Vec<f64>> = Vec::new();
    for turn in 0..INDEX_TURNS {
        let mut this = Vec::with_capacity(SAMPLES);
        for i in 0..SAMPLES {
            let theta = std::f64::consts::TAU * turn as f64 + angle(i);
            if let Some(x) = hits(m, theta, s) {
                named.get_or_insert(x);
                // Pushed out the nearer way.
                let (up, down) = (clear_from(m, &mut hits, theta, s, 1.0), clear_from(m, &mut hits, theta, s, -1.0));
                s += match (up, down) {
                    (Some(u), Some(d)) if d < u => -d,
                    (Some(u), _) => u,
                    (None, Some(d)) => -d,
                    (None, None) => return Vec::new(),
                };
            }
            this.push(s);
        }
        trace.push(this);
    }
    let start = |t: usize| if t == 0 { 0.0 } else { trace[t - 1][SAMPLES - 1] };
    let steps: Vec<f64> = (1..INDEX_TURNS).map(|t| trace[t][SAMPLES - 1] - start(t)).collect();
    let step = steps[steps.len() - 1];
    let repeats = steps.iter().all(|&d| (d - step).abs() < INDEX_REPEAT)
        && (0..SAMPLES).all(|i| (trace[INDEX_TURNS - 1][i] - trace[INDEX_TURNS - 2][i] - step).abs() < INDEX_REPEAT);
    if std::env::var_os("KB_CAM_REPORT").is_some() {
        println!("indexing? b{c} turns b{f} on by {steps:?} a turn, repeating: {repeats}");
    }
    if step.abs() < INDEX_STEP || step.abs() > 0.75 * std::f64::consts::TAU || !repeats {
        return Vec::new();
    }
    // The walls about where the last turn traced it (less its turns' steps): how far it can fall
    // back and go on before it meets the cam at every degree.
    let back = (INDEX_TURNS - 1) as f64 * step;
    let base = std::f64::consts::TAU * (INDEX_TURNS - 1) as f64;
    let (mut lo, mut hi) = (Vec::with_capacity(SAMPLES), Vec::with_capacity(SAMPLES));
    for (i, &s) in trace[INDEX_TURNS - 1].iter().enumerate().take(SAMPLES) {
        let theta = base + angle(i);
        let wall = |m: &mut Mechanism, dir: f64| fall(m, &|m, t, d| hits(m, t, s + d), theta, dir, (FIRST_TURN, MAX_TURN)).map(|(d, _)| d);
        lo.push(wall(m, -1.0).map_or(f64::NAN, |d| s - d - back));
        hi.push(wall(m, 1.0).map_or(f64::NAN, |d| s + d - back));
    }
    let Some((a, b)) = named else { return Vec::new() };
    let parts = (ix.item_part[a as usize], ix.item_part[b as usize]);
    vec![
        Cam { cam: c, follower: f, profile: lo, side: 1.0, parts, step, far: false, travel: None, chain: None },
        Cam { cam: c, follower: f, profile: hi, side: -1.0, parts, step, far: false, travel: None, chain: None },
    ]
}

/// [`measure`] with the bodies that move, the coordinates, the follower's range and the items.
#[allow(clippy::too_many_arguments)]
fn measure_posed(
    ix: &Interference,
    m: &mut Mechanism,
    moving: &[BodyId],
    k: (usize, usize),
    range: (f64, f64),
    mech: &Mechanism,
    c: BodyId,
    f: BodyId,
    ci: &[u32],
    fi: &[u32],
) -> Option<Vec<Cam>> {
    // Item pairs that can meet: all of the cam's against all of the follower's, less those
    // overlapping all round with the follower where it is built (joined by design).
    let part = |i: u32| ix.item_part[i as usize];
    let all: Vec<(u32, u32)> = ci.iter().flat_map(|&a| fi.iter().map(move |&b| (a, b))).collect();
    let mut always: Option<Vec<(u32, u32)>> = None;
    let mut first_hit: Option<(usize, (u32, u32))> = None;
    for i in 0..SAMPLES {
        let p = posed(m, moving, k, angle(i), 0.0);
        let now: Vec<(u32, u32)> = all.iter().copied().filter(|&(a, b)| ix.world.intersecting(a, b, p)).collect();
        always = Some(match always {
            None => now.clone(),
            Some(a) => a.into_iter().filter(|x| now.contains(x)).collect(),
        });
        if first_hit.is_none()
            && let Some(&x) = now.first()
        {
            first_hit = Some((i, x));
        }
    }
    let always = always.unwrap_or_default();
    let pairs: Vec<(u32, u32)> = all.into_iter().filter(|x| !always.contains(x)).collect();
    if pairs.is_empty() {
        return None;
    }
    let tested = kb_collide::Pairs::new(&pairs);
    let hits = |m: &mut Mechanism, theta: f64, s: f64| {
        let p = posed(m, moving, k, theta, s);
        ix.world.first_intersecting(&tested, p)
    };
    // The way the cam pushes: where it cuts into the follower as built, the way that clears it
    // (the linkage deciding first: a spring at its stop lets the arm go one way only); else the
    // way the follower falls onto it soonest, turned round.
    let ways = free_ways(mech, f);
    let (side, named) = match first_hit.filter(|(_, x)| pairs.contains(x)) {
        Some((i, x)) => {
            let up = clear(m, moving, ix, k, &tested, angle(i), 1.0, range);
            let down = clear(m, moving, ix, k, &tested, angle(i), -1.0, range);
            let side = match (up, down) {
                (Some(_), Some(_)) if ways == (true, false) => 1.0,
                (Some(_), Some(_)) if ways == (false, true) => -1.0,
                (Some(u), Some(d)) if d < u => -1.0,
                (Some(_), _) => 1.0,
                (None, Some(_)) => -1.0,
                (None, None) => return None,
            };
            (side, x)
        }
        None => {
            let reach = |m: &mut Mechanism, dir: f64| {
                (0..SAMPLES).step_by(15).filter_map(|i| fall(m, &hits, angle(i), dir, range)).map(|(d, _)| d).fold(f64::INFINITY, f64::min)
            };
            let (up, down) = (reach(m, 1.0), reach(m, -1.0));
            if !up.is_finite() && !down.is_finite() {
                return None;
            }
            // It falls onto the cam going `towards`; the cam pushes the other way.
            let towards = if up < down { 1.0 } else { -1.0 };
            let x = (0..SAMPLES).find_map(|i| fall(m, &hits, angle(i), towards, range)).map(|(_, x)| x)?;
            (-towards, x)
        }
    };
    // The surface at every degree: how far the follower must move out where the cam cuts into it,
    // else how far it can fall onto it (nothing under it within its travel: a gap).
    let mut profile = Vec::with_capacity(SAMPLES);
    for i in 0..SAMPLES {
        let theta = angle(i);
        let value = if hits(m, theta, 0.0).is_some() {
            side * clear(m, moving, ix, k, &tested, theta, side, range)?
        } else {
            fall(m, &hits, theta, -side, range).map_or(f64::NAN, |(d, _)| -side * d)
        };
        profile.push(value);
    }
    let cam =
        Cam { cam: c, follower: f, profile, side, parts: (part(named.0), part(named.1)), step: 0.0, far: false, travel: None, chain: None };
    // It has to move the follower as it turns, under it for a good part of the turn.
    let (lo, hi) = cam.reach()?;
    let lift = if range.1 == MAX_TURN { LIFT_TURN } else { LIFT_SLIDE };
    let under = cam.profile.iter().filter(|v| !v.is_nan()).count() as f64 / SAMPLES as f64;
    if hi - lo < lift || under < UNDER {
        return None;
    }
    let far = far_wall(m, &hits, &cam, range);
    Some(std::iter::once(cam).chain(far).collect())
}

/// Which item pair cuts in with the cam at an angle and the follower at a place (`None`: clear).
pub(crate) type Hits<'a> = dyn Fn(&mut Mechanism, f64, f64) -> Option<(u32, u32)> + 'a;

/// The cam's face on the far side of the follower `near` pushes, if it has one: at every degree,
/// how far the follower can be lifted off the surface it rests on (from where it is built, over a
/// gap) before it meets the cam again within its travel; NaN where it meets nothing. Named by
/// `near`'s parts: one cam, two walls.
fn far_wall(m: &mut Mechanism, hits: &Hits, near: &Cam, range: (f64, f64)) -> Option<Cam> {
    let side = near.side;
    let mut profile = Vec::with_capacity(SAMPLES);
    for (i, &rest) in near.profile.iter().enumerate() {
        let rest = if rest.is_nan() { 0.0 } else { rest };
        let from = |m: &mut Mechanism, theta: f64, s: f64| hits(m, theta, rest + s);
        profile.push(fall(m, &from, angle(i), side, range).map_or(f64::NAN, |(d, _)| rest + side * d));
    }
    profile.iter().any(|v| !v.is_nan()).then(|| Cam { profile, side: -side, far: true, ..near.clone() })
}

/// How far the follower can move along `dir` from where it is built, at cam angle `theta`,
/// before it meets the cam (to within a millionth of its travel), and the item pair that meets;
/// `None` if nothing is in the way within its travel. In even steps ([`FALL_STEP`] first tries),
/// so a thin hub is not stepped over.
pub(crate) fn fall(m: &mut Mechanism, hits: &Hits, theta: f64, dir: f64, (first, max): (f64, f64)) -> Option<(f64, (u32, u32))> {
    let step = first * FALL_STEP;
    let mut lo = 0.0;
    let mut hi = step;
    let found = loop {
        if hi > max {
            return None;
        }
        if let Some(x) = hits(m, theta, dir * hi) {
            break x;
        }
        lo = hi;
        hi += step;
    };
    for _ in 0..BISECT {
        let mid = 0.5 * (lo + hi);
        if hits(m, theta, dir * mid).is_some() {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    Some((lo, found))
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{DAffine3, DVec3};
    use kb_connect::PartInst;
    use kb_partdata::{Conn, ConnKind, Gender, ResolvedPart, SecKind, Section};

    /// A part with pins and holes along Z at (x, y, z), and a box (its collision shape).
    fn part(pins: &[(f64, f64)], holes: &[(f64, f64)], bounds: Option<(DVec3, DVec3)>) -> PartInst {
        let at = |&(x, y): &(f64, f64), gender| Conn {
            id: "c".into(),
            spins: false,
            group: None,
            origin: DVec3::new(x, y, -30.0),
            axis: DVec3::Z,
            kind: ConnKind::Cyl {
                gender,
                sections: vec![Section { kind: SecKind::Round, radius: 6.0, length: 20.0 }],
                caps: (false, false),
                friction: false,
            },
        };
        let conns = pins.iter().map(|p| at(p, Gender::Male)).chain(holes.iter().map(|h| at(h, Gender::Female))).collect();
        PartInst {
            xform: DAffine3::IDENTITY,
            data: Arc::new(ResolvedPart { conns, features: vec![], dropped: 0, takes_studs: None, link: None, under: Default::default() }),
            bounds,
        }
    }

    /// A frame with two pins; on one a lobe sticking out 40 along X, on the other (100 along) an
    /// arm reaching back over the lobe's axle, 20 above it. The lobe is driven.
    fn lobe_and_arm() -> (Mechanism, Interference, BodyId, BodyId) {
        let parts = [
            part(&[(0.0, 0.0), (100.0, 0.0)], &[], None),
            part(&[], &[(0.0, 0.0)], Some((DVec3::new(-10.0, -10.0, 0.0), DVec3::new(40.0, 10.0, 10.0)))),
            part(&[], &[(100.0, 0.0)], Some((DVec3::new(-20.0, 20.0, 0.0), DVec3::new(100.0, 26.0, 10.0)))),
        ];
        let g = kb_connect::build(&parts);
        let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
        let body = |p: u32| m.bodies.iter().position(|b| b.parts.contains(&p)).unwrap() as BodyId;
        let (cam, arm) = (body(1), body(2));
        m.set_driver(cam, 1.0);
        let items: Vec<kb_collide::Item> = [1u32, 2]
            .iter()
            .map(|&p| {
                let (lo, hi) = parts[p as usize].bounds.unwrap();
                kb_collide::Item {
                    proxy: Arc::new(kb_collide::Proxy::cuboid(lo.as_vec3().into(), hi.as_vec3().into(), kb_collide::INSET)),
                    xform: parts[p as usize].xform,
                    body: g.cluster_of[p as usize],
                }
            })
            .collect();
        let world = kb_collide::World::new(items, Vec::new(), &|_, _| None);
        (m, Interference { world: Arc::new(world), item_part: Arc::new(vec![1, 2]) }, cam, arm)
    }

    /// [`lobe_and_arm`] with a cap on the lobe over the arm's far side: a block 14 LDU past the
    /// arm (as built) fixed to the lobe by two pins, so it turns with it. Returns the mechanism,
    /// the collision world, the lobe's and the arm's bodies.
    fn lobe_arm_and_cap() -> (Mechanism, Interference, BodyId, BodyId) {
        let parts = [
            part(&[(0.0, 0.0), (100.0, 0.0)], &[], None),
            part(&[], &[(0.0, 0.0), (20.0, 0.0), (30.0, 0.0)], Some((DVec3::new(-10.0, -10.0, 0.0), DVec3::new(40.0, 10.0, 10.0)))),
            part(&[], &[(100.0, 0.0)], Some((DVec3::new(-20.0, 20.0, 0.0), DVec3::new(100.0, 26.0, 10.0)))),
            part(&[(20.0, 0.0), (30.0, 0.0)], &[], Some((DVec3::new(-10.0, 40.0, 0.0), DVec3::new(10.0, 50.0, 10.0)))),
        ];
        let g = kb_connect::build(&parts);
        let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
        let body = |p: u32| m.bodies.iter().position(|b| b.parts.contains(&p)).unwrap() as BodyId;
        let (cam, arm) = (body(1), body(2));
        assert_eq!(body(3), cam, "the cap turns with the lobe");
        m.set_driver(cam, 1.0);
        let items: Vec<kb_collide::Item> = [1u32, 2, 3]
            .iter()
            .map(|&p| {
                let (lo, hi) = parts[p as usize].bounds.unwrap();
                kb_collide::Item {
                    proxy: Arc::new(kb_collide::Proxy::cuboid(lo.as_vec3().into(), hi.as_vec3().into(), kb_collide::INSET)),
                    xform: parts[p as usize].xform,
                    body: g.cluster_of[p as usize],
                }
            })
            .collect();
        let world = kb_collide::World::new(items, Vec::new(), &|_, _| None);
        (m, Interference { world: Arc::new(world), item_part: Arc::new(vec![1, 2, 3]) }, cam, arm)
    }

    #[test]
    fn a_cam_reaching_round_the_far_side_is_a_second_wall_and_the_arm_cannot_pass_through_it() {
        let (mut m, ix, cam, arm) = lobe_arm_and_cap();
        let cams = find_in(&ix, &m, &[], &[], &AtomicBool::new(false));
        assert_eq!(cams.len(), 2, "the lobe and its far face: {:?}", cams.iter().map(|c| (c.cam, c.follower, c.far)).collect::<Vec<_>>());
        let (near, far) = (&cams[0], &cams[1]);
        assert!(!near.far && far.far);
        assert_eq!((far.cam, far.follower, far.parts, far.side), (cam, arm, near.parts, -near.side));
        // As built the arm is 10 LDU off the lobe and 14 short of the cap: resting on the lobe it
        // can be lifted about 24 LDU (some 0.24 rad about its pin 100 away) before the cap.
        let gap = near.side * (far.profile[0] - near.profile[0]);
        assert!(gap > 0.18 && gap < 0.3, "room between the walls as built: {gap}");
        assert!(
            (0..SAMPLES)
                .all(|i| far.profile[i].is_nan() || near.profile[i].is_nan() || near.side * (far.profile[i] - near.profile[i]) > 0.0)
        );
        assert!(far.profile.iter().any(|v| v.is_nan()), "the cap is over the arm only part of the turn");
        // Lobe held still, the arm driven off the lobe: it stops at the cap.
        m.set_cams(cams.clone());
        m.drivers.clear();
        m.set_driver(cam, 0.0);
        let side = near.side;
        m.set_driver(arm, side * 1.0);
        let kf = m.bodies[arm as usize].coord.unwrap();
        for _ in 0..200 {
            m.step(0.005);
        }
        assert!((m.q[kf] - far.profile[0]).abs() < 0.01, "stopped at the cap: {} against {}", m.q[kf], far.profile[0]);
        // Without the far wall it would have gone on through.
        let (mut m2, _, _, _) = lobe_arm_and_cap();
        m2.set_cams(vec![near.clone()]);
        m2.drivers.clear();
        m2.set_driver(cam, 0.0);
        m2.set_driver(arm, side * 1.0);
        for _ in 0..200 {
            m2.step(0.005);
        }
        assert!(side * (m2.q[kf] - far.profile[0]) > 0.5, "passes through with one wall: {}", m2.q[kf]);
    }

    #[test]
    fn a_plain_lobe_has_no_far_wall() {
        let (m, ix, _, _) = lobe_and_arm();
        let cams = find_in(&ix, &m, &[], &[], &AtomicBool::new(false));
        assert!(cams.iter().all(|c| !c.far), "nothing past the arm");
    }

    /// Each graph part's body in `m` (parts 0..`n`).
    fn clusters(m: &Mechanism, n: u32) -> Vec<BodyId> {
        (0..n).map(|p| m.bodies.iter().position(|b| b.parts.contains(&p)).unwrap() as BodyId).collect()
    }

    #[test]
    fn a_saved_pair_is_measured_with_its_driver_as_the_cam_never_the_other_way_round() {
        let (m, _, cam, arm) = lobe_and_arm();
        let cl = clusters(&m, 3);
        assert_eq!(saved_pairs(&m, &cl, &[], &[(1, 2)]), vec![(cam, arm)]);
        assert_eq!(saved_pairs(&m, &cl, &[], &[(2, 1)]), vec![(arm, cam)], "picked the other way, the arm drives");
        let name = |p: u32| format!("part {p}");
        assert_eq!(why_not(&m, &cl, 1, 2, &name), None);
        assert_eq!(why_not(&m, &cl, 2, 1, &name), None);
    }

    #[test]
    fn a_pick_that_cannot_be_a_cam_says_why() {
        let (m, _, _, _) = lobe_and_arm();
        let cl = clusters(&m, 3);
        let name = |p: u32| format!("part {p}");
        let frame_pushed = why_not(&m, &cl, 1, 0, &name).unwrap();
        assert!(frame_pushed.contains("part 0 doesn't turn or slide"), "{frame_pushed}");
        let frame_drives = why_not(&m, &cl, 0, 2, &name).unwrap();
        assert!(frame_drives.contains("part 0 doesn't turn"), "{frame_drives}");
        assert!(why_not(&m, &cl, 1, 1, &name).unwrap().contains("move together"));
    }

    #[test]
    fn a_plunger_on_two_guides_that_nothing_moves_yet_can_be_picked_as_a_follower_and_then_slides() {
        // A frame with a pin (the lobe turns on it) and two axles along X; a plunger with a round
        // hole on each axle. Held still as built: nothing moves it.
        let cyl = |origin: DVec3, axis: DVec3, gender, kind, length: f64| Conn {
            id: "c".into(),
            spins: false,
            group: None,
            origin,
            axis,
            kind: ConnKind::Cyl { gender, sections: vec![Section { kind, radius: 6.0, length }], caps: (false, false), friction: false },
        };
        let piece = |conns: Vec<Conn>| PartInst {
            xform: DAffine3::IDENTITY,
            data: Arc::new(ResolvedPart { conns, features: vec![], dropped: 0, takes_studs: None, link: None, under: Default::default() }),
            bounds: None,
        };
        let guide = |y: f64| cyl(DVec3::new(-100.0, y, 40.0), DVec3::X, Gender::Male, SecKind::Axle, 400.0);
        let sleeve = |y: f64| cyl(DVec3::new(60.0, y, 40.0), DVec3::X, Gender::Female, SecKind::Round, 20.0);
        let parts = [
            piece(vec![cyl(DVec3::new(0.0, 0.0, -30.0), DVec3::Z, Gender::Male, SecKind::Round, 20.0), guide(-60.0), guide(-80.0)]),
            piece(vec![cyl(DVec3::new(0.0, 0.0, -30.0), DVec3::Z, Gender::Female, SecKind::Round, 20.0)]),
            piece(vec![sleeve(-60.0), sleeve(-80.0)]),
        ];
        let g = kb_connect::build(&parts);
        let m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
        let plunger = g.cluster_of[2];
        assert!(m.bodies[plunger as usize].slide.is_some() && m.bodies[plunger as usize].coord.is_none(), "held still as built");
        let name = |p: u32| format!("part {p}");
        assert_eq!(why_not(&m, &g.cluster_of, 1, 2, &name), None, "it can be made the lobe's follower");
        let frame = why_not(&m, &g.cluster_of, 1, 0, &name).unwrap();
        assert!(frame.contains("part 0 doesn't turn or slide"), "{frame}");
        let other_way = why_not(&m, &g.cluster_of, 2, 1, &name).unwrap();
        assert!(other_way.contains("part 2 doesn't turn"), "{other_way}");
        // Saved, it slides, and the pair is one to measure.
        let ov = kb_connect::Overrides { cams: vec![(1, 2)], ..Default::default() };
        let (g, _) = kb_connect::build_with(&parts, &[], &ov);
        let m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
        assert!(m.bodies[g.cluster_of[2] as usize].coord.is_some(), "it slides freely");
        assert_eq!(saved_pairs(&m, &g.cluster_of, &[], &[(1, 2)]), vec![(g.cluster_of[1], g.cluster_of[2])]);
    }

    #[test]
    fn a_lobe_turning_into_an_arm_is_measured_all_round() {
        let (m, ix, cam, arm) = lobe_and_arm();
        let cams = find_in(&ix, &m, &[], &[], &AtomicBool::new(false));
        assert_eq!(cams.len(), 1, "one cam, the driven lobe: {:?}", cams.iter().map(|c| (c.cam, c.follower)).collect::<Vec<_>>());
        let c = &cams[0];
        assert_eq!((c.cam, c.follower, c.parts), (cam, arm, (1, 2)));
        assert_eq!(c.profile.len(), SAMPLES);
        // The surface along the way the lobe pushes: as built (the lobe along X, the arm 10 LDU
        // above it) the arm can fall a little onto it; pointing up (41 LDU out against the arm
        // 20 up) it lifts the arm, turned about its pin at x 100, by some degrees.
        let along = |v: f64| c.side * v;
        assert!(along(c.profile[0]) < -0.01, "falls onto the lobe as built: {}", c.profile[0]);
        let (lo, hi) = c.reach().unwrap();
        assert!(hi > 0.1 && hi < 0.6, "lifted by {hi}");
        assert!(lo < 0.0, "rests below where it is built somewhere: {lo}");
        assert!(c.profile.iter().all(|v| !v.is_nan()), "the lobe is under the arm all round");
    }

    /// A Geneva drive in boxes: a star of four spokes (69 out, 18 wide) on an axle at the origin,
    /// and a crank on an axle 84.85 along X whose pusher (12 across) is 60 out from it, pointing
    /// away from the star. Returns the mechanism, the collision world, the crank's and the star's
    /// bodies.
    fn geneva() -> (Mechanism, Interference, BodyId, BodyId) {
        let cyl = |x: f64, z: f64, len: f64, gender, kind| Conn {
            id: "c".into(),
            spins: false,
            group: None,
            origin: DVec3::new(x, 0.0, z),
            axis: DVec3::Z,
            kind: ConnKind::Cyl {
                gender,
                sections: vec![Section { kind, radius: 6.0, length: len }],
                caps: (false, false),
                friction: false,
            },
        };
        let piece = |conns: Vec<Conn>, bounds: Option<(DVec3, DVec3)>, xform: DAffine3| PartInst {
            xform,
            data: Arc::new(ResolvedPart { conns, features: vec![], dropped: 0, takes_studs: None, link: None, under: Default::default() }),
            bounds,
        };
        let d = 84.85;
        let mut parts = vec![
            piece(
                vec![cyl(0.0, -30.0, 20.0, Gender::Female, SecKind::Round), cyl(d, -30.0, 20.0, Gender::Female, SecKind::Round)],
                None,
                DAffine3::IDENTITY,
            ),
            piece(vec![cyl(0.0, -30.0, 60.0, Gender::Male, SecKind::Axle)], None, DAffine3::IDENTITY),
            piece(vec![cyl(d, -30.0, 60.0, Gender::Male, SecKind::Axle)], None, DAffine3::IDENTITY),
            piece(
                vec![cyl(0.0, 0.0, 10.0, Gender::Female, SecKind::Axle)],
                Some((DVec3::new(54.0, -6.0, -10.0), DVec3::new(66.0, 6.0, 20.0))),
                DAffine3::from_translation(DVec3::new(d, 0.0, 0.0)),
            ),
        ];
        for k in 0..4 {
            let turn = DAffine3::from_rotation_z(0.3 + std::f64::consts::FRAC_PI_2 * f64::from(k));
            parts.push(piece(
                vec![cyl(0.0, 0.0, 10.0, Gender::Female, SecKind::Axle)],
                Some((DVec3::new(-5.0, -9.0, 0.0), DVec3::new(69.0, 9.0, 10.0))),
                turn,
            ));
        }
        let g = kb_connect::build(&parts);
        let m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
        let body = |p: u32| g.cluster_of[p as usize];
        let boxed: Vec<u32> = (3..parts.len() as u32).collect();
        let items: Vec<kb_collide::Item> = boxed
            .iter()
            .map(|&p| {
                let (lo, hi) = parts[p as usize].bounds.unwrap();
                kb_collide::Item {
                    proxy: Arc::new(kb_collide::Proxy::cuboid(lo.as_vec3().into(), hi.as_vec3().into(), kb_collide::INSET)),
                    xform: parts[p as usize].xform,
                    body: g.cluster_of[p as usize],
                }
            })
            .collect();
        let world = kb_collide::World::new(items, Vec::new(), &|_, _| None);
        (m, Interference { world: Arc::new(world), item_part: Arc::new(boxed) }, body(3), body(4))
    }

    #[test]
    fn a_geneva_is_found_as_an_indexing_drive_and_steps_its_star_a_quarter_turn_a_turn() {
        let (mut m, ix, crank, star) = geneva();
        assert_ne!(crank, star);
        assert_eq!(m.bodies[crank as usize].parent, Some(m.ground));
        let cams = find_in(&ix, &m, &[], &[], &AtomicBool::new(false));
        assert_eq!(cams.len(), 2, "a wall each side: {:?}", cams.iter().map(|c| (c.cam, c.follower, c.side, c.step)).collect::<Vec<_>>());
        assert!(cams.iter().all(|c| (c.cam, c.follower) == (crank, star)));
        let step = cams[0].step;
        assert!((step.abs() - std::f64::consts::FRAC_PI_2).abs() < 0.01, "a quarter turn a turn: {step}");
        m.set_cams(cams);
        m.set_driver(crank, 1.0);
        let (kc, ks) = (m.bodies[crank as usize].coord.unwrap(), m.bodies[star as usize].coord.unwrap());
        let dt = 0.005;
        let mut at_turn = Vec::new();
        let mut still = 0usize;
        let mut last = 0.0;
        for i in 0..(4.0 * std::f64::consts::TAU / dt) as usize {
            m.step(dt);
            if (m.q[ks] - last).abs() < 1e-9 {
                still += 1;
            }
            last = m.q[ks];
            if ((i + 1) as f64 * dt) % std::f64::consts::TAU < dt {
                at_turn.push(m.q[ks]);
            }
        }
        assert!((m.q[kc] - 4.0 * std::f64::consts::TAU).abs() < 0.01, "the crank keeps its speed: {}", m.q[kc]);
        // After the first turn (it may start between steps), a whole step each turn.
        for w in at_turn.windows(2).skip(1) {
            assert!((w[1] - w[0] - step).abs() < 0.02, "a step a turn: {at_turn:?}");
        }
        // And still most of the time: the pin is in a slot for a quarter of the turn.
        let steps = (4.0 * std::f64::consts::TAU / dt) as usize;
        assert!(still as f64 > 0.6 * steps as f64, "still between steps: {still} of {steps}");
    }

    #[test]
    fn a_cam_switched_off_is_not_found() {
        let (m, ix, ..) = lobe_and_arm();
        assert!(find_in(&ix, &m, &[(1, 2)], &[], &AtomicBool::new(false)).is_empty());
    }

    #[test]
    fn the_cam_lifts_an_arm_with_weight_and_it_rides_back_down_on_the_lobe() {
        let (mut m, ix, cam, arm) = lobe_and_arm();
        let cams = find_in(&ix, &m, &[], &[], &AtomicBool::new(false));
        m.set_cams(cams);
        // The arm weighs 20 g in the middle of its reach, over the lobe's axle; the arm is below
        // the lobe (+Y is down), so gravity here pulls up, onto it.
        let mut masses = vec![kb_mech::dynamics::BodyMass::default(); m.bodies.len()];
        masses[arm as usize] =
            kb_mech::dynamics::BodyMass { mass_kg: 0.02, com: DVec3::new(40.0, 23.0, 5.0), inertia: glam::DMat3::IDENTITY * 1e-9 };
        m.spring_physics = Some(kb_mech::dynamics::SpringPhysics {
            masses,
            stiffness: 0.0,
            damping: 0.0,
            gravity: -kb_mech::dynamics::GRAVITY,
            coulomb: Vec::new(),
        });
        m.rebuild_islands();
        let (kc, kf) = (m.bodies[cam as usize].coord.unwrap(), m.bodies[arm as usize].coord.unwrap());
        let side = m.cams[0].side;
        let (mut lowest, mut highest) = (f64::INFINITY, f64::NEG_INFINITY);
        // Two full turns at 1 rad/s.
        for _ in 0..(2.0 * std::f64::consts::TAU / 0.005) as usize {
            m.step(0.005);
            let gap = m.cam_gap(0).unwrap();
            assert!(gap > -1e-3, "never into the lobe: {gap} at {:.2}", m.q[kc]);
            lowest = lowest.min(side * m.q[kf]);
            highest = highest.max(side * m.q[kf]);
        }
        let (lo, hi) = m.cams[0].reach().unwrap();
        assert!((highest - hi).abs() < 0.02, "lifted to the top: {highest} of {hi}");
        assert!((lowest - lo).abs() < 0.02, "and fell back onto the lobe: {lowest} of {lo}");
    }
}
