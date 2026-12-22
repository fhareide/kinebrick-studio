//! Track cams, measured: a part that stays put beside a track (a ramp on a tower) and a follower
//! on a vehicle that keeps to the track (a bucket on a hinge, an arm on a pin). The cam's "angle"
//! is how far the vehicle has gone along its path ([`kb_mech::cam::Travel`]).
//!
//! - **Picked** as a saved pair (`0 !KINEBRICK CAM a=<ramp id> b=<follower id> track`, from
//!   **Make cam**): `a` on anything not on the vehicle, `b` on a part of a vehicle on a path that
//!   turns or slides on it. A plain `CAM` line whose pair is this way round is one too.
//! - **Measured** once as the model loads, against the parts' collision shapes: the vehicle is
//!   set down along its path every [`STEP`] LDU (turned with the path, its frame's middle on the
//!   line as it is built), and at each place the follower's lowest place that does not cut into
//!   the ramp is found, as a turning cam's is round its turn. The ramp is taken where it is built.

use crate::cams::{self, FIRST_SLIDE, FIRST_TURN, Hits, MAX_SLIDE, MAX_TURN};
use crate::interference::Interference;
use glam::{DAffine3, DMat3, DVec3};
use kb_mech::cam::{Cam, Travel};
use kb_mech::{BodyId, Mechanism};

/// The vehicle is set down along its path this far apart (LDU).
pub const STEP: f64 = 2.0;
/// Bisections of the follower's clearing search.
const BISECT: usize = 20;
/// A ramp that moves the follower less than this (rad, or LDU on a slide) is no cam.
const LIFT_TURN: f64 = 0.02;
const LIFT_SLIDE: f64 = 0.5;

/// A track cam to measure: the ramp's body, the follower's body (the body on the vehicle that
/// turns or slides), which vehicle (index into [`Mechanism::floors`]), and the saved part pair.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrackPair {
    pub cam: BodyId,
    pub follower: BodyId,
    pub vehicle: usize,
    pub parts: (u32, u32),
}

/// The track cam graph parts `a` (the ramp) and `b` (the follower) make, if they can: `b` is on
/// a vehicle on a path, on a body of it that turns or slides, and `a` is on nothing of that
/// vehicle.
pub fn track_pair(mech: &Mechanism, cluster_of: &[BodyId], a: u32, b: u32) -> Option<TrackPair> {
    let (ba, bb) = (*cluster_of.get(a as usize)?, *cluster_of.get(b as usize)?);
    let (vehicle, floor) = mech.floors().enumerate().find(|(_, f)| f.path.is_some() && cams::under(mech, bb, f.world))?;
    let frame = *floor.chain.last()?;
    if cams::under(mech, ba, floor.world) {
        return None;
    }
    // The follower: the first body from the part up that turns or slides on the vehicle.
    let mut x = bb;
    let follower = loop {
        if x == frame || floor.chain.contains(&x) {
            return None;
        }
        if mech.bodies[x as usize].coord.is_some() {
            break x;
        }
        x = mech.bodies[x as usize].parent?;
    };
    Some(TrackPair { cam: ba, follower, vehicle, parts: (a, b) })
}

/// The saved pairs among `only` that are track cams.
pub fn saved_track_pairs(mech: &Mechanism, cluster_of: &[BodyId], only: &[(u32, u32)]) -> Vec<TrackPair> {
    let mut out: Vec<TrackPair> = Vec::new();
    for &(a, b) in only {
        if let Some(p) = track_pair(mech, cluster_of, a, b)
            && !out.iter().any(|q| (q.cam, q.follower) == (p.cam, p.follower))
        {
            out.push(p);
        }
    }
    out
}

/// The parts measuring `pair` needs the shapes of: the ramp's body's, and the follower's and
/// what rides on it.
pub fn parts_needed(mech: &Mechanism, pair: &TrackPair) -> Vec<u32> {
    let mut out = mech.bodies[pair.cam as usize].parts.clone();
    for b in cams::subtree(mech, pair.follower) {
        out.extend(mech.bodies[b as usize].parts.iter().copied());
    }
    out
}

/// A box's eight corners.
fn corners((lo, hi): (DVec3, DVec3)) -> impl Iterator<Item = DVec3> {
    (0..8).map(move |k| DVec3::new([lo.x, hi.x][k & 1], [lo.y, hi.y][(k >> 1) & 1], [lo.z, hi.z][k >> 2]))
}

/// The box round `b` moved by `pose`.
fn moved((lo, hi): (DVec3, DVec3), pose: &DAffine3) -> (DVec3, DVec3) {
    corners((lo, hi)).map(|p| pose.transform_point3(p)).fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(a, b), p| (a.min(p), b.max(p)))
}

fn overlap(a: (DVec3, DVec3), b: (DVec3, DVec3), margin: f64) -> bool {
    (a.0 - margin).cmple(b.1).all() && (b.0 - margin).cmple(a.1).all()
}

/// Measures the track cam `pair` against the collision world `ix`; `None` when the follower
/// never meets the ramp as the vehicle passes (or meets it only where it cannot clear it).
pub fn measure(ix: &Interference, mech: &Mechanism, pair: &TrackPair) -> Option<Cam> {
    let report = std::env::var_os("KB_CAM_REPORT").is_some();
    let floor = mech.floors().nth(pair.vehicle)?.clone();
    let path = floor.path.as_ref()?;
    let frame = *floor.chain.last()?;
    let line = path.lines[path.guides.first()?.line].clone();
    let length = line.length();
    let kf = mech.bodies[pair.follower as usize].coord?;
    let turns = mech.bodies[pair.follower as usize].axis.is_some();
    let range = if turns { (FIRST_TURN, MAX_TURN) } else { (FIRST_SLIDE, MAX_SLIDE) };
    // On a copy with everything where it is built.
    let mut m = mech.clone();
    m.cams.clear();
    m.q.iter_mut().for_each(|q| *q = 0.0);
    m.update_poses();
    let moving = cams::subtree(mech, floor.world);
    let centre = m.bodies[frame as usize].center;
    let near0 = line.nearest(centre)?;
    let offset = DVec3::new(centre.x - near0.point.x, 0.0, centre.z - near0.point.z);
    let root = floor.root.clone();
    // Which way the root joint's turn about Y goes (its axis may point either way).
    let yaw_sign = {
        m.q[root[3]] = 0.1;
        m.pose_only(&moving);
        let d = m.poses[frame as usize].matrix3 * DVec3::X;
        m.q[root[3]] = 0.0;
        if d.dot(DMat3::from_rotation_y(0.1) * DVec3::X) > 0.999 { 1.0 } else { -1.0 }
    };
    // Sets the vehicle down `s` along the line (its frame's middle over it as built, turned with
    // the line). `None` off an open line's ends.
    let place = |m: &mut Mechanism, s: f64| -> Option<()> {
        let (p, t) = line.at(s)?;
        let t0 = near0.tangent;
        let psi = t0.cross(t).y.atan2(t0.dot(t));
        let target = p + DMat3::from_rotation_y(psi) * offset;
        m.q[root[0]] = target.x - centre.x;
        m.q[root[1]] = 0.0;
        m.q[root[2]] = target.z - centre.z;
        m.q[root[3]] = yaw_sign * psi;
        Some(())
    };
    let items = |pred: &dyn Fn(BodyId) -> bool| -> Vec<u32> { (0..ix.world.len() as u32).filter(|&i| pred(ix.world.body(i))).collect() };
    let cam_items = items(&|b| b == pair.cam);
    let fol_bodies = cams::subtree(mech, pair.follower);
    let fol_items = items(&|b| fol_bodies.contains(&b));
    if cam_items.is_empty() || fol_items.is_empty() {
        return None;
    }
    let cam_boxes: Vec<(DVec3, DVec3)> = cam_items.iter().map(|&i| ix.world.rest_box(i)).collect();
    // The follower's reach: a ball round its joint (its parent's rest coordinates) that holds
    // all of it however it turns, or slides over its travel.
    let body = &mech.bodies[pair.follower as usize];
    let parent = body.parent?;
    let hinge = body.axis.map_or_else(|| m.bodies[pair.follower as usize].center, |a| a.point);
    let mut reach = fol_items.iter().flat_map(|&i| corners(ix.world.rest_box(i))).map(|p| p.distance(hinge)).fold(0.0, f64::max) + 2.0;
    if !turns {
        reach += MAX_SLIDE;
    }
    // The ramp's parts near the follower with the vehicle `s` along: none, nothing to measure.
    let near_cam = |m: &mut Mechanism, s: f64| -> Vec<usize> {
        if place(m, s).is_none() {
            return Vec::new();
        }
        m.q[kf] = 0.0;
        m.pose_only(&moving);
        let h = m.poses[parent as usize].transform_point3(hinge);
        let ball = (h - DVec3::splat(reach), h + DVec3::splat(reach));
        cam_boxes.iter().enumerate().filter(|(_, b)| overlap(**b, ball, 0.0)).map(|(k, _)| k).collect()
    };
    let n = (length / STEP).ceil().max(1.0) as usize;
    let along = |i: usize| length * i as f64 / n as f64;
    let near: Vec<Vec<usize>> = (0..n).map(|i| near_cam(&mut m, along(i))).collect();
    // Which item pair cuts in with the vehicle `s` along and the follower at `q`.
    let hits = |m: &mut Mechanism, s: f64, q: f64| -> Option<(u32, u32)> {
        let i = ((s / length * n as f64).round() as usize).min(n - 1);
        if near[i].is_empty() {
            return None;
        }
        place(m, s)?;
        m.q[kf] = q;
        m.pose_only(&moving);
        for &fi in &fol_items {
            let fb = moved(ix.world.rest_box(fi), &m.poses[ix.world.body(fi) as usize]);
            for &k in &near[i] {
                if overlap(cam_boxes[k], fb, 0.5) && ix.world.intersecting(cam_items[k], fi, &m.poses) {
                    return Some((cam_items[k], fi));
                }
            }
        }
        None
    };
    // How far the follower must move along `dir` to clear the ramp at `s`.
    let clear = |m: &mut Mechanism, s: f64, dir: f64| -> Option<f64> {
        let (first, max) = range;
        let (mut lo, mut hi) = (0.0, first);
        while hits(m, s, dir * hi).is_some() {
            lo = hi;
            hi *= 2.0;
            if hi > max {
                return None;
            }
        }
        for _ in 0..BISECT {
            let mid = 0.5 * (lo + hi);
            if hits(m, s, dir * mid).is_some() {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        Some(hi)
    };
    // The way the ramp pushes: where it first cuts into the follower riding past as built, the
    // way that clears it (the follower's linkage deciding first), else the nearer.
    let first_hit = (0..n).filter(|&i| !near[i].is_empty()).find_map(|i| hits(&mut m, along(i), 0.0).map(|x| (i, x)));
    let Some((first, named)) = first_hit else {
        if report {
            println!("track cam b{} on b{}: the follower never meets it along the path", pair.cam, pair.follower);
        }
        return None;
    };
    let ways = cams::free_ways(mech, pair.follower);
    let (up, down) = (clear(&mut m, along(first), 1.0), clear(&mut m, along(first), -1.0));
    let side = match (up, down) {
        (Some(_), Some(_)) if ways == (true, false) => 1.0,
        (Some(_), Some(_)) if ways == (false, true) => -1.0,
        (Some(u), Some(d)) if d < u => -1.0,
        (Some(_), _) => 1.0,
        (None, Some(_)) => -1.0,
        (None, None) => return None,
    };
    let hits_dyn: &Hits = &hits;
    let mut profile = Vec::with_capacity(n);
    let mut blocked = 0;
    for (i, near_i) in near.iter().enumerate() {
        let s = along(i);
        let value = if near_i.is_empty() {
            f64::NAN
        } else if hits(&mut m, s, 0.0).is_some() {
            match clear(&mut m, s, side) {
                Some(d) => side * d,
                // Past the follower's travel: as far as it goes (the vehicle is held there).
                None => {
                    blocked += 1;
                    side * range.1
                }
            }
        } else {
            cams::fall(&mut m, hits_dyn, s, -side, range).map_or(f64::NAN, |(d, _)| -side * d)
        };
        profile.push(value);
    }
    let parts = (ix.item_part[named.0 as usize], ix.item_part[named.1 as usize]);
    let travel = Travel { body: frame, point: centre, line, length };
    let cam =
        Cam { cam: pair.cam, follower: pair.follower, profile, side, parts, step: 0.0, far: false, travel: Some(travel), chain: None };
    let (lo, hi) = cam.reach()?;
    if report {
        let under = cam.profile.iter().filter(|v| !v.is_nan()).count();
        println!(
            "track cam b{} on b{} (parts {:?}): side {side}, lifts {lo:.3}..{hi:.3} over {under} of {n} places, {blocked} past its travel",
            pair.cam, pair.follower, cam.parts
        );
    }
    if hi - lo < if turns { LIFT_TURN } else { LIFT_SLIDE } {
        return None;
    }
    Some(cam)
}

#[cfg(test)]
mod tests {
    use super::*;
    use kb_connect::{Overrides, PartInst};
    use kb_partdata::{Conn, ConnKind, Gender, ResolvedPart, SecKind, Section};
    use std::sync::Arc;

    fn part(conns: Vec<(DVec3, Gender, SecKind, f64)>, bounds: Option<(DVec3, DVec3)>) -> PartInst {
        let conns = conns
            .into_iter()
            .map(|(origin, gender, kind, length)| Conn {
                id: "c".into(),
                spins: false,
                group: None,
                origin,
                axis: DVec3::Z,
                kind: ConnKind::Cyl {
                    gender,
                    sections: vec![Section { kind, radius: 6.0, length }],
                    caps: (false, false),
                    friction: false,
                },
            })
            .collect();
        PartInst {
            xform: DAffine3::IDENTITY,
            data: Arc::new(ResolvedPart { conns, features: vec![], dropped: 0, takes_studs: None, link: None, under: Default::default() }),
            bounds,
        }
    }

    /// A cart on a floor and a straight path along X (frame, two rollers of 20 LDU, an arm on a
    /// pin in the frame's middle hanging 16 LDU down at its tip 30..40 along X), and a block
    /// beside the path, 300..340 along X, whose top is 10 LDU under the arm's pin (and which stays off the floor). Returns the
    /// mechanism, the collision world (the arm and the block) and each part's body.
    fn cart_and_block() -> (Mechanism, Interference, Vec<BodyId>) {
        let hole = |x: f64| (DVec3::new(x, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0);
        let roller = |x: f64| {
            part(
                vec![(DVec3::new(x, 0.0, -30.0), Gender::Male, SecKind::Axle, 40.0)],
                Some((DVec3::new(x - 20.0, -20.0, -15.0), DVec3::new(x + 20.0, 20.0, 15.0))),
            )
        };
        let parts = [
            part(vec![hole(-40.0), hole(40.0), hole(0.0)], None),
            roller(-40.0),
            roller(40.0),
            part(
                vec![(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Round, 20.0)],
                Some((DVec3::new(30.0, 0.0, -10.0), DVec3::new(40.0, 16.0, 10.0))),
            ),
            part(vec![], Some((DVec3::new(300.0, 10.0, -10.0), DVec3::new(340.0, 18.0, 10.0)))),
        ];
        let ov = Overrides { floor: true, path: vec![[-1000.0, 0.0], [1000.0, 0.0]], ..Default::default() };
        let (g, _) = kb_connect::build_with(&parts, &[], &ov);
        let m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
        let items: Vec<kb_collide::Item> = [3u32, 4]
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
        (m, Interference { world: Arc::new(world), item_part: Arc::new(vec![3, 4]) }, g.cluster_of)
    }

    #[test]
    fn a_block_beside_the_path_tips_the_arm_of_a_cart_only_where_the_cart_passes_it() {
        let (m, ix, cluster_of) = cart_and_block();
        assert!(track_pair(&m, &cluster_of, 3, 4).is_none(), "the cart's arm is no ramp for the block");
        let pair = track_pair(&m, &cluster_of, 4, 3).expect("the block and the arm are a track cam");
        let cam = measure(&ix, &m, &pair).expect("measured");
        let travel = cam.travel.as_ref().expect("driven by the cart's travel");
        assert!((travel.length - 2000.0).abs() < 1e-6);
        // The cart starts 1000 along; the arm's tip (30..40) is over the block (300..340) from
        // about 1260 to 1310 along, its pin never.
        let at = |s: f64| cam.profile[(s / STEP) as usize];
        for s in [0.0, 500.0, 1000.0, 1200.0, 1400.0, 1990.0] {
            assert!(at(s).is_nan() || at(s).abs() < 1e-6, "nothing to lift at {s}: {}", at(s));
        }
        let lift = at(1285.0);
        assert!(lift.abs() > 0.1 && lift.abs() < 1.2, "the block tips the arm at 1285: {lift}");
        assert_eq!(lift.signum(), cam.side, "it lifts the arm the way the cam pushes");
    }
}
