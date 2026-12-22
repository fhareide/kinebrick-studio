//! Chain cams, measured: a link of a chain (or a fitting on one) that goes round with the chain
//! and shoves a follower sliding or turning beside it (a wide tread link pushing a carriage along
//! its axles). The cam's "angle" is how far the chain has gone round its path
//! ([`kb_mech::cam::ChainRide`]).
//!
//! - **Picked** as a saved pair (`0 !KINEBRICK CAM a=<link id> b=<follower id> chain`, from
//!   **Make cam**): `a` a link of a chain that runs on its wheels, or a part on one, `b` a part
//!   that turns or slides and is not on that chain. A plain `CAM` line whose pair is this way
//!   round is one too.
//! - **Measured** once as the model loads, against the parts' collision shapes: the link is set
//!   down every [`STEP`] LDU round one loop of its path, and at each place the stretches of the
//!   follower's travel where it would cut into the link are found. The link is something in the
//!   follower's way with a face each side: two cams, the follower kept out past the face it is on
//!   the side of. Nothing brings it back, so it stays where the link left it.

use crate::cams::{self, FIRST_SLIDE, FIRST_TURN, MAX_SLIDE, MAX_TURN};
use crate::interference::Interference;
use glam::{DAffine3, DVec3};
use kb_mech::cam::{Cam, ChainRide};
use kb_mech::{BodyId, Mechanism};

/// The link is set down round its path this far apart (LDU).
pub const STEP: f64 = 1.0;
/// The follower's travel is tried in steps of this many first tries (2 LDU, 0.08 rad).
const SCAN: f64 = 4.0;
/// Bisections of a face's place.
const BISECT: usize = 20;
/// A link in the follower's way at fewer places than this is no cam.
const PLACES: usize = 2;

/// A chain cam to measure: the link's body, the follower's body (the one that turns or slides),
/// the chain (index into [`Mechanism::chains`]), and the saved part pair.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChainPair {
    pub link: BodyId,
    pub follower: BodyId,
    pub drive: usize,
    pub parts: (u32, u32),
}

/// The chain cam graph parts `a` (the link, or a part on it) and `b` (the follower) make, if they
/// can: `a` rides a chain that runs on its wheels, and `b` is on a body off that chain that turns
/// or slides.
pub fn chain_pair(mech: &Mechanism, cluster_of: &[BodyId], a: u32, b: u32) -> Option<ChainPair> {
    let (ba, bb) = (*cluster_of.get(a as usize)?, *cluster_of.get(b as usize)?);
    let (drive, link) = mech.chain_link_of(ba)?;
    if mech.chain_link_of(bb).is_some() {
        return None;
    }
    // The follower: the first body from the part up that turns or slides.
    let mut x = bb;
    let follower = loop {
        if x == mech.ground {
            return None;
        }
        if mech.bodies[x as usize].coord.is_some() {
            break x;
        }
        x = mech.bodies[x as usize].parent?;
    };
    Some(ChainPair { link, follower, drive, parts: (a, b) })
}

/// Whether graph parts `a` and `b` can be made a chain cam: as [`chain_pair`], and also where
/// `b` slides on its guides but is held still for now (nothing moves it yet). Saved as a cam's
/// follower it slides freely, and the pair is measured then.
pub fn can_pair(mech: &Mechanism, cluster_of: &[BodyId], a: u32, b: u32) -> bool {
    let (Some(&ba), Some(&bb)) = (cluster_of.get(a as usize), cluster_of.get(b as usize)) else { return false };
    if mech.chain_link_of(ba).is_none() || mech.chain_link_of(bb).is_some() {
        return false;
    }
    let mut x = Some(bb);
    while let Some(y) = x.filter(|&y| y != mech.ground) {
        let body = &mech.bodies[y as usize];
        if body.coord.is_some() || body.slide.is_some() {
            return true;
        }
        x = body.parent;
    }
    false
}

/// The saved pairs among `only` that are chain cams.
pub fn saved_chain_pairs(mech: &Mechanism, cluster_of: &[BodyId], only: &[(u32, u32)]) -> Vec<ChainPair> {
    let mut out: Vec<ChainPair> = Vec::new();
    for &(a, b) in only {
        if let Some(p) = chain_pair(mech, cluster_of, a, b)
            && !out.iter().any(|q| (q.link, q.follower) == (p.link, p.follower))
        {
            out.push(p);
        }
    }
    out
}

/// The bodies that go round with link `link`: itself and what rides on it.
fn riders(mech: &Mechanism, link: BodyId) -> Vec<BodyId> {
    cams::subtree(mech, link)
}

/// The parts measuring `pair` needs the shapes of: the link's and what rides on it, and the
/// follower's and what rides on it.
pub fn parts_needed(mech: &Mechanism, pair: &ChainPair) -> Vec<u32> {
    riders(mech, pair.link)
        .into_iter()
        .chain(cams::subtree(mech, pair.follower))
        .flat_map(|b| mech.bodies[b as usize].parts.iter().copied())
        .collect()
}

/// A box's eight corners.
fn corners((lo, hi): (DVec3, DVec3)) -> impl Iterator<Item = DVec3> {
    (0..8).map(move |k| DVec3::new([lo.x, hi.x][k & 1], [lo.y, hi.y][(k >> 1) & 1], [lo.z, hi.z][k >> 2]))
}

/// The box round `b` moved by `pose`.
fn moved(b: (DVec3, DVec3), pose: &DAffine3) -> (DVec3, DVec3) {
    corners(b).map(|p| pose.transform_point3(p)).fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(a, b), p| (a.min(p), b.max(p)))
}

fn overlap(a: (DVec3, DVec3), b: (DVec3, DVec3), margin: f64) -> bool {
    (a.0 - margin).cmple(b.1).all() && (b.0 - margin).cmple(a.1).all()
}

/// One thing in the follower's way as the chain goes round: its two faces at each place (NaN
/// where it is not in the way).
struct Obstacle {
    lo: Vec<f64>,
    hi: Vec<f64>,
    /// The item pair that met first.
    named: (u32, u32),
}

impl Obstacle {
    fn at(&self, i: usize) -> Option<(f64, f64)> {
        (!self.lo[i].is_nan()).then(|| (self.lo[i], self.hi[i]))
    }
}

/// Measures the chain cam `pair` against the collision world `ix`: a cam for each face of the
/// link (the far one marked `far`, listed with the first), for each stretch of the loop where it
/// is in the follower's way. Empty when the link never comes into the follower's travel.
pub fn measure(ix: &Interference, mech: &Mechanism, pair: &ChainPair) -> Vec<Cam> {
    let report = std::env::var_os("KB_CAM_REPORT").is_some();
    let Some(length) = mech.chains.get(pair.drive).map(|d| d.length()) else { return Vec::new() };
    let Some(kf) = mech.bodies[pair.follower as usize].coord else { return Vec::new() };
    let turns = mech.bodies[pair.follower as usize].axis.is_some();
    let (first, max) = if turns { (FIRST_TURN, MAX_TURN) } else { (FIRST_SLIDE, MAX_SLIDE) };
    // On a copy with everything where it is built.
    let mut m = mech.clone();
    m.cams.clear();
    m.q.iter_mut().for_each(|q| *q = 0.0);
    m.update_poses();
    let link_bodies = riders(mech, pair.link);
    let fol_bodies = cams::subtree(mech, pair.follower);
    let items = |bodies: &[BodyId]| -> Vec<u32> { (0..ix.world.len() as u32).filter(|&i| bodies.contains(&ix.world.body(i))).collect() };
    let (link_items, fol_items) = (items(&link_bodies), items(&fol_bodies));
    if link_items.is_empty() || fol_items.is_empty() || !length.is_finite() || length <= 0.0 {
        return Vec::new();
    }
    // Everywhere the follower can be: its parts' boxes at both ends of its travel and between
    // (a turning one swept in a few steps).
    let sweep = {
        let mut b = (DVec3::INFINITY, DVec3::NEG_INFINITY);
        let steps = if turns { 16 } else { 1 };
        for k in 0..=steps {
            m.q[kf] = -max + 2.0 * max * k as f64 / steps as f64;
            m.pose_only(&fol_bodies);
            for &fi in &fol_items {
                let (lo, hi) = moved(ix.world.rest_box(fi), &m.poses[ix.world.body(fi) as usize]);
                b = (b.0.min(lo), b.1.max(hi));
            }
        }
        m.q[kf] = 0.0;
        m.pose_only(&fol_bodies);
        b
    };
    let n = (length / STEP).ceil().max(1.0) as usize;
    let along = |i: usize| length * i as f64 / n as f64;
    // Which item pair cuts in with the follower at `q` (the link posed already).
    let hits = |m: &mut Mechanism, link_boxes: &[(DVec3, DVec3)], q: f64| -> Option<(u32, u32)> {
        m.q[kf] = q;
        m.pose_only(&fol_bodies);
        for &fi in &fol_items {
            let fb = moved(ix.world.rest_box(fi), &m.poses[ix.world.body(fi) as usize]);
            for (k, &li) in link_items.iter().enumerate() {
                if overlap(link_boxes[k], fb, 0.5) && ix.world.intersecting(li, fi, &m.poses) {
                    return Some((li, fi));
                }
            }
        }
        None
    };
    let step = first * SCAN;
    let count = (2.0 * max / step).round() as usize;
    let place = |k: usize| -max + step * k as f64;
    let mut obstacles: Vec<Obstacle> = Vec::new();
    for i in 0..n {
        m.pose_link_at(pair.drive, pair.link, along(i));
        let link_boxes: Vec<(DVec3, DVec3)> =
            link_items.iter().map(|&li| moved(ix.world.rest_box(li), &m.poses[ix.world.body(li) as usize])).collect();
        if !link_boxes.iter().any(|b| overlap(*b, sweep, 0.5)) {
            continue;
        }
        // The stretches of the follower's travel where it cuts into the link.
        let blocked: Vec<Option<(u32, u32)>> = (0..=count).map(|k| hits(&mut m, &link_boxes, place(k))).collect();
        let mut k = 0;
        while k <= count {
            let Some(named) = blocked[k] else {
                k += 1;
                continue;
            };
            let from = k;
            while k <= count && blocked[k].is_some() {
                k += 1;
            }
            let to = k - 1;
            // Each face between the last place in the way and the first clear one (the end of
            // the follower's travel where there is none).
            let mut face = |inside: f64, outside: Option<f64>| -> f64 {
                let Some(mut out) = outside else { return inside };
                let mut inn = inside;
                for _ in 0..BISECT {
                    let mid = 0.5 * (inn + out);
                    if hits(&mut m, &link_boxes, mid).is_some() {
                        inn = mid;
                    } else {
                        out = mid;
                    }
                }
                out
            };
            let lo = face(place(from), (from > 0).then(|| place(from - 1)));
            let hi = face(place(to), (to < count).then(|| place(to + 1)));
            // The same obstacle as at the place before, where they overlap.
            let prev = (i > 0).then(|| i - 1);
            let same = obstacles
                .iter()
                .position(|o| o.at(i).is_none() && prev.and_then(|p| o.at(p)).is_some_and(|(a, b)| a <= hi + step && lo <= b + step));
            let o = match same {
                Some(x) => &mut obstacles[x],
                None => {
                    obstacles.push(Obstacle { lo: vec![f64::NAN; n], hi: vec![f64::NAN; n], named });
                    obstacles.last_mut().expect("just pushed")
                }
            };
            (o.lo[i], o.hi[i]) = (lo, hi);
        }
    }
    m.q[kf] = 0.0;
    // Round the loop's end: one obstacle with the one it overlaps at the start.
    let mut x = 0;
    while x < obstacles.len() {
        let joins = obstacles[x].at(n - 1).and_then(|(lo, hi)| {
            (0..obstacles.len()).find(|&y| {
                y != x
                    && obstacles[y].at(0).is_some_and(|(a, b)| a <= hi + step && lo <= b + step)
                    && (0..n).all(|i| obstacles[x].at(i).is_none() || obstacles[y].at(i).is_none())
            })
        });
        match joins {
            Some(y) => {
                let o = obstacles.remove(y);
                let x2 = if y < x { x - 1 } else { x };
                for i in 0..n {
                    if let Some((lo, hi)) = o.at(i) {
                        (obstacles[x2].lo[i], obstacles[x2].hi[i]) = (lo, hi);
                    }
                }
                x = x2;
            }
            None => x += 1,
        }
    }
    let mut out = Vec::new();
    for o in obstacles {
        let places = o.lo.iter().filter(|v| !v.is_nan()).count();
        if report {
            let (lo, hi) = (o.lo.iter().copied().fold(f64::INFINITY, f64::min), o.hi.iter().copied().fold(f64::NEG_INFINITY, f64::max));
            println!(
                "chain cam b{} on b{}: in the way at {places} of {n} places, the follower's travel {lo:.3}..{hi:.3}",
                pair.link, pair.follower
            );
        }
        if places < PLACES {
            continue;
        }
        let parts = (ix.item_part[o.named.0 as usize], ix.item_part[o.named.1 as usize]);
        let ride = |other: &[f64]| Some(ChainRide { drive: pair.drive, length, other: other.to_vec() });
        let cam = |profile: &[f64], side: f64, far: bool, other: &[f64]| Cam {
            cam: pair.link,
            follower: pair.follower,
            profile: profile.to_vec(),
            side,
            parts,
            step: 0.0,
            far,
            travel: None,
            chain: ride(other),
        };
        out.push(cam(&o.hi, 1.0, false, &o.lo));
        out.push(cam(&o.lo, -1.0, true, &o.hi));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DMat3;
    use kb_connect::{ChainPath, Overrides, PartInst, PathWheel};
    use kb_partdata::{Conn, ConnKind, FeatureR, GearKind, Gender, ResolvedPart, SecKind, Section};
    use std::sync::Arc;

    const PITCH: f64 = 16.0;

    fn cyl(origin: DVec3, axis: DVec3, gender: Gender, kind: SecKind, length: f64) -> Conn {
        Conn {
            id: "c".into(),
            spins: false,
            group: None,
            origin,
            axis,
            kind: ConnKind::Cyl { gender, sections: vec![Section { kind, radius: 6.0, length }], caps: (false, false), friction: false },
        }
    }

    fn part(conns: Vec<Conn>, features: Vec<FeatureR>, bounds: Option<(DVec3, DVec3)>) -> PartInst {
        PartInst {
            xform: DAffine3::IDENTITY,
            data: Arc::new(ResolvedPart { conns, features, dropped: 0, takes_studs: None, link: None, under: Default::default() }),
            bounds,
        }
    }

    /// A shaft turning in the frame's hole at `x` with a 16-tooth gear at z = 0.
    fn shaft(x: f64) -> PartInst {
        let gear = FeatureR::Gear {
            id: "g".into(),
            teeth: 16,
            kind: GearKind::Spur,
            center: DVec3::new(x, 0.0, 0.0),
            axis: DVec3::Z,
            pitch_radius: 20.0,
            face_width: 9.5,
            ref_dir: DVec3::X,
            tooth_phase_deg: 0.0,
        };
        part(vec![cyl(DVec3::new(x, 0.0, -30.0), DVec3::Z, Gender::Male, SecKind::Axle, 40.0)], vec![gear], None)
    }

    /// Two 16-tooth shafts 160 LDU apart in a frame with a chain round them (in the z = 0 plane,
    /// its top run at y = −21), and a slider on two axles of the frame along X, above the chain:
    /// a block (part 3) hanging down beside the chain's plain links, 70..90 along X. One link on
    /// the top run, some 20 LDU past the block, is 50 LDU wide and reaches under the block.
    /// Returns the parts and the wide link's index.
    fn chain_and_slider() -> (Vec<PartInst>, u32) {
        let guide = |y: f64| cyl(DVec3::new(-200.0, y, 40.0), DVec3::X, Gender::Male, SecKind::Axle, 600.0);
        let hole = |x: f64| cyl(DVec3::new(x, 0.0, -30.0), DVec3::Z, Gender::Female, SecKind::Round, 20.0);
        let sleeve = |y: f64| cyl(DVec3::new(70.0, y, 40.0), DVec3::X, Gender::Female, SecKind::Round, 20.0);
        let mut parts = vec![
            part(vec![hole(0.0), hole(160.0), guide(-60.0), guide(-80.0)], vec![], None),
            shaft(0.0),
            shaft(160.0),
            part(vec![sleeve(-60.0), sleeve(-80.0)], vec![], Some((DVec3::new(70.0, -70.0, 12.0), DVec3::new(90.0, -10.0, 24.0)))),
        ];
        let link = kb_partdata::flex::LinkR {
            family: "chain".into(),
            pitch: PITCH,
            gear_teeth_per_link: Some(2),
            rear: DVec3::ZERO,
            front: DVec3::new(0.0, 0.0, PITCH),
            axis: DVec3::X,
        };
        let data = Arc::new(ResolvedPart { link: Some(link), ..Default::default() });
        let wheels: Vec<PathWheel> = [0.0, 160.0]
            .iter()
            .map(|&x| PathWheel {
                centre: DVec3::new(x, 0.0, 0.0),
                pin_radius: kb_partdata::flex::pin_circle_radius(PITCH, 8),
                links_per_rev: 8.0,
                outside: false,
                wrap: None,
            })
            .collect();
        let path = ChainPath::new(&wheels, DVec3::Z);
        let n = (path.length / PITCH).round() as usize;
        let pins: Vec<DVec3> = (0..n).map(|k| path.point(k as f64 * path.length / n as f64)).collect();
        let mut wide = None;
        for k in 0..n {
            let (a, b) = (pins[k], pins[(k + 1) % n]);
            let z = (b - a).normalize();
            let xform = DAffine3::from_mat3_translation(DMat3::from_cols(DVec3::Z, z.cross(DVec3::Z), z), a);
            // The first link on the top run that starts 20 to 40 LDU past the block.
            let here = wide.is_none() && a.y < -15.0 && b.y < -15.0 && a.x.min(b.x) > 110.0 && a.x.min(b.x) < 130.0;
            if here {
                wide = Some(parts.len() as u32);
            }
            let bounds = here.then(|| (DVec3::new(-25.0, -8.0, -5.0), DVec3::new(25.0, 5.0, 21.0)));
            parts.push(PartInst { xform, data: data.clone(), bounds });
        }
        (parts, wide.expect("a link on the top run"))
    }

    /// The collision world of the parts that have a box.
    fn world(parts: &[PartInst], cluster_of: &[BodyId]) -> Interference {
        let boxed: Vec<u32> = (0..parts.len() as u32).filter(|&p| parts[p as usize].bounds.is_some()).collect();
        let items: Vec<kb_collide::Item> = boxed
            .iter()
            .map(|&p| {
                let (lo, hi) = parts[p as usize].bounds.unwrap();
                kb_collide::Item {
                    proxy: Arc::new(kb_collide::Proxy::cuboid(lo.as_vec3().into(), hi.as_vec3().into(), kb_collide::INSET)),
                    xform: parts[p as usize].xform,
                    body: cluster_of[p as usize],
                }
            })
            .collect();
        Interference { world: Arc::new(kb_collide::World::new(items, Vec::new(), &|_, _| None)), item_part: Arc::new(boxed) }
    }

    #[test]
    fn a_slider_on_two_axles_is_locked_until_a_saved_cam_names_it_as_its_follower() {
        let (parts, wide) = chain_and_slider();
        let g = kb_connect::build(&parts);
        let m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
        assert_eq!(m.chains.len(), 1, "the chain runs on its wheels");
        assert!(chain_pair(&m, &g.cluster_of, wide, 3).is_none(), "nothing moves the slider: it has no coordinate");
        // It can be made one all the same (Make cam): saved, the slider slides.
        assert!(can_pair(&m, &g.cluster_of, wide, 3));
        assert!(!can_pair(&m, &g.cluster_of, wide, 0), "the frame is no follower");
        assert!(!can_pair(&m, &g.cluster_of, 3, wide), "nor the slider a driver");
        assert_eq!(crate::cams::why_not(&m, &g.cluster_of, wide, 3, &|p| format!("part {p}")), None);
        let ov = Overrides { cams: vec![(wide, 3)], ..Default::default() };
        let (g, _) = kb_connect::build_with(&parts, &[], &ov);
        let m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
        let pair = chain_pair(&m, &g.cluster_of, wide, 3).expect("the link and the slider are a chain cam");
        assert_eq!((pair.link, pair.follower, pair.drive), (g.cluster_of[wide as usize], g.cluster_of[3], 0));
        assert!(m.bodies[pair.follower as usize].slide.is_some(), "it slides");
        assert!(chain_pair(&m, &g.cluster_of, 3, wide).is_none(), "the slider is no driver for the link");
        assert!(chain_pair(&m, &g.cluster_of, wide, wide + 1).is_none(), "nor is another link a follower");
        let name = |p: u32| format!("part {p}");
        assert_eq!(crate::cams::why_not(&m, &g.cluster_of, wide, 3, &name), None);
        let frame = crate::cams::why_not(&m, &g.cluster_of, wide, 0, &name).unwrap();
        assert!(frame.contains("part 0 doesn't turn or slide"), "{frame}");
    }

    #[test]
    fn a_wide_link_is_measured_as_two_faces_and_shoves_the_slider_which_stays_where_it_is_left() {
        let (parts, wide) = chain_and_slider();
        let ov = Overrides { cams: vec![(wide, 3)], ..Default::default() };
        let (g, _) = kb_connect::build_with(&parts, &[], &ov);
        let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
        let ix = world(&parts, &g.cluster_of);
        let pair = chain_pair(&m, &g.cluster_of, wide, 3).unwrap();
        let cams = measure(&ix, &m, &pair);
        assert_eq!(cams.len(), 2, "a face each side of the link: {:?}", cams.iter().map(|c| (c.side, c.far)).collect::<Vec<_>>());
        let (near, far) = (&cams[0], &cams[1]);
        assert!((near.side, near.far, far.side, far.far) == (1.0, false, -1.0, true));
        assert_eq!(near.parts, (wide, 3));
        let ride = near.chain.as_ref().expect("driven by the chain");
        let length = m.chains[0].length();
        assert!((ride.length - length).abs() < 1e-9);
        assert!(ride.other.iter().zip(&far.profile).all(|(a, b)| a == b || (a.is_nan() && b.is_nan())), "each face names the other");
        // The link (26 LDU long) and the block (20) keep the block's middle 23 LDU or more from
        // the link's: the faces are some 46 LDU apart wherever the link is on the top run, and
        // the link is in the way for that run and a little round each wheel, not on the way back.
        let under: Vec<usize> = (0..near.profile.len()).filter(|&i| !near.profile[i].is_nan()).collect();
        let share = under.len() as f64 / near.profile.len() as f64;
        assert!(share > 0.3 && share < 0.6, "in the way for the top run only: {share:.2} of the loop");
        let mid = under[under.len() / 2];
        let thick = near.profile[mid] - far.profile[mid];
        assert!((thick - 46.0).abs() < 3.0, "the faces are the link and the block apart: {thick:.1}");
        // Played: one way the link shoves the slider to the end of the run and leaves it there.
        m.set_cams(cams);
        let ks = m.bodies[pair.follower as usize].coord.unwrap();
        let (_, per) = m.chains[0].coef().expect("the chain follows its shaft");
        let wheel = g.cluster_of[1];
        let lap = |m: &mut Mechanism, way: f64| {
            m.drivers.clear();
            assert!(m.set_driver(wheel, way * 80.0 / per));
            for _ in 0..(length / 80.0 * 240.0) as usize {
                m.step(1.0 / 240.0);
            }
        };
        lap(&mut m, 1.0);
        let there = m.q[ks];
        assert!(there.abs() > 100.0, "shoved to the end of the run: {there:.1} LDU");
        lap(&mut m, 1.0);
        assert!((m.q[ks] - there).abs() < 2.0, "left there, the link passing it each lap: {:.1} then {:.1}", there, m.q[ks]);
        // The other way the link comes back up round the wheel beside it and draws away: it
        // stays.
        lap(&mut m, -1.0);
        assert!((m.q[ks] - there).abs() < 2.0, "left there with the chain run backwards: {:.1} then {:.1}", there, m.q[ks]);
        // Set back in the middle of the run, the link's other face takes it to the other end.
        m.q[ks] = 0.0;
        m.update_poses();
        lap(&mut m, -1.0);
        lap(&mut m, -1.0);
        let back = m.q[ks];
        assert!(back * there < 0.0 && back.abs() > 100.0, "shoved the other way: {there:.1} then {back:.1}");
    }
}
