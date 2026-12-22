//! Find range: how far a moving body turns or slides each way on its own joint before one of its
//! parts (or of what it carries) would pass into another part, from where it is built. What
//! **Find range** in the Motion card measures, to set as the body's `LIMIT` line, each end named by
//! the part it runs into.
//!
//! Only the body's own joint moves, and only its own parts are measured against the frame and what
//! it moves on: other moving parts (what it carries on joints of their own, a rod pinned to it,
//! what pushes it) move too while it moves, and Contacts stops those in play. Parts joined by
//! design (a pin in its hole, the axle it slides on) never count, nor parts that already cut into
//! each other where they are built.

use crate::interference::Interference;
use glam::DAffine3;
use kb_mech::{BodyId, Mechanism};

/// How far a slide is searched each way (LDU), and its step.
const SCAN_SLIDE: f64 = 800.0;
const STEP_SLIDE: f64 = 1.0;
/// How far a turn is searched each way (radians, a full turn), and its step (half a degree).
const SCAN_TURN: f64 = std::f64::consts::TAU;
const STEP_TURN: f64 = std::f64::consts::PI / 360.0;
/// Halvings of the step once a hit is found: to under a hundredth of a step.
const BISECT: usize = 7;

/// A body's range on its joint, in a `LIMIT` line's units: degrees for a turn, LDU for a slide,
/// both from where it is built. An end that is never reached is infinite.
#[derive(Debug, Clone, PartialEq)]
pub struct Found {
    /// The body measured, and graph parts of it and of what it moves on (the `LIMIT` line's
    /// two parts).
    pub body: BodyId,
    pub moving: u32,
    pub on: u32,
    pub turn: bool,
    pub lo: f64,
    pub hi: f64,
    /// The part each end runs into (graph part).
    pub lo_hit: Option<u32>,
    pub hi_hit: Option<u32>,
}

/// `b` and the bodies it carries (its descendants in the joint tree).
fn carried(mech: &Mechanism, b: BodyId) -> Vec<bool> {
    let n = mech.bodies.len();
    let mut out = vec![false; n];
    out[b as usize] = true;
    for &x in mech.tree_order() {
        if let Some(p) = mech.bodies[x as usize].parent
            && out[p as usize]
        {
            out[x as usize] = true;
        }
    }
    out
}

/// The range of body `b` on its joint (see the module doc). `None` when it has no joint of its
/// own to turn or slide on.
pub fn find(mech: &Mechanism, ix: &Interference, b: BodyId) -> Option<Found> {
    let body = mech.bodies.get(b as usize)?;
    let (k, parent) = (body.coord?, body.parent?);
    let turn = body.axis.is_some();
    let moving = *body.parts.first()?;
    let on = *mech.bodies[parent as usize].parts.first()?;
    // Everything at rest, then only `b` and what it carries posed again at each step.
    let mut m = mech.clone();
    m.q.iter_mut().for_each(|x| *x = 0.0);
    m.update_poses();
    let moves = carried(&m, b);
    let list: Vec<BodyId> = (0..moves.len() as BodyId).filter(|&x| moves[x as usize]).collect();
    // What it is measured against: the frame and what it moves on. Other moving parts (what it
    // carries on joints of their own, a rod pinned to it, what pushes it) move too while it moves,
    // and Contacts stops those in play.
    let ground = m.ground;
    let still = |x: u32| x == ground || x == parent;
    let world = &ix.world;
    let mut hit = |s: f64| -> Option<Option<u32>> {
        m.q[k] = s;
        m.pose_only(&list);
        let poses: Vec<DAffine3> = m.poses.clone();
        world.check_moving(&poses, &|x| x == b, &|x| x == b || still(x)).into_iter().find_map(|(i, j)| {
            match (world.body(i) == b, world.body(j) == b) {
                (true, false) => Some(ix.item_part.get(j as usize).copied()),
                (false, true) => Some(ix.item_part.get(i as usize).copied()),
                _ => None,
            }
        })
    };
    let (scan, step) = if turn { (SCAN_TURN, STEP_TURN) } else { (SCAN_SLIDE, STEP_SLIDE) };
    let mut edge = |way: f64| -> (f64, Option<u32>) {
        let mut s = 0.0;
        while s < scan {
            if let Some(mut what) = hit(way * (s + step)) {
                let (mut good, mut bad) = (s, s + step);
                for _ in 0..BISECT {
                    let mid = 0.5 * (good + bad);
                    match hit(way * mid) {
                        Some(w) => (bad, what) = (mid, w),
                        None => good = mid,
                    }
                }
                return (way * good, what);
            }
            s += step;
        }
        (way * f64::INFINITY, None)
    };
    let (lo, lo_hit) = edge(-1.0);
    let (hi, hi_hit) = edge(1.0);
    let unit = |x: f64| if turn && x.is_finite() { x.to_degrees() } else { x };
    Some(Found { body: b, moving, on, turn, lo: unit(lo), hi: unit(hi), lo_hit, hi_hit })
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DVec3;
    use kb_connect::{ForcedJoint, Line3, Overrides, PartInst};
    use kb_partdata::ResolvedPart;
    use std::sync::Arc;

    fn block(at: DVec3, size: DVec3) -> PartInst {
        PartInst {
            xform: DAffine3::from_translation(at),
            data: Arc::new(ResolvedPart {
                conns: vec![],
                features: vec![],
                dropped: 0,
                takes_studs: None,
                link: None,
                under: Default::default(),
            }),
            bounds: Some((DVec3::ZERO, size)),
        }
    }

    fn world(parts: &[PartInst], graph: &kb_connect::ConnectivityGraph) -> Interference {
        let items: Vec<kb_collide::Item> = parts
            .iter()
            .enumerate()
            .map(|(p, part)| {
                let (lo, hi) = part.bounds.unwrap();
                kb_collide::Item {
                    proxy: Arc::new(kb_collide::Proxy::cuboid(lo.as_vec3().into(), hi.as_vec3().into(), kb_collide::INSET)),
                    xform: part.xform,
                    body: graph.cluster_of[p],
                }
            })
            .collect();
        let skip: Vec<(u32, u32)> = graph.joints.iter().map(|j| (j.a, j.b)).collect();
        Interference {
            world: Arc::new(kb_collide::World::new(items, skip, &|_, _| None)),
            item_part: Arc::new((0..parts.len() as u32).collect()),
        }
    }

    #[test]
    fn a_slider_stops_at_the_block_ahead_and_the_wall_behind() {
        // A guide (0) 300 long along X, a slider (1) on it at x 100..140, a block (2) on the
        // guide at x 200..240 and a wall (3) at x 0..20: 60 one way, 80 the other.
        let parts = vec![
            block(DVec3::ZERO, DVec3::new(300.0, 24.0, 20.0)),
            block(DVec3::new(100.0, -24.0, 0.0), DVec3::new(40.0, 24.0, 20.0)),
            block(DVec3::new(200.0, -24.0, 0.0), DVec3::new(40.0, 24.0, 20.0)),
            block(DVec3::new(0.0, -24.0, 0.0), DVec3::new(20.0, 24.0, 20.0)),
        ];
        let line = Line3 { point: DVec3::new(120.0, -12.0, 10.0), dir: DVec3::X };
        let mut ov = Overrides::default();
        ov = crate::connect_to::with_joint(&ov, 1, 0, Some(ForcedJoint::Slide(Some(line))));
        ov = crate::connect_to::with_joint(&ov, 2, 0, Some(ForcedJoint::Rigid));
        ov = crate::connect_to::with_joint(&ov, 3, 0, Some(ForcedJoint::Rigid));
        let (graph, problems) = kb_connect::build_with(&parts, &[], &ov);
        assert!(problems.is_empty(), "{problems:?}");
        let mech = Mechanism::build(&graph, &parts, None);
        let ix = world(&parts, &graph);
        let b = graph.cluster_of[1];
        let f = find(&mech, &ix, b).expect("the slider has a joint");
        assert!(!f.turn);
        // Its slide's sign: which way +X is on its coordinate.
        let sign = mech.bodies[b as usize].slide.map_or(1.0, |d| d.x.signum());
        let (ahead, behind) = if sign > 0.0 { (f.hi, -f.lo) } else { (-f.lo, f.hi) };
        assert!((60.0..=61.0).contains(&ahead), "to the block: {f:?}");
        assert!((80.0..=81.0).contains(&behind), "to the wall: {f:?}");
        let (hit_ahead, hit_behind) = if sign > 0.0 { (f.hi_hit, f.lo_hit) } else { (f.lo_hit, f.hi_hit) };
        assert_eq!((hit_ahead, hit_behind), (Some(2), Some(3)), "each end is named");
        assert_eq!((f.moving, f.on), (1, 0));
    }

    #[test]
    fn a_body_with_nothing_in_its_way_is_free_both_ways() {
        let parts =
            vec![block(DVec3::ZERO, DVec3::new(300.0, 24.0, 20.0)), block(DVec3::new(100.0, -24.0, 0.0), DVec3::new(40.0, 24.0, 20.0))];
        let line = Line3 { point: DVec3::new(120.0, -12.0, 10.0), dir: DVec3::X };
        let ov = crate::connect_to::with_joint(&Overrides::default(), 1, 0, Some(ForcedJoint::Slide(Some(line))));
        let (graph, _) = kb_connect::build_with(&parts, &[], &ov);
        let mech = Mechanism::build(&graph, &parts, None);
        // (Either of the two may be taken for the frame: the other slides on it.)
        let ix = world(&parts, &graph);
        let (a, b) = (graph.cluster_of[0], graph.cluster_of[1]);
        let (slider, frame) = if mech.bodies[b as usize].coord.is_some() { (b, a) } else { (a, b) };
        let f = find(&mech, &ix, slider).expect("one of them slides");
        assert!(f.lo.is_infinite() && f.hi.is_infinite(), "{f:?}");
        // The frame has no joint of its own.
        assert!(find(&mech, &ix, frame).is_none());
    }
}
