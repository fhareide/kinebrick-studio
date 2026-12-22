//! Slides along: a part that slides along the parts it rests on (its guides), a brick pushed along
//! a row of bricks. It becomes a slide link to each guide along one direction, and a `COLLIDE`
//! part, so it stops where it would pass into any other part (the solver's contact stops).
//!
//! Its travel: from its place in the file, each way along the line, until it would pass into
//! another part ([`set_travel`]), a hard limit a drag stops at (a contact stop gives way when it
//! would stall the drive, and a drag drives the part itself).
//!
//! Turning as it slides: a part that is also carried by something that turns (the arm of a
//! bi-fold door's leaf, running in a track) must turn as it slides, a pin in a slot. Slides along
//! doesn't make one (a pin in a slot is set by hand, `JOINT kind=slot`), so the part turns on the parts it was rigid with instead (about an axis
//! through its centre, across the slide) and slides on the guides without turning: the same
//! motion for everything it carries. Without it, the whole body slides and the loop through
//! its hinge binds the drive.
//!
//! The direction is one of the first guide's own axes. The guess: not the one the part sits
//! across from the guides on (it rests on them along that one), and of the other two the one the
//! guides reach furthest along.

use crate::conn_view::ConnView;
use glam::{DAffine3, DVec3};
use kb_connect::{ForcedJoint, Line3, Overrides};
use kb_mech::{LimitOn, LimitSource, Mechanism};

/// How far a slide is searched each way for a part in its way (LDU).
const SCAN: f64 = 800.0;
/// The search's step (LDU); where it hits is then found to a hundredth of that.
const STEP: f64 = 1.0;

/// Sets the travel of each of the `collide` parts that slides: how far it goes each way from
/// its place in the file before it would pass into a part of the body it slides on (`world`:
/// collision proxies, with joined parts left out; `item_part`: each item's graph part), and which
/// part that is. Parts of other bodies move (a door leaf folding out of the way), so the contact
/// stops handle those as they go. Parts in its way at rest don't count. Combined with any limit
/// it already has.
pub fn set_travel(mech: &mut Mechanism, world: &kb_collide::World, item_part: &[u32], collide: &[u32]) {
    for &p in collide {
        let Some(b) = mech.bodies.iter().position(|x| x.parts.contains(&p)) else { continue };
        let body = &mech.bodies[b];
        let (Some(d), Some(k), None, Some(on)) = (body.slide, body.coord, body.axis, body.parent) else { continue };
        let on = on as usize;
        let n = mech.bodies.len();
        // The part of another body it runs into at `s` (the first found), if any.
        let hit = |s: f64| {
            let mut poses = vec![DAffine3::IDENTITY; n];
            poses[b] = DAffine3::from_translation(d * s);
            world.check_moving(&poses, &|x| x as usize == b, &|x| x as usize == b || x as usize == on).into_iter().find_map(|(i, j)| {
                let other = if world.body(i) as usize == b { j } else { i };
                (world.body(other) as usize != b).then(|| item_part.get(other as usize).copied())
            })
        };
        let edge = |way: f64| {
            let mut s = 0.0;
            while s < SCAN {
                if let Some(mut what) = hit(way * (s + STEP)) {
                    let (mut good, mut bad) = (s, s + STEP);
                    for _ in 0..7 {
                        let mid = 0.5 * (good + bad);
                        match hit(way * mid) {
                            Some(w) => (bad, what) = (mid, w),
                            None => good = mid,
                        }
                    }
                    return (way * good, LimitSource::Collision(what));
                }
                s += STEP;
            }
            (way * f64::INFINITY, LimitSource::Collision(None))
        };
        let ((mut lo, mut lo_src), (mut hi, mut hi_src)) = (edge(-1.0), edge(1.0));
        if lo.is_infinite() && hi.is_infinite() {
            continue;
        }
        if let Some(l) = mech.limits.iter().find(|l| l.on == LimitOn::Coord(k)) {
            if l.lo > lo {
                (lo, lo_src) = (l.lo, l.source.0);
            }
            if l.hi < hi {
                (hi, hi_src) = (l.hi, l.source.1);
            }
        }
        mech.set_coord_limit_from(k, Some((lo, hi.max(lo))), (lo_src, hi_src));
    }
}

/// A part's bounding box in model space, as a centre and a half size along each of `axes`.
fn extent(c: &ConnView, p: u32, axes: &[DVec3; 3]) -> ([f64; 3], [f64; 3]) {
    let part = &c.parts[p as usize];
    let (lo, hi) = part.bounds.unwrap_or((DVec3::ZERO, DVec3::ZERO));
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for k in 0..8 {
        let corner =
            DVec3::new(if k & 1 == 0 { lo.x } else { hi.x }, if k & 2 == 0 { lo.y } else { hi.y }, if k & 4 == 0 { lo.z } else { hi.z });
        let w = part.xform.transform_point3(corner);
        for (i, a) in axes.iter().enumerate() {
            let t = w.dot(*a);
            min[i] = min[i].min(t);
            max[i] = max[i].max(t);
        }
    }
    (std::array::from_fn(|i| (min[i] + max[i]) * 0.5), std::array::from_fn(|i| (max[i] - min[i]) * 0.5))
}

/// The directions a part may slide along its guides: the first guide's X, Y and Z in model space.
pub fn directions(c: &ConnView, guides: &[u32]) -> [DVec3; 3] {
    let Some(&g) = guides.first() else { return [DVec3::X, DVec3::Y, DVec3::Z] };
    let m = c.parts[g as usize].xform.matrix3;
    [m.x_axis, m.y_axis, m.z_axis].map(|a| a.normalize_or(DVec3::X))
}

/// Which of [`directions`] part `p` most likely slides along `guides`.
pub fn guess(c: &ConnView, p: u32, guides: &[u32]) -> usize {
    let axes = directions(c, guides);
    let (pc, ph) = extent(c, p, &axes);
    // The guides together, along each axis.
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for &g in guides {
        let (gc, gh) = extent(c, g, &axes);
        for i in 0..3 {
            min[i] = min[i].min(gc[i] - gh[i]);
            max[i] = max[i].max(gc[i] + gh[i]);
        }
    }
    if guides.is_empty() {
        return 0;
    }
    // How far apart the part and the guides sit along each axis, for their sizes: about 1 where
    // it rests on them, less where they overlap.
    let apart: [f64; 3] = std::array::from_fn(|i| {
        let (gc, gh) = ((min[i] + max[i]) * 0.5, (max[i] - min[i]) * 0.5);
        (pc[i] - gc).abs() / (gh + ph[i]).max(1e-9)
    });
    let across = (0..3).max_by(|&a, &b| apart[a].total_cmp(&apart[b])).unwrap_or(1);
    (0..3).filter(|&i| i != across).max_by(|&a, &b| (max[a] - min[a]).total_cmp(&(max[b] - min[b])).then(b.cmp(&a))).unwrap_or(0)
}

/// The centre of part `p`'s box in model space.
fn centre(c: &ConnView, p: u32) -> DVec3 {
    let part = &c.parts[p as usize];
    match part.bounds {
        Some((lo, hi)) => part.xform.transform_point3((lo + hi) * 0.5),
        None => part.xform.translation,
    }
}

/// The line part `p`'s body turns about on something other than `guides` (a door leaf on its
/// hinges), if it does: then `p` has to turn as it slides.
pub fn carried_turn(c: &ConnView, p: u32, guides: &[u32]) -> Option<Line3> {
    let cl = &c.graph.cluster_of;
    let body = cl[p as usize];
    let guide_bodies: Vec<u32> = guides.iter().map(|&g| cl[g as usize]).collect();
    c.graph.joints.iter().find_map(|j| {
        let (a, b) = (cl[j.a as usize], cl[j.b as usize]);
        let other = if a == body {
            b
        } else if b == body {
            a
        } else {
            return None;
        };
        if other == body || guide_bodies.contains(&other) || guides.contains(&j.a) || guides.contains(&j.b) {
            return None;
        }
        match j.kind {
            kb_connect::JointKind::Revolute { axis, .. } => Some(axis),
            _ => None,
        }
    })
}

/// The axes part `p` may turn about as it slides along `directions[slide]`: the other two of
/// the first guide's axes, and which of them is the guess (the one closest to the line its body
/// turns about, else the one closest to up).
pub fn turn_axes(c: &ConnView, p: u32, guides: &[u32], slide: usize) -> ([usize; 2], usize) {
    let dirs = directions(c, guides);
    let options = match slide {
        0 => [1, 2],
        1 => [0, 2],
        _ => [0, 1],
    };
    let toward = carried_turn(c, p, guides).map_or(DVec3::Y, |l| l.dir);
    let best = if dirs[options[0]].dot(toward).abs() >= dirs[options[1]].dot(toward).abs() { options[0] } else { options[1] };
    (options, best)
}

/// `ov` with part `p` sliding along `dir` on each of `guides` (through its centre), and stopping
/// against every other part. With `turn`, it also turns about that direction (through its
/// centre) on each part it was rigid with, other than the guides.
pub fn overrides(c: &ConnView, ov: &Overrides, p: u32, guides: &[u32], dir: DVec3, turn: Option<DVec3>) -> Overrides {
    let point = centre(c, p);
    let line = Line3 { point, dir: dir.normalize() };
    let mut out = ov.clone();
    for &g in guides.iter().filter(|&&g| g != p) {
        out = crate::connect_to::with_joint(&out, p, g, Some(ForcedJoint::Slide(Some(line))));
    }
    if let Some(n) = turn {
        let axis = Line3 { point, dir: n.normalize() };
        let rigid: Vec<u32> = c
            .graph
            .joints
            .iter()
            .filter(|j| (j.a == p || j.b == p) && j.kind == kb_connect::JointKind::Rigid)
            .map(|j| if j.a == p { j.b } else { j.a })
            .filter(|q| !guides.contains(q))
            .collect();
        for q in rigid {
            out = crate::connect_to::with_joint(&out, p, q, Some(ForcedJoint::Turn(Some(axis))));
        }
    }
    if !out.collide.contains(&p) {
        out.collide.push(p);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DAffine3;
    use kb_connect::PartInst;
    use kb_partdata::ResolvedPart;
    use std::sync::Arc;

    /// A box part `size` big (LDU, from its origin up to +size), placed at `at`.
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

    fn view(parts: Vec<PartInst>) -> ConnView {
        let n = parts.len() as u32;
        ConnView {
            graph: kb_connect::build(&parts),
            parts,
            part_of: (0..n).map(Some).collect(),
            inst_of: (0..n).collect(),
            line_of: (0..n).map(|i| (0, 0, i)).collect(),
            coverage: (n as usize, n as usize),
            overrides: Overrides::default(),
            override_warnings: Vec::new(),
            fitted: Vec::new(),
            masses: Vec::new(),
            bands: Vec::new(),
            air: Default::default(),
            auto_connected: Vec::new(),
            flex_spins: Vec::new(),
        }
    }

    #[test]
    fn a_brick_on_a_row_of_bricks_slides_along_the_row() {
        // Two 1 x 4 bricks end to end along X (80 long each), and a 1 x 2 on top of them.
        let c = view(vec![
            block(DVec3::new(0.0, 0.0, 0.0), DVec3::new(80.0, 24.0, 20.0)),
            block(DVec3::new(80.0, 0.0, 0.0), DVec3::new(80.0, 24.0, 20.0)),
            block(DVec3::new(60.0, -24.0, 0.0), DVec3::new(40.0, 24.0, 20.0)),
        ]);
        assert_eq!(guess(&c, 2, &[0, 1]), 0, "along X, not up (Y) or across (Z)");
        // A brick beside a wall (along Z of it): it slides along the wall, not into it.
        let c =
            view(vec![block(DVec3::ZERO, DVec3::new(20.0, 24.0, 160.0)), block(DVec3::new(20.0, 0.0, 40.0), DVec3::new(20.0, 24.0, 40.0))]);
        assert_eq!(guess(&c, 1, &[0]), 2);
    }

    #[test]
    fn sliding_along_guides_links_each_guide_and_stops_against_parts() {
        let c = view(vec![
            block(DVec3::ZERO, DVec3::new(80.0, 24.0, 20.0)),
            block(DVec3::new(80.0, 0.0, 0.0), DVec3::new(80.0, 24.0, 20.0)),
            block(DVec3::new(60.0, -24.0, 0.0), DVec3::new(40.0, 24.0, 20.0)),
        ]);
        let ov = overrides(&c, &Overrides::default(), 2, &[0, 1], DVec3::X, None);
        assert_eq!(ov.joints.len(), 2);
        for j in &ov.joints {
            let ForcedJoint::Slide(Some(line)) = j.kind else { panic!("{:?}", j.kind) };
            assert_eq!(line.dir, DVec3::X);
            assert_eq!(line.point, DVec3::new(80.0, -12.0, 10.0), "through the part's centre");
        }
        assert_eq!(ov.collide, vec![2]);
        // Again: one link per guide, still one stop.
        let again = overrides(&c, &ov, 2, &[0, 1], DVec3::Z, None);
        assert_eq!((again.joints.len(), again.collide.len()), (2, 1));
    }

    #[test]
    fn a_slider_travels_until_it_would_run_into_another_part() {
        // A guide 160 long along X, the slider (40 long) on it at x 0..40, and a block on the
        // guide at x 100..140: the slider goes 60 to the block and as far as it likes back.
        let parts = vec![
            block(DVec3::ZERO, DVec3::new(160.0, 24.0, 20.0)),
            block(DVec3::new(0.0, -24.0, 0.0), DVec3::new(40.0, 24.0, 20.0)),
            block(DVec3::new(100.0, -24.0, 0.0), DVec3::new(40.0, 24.0, 20.0)),
        ];
        let c = view(parts.clone());
        let ov = overrides(&c, &Overrides::default(), 1, &[0], DVec3::X, None);
        // The block stays on the guide: rigid with it.
        let ov = crate::connect_to::with_joint(&ov, 2, 0, Some(ForcedJoint::Rigid));
        let (graph, problems) = kb_connect::build_with(&parts, &[], &ov);
        assert!(problems.is_empty(), "{problems:?}");
        let mut mech = Mechanism::build(&graph, &parts, None);
        let items: Vec<kb_collide::Item> = parts
            .iter()
            .enumerate()
            .map(|(p, part)| {
                let (lo, hi) = part.bounds.unwrap();
                kb_collide::Item {
                    proxy: std::sync::Arc::new(kb_collide::Proxy::cuboid(lo.as_vec3().into(), hi.as_vec3().into(), kb_collide::INSET)),
                    xform: part.xform,
                    body: graph.cluster_of[p],
                }
            })
            .collect();
        // Joined parts never count against each other (the slider on its guide).
        let skip: Vec<(u32, u32)> = graph.joints.iter().map(|j| (j.a, j.b)).collect();
        let world = kb_collide::World::new(items, skip, &|_, _| None);
        set_travel(&mut mech, &world, &[0, 1, 2], &ov.collide);
        let b = graph.cluster_of[1] as usize;
        let k = mech.bodies[b].coord.expect("the slider slides");
        let l = mech.limits.iter().find(|l| l.on == LimitOn::Coord(k)).expect("a limit on the slide");
        assert!(l.lo.is_infinite() && l.lo < 0.0, "nothing behind it: {}", l.lo);
        // Proxies are shrunk a little: they meet just past touching (60).
        assert!(l.hi >= 60.0 && l.hi <= 61.0, "stops at the block: {}", l.hi);
        assert_eq!(l.source.1, LimitSource::Collision(Some(2)), "the block is named");

        // The block on a body of its own (it turns on the guide, out of the way as it moves):
        // the contact stops see to it, not the travel.
        let ov = crate::connect_to::with_joint(
            &ov,
            2,
            0,
            Some(ForcedJoint::Turn(Some(Line3 { point: DVec3::new(160.0, 0.0, 0.0), dir: DVec3::Y }))),
        );
        let (graph, _) = kb_connect::build_with(&parts, &[], &ov);
        let mut mech = Mechanism::build(&graph, &parts, None);
        let items: Vec<kb_collide::Item> = parts
            .iter()
            .enumerate()
            .map(|(p, part)| {
                let (lo, hi) = part.bounds.unwrap();
                kb_collide::Item {
                    proxy: std::sync::Arc::new(kb_collide::Proxy::cuboid(lo.as_vec3().into(), hi.as_vec3().into(), kb_collide::INSET)),
                    xform: part.xform,
                    body: graph.cluster_of[p],
                }
            })
            .collect();
        let skip: Vec<(u32, u32)> = graph.joints.iter().map(|j| (j.a, j.b)).collect();
        let world = kb_collide::World::new(items, skip, &|_, _| None);
        set_travel(&mut mech, &world, &[0, 1, 2], &ov.collide);
        let k = mech.bodies[graph.cluster_of[1] as usize].coord.expect("the slider slides");
        assert!(mech.limits.iter().all(|l| l.on != LimitOn::Coord(k)), "{:?}", mech.limits);
    }

    #[test]
    fn an_arm_on_a_folding_door_turns_as_it_slides_and_the_door_still_folds() {
        // Seen from above, along X: a track (0) on the frame, a post (3) turning on the frame at
        // x = 240, a leaf (2) hinged to the post at x = 120, and an arm (1) rigid with the leaf at
        // x = 10, in the track.
        let parts = vec![
            block(DVec3::new(-200.0, 24.0, 0.0), DVec3::new(500.0, 24.0, 20.0)),
            block(DVec3::new(1.0, 0.0, 1.0), DVec3::new(18.0, 24.0, 18.0)),
            block(DVec3::new(10.0, -80.0, 0.0), DVec3::new(110.0, 80.0, 20.0)),
            block(DVec3::new(120.0, -80.0, 0.0), DVec3::new(120.0, 80.0, 20.0)),
        ];
        let up = |x: f64| Line3 { point: DVec3::new(x, 0.0, 10.0), dir: DVec3::Y };
        let mut ov = Overrides::default();
        ov = crate::connect_to::with_joint(&ov, 3, 0, Some(ForcedJoint::Turn(Some(up(240.0)))));
        ov = crate::connect_to::with_joint(&ov, 2, 3, Some(ForcedJoint::Turn(Some(up(120.0)))));
        ov = crate::connect_to::with_joint(&ov, 1, 2, Some(ForcedJoint::Rigid));
        let mut c = view(parts.clone());
        c.graph = kb_connect::build_with(&parts, &[], &ov).0;
        c.overrides = ov.clone();
        // Its leaf turns on the post: it has to turn, about the hinges' line (Y).
        assert_eq!(carried_turn(&c, 1, &[0]).map(|l| l.dir), Some(DVec3::Y));
        assert_eq!(turn_axes(&c, 1, &[0], 0), ([1, 2], 1));
        let free = |ov: &Overrides| {
            let (graph, problems) = kb_connect::build_with(&parts, &[], ov);
            assert!(problems.is_empty(), "{problems:?}");
            let m = Mechanism::build(&graph, &parts, None);
            m.islands.iter().map(|i| i.free_dof).max().unwrap_or(0)
        };
        // Sliding without turning: the door is locked.
        assert_eq!(free(&overrides(&c, &ov, 1, &[0], DVec3::X, None)), 0);
        // Turning as it slides: it folds (one freedom: the post's turn).
        let turned = overrides(&c, &ov, 1, &[0], DVec3::X, Some(DVec3::Y));
        assert!(turned.joints.iter().any(|j| (j.a, j.b) == (1, 2) && matches!(j.kind, ForcedJoint::Turn(Some(l)) if l.dir == DVec3::Y)));
        assert_eq!(free(&turned), 1);
    }
}
