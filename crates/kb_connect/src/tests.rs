//! Synthetic connectivity cases with hand-built part data (no LDraw library needed).

use crate::{JointKind, MeshKind, PartInst, build};
use glam::{DAffine3, DVec3};
use kb_math::det::Det;
use kb_partdata::{Conn, ConnKind, FeatureR, GearKind, Gender, ResolvedPart, SecKind, Section};
use std::sync::Arc;

fn cyl(origin: DVec3, axis: DVec3, gender: Gender, kind: SecKind, len: f64) -> Conn {
    Conn {
        id: "c".into(),
        spins: false,
        group: None,
        origin,
        axis,
        kind: ConnKind::Cyl { gender, sections: vec![Section { kind, radius: 6.0, length: len }], caps: (false, false), friction: false },
    }
}

fn part(conns: Vec<Conn>, features: Vec<FeatureR>, at: DVec3) -> PartInst {
    PartInst {
        xform: DAffine3::from_translation(at),
        data: Arc::new(ResolvedPart { conns, features, dropped: 0, takes_studs: None, link: None, under: Default::default() }),
        bounds: None,
    }
}

/// A 3-hole beam along X, holes along Y (y = −10..10).
fn beam(at: DVec3) -> PartInst {
    let holes = (0..3).map(|i| cyl(DVec3::new(f64::from(i) * 20.0, -10.0, 0.0), DVec3::Y, Gender::Female, SecKind::Round, 20.0)).collect();
    part(holes, vec![], at)
}

/// A 2L pin along Y spanning y = −10..30 (through two stacked beams).
fn pin(x: f64) -> PartInst {
    part(vec![cyl(DVec3::new(x, -10.0, 0.0), DVec3::Y, Gender::Male, SecKind::Round, 40.0)], vec![], DVec3::ZERO)
}

fn gear(teeth: u32, phase_deg: f64, at: DVec3, axis: DVec3) -> PartInst {
    let hub = cyl(-axis * 10.0, axis, Gender::Female, SecKind::Axle, 20.0);
    let ref_dir = if axis.dot(DVec3::X).abs() > 0.9 { DVec3::Y } else { DVec3::X };
    let g = FeatureR::Gear {
        id: "gear".into(),
        teeth,
        kind: GearKind::Spur,
        center: DVec3::ZERO,
        axis,
        pitch_radius: 1.25 * f64::from(teeth),
        face_width: 9.5,
        ref_dir,
        tooth_phase_deg: phase_deg,
    };
    part(vec![hub], vec![g], at)
}

#[test]
fn two_pins_make_stacked_beams_rigid() {
    let parts = [beam(DVec3::ZERO), beam(DVec3::new(0.0, 20.0, 0.0)), pin(0.0), pin(40.0)];
    let g = build(&parts);
    assert_eq!(g.cluster_of[0], g.cluster_of[1], "beams are rigid together");
    assert_ne!(g.cluster_of[0], g.cluster_of[2], "pins keep their own spin");
    assert!(g.joints.iter().all(|j| matches!(j.kind, JointKind::Revolute { .. })));
}

#[test]
fn a_beam_slightly_off_two_pins_gets_one_snap_proposal() {
    // Frame: two stacked beams held rigid by two long pins (y = −30..30). A third beam hangs
    // below on the same pins, but placed 0.8 LDU off in X.
    let long_pin = |x: f64| part(vec![cyl(DVec3::new(x, -30.0, 0.0), DVec3::Y, Gender::Male, SecKind::Round, 60.0)], vec![], DVec3::ZERO);
    let parts = [beam(DVec3::ZERO), beam(DVec3::new(0.0, 20.0, 0.0)), long_pin(0.0), long_pin(40.0), beam(DVec3::new(0.8, -20.0, 0.0))];
    let g = build(&parts);
    let check = crate::placement_check(&parts, &g);
    assert_eq!(check.misses.len(), 2, "both pins miss the off beam's holes: {:?}", check.misses);
    assert_eq!(check.proposals.len(), 1, "{check:?}");
    let p = &check.proposals[0];
    // Moving a pin would pull it out of the frame's holes, so the off beam moves.
    assert_eq!(p.clusters, vec![g.cluster_of[4]]);
    assert!(p.delta.distance(DVec3::new(-0.8, 0.0, 0.0)) < 1e-6, "{:?}", p.delta);
    assert!(check.unresolved.is_empty());
}

#[test]
fn a_pin_pulled_two_ways_leaves_one_contact_to_close_two() {
    // Frame: two stacked beams and a bracket below, held rigid by two long pins at x = 0 and 40
    // (y = −30..30). The bracket's middle hole is at x = 20.8, so a pin exact in it misses the
    // beams' middle holes by 0.8 LDU: pulled two ways, like a misplaced subassembly's axle.
    let long_pin = |x: f64| part(vec![cyl(DVec3::new(x, -30.0, 0.0), DVec3::Y, Gender::Male, SecKind::Round, 60.0)], vec![], DVec3::ZERO);
    let hole = |x: f64| cyl(DVec3::new(x, -30.0, 0.0), DVec3::Y, Gender::Female, SecKind::Round, 20.0);
    let bracket = part(vec![hole(0.0), hole(20.8), hole(40.0)], vec![], DVec3::ZERO);
    let off_pin = part(vec![cyl(DVec3::new(20.8, -30.0, 0.0), DVec3::Y, Gender::Male, SecKind::Round, 60.0)], vec![], DVec3::ZERO);
    let parts = [beam(DVec3::ZERO), beam(DVec3::new(0.0, 20.0, 0.0)), bracket, long_pin(0.0), long_pin(40.0), off_pin];
    let g = build(&parts);
    assert_eq!(g.cluster_of[0], g.cluster_of[2], "the bracket is part of the frame");
    let check = crate::placement_check(&parts, &g);
    assert_eq!(check.misses.len(), 2, "{:?}", check.misses);
    assert_eq!(check.proposals.len(), 1, "{check:?}");
    let p = &check.proposals[0];
    assert_eq!(p.clusters, vec![g.cluster_of[5]], "the pin moves, the frame never does");
    assert!(p.delta.distance(DVec3::new(-0.8, 0.0, 0.0)) < 1e-6, "{:?}", p.delta);
    let b = p.breaks.expect("the pin leaves the bracket");
    assert_eq!((b.male, b.female), (5, 2));
    assert!((b.apart - 0.8).abs() < 1e-6, "{b:?}");
    assert!(check.unresolved.is_empty());

    // With one beam only, the move would close one near miss and open one: no proposal.
    let parts = [beam(DVec3::ZERO), parts[2].clone(), long_pin(0.0), long_pin(40.0), parts[5].clone()];
    let g = build(&parts);
    let check = crate::placement_check(&parts, &g);
    assert_eq!(check.misses.len(), 1, "{:?}", check.misses);
    assert!(check.proposals.is_empty(), "{check:?}");
    assert_eq!(check.unresolved, vec![0]);
}

/// A frame (two parts glued by an axle in an axle hole), a gear body pulled `pull` LDU along Z
/// by two pins near-missing the frame's holes along X, and the gear it meshes with (8T on 24T,
/// 8 LDU apart axially). `slide`: the 24T sits on an axle in the frame's round holes along Z, so
/// it can follow; otherwise its axle is held in axle holes and cannot.
fn pulled_gear(pull: f64, slide: bool) -> Vec<PartInst> {
    let along_x = |x: f64, y: f64, z: f64, gender: Gender| cyl(DVec3::new(x, y, z), DVec3::X, gender, SecKind::Round, 20.0);
    let hold = if slide { SecKind::Round } else { SecKind::Axle };
    let frame = part(
        vec![
            along_x(-10.0, 20.0, -pull, Gender::Female),
            along_x(-10.0, -20.0, -pull, Gender::Female),
            cyl(DVec3::new(40.0, 0.0, -30.0), DVec3::Z, Gender::Female, hold, 20.0),
            cyl(DVec3::new(40.0, 0.0, 30.0), DVec3::Z, Gender::Female, hold, 20.0),
            cyl(DVec3::new(-60.0, 0.0, 0.0), DVec3::Y, Gender::Male, SecKind::Axle, 20.0),
        ],
        vec![],
        DVec3::ZERO,
    );
    let glue = part(vec![cyl(DVec3::new(-60.0, 0.0, 0.0), DVec3::Y, Gender::Female, SecKind::Axle, 20.0)], vec![], DVec3::ZERO);
    let gear_feat = |teeth: u32, center: DVec3| FeatureR::Gear {
        id: "gear".into(),
        teeth,
        kind: GearKind::Spur,
        center,
        axis: DVec3::Z,
        pitch_radius: 1.25 * f64::from(teeth),
        face_width: 9.5,
        ref_dir: DVec3::X,
        tooth_phase_deg: 0.0,
    };
    let pulled = part(
        vec![along_x(-10.0, 20.0, 0.0, Gender::Male), along_x(-10.0, -20.0, 0.0, Gender::Male)],
        vec![gear_feat(8, DVec3::ZERO)],
        DVec3::ZERO,
    );
    let wheel = part(
        vec![cyl(DVec3::new(40.0, 0.0, -30.0), DVec3::Z, Gender::Male, SecKind::Axle, 80.0)],
        vec![gear_feat(24, DVec3::new(40.0, 0.0, 8.0))],
        DVec3::ZERO,
    );
    vec![frame, glue, pulled, wheel]
}

#[test]
fn a_snap_carries_a_meshing_gear_that_can_slide_along() {
    // Moving the 8T 2 LDU down would leave the 24T 10 LDU above it, out of mesh; the 24T's axle
    // slides in round holes along Z, so it comes along.
    let parts = pulled_gear(2.0, true);
    let g = build(&parts);
    assert_eq!(g.meshes.len(), 1, "they mesh at rest");
    let check = crate::placement_check(&parts, &g);
    assert_eq!(check.proposals.len(), 1, "{check:?}");
    let p = &check.proposals[0];
    assert!(p.delta.distance(DVec3::new(0.0, 0.0, -2.0)) < 1e-6, "{:?}", p.delta);
    assert_eq!(p.carried, vec![g.cluster_of[3]], "the 24T rides along");
    assert!(p.clusters.contains(&g.cluster_of[3]) && p.parts.contains(&3));
    assert_eq!(p.breaks, None);
}

#[test]
fn a_snap_that_pulls_gears_apart_counts_the_mesh_as_broken() {
    // The 24T's axle is held in axle holes: it cannot follow, so the move opens the mesh (and
    // still closes two near misses, so it is proposed with that break).
    let parts = pulled_gear(2.0, false);
    let g = build(&parts);
    assert_eq!(g.meshes.len(), 1);
    let check = crate::placement_check(&parts, &g);
    assert_eq!(check.proposals.len(), 1, "{check:?}");
    let p = &check.proposals[0];
    assert!(p.carried.is_empty());
    let b = p.breaks.expect("the mesh is broken");
    assert_eq!((b.kind, b.male, b.female), (crate::BreakKind::Mesh, 2, 3));
    // A small pull keeps the mesh: nothing to carry or break.
    let parts = pulled_gear(0.8, false);
    let g = build(&parts);
    let check = crate::placement_check(&parts, &g);
    assert_eq!(check.proposals.len(), 1, "{check:?}");
    assert!(check.proposals[0].carried.is_empty() && check.proposals[0].breaks.is_none());
}

#[test]
fn an_axle_in_two_slightly_tilted_bearings_still_turns() {
    // A frame with two round holes for one axle along Z: the far one tilted 0.3° and 0.6 LDU
    // off at its start, so the holes' own lines are 0.65 LDU apart mid-way (more than the 0.5 LDU
    // a shared line allows), though each holds the axle within the contact tolerance.
    let tilt = 0.3f64.to_radians();
    let far = DVec3::new(tilt.dsin(), 0.0, tilt.dcos());
    let frame = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, -50.0), DVec3::Z, Gender::Female, SecKind::Round, 20.0),
            cyl(DVec3::new(0.6, 0.0, 20.0), far, Gender::Female, SecKind::Round, 20.0),
        ],
        vec![],
        DVec3::ZERO,
    );
    let axle = part(vec![cyl(DVec3::new(0.0, 0.0, -50.0), DVec3::Z, Gender::Male, SecKind::Axle, 100.0)], vec![], DVec3::ZERO);
    let g = build(&[frame, axle]);
    assert_eq!(g.contacts.len(), 2, "both holes hold the axle");
    assert_ne!(g.cluster_of[0], g.cluster_of[1]);
    assert_eq!(g.relations.len(), 1);
    let JointKind::Revolute { axis, slides, .. } = g.relations[0].2 else { panic!("the axle turns: {:?}", g.relations[0].2) };
    assert!(slides, "and may slide in its round holes");
    assert!(axis.dir.abs().distance(DVec3::Z) < 1e-9 && axis.point.truncate().length() < 1e-9, "about its own axis: {axis:?}");
}

#[test]
fn an_axle_turns_about_its_own_axis_in_a_hole_slightly_off() {
    // One round hole 0.1 LDU beside the axle: the axle's line, not the hole's, is the axis, so
    // its other bearings (on other bodies) agree with it.
    let frame = part(vec![cyl(DVec3::new(0.0, 0.1, -50.0), DVec3::Z, Gender::Female, SecKind::Round, 20.0)], vec![], DVec3::ZERO);
    let axle = part(vec![cyl(DVec3::new(0.0, 0.0, -50.0), DVec3::Z, Gender::Male, SecKind::Axle, 100.0)], vec![], DVec3::ZERO);
    let g = build(&[frame, axle]);
    let JointKind::Revolute { axis, slides, .. } = g.relations[0].2 else { panic!("the axle turns: {:?}", g.relations[0].2) };
    assert!(slides);
    assert!(axis.point.truncate().length() < 1e-9, "about its own axis: {axis:?}");
}

#[test]
fn a_link_holding_two_meshed_gears_takes_their_shafts_a_little_off_its_holes() {
    // A link with round holes 54.4 apart, as across a 4 x 4 bent beam's bend, holding a 24T and a
    // 20T at their pitch distance (55): the 20T's shaft is 0.6 off its hole but still turns in it.
    // Without the mesh nothing explains the offset, and it stays a near miss.
    let link = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, -20.0), DVec3::Z, Gender::Female, SecKind::Round, 10.0),
            cyl(DVec3::new(54.4, 0.0, -20.0), DVec3::Z, Gender::Female, SecKind::Round, 10.0),
        ],
        vec![],
        DVec3::ZERO,
    );
    let shaft = |x: f64| part(vec![cyl(DVec3::new(x, 0.0, -30.0), DVec3::Z, Gender::Male, SecKind::Axle, 40.0)], vec![], DVec3::ZERO);
    let turns_in_link = |g: &crate::ConnectivityGraph| g.joints.iter().any(|j| (j.a.min(j.b), j.a.max(j.b)) == (0, 2));
    let meshed =
        [link.clone(), shaft(0.0), shaft(55.0), gear(24, 0.0, DVec3::ZERO, DVec3::Z), gear(20, 9.0, DVec3::new(55.0, 0.0, 0.0), DVec3::Z)];
    let g = build(&meshed);
    assert_eq!(g.meshes.len(), 1);
    assert!(turns_in_link(&g), "{:?}", g.joints);
    assert!(!turns_in_link(&build(&[link, shaft(0.0), shaft(55.0)])));
}

#[test]
fn an_axle_through_a_hole_a_little_off_stays_a_near_miss_until_overridden() {
    // Catch and Spin's robots: an axle turning in a frame runs right through a link's hole 0.8 LDU
    // off (submodels turned 17° and 18°). Detection keeps it a near miss (joining such slop made
    // other models' loops bind); a JOINT override about the hole's line joins them.
    use crate::{ForcedJoint, JointOverride, Line3, Overrides, build_with};
    let frame = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, -50.0), DVec3::Z, Gender::Female, SecKind::Round, 20.0),
            cyl(DVec3::new(0.0, 0.0, 30.0), DVec3::Z, Gender::Female, SecKind::Round, 20.0),
        ],
        vec![],
        DVec3::ZERO,
    );
    let axle = part(vec![cyl(DVec3::new(0.0, 0.0, -60.0), DVec3::Z, Gender::Male, SecKind::Axle, 120.0)], vec![], DVec3::ZERO);
    let link = part(vec![cyl(DVec3::new(0.0, 0.8, -5.0), DVec3::Z, Gender::Female, SecKind::Round, 10.0)], vec![], DVec3::ZERO);
    let parts = [frame, axle, link];
    let in_link = |g: &crate::ConnectivityGraph| g.joints.iter().find(|j| (j.a.min(j.b), j.a.max(j.b)) == (1, 2)).map(|j| j.kind);
    let g = build(&parts);
    assert_eq!(in_link(&g), None);
    let check = crate::placement_check(&parts, &g);
    assert!(check.misses.iter().any(|m| (m.male, m.female) == (1, 2)), "{:?}", check.misses);
    let hole = Line3 { point: DVec3::new(0.0, 0.8, 0.0), dir: DVec3::Z };
    let ov = Overrides { joints: vec![JointOverride { a: 1, b: 2, kind: ForcedJoint::Turn(Some(hole)) }], ..Default::default() };
    let (g, problems) = build_with(&parts, &[], &ov);
    assert!(problems.is_empty(), "{problems:?}");
    let Some(JointKind::Revolute { axis, .. }) = in_link(&g) else { panic!("turns in the link: {:?}", in_link(&g)) };
    assert!(axis.point.truncate().distance(hole.point.truncate()) < 1e-9, "{axis:?}");
}

#[test]
fn one_pin_leaves_a_hinge() {
    let parts = [beam(DVec3::ZERO), beam(DVec3::new(0.0, 20.0, 0.0)), pin(0.0)];
    let g = build(&parts);
    assert_ne!(g.cluster_of[0], g.cluster_of[1]);
    assert_eq!(g.attached(0, false).len(), 3);
}

#[test]
fn axle_in_round_holes_turns_and_locks_its_gear() {
    // Frame: two coaxial round holes along Z at z = −20 and z = +20.
    let frame = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, -30.0), DVec3::Z, Gender::Female, SecKind::Round, 20.0),
            cyl(DVec3::new(0.0, 0.0, 10.0), DVec3::Z, Gender::Female, SecKind::Round, 20.0),
        ],
        vec![],
        DVec3::ZERO,
    );
    let axle = part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), DVec3::Z, Gender::Male, SecKind::Axle, 60.0)], vec![], DVec3::ZERO);
    let g8 = gear(8, 0.0, DVec3::ZERO, DVec3::Z);
    let g = build(&[frame, axle, g8]);
    assert_eq!(g.cluster_of[1], g.cluster_of[2], "gear locked on axle");
    assert_ne!(g.cluster_of[0], g.cluster_of[1], "axle turns in the frame");
    let j = g.joints.iter().find(|j| (j.a, j.b) == (0, 1)).expect("frame-axle joint");
    assert!(matches!(j.kind, JointKind::Revolute { axis, .. } if axis.dir.dot(DVec3::Z).abs() > 0.99));
}

/// `parts` with the turns of [`crate::mesh_turns`] for mesh `k` made, rebuilt.
fn turned_to_mesh(parts: &mut [PartInst], k: usize) -> (Vec<(u32, crate::Line3, f64)>, crate::ConnectivityGraph) {
    let g = build(parts);
    let m = &g.meshes[k];
    let turns = crate::mesh_turns(&g, &crate::world_gears(parts), m.a, m.b);
    for &(p, line, angle) in &turns {
        let about =
            DAffine3::from_translation(line.point) * DAffine3::from_axis_angle(line.dir, angle) * DAffine3::from_translation(-line.point);
        parts[p as usize].xform = about * parts[p as usize].xform;
    }
    let g = build(parts);
    (turns, g)
}

#[test]
fn a_gear_tooth_on_tooth_turns_half_a_tooth_into_mesh() {
    let mut parts = [gear(8, 0.0, DVec3::ZERO, DVec3::Z), gear(24, 0.0, DVec3::new(40.0, 0.0, 0.0), DVec3::Z)];
    assert!(build(&parts).meshes[0].phase_error.unwrap() > 0.45);
    let (turns, g) = turned_to_mesh(&mut parts, 0);
    assert_eq!(turns.len(), 1, "{turns:?}");
    let half = |t: u32| std::f64::consts::PI / f64::from(t);
    assert!(turns[0].2.abs() <= half(24).max(half(8)) + 1e-9, "at most half a tooth: {turns:?}");
    assert!(g.meshes[0].phase_error.unwrap() < 0.01, "{:?}", g.meshes[0].phase_error);
    // Interleaved already: nothing to turn.
    assert!(turned_to_mesh(&mut parts, 0).0.is_empty());
}

#[test]
fn turning_a_gear_into_mesh_carries_on_along_the_train() {
    // 8T, 24T, 8T, 24T in a row: the middle pair meets tooth on tooth, the others interleave.
    let mut parts = [
        gear(8, 0.0, DVec3::ZERO, DVec3::Z),
        gear(24, 7.5, DVec3::new(40.0, 0.0, 0.0), DVec3::Z),
        gear(8, 22.5, DVec3::new(80.0, 0.0, 0.0), DVec3::Z),
        gear(24, 0.0, DVec3::new(120.0, 0.0, 0.0), DVec3::Z),
    ];
    let g = build(&parts);
    let bad: Vec<f64> = g.meshes.iter().map(|m| m.phase_error.unwrap()).collect();
    assert_eq!(bad.iter().filter(|&&e| e > 0.45).count(), 1, "{bad:?}");
    let k = bad.iter().position(|&e| e > 0.45).unwrap();
    let (turns, g) = turned_to_mesh(&mut parts, k);
    // One gear of the middle pair turns, and the end gear past it after it.
    assert_eq!(turns.len(), 2, "{turns:?}");
    assert!(g.meshes.iter().all(|m| m.phase_error.unwrap() < 0.01), "{:?}", g.meshes);
}

#[test]
fn spur_mesh_ratio_and_phase() {
    // 8T at the origin and 24T two studs away; a half-tooth offset on the 24T meshes cleanly.
    let g = build(&[gear(8, 0.0, DVec3::ZERO, DVec3::Z), gear(24, 7.5, DVec3::new(40.0, 0.0, 0.0), DVec3::Z)]);
    assert_eq!(g.meshes.len(), 1);
    let m = &g.meshes[0];
    assert_eq!(m.kind, MeshKind::Spur);
    assert!((m.ratio + 8.0 / 24.0).abs() < 1e-9, "ω24 = −⅓ ω8, got {}", m.ratio);
    assert!(m.phase_error.unwrap() < 0.01, "{:?}", m.phase_error);

    let bad = build(&[gear(8, 0.0, DVec3::ZERO, DVec3::Z), gear(24, 0.0, DVec3::new(40.0, 0.0, 0.0), DVec3::Z)]);
    assert!(bad.meshes[0].phase_error.unwrap() > 0.45, "tooth on tooth");

    // Opposite axis directions flip the sign; too far apart: no mesh.
    let flipped = build(&[gear(8, 0.0, DVec3::ZERO, DVec3::Z), gear(24, 7.5, DVec3::new(40.0, 0.0, 0.0), -DVec3::Z)]);
    assert!((flipped.meshes[0].ratio - 8.0 / 24.0).abs() < 1e-9);
    assert!(build(&[gear(8, 0.0, DVec3::ZERO, DVec3::Z), gear(24, 0.0, DVec3::new(43.0, 0.0, 0.0), DVec3::Z)]).meshes.is_empty());
}

#[test]
fn spur_gears_set_diagonally_a_little_off_still_mesh() {
    // A 20T and a 24T two studs over and two down: 56.6 apart for 55, as builders place them.
    let diagonal = build(&[gear(20, 0.0, DVec3::ZERO, DVec3::Z), gear(24, 0.0, DVec3::new(40.0, 40.0, 0.0), DVec3::Z)]);
    assert_eq!(diagonal.meshes.len(), 1, "1.6 LDU off meshes");
    // A 20T and a 40T 1.2 too close (CardanLift).
    let close = build(&[gear(20, 0.0, DVec3::ZERO, DVec3::Z), gear(40, 0.0, DVec3::new(73.8, 0.0, 0.0), DVec3::Z)]);
    assert_eq!(close.meshes.len(), 1, "1.2 LDU too close meshes");
    // 2.5 off either way: apart.
    assert!(build(&[gear(20, 0.0, DVec3::ZERO, DVec3::Z), gear(24, 0.0, DVec3::new(57.5, 0.0, 0.0), DVec3::Z)]).meshes.is_empty());
    assert!(build(&[gear(20, 0.0, DVec3::ZERO, DVec3::Z), gear(24, 0.0, DVec3::new(52.5, 0.0, 0.0), DVec3::Z)]).meshes.is_empty());
}

#[test]
fn bevel_and_worm_meshes() {
    let bevel = |at: DVec3, axis: DVec3| {
        let mut p = gear(12, 0.0, at, axis);
        let d = Arc::make_mut(&mut p.data);
        if let FeatureR::Gear { kind, .. } = &mut d.features[0] {
            *kind = GearKind::Bevel;
        }
        p
    };
    // Pitch circles of two 15-LDU gears touching at (15, 0, 0).
    let g = build(&[bevel(DVec3::ZERO, DVec3::Z), bevel(DVec3::new(15.0, 0.0, 15.0), DVec3::X)]);
    assert_eq!(g.meshes.len(), 1);
    assert_eq!(g.meshes[0].kind, MeshKind::Bevel);
    assert!((g.meshes[0].ratio.abs() - 1.0).abs() < 1e-9);

    // Tilted 14° in the plane of both axes, its pitch circle on the other's: a bevelled gear
    // takes it; two spur gears do not mesh, nor does a bevel gear near the other's axle.
    let tilt = DVec3::new(0.0, (14f64).to_radians().sin(), (14f64).to_radians().cos());
    let beside = DVec3::new(0.0, 30.0, 0.0);
    let g = build(&[bevel(DVec3::ZERO, DVec3::Z), gear(12, 0.0, beside, tilt)]);
    assert_eq!(g.meshes.len(), 1);
    assert_eq!(g.meshes[0].kind, MeshKind::Bevel);
    assert!((g.meshes[0].ratio + 1.0).abs() < 1e-9, "turn opposite ways, like spur gears: {}", g.meshes[0].ratio);
    assert!(build(&[gear(12, 0.0, DVec3::ZERO, DVec3::Z), gear(12, 0.0, beside, tilt)]).meshes.is_empty());
    assert!(build(&[bevel(DVec3::ZERO, DVec3::Z), gear(12, 0.0, DVec3::new(0.0, 0.0, 3.0), tilt)]).meshes.is_empty());

    let worm = part(
        vec![cyl(DVec3::new(-20.0, 0.0, 0.0), DVec3::X, Gender::Female, SecKind::Axle, 40.0)],
        vec![FeatureR::Worm { id: "worm".into(), starts: 1, center: DVec3::ZERO, axis: DVec3::X, pitch_radius: 7.5, length: 40.0 }],
        DVec3::ZERO,
    );
    let wheel = gear(24, 0.0, DVec3::new(0.0, 37.5, 0.0), DVec3::Z);
    let g = build(&[worm, wheel]);
    assert_eq!(g.meshes.len(), 1);
    assert_eq!(g.meshes[0].kind, MeshKind::Worm);
    // Which way: the thread is right-handed (it climbs +X as it goes round +X), so turned about
    // +X the thread where it meets the wheel, on the worm's +Y side, moves back along −X. The
    // wheel's teeth there (30 below its centre) move with it: about +Z that is turning backwards.
    assert!((g.meshes[0].ratio + 1.0 / 24.0).abs() < 1e-9, "{}", g.meshes[0].ratio);
}

#[test]
fn a_worm_takes_a_crown_gear_by_the_outside_of_its_crown_teeth() {
    // 8094's turntable drive: a 24T crown gear (teeth up +Z to z = 12, its spur band ±3.6) and
    // a worm beside it, its axis 10 up, 40 out.
    let worm = |z: f64| {
        part(
            vec![cyl(DVec3::new(-20.0, 40.0, z), DVec3::X, Gender::Female, SecKind::Axle, 40.0)],
            vec![FeatureR::Worm { id: "worm".into(), starts: 1, center: DVec3::ZERO, axis: DVec3::X, pitch_radius: 10.2, length: 40.0 }],
            DVec3::new(0.0, 40.0, z),
        )
    };
    let crown = PartInst {
        bounds: Some((DVec3::new(-33.0, -33.0, -8.0), DVec3::new(33.0, 33.0, 12.0))),
        ..part(
            vec![cyl(DVec3::new(0.0, 0.0, -8.0), DVec3::Z, Gender::Female, SecKind::Axle, 20.0)],
            vec![FeatureR::Gear {
                id: "gear".into(),
                teeth: 24,
                kind: GearKind::Crown,
                center: DVec3::ZERO,
                axis: DVec3::Z,
                pitch_radius: 30.0,
                face_width: 7.3,
                ref_dir: DVec3::X,
                tooth_phase_deg: 0.0,
            }],
            DVec3::ZERO,
        )
    };
    let g = build(&[worm(10.0), crown.clone()]);
    assert_eq!(g.meshes.len(), 1, "beside the crown teeth");
    assert_eq!(g.meshes[0].kind, MeshKind::Worm);
    assert!((g.meshes[0].ratio.abs() - 1.0 / 24.0).abs() < 1e-9, "{}", g.meshes[0].ratio);
    assert!(build(&[worm(16.0), crown.clone()]).meshes.is_empty(), "above the tips");
    assert!(build(&[worm(-10.0), crown]).meshes.is_empty(), "below the gear, on its hub side");
}

#[test]
fn studs_lock_into_the_part_above() {
    let stud =
        Conn { id: "stud".into(), spins: false, group: None, origin: DVec3::ZERO, axis: -DVec3::Y, kind: ConnKind::Stud { height: 4.0 } };
    let plate =
        PartInst { bounds: Some((DVec3::new(-10.0, 0.0, -10.0), DVec3::new(10.0, 8.0, 10.0))), ..part(vec![stud], vec![], DVec3::ZERO) };
    // A brick whose body spans y = −24..0 sits on top (LDraw: −Y is up).
    let brick = PartInst {
        bounds: Some((DVec3::new(-10.0, 0.0, -10.0), DVec3::new(10.0, 24.0, 10.0))),
        ..part(vec![], vec![], DVec3::new(0.0, -24.0, 0.0))
    };
    let g = build(&[plate, brick]);
    assert_eq!(g.cluster_of[0], g.cluster_of[1]);
    assert_eq!(g.joints[0].kind, JointKind::Rigid);
}

#[test]
fn beam_on_two_parallel_axles_slides() {
    // Two axles along Y through the outer holes of a beam: the beam slides along them.
    let axle = |x: f64| part(vec![cyl(DVec3::new(x, -40.0, 0.0), DVec3::Y, Gender::Male, SecKind::Axle, 80.0)], vec![], DVec3::ZERO);
    let frame = part(
        vec![
            cyl(DVec3::new(0.0, -40.0, 0.0), DVec3::Y, Gender::Female, SecKind::Axle, 10.0),
            cyl(DVec3::new(40.0, -40.0, 0.0), DVec3::Y, Gender::Female, SecKind::Axle, 10.0),
        ],
        vec![],
        DVec3::ZERO,
    );
    let g = build(&[frame, axle(0.0), axle(40.0), beam(DVec3::ZERO)]);
    assert_eq!(g.cluster_of[0], g.cluster_of[1], "axles are locked in the frame");
    assert_ne!(g.cluster_of[0], g.cluster_of[3], "the beam is not welded to the frame");
    let rel = g.relations.iter().find(|r| (r.0, r.1) == (g.cluster_of[0].min(g.cluster_of[3]), g.cluster_of[0].max(g.cluster_of[3])));
    assert!(matches!(rel, Some((_, _, JointKind::Prismatic { axis })) if axis.dir.dot(DVec3::Y).abs() > 0.99), "{rel:?}");

    // Pins instead of axles keep it rigid (pins do not slide).
    let parts = [beam(DVec3::ZERO), beam(DVec3::new(0.0, 20.0, 0.0)), pin(0.0), pin(40.0)];
    assert!(build(&parts).relations.iter().all(|r| !matches!(r.2, JointKind::Prismatic { .. })));
}

#[test]
fn a_stud_level_with_a_parts_own_studs_is_beside_it() {
    // 2 x 2 plates: studs on top at y = 0, the bounds reaching them at y = -4.
    let plate = |at: DVec3| {
        let stud = |x: f64, z: f64| Conn {
            id: "s".into(),
            spins: false,
            group: None,
            origin: DVec3::new(x, 0.0, z),
            axis: DVec3::NEG_Y,
            kind: ConnKind::Stud { height: 4.0 },
        };
        let conns = vec![stud(-10.0, -10.0), stud(10.0, -10.0), stud(-10.0, 10.0), stud(10.0, 10.0)];
        PartInst { bounds: Some((DVec3::new(-20.0, -4.0, -20.0), DVec3::new(20.0, 8.0, 20.0))), ..part(conns, vec![], at) }
    };
    // One on the other: joined.
    assert_eq!(build(&[plate(DVec3::ZERO), plate(DVec3::new(0.0, -8.0, 0.0))]).joints.len(), 1);
    // Level, one stud across, as in a notch the bounding box does not show: not joined.
    assert!(build(&[plate(DVec3::ZERO), plate(DVec3::new(20.0, 0.0, 0.0))]).joints.is_empty());
}

#[test]
fn flag_clip_turns_on_a_bar_and_universal_joints_couple() {
    let r4 = |origin: DVec3, gender: Gender, len: f64| Conn {
        id: "c".into(),
        spins: false,
        group: None,
        origin,
        axis: DVec3::X,
        kind: ConnKind::Cyl {
            gender,
            sections: vec![Section { kind: SecKind::Round, radius: 4.0, length: len }],
            caps: (false, false),
            friction: false,
        },
    };
    // A bar along X held by a clip, and a flag clipped on the bar further along.
    let holder = part(vec![r4(DVec3::ZERO, Gender::Female, 8.0)], vec![], DVec3::ZERO);
    let bar = part(vec![r4(DVec3::ZERO, Gender::Male, 60.0)], vec![], DVec3::ZERO);
    let flag = part(vec![r4(DVec3::new(30.0, 0.0, 0.0), Gender::Female, 8.0)], vec![], DVec3::ZERO);
    let g = build(&[holder, bar, flag]);
    assert_eq!(g.joints.len(), 2);
    assert!(g.joints.iter().all(|j| matches!(j.kind, JointKind::Revolute { axis, .. } if axis.dir.dot(DVec3::X).abs() > 0.99)));

    // The same bar pushed into an axle hole (an antenna through a liftarm) turns with friction.
    let liftarm = part(vec![cyl(DVec3::new(10.0, 0.0, 0.0), DVec3::X, Gender::Female, SecKind::Axle, 10.0)], vec![], DVec3::ZERO);
    let bar = part(vec![r4(DVec3::ZERO, Gender::Male, 60.0)], vec![], DVec3::ZERO);
    let g = build(&[liftarm, bar]);
    assert!(matches!(g.joints[..], [ref j] if matches!(j.kind, JointKind::Revolute { friction: true, .. })));

    // Two universal-joint ends sharing a cross, shafts 10 degrees off straight.
    let uj =
        |axis: DVec3| part(vec![], vec![FeatureR::UJoint { id: "u".into(), center: DVec3::ZERO, axis, yoke: DVec3::ZERO }], DVec3::ZERO);
    let bent = DVec3::new(-(10f64.to_radians().dcos()), 10f64.to_radians().dsin(), 0.0);
    let g = build(&[uj(DVec3::X), uj(bent)]);
    assert_eq!(g.meshes.len(), 1);
    assert_eq!(g.meshes[0].kind, MeshKind::UJoint);
    assert_eq!(g.meshes[0].ratio, -1.0, "same turning sense seen along each shaft away from the cross");
}

#[test]
fn a_bar_in_a_clip_is_held_but_chain_links_clipped_together_hinge() {
    let r4 = |gender: Gender, len: f64, clip: bool| Conn {
        id: "c".into(),
        spins: false,
        group: None,
        origin: DVec3::ZERO,
        axis: DVec3::X,
        kind: ConnKind::Cyl {
            gender,
            sections: vec![Section { kind: SecKind::Round, radius: 4.0, length: len }],
            caps: (false, false),
            friction: clip,
        },
    };
    // A clip (LDCad's SNAP_CLP grips) on another part's bar: held fast.
    let clip = part(vec![r4(Gender::Female, 8.0, true)], vec![], DVec3::ZERO);
    let bar = part(vec![r4(Gender::Male, 20.0, false)], vec![], DVec3::ZERO);
    let g = build(&[clip, bar]);
    assert!(matches!(g.joints[..], [ref j] if j.kind == JointKind::Rigid), "{:?}", g.joints);
    // Chain links: each one's clip on the next one's bar (one part, so one shared data) hinges.
    let link = Arc::new(ResolvedPart {
        conns: vec![r4(Gender::Female, 8.0, true), r4(Gender::Male, 20.0, false)],
        features: vec![],
        dropped: 0,
        takes_studs: None,
        link: None,
        under: Default::default(),
    });
    let at = |x: f64| PartInst { xform: DAffine3::from_translation(DVec3::new(x, 0.0, 0.0)), data: link.clone(), bounds: None };
    let g = build(&[at(0.0), at(6.0)]);
    assert!(!g.joints.is_empty() && g.joints.iter().all(|j| matches!(j.kind, JointKind::Revolute { .. })), "{:?}", g.joints);
    // A chain link clipped on a different chain link (a 3711 on the 3873 tread link that takes
    // its clips) hinges too; were they rigid, the drive could not bend the chain there.
    let chain_link = |family: &str| {
        let link = kb_partdata::flex::LinkR {
            family: family.into(),
            pitch: 16.0,
            gear_teeth_per_link: Some(2),
            rear: DVec3::ZERO,
            front: DVec3::new(0.0, 0.0, 16.0),
            axis: DVec3::X,
        };
        Arc::new(ResolvedPart {
            conns: vec![r4(Gender::Female, 8.0, true), r4(Gender::Male, 20.0, false)],
            link: Some(link),
            ..Default::default()
        })
    };
    let (plain, tread) = (chain_link("chain"), chain_link("chain"));
    let at = |data: &Arc<ResolvedPart>, x: f64| PartInst {
        xform: DAffine3::from_translation(DVec3::new(x, 0.0, 0.0)),
        data: data.clone(),
        bounds: None,
    };
    let g = build(&[at(&plain, 0.0), at(&tread, 6.0)]);
    assert!(!g.joints.is_empty() && g.joints.iter().all(|j| matches!(j.kind, JointKind::Revolute { .. })), "{:?}", g.joints);
}

#[test]
fn a_stud_in_a_pin_hole_turns_with_friction() {
    // A pin hole along Y (counterbore r 8, then r 6) and a stud pushed into it from below; one
    // beside the axis and one in a wide bore don't connect.
    let hole = |r: f64| Conn {
        id: "hole".into(),
        spins: false,
        group: None,
        origin: DVec3::ZERO,
        axis: DVec3::Y,
        kind: ConnKind::Cyl {
            gender: Gender::Female,
            sections: vec![
                Section { kind: SecKind::Round, radius: r.max(8.0), length: 2.0 },
                Section { kind: SecKind::Round, radius: r, length: 8.0 },
            ],
            caps: (false, false),
            friction: false,
        },
    };
    let stud = |at: DVec3| {
        part(
            vec![Conn {
                id: "stud".into(),
                spins: false,
                group: None,
                origin: DVec3::ZERO,
                axis: DVec3::Y,
                kind: ConnKind::Stud { height: 4.0 },
            }],
            vec![],
            at,
        )
    };
    let g = build(&[part(vec![hole(6.0)], vec![], DVec3::ZERO), stud(DVec3::ZERO)]);
    assert_eq!(g.joints.len(), 1, "{:?}", g.joints);
    assert!(matches!(g.joints[0].kind, JointKind::Revolute { friction: true, .. }), "{:?}", g.joints[0].kind);
    assert!(build(&[part(vec![hole(6.0)], vec![], DVec3::ZERO), stud(DVec3::new(3.0, 0.0, 0.0))]).joints.is_empty());
    assert!(build(&[part(vec![hole(10.0)], vec![], DVec3::ZERO), stud(DVec3::ZERO)]).joints.is_empty());
}

#[test]
fn a_stud_in_a_clip_of_a_studded_part_turns() {
    // A piston block (studs on top, a clip along X) on a rod's side knob (a stud along X): the
    // knob sits inside the block's box, but in its clip it turns.
    let clip = Conn {
        id: "clip".into(),
        spins: false,
        group: None,
        origin: DVec3::new(-2.0, 0.0, 0.0),
        axis: DVec3::X,
        kind: ConnKind::Cyl {
            gender: Gender::Female,
            sections: vec![Section { kind: SecKind::Round, radius: 6.0, length: 4.0 }],
            caps: (false, false),
            friction: true,
        },
    };
    let top = Conn {
        id: "top".into(),
        spins: false,
        group: None,
        origin: DVec3::new(0.0, -10.0, 0.0),
        axis: DVec3::NEG_Y,
        kind: ConnKind::Stud { height: 4.0 },
    };
    let block = PartInst { bounds: Some((DVec3::splat(-10.0), DVec3::splat(10.0))), ..part(vec![clip.clone(), top], vec![], DVec3::ZERO) };
    let knob = Conn {
        id: "knob".into(),
        spins: false,
        group: None,
        origin: DVec3::new(-2.0, 0.0, 0.0),
        axis: DVec3::X,
        kind: ConnKind::Stud { height: 4.0 },
    };
    let rod = part(vec![knob.clone()], vec![], DVec3::ZERO);
    let g = build(&[block.clone(), rod]);
    assert_eq!(g.joints.len(), 1, "{:?}", g.joints);
    assert!(matches!(g.joints[0].kind, JointKind::Revolute { .. }), "{:?}", g.joints[0].kind);
    assert_ne!(g.cluster_of[0], g.cluster_of[1]);
    // In a plain (not clip) hole of the same block, the stud still locks as before.
    let plain = Conn {
        kind: ConnKind::Cyl {
            gender: Gender::Female,
            sections: vec![Section { kind: SecKind::Round, radius: 6.0, length: 4.0 }],
            caps: (false, false),
            friction: false,
        },
        ..clip
    };
    let block = PartInst { data: part(vec![plain, block.data.conns[1].clone()], vec![], DVec3::ZERO).data, ..block };
    let g = build(&[block, part(vec![knob], vec![], DVec3::ZERO)]);
    assert_eq!(g.cluster_of[0], g.cluster_of[1], "{:?}", g.joints);
}

/// A part with a box (`lo..hi` around `at`) and no connectors.
fn boxed(at: DVec3, lo: DVec3, hi: DVec3) -> PartInst {
    PartInst { bounds: Some((lo, hi)), ..part(vec![], vec![], at) }
}

#[test]
fn a_body_between_two_walls_is_guided() {
    use crate::{ForcedJoint, JointOverride, Overrides, build_with};
    let wall = |x: f64| boxed(DVec3::new(x, 0.0, 0.0), DVec3::new(-10.0, -20.0, -10.0), DVec3::new(10.0, 20.0, 10.0));
    let lifter = boxed(DVec3::ZERO, DVec3::new(-30.0, -10.0, -10.0), DVec3::new(30.0, 10.0, 10.0));
    let rigid = |a: u32, b: u32| JointOverride { a, b, kind: ForcedJoint::Rigid };
    let ov = Overrides { joints: vec![rigid(0, 1)], ..Default::default() };
    // Walls touching both ends of the lifter (x = ±30), joined into one frame body.
    let (g, _) = build_with(&[wall(-40.0), wall(40.0), lifter.clone()], &[], &ov);
    assert_eq!(g.guides.len(), 1, "{:?}", g.guides);
    let gd = g.guides[0];
    let pair = [gd.bodies.0, gd.bodies.1];
    assert!(pair.contains(&g.cluster_of[0]) && pair.contains(&g.cluster_of[2]));
    assert_eq!(gd.normal, DVec3::X);
    // One wall 1 LDU clear: not held.
    let (g, _) = build_with(&[wall(-41.0), wall(40.0), lifter.clone()], &[], &ov);
    assert!(g.guides.is_empty(), "{:?}", g.guides);
    // Walls of two different bodies: not held by either.
    let (g, _) = build_with(&[wall(-40.0), wall(40.0), lifter], &[], &Overrides::default());
    assert!(g.guides.is_empty(), "{:?}", g.guides);
}

#[test]
fn the_guide_of_a_body_held_by_many_parts_names_the_same_parts_every_build() {
    use crate::{ForcedJoint, JointOverride, Overrides, build_with};
    let wall = |x: f64| boxed(DVec3::new(x, 0.0, 0.0), DVec3::new(-10.0, -20.0, -10.0), DVec3::new(10.0, 20.0, 10.0));
    let lifter = boxed(DVec3::ZERO, DVec3::new(-30.0, -10.0, -10.0), DVec3::new(30.0, 10.0, 10.0));
    let ov = Overrides { joints: vec![JointOverride { a: 0, b: 1, kind: ForcedJoint::Rigid }], ..Default::default() };
    let build = || build_with(&[wall(-40.0), wall(40.0), lifter.clone()], &[], &ov).0.guides;
    let first = build();
    assert_eq!(first.len(), 1, "{first:?}");
    for _ in 0..64 {
        assert_eq!(build(), first);
    }
}

/// A pin (part `pin`) turning in a hole of `part` at `x`, about Y.
fn pin_in_hole(pin: u32, part: u32, x: f64) -> crate::matching::Contact {
    let line = crate::Line3 { point: DVec3::new(x, 0.0, 0.0), dir: DVec3::Y };
    crate::matching::Contact {
        male: pin,
        female: part,
        kind: crate::matching::ContactKind::Free,
        point: line.point,
        dir: line.dir,
        axle: line,
        friction: false,
        slides: false,
        overlap: 10.0,
        male_range: (-5.0, 5.0),
        female_range: (-5.0, 5.0),
        male_ci: 0,
        female_ci: Some(0),
        male_conn: 0,
        female_conn: Some(0),
    }
}

#[test]
fn a_round_hole_between_two_bushes_on_its_axle_pushes_the_axle_along() {
    // An axle (part 0) along X through a round hole of part 1 at x = 0 (20 long), with parts 2
    // and 3 fixed on the axle at x = -20 and x = 20 (20 long each): flush against both faces.
    let on_axle = |female: u32, x: f64, kind, slides| crate::matching::Contact {
        kind,
        slides,
        female_range: (-10.0, 10.0),
        ..crate::matching::Contact {
            point: DVec3::new(x, 0.0, 0.0),
            dir: DVec3::X,
            axle: crate::Line3 { point: DVec3::new(x, 0.0, 0.0), dir: DVec3::X },
            ..pin_in_hole(0, female, x)
        }
    };
    let hole = on_axle(1, 0.0, crate::matching::ContactKind::Free, true);
    let bush = |female, x| on_axle(female, x, crate::matching::ContactKind::Locked, false);
    let slides = |contacts: Vec<crate::matching::Contact>| {
        let g = crate::graph::assemble(4, contacts, &[], &[], &[], &[]);
        let j = g.joints.iter().find(|j| (j.a, j.b) == (0, 1)).expect("a joint between axle and hole");
        match j.kind {
            JointKind::Revolute { slides, .. } => slides,
            k => panic!("{k:?}"),
        }
    };
    assert!(!slides(vec![hole.clone(), bush(2, -20.0), bush(3, 20.0)]), "clamped both sides: turns only");
    // A bush on one side only stops it one way: it still slides.
    assert!(slides(vec![hole.clone(), bush(2, -20.0)]));
    // A gap between hole and bush: it slides.
    assert!(slides(vec![hole, bush(2, -25.0), bush(3, 20.0)]));
}

#[test]
fn rigidity_through_pins_a_hair_apart_comes_out_the_same_every_build() {
    // Parts 0 and 1 joined by four pins, each a passive intermediate. Their lines are not
    // transitively the same (0 ~ 0.4 ~ 0.8, but 0 and 0.8 are apart), so whether the two parts
    // lock depends on the order the implied axes are read in, which must not change.
    let at = [0.4, 0.0, 0.4, 0.8];
    let contacts: Vec<_> = at.iter().enumerate().flat_map(|(i, &x)| [0, 1].map(|p| pin_in_hole(i as u32 + 2, p, x))).collect();
    let build = || crate::graph::assemble(6, contacts.clone(), &[], &[], &[], &[]);
    let first = build();
    for _ in 0..64 {
        let g = build();
        assert_eq!(g.cluster_of, first.cluster_of);
        assert_eq!(g.relations, first.relations);
        assert_eq!(g.implied, first.implied);
    }
}

#[test]
fn a_driving_ring_slides_keyed_on_its_extension_and_only_its_group_fits() {
    // An extension (grouped male, along X) and a ring on it (grouped female), both 60 long.
    let ridges =
        |gender| Conn { group: Some("drivingring2".into()), ..cyl(DVec3::new(-30.0, 0.0, 0.0), DVec3::X, gender, SecKind::Axle, 60.0) };
    let g = build(&[part(vec![ridges(Gender::Male)], vec![], DVec3::ZERO), part(vec![ridges(Gender::Female)], vec![], DVec3::ZERO)]);
    assert_ne!(g.cluster_of[0], g.cluster_of[1]);
    assert!(matches!(g.joints[..], [crate::Joint { kind: JointKind::Prismatic { .. }, .. }]), "{:?}", g.joints);
    // An ungrouped axle hole on the same line does not take the grouped male.
    let hole = cyl(DVec3::new(-30.0, 0.0, 0.0), DVec3::X, Gender::Female, SecKind::Axle, 60.0);
    let g = build(&[part(vec![ridges(Gender::Male)], vec![], DVec3::ZERO), part(vec![hole], vec![], DVec3::ZERO)]);
    assert!(g.joints.is_empty(), "{:?}", g.joints);
}

#[test]
fn a_grouped_round_pin_turns_about_its_axis_and_a_keyed_one_holds() {
    // A hinge brick's pin and hole (LDCad's hgBrA group), upright at x = 10: it turns, without
    // sliding, about the connector's line.
    let hinge = |gender, kind| Conn { group: Some("hgbra".into()), ..cyl(DVec3::new(10.0, -8.0, 0.0), DVec3::Y, gender, kind, 16.0) };
    let g = build(&[
        part(vec![hinge(Gender::Male, SecKind::Round)], vec![], DVec3::ZERO),
        part(vec![hinge(Gender::Female, SecKind::Round)], vec![], DVec3::ZERO),
    ]);
    let [crate::Joint { kind: JointKind::Revolute { axis, slides: false, .. }, .. }] = g.joints[..] else { panic!("{:?}", g.joints) };
    assert!(axis.dir.y.abs() > 0.999 && (axis.point.x - 10.0).abs() < 1e-9 && axis.point.z.abs() < 1e-9, "{axis:?}");
    // Square (keyed) sections in a group that does not slide (a mast) hold.
    let g = build(&[
        part(vec![Conn { group: Some("mast".into()), ..hinge(Gender::Male, SecKind::Axle) }], vec![], DVec3::ZERO),
        part(vec![Conn { group: Some("mast".into()), ..hinge(Gender::Female, SecKind::Axle) }], vec![], DVec3::ZERO),
    ]);
    assert_eq!(g.cluster_of[0], g.cluster_of[1], "{:?}", g.joints);
    // A round pin in a sliding group (a pneumatic cylinder) turns and slides.
    let g = build(&[
        part(vec![Conn { group: Some("pneucyl".into()), ..hinge(Gender::Male, SecKind::Round) }], vec![], DVec3::ZERO),
        part(vec![Conn { group: Some("pneucyl".into()), ..hinge(Gender::Female, SecKind::Round) }], vec![], DVec3::ZERO),
    ]);
    assert!(matches!(g.joints[..], [crate::Joint { kind: JointKind::Revolute { slides: true, .. }, .. }]), "{:?}", g.joints);
}

#[test]
fn a_ring_held_only_by_a_gear_inside_turns_on_the_frame() {
    // A frame with a round hole at x = 150, an axle turning in it with a 20T gear, and a 140T
    // internal ring (pitch radius 175) about the origin that touches nothing.
    let frame = part(vec![cyl(DVec3::new(150.0, -10.0, 0.0), DVec3::Y, Gender::Female, SecKind::Round, 20.0)], vec![], DVec3::ZERO);
    let axle = part(vec![cyl(DVec3::new(150.0, -30.0, 0.0), DVec3::Y, Gender::Male, SecKind::Axle, 60.0)], vec![], DVec3::ZERO);
    let pinion = gear(20, 0.0, DVec3::new(150.0, 20.0, 0.0), DVec3::Y);
    let ring = FeatureR::Gear {
        id: "gear".into(),
        teeth: 140,
        kind: GearKind::Internal,
        center: DVec3::new(0.0, 20.0, 0.0),
        axis: DVec3::Y,
        pitch_radius: 175.0,
        face_width: 20.0,
        ref_dir: DVec3::X,
        tooth_phase_deg: 0.0,
    };
    let parts = [frame, axle, pinion, part(vec![], vec![ring], DVec3::ZERO)];
    let g = build(&parts);
    let m = g.meshes.iter().find(|m| [m.a.0, m.b.0].contains(&3)).expect("the ring meshes with the gear");
    assert_eq!(m.kind, MeshKind::Spur);
    let w = if m.a.0 == 3 { 140.0 / 20.0 } else { 20.0 / 140.0 };
    assert!((m.ratio - w).abs() < 1e-9, "the ring turns the gear's way: {}", m.ratio);
    let (fc, rc) = (g.cluster_of[0], g.cluster_of[3]);
    let bearing = g.relations.iter().find(|r| (r.0, r.1) == (fc.min(rc), fc.max(rc))).expect("the ring turns on the frame");
    let JointKind::Revolute { axis, .. } = bearing.2 else { panic!("{bearing:?}") };
    assert!(axis.dir.dot(DVec3::Y).abs() > 0.9999 && axis.point.reject_from(DVec3::Y).length() < 1e-9, "{axis:?}");
}

#[test]
fn an_axle_through_a_round_bricks_axle_hole_turns_it() {
    // As 3941 (Brick 2 x 2 Round): one female cylinder down from its top, its axle hole 4 deep in
    // the top plate, then the wide underside (r16, 20 deep). An axle turning in a frame hole runs
    // up through it: the middle of the engaged range is in the underside, far too wide to hold
    // it, but the axle hole locks the brick to the axle.
    let frame = part(vec![cyl(DVec3::new(0.0, 40.0, 0.0), DVec3::NEG_Y, Gender::Female, SecKind::Round, 20.0)], vec![], DVec3::ZERO);
    let axle = part(vec![cyl(DVec3::new(0.0, 40.0, 0.0), DVec3::NEG_Y, Gender::Male, SecKind::Axle, 80.0)], vec![], DVec3::ZERO);
    let brick = Conn {
        kind: ConnKind::Cyl {
            gender: Gender::Female,
            sections: vec![
                Section { kind: SecKind::Axle, radius: 6.0, length: 4.0 },
                Section { kind: SecKind::Round, radius: 16.0, length: 20.0 },
            ],
            caps: (false, false),
            friction: false,
        },
        ..cyl(DVec3::new(0.0, -24.0, 0.0), DVec3::Y, Gender::Female, SecKind::Round, 24.0)
    };
    let g = build(&[frame, axle, part(vec![brick], vec![], DVec3::ZERO)]);
    assert_eq!(g.cluster_of[1], g.cluster_of[2], "the brick is locked on the axle");
    assert_ne!(g.cluster_of[0], g.cluster_of[1], "the axle turns in the frame");
}

/// A round part on its own axle hole along Z at `at`: radius `r`, `w` thick.
fn wheel(at: DVec3, r: f64, w: f64) -> PartInst {
    PartInst {
        bounds: Some((DVec3::new(-r, -r, -w * 0.5), DVec3::new(r, r, w * 0.5))),
        ..part(vec![cyl(DVec3::new(0.0, 0.0, -w * 0.5), DVec3::Z, Gender::Female, SecKind::Axle, w)], vec![], at)
    }
}

#[test]
fn wheels_touching_rim_to_rim_drive_each_other_by_friction() {
    // A 30 and a 20 radius wheel, 50 apart: one turns the other the other way, 1.5 times as fast.
    let g = build(&[wheel(DVec3::ZERO, 30.0, 10.0), wheel(DVec3::new(50.0, 0.0, 0.0), 20.0, 10.0)]);
    let m: Vec<_> = g.meshes.iter().filter(|m| m.kind == MeshKind::Friction).collect();
    assert_eq!(m.len(), 1, "{:?}", g.meshes);
    assert!((m[0].ratio + 1.5).abs() < 1e-9, "{}", m[0].ratio);
    // Apart, or one past the other along the axles: nothing.
    assert!(build(&[wheel(DVec3::ZERO, 30.0, 10.0), wheel(DVec3::new(55.0, 0.0, 0.0), 20.0, 10.0)]).meshes.is_empty());
    assert!(build(&[wheel(DVec3::ZERO, 30.0, 10.0), wheel(DVec3::new(50.0, 0.0, 30.0), 20.0, 10.0)]).meshes.is_empty());
    // Round pin joiners side by side (a stud across, two long) are not wheels.
    assert!(build(&[wheel(DVec3::ZERO, 10.0, 40.0), wheel(DVec3::new(20.0, 0.0, 0.0), 10.0, 40.0)]).meshes.is_empty());
}

/// A knob wheel (32072) on its axle along `axis` at `at`.
fn knob(at: DVec3, axis: DVec3) -> PartInst {
    let mut p = gear(4, 0.0, at, axis);
    let d = Arc::make_mut(&mut p.data);
    if let FeatureR::Gear { kind, pitch_radius, face_width, .. } = &mut d.features[0] {
        (*kind, *pitch_radius, *face_width) = (GearKind::Knob, 20.0, 14.0);
    }
    p
}

#[test]
fn knob_wheels_mesh_one_to_one_side_by_side_and_crossed_but_not_with_gears() {
    // Side by side, two studs apart: opposite ways.
    let g = build(&[knob(DVec3::ZERO, DVec3::Z), knob(DVec3::new(40.0, 0.0, 0.0), DVec3::Z)]);
    assert_eq!(g.meshes.len(), 1, "{:?}", g.meshes);
    assert_eq!(g.meshes[0].kind, MeshKind::Knob);
    assert!((g.meshes[0].ratio + 1.0).abs() < 1e-9, "{}", g.meshes[0].ratio);
    // Crossed: the axles meet at (0, 0, 20), each wheel a stud from there. Where the knobs meet,
    // (20, 0, 0), the first turning about +Z moves +Y, and so does the second about +X: 1:1.
    let g = build(&[knob(DVec3::ZERO, DVec3::Z), knob(DVec3::new(20.0, 0.0, 20.0), DVec3::X)]);
    assert_eq!(g.meshes.len(), 1, "{:?}", g.meshes);
    assert!((g.meshes[0].ratio - 1.0).abs() < 1e-9, "{}", g.meshes[0].ratio);
    // Too far apart either way, axles that pass each other, or a knob wheel and a gear: nothing.
    assert!(build(&[knob(DVec3::ZERO, DVec3::Z), knob(DVec3::new(50.0, 0.0, 0.0), DVec3::Z)]).meshes.is_empty());
    assert!(build(&[knob(DVec3::ZERO, DVec3::Z), knob(DVec3::new(40.0, 0.0, 40.0), DVec3::X)]).meshes.is_empty());
    assert!(build(&[knob(DVec3::ZERO, DVec3::Z), knob(DVec3::new(20.0, 10.0, 20.0), DVec3::X)]).meshes.is_empty());
    assert!(build(&[knob(DVec3::ZERO, DVec3::Z), gear(24, 0.0, DVec3::new(50.0, 0.0, 0.0), DVec3::Z)]).meshes.is_empty());
}

/// A seat or bore in a rim group: a keyed cylinder of radius `r` from `z` along −Z.
fn seat(group: &str, gender: Gender, r: f64, z: f64, len: f64) -> Conn {
    Conn {
        id: "seat".into(),
        spins: false,
        group: Some(group.into()),
        origin: DVec3::new(0.0, 0.0, z),
        axis: -DVec3::Z,
        kind: ConnKind::Cyl {
            gender,
            sections: vec![Section { kind: SecKind::Axle, radius: r, length: len }],
            caps: (false, false),
            friction: false,
        },
    }
}

#[test]
fn a_tyre_turns_with_its_rim_on_a_pin_whichever_way_round() {
    // A 42610-like rim (pin hole and seat, z = 10..−10) on a pin turning in a frame's hole, and a
    // 50951-like tyre on it (bore z = 8..−8), placed as is or turned over.
    let frame = part(vec![cyl(DVec3::new(0.0, 0.0, 10.0), DVec3::Z, Gender::Female, SecKind::Round, 20.0)], vec![], DVec3::ZERO);
    let pin = part(vec![cyl(DVec3::new(0.0, 0.0, -10.0), DVec3::Z, Gender::Male, SecKind::Round, 40.0)], vec![], DVec3::ZERO);
    let rim = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, 10.0), -DVec3::Z, Gender::Female, SecKind::Round, 20.0),
            seat("rim11_8", Gender::Male, 14.0, 10.0, 20.0),
        ],
        vec![],
        DVec3::ZERO,
    );
    let tyre = |group: &str, flipped: bool| PartInst {
        xform: if flipped { DAffine3::from_rotation_x(std::f64::consts::PI) } else { DAffine3::IDENTITY },
        ..part(vec![seat(group, Gender::Female, 14.0, 8.0, 16.0)], vec![], DVec3::ZERO)
    };
    for flipped in [false, true] {
        let g = build(&[frame.clone(), pin.clone(), rim.clone(), tyre("rim11_8", flipped)]);
        assert_eq!(g.cluster_of[2], g.cluster_of[3], "the tyre is held by its rim (flipped: {flipped}): {:?}", g.joints);
        assert_ne!(g.cluster_of[0], g.cluster_of[2], "the wheel turns on the frame");
    }
    // A tyre of another rim's group is not held.
    let g = build(&[frame, pin, rim, tyre("rim8_6", false)]);
    assert!(g.attached(3, false).len() == 1, "{:?}", g.joints);
}

#[test]
fn a_tyre_with_no_rim_data_rides_the_rim_it_sits_round() {
    // A 56145-like rim (axle hole, box radius 15 by 10 wide along Z) on an axle turning in a
    // frame, and a 55976-like tyre with no connectors round it (radius 26, 15 wide): the tyre
    // turns with the rim. Off its middle, or on its own, it is held by nothing.
    let frame = part(vec![cyl(DVec3::new(0.0, 0.0, 30.0), DVec3::Z, Gender::Female, SecKind::Round, 20.0)], vec![], DVec3::ZERO);
    let axle = part(vec![cyl(DVec3::new(0.0, 0.0, -20.0), DVec3::Z, Gender::Male, SecKind::Axle, 60.0)], vec![], DVec3::ZERO);
    let rim = PartInst {
        bounds: Some((DVec3::new(-15.0, -15.0, -10.0), DVec3::new(15.0, 15.0, 10.0))),
        ..part(vec![cyl(DVec3::new(0.0, 0.0, -10.0), DVec3::Z, Gender::Female, SecKind::Axle, 20.0)], vec![], DVec3::ZERO)
    };
    let tyre = |z: f64| PartInst {
        bounds: Some((DVec3::new(-26.0, -26.0, -15.0), DVec3::new(26.0, 26.0, 15.0))),
        ..part(vec![], vec![], DVec3::new(0.0, 0.0, z))
    };
    let g = build(&[frame.clone(), axle.clone(), rim.clone(), tyre(0.0)]);
    assert_eq!(g.cluster_of[2], g.cluster_of[3], "the tyre rides its rim: {:?}", g.joints);
    assert_ne!(g.cluster_of[0], g.cluster_of[2], "the wheel turns on the frame");
    let g = build(&[frame, axle, rim, tyre(40.0)]);
    assert_ne!(g.cluster_of[2], g.cluster_of[3], "a tyre off the rim is not held");
}

/// A ball (male) or socket (female) of radius 6 at `origin`.
fn ball(origin: DVec3, gender: Gender) -> Conn {
    Conn { id: "ball".into(), spins: false, group: None, origin, axis: DVec3::Z, kind: ConnKind::Ball { gender, radius: 6.0 } }
}

#[test]
fn a_spindle_drivers_ball_in_a_steering_hub_is_a_cv_joint() {
    // As 32494 in 92909: the driver's axle hole runs from z = 50 back to its ball at 0; the hub's
    // socket is at the ball, its axle hole on from it (z = −10..−20, the far side).
    let driver = part(
        vec![cyl(DVec3::new(0.0, 0.0, 50.0), DVec3::NEG_Z, Gender::Female, SecKind::Axle, 30.0), ball(DVec3::ZERO, Gender::Male)],
        vec![],
        DVec3::ZERO,
    );
    let hub = part(
        vec![ball(DVec3::ZERO, Gender::Female), cyl(DVec3::new(0.0, 0.0, -10.0), DVec3::NEG_Z, Gender::Female, SecKind::Axle, 10.0)],
        vec![],
        DVec3::ZERO,
    );
    let g = build(&[driver, hub]);
    assert_eq!(g.balls.len(), 1, "{:?}", g.balls);
    assert_eq!((g.balls[0].male, g.balls[0].female), (0, 1));
    let cv: Vec<_> = g.meshes.iter().filter(|m| m.kind == MeshKind::Cv).collect();
    assert_eq!(cv.len(), 1, "{:?}", g.meshes);
    assert_eq!(cv[0].ratio, 1.0);
    // Both shafts point along the drive line, from the driver (+Z side) through the ball to the
    // hub (−Z side): turning the same way about it.
    let (a, b) = cv[0].axes.expect("a CV joint has its own axes");
    assert!(a.dir.dot(DVec3::NEG_Z) > 0.9999 && b.dir.dot(DVec3::NEG_Z) > 0.9999, "{a:?} {b:?}");
    assert!(g.contacts.is_empty(), "a ball is not a cylinder contact");
}

#[test]
fn a_tow_ball_on_a_round_pin_only_holds() {
    // As 6628: a round pin with a ball on its end, in a link's socket.
    let pin = part(
        vec![cyl(DVec3::new(0.0, 0.0, 30.0), DVec3::NEG_Z, Gender::Male, SecKind::Round, 20.0), ball(DVec3::ZERO, Gender::Male)],
        vec![],
        DVec3::ZERO,
    );
    let link = part(vec![ball(DVec3::new(0.0, 0.0, 0.4), Gender::Female)], vec![], DVec3::ZERO);
    let g = build(&[pin.clone(), link.clone()]);
    assert_eq!(g.balls.len(), 1, "seated within a little slop: {:?}", g.balls);
    assert!(g.balls[0].cv.is_none(), "not keyed: no drive");
    assert!(!g.meshes.iter().any(|m| m.kind == MeshKind::Cv));
    // A socket a stud away holds nothing.
    let away = PartInst { xform: DAffine3::from_translation(DVec3::new(20.0, 0.0, 0.0)), ..link };
    assert!(build(&[pin, away]).balls.is_empty());
}
