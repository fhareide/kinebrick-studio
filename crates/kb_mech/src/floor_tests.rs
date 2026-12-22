//! Vehicles on a floor (plan `sim-engine.md`, SE9).

use crate::dynamics::{BodyMass, GRAVITY, SpringPhysics};
use crate::tests::{body, cyl, frame, mech_with, part};
use crate::{BodyId, Mechanism};
use glam::{DMat3, DVec3};
use kb_connect::{Overrides, PartInst};
use kb_partdata::{Gender, SecKind};

/// A roller on an axle along Z in the frame's hole at `x`: 20 LDU in radius, 30 wide.
fn roller(x: f64) -> PartInst {
    let mut p = part(vec![cyl(DVec3::new(x, 0.0, -30.0), Gender::Male, SecKind::Axle, 40.0)], vec![]);
    p.bounds = Some((DVec3::new(x - 20.0, -20.0, -15.0), DVec3::new(x + 20.0, 20.0, 15.0)));
    p
}

/// A cart: a frame of 200 g with its weight above the axles, on two rollers of 20 g, 80 LDU
/// apart, on a floor (at y = 20: +Y is down). Returns it with its two rollers' bodies.
fn cart() -> (Mechanism, BodyId, BodyId) {
    let parts = [frame(&[(-40.0, 0.0), (40.0, 0.0)]), roller(-40.0), roller(40.0)];
    let (_, mut m) = mech_with(&parts, &Overrides { floor: true, ..Default::default() });
    let (a, b) = (body(&m, 1), body(&m, 2));
    let mut masses = vec![BodyMass::default(); m.bodies.len()];
    masses[m.ground as usize] = BodyMass { mass_kg: 0.2, com: DVec3::new(0.0, -10.0, 0.0), inertia: DMat3::IDENTITY * 1e-4 };
    for (w, x) in [(a, -40.0), (b, 40.0)] {
        masses[w as usize] = BodyMass { mass_kg: 0.02, com: DVec3::new(x, 0.0, 0.0), inertia: DMat3::IDENTITY * 4e-6 };
    }
    m.spring_physics = Some(SpringPhysics { masses, stiffness: 0.0, damping: 0.0, gravity: GRAVITY, coulomb: Vec::new() });
    m.rebuild_islands();
    (m, a, b)
}

/// Where the frame's centre is now.
fn at(m: &Mechanism) -> DVec3 {
    m.poses[m.ground as usize].transform_point3(m.bodies[m.ground as usize].center)
}

#[test]
fn a_model_on_a_floor_has_a_free_frame_held_up_by_its_wheels() {
    let (mut m, a, b) = cart();
    let f = m.floor.clone().expect("it stands on the floor");
    assert_eq!((f.y, f.root.len(), f.wheels.len()), (20.0, 6, 2));
    assert!(m.floor_skids.is_empty());
    assert!(m.weighs(m.ground) && m.weighs(a) && m.weighs(b), "the frame and what it carries have weight");
    let start = at(&m);
    for _ in 0..480 {
        m.step(1.0 / 240.0);
    }
    assert!(at(&m).distance(start) < 0.05, "it stands where it is built: {} from {start}", at(&m));
    assert!(m.qd.iter().all(|v| v.abs() < 1e-3), "at rest: {:?}", m.qd);
}

#[test]
fn a_model_let_go_above_the_floor_lands_on_its_wheels() {
    let (mut m, ..) = cart();
    let up = m.floor.as_ref().unwrap().root[1];
    m.q[up] = -30.0;
    m.update_poses();
    let start = at(&m);
    let mut fell = 0.0_f64;
    for _ in 0..480 {
        m.step(1.0 / 240.0);
        fell = fell.max(at(&m).y - start.y);
    }
    // 30 LDU up: it falls that far, no further, and stays.
    assert!((at(&m).y - start.y - 30.0).abs() < 0.1, "landed: fell {}", at(&m).y - start.y);
    assert!(fell < 30.5, "never under the floor: {fell}");
    assert!((at(&m) - start).x.abs() < 0.5 && (at(&m) - start).z.abs() < 0.5, "straight down: {}", at(&m) - start);
    assert!(m.qd.iter().all(|v| v.abs() < 1e-2), "at rest: {:?}", m.qd);
}

#[test]
fn a_driven_wheel_rolls_the_model_along_and_the_other_wheel_rolls_with_it() {
    let (mut m, a, b) = cart();
    m.set_driver(a, 5.0);
    let start = at(&m);
    for _ in 0..480 {
        m.step(1.0 / 240.0);
    }
    // 5 rad/s on a 20 LDU wheel for 2 s: 200 LDU, less what it slipped getting going. A wheel
    // turning by +Z with the floor under it (+Y) pushes the model to +X.
    let moved = at(&m) - start;
    assert!((moved.x - 200.0).abs() < 5.0, "rolled {moved}");
    assert!(moved.y.abs() < 0.1 && moved.z.abs() < 1.0, "straight, on the floor: {moved}");
    let (qa, qb) = (m.q[m.bodies[a as usize].coord.unwrap()], m.q[m.bodies[b as usize].coord.unwrap()]);
    assert!((qa - 10.0).abs() < 1e-6, "the driven wheel keeps its speed: {qa}");
    assert!((qb - moved.x / 20.0).abs() < 0.1, "the free wheel rolls without slipping: {qb} for {}", moved.x);
}

#[test]
fn on_a_slope_it_rolls_down_along_its_wheels_and_grips_across_them() {
    // The floor tilted 10° (gravity leaning instead). Along the wheels' rolling (X) the model
    // rolls off: ½·g·sin 10°·t² = 2129 LDU in a second for a sliding block; the rollers' spin
    // takes its share (each I/r² = 4e-6 / 0.008² = 62.5 g on the model's 240 g: 0.66 of that,
    // 1400 LDU), and their joints drag a little.
    let lean = |m: &mut Mechanism, dir: DVec3| {
        let (s, c) = 10f64.to_radians().sin_cos();
        m.spring_physics.as_mut().unwrap().gravity = (DVec3::Y * c + dir * s) * 9.81;
    };
    let (mut along, ..) = cart();
    lean(&mut along, DVec3::X);
    let (mut across, ..) = cart();
    lean(&mut across, DVec3::Z);
    let (a0, c0) = (at(&along), at(&across));
    for _ in 0..240 {
        along.step(1.0 / 240.0);
        across.step(1.0 / 240.0);
    }
    let rolled = at(&along) - a0;
    assert!(rolled.x > 1300.0 && rolled.x < 1405.0, "rolled down: {rolled}");
    // Across them (along the axles) the tyres hold: tan 10° is well under their grip.
    let slid = at(&across) - c0;
    assert!(slid.length() < 0.5, "held: {slid}");
}

#[test]
fn a_sprung_axle_carries_its_share_of_the_model() {
    // The cart with its front roller on an arm: the arm turns on a pin in the frame's middle
    // hole and carries the roller 40 LDU out, and a spring from the frame, 40 LDU above, holds it
    // down half way along. The floor pushes the front roller with
    // M·g·(x_com + 40)/80 = 0.245·9.81·40.41/80 = 1.214 N; about the pivot that is 48.56 N·LDU,
    // less the arm's and roller's own weight (0.98 + 7.85): the spring holds 39.73 N·LDU at
    // 20 LDU, 1.987 N. At 5000 N/m it is 0.397 mm shorter than at rest, 0.99 LDU.
    // (The floor's push must meet the spring as the weight solve does, implicitly: pushed back
    // through the masses alone, the spring came to rest holding far more than that.)
    let mut arm = vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Round, 20.0)];
    arm.push(cyl(DVec3::new(40.0, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0));
    let parts = [frame(&[(-40.0, 0.0), (0.0, 0.0)]), roller(-40.0), roller(40.0), part(arm, vec![])];
    let (_, mut m) = mech_with(&parts, &Overrides { floor: true, ..Default::default() });
    let (a, b, arm) = (body(&m, 1), body(&m, 2), body(&m, 3));
    assert_eq!(m.bodies[b as usize].parent, Some(arm), "the front roller turns in the arm");
    let mut masses = vec![BodyMass::default(); m.bodies.len()];
    masses[m.ground as usize] = BodyMass { mass_kg: 0.2, com: DVec3::new(0.0, -10.0, 0.0), inertia: DMat3::IDENTITY * 1e-4 };
    for (w, x) in [(a, -40.0), (b, 40.0)] {
        masses[w as usize] = BodyMass { mass_kg: 0.02, com: DVec3::new(x, 0.0, 0.0), inertia: DMat3::IDENTITY * 4e-6 };
    }
    masses[arm as usize] = BodyMass { mass_kg: 0.005, com: DVec3::new(20.0, 0.0, 0.0), inertia: DMat3::IDENTITY * 1e-7 };
    m.spring_physics = Some(SpringPhysics { masses, stiffness: 5000.0, damping: 5.0, gravity: GRAVITY, coulomb: Vec::new() });
    let ground = m.ground;
    m.springs.push(crate::Spring {
        a: ground,
        b: arm,
        pa: DVec3::new(20.0, -40.0, 0.0),
        pb: DVec3::new(20.0, 0.0, 0.0),
        rest: 40.0,
        min: 0.0,
        ..Default::default()
    });
    m.rebuild_islands();
    assert_eq!(m.floor.as_ref().map(|f| f.wheels.len()), Some(2));
    for _ in 0..1200 {
        m.step(1.0 / 240.0);
    }
    let shorter = 40.0 - m.spring_length(0);
    assert!((shorter - 0.99).abs() < 0.04, "the spring gives by its share of the weight: {shorter:.3} LDU");
    // (Settling set it rolling, and nothing stops a roller on a floor: only the spring is still.)
    assert!(m.spring_speed(0).abs() < 1e-3, "settled: {} LDU/s", m.spring_speed(0));
}

#[test]
fn a_model_with_a_skid_on_the_floor_stays_on_its_stand() {
    let mut parts = [frame(&[(-40.0, 0.0), (40.0, 0.0)]), roller(-40.0), roller(40.0)];
    // The frame reaches down to the floor.
    parts[0].bounds = Some((DVec3::new(-50.0, -5.0, -30.0), DVec3::new(50.0, 20.0, -10.0)));
    let (_, m) = mech_with(&parts, &Overrides { floor: true, ..Default::default() });
    assert!(m.floor.is_none(), "left on its stand");
    assert_eq!(m.floor_skids, vec![0]);
    assert!(m.bodies[m.ground as usize].parent.is_none(), "the frame is fixed");
}

#[test]
fn without_a_floor_line_nothing_changes() {
    let parts = [frame(&[(-40.0, 0.0), (40.0, 0.0)]), roller(-40.0), roller(40.0)];
    let (_, m) = mech_with(&parts, &Overrides::default());
    assert!(m.floor.is_none() && m.floor_skids.is_empty());
    assert_eq!(m.bodies.len(), 3);
}

// Track cams.

/// [`cart`] on a straight path along X (−1000 to 1000) with an arm on a pin in the frame's
/// middle hole, `kg` heavy 20 LDU out, and a track cam that
/// tips it as the cart passes a ramp: up by 0.3 rad from 100 to 200 LDU along the path from the
/// cart's start, down again by 300, the frame's middle followed. Returns the cart, its driven
/// roller and the arm's coordinate.
fn cart_past_a_ramp(kg: f64) -> (Mechanism, BodyId, usize) {
    let arm = part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Round, 20.0)], vec![]);
    let parts = [frame(&[(-40.0, 0.0), (40.0, 0.0), (0.0, 0.0)]), roller(-40.0), roller(40.0), arm];
    let ov = Overrides { floor: true, path: vec![[-1000.0, 0.0], [1000.0, 0.0]], ..Default::default() };
    let (_, mut m) = mech_with(&parts, &ov);
    let (a, b, arm) = (body(&m, 1), body(&m, 2), body(&m, 3));
    assert_eq!(m.bodies[arm as usize].parent, Some(m.ground), "the arm turns on the frame");
    let mut masses = vec![BodyMass::default(); m.bodies.len()];
    masses[m.ground as usize] = BodyMass { mass_kg: 0.2, com: DVec3::new(0.0, -10.0, 0.0), inertia: DMat3::IDENTITY * 1e-4 };
    for (w, x) in [(a, -40.0), (b, 40.0)] {
        masses[w as usize] = BodyMass { mass_kg: 0.02, com: DVec3::new(x, 0.0, 0.0), inertia: DMat3::IDENTITY * 4e-6 };
    }
    masses[arm as usize] = BodyMass { mass_kg: kg, com: DVec3::new(20.0, 0.0, 0.0), inertia: DMat3::IDENTITY * kg * 1e-5 };
    m.spring_physics = Some(SpringPhysics { masses, stiffness: 0.0, damping: 0.0, gravity: GRAVITY, coulomb: Vec::new() });
    m.weight = vec![Some(true); m.bodies.len()];
    m.rebuild_islands();
    let floor = m.floor.clone().expect("on the floor");
    let path = floor.path.expect("on the path");
    let line = path.lines[0].clone();
    let ka = m.bodies[arm as usize].coord.unwrap();
    // Its weight pulls it down the way `fall`; the ramp pushes it the other way.
    let fall = {
        let mut free = m.clone();
        for _ in 0..10 {
            free.step(1.0 / 240.0);
        }
        free.q[ka].signum()
    };
    let length = line.length();
    let start = line.nearest(m.bodies[m.ground as usize].center).unwrap().along;
    assert!((start - 1000.0).abs() < 1e-6, "{start}");
    let n = 1000;
    let profile: Vec<f64> = (0..n)
        .map(|i| {
            let d = length * i as f64 / n as f64 - start;
            -fall
                * 0.3
                * if (100.0..200.0).contains(&d) {
                    (d - 100.0) / 100.0
                } else if (200.0..300.0).contains(&d) {
                    (300.0 - d) / 100.0
                } else {
                    0.0
                }
        })
        .collect();
    let travel = crate::cam::Travel { body: m.ground, point: m.bodies[m.ground as usize].center, line, length };
    m.set_cams(vec![crate::cam::Cam {
        cam: floor.world,
        follower: arm,
        profile,
        side: -fall,
        parts: (0, 3),
        step: 0.0,
        far: false,
        travel: Some(travel),
        chain: None,
    }]);
    assert_eq!(m.island_of[ka], m.island_of[floor.root[0]], "the cam joins the arm to the cart's travel");
    m.set_driver(a, 5.0);
    (m, a, ka)
}

#[test]
fn a_track_cam_tips_the_arm_as_the_cart_passes_and_its_weight_brings_it_back() {
    let (mut m, _, ka) = cart_past_a_ramp(0.01);
    let start = at(&m);
    let side = m.cams[0].side;
    let mut top: f64 = 0.0;
    for _ in 0..(4.0 * 240.0) as usize {
        m.step(1.0 / 240.0);
        let (along, ..) = m.travel_now(0).unwrap();
        let surface = m.cams[0].at(along).unwrap().0;
        assert!(side * (m.q[ka] - surface) >= -2e-3, "never into the ramp at {along:.1}: {} vs {surface}", m.q[ka]);
        top = top.max(side * m.q[ka]);
    }
    // 5 rad/s on 20 LDU rollers for 4 s: about 400 LDU, past the ramp's end at 300.
    let moved = at(&m).x - start.x;
    assert!(moved > 350.0, "drove past the ramp: {moved:.0} LDU");
    assert!((top - 0.3).abs() < 0.01, "tipped to the top of the ramp: {top:.3}");
    assert!(m.q[ka].abs() < 0.01, "and back down past it: {:.3}", m.q[ka]);
}

/// A follower of a fraction of a gram (a 2L beam's 0.4 g) moves next to nothing beside the cart:
/// still, its weight swings it, so it is no pin held with the cart, and it comes back after the
/// ramp as a heavy one does.
#[test]
fn a_light_follower_swings_back_after_the_ramp_too() {
    let (mut m, _, ka) = cart_past_a_ramp(0.0004);
    let mut top: f64 = 0.0;
    for _ in 0..(4.0 * 240.0) as usize {
        m.step(1.0 / 240.0);
        top = top.max(m.cams[0].side * m.q[ka]);
    }
    assert!((top - 0.3).abs() < 0.01, "tipped to the top of the ramp: {top:.3}");
    assert!(m.q[ka].abs() < 0.01, "and back down past it: {:.3}", m.q[ka]);
}

// Contacts between a vehicle's own parts.

/// A cart driven along with an arm on a pin in its middle hole that falls onto a block on its
/// own frame and rests there: the contact is between two of the cart's parts, so the cart rolls
/// on through it, every step, as when the arm presses there step after step.
#[test]
fn a_contact_between_a_carts_own_parts_does_not_hold_the_cart_back() {
    let arm = part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Round, 20.0)], vec![]);
    let parts = [frame(&[(-40.0, 0.0), (40.0, 0.0), (0.0, 0.0)]), roller(-40.0), roller(40.0), arm];
    let (_, mut m) = mech_with(&parts, &Overrides { floor: true, ..Default::default() });
    let (a, b, arm) = (body(&m, 1), body(&m, 2), body(&m, 3));
    let mut masses = vec![BodyMass::default(); m.bodies.len()];
    masses[m.ground as usize] = BodyMass { mass_kg: 0.2, com: DVec3::new(0.0, -10.0, 0.0), inertia: DMat3::IDENTITY * 1e-4 };
    for (w, x) in [(a, -40.0), (b, 40.0)] {
        masses[w as usize] = BodyMass { mass_kg: 0.02, com: DVec3::new(x, 0.0, 0.0), inertia: DMat3::IDENTITY * 4e-6 };
    }
    masses[arm as usize] = BodyMass { mass_kg: 0.01, com: DVec3::new(15.0, 0.0, 0.0), inertia: DMat3::IDENTITY * 1e-7 };
    m.spring_physics = Some(SpringPhysics { masses, stiffness: 0.0, damping: 0.0, gravity: GRAVITY, coulomb: Vec::new() });
    m.weight = vec![Some(true); m.bodies.len()];
    m.rebuild_islands();
    let ka = m.bodies[arm as usize].coord.unwrap();
    // The arm, a bar 30 out along +X, falls (+Y is down) onto a block on the frame 6 below it.
    let ground = m.ground;
    m.set_collider(Some(crate::gravity_tests::live_boxes(
        &m,
        &[(arm, [0.0, -2.0, -4.0], [30.0, 2.0, 4.0]), (ground, [20.0, 8.0, -4.0], [28.0, 12.0, 4.0])],
    )));
    assert_eq!(m.pair_coords(arm, ground), vec![ka], "only the arm's pin moves the two against each other");
    m.set_driver(a, 5.0);
    let mut last = at(&m).x;
    let mut steps = Vec::new();
    for _ in 0..480 {
        m.step(1.0 / 240.0);
        let x = at(&m).x;
        steps.push(x - last);
        last = x;
    }
    let angle = m.q[ka].abs();
    assert!(angle > 0.1 && angle < 0.35, "the arm came down onto the block and rests there: {angle:.3}");
    assert!(!m.stops.is_empty(), "held there by its contact");
    let mean = steps[240..].iter().sum::<f64>() / 240.0;
    assert!(mean > 0.3, "the cart rolls on: {mean:.3} LDU a step");
    // Not a step where the cart stood while it rolled before and after (the arm landing, or
    // pressing on the block, took the whole cart's step back).
    let stood: Vec<usize> = (1..steps.len() - 1).filter(|&i| steps[i] < 0.2 * steps[i - 1].min(steps[i + 1])).collect();
    assert!(stood.is_empty(), "the cart stood still at steps {stood:?}");
}
/// A cart whose parts are all left out of the contacts (`NOCONTACTS`, every part of it picked):
/// they pass through everything else, but its arm still comes down onto the block on its own
/// frame and rests there, as a bucket on its cart. (It used to fall through the cart.)
#[test]
fn parts_left_out_of_contacts_still_rest_on_their_own_cart() {
    let arm = part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Round, 20.0)], vec![]);
    let parts = [frame(&[(-40.0, 0.0), (40.0, 0.0), (0.0, 0.0)]), roller(-40.0), roller(40.0), arm];
    let (_, mut m) = mech_with(&parts, &Overrides { floor: true, ..Default::default() });
    let (a, arm) = (body(&m, 1), body(&m, 3));
    let mut masses = vec![BodyMass::default(); m.bodies.len()];
    masses[m.ground as usize] = BodyMass { mass_kg: 0.2, com: DVec3::new(0.0, -10.0, 0.0), inertia: DMat3::IDENTITY * 1e-4 };
    masses[arm as usize] = BodyMass { mass_kg: 0.01, com: DVec3::new(15.0, 0.0, 0.0), inertia: DMat3::IDENTITY * 1e-7 };
    m.spring_physics = Some(SpringPhysics { masses, stiffness: 0.0, damping: 0.0, gravity: GRAVITY, coulomb: Vec::new() });
    m.weight = vec![Some(true); m.bodies.len()];
    m.rebuild_islands();
    let ka = m.bodies[arm as usize].coord.unwrap();
    let ground = m.ground;
    assert!(m.own_vehicle(arm, ground), "the arm hangs from the cart's frame");
    // The arm, a bar 30 out along +X, falls (+Y is down) onto a block on the frame 6 below it.
    let mut collider =
        crate::gravity_tests::live_boxes(&m, &[(arm, [0.0, -2.0, -4.0], [30.0, 2.0, 4.0]), (ground, [20.0, 8.0, -4.0], [28.0, 12.0, 4.0])]);
    collider.own_only = collider.item_part.to_vec();
    collider.own_only.sort_unstable();
    m.set_collider(Some(collider));
    m.set_driver(a, 5.0);
    let start = at(&m).x;
    for _ in 0..480 {
        m.step(1.0 / 240.0);
    }
    let angle = m.q[ka].abs();
    assert!(angle > 0.1 && angle < 0.35, "the arm rests on its own cart's block, not through it: {angle:.3}");
    assert!(at(&m).x - start > 50.0, "the cart rolls on: {:.1} LDU", at(&m).x - start);
}
/// [`cart_past_a_ramp`]'s arm, which the cam ties to the cart's travel, its ramp out of reach so
/// it falls onto a block on the frame and rests there, the two then wedged where their shapes
/// meet (a held pair whose step was cut right back): only the arm is held, and the cart rolls on.
#[test]
fn a_wedged_pair_on_a_cart_holds_only_its_own_parts() {
    let (mut m, _, ka) = cart_past_a_ramp(0.01);
    let (arm, ground) = (m.coord_body[ka], m.ground);
    // The cam's surface a radian below the arm, all the way round.
    let mut cam = m.cams[0].clone();
    cam.profile = vec![-cam.side; cam.profile.len()];
    m.set_cams(vec![cam]);
    // The arm, a bar 30 out along +X, falls (+Y is down) onto a block on the frame 6 below it.
    m.set_collider(Some(crate::gravity_tests::live_boxes(
        &m,
        &[(arm, [0.0, -2.0, -4.0], [30.0, 2.0, 4.0]), (ground, [20.0, 8.0, -4.0], [28.0, 12.0, 4.0])],
    )));
    assert_eq!(m.island_of[ka], m.island_of[m.floor.as_ref().unwrap().root[0]], "the cam ties the arm to the travel");
    for _ in 0..120 {
        m.step(1.0 / 240.0);
    }
    let pair =
        m.stops.iter().find(|s| (s.a, s.b) == (arm, ground) || (s.a, s.b) == (ground, arm)).expect("the arm rests on the block").items();
    m.wedged.push(pair);
    let (start, held) = (at(&m).x, m.q[ka]);
    for _ in 0..48 {
        m.step(1.0 / 240.0);
    }
    let rolled = at(&m).x - start;
    // 5 rad/s on 20 LDU rollers: about 0.4 LDU a step.
    assert!(rolled > 10.0, "the cart rolls on past the wedged pair: {rolled:.2} LDU");
    assert!((m.q[ka] - held).abs() < 0.02, "the arm stays put: {:.3} from {held:.3}", m.q[ka]);
}
