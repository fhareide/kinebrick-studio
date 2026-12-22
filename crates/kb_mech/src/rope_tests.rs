//! Strings (plan `mechanism-coverage.md`, phase 6): held to their length exactly, wound by drums,
//! rolling their pulleys, and loads hanging on them swinging about the last pulley.

use crate::dynamics::{BodyMass, GRAVITY, SpringPhysics};
use crate::rope::Rope;
use crate::tests::{cyl, frame, part};
use crate::{BodyId, Driver, Mechanism};
use glam::{DMat3, DVec3};
use kb_connect::Line3;
use kb_partdata::{Gender, SecKind};

/// A frame with a pulley shaft at the origin and a drum shaft at (200, 0), each turning about Z,
/// and a 20 g load joined to nothing, hung 100 below the pulley (+Y is down) on a string from the
/// drum (radius 8, turning it positively winds the string in) over the pulley (groove 6.75). The
/// string is `extra` longer than its path. Returns it, the load, the drum's and the pulley's
/// bodies.
fn winch(extra: f64) -> (Mechanism, BodyId, BodyId, BodyId) {
    let shaft = |x: f64| part(vec![cyl(DVec3::new(x, 0.0, -30.0), Gender::Male, SecKind::Axle, 40.0)], vec![]);
    let parts = [frame(&[(0.0, 0.0), (200.0, 0.0)]), shaft(0.0), shaft(200.0), part(vec![], vec![])];
    let g = kb_connect::build(&parts);
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    let at = |p: u32| m.bodies.iter().position(|b| b.parts.contains(&p)).unwrap() as BodyId;
    let (pulley, drum, load) = (at(1), at(2), at(3));
    let tie = DVec3::new(0.0, 100.0, 0.0);
    m.hang(load, m.ground, Line3 { point: DVec3::ZERO, dir: DVec3::Z }, DVec3::Y, 100.0, 15.0).unwrap();
    let mut masses = vec![BodyMass::default(); m.bodies.len()];
    masses[load as usize] = BodyMass { mass_kg: 0.02, com: tie, inertia: DMat3::IDENTITY * 1e-9 };
    m.spring_physics = Some(SpringPhysics { masses, stiffness: 0.0, damping: 0.0, gravity: GRAVITY, coulomb: Vec::new() });
    // Weight from the start (not only once something moves it): the physics under test.
    m.weight = vec![Some(true); m.bodies.len()];
    let (kd, kp) = (m.bodies[drum as usize].coord.unwrap(), m.bodies[pulley as usize].coord.unwrap());
    let axis = m.bodies[drum as usize].axis.unwrap().dir;
    let paxis = m.bodies[pulley as usize].axis.unwrap().dir;
    m.add_rope(Rope {
        points: vec![(drum, DVec3::new(200.0, 0.0, 0.0)), (pulley, DVec3::ZERO), (load, tie)],
        length: 300.0 + extra,
        drums: vec![(0, kd, 8.0 * axis.z.signum())],
        rolls: vec![(1, kp, 6.75, paxis)],
        ..Default::default()
    });
    (m, load, drum, pulley)
}

/// How far below the pulley the load's tie is, and how far it is to the side.
fn tie_at(m: &Mechanism, load: BodyId) -> DVec3 {
    m.poses[load as usize].transform_point3(DVec3::new(0.0, 100.0, 0.0))
}

#[test]
fn a_held_drum_holds_the_load_hanging_where_it_is() {
    let (mut m, load, drum, _) = winch(0.0);
    m.drivers.push(Driver { body: drum, speed: 0.0, reference: None });
    m.rebuild_islands();
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    assert!(tie_at(&m, load).distance(DVec3::new(0.0, 100.0, 0.0)) < 0.01, "{:?}", tie_at(&m, load));
}

#[test]
fn winding_the_drum_lifts_the_load_and_rolls_the_pulley() {
    // At 1 rad/s the drum winds 8 LDU/s in: in a second the load rises 8 and the pulley turns
    // 8 / 6.75 rad.
    let (mut m, load, drum, pulley) = winch(0.0);
    let sign = m.bodies[drum as usize].axis.unwrap().dir.z.signum();
    m.drivers.push(Driver { body: drum, speed: sign, reference: None });
    m.rebuild_islands();
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    let y = tie_at(&m, load).y;
    assert!((y - 92.0).abs() < 0.1, "lifted 8: {y}");
    let turned = m.q[m.bodies[pulley as usize].coord.unwrap()].abs();
    assert!((turned - 8.0 / 6.75).abs() < 0.02, "the pulley rolled: {turned}");
    assert!(m.rope_value(0).abs() < 0.01, "taut: {}", m.rope_value(0));
}

#[test]
fn a_load_let_go_to_the_side_swings_as_a_pendulum_on_its_string() {
    // 100 LDU (4 cm) long: a period of 2π√(L/g) = 0.401 s, so it first passes under the pulley
    // after about 0.1 s.
    let (mut m, load, drum, _) = winch(0.0);
    m.drivers.push(Driver { body: drum, speed: 0.0, reference: None });
    let k = m.bodies[load as usize].coord.unwrap();
    m.q[k] = 0.3;
    m.update_poses();
    m.rebuild_islands();
    let mut under = None;
    for i in 1..=120 {
        m.step(1.0 / 240.0);
        if under.is_none() && m.q[k].abs() < 0.02 {
            under = Some(f64::from(i) / 240.0);
        }
        assert!(m.rope_value(0) < 0.05, "never stretched: {}", m.rope_value(0));
    }
    let under = under.expect("it swung back under the pulley");
    assert!((under - 0.1).abs() < 0.02, "a quarter swing in {under:.3} s");
}

#[test]
fn a_slack_string_lets_its_load_fall_until_it_is_taut() {
    let (mut m, load, drum, _) = winch(10.0);
    m.drivers.push(Driver { body: drum, speed: 0.0, reference: None });
    m.rebuild_islands();
    m.step(1.0 / 240.0);
    assert!(m.rope_slack(0) > 9.0, "slack at first");
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    let y = tie_at(&m, load).y;
    assert!((y - 110.0).abs() < 0.2, "fell its slack and was caught: {y}");
}

#[test]
fn a_pulley_block_on_two_strands_rises_at_half_the_winding_speed() {
    // The string is tied to the frame at (−40, 0), runs down round a block 100 below at x = −20
    // and up over the pulley to the drum. Each strand leans 11.3° (cos 0.981): winding 8 LDU/s
    // lifts the block 8 / (2 · 0.981) = 4.08 LDU/s.
    let shaft = |x: f64| part(vec![cyl(DVec3::new(x, 0.0, -30.0), Gender::Male, SecKind::Axle, 40.0)], vec![]);
    let parts = [frame(&[(0.0, 0.0), (200.0, 0.0)]), shaft(0.0), shaft(200.0), part(vec![], vec![])];
    let g = kb_connect::build(&parts);
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    let at = |p: u32| m.bodies.iter().position(|b| b.parts.contains(&p)).unwrap() as BodyId;
    let (pulley, drum, block) = (at(1), at(2), at(3));
    let centre = DVec3::new(-20.0, 100.0, 0.0);
    m.hang_sliding(block, m.ground, DVec3::Y).unwrap();
    let mut masses = vec![BodyMass::default(); m.bodies.len()];
    masses[block as usize] = BodyMass { mass_kg: 0.02, com: centre, inertia: DMat3::IDENTITY * 1e-9 };
    m.spring_physics = Some(SpringPhysics { masses, stiffness: 0.0, damping: 0.0, gravity: GRAVITY, coulomb: Vec::new() });
    // Weight from the start (not only once something moves it): the physics under test.
    m.weight = vec![Some(true); m.bodies.len()];
    let kd = m.bodies[drum as usize].coord.unwrap();
    let sign = m.bodies[drum as usize].axis.unwrap().dir.z.signum();
    let strand = centre.distance(DVec3::new(-40.0, 0.0, 0.0));
    m.add_rope(Rope {
        points: vec![(m.ground, DVec3::new(-40.0, 0.0, 0.0)), (block, centre), (pulley, DVec3::ZERO), (drum, DVec3::new(200.0, 0.0, 0.0))],
        length: 2.0 * strand + 200.0,
        drums: vec![(3, kd, 8.0 * sign)],
        ..Default::default()
    });
    m.drivers.push(Driver { body: drum, speed: sign, reference: None });
    m.rebuild_islands();
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    let rise = 100.0 - m.poses[block as usize].transform_point3(centre).y;
    assert!((rise - 4.08).abs() < 0.1, "rose {rise:.2}");
}

#[test]
fn a_drum_pulls_a_sprung_lever_over_and_lets_it_back_with_the_string_taut() {
    // A lever on a pin at the origin (10 g at 50 out), pulled towards +X at its top (0, −100) by
    // a 50 N/m spring from (100, −100) resting at 20; a string from its top to a drum of radius
    // 8 at (−200, −100) holds it upright. Winding pulls it over towards the drum, paying out
    // lets the spring pull it back, the string taut all the while.
    let shaft = |x: f64, y: f64| part(vec![cyl(DVec3::new(x, y, -30.0), Gender::Male, SecKind::Axle, 40.0)], vec![]);
    let lever = part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Round, 20.0)], vec![]);
    let parts = [frame(&[(0.0, 0.0), (-200.0, -100.0)]), lever, shaft(-200.0, -100.0)];
    let g = kb_connect::build(&parts);
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    let at = |p: u32| m.bodies.iter().position(|b| b.parts.contains(&p)).unwrap() as BodyId;
    let (lev, drum) = (at(1), at(2));
    let top = DVec3::new(0.0, -100.0, 0.0);
    m.springs.push(crate::Spring {
        a: m.ground,
        b: lev,
        pa: DVec3::new(100.0, -100.0, 0.0),
        pb: top,
        rest: 20.0,
        rate: Some((50.0, 0.05)),
        slack: true,
        ..Default::default()
    });
    let mut masses = vec![BodyMass::default(); m.bodies.len()];
    masses[lev as usize] = BodyMass { mass_kg: 0.01, com: DVec3::new(0.0, -50.0, 0.0), inertia: DMat3::IDENTITY * 1e-7 };
    m.spring_physics = Some(SpringPhysics { masses, stiffness: 0.0, damping: 0.0, gravity: DVec3::ZERO, coulomb: Vec::new() });
    let kd = m.bodies[drum as usize].coord.unwrap();
    let sign = m.bodies[drum as usize].axis.unwrap().dir.z.signum();
    m.add_rope(Rope {
        points: vec![(lev, top), (drum, DVec3::new(-200.0, -100.0, 0.0))],
        length: 200.0,
        drums: vec![(1, kd, 8.0 * sign)],
        ..Default::default()
    });
    m.drivers.push(Driver { body: drum, speed: sign, reference: None });
    m.rebuild_islands();
    let kl = m.bodies[lev as usize].coord.unwrap();
    for _ in 0..240 {
        m.step(1.0 / 240.0);
        assert!(m.rope_value(0).abs() < 0.05, "taut while winding: {}", m.rope_value(0));
    }
    // 8 LDU wound in: the top moved about 8 towards the drum, a turn of about 0.08 rad.
    let over = m.q[kl];
    assert!((over.abs() - 0.08).abs() < 0.01, "pulled over: {over}");
    m.drivers[0].speed = -sign;
    for _ in 0..240 {
        m.step(1.0 / 240.0);
        assert!(m.rope_value(0).abs() < 0.05, "taut while paying out: {}", m.rope_value(0));
    }
    assert!(m.q[kl].abs() < 0.01, "back upright: {}", m.q[kl]);
}

#[test]
fn a_bush_a_band_holds_in_its_hole_stays_still_when_a_string_stops_its_lever() {
    // The sprung lever, with the spring hooked round an axle turning in a hole of the lever (its
    // friction holding it): the string stopping the lever must not leave the axle spinning.
    let shaft = |x: f64, y: f64| part(vec![cyl(DVec3::new(x, y, -30.0), Gender::Male, SecKind::Axle, 40.0)], vec![]);
    let lever = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Round, 20.0),
            cyl(DVec3::new(0.0, -60.0, -30.0), Gender::Female, SecKind::Round, 20.0),
        ],
        vec![],
    );
    let parts = [frame(&[(0.0, 0.0), (-200.0, -100.0)]), lever, shaft(-200.0, -100.0), shaft(0.0, -60.0)];
    let g = kb_connect::build(&parts);
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    let at = |p: u32| m.bodies.iter().position(|b| b.parts.contains(&p)).unwrap() as BodyId;
    let (lev, drum, axle) = (at(1), at(2), at(3));
    assert_eq!(m.bodies[axle as usize].parent, Some(lev), "the axle turns in the lever");
    m.springs.push(crate::Spring {
        a: m.ground,
        b: axle,
        pa: DVec3::new(100.0, -60.0, 0.0),
        pb: DVec3::new(0.0, -60.0, 0.0),
        rest: 20.0,
        rate: Some((50.0, 0.05)),
        slack: true,
        ..Default::default()
    });
    let mut masses = vec![BodyMass::default(); m.bodies.len()];
    masses[lev as usize] = BodyMass { mass_kg: 0.01, com: DVec3::new(0.0, -50.0, 0.0), inertia: DMat3::IDENTITY * 1e-7 };
    masses[axle as usize] = BodyMass { mass_kg: 0.001, com: DVec3::new(0.0, -60.0, 0.0), inertia: DMat3::IDENTITY * 1e-10 };
    let ka = m.bodies[axle as usize].coord.unwrap();
    let mut coulomb = vec![0.0; m.q.len()];
    coulomb[ka] = 3.6e-4;
    m.spring_physics = Some(SpringPhysics { masses, stiffness: 0.0, damping: 0.0, gravity: DVec3::ZERO, coulomb });
    let kd = m.bodies[drum as usize].coord.unwrap();
    let sign = m.bodies[drum as usize].axis.unwrap().dir.z.signum();
    let top = DVec3::new(0.0, -100.0, 0.0);
    m.add_rope(Rope {
        points: vec![(lev, top), (drum, DVec3::new(-200.0, -100.0, 0.0))],
        length: 200.0,
        drums: vec![(1, kd, 8.0 * sign)],
        ..Default::default()
    });
    m.drivers.push(Driver { body: drum, speed: sign, reference: None });
    m.rebuild_islands();
    for _ in 0..60 {
        m.step(1.0 / 240.0);
        assert!(m.qd[ka].abs() < 1e-3, "the axle stays still in its hole: {}", m.qd[ka]);
    }
}
