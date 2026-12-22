//! Gravity on parts nothing holds (plan `mechanism-coverage.md`, phase 1): islands with weight
//! move by the island dynamics step, springs or not.

use crate::dynamics::{BodyMass, GRAVITY, SpringPhysics};
use crate::tests::{cyl, frame, part};
use crate::{BodyId, IslandState, Mechanism};
use glam::{DMat3, DVec3};
use kb_partdata::{Gender, SecKind};

/// A frame with a hole at the origin, and an arm on a pin in it (turning about Z). The arm weighs
/// `kg`, its centre of mass `com` from the pin (model axes: +Y is down); its pin's friction holds
/// up to `friction` N·m.
fn pendulum(kg: f64, com: DVec3, friction: f64) -> (Mechanism, BodyId, usize) {
    let arm = part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Round, 20.0)], vec![]);
    let parts = [frame(&[(0.0, 0.0)]), arm];
    let g = kb_connect::build(&parts);
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    let b = m.bodies.iter().position(|b| b.parts.contains(&1)).unwrap() as BodyId;
    let mut masses = vec![BodyMass::default(); m.bodies.len()];
    masses[b as usize] = BodyMass { mass_kg: kg, com, inertia: DMat3::IDENTITY * 1e-9 };
    let k = m.bodies[b as usize].coord.expect("the arm turns");
    let mut coulomb = vec![0.0; m.q.len()];
    coulomb[k] = friction;
    m.spring_physics = Some(SpringPhysics { masses, stiffness: 0.0, damping: 0.0, gravity: GRAVITY, coulomb });
    // Weight from the start (not only once something moves it): the physics under test.
    m.weight = vec![Some(true); m.bodies.len()];
    m.rebuild_islands();
    (m, b, k)
}

#[test]
fn a_pendulum_swings_at_its_period() {
    // 0.1 m (250 LDU) long, let go 10° out: T = 2π·√(L/g) = 0.6344 s.
    let l = 250.0;
    let a0 = 10f64.to_radians();
    let (mut m, _, k) = pendulum(0.05, DVec3::new(l * a0.sin(), l * a0.cos(), 0.0), 0.0);
    let dt = 1.0 / 240.0;
    let mut qs = Vec::new();
    for _ in 0..720 {
        m.step(dt);
        qs.push(m.q[k]);
    }
    // It swings about hanging straight down, a0 from where it was let go (either way round).
    let hang = qs.iter().fold(0.0f64, |a, &q| if q.abs() > a.abs() { q } else { a }) / 2.0;
    assert!((hang.abs() - a0).abs() < 0.01, "swings through to the other side: {hang}");
    let crossings: Vec<f64> = (1..qs.len()).filter(|&i| (qs[i - 1] - hang) * (qs[i] - hang) < 0.0).map(|i| i as f64 * dt).collect();
    assert!(crossings.len() >= 4, "it swings: {crossings:?}");
    let period = crossings[3] - crossings[1];
    assert!((period - 0.6344).abs() < 0.02, "period {period}");
}

#[test]
fn a_friction_pin_holds_a_light_arm_and_lets_a_heavy_one_fall() {
    // 0.005 N·m of friction: 10 g at 0.04 m pulls 0.0039 N·m (held), 20 g 0.0078 N·m (falls).
    let com = DVec3::new(100.0, 0.0, 0.0);
    let (mut light, _, k) = pendulum(0.01, com, 0.005);
    let (mut heavy, _, kh) = pendulum(0.02, com, 0.005);
    for _ in 0..240 {
        light.step(1.0 / 240.0);
        heavy.step(1.0 / 240.0);
    }
    assert!(light.q[k].abs() < 1e-3, "held: {}", light.q[k]);
    assert!(heavy.q[kh].abs() > 0.5, "fell: {}", heavy.q[kh]);
}

#[test]
fn an_arm_let_go_level_falls_and_comes_to_rest_hanging() {
    // Built level, 100 LDU out, on a pin with a plain bushing's friction: it ends hanging straight
    // down (a quarter turn), at rest.
    let (mut m, b, k) = pendulum(0.02, DVec3::new(100.0, 0.0, 0.0), 2e-4);
    for _ in 0..(240 * 20) {
        m.step(1.0 / 240.0);
    }
    let com = m.poses[b as usize].transform_point3(DVec3::new(100.0, 0.0, 0.0));
    // The bushing's friction stops it where gravity's torque falls below it: within
    // asin(2e-4 / (0.02·9.81·0.04)) = 1.5° of straight down.
    assert!(com.x.abs() < 3.0 && com.y > 99.0, "hangs down: {com} (q {})", m.q[k]);
    assert_eq!(m.islands[m.island_of[k]].state, IslandState::Idle, "at rest");
}

#[test]
fn without_gravity_it_stays_where_it_is_built() {
    let (mut m, _, k) = pendulum(0.02, DVec3::new(100.0, 0.0, 0.0), 0.0);
    m.spring_physics.as_mut().unwrap().gravity = DVec3::ZERO;
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    assert_eq!(m.q[k], 0.0);
}

#[test]
fn an_arm_hanging_from_a_turning_crank_swings_while_the_crank_keeps_its_speed() {
    // A crank turning on the frame at 1 rad/s, an arm hanging from a pin 60 out on it.
    let crank = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Axle, 20.0),
            cyl(DVec3::new(60.0, 0.0, 10.0), Gender::Male, SecKind::Round, 20.0),
        ],
        vec![],
    );
    let arm = part(vec![cyl(DVec3::new(60.0, 0.0, 10.0), Gender::Female, SecKind::Round, 20.0)], vec![]);
    let parts = [frame(&[(0.0, 0.0)]), crank, arm];
    let g = kb_connect::build(&parts);
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    let body = |p: u32| m.bodies.iter().position(|b| b.parts.contains(&p)).unwrap() as BodyId;
    let (c, a) = (body(1), body(2));
    let mut masses = vec![BodyMass::default(); m.bodies.len()];
    masses[a as usize] = BodyMass { mass_kg: 0.02, com: DVec3::new(60.0, 100.0, 10.0), inertia: DMat3::IDENTITY * 1e-9 };
    m.spring_physics = Some(SpringPhysics { masses, stiffness: 0.0, damping: 0.0, gravity: GRAVITY, coulomb: Vec::new() });
    // Weight from the start (not only once something moves it): the physics under test.
    m.weight = vec![Some(true); m.bodies.len()];
    m.set_driver(c, 1.0);
    let (kc, ka) = (m.bodies[c as usize].coord.unwrap(), m.bodies[a as usize].coord.unwrap());
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    assert!((m.q[kc] - 1.0).abs() < 1e-6, "the crank keeps its speed: {}", m.q[kc]);
    // The arm hangs: it turns back against the crank, roughly, so it stays down (not rigid with
    // the crank, which would turn it a whole radian).
    let com = m.poses[a as usize].transform_point3(DVec3::new(60.0, 100.0, 10.0));
    let pin = m.poses[a as usize].transform_point3(DVec3::new(60.0, 0.0, 10.0));
    let down = (com - pin).normalize();
    assert!(down.y > 0.9, "still hanging down: {down} (arm {})", m.q[ka]);
}

/// Live contacts: a collision world of boxes, each `(body, lo, hi)`, every pair stopping.
pub(crate) fn live_boxes(m: &Mechanism, items: &[(BodyId, [f32; 3], [f32; 3])]) -> crate::Collider {
    live_shapes(m, items, true)
}

/// [`live_boxes`], the boxes measured by their hulls (`hulls`) or as meshes only (as a gear or a
/// bent beam is).
fn live_shapes(m: &Mechanism, items: &[(BodyId, [f32; 3], [f32; 3])], hulls: bool) -> crate::Collider {
    let world_items: Vec<kb_collide::Item> = items
        .iter()
        .map(|&(b, lo, hi)| {
            let proxy = kb_collide::Proxy::cuboid(lo, hi, kb_collide::INSET);
            kb_collide::Item {
                proxy: std::sync::Arc::new(if hulls { proxy } else { proxy.without_hull() }),
                xform: glam::DAffine3::IDENTITY,
                body: b,
            }
        })
        .collect();
    let item_part: Vec<u32> = items.iter().map(|&(b, ..)| m.bodies[b as usize].parts[0]).collect();
    crate::Collider {
        world: std::sync::Arc::new(kb_collide::World::new(world_items, Vec::new(), &|_, _| None)),
        item_part: std::sync::Arc::new(item_part),
        pairs: Vec::new(),
        all: true,
        skip: Vec::new(),
        own_only: Vec::new(),
        gears: Vec::new(),
    }
}

#[test]
fn an_arm_falls_onto_a_block_bounces_a_little_and_rests_on_it() {
    // The arm (a bar 110 out along +X) let go level falls about Z towards +Y, onto a block on the
    // frame 30 below it from x 60 to 80: it stops about atan(30/80) = 20.6° down.
    let (mut m, b, k) = pendulum(0.02, DVec3::new(55.0, 0.0, 0.0), 2e-4);
    let ground = m.ground;
    m.set_collider(Some(live_boxes(&m, &[(b, [0.0, -4.0, 0.0], [110.0, 4.0, 8.0]), (ground, [60.0, 34.0, 0.0], [80.0, 44.0, 8.0])])));
    let mut qs = Vec::new();
    for _ in 0..480 {
        m.step(1.0 / 240.0);
        qs.push(m.q[k]);
    }
    let first_hit = qs.iter().position(|&q| q.abs() > 0.4).unwrap_or(usize::MAX);
    assert_eq!(first_hit, usize::MAX, "never passes into the block: {:?}", qs.iter().map(|q| q.to_degrees()).fold(0.0f64, f64::max));
    let rest = m.q[k].abs().to_degrees();
    assert!(rest > 17.0 && rest < 22.0, "rests on the block: {rest:.2}°");
    // Bounced: after first reaching the block it came back up a little before settling.
    let top = qs.iter().map(|q| q.abs()).fold(0.0f64, f64::max);
    let reached = qs.iter().position(|q| q.abs() > top - 1e-3).unwrap();
    let back = qs[reached..].iter().map(|q| q.abs()).fold(f64::INFINITY, f64::min);
    assert!(top - back > 1e-3, "bounced back: top {:.3}°, back to {:.3}°", top.to_degrees(), back.to_degrees());
    assert_eq!(m.islands[m.island_of[k]].state, IslandState::Idle, "at rest on it");
}

#[test]
fn an_arm_built_level_on_a_weak_pin_is_reported_as_falling_and_one_held_by_friction_is_not() {
    let com = DVec3::new(100.0, 0.0, 0.0);
    // 20 g at 0.04 m pulls 0.0078 N·m: a 0.005 N·m friction pin can't hold it, 0.01 can.
    let (weak, b, _) = pendulum(0.02, com, 0.005);
    assert_eq!(weak.falls_when_played(), vec![(b, b)]);
    let (strong, ..) = pendulum(0.02, com, 0.01);
    assert!(strong.falls_when_played().is_empty());
    // Hanging straight down there is nothing to fall to.
    let (hanging, ..) = pendulum(0.02, DVec3::new(0.0, 100.0, 0.0), 0.0);
    assert!(hanging.falls_when_played().is_empty());
}

#[test]
fn a_free_swing_on_a_plain_pin_halves_in_about_five_seconds() {
    // The pendulum above, on a pin with no rubbing of its own: its sway halves in about 5 s.
    let l = 250.0;
    let a0 = 10f64.to_radians();
    let (mut m, _, k) = pendulum(0.05, DVec3::new(l * a0.sin(), l * a0.cos(), 0.0), 0.0);
    let mut qs = Vec::new();
    for _ in 0..240 * 6 {
        m.step(1.0 / 240.0);
        qs.push(m.q[k]);
    }
    let sway = |from: usize, to: usize| {
        let w = &qs[from..to];
        w.iter().copied().fold(f64::MIN, f64::max) - w.iter().copied().fold(f64::MAX, f64::min)
    };
    let ratio = sway(240 * 5, 240 * 6) / sway(0, 240);
    assert!(ratio > 0.4 && ratio < 0.62, "a fifth-second swing after 5 s is {ratio:.2} of the first");
}

#[test]
fn a_driven_crank_lifts_an_arm_resting_on_a_block_and_slides_under_it() {
    // An arm on a pin at x 120, reaching left to x 40, rests level on a block on the frame at
    // x 70–80 (out of the crank's reach). A crank 60 long turns on the frame at the origin, starting pointing down (+Y),
    // and sweeps up under the arm's left end: it lifts the arm, slides along under it and goes
    // on round; the arm falls back onto the block. Nothing passes through anything.
    let crank = part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Axle, 20.0)], vec![]);
    let arm = part(vec![cyl(DVec3::new(120.0, 0.0, -30.0), Gender::Male, SecKind::Round, 20.0)], vec![]);
    let parts = [frame(&[(0.0, 0.0), (120.0, 0.0)]), crank, arm];
    let g = kb_connect::build(&parts);
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    let body = |m: &Mechanism, p: u32| m.bodies.iter().position(|b| b.parts.contains(&p)).unwrap() as BodyId;
    let (c, a) = (body(&m, 1), body(&m, 2));
    let mut masses = vec![BodyMass::default(); m.bodies.len()];
    masses[a as usize] = BodyMass { mass_kg: 0.02, com: DVec3::new(80.0, 0.0, 4.0), inertia: DMat3::IDENTITY * 1e-9 };
    m.spring_physics = Some(SpringPhysics { masses, stiffness: 0.0, damping: 0.0, gravity: GRAVITY, coulomb: Vec::new() });
    // Weight from the start (not only once something moves it): the physics under test.
    m.weight = vec![Some(true); m.bodies.len()];
    // The way that swings the crank's tip from below towards +X.
    m.set_driver(c, 0.5);
    let mut probe = m.clone();
    probe.step(1.0 / 240.0);
    if probe.poses[c as usize].transform_point3(DVec3::new(0.0, 60.0, 0.0)).x < 0.0 {
        m.set_driver(c, -0.5);
    }
    let ground = m.ground;
    m.set_collider(Some(live_boxes(
        &m,
        &[
            (c, [-4.0, 0.0, 0.0], [4.0, 60.0, 8.0]),
            (a, [40.0, -4.0, 0.0], [120.0, 4.0, 8.0]),
            (ground, [70.0, 6.0, 0.0], [80.0, 16.0, 8.0]),
        ],
    )));
    let (kc, ka) = (m.bodies[c as usize].coord.unwrap(), m.bodies[a as usize].coord.unwrap());
    let (mut lifted, mut rest) = (0.0f64, 0.0);
    for i in 1..=240 * 6 {
        m.step(1.0 / 240.0);
        if i == 240 {
            rest = m.q[ka];
        }
        lifted = lifted.max((m.q[ka] - rest).abs());
    }
    // (A step that meets the arm is cut back to where they touch: a little time is lost.)
    assert!((m.q[kc].abs() - 3.0).abs() < 0.05, "the crank goes on at its speed: {}", m.q[kc]);
    assert!(lifted.to_degrees() > 5.0, "the crank lifted the arm: {:.1}°", lifted.to_degrees());
    assert!((m.q[ka] - rest).abs().to_degrees() < 0.5, "the arm is back on its block: {:.1}°", (m.q[ka] - rest).to_degrees());
}

#[test]
fn a_part_hanging_from_one_set_always_has_weight_too() {
    // A crank on the frame, an arm hanging from a pin on it; nothing has moved either.
    let crank = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Axle, 20.0),
            cyl(DVec3::new(60.0, 0.0, 10.0), Gender::Male, SecKind::Round, 20.0),
        ],
        vec![],
    );
    let arm = part(vec![cyl(DVec3::new(60.0, 0.0, 10.0), Gender::Female, SecKind::Round, 20.0)], vec![]);
    let parts = [frame(&[(0.0, 0.0)]), crank, arm];
    let g = kb_connect::build(&parts);
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    let body = |p: u32| m.bodies.iter().position(|b| b.parts.contains(&p)).unwrap() as BodyId;
    let (c, a) = (body(1), body(2));
    assert_eq!(m.bodies[a as usize].parent, Some(c), "the arm hangs from the crank");
    m.weight = vec![None; m.bodies.len()];
    assert!(!m.weighs(a), "nothing set, nothing moved: no weight");
    m.weight[c as usize] = Some(true);
    assert!(m.weighs(a), "the crank is set always: what hangs from it weighs too");
    m.weight[a as usize] = Some(false);
    assert!(!m.weighs(a), "its own setting comes first");
    m.weight[a as usize] = None;
    m.weight[c as usize] = Some(false);
    assert!(!m.weighs(a), "never is not passed on: the arm waits to be moved");
}

/// [`pendulum`] built level with no `WEIGHT` set: weight only once something moves it.
fn level_arm() -> (Mechanism, BodyId, usize) {
    let (mut m, b, k) = pendulum(0.02, DVec3::new(100.0, 0.0, 0.0), 0.0);
    m.weight.clear();
    (m, b, k)
}

#[test]
fn an_arm_nothing_moves_stays_where_it_is_built() {
    // Gravity on, but nothing has moved the arm: it has no weight yet, so playing leaves it level.
    let (mut m, _, k) = level_arm();
    assert!(m.falls_when_played().is_empty(), "nothing falls as it starts");
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    assert_eq!(m.q[k], 0.0, "still level");
}

#[test]
fn an_arm_moved_by_hand_gets_its_weight_and_falls_until_reset() {
    // A drag turns it a little: from then on gravity pulls it, and it falls past where it was let
    // go. Reset puts it back level, without weight again.
    let (mut m, _, k) = level_arm();
    m.step(1.0 / 240.0);
    m.q[k] = 0.1;
    m.update_poses();
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    assert!(m.q[k].abs() > 0.5, "it fell once moved: {}", m.q[k]);
    m.reset();
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    assert_eq!(m.q[k], 0.0, "back level after reset, and it stays");
}

#[test]
fn an_arm_set_never_to_weigh_stays_where_it_is_moved() {
    // `WEIGHT never`: moved by hand, it stays where it was let go.
    let (mut m, b, k) = level_arm();
    m.weight = vec![None; m.bodies.len()];
    m.weight[b as usize] = Some(false);
    m.step(1.0 / 240.0);
    m.q[k] = 0.1;
    m.update_poses();
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    assert!((m.q[k] - 0.1).abs() < 1e-9, "stays where it was put: {}", m.q[k]);
}

#[test]
fn parts_about_to_meet_get_their_stop_ahead_and_no_step_is_refused() {
    // The arm of the test above falls onto its block (plan `sim-engine.md`, SE8), both measured
    // by their hulls: the stop comes while they are still apart, with the gap between them, and
    // they meet within the steps it looked ahead. No step is refused or bisected.
    let (mut m, b, k) = pendulum(0.02, DVec3::new(55.0, 0.0, 0.0), 2e-4);
    let ground = m.ground;
    m.set_collider(Some(live_boxes(&m, &[(b, [0.0, -4.0, 0.0], [110.0, 4.0, 8.0]), (ground, [60.0, 34.0, 0.0], [80.0, 44.0, 8.0])])));
    let mut met = None;
    let mut closed = None;
    for i in 0..480 {
        m.step(1.0 / 240.0);
        if let Some(s) = m.stops.iter().find(|s| !s.flank) {
            met.get_or_insert((i, s.gap));
            if m.stops.iter().any(|s| s.gap == 0.0) {
                closed.get_or_insert(i);
            }
        }
    }
    let (at, gap) = met.expect("the arm met the block");
    assert!(gap > 0.5, "it was still apart when its stop came: {gap:.2} LDU");
    let closed = closed.expect("the gap closed");
    assert!(closed - at <= 3, "the gap of {gap:.2} LDU closed {} steps after the stop came", closed - at);
    assert!(m.stops_ahead >= 1, "the stop was placed ahead");
    assert_eq!((m.steps_refused, m.steps_shortened), (0, 0), "no step was refused or bisected");
    assert_eq!(m.islands[m.island_of[k]].state, IslandState::Idle, "at rest on it");
    let deg = m.q[k].to_degrees();
    assert!((18.0..23.0).contains(&deg), "resting on the block's corner: {deg:.2}°");
}

#[test]
fn a_first_touch_refuses_one_step_and_the_parts_then_meet_without_bisecting() {
    // The same with shapes measured as meshes only (a gear, a bent beam), which are not looked
    // ahead for: the step that would run the arm in is refused, the stop placed there keeps the
    // gap between them, and the next step closes it. No step is bisected.
    let (mut m, b, k) = pendulum(0.02, DVec3::new(55.0, 0.0, 0.0), 2e-4);
    let ground = m.ground;
    m.set_collider(Some(live_shapes(
        &m,
        &[(b, [0.0, -4.0, 0.0], [110.0, 4.0, 8.0]), (ground, [60.0, 34.0, 0.0], [80.0, 44.0, 8.0])],
        false,
    )));
    let mut met = None;
    for i in 0..480 {
        m.step(1.0 / 240.0);
        if let Some(s) = m.stops.iter().find(|s| !s.flank) {
            let first = *met.get_or_insert((i, s.gap));
            // The step after the stop came, its nearest point has no gap left.
            if i == first.0 + 1 {
                let near = m.stops.iter().map(|s| s.gap).fold(f64::INFINITY, f64::min);
                assert_eq!(near, 0.0, "the gap of {:.2} LDU is closed in one step", first.1);
            }
        }
    }
    let (_, gap) = met.expect("the arm met the block");
    assert!(gap > 0.5, "it was still apart when its stop came: {gap:.2} LDU");
    assert!(m.steps_refused >= 1, "a step was refused");
    assert_eq!(m.steps_shortened, 0, "none was bisected");
    assert_eq!(m.islands[m.island_of[k]].state, IslandState::Idle, "at rest on it");
}
