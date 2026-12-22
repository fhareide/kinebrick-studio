//! Pneumatics (plan `mechanism-coverage.md`, phase 7): sections of air, cylinders pushing their
//! loads, pumps filling a tank up to their most.

use crate::air::{AirNet, Node, Pump, Push, Volume};
use crate::dynamics::{BodyMass, SpringPhysics};
use crate::tests::{body, mech_with, shock_parts};
use crate::{BodyId, Mechanism};
use glam::{DMat3, DVec3};

/// A 2×2 cylinder's bore (LDU): 19 across the radius.
const BORE: f64 = 19.0;

fn area_ldu() -> f64 {
    std::f64::consts::PI * BORE * BORE
}

fn area_m2() -> f64 {
    area_ldu() * crate::dynamics::LDU_M * crate::dynamics::LDU_M
}

/// The test shock (a rod sliding along Z in a cylinder, its ends 60 apart, 50 to 70 within its
/// stroke) with its rod weighing `kg` under gravity pulling it in (−Z), and a spring measuring it
/// that carries the air's push. Returns it, the rod's body and its coordinate.
fn rig(kg: f64) -> (Mechanism, BodyId, usize) {
    let (parts, ov) = shock_parts();
    let (_, mut m) = mech_with(&parts, &ov);
    let (cyl, rod) = (body(&m, 0), body(&m, 1));
    m.springs.push(crate::Spring {
        a: cyl,
        b: rod,
        pa: DVec3::new(0.0, 0.0, -30.0),
        pb: DVec3::new(0.0, 0.0, 30.0),
        rate: Some((0.0, 0.5)),
        ..Default::default()
    });
    let mut masses = vec![BodyMass::default(); m.bodies.len()];
    masses[rod as usize] = BodyMass { mass_kg: kg, com: DVec3::ZERO, inertia: DMat3::IDENTITY * 1e-6 };
    m.spring_physics =
        Some(SpringPhysics { masses, stiffness: 0.0, damping: 0.0, gravity: DVec3::new(0.0, 0.0, -9.81), coulomb: Vec::new() });
    m.rebuild_islands();
    let k = m.bodies[rod as usize].coord.unwrap();
    (m, rod, k)
}

/// A big tank at `bar` (gauge) on port 0, feeding the cylinder's extend chamber.
fn cylinder_on_tank(m: &mut Mechanism, bar: f64) {
    let tank = 1e7;
    let net = AirNet {
        ports: 1,
        tubed: vec![true],
        joins: Vec::new(),
        nodes: vec![
            Node {
                port: Some(0),
                volume: Volume::Fixed(tank),
                air: tank * (1.0 + bar),
                pressure: 1.0,
                part: 0,
                what: "tank".into(),
                key: String::new(),
            },
            Node {
                port: Some(0),
                volume: Volume::Chamber { spring: 0, area: area_ldu(), from: 50.0, grows: true, stroke: 20.0, dead: 2000.0 },
                air: 0.0,
                pressure: 1.0,
                part: 0,
                what: "cylinder".into(),
                key: String::new(),
            },
        ],
        pushes: vec![Push { spring: 0, sides: vec![(1, area_m2())] }],
        ..Default::default()
    };
    m.set_air(net);
}

#[test]
fn air_pushes_a_light_load_out_to_the_end_of_the_stroke() {
    // 1 bar on a 15 mm bore: 18 N against 1 N.
    let (mut m, rod, k) = rig(0.1);
    cylinder_on_tank(&mut m, 1.0);
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    let len = m.spring_length(0);
    assert!((len - 70.0).abs() < 0.1, "out to the end: {len}");
    let p = m.air.as_ref().unwrap().nodes[1].pressure;
    assert!(p > 1.99 && p < 2.0, "the big tank barely lost pressure: {p}");
    let _ = (rod, k);
}

#[test]
fn a_load_heavier_than_pressure_times_area_is_not_lifted() {
    // 5 kg (49 N) against 18 N: the rod goes in, not out.
    let (mut m, _, _) = rig(5.0);
    cylinder_on_tank(&mut m, 1.0);
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    let len = m.spring_length(0);
    assert!(len < 60.0, "it sank under the load: {len}");
}

#[test]
fn a_pump_fills_a_tank_stroke_by_stroke_up_to_its_most() {
    // No weight; the pump's rod driven in and out (10 LDU each way, 4 strokes a second).
    let (mut m, rod, k) = rig(0.0);
    m.spring_physics = None;
    let tank = 20_000.0;
    let row = m.spring_jacobian(0, |_| true);
    let c = row.iter().find(|&&(q, _)| q == k).map_or(1.0, |&(_, v)| v);
    let net = AirNet {
        ports: 1,
        tubed: vec![true],
        nodes: vec![
            Node { port: Some(0), volume: Volume::Fixed(tank), air: tank, pressure: 1.0, part: 0, what: "tank".into(), key: String::new() },
            Node {
                port: None,
                volume: Volume::Chamber { spring: 0, area: area_ldu(), from: 50.0, grows: true, stroke: 20.0, dead: 500.0 },
                air: 0.0,
                pressure: 1.0,
                part: 0,
                what: "pump".into(),
                key: String::new(),
            },
        ],
        pumps: vec![Pump { node: 1, out: 0, most: 2.0, spring: 0, limit: None }],
        ..Default::default()
    };
    m.set_air(net);
    m.drivers.push(crate::Driver { body: rod, speed: 0.0, reference: None });
    m.rebuild_islands();
    let tank_p = |m: &Mechanism| m.air.as_ref().unwrap().nodes[0].pressure - 1.0;
    let mut after = Vec::new();
    for stroke in 0..40 {
        let to = if stroke % 2 == 0 { 51.0 } else { 69.0 };
        // Drive the rod towards `to` (LDU of length) at 40 LDU/s.
        for _ in 0..240 {
            let len = m.spring_length(0);
            let way = (to - len).signum() * if (to - len).abs() < 0.2 { 0.0 } else { 1.0 };
            m.drivers[0].speed = way * 40.0 * c.signum();
            m.step(1.0 / 240.0);
            if (to - m.spring_length(0)).abs() < 0.2 {
                break;
            }
        }
        if stroke % 2 == 0 {
            after.push(tank_p(&m));
        }
    }
    assert!(after[0] > 0.01, "the first stroke raised it: {after:?}");
    assert!(after.windows(2).all(|w| w[1] >= w[0] - 1e-9), "rising stroke by stroke: {after:?}");
    let last = *after.last().unwrap();
    // The piston stops the step after the chamber reaches its most: a step's push over (here
    // under a quarter LDU, a few hundredths of a bar).
    assert!(last > 1.5 && last <= 2.1, "up to about its most (2 bar): {last:.3}");
}

#[test]
fn a_reset_lets_the_pumped_air_out() {
    // Leaving drive mode resets: air pumped in must not push the cylinder out again from rest.
    let (mut m, _, k) = rig(0.0);
    m.spring_physics = None;
    cylinder_on_tank(&mut m, 0.0);
    let net = m.air.as_mut().unwrap();
    net.nodes[0].air *= 2.0;
    m.air_step(false, 0.0);
    assert!(m.air.as_ref().unwrap().nodes[0].pressure > 1.5, "pumped up");
    m.q[k] = 5.0;
    m.reset();
    let net = m.air.as_ref().unwrap();
    assert!((net.nodes[0].pressure - 1.0).abs() < 1e-6, "tank back at the open air: {}", net.nodes[0].pressure);
    assert_eq!(m.q[k], 0.0);
}

#[test]
fn without_gravity_a_claw_hung_below_a_pushed_arm_stays_where_it_is_put() {
    // An arm on a frame pin, pushed round by air (a steady push on a spring), and a claw on a
    // free pin at its end that no spring pulls: with gravity off it moves with the arm only,
    // rather than swinging on with nothing to slow it (8049's grabber).
    use crate::tests::{cyl, frame, part};
    use kb_partdata::{Gender, SecKind};
    let arm = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Round, 20.0),
            cyl(DVec3::new(0.0, -60.0, -30.0), Gender::Female, SecKind::Round, 20.0),
        ],
        vec![],
    );
    let claw = part(vec![cyl(DVec3::new(0.0, -60.0, -30.0), Gender::Male, SecKind::Round, 20.0)], vec![]);
    let parts = [frame(&[(0.0, 0.0)]), arm, claw];
    let g = kb_connect::build(&parts);
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    let (arm, claw) = (body(&m, 1), body(&m, 2));
    assert_eq!(m.bodies[claw as usize].parent, Some(arm), "the claw hangs on the arm");
    m.springs.push(crate::Spring {
        a: m.ground,
        b: arm,
        pa: DVec3::new(100.0, -60.0, 0.0),
        pb: DVec3::new(0.0, -60.0, 0.0),
        rest: 100.0,
        rate: Some((0.0, 0.05)),
        push: -2.0,
        ..Default::default()
    });
    let mut masses = vec![BodyMass::default(); m.bodies.len()];
    masses[arm as usize] = BodyMass { mass_kg: 0.01, com: DVec3::new(0.0, -30.0, 0.0), inertia: DMat3::IDENTITY * 1e-6 };
    masses[claw as usize] = BodyMass { mass_kg: 0.02, com: DVec3::new(0.0, -120.0, 0.0), inertia: DMat3::IDENTITY * 1e-6 };
    m.spring_physics = Some(SpringPhysics { masses, stiffness: 0.0, damping: 0.0, gravity: DVec3::ZERO, coulomb: Vec::new() });
    m.rebuild_islands();
    let (ka, kc) = (m.bodies[arm as usize].coord.unwrap(), m.bodies[claw as usize].coord.unwrap());
    for _ in 0..120 {
        m.step(1.0 / 240.0);
    }
    assert!(m.q[ka].abs() > 0.05, "the air turned the arm: {}", m.q[ka]);
    // Hung level: it keeps its angle in the world (turning back on its pin as the arm turns).
    let world =
        |m: &Mechanism| m.q[ka] * m.bodies[arm as usize].axis.unwrap().dir.z + m.q[kc] * m.bodies[claw as usize].axis.unwrap().dir.z;
    assert!(world(&m).abs() < 1e-6, "the claw keeps level: {} {}", m.q[ka], m.q[kc]);
    // The arm held still: the claw stops with it, with no swing of its own left.
    m.springs[0].push = 0.0;
    m.qd[ka] = 0.0;
    m.drivers.push(crate::Driver { body: arm, speed: 0.0, reference: None });
    m.rebuild_islands();
    let at = m.q[kc];
    for _ in 0..120 {
        m.step(1.0 / 240.0);
    }
    assert!((m.q[kc] - at).abs() < 1e-6, "the claw stays put: {} from {at}", m.q[kc]);
}
