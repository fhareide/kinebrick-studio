//! Gears pressed into mesh ([`crate::press`]): a tensioner whose band swings a gear in against
//! another, and the gears turning together only while they touch.

use crate::dynamics::{BodyMass, SpringPhysics};
use crate::tests::{cyl, frame, gear_feat, part};
use crate::{BodyId, Driver, Mechanism};
use glam::{DMat3, DVec3};
use kb_partdata::{Gender, SecKind};

/// The tensioner: a lever (part 1) fixed on a shaft turning in the frame at the origin, a 24T
/// gear on a shaft turning in the lever 40 LDU below the pivot (part 2, +Y is down), and a 24T
/// gear on a shaft in the frame at (60, 0) (part 3). The gears are 72.1 LDU apart and mesh at
/// 60: the lever turned 19.47° (sin = 1/3) towards the frame gear. With `band`, a rubber band
/// from the lever 20 below the pivot to (120, 0) on the frame pulls it that way. Returns it, the
/// lever's, the lever gear's and the frame gear's bodies.
fn tensioner(band: bool) -> (Mechanism, BodyId, BodyId, BodyId) {
    let lever = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Round, 20.0),
            cyl(DVec3::new(0.0, -40.0, 4.0), Gender::Female, SecKind::Round, 6.0),
        ],
        vec![],
    );
    let geared = |x: f64, y: f64, z: f64, len: f64| {
        part(vec![cyl(DVec3::new(x, y, z), Gender::Male, SecKind::Axle, len)], vec![gear_feat(24, DVec3::new(x, y, 0.0))])
    };
    let parts = [frame(&[(0.0, 0.0), (60.0, 0.0)]), lever, geared(0.0, -40.0, -5.0, 15.0), geared(60.0, 0.0, -30.0, 40.0)];
    let g = kb_connect::build(&parts);
    assert!(g.meshes.is_empty(), "modelled apart, the gears are no mesh");
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    let at = |p: u32| m.bodies.iter().position(|b| b.parts.contains(&p)).unwrap() as BodyId;
    let (lev, a, b) = (at(1), at(2), at(3));
    if band {
        m.springs.push(crate::Spring {
            a: lev,
            b: m.ground,
            pa: DVec3::new(0.0, -20.0, 0.0),
            pb: DVec3::new(120.0, 0.0, 0.0),
            rest: 60.0,
            rate: Some((50.0, 0.05)),
            slack: true,
            ..Default::default()
        });
    }
    let mut masses = vec![BodyMass::default(); m.bodies.len()];
    masses[lev as usize] = BodyMass { mass_kg: 0.01, com: DVec3::new(0.0, -20.0, 0.0), inertia: DMat3::IDENTITY * 1e-7 };
    m.spring_physics = Some(SpringPhysics { masses, stiffness: 0.0, damping: 0.0, gravity: DVec3::ZERO, coulomb: Vec::new() });
    // The lever gear turns at 1 rad/s in the lever.
    let sign = m.bodies[a as usize].axis.unwrap().dir.z.signum();
    m.drivers.push(Driver { body: a, speed: sign, reference: None });
    m.rebuild_islands();
    (m, lev, a, b)
}

/// The world centre of the lever gear.
fn lever_gear(m: &Mechanism, a: BodyId) -> DVec3 {
    m.poses[a as usize].transform_point3(DVec3::new(0.0, -40.0, 0.0))
}

/// How fast body `b` turns about +Z in the world (rad/s).
fn spin(m: &Mechanism, b: BodyId) -> f64 {
    m.angular_velocity(b).z
}

#[test]
fn gears_modelled_apart_on_a_lever_are_a_press_mesh() {
    let (m, lev, a, b) = tensioner(true);
    assert_eq!(m.presses.len(), 1);
    let p = &m.presses[0];
    assert_eq!((p.coupling.a, p.coupling.b), (a, b));
    assert!((p.dist - 60.0).abs() < 1e-9);
    assert!((m.press_gap(0) - (f64::hypot(60.0, 40.0) - 60.0)).abs() < 1e-6, "gap {}", m.press_gap(0));
    assert!(!m.press_engaged(0));
    let l = m.limits.iter().find(|l| l.on == crate::LimitOn::Press(0)).expect("its limit");
    assert_eq!((l.lo, l.body), (0.0, a));
    assert_ne!(lev, a);
}

#[test]
fn a_band_presses_the_lever_gear_into_mesh_and_it_drives_the_frame_gear() {
    let (mut m, lev, a, b) = tensioner(true);
    for _ in 0..480 {
        m.step(1.0 / 240.0);
        assert!(m.press_gap(0) > -0.05, "the teeth stop the lever: gap {}", m.press_gap(0));
    }
    assert!(m.press_engaged(0), "pressed in: gap {}", m.press_gap(0));
    let c = lever_gear(&m, a);
    let turn = c.x.atan2(-c.y).to_degrees();
    assert!((turn - (1.0f64 / 3.0).asin().to_degrees()).abs() < 0.2, "the lever stops where the teeth meet: {turn:.2}°");
    assert!(spin(&m, lev).abs() < 1e-3, "the lever rests against the teeth: {}", spin(&m, lev));
    // Two 24T gears: the frame gear turns as fast the other way.
    assert!((spin(&m, b) + spin(&m, a)).abs() < 1e-3 && spin(&m, a).abs() > 0.9, "{} against {}", spin(&m, b), spin(&m, a));
}

#[test]
fn without_the_band_the_gears_never_meet() {
    let (mut m, _, _, b) = tensioner(false);
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    assert!(!m.press_engaged(0) && m.press_gap(0) > 10.0, "gap {}", m.press_gap(0));
    assert!(spin(&m, b).abs() < 1e-9, "the frame gear stands still: {}", spin(&m, b));
}

#[test]
fn pulled_apart_the_gears_let_go() {
    let (mut m, lev, _, b) = tensioner(true);
    for _ in 0..480 {
        m.step(1.0 / 240.0);
    }
    assert!(m.press_engaged(0));
    // The band off and the lever swung back out.
    m.springs.clear();
    let sign = m.bodies[lev as usize].axis.unwrap().dir.z.signum();
    m.drivers.push(Driver { body: lev, speed: -0.5 * sign, reference: None });
    m.rebuild_islands();
    for _ in 0..120 {
        m.step(1.0 / 240.0);
    }
    assert!(m.press_gap(0) > 1.0, "apart: {}", m.press_gap(0));
    assert!(spin(&m, b).abs() < 1e-9, "the frame gear stops: {}", spin(&m, b));
}
