//! Loose groups resting on the model (plan `sim-engine.md`, SE10).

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

/// A slab joined to nothing, 160 long and 10 thick, `gap` above the rollers (+Y is down).
fn slab(gap: f64) -> PartInst {
    let mut p = part(vec![], vec![]);
    p.bounds = Some((DVec3::new(-80.0, -30.0 - gap, -15.0), DVec3::new(80.0, -20.0 - gap, 15.0)));
    p
}

/// A fixed frame with two rollers 80 LDU apart and a slab of 50 g lying 2 LDU above them,
/// marked to rest or not. Returns it with the rollers' bodies and the slab's.
fn bench(rest: bool) -> (Mechanism, BodyId, BodyId, BodyId) {
    let parts = [frame(&[(-40.0, 0.0), (40.0, 0.0)]), roller(-40.0), roller(40.0), slab(2.0)];
    let ov = Overrides { rest: if rest { vec![3] } else { Vec::new() }, ..Default::default() };
    let (_, mut m) = mech_with(&parts, &ov);
    let (a, b, s) = (body(&m, 1), body(&m, 2), body(&m, 3));
    let mut masses = vec![BodyMass::default(); m.bodies.len()];
    for (w, x) in [(a, -40.0), (b, 40.0)] {
        masses[w as usize] = BodyMass { mass_kg: 0.02, com: DVec3::new(x, 0.0, 0.0), inertia: DMat3::IDENTITY * 4e-6 };
    }
    masses[s as usize] = BodyMass { mass_kg: 0.05, com: DVec3::new(0.0, -27.0, 0.0), inertia: DMat3::IDENTITY * 1e-4 };
    m.spring_physics = Some(SpringPhysics { masses, stiffness: 0.0, damping: 0.0, gravity: GRAVITY, coulomb: Vec::new() });
    m.rebuild_islands();
    (m, a, b, s)
}

/// Where the slab's centre is now.
fn at(m: &Mechanism, s: BodyId) -> DVec3 {
    m.poses[s as usize].transform_point3(m.bodies[s as usize].center)
}

#[test]
fn a_group_marked_to_rest_comes_down_on_what_is_under_it_and_stays() {
    let (mut m, _, _, s) = bench(true);
    assert_eq!(m.rest.groups.len(), 1);
    assert_eq!((m.rest.groups[0].root, m.rest.groups[0].coords.len()), (s, 6), "a free root joint");
    assert_eq!(m.rest.pairs.len(), 2, "each roller under the slab: {:?}", m.rest.pairs);
    assert!(m.weighs(s), "it has weight from the start");
    let start = at(&m, s);
    let mut fell = 0.0_f64;
    for _ in 0..480 {
        m.step(1.0 / 240.0);
        fell = fell.max(at(&m, s).y - start.y);
    }
    let d = at(&m, s) - start;
    assert!((d.y - 2.0).abs() < 0.1, "the gap of 2 LDU closes: {d}");
    assert!(fell < 2.3, "never into the rollers: {fell}");
    assert!(d.x.abs() < 0.2 && d.z.abs() < 0.2, "straight down: {d}");
    assert!(m.qd.iter().all(|v| v.abs() < 1e-2), "at rest: {:?}", m.qd);
    assert!(!m.rest.groups[0].stopped);
}

#[test]
fn a_turning_roller_carries_the_slab_along_and_the_other_roller_rolls_under_it() {
    let (mut m, a, b, s) = bench(true);
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    let start = at(&m, s);
    m.set_driver(a, 1.0);
    for _ in 0..480 {
        m.step(1.0 / 240.0);
    }
    // The rim goes 20 LDU/s: in 2 s the slab is carried up to 40 LDU.
    let d = at(&m, s) - start;
    assert!((30.0..40.5).contains(&d.x.abs()), "carried along: {d}");
    assert!(d.y.abs() < 0.2 && d.z.abs() < 0.5, "level and straight: {d}");
    let (qa, qb) = (m.qd[m.bodies[a as usize].coord.unwrap()], m.qd[m.bodies[b as usize].coord.unwrap()]);
    assert!((qb - qa).abs() < 0.1 * qa.abs(), "the free roller turns with it: {qb} against {qa}");
}

#[test]
fn a_group_carried_off_its_rollers_is_stopped() {
    let (mut m, a, _, s) = bench(true);
    m.set_driver(a, 6.0);
    for _ in 0..2400 {
        m.step(1.0 / 240.0);
    }
    let g = &m.rest.groups[0];
    assert!(g.stopped, "it left the rollers: at {}", at(&m, s));
    assert!(g.coords.iter().all(|&k| m.qd[k].abs() < 1e-9), "and stays where it got to");
    m.reset();
    assert!(!m.rest.groups[0].stopped, "until the model is reset");
}

#[test]
fn a_loose_group_that_is_not_marked_stays_where_it_is_built() {
    let (mut m, a, _, s) = bench(false);
    assert!(m.rest.groups.is_empty() && m.rest.pairs.is_empty());
    let start = at(&m, s);
    m.set_driver(a, 1.0);
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    assert!(at(&m, s).distance(start) < 1e-9);
}
