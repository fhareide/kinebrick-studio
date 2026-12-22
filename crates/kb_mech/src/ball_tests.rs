//! Ball joints (plan `sim-engine.md`, SE7): a link between two balls, and the cone a ball joint
//! swings in.

use crate::tests::{body, cyl, mech, part};
use crate::{BALL_CONE, ClosureKind, IslandState, LimitOn, Mechanism};
use glam::{DAffine3, DVec3};
use kb_connect::PartInst;
use kb_partdata::{Conn, ConnKind, Gender, SecKind};

/// A ball or a socket at `origin`.
fn ball(origin: DVec3, gender: Gender) -> Conn {
    Conn { id: "ball".into(), spins: false, group: None, origin, axis: DVec3::Z, kind: ConnKind::Ball { gender, radius: 6.0 } }
}

/// A part placed at `at`, its connectors given where they are in the model.
fn part_at(at: DVec3, conns: Vec<Conn>) -> PartInst {
    let mut p = part(conns.into_iter().map(|c| Conn { origin: c.origin - at, ..c }).collect(), vec![]);
    p.xform = DAffine3::from_translation(at);
    p
}

/// A steering linkage: two arms of 30 on frame pins 80 apart, each with a ball at its end, and
/// a link with a socket on each ball. `rise`: how far the second arm's ball is above the first's
/// (the link then leans out of the arms' plane).
fn steering(rise: f64) -> Mechanism {
    let hole = |x: f64| cyl(DVec3::new(x, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0);
    let pin = |x: f64| cyl(DVec3::new(x, 0.0, -30.0), Gender::Male, SecKind::Round, 20.0);
    let (b1, b2) = (DVec3::new(0.0, 30.0, 0.0), DVec3::new(80.0, 30.0, rise));
    let frame = part(vec![hole(0.0), hole(80.0)], vec![]);
    // Each ball stands on a stem along the arms' pins (the arm's part is under its ball).
    let arm = part_at(b1 - DVec3::Z * 20.0, vec![pin(0.0), ball(b1, Gender::Male)]);
    let hub = part_at(b2 - DVec3::Z * 20.0, vec![pin(80.0), ball(b2, Gender::Male)]);
    let link = part_at((b1 + b2) / 2.0, vec![ball(b1, Gender::Female), ball(b2, Gender::Female)]);
    mech(&[frame, arm, hub, link])
}

#[test]
fn a_link_between_two_balls_hangs_on_one_and_closes_a_loop_at_the_other() {
    let m = steering(0.0);
    assert_eq!(m.ball_joints.len(), 1, "one ball carries the link");
    assert_eq!(m.closures.iter().filter(|c| c.kind == ClosureKind::Ball).count(), 1, "the other closes the loop");
    let j = m.ball_joints[0];
    assert_eq!(j.child, body(&m, 3), "the link hangs");
    assert!(m.bodies[j.swing.0 as usize].parts.is_empty() && m.bodies[j.swing.1 as usize].parts.is_empty());
    // Two arms, and three turns for the link.
    assert_eq!(m.q.len(), 5);
    assert!(m.limits.iter().any(|l| matches!(l.on, LimitOn::Cone(..)) && l.hi == BALL_CONE), "its tilt has a cone");
}

#[test]
fn a_steering_link_on_ball_joints_turns_the_other_arm() {
    for rise in [0.0, 10.0] {
        let mut m = steering(rise);
        let (arm, hub, link) = (body(&m, 1), body(&m, 2), body(&m, 3));
        assert!(m.set_driver(arm, 0.5));
        let (ka, kh) = (m.bodies[arm as usize].coord.unwrap(), m.bodies[hub as usize].coord.unwrap());
        let ends = [DVec3::new(0.0, 30.0, 0.0), DVec3::new(80.0, 30.0, rise)];
        for step in 0..240 {
            m.step(1.0 / 240.0);
            assert_eq!(m.islands[m.island_of[ka]].state, IslandState::Moving, "rise {rise}, step {step}");
        }
        assert!((m.q[ka].abs() - 0.5).abs() < 1e-9, "the arm turned half a radian: {}", m.q[ka]);
        // Arms of one length, a link as long as the pins are apart: the hub turns as far.
        assert!((m.q[kh].abs() - 0.5).abs() < 0.02, "rise {rise}: the hub turned {} rad", m.q[kh]);
        // The link is still on both balls.
        for (b, x) in [(arm, ends[0]), (hub, ends[1])] {
            let off = m.poses[b as usize].transform_point3(x).distance(m.poses[link as usize].transform_point3(x));
            assert!(off < 1e-6, "rise {rise}: a ball is {off} from its socket");
        }
    }
}

#[test]
fn a_ball_joint_swings_to_its_cone_and_stops() {
    // A rod on one ball (its stem along Z), nothing else holding it. One of its tilts is
    // driven: it stops at the cone, 40° from where it is built.
    let mut m = rod_on_a_ball();
    assert_eq!(m.ball_joints.len(), 1);
    let j = m.ball_joints[0];
    assert!(m.set_driver(j.tilt.0, 1.0));
    let k = m.bodies[j.tilt.0 as usize].coord.unwrap();
    for _ in 0..480 {
        m.step(1.0 / 240.0);
    }
    let isl = &m.islands[m.island_of[k]];
    assert_eq!(isl.state, IslandState::AtLimit, "stopped at the cone");
    assert!(isl.at_limit.iter().any(|&li| matches!(m.limits[li].on, LimitOn::Cone(..))));
    assert!((m.q[k].abs() - BALL_CONE).abs() < 0.01, "at 40°: {:.3} rad", m.q[k]);
    // The rod is tilted 40° on the stem.
    let now = (m.poses[j.child as usize].matrix3 * DVec3::Z).normalize();
    assert!((now.dot(DVec3::Z).acos() - BALL_CONE).abs() < 0.01);
}

#[test]
fn a_link_turns_all_the_way_round_a_balls_stem() {
    // The same rod, turned about the stem: that is free, however far (a link on a crank's ball).
    let mut m = rod_on_a_ball();
    let j = m.ball_joints[0];
    // The ball's part holds the rod: the first turn is about the stem.
    let about_stem = j.swing.0;
    assert!(j.tilt.0 != about_stem && j.tilt.1 != about_stem);
    assert!(m.set_driver(about_stem, 2.0));
    let k = m.bodies[about_stem as usize].coord.unwrap();
    for _ in 0..960 {
        m.step(1.0 / 240.0);
    }
    assert_eq!(m.islands[m.island_of[k]].state, IslandState::Moving);
    assert!((m.q[k].abs() - 8.0).abs() < 1e-6, "more than a turn: {}", m.q[k]);
}

/// A frame with a ball on a stem along Z, and a rod with a socket on it.
fn rod_on_a_ball() -> Mechanism {
    let frame = part_at(
        DVec3::new(0.0, 0.0, -20.0),
        vec![cyl(DVec3::new(100.0, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0), ball(DVec3::ZERO, Gender::Male)],
    );
    let rod = part_at(DVec3::new(0.0, 40.0, 0.0), vec![ball(DVec3::ZERO, Gender::Female)]);
    mech(&[frame, rod])
}
