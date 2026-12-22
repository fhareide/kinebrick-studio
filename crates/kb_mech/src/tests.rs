//! Synthetic mechanisms built through the real connectivity pipeline.

use crate::{BINDING, BodyId, IslandState, Mechanism};
use glam::{DAffine3, DVec3};
use kb_connect::{PartInst, build};
use kb_math::det::Det;
use kb_partdata::{Conn, ConnKind, FeatureR, GearKind, Gender, ResolvedPart, SecKind, Section};
use std::f64::consts::TAU;
use std::sync::Arc;

pub(crate) fn cyl(origin: DVec3, gender: Gender, kind: SecKind, len: f64) -> Conn {
    Conn {
        id: "c".into(),
        spins: false,
        group: None,
        origin,
        axis: DVec3::Z,
        kind: ConnKind::Cyl { gender, sections: vec![Section { kind, radius: 6.0, length: len }], caps: (false, false), friction: false },
    }
}

pub(crate) fn gear_feat(teeth: u32, center: DVec3) -> FeatureR {
    FeatureR::Gear {
        id: "g".into(),
        teeth,
        kind: GearKind::Spur,
        center,
        axis: DVec3::Z,
        pitch_radius: 1.25 * f64::from(teeth),
        face_width: 9.5,
        ref_dir: DVec3::X,
        tooth_phase_deg: 0.0,
    }
}

pub(crate) fn part(conns: Vec<Conn>, features: Vec<FeatureR>) -> PartInst {
    PartInst {
        xform: DAffine3::IDENTITY,
        data: Arc::new(ResolvedPart { conns, features, dropped: 0, takes_studs: None, link: None, under: Default::default() }),
        bounds: None,
    }
}

/// A frame with round holes along Z (z = −30..−10) at the given XY positions.
pub(crate) fn frame(at: &[(f64, f64)]) -> PartInst {
    part(at.iter().map(|&(x, y)| cyl(DVec3::new(x, y, -30.0), Gender::Female, SecKind::Round, 20.0)).collect(), vec![])
}

/// A shaft turning in the frame hole at (x, y) with a gear at z = 0.
pub(crate) fn geared_shaft(x: f64, y: f64, teeth: u32) -> PartInst {
    part(vec![cyl(DVec3::new(x, y, -30.0), Gender::Male, SecKind::Axle, 40.0)], vec![gear_feat(teeth, DVec3::new(x, y, 0.0))])
}

pub(crate) fn mech(parts: &[PartInst]) -> Mechanism {
    let g = build(parts);
    Mechanism::build(&g, parts, Some(g.cluster_of[0]))
}

pub(crate) fn body(m: &Mechanism, part: u32) -> u32 {
    m.bodies.iter().position(|b| b.parts.contains(&part)).unwrap() as u32
}

#[test]
fn a_model_with_no_parts_builds_an_empty_mechanism() {
    // Every part missing or without data (a minifig scene, ldconfig.ldr): found by the test pass.
    let mut m = Mechanism::build(&build(&[]), &[], None);
    assert!(m.bodies.is_empty());
    assert_eq!(m.run_motors(), 0);
    m.step(1.0 / 240.0);
}

#[test]
fn motor_speed_and_direction_follow_the_motor_scale() {
    let parts = [frame(&[(0.0, 0.0), (40.0, 0.0)]), geared_shaft(0.0, 0.0, 8), geared_shaft(40.0, 0.0, 24)];
    let mut m = mech(&parts);
    let (input, output) = (body(&m, 1), body(&m, 2));
    let ground = m.ground;
    let axis = m.bodies[input as usize].axis.unwrap().dir;
    m.motors.push(crate::MotorInfo { part: 1, model: "test".into(), housing: ground, output: input, axis, rpm: 60.0 });
    assert_eq!(m.run_motors(), 1);
    m.step(1.0 / 240.0);
    let full = m.angular_velocity(output);
    // 60 rpm through 8:24 is a third of a turn a second.
    assert!((full.length() - std::f64::consts::TAU / 3.0).abs() < 1e-6, "{full:?}");
    // Half speed backwards, while running.
    m.set_motor_scale(-0.5);
    m.step(1.0 / 240.0);
    let back = m.angular_velocity(output);
    assert!((back + full * 0.5).length() < 1e-6, "{back:?} vs {full:?}");
    // Running the motors again keeps the setting.
    m.run_motors();
    assert!((m.drivers[0].speed + std::f64::consts::TAU * 0.5).abs() < 1e-9);
}

#[test]
fn simple_train_follows_ratios() {
    let parts = [
        frame(&[(0.0, 0.0), (40.0, 0.0), (80.0, 0.0)]),
        geared_shaft(0.0, 0.0, 8),
        geared_shaft(40.0, 0.0, 24),
        geared_shaft(80.0, 0.0, 8),
    ];
    let mut m = mech(&parts);
    assert_eq!(m.coord_count(), 3);
    let (b1, b2, b3) = (body(&m, 1), body(&m, 2), body(&m, 3));
    assert_eq!(m.islands[m.island_of[m.bodies[b1 as usize].coord.unwrap()]].free_dof, 1);
    assert!(m.set_driver(b1, 1.0));
    m.step(0.5);
    let s = |b| m.relative_speed(b).unwrap();
    assert!((s(b1) - 1.0).abs() < 1e-12);
    assert!((s(b2) + 1.0 / 3.0).abs() < 1e-12, "{}", s(b2));
    assert!((s(b3) - 1.0).abs() < 1e-12);
    // Exact phase: after 0.5 s the angles keep the gear ratio.
    let q = |b: u32| m.q[m.bodies[b as usize].coord.unwrap()];
    assert!((q(b2) + q(b1) / 3.0).abs() < 1e-12);
    // Poses rotate about each shaft axis.
    let p = m.poses[b2 as usize].transform_point3(DVec3::new(40.0, 30.0, 0.0));
    assert!((p.distance(DVec3::new(40.0, 0.0, 0.0)) - 30.0).abs() < 1e-9);
}

#[test]
fn an_axle_in_a_frame_hole_slightly_off_turns_in_a_closed_gearbox() {
    // Two meshing 16T shafts in a frame, and a plate over both shafts that closes a loop through
    // them. The frame hole of the driven shaft is 0.1 LDU beside it, across the plate (as in
    // BasketBall_shooter's gearbox): turning about that hole's line, the shaft would push the
    // plate along itself, which the other shaft holds. The shaft turns about its own axis.
    let shaft = |x: f64, y: f64| {
        part(vec![cyl(DVec3::new(x, y, -30.0), Gender::Male, SecKind::Axle, 70.0)], vec![gear_feat(16, DVec3::new(x, y, 0.0))])
    };
    let plate = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, 10.0), Gender::Female, SecKind::Round, 20.0),
            cyl(DVec3::new(40.0, 0.0, 10.0), Gender::Female, SecKind::Round, 20.0),
        ],
        vec![],
    );
    let parts = [frame(&[(0.0, 0.1), (40.0, 0.0)]), shaft(0.0, 0.0), shaft(40.0, 0.0), plate];
    let mut m = mech(&parts);
    let (input, output) = (body(&m, 1), body(&m, 2));
    assert!(m.set_driver(input, 1.0));
    m.step(0.1);
    let isl = m.island_of[m.bodies[input as usize].coord.unwrap()];
    assert_eq!(m.islands[isl].state, IslandState::Moving, "residual {}", m.islands[isl].velocity_residual);
    assert!((m.relative_speed(output).unwrap() + 1.0).abs() < 1e-9);
}

#[test]
fn triangle_of_gears_locks_and_jams() {
    // Three 16T gears pairwise meshing (equilateral triangle, side 40).
    let h = 40.0 * 3f64.sqrt() / 2.0;
    let parts =
        [frame(&[(0.0, 0.0), (40.0, 0.0), (20.0, h)]), geared_shaft(0.0, 0.0, 16), geared_shaft(40.0, 0.0, 16), geared_shaft(20.0, h, 16)];
    let mut m = mech(&parts);
    let isl = m.island_of[0];
    assert_eq!(m.islands[isl].state, IslandState::Locked);
    assert_eq!(m.islands[isl].free_dof, 0);
    assert_eq!(m.islands[isl].conflict.as_ref().map(Vec::len), Some(3), "the three meshes form the bad loop");
    let b1 = body(&m, 1);
    m.set_driver(b1, 1.0);
    m.step(0.1);
    assert_eq!(m.islands[isl].state, IslandState::Jammed);
    assert!(m.qd.iter().all(|&v| v == 0.0));
}

#[test]
fn planetary_follows_willis() {
    // Frame: sun hole at the origin (z −30..−10) and carrier hole also at the origin (z 10..30).
    let frame = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0),
            cyl(DVec3::new(0.0, 0.0, 10.0), Gender::Female, SecKind::Round, 20.0),
        ],
        vec![],
    );
    let sun = part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Axle, 25.0)], vec![gear_feat(16, DVec3::ZERO)]);
    // Carrier: shaft in the frame at the origin, round hole for the planet at x = 40.
    let carrier = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, 10.0), Gender::Male, SecKind::Axle, 20.0),
            cyl(DVec3::new(40.0, 0.0, 5.0), Gender::Female, SecKind::Round, 10.0),
        ],
        vec![],
    );
    let planet =
        part(vec![cyl(DVec3::new(40.0, 0.0, -5.0), Gender::Male, SecKind::Axle, 15.0)], vec![gear_feat(16, DVec3::new(40.0, 0.0, 0.0))]);
    let parts = [frame, sun, carrier, planet];
    let mut m = mech(&parts);
    let (bs, bc, bp) = (body(&m, 1), body(&m, 2), body(&m, 3));
    assert_eq!(m.bodies[bp as usize].parent, Some(bc), "planet rides on the carrier");
    m.set_driver(bs, 0.0); // hold the sun
    m.set_driver(bc, 1.0); // turn the carrier
    m.step(0.01);
    // Willis: ω_p − ω_c = −(Ts/Tp)(ω_s − ω_c) = +1, so the planet turns at 2 in the world.
    // Relative speeds are about each joint's own axis direction (here it may be −Z).
    let rel_z = m.relative_speed(bp).unwrap() * m.bodies[bp as usize].axis.unwrap().dir.z;
    assert!((rel_z - 1.0).abs() < 1e-9, "{rel_z}");
    assert!((m.angular_velocity(bp).z - 2.0).abs() < 1e-9);
}

#[test]
fn worm_drives_wheel_slowly_and_undriven_parts_hold_still() {
    let frame = part(
        vec![
            Conn { axis: DVec3::X, ..cyl(DVec3::new(-30.0, 0.0, 0.0), Gender::Female, SecKind::Round, 20.0) },
            cyl(DVec3::new(0.0, 37.5, -30.0), Gender::Female, SecKind::Round, 20.0),
            cyl(DVec3::new(200.0, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0),
        ],
        vec![],
    );
    let worm = part(
        vec![Conn { axis: DVec3::X, ..cyl(DVec3::new(-30.0, 0.0, 0.0), Gender::Male, SecKind::Axle, 60.0) }],
        vec![FeatureR::Worm { id: "w".into(), starts: 1, center: DVec3::ZERO, axis: DVec3::X, pitch_radius: 7.5, length: 40.0 }],
    );
    let wheel = geared_shaft(0.0, 37.5, 24);
    let idle = geared_shaft(200.0, 0.0, 8);
    let parts = [frame, worm, wheel, idle];
    let mut m = mech(&parts);
    let (bw, bg, bi) = (body(&m, 1), body(&m, 2), body(&m, 3));
    m.set_driver(bw, 24.0);
    m.step(0.1);
    assert!((m.relative_speed(bg).unwrap().abs() - 1.0).abs() < 1e-9);
    assert_eq!(m.relative_speed(bi), Some(0.0));
    assert_eq!(m.islands[m.island_of[m.bodies[bi as usize].coord.unwrap()]].state, IslandState::Idle);
}

/// A pin-jointed bar: male pins at `pins` (z ranges given), female holes at `holes`.
fn bar(pins: &[(f64, f64, f64)], holes: &[(f64, f64, f64)]) -> PartInst {
    let mut conns: Vec<Conn> = pins.iter().map(|&(x, y, z)| cyl(DVec3::new(x, y, z), Gender::Male, SecKind::Round, 20.0)).collect();
    conns.extend(holes.iter().map(|&(x, y, z)| cyl(DVec3::new(x, y, z), Gender::Female, SecKind::Round, 20.0)));
    part(conns, vec![])
}

/// Closed-form 4-bar: coupler/rocker joint for a crank angle (branch nearest `near`).
fn four_bar_c(phi: f64, near: DVec3) -> DVec3 {
    let b = DVec3::new(20.0 * phi.dcos(), 20.0 * phi.dsin(), 0.0);
    let d = DVec3::new(60.0, 0.0, 0.0);
    let (r0, r1) = (60.0, 40.0);
    let dist = b.distance(d);
    let a = (r0 * r0 - r1 * r1 + dist * dist) / (2.0 * dist);
    let h = (r0 * r0 - a * a).max(0.0).sqrt();
    let m = b + (d - b) * (a / dist);
    let perp = DVec3::new(-(d - b).y, (d - b).x, 0.0) / dist;
    let (c1, c2) = (m + perp * h, m - perp * h);
    if c1.distance(near) < c2.distance(near) { c1 } else { c2 }
}

/// The crank-rocker of [`four_bar_crank_rocker_follows_closed_form`] with a second rocker beside
/// the first whose frame pivot is 0.6 off (past the 0.5 that counts as one axis): it fits where it is built, and as the rockers swing
/// its end is up to a few tenths of an LDU from the coupler's hole. Returns the mechanism and
/// the crank's body.
fn four_bar_with_a_rocker_that_does_not_fit() -> (Mechanism, BodyId) {
    let b0 = DVec3::new(0.0, 20.0, 0.0);
    let c0 = four_bar_c(std::f64::consts::FRAC_PI_2, DVec3::new(60.0, 40.0, 0.0));
    let frame = bar(&[], &[(0.0, 0.0, -30.0), (60.0, 0.0, -30.0), (60.6, 0.0, 50.0)]);
    let crank = bar(&[(0.0, 0.0, -30.0)], &[(b0.x, b0.y, -10.0)]);
    let coupler = bar(&[(b0.x, b0.y, -10.0)], &[(c0.x, c0.y, 10.0), (c0.x, c0.y, 30.0)]);
    let rocker = bar(&[(60.0, 0.0, -30.0), (c0.x, c0.y, 10.0)], &[]);
    let second = bar(&[(60.6, 0.0, 50.0), (c0.x, c0.y, 30.0)], &[]);
    let m = mech(&[frame, crank, coupler, rocker, second]);
    let bc = body(&m, 1);
    (m, bc)
}

/// Steps `m` up to `secs` at 240 Hz with `crank` driven at 1 rad/s; how far the crank got (rad)
/// before its island stopped moving, if it did.
fn turned_until_it_binds(m: &mut Mechanism, crank: BodyId, secs: f64) -> Option<f64> {
    assert!(m.set_driver(crank, 1.0));
    let k = m.bodies[crank as usize].coord.unwrap();
    for _ in 0..(secs * 240.0) as usize {
        m.step(1.0 / 240.0);
        if m.islands[m.island_of[k]].state != IslandState::Moving {
            return Some(m.q[k].abs());
        }
    }
    None
}

#[test]
fn a_loop_that_does_not_quite_fit_binds_without_play() {
    let (mut m, crank) = four_bar_with_a_rocker_that_does_not_fit();
    assert_eq!(m.closures.len(), 2, "two loops");
    let at = turned_until_it_binds(&mut m, crank, 7.0).expect("it binds");
    assert!(at < 3.2, "within half a turn: {at:.2} rad");
    assert!(m.strained().is_empty(), "nothing is strained without play");
}

#[test]
fn a_loop_that_does_not_quite_fit_runs_strained_within_its_play() {
    // Plan `sim-engine.md`, SE6. With 1.5 LDU of play in the loops' joints the linkage runs round,
    // and says how far open it has been.
    let (mut m, crank) = four_bar_with_a_rocker_that_does_not_fit();
    m.set_play(|_| 1.5);
    assert_eq!(turned_until_it_binds(&mut m, crank, 14.0), None, "two turns without binding");
    let strained = m.strained();
    assert!(!strained.is_empty(), "the strain is reported");
    let most = strained.iter().map(|&(_, s)| s).fold(0.0, f64::max);
    assert!((BINDING..0.4).contains(&most), "no more than the pivot is off by, both ways: {most:.3}");
    // Back at rest nothing is strained.
    m.reset();
    assert!(m.strained().is_empty());
}

#[test]
fn past_its_play_a_loop_binds_later_than_without() {
    let (mut tight, crank) = four_bar_with_a_rocker_that_does_not_fit();
    let without = turned_until_it_binds(&mut tight, crank, 7.0).expect("it binds");
    let (mut m, crank) = four_bar_with_a_rocker_that_does_not_fit();
    m.set_play(|_| 0.125);
    let with = turned_until_it_binds(&mut m, crank, 7.0).expect("0.6 is past 0.125 of play: it binds");
    assert!(with > without + 0.1, "{with:.2} rad with play, {without:.2} without");
    assert!(!m.strained().is_empty(), "and it was strained on the way");
}

#[test]
fn four_bar_crank_rocker_follows_closed_form() {
    // Ground A=(0,0), D=(60,0); crank 20, coupler 60, rocker 40 (Grashof crank-rocker).
    let b0 = DVec3::new(0.0, 20.0, 0.0);
    let c0 = four_bar_c(std::f64::consts::FRAC_PI_2, DVec3::new(60.0, 40.0, 0.0));
    let frame = bar(&[], &[(0.0, 0.0, -30.0), (60.0, 0.0, -30.0)]);
    let crank = bar(&[(0.0, 0.0, -30.0)], &[(b0.x, b0.y, -10.0)]);
    let coupler = bar(&[(b0.x, b0.y, -10.0)], &[(c0.x, c0.y, 10.0)]);
    let rocker = bar(&[(60.0, 0.0, -30.0), (c0.x, c0.y, 10.0)], &[]);
    let parts = [frame, crank, coupler, rocker];
    let mut m = mech(&parts);
    assert_eq!(m.closures.len(), 1, "one loop");
    let (bc, bk, br) = (body(&m, 1), body(&m, 2), body(&m, 3));
    let isl = m.island_of[m.bodies[bc as usize].coord.unwrap()];
    assert_eq!(m.islands[isl].free_dof, 1, "a 4-bar has one degree of freedom");
    m.set_driver(bc, 1.0);
    let sign = m.bodies[bc as usize].axis.unwrap().dir.z.signum();
    let mut c_prev = c0;
    let dt = 1.0 / 240.0;
    for step in 1..=1508 {
        m.step(dt);
        assert_eq!(m.islands[isl].state, IslandState::Moving, "step {step}");
        if step % 60 == 0 {
            let phi = std::f64::consts::FRAC_PI_2 + sign * m.t;
            let c_expect = four_bar_c(phi, c_prev);
            let c_rocker = m.poses[br as usize].transform_point3(c0);
            let c_coupler = m.poses[bk as usize].transform_point3(c0);
            let b_crank = m.poses[bc as usize].transform_point3(b0);
            let b_coupler = m.poses[bk as usize].transform_point3(b0);
            assert!(c_rocker.distance(c_coupler) < 1e-6, "loop stays closed at C: {}", c_rocker.distance(c_coupler));
            assert!(b_crank.distance(b_coupler) < 1e-6, "loop stays closed at B");
            assert!(c_rocker.distance(c_expect) < 1e-4, "rocker matches closed form at step {step}: {c_rocker:?} vs {c_expect:?}");
            c_prev = c_expect;
        }
    }
}

#[test]
fn closing_a_four_bar_lands_on_its_closed_form() {
    // The crank-rocker above, built with the coupler swung 0.4 rad about its crank pin, so its far
    // hole misses the rocker's pin: no loop yet. Closing the gap moves crank, coupler and rocker as
    // little as possible, to a pose of the closed 4-bar.
    use kb_connect::Line3;
    let b0 = DVec3::new(0.0, 20.0, 0.0);
    let c0 = four_bar_c(std::f64::consts::FRAC_PI_2, DVec3::new(60.0, 40.0, 0.0));
    let swung = b0 + glam::DQuat::from_rotation_z(0.4) * (c0 - b0);
    let frame = bar(&[], &[(0.0, 0.0, -30.0), (60.0, 0.0, -30.0)]);
    let crank = bar(&[(0.0, 0.0, -30.0)], &[(b0.x, b0.y, -10.0)]);
    let coupler = bar(&[(b0.x, b0.y, -10.0)], &[(swung.x, swung.y, 10.0)]);
    let rocker = bar(&[(60.0, 0.0, -30.0), (c0.x, c0.y, 10.0)], &[]);
    let parts = [frame, crank, coupler, rocker];
    let mut m = mech(&parts);
    assert!(m.closures.is_empty(), "open: the coupler hangs from the crank");
    let (bc, bk, br) = (body(&m, 1), body(&m, 2), body(&m, 3));
    let line = Line3 { point: DVec3::new(c0.x, c0.y, 10.0), dir: DVec3::Z };
    let to = Line3 { point: DVec3::new(swung.x, swung.y, 10.0), dir: DVec3::Z };
    let gap = m.close_gap(br, bk, line, to);
    assert!(gap < 1e-6, "closed: {gap}");
    let c_rocker = m.poses[br as usize].transform_point3(line.point);
    let c_coupler = m.poses[bk as usize].transform_point3(to.point);
    assert!(c_rocker.distance(c_coupler) < 1e-6);
    // Whatever crank angle it settled on, the rocker is where the closed form puts it.
    let b = m.poses[bc as usize].transform_point3(b0);
    let phi = b.y.datan2(b.x);
    let expect = four_bar_c(phi, c0);
    assert!((c_rocker.truncate() - expect.truncate()).length() < 1e-4, "{c_rocker:?} vs {expect:?}");
    // Least motion: it closes near the model, the crank turning only part of the 0.4 rad.
    assert!((phi - std::f64::consts::FRAC_PI_2).abs() < 0.4, "crank at {phi}");
    // The loop then runs as a built one.
    assert_eq!(m.closures.len(), 1);
    assert!(m.set_driver(bc, 1.0));
    m.step(0.2);
    let (cr, cc) = (m.poses[br as usize].transform_point3(line.point), m.poses[bk as usize].transform_point3(to.point));
    assert!(cr.distance(cc) < 1e-6, "stays closed while driven: {}", cr.distance(cc));
}

#[test]
fn a_gap_out_of_reach_stays_open_and_says_how_far() {
    // The rocker's pin 200 LDU from the frame: a 60 coupler on a 20 crank can't get there.
    use kb_connect::Line3;
    let b0 = DVec3::new(0.0, 20.0, 0.0);
    let frame = bar(&[], &[(0.0, 0.0, -30.0), (260.0, 0.0, -30.0)]);
    let crank = bar(&[(0.0, 0.0, -30.0)], &[(b0.x, b0.y, -10.0)]);
    let coupler = bar(&[(b0.x, b0.y, -10.0)], &[(60.0, 20.0, 10.0)]);
    let rocker = bar(&[(260.0, 0.0, -30.0), (220.0, 0.0, 10.0)], &[]);
    let parts = [frame, crank, coupler, rocker];
    let mut m = mech(&parts);
    let (bk, br) = (body(&m, 2), body(&m, 3));
    let line = Line3 { point: DVec3::new(220.0, 0.0, 10.0), dir: DVec3::Z };
    let to = Line3 { point: DVec3::new(60.0, 20.0, 10.0), dir: DVec3::Z };
    let gap = m.close_gap(br, bk, line, to);
    // As near as the bars get: the coupler's end reaches 20 + 60 from the crank's pivot, the
    // rocker's pin 40 from its own, 260 apart.
    assert!((gap - 140.0).abs() < 0.5, "{gap}");
}

#[test]
fn a_four_bar_with_a_slightly_tilted_bearing_still_turns() {
    // The crank-rocker above, with the frame's hole for the rocker tilted 0.3° (a submodel
    // placed a little off): the loop is planar within 1°, so it is closed in its plane and moves.
    let tilt = 0.3f64.to_radians();
    let b0 = DVec3::new(0.0, 20.0, 0.0);
    let c0 = four_bar_c(std::f64::consts::FRAC_PI_2, DVec3::new(60.0, 40.0, 0.0));
    let tilted =
        Conn { axis: DVec3::new(tilt.dsin(), 0.0, tilt.dcos()), ..cyl(DVec3::new(60.0, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0) };
    let frame = part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0), tilted], vec![]);
    let crank = bar(&[(0.0, 0.0, -30.0)], &[(b0.x, b0.y, -10.0)]);
    let coupler = bar(&[(b0.x, b0.y, -10.0)], &[(c0.x, c0.y, 10.0)]);
    let rocker = bar(&[(60.0, 0.0, -30.0), (c0.x, c0.y, 10.0)], &[]);
    let parts = [frame, crank, coupler, rocker];
    let mut m = mech(&parts);
    assert_eq!(m.closures.len(), 1, "one loop");
    assert!(m.closures[0].planar, "{:?}", m.closures[0]);
    let (bc, bk, br) = (body(&m, 1), body(&m, 2), body(&m, 3));
    let isl = m.island_of[m.bodies[bc as usize].coord.unwrap()];
    assert_eq!(m.islands[isl].free_dof, 1);
    m.set_driver(bc, 1.0);
    for step in 1..=1508 {
        m.step(1.0 / 240.0);
        assert_eq!(m.islands[isl].state, IslandState::Moving, "step {step}");
    }
    // A full turn, with the loop still closed at C (to well under a thousandth of an LDU: the
    // tilt moves points off the plane where the loop joint is measured only by that much).
    assert!(m.t > std::f64::consts::TAU);
    let gap = m.poses[br as usize].transform_point3(c0) - m.poses[bk as usize].transform_point3(c0);
    assert!(gap.length() < 1e-4, "closed at C: {gap:?}");
}

#[test]
fn a_coupler_sliding_on_axles_a_hair_out_of_parallel_does_not_shoot_off() {
    // The crank-rocker above, but the coupler's holes ride on long axles of the crank and the
    // rocker, so it may also slide along them (two cylindrical loop joints). The rocker's axle is
    // 3e-5 rad off the crank's (Studio rotation noise): sliding the coupler then barely opens the
    // loop, a near-null direction of the velocity rows. Nothing pushes the coupler along the
    // axles, so it must stay put, not race off at the speed that cancels a trace of rotation.
    let tilt = 3e-5f64;
    let b0 = DVec3::new(0.0, 20.0, 0.0);
    let c0 = four_bar_c(std::f64::consts::FRAC_PI_2, DVec3::new(60.0, 40.0, 0.0));
    let axle = |p: DVec3, axis: DVec3| Conn { axis, ..cyl(p, Gender::Male, SecKind::Axle, 60.0) };
    let frame = bar(&[], &[(0.0, 0.0, -30.0), (60.0, 0.0, -30.0)]);
    let crank = part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Round, 20.0), axle(b0.with_z(-20.0), DVec3::Z)], vec![]);
    let coupler = bar(&[], &[(b0.x, b0.y, 10.0), (c0.x, c0.y, 10.0)]);
    let rocker = part(
        vec![
            cyl(DVec3::new(60.0, 0.0, -30.0), Gender::Male, SecKind::Round, 20.0),
            axle(c0.with_z(-20.0), DVec3::new(tilt.dsin(), 0.0, tilt.dcos())),
        ],
        vec![],
    );
    let parts = [frame, crank, coupler, rocker];
    let mut m = mech(&parts);
    assert_eq!(m.closures.len(), 1, "one loop");
    let (bc, bk) = (body(&m, 1), body(&m, 2));
    let slides: Vec<usize> = m.bodies.iter().filter_map(|b| b.slide_coord).collect();
    assert!(!slides.is_empty(), "the coupler slides on its axle: {:?}", m.bodies[bk as usize]);
    m.set_driver(bc, 1.0);
    let isl = m.island_of[m.bodies[bc as usize].coord.unwrap()];
    for step in 1..=240 {
        m.step(1.0 / 240.0);
        assert_eq!(m.islands[isl].state, IslandState::Moving, "step {step}");
        for &k in &slides {
            assert!(m.qd[k].abs() < 1.0, "step {step}: slide {k} at {} LDU/s", m.qd[k]);
            assert!(m.q[k].abs() < 0.1, "step {step}: slide {k} moved {} LDU", m.q[k]);
        }
    }
}

/// Sawtooth's drive: two parallel cranks on Z axles `d` apart carry a coupler on their pins (a
/// parallelogram). A shaft along X is held only by two toggle joints, one turning (and free to
/// slide) on each crank axle below the frame, and a bevel at each end of the shaft meshes with a
/// bevel on each crank axle, one below the shaft and one above, so both cranks turn the same way.
/// A plate hangs on the shaft by one hole. `skew` moves the second crank's pin along the coupler
/// (rounding in a real model: the parallelogram is a hair off). Parts: frame, crank 0, crank 1,
/// coupler, toggle 0, toggle 1, shaft, plate.
fn toggle_shaft_parallelogram(skew: f64) -> Vec<PartInst> {
    let (d, r) = (100.0, 20.0);
    let bevel = |id: &str, center: DVec3, axis: DVec3| FeatureR::Gear {
        id: id.into(),
        teeth: 12,
        kind: GearKind::Bevel,
        center,
        axis,
        pitch_radius: 15.0,
        face_width: 6.0,
        ref_dir: axis.any_orthonormal_vector(),
        tooth_phase_deg: 0.0,
    };
    let along_x = |c: Conn| Conn { axis: DVec3::X, ..c };
    let frame = frame(&[(0.0, 0.0), (d, 0.0)]);
    // Each crank: an axle from z = −80 up through the frame, a pin on top, and a bevel at `gear_z`.
    let crank = |x: f64, pin_dx: f64, gear_z: f64| {
        part(
            vec![
                cyl(DVec3::new(x, 0.0, -80.0), Gender::Male, SecKind::Axle, 90.0),
                cyl(DVec3::new(x + pin_dx, r, 10.0), Gender::Male, SecKind::Round, 20.0),
            ],
            vec![bevel("g", DVec3::new(x, 0.0, gear_z), DVec3::Z)],
        )
    };
    let coupler = bar(&[], &[(0.0, r, 10.0), (d + skew, r, 10.0)]);
    // A toggle: a round hole on its crank axle, and one across it for the shaft.
    let toggle = |x: f64, shaft_x: f64| {
        part(
            vec![
                cyl(DVec3::new(x, 0.0, -55.0), Gender::Female, SecKind::Round, 10.0),
                along_x(cyl(DVec3::new(shaft_x, 0.0, -50.0), Gender::Female, SecKind::Round, 10.0)),
            ],
            vec![],
        )
    };
    let shaft = part(
        vec![along_x(cyl(DVec3::new(5.0, 0.0, -50.0), Gender::Male, SecKind::Axle, d - 10.0))],
        vec![bevel("a", DVec3::new(15.0, 0.0, -50.0), DVec3::X), bevel("b", DVec3::new(d - 15.0, 0.0, -50.0), DVec3::X)],
    );
    let plate = part(vec![along_x(cyl(DVec3::new(45.0, 0.0, -50.0), Gender::Female, SecKind::Round, 10.0))], vec![]);
    vec![frame, crank(0.0, 0.0, -65.0), crank(d, skew, -35.0), coupler, toggle(0.0, 20.0), toggle(d, d - 30.0), shaft, plate]
}

#[test]
fn a_shaft_held_by_toggles_on_two_cranks_drives_them_round_a_parallelogram() {
    // Nothing pushes the toggles or the shaft along the crank axles, so they stay put. The plate
    // hanging on the shaft must not make the shaft slide to keep it still. Each mesh has an exact
    // carrier: the toggle on that crank's axle, which also holds the shaft (through the loop joint
    // for the far toggle). And passing the change points (cranks in line with the coupler) twice a
    // turn, with the parallelogram a hair off, does not count as binding.
    let parts = toggle_shaft_parallelogram(1e-3);
    let mut m = mech(&parts);
    let g = build(&parts);
    assert_eq!(g.meshes.len(), 2, "both bevel pairs mesh");
    assert!(m.couplings.iter().all(|c| c.carrier_exact), "exact carriers: {:?}", m.couplings.iter().map(|c| c.carrier).collect::<Vec<_>>());
    let (c0, c1, coupler) = (body(&m, 1), body(&m, 2), body(&m, 3));
    let slides: Vec<usize> = m.bodies.iter().filter_map(|b| b.slide_coord).collect();
    assert!(!slides.is_empty(), "the toggles may slide on the crank axles");
    m.set_driver(c0, 4.0);
    let isl = m.island_of[m.bodies[c0 as usize].coord.unwrap()];
    for step in 1..=360 {
        m.step(1.0 / 240.0);
        assert_eq!(m.islands[isl].state, IslandState::Moving, "step {step}: residual {}", m.islands[isl].velocity_residual);
        for &k in &slides {
            assert!(m.q[k].abs() < 0.1, "step {step}: slide {k} moved {} LDU", m.q[k]);
        }
    }
    // 1.5 s at 4 rad/s (past both change points): both cranks turn alike, the coupler stays level.
    let q = |b: u32| m.q[m.bodies[b as usize].coord.unwrap()];
    let w = |b: u32| m.angular_velocity(b);
    assert!((w(c0) - w(c1)).length() < 1e-3, "{:?} vs {:?}", w(c0), w(c1));
    assert!(q(c0) > 5.9, "crank 0 turned {}", q(c0));
    let rot = m.poses[coupler as usize].matrix3;
    assert!((rot - glam::DMat3::IDENTITY).abs_diff_eq(glam::DMat3::ZERO, 1e-3), "the coupler stays level: {rot:?}");
    let pin = DVec3::new(0.0, 20.0, 10.0);
    let (carried, on_crank) = (m.poses[coupler as usize].transform_point3(pin), m.poses[c0 as usize].transform_point3(pin));
    assert!(carried.distance(on_crank) < 1e-3, "and goes round on the crank pin: {carried:?} vs {on_crank:?}");
}

#[test]
fn rigid_triangle_binds() {
    // Two bars pinned to the frame at A and D and to each other at C: a rigid triangle.
    let frame = bar(&[], &[(0.0, 0.0, -30.0), (60.0, 0.0, -30.0)]);
    let bar1 = bar(&[(0.0, 0.0, -30.0)], &[(30.0, 40.0, -10.0)]);
    let bar2 = bar(&[(60.0, 0.0, -30.0), (30.0, 40.0, -10.0)], &[]);
    let parts = [frame, bar1, bar2];
    let mut m = mech(&parts);
    let b1 = body(&m, 1);
    let isl = m.island_of[m.bodies[b1 as usize].coord.unwrap()];
    assert_eq!(m.islands[isl].free_dof, 0);
    assert_eq!(m.islands[isl].state, IslandState::Idle, "an undriven truss is not a problem");
    m.set_driver(b1, 1.0);
    m.step(0.1);
    assert_eq!(m.islands[isl].state, IslandState::Bound);
    assert!(m.q.iter().all(|&q| q == 0.0), "nothing moves");
}

#[test]
fn crank_slider_follows_closed_form() {
    // Crank r = 20 about the origin (Z), rod L = 90, slider on two axles along X at y = ±20.
    let (r, l) = (20.0f64, 90.0f64);
    let cx = (l * l - r * r).sqrt();
    let guide = |y: f64| Conn { axis: DVec3::X, ..cyl(DVec3::new(-50.0, y, 40.0), Gender::Male, SecKind::Axle, 300.0) };
    let frame = part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0), guide(20.0), guide(-20.0)], vec![]);
    let crank = bar(&[(0.0, 0.0, -30.0)], &[(0.0, r, -10.0)]);
    let rod = bar(&[(0.0, r, -10.0)], &[(cx, 0.0, 10.0)]);
    let rail = |y: f64| Conn { axis: DVec3::X, ..cyl(DVec3::new(cx - 10.0, y, 40.0), Gender::Female, SecKind::Round, 20.0) };
    let slider = part(vec![cyl(DVec3::new(cx, 0.0, 10.0), Gender::Male, SecKind::Round, 20.0), rail(20.0), rail(-20.0)], vec![]);
    let parts = [frame, crank, rod, slider];
    let mut m = mech(&parts);
    let (bc, bs) = (body(&m, 1), body(&m, 3));
    assert!(m.bodies[bs as usize].slide.is_some() && m.bodies[bs as usize].coord.is_some(), "the slider gets a slide coordinate");
    let isl = m.island_of[m.bodies[bc as usize].coord.unwrap()];
    assert_eq!(m.islands[isl].free_dof, 1, "a crank-slider has one degree of freedom");
    m.set_driver(bc, 1.0);
    let sign = m.bodies[bc as usize].axis.unwrap().dir.z.signum();
    let c0 = DVec3::new(cx, 0.0, 10.0);
    for step in 1..=1508 {
        m.step(1.0 / 240.0);
        assert_eq!(m.islands[isl].state, IslandState::Moving, "step {step}");
        if step % 60 == 0 {
            let phi = std::f64::consts::FRAC_PI_2 + sign * m.t;
            let x_expect = r * phi.dcos() + (l * l - (r * phi.dsin()).powi(2)).sqrt();
            let c = m.poses[bs as usize].transform_point3(c0);
            assert!(c.y.abs() < 1e-6 && (c.z - 10.0).abs() < 1e-6, "slider stays on its rails: {c:?}");
            assert!((c.x - x_expect).abs() < 1e-4, "slider matches closed form at step {step}: {} vs {x_expect}", c.x);
        }
    }
}

#[test]
fn slides_off_a_loop_stay_locked() {
    // A beam on two axles with nothing pushing it: it rides with the frame, no coordinate.
    let guide = |y: f64| Conn { axis: DVec3::X, ..cyl(DVec3::new(-50.0, y, 0.0), Gender::Male, SecKind::Axle, 300.0) };
    let rail = |y: f64| Conn { axis: DVec3::X, ..cyl(DVec3::new(0.0, y, 0.0), Gender::Female, SecKind::Round, 20.0) };
    let parts = [part(vec![guide(20.0), guide(-20.0)], vec![]), part(vec![rail(20.0), rail(-20.0)], vec![])];
    let m = mech(&parts);
    let b = body(&m, 1);
    assert_ne!(b, body(&m, 0));
    assert!(m.bodies[b as usize].slide.is_some());
    assert_eq!(m.bodies[b as usize].coord, None);
    assert_eq!(m.coord_count(), 0);
}

#[test]
fn crank_pushes_a_sleeve_along_an_axle() {
    // A crank (r 20, about Z at the origin) and a rod (L 60) push a sleeve along a fixed axle on
    // the X axis. The sleeve's only joint to the frame is an axle in its round hole, so it must
    // turn and slide on the axle: a cylindrical joint.
    let (r, l) = (20.0f64, 60.0f64);
    let cx = (l * l - r * r).sqrt();
    let frame = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0),
            Conn { axis: DVec3::X, ..cyl(DVec3::new(-100.0, 0.0, 40.0), Gender::Male, SecKind::Axle, 300.0) },
        ],
        vec![],
    );
    let crank = bar(&[(0.0, 0.0, -30.0)], &[(0.0, r, -10.0)]);
    let rod = bar(&[(0.0, r, -10.0)], &[(cx, 0.0, 10.0)]);
    let sleeve = part(
        vec![
            cyl(DVec3::new(cx, 0.0, 10.0), Gender::Male, SecKind::Round, 20.0),
            Conn { axis: DVec3::X, ..cyl(DVec3::new(cx - 10.0, 0.0, 40.0), Gender::Female, SecKind::Round, 20.0) },
        ],
        vec![],
    );
    let parts = [frame, crank, rod, sleeve];
    let mut m = mech(&parts);
    let (bc, bs) = (body(&m, 1), body(&m, 3));
    m.set_driver(bc, 1.0);
    let sign = m.bodies[bc as usize].axis.unwrap().dir.z.signum();
    let c0 = DVec3::new(cx, 0.0, 10.0);
    for step in 1..=720 {
        m.step(1.0 / 240.0);
        let isl = m.island_of[m.bodies[bc as usize].coord.unwrap()];
        assert_eq!(m.islands[isl].state, IslandState::Moving, "step {step}");
    }
    let phi = std::f64::consts::FRAC_PI_2 + sign * m.t;
    let x_expect = r * phi.dcos() + (l * l - (r * phi.dsin()).powi(2)).sqrt();
    // The pin point on the sleeve: on the axle line's plane it follows the slider formula (the
    // sleeve may also turn about the axle, which moves the pin around it at radius 30).
    let c = m.poses[bs as usize].transform_point3(c0);
    assert!((c.x - x_expect).abs() < 1e-3, "sleeve slides as a crank-slider: {} vs {x_expect}", c.x);
}

/// A shaft leaving a universal-joint cross at `center` along `out`, turning in a bearing of the
/// frame part `bearings`: returns the shaft part and pushes the bearing hole.
fn cardan_shaft(center: DVec3, out: DVec3, yoke: DVec3, bearings: &mut Vec<Conn>) -> PartInst {
    let axle = Conn { axis: out, ..cyl(center + out * 10.0, Gender::Male, SecKind::Axle, 40.0) };
    bearings.push(Conn { axis: out, ..cyl(center + out * 20.0, Gender::Female, SecKind::Round, 20.0) });
    part(vec![axle], vec![FeatureR::UJoint { id: "u".into(), center, axis: out, yoke }])
}

/// Drives part 1 at 1 rad/s for one turn; returns |ω_out| / |ω_in| per step (`out` = part index).
fn cardan_ratios(parts: &[PartInst], out: u32) -> Vec<f64> {
    let mut m = mech(parts);
    let (bi, bo) = (body(&m, 1), body(&m, out));
    assert!(m.closures.iter().any(|c| matches!(c.kind, crate::ClosureKind::Cardan { .. })), "a Cardan joint");
    assert!(m.ujoint_fallbacks.is_empty());
    m.set_driver(bi, 1.0);
    (0..1508)
        .map(|step| {
            m.step(1.0 / 240.0);
            let isl = m.island_of[m.bodies[bi as usize].coord.unwrap()];
            assert_eq!(m.islands[isl].state, IslandState::Moving, "step {step}");
            m.angular_velocity(bo).length() / m.angular_velocity(bi).length()
        })
        .collect()
}

#[test]
fn cardan_joint_ripples_by_the_shaft_angle() {
    let beta = 30f64.to_radians();
    let b = DVec3::new(beta.dcos(), beta.dsin(), 0.0);
    let mut holes = Vec::new();
    let input = cardan_shaft(DVec3::ZERO, -DVec3::X, DVec3::Z, &mut holes);
    let output = cardan_shaft(DVec3::ZERO, b, DVec3::new(-beta.dsin(), beta.dcos(), 0.0), &mut holes);
    let parts = [part(holes, vec![]), input, output];
    let r = cardan_ratios(&parts, 2);
    let (lo, hi) = r.iter().fold((f64::MAX, 0.0f64), |(lo, hi), &x| (lo.min(x), hi.max(x)));
    // A single Cardan joint: ω_out/ω_in swings between cos β and 1/cos β twice per turn.
    assert!((lo - beta.dcos()).abs() < 1e-3, "min ratio {lo}");
    assert!((hi - 1.0 / beta.dcos()).abs() < 1e-3, "max ratio {hi}");
}

#[test]
fn straight_cardan_joint_is_one_to_one() {
    let mut holes = Vec::new();
    let input = cardan_shaft(DVec3::ZERO, -DVec3::X, DVec3::Z, &mut holes);
    let output = cardan_shaft(DVec3::ZERO, DVec3::X, DVec3::Y, &mut holes);
    let parts = [part(holes, vec![]), input, output];
    assert!(cardan_ratios(&parts, 2).iter().all(|r| (r - 1.0).abs() < 1e-9));
}

#[test]
fn double_cardan_in_z_arrangement_is_constant_velocity() {
    // Input along -X at the origin, a 100 LDU intermediate shaft bent by β, output along +X.
    // The intermediate shaft's two forks are in phase, so the ripples cancel.
    let beta = 25f64.to_radians();
    let b = DVec3::new(beta.dcos(), beta.dsin(), 0.0);
    let (c1, c2) = (DVec3::ZERO, b * 100.0);
    let in_plane = DVec3::new(-beta.dsin(), beta.dcos(), 0.0);
    let mut holes = Vec::new();
    let input = cardan_shaft(c1, -DVec3::X, DVec3::Z, &mut holes);
    let output = cardan_shaft(c2, DVec3::X, DVec3::Z, &mut holes);
    let middle = part(
        vec![],
        vec![
            FeatureR::UJoint { id: "u1".into(), center: c1, axis: b, yoke: in_plane },
            FeatureR::UJoint { id: "u2".into(), center: c2, axis: -b, yoke: in_plane },
        ],
    );
    let parts = [part(holes, vec![]), input, output, middle];
    let r = cardan_ratios(&parts, 2);
    assert!(r.iter().all(|x| (x - 1.0).abs() < 1e-6), "worst {:?}", r.iter().map(|x| (x - 1.0).abs()).fold(0.0, f64::max));
}

/// A frame shaft along -X driving, through a universal joint at the origin, a shaft along +X
/// whose only bearing is in an arm hinged to the frame (a ramp resting on the joint). The input
/// shaft runs `off` beside the cross's centre, as parts placed with a little slop do. Parts:
/// frame 0, input 1, output 2, arm 3.
fn arm_on_a_universal_joint(off: f64) -> Vec<PartInst> {
    let hinge = DVec3::new(80.0, -60.0, 0.0);
    let mut holes = Vec::new();
    let shift = DVec3::Y * off;
    let mut input = cardan_shaft(shift, -DVec3::X, DVec3::Z, &mut holes);
    input.data = Arc::new(ResolvedPart {
        features: vec![FeatureR::UJoint { id: "u".into(), center: DVec3::ZERO, axis: -DVec3::X, yoke: DVec3::Z }],
        ..(*input.data).clone()
    });
    let mut arm_holes = Vec::new();
    let output = cardan_shaft(DVec3::ZERO, DVec3::X, DVec3::Y, &mut arm_holes);
    holes.push(cyl(hinge - DVec3::Z * 10.0, Gender::Female, SecKind::Round, 20.0));
    arm_holes.push(cyl(hinge - DVec3::Z * 10.0, Gender::Male, SecKind::Round, 20.0));
    vec![part(holes, vec![]), input, output, part(arm_holes, vec![])]
}

#[test]
fn a_universal_joint_holds_its_ends_together() {
    for off in [0.0, 0.6] {
        // Turning the input shaft turns the output, and the arm stays where it is.
        let mut m = mech(&arm_on_a_universal_joint(off));
        let (input, output, arm) = (body(&m, 1), body(&m, 2), body(&m, 3));
        assert!(m.closures.iter().any(|c| matches!(c.kind, crate::ClosureKind::Cardan { .. })), "a Cardan joint");
        m.set_driver(input, 1.0);
        for step in 0..1508 {
            m.step(1.0 / 240.0);
            let isl = m.island_of[m.bodies[input as usize].coord.unwrap()];
            assert_eq!(m.islands[isl].state, IslandState::Moving, "off {off}, step {step}");
        }
        assert!((m.angular_velocity(output).length() - 1.0).abs() < 1e-6, "off {off}");
        assert!(m.q[m.bodies[arm as usize].coord.unwrap()].abs() < 1e-6, "off {off}: the arm stays");

        // The arm cannot be turned off the joint.
        let mut m = mech(&arm_on_a_universal_joint(off));
        let arm = body(&m, 3);
        m.set_driver(arm, 1.0);
        for _ in 0..240 {
            m.step(1.0 / 240.0);
        }
        let turned = m.q[m.bodies[arm as usize].coord.unwrap()];
        assert!(turned.abs() < 0.02, "off {off}: held by the joint, turned {turned} rad");
    }
}

/// A crank-slider (crank 20, rod 90) whose slider rides on two guide axles along X that end at
/// `guide_end` (x); the slider's round holes span x = cx − 10..cx + 10.
fn crank_slider_on_guides(guide_end: f64) -> (Vec<PartInst>, f64) {
    let (r, l) = (20.0f64, 90.0f64);
    let cx = (l * l - r * r).sqrt();
    let len = guide_end + 50.0;
    let guide = |y: f64| Conn { axis: DVec3::X, ..cyl(DVec3::new(-50.0, y, 40.0), Gender::Male, SecKind::Axle, len) };
    let frame = part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0), guide(20.0), guide(-20.0)], vec![]);
    let crank = bar(&[(0.0, 0.0, -30.0)], &[(0.0, r, -10.0)]);
    let rod = bar(&[(0.0, r, -10.0)], &[(cx, 0.0, 10.0)]);
    let rail = |y: f64| Conn { axis: DVec3::X, ..cyl(DVec3::new(cx - 10.0, y, 40.0), Gender::Female, SecKind::Round, 20.0) };
    let slider = part(vec![cyl(DVec3::new(cx, 0.0, 10.0), Gender::Male, SecKind::Round, 20.0), rail(20.0), rail(-20.0)], vec![]);
    (vec![frame, crank, rod, slider], cx)
}

#[test]
fn slide_travel_comes_from_axle_engagement() {
    // Guides end 5 LDU past the slider: it may move +14 (keeping 1 LDU on the axles) and back
    // until its far end reaches the guide start at x = −50.
    let (parts, cx) = crank_slider_on_guides(0.0 + 87.749_643_873_921_2 + 5.0);
    let m = mech(&parts);
    let bs = body(&m, 3);
    let l = m.limits.iter().find(|l| l.body == bs).expect("the slider has a travel limit");
    assert_eq!(l.source, (crate::LimitSource::Engagement, crate::LimitSource::Engagement));
    assert!((l.hi - 14.0).abs() < 1e-6, "hi {}", l.hi);
    assert!((l.lo - (-50.0 - (cx + 10.0) + 1.0)).abs() < 1e-6, "lo {}", l.lo);
}

#[test]
fn crank_slider_stops_at_the_end_of_its_guides() {
    // Full crank travel needs +22.3 LDU; the guides allow +14, so the train stops at the limit.
    let (parts, cx) = crank_slider_on_guides(87.749_643_873_921_2 + 5.0);
    let mut m = mech(&parts);
    let (bc, bs) = (body(&m, 1), body(&m, 3));
    m.set_driver(bc, 1.0);
    let isl = m.island_of[m.bodies[bc as usize].coord.unwrap()];
    let c0 = DVec3::new(cx, 0.0, 10.0);
    let mut stopped = false;
    for _ in 0..1508 {
        m.step(1.0 / 240.0);
        let x = m.poses[bs as usize].transform_point3(c0).x - cx;
        assert!(x <= 14.0 + 1e-6, "the slider never passes the end of its guides: {x}");
        if m.islands[isl].state == IslandState::AtLimit {
            stopped = true;
            assert!((x - 14.0).abs() < 1e-3, "stops on the limit, at {x}");
            assert_eq!(m.islands[isl].at_limit.len(), 1);
            break;
        }
        assert_eq!(m.islands[isl].state, IslandState::Moving);
    }
    assert!(stopped, "the train reaches the limit within one crank turn");
}

#[test]
fn overridden_crank_angle_stops_the_train() {
    let (parts, _) = crank_slider_on_guides(400.0);
    let mut m = mech(&parts);
    let bc = body(&m, 1);
    let k = m.bodies[bc as usize].coord.unwrap();
    m.set_coord_limit(k, Some((-0.5, 0.5)), crate::LimitSource::Override);
    m.set_driver(bc, 1.0);
    let isl = m.island_of[k];
    for _ in 0..600 {
        m.step(1.0 / 240.0);
    }
    assert_eq!(m.islands[isl].state, IslandState::AtLimit);
    assert!((m.q[k] - 0.5).abs() < 1e-9, "the crank holds at its limit: {}", m.q[k]);
    // Reversing the driver moves it away from the limit again.
    m.set_driver(bc, -1.0);
    m.step(1.0 / 240.0);
    assert_eq!(m.islands[isl].state, IslandState::Moving);
    assert!(m.q[k] < 0.5);
}

/// The sleeve setup of `crank_pushes_a_sleeve_along_an_axle`, with the frame's axle ending at
/// `axle_end` (x) and optional `JointLimit` data on the sleeve's hole.
fn sleeve_on_axle(axle_end: f64, insert: Option<(f64, f64)>) -> (Vec<PartInst>, f64) {
    let (r, l) = (20.0f64, 60.0f64);
    let cx = (l * l - r * r).sqrt();
    let frame = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0),
            Conn { axis: DVec3::X, ..cyl(DVec3::new(-100.0, 0.0, 40.0), Gender::Male, SecKind::Axle, axle_end + 100.0) },
        ],
        vec![],
    );
    let crank = bar(&[(0.0, 0.0, -30.0)], &[(0.0, r, -10.0)]);
    let rod = bar(&[(0.0, r, -10.0)], &[(cx, 0.0, 10.0)]);
    let hole = Conn { id: "sleeve".into(), axis: DVec3::X, ..cyl(DVec3::new(cx - 10.0, 0.0, 40.0), Gender::Female, SecKind::Round, 20.0) };
    let features = insert.map(|insert| FeatureR::JointLimit { id: "stroke".into(), conn: "sleeve".into(), insert }).into_iter().collect();
    let sleeve = part(vec![cyl(DVec3::new(cx, 0.0, 10.0), Gender::Male, SecKind::Round, 20.0), hole], features);
    (vec![frame, crank, rod, sleeve], cx)
}

#[test]
fn sleeve_stops_at_the_end_of_its_axle() {
    // The sleeve slides inside a cylindrical loop joint; its axle ends 5 LDU past the sleeve.
    let (parts, cx) = sleeve_on_axle(56.568_542_494_923_8 + 5.0, None);
    let mut m = mech(&parts);
    let (bc, bs) = (body(&m, 1), body(&m, 3));
    let l = *m.limits.iter().find(|l| l.body == bs).expect("the sleeve's slide is limited");
    assert!(matches!(l.on, crate::LimitOn::Closure(_)), "the limit sits on the loop joint");
    assert!((l.hi - 14.0).abs() < 1e-6, "hi {}", l.hi);
    m.set_driver(bc, 1.0);
    let isl = m.island_of[m.bodies[bc as usize].coord.unwrap()];
    let c0 = DVec3::new(cx, 0.0, 10.0);
    for _ in 0..1508 {
        m.step(1.0 / 240.0);
        let x = m.poses[bs as usize].transform_point3(c0).x - cx;
        assert!(x <= 14.0 + 1e-3, "the sleeve stays on its axle: {x}");
        if m.islands[isl].state == IslandState::AtLimit {
            assert!((x - 14.0).abs() < 1e-2, "stops at the axle end, at {x}");
            return;
        }
    }
    panic!("the train should stop at the end of the axle");
}

#[test]
fn joint_limit_data_narrows_the_travel() {
    // The sleeve's 20 LDU hole sits flush with the end of the axle; its stroke data asks for at
    // least 12 LDU of engagement, so it may slide 8 LDU off towards the end (the other way the
    // axle is long and only the axle's start limits it).
    let (parts, cx) = sleeve_on_axle(56.568_542_494_923_8 + 10.0, Some((12.0, 20.0)));
    let m = mech(&parts);
    let bs = body(&m, 3);
    let l = m.limits.iter().find(|l| l.body == bs).expect("limited");
    assert_eq!(l.source, (crate::LimitSource::Data, crate::LimitSource::Data));
    assert!((l.hi - 8.0).abs() < 1e-6, "hi {}", l.hi);
    assert!((l.lo - (-100.0 + 12.0 - (cx + 10.0))).abs() < 1e-6, "lo {}", l.lo);
}

#[test]
fn a_bush_on_the_axle_stops_the_sleeve() {
    // The sleeve's axle runs on, but a bush sits on it 5 LDU past the sleeve (x = cx + 15..+25):
    // the sleeve stops against it (pressing in by the play), and the other way only the axle's
    // start limits it.
    let (mut parts, cx) = sleeve_on_axle(400.0, None);
    parts.push(part(vec![Conn { axis: DVec3::X, ..cyl(DVec3::new(cx + 15.0, 0.0, 40.0), Gender::Female, SecKind::Axle, 10.0) }], vec![]));
    let mut m = mech(&parts);
    let (bc, bs) = (body(&m, 1), body(&m, 3));
    assert_eq!(body(&m, 4), body(&m, 0), "the bush is held on the frame's axle");
    let l = *m.limits.iter().find(|l| l.body == bs).expect("the sleeve's slide is limited");
    assert!((l.hi - (5.0 + crate::limits::PLAY)).abs() < 1e-6, "hi {}", l.hi);
    assert!((l.lo - (-100.0 + 1.0 - (cx + 10.0))).abs() < 1e-6, "lo {}", l.lo);
    assert_eq!(l.source, (crate::LimitSource::Engagement, crate::LimitSource::Blocked));
    m.set_driver(bc, 1.0);
    let isl = m.island_of[m.bodies[bc as usize].coord.unwrap()];
    let c0 = DVec3::new(cx, 0.0, 10.0);
    for _ in 0..1508 {
        m.step(1.0 / 240.0);
        let x = m.poses[bs as usize].transform_point3(c0).x - cx;
        assert!(x <= 5.0 + crate::limits::PLAY + 1e-3, "the sleeve never passes the bush: {x}");
        if m.islands[isl].state == IslandState::AtLimit {
            assert!((x - 5.0 - crate::limits::PLAY).abs() < 1e-2, "stops at the bush, at {x}");
            return;
        }
    }
    panic!("the train should stop at the bush");
}

#[test]
fn an_axle_stops_at_the_end_of_the_next_axle_in_its_hole() {
    // The crank-slider's sleeve carries an axle (x = cx − 10..cx + 10) that slides in a long
    // round hole of the frame; a stub axle turns in the same hole from x = cx + 15. The sliding
    // axle stops when its end meets the stub's.
    let (r, l) = (20.0f64, 60.0f64);
    let cx = (l * l - r * r).sqrt();
    let frame = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0),
            Conn { axis: DVec3::X, ..cyl(DVec3::new(-100.0, 0.0, 40.0), Gender::Female, SecKind::Round, 500.0) },
        ],
        vec![],
    );
    let crank = bar(&[(0.0, 0.0, -30.0)], &[(0.0, r, -10.0)]);
    let rod = bar(&[(0.0, r, -10.0)], &[(cx, 0.0, 10.0)]);
    let axle = |x: f64| Conn { axis: DVec3::X, ..cyl(DVec3::new(x, 0.0, 40.0), Gender::Male, SecKind::Axle, 20.0) };
    let sleeve = part(vec![cyl(DVec3::new(cx, 0.0, 10.0), Gender::Male, SecKind::Round, 20.0), axle(cx - 10.0)], vec![]);
    let stub = part(vec![axle(cx + 15.0)], vec![]);
    let parts = [frame, crank, rod, sleeve, stub];
    let m = mech(&parts);
    let (bs, bt) = (body(&m, 3), body(&m, 4));
    assert_eq!(m.bodies[bt as usize].parent, Some(body(&m, 0)), "the stub turns in the frame");
    let l = m.limits.iter().find(|l| l.body == bs).expect("the sleeve's slide is limited");
    assert!((l.hi - (5.0 + crate::limits::PLAY)).abs() < 1e-6, "hi {}", l.hi);
    assert_eq!(l.source.1, crate::LimitSource::Blocked);
    assert!((l.lo - (-100.0 + 1.0 - (cx + 10.0))).abs() < 1e-6, "lo {}", l.lo);
}

#[test]
fn a_part_dangling_from_a_crank_pin_stays_level() {
    // Crank r = 20 about Z at the origin; a plate hangs on its pin by one round hole and touches
    // nothing else. Gravity and guides would keep it level: it should translate, not turn.
    let r = 20.0;
    let frame = part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0)], vec![]);
    let crank = bar(&[(0.0, 0.0, -30.0)], &[(0.0, r, -10.0)]);
    let plate = bar(&[(0.0, r, -10.0)], &[]);
    let parts = [frame, crank, plate];
    let mut m = mech(&parts);
    let (bc, bp) = (body(&m, 1), body(&m, 2));
    m.set_driver(bc, 1.0);
    for _ in 0..377 {
        m.step(1.0 / 240.0);
    }
    let rot = m.poses[bp as usize].matrix3;
    assert!((rot - glam::DMat3::IDENTITY).abs_diff_eq(glam::DMat3::ZERO, 1e-6), "the plate keeps its orientation: {rot:?}");
    let pin = m.poses[bc as usize].transform_point3(DVec3::new(0.0, r, 0.0));
    let carried = m.poses[bp as usize].transform_point3(DVec3::new(0.0, r, 0.0));
    assert!(pin.distance(carried) < 1e-6, "and stays on the crank pin");
    assert!((pin - DVec3::new(0.0, r, 0.0)).length() > 10.0, "the crank has turned");
}

/// A turntable turning about Z in the frame; 40 and 80 out on it, two axles turn in long round
/// holes along X, joined by a link riding on both, which puts them on a loop: their slides are
/// coordinates. Returns the mechanism, the turntable's body and the first axle's.
fn axles_on_a_turntable() -> (Mechanism, u32, u32) {
    let x = |c: Conn| Conn { axis: DVec3::X, ..c };
    let frame = part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0)], vec![]);
    let table = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Axle, 40.0),
            x(cyl(DVec3::new(-50.0, 40.0, 20.0), Gender::Female, SecKind::Round, 60.0)),
            x(cyl(DVec3::new(-50.0, 80.0, 20.0), Gender::Female, SecKind::Round, 60.0)),
        ],
        vec![],
    );
    let axle = |y: f64| part(vec![x(cyl(DVec3::new(-10.0, y, 20.0), Gender::Male, SecKind::Axle, 40.0))], vec![]);
    // The link: round holes on both axles' ends.
    let link = part(
        vec![
            x(cyl(DVec3::new(15.0, 40.0, 20.0), Gender::Female, SecKind::Round, 15.0)),
            x(cyl(DVec3::new(15.0, 80.0, 20.0), Gender::Female, SecKind::Round, 15.0)),
        ],
        vec![],
    );
    let parts = [frame, table, axle(40.0), link, axle(80.0)];
    let m = mech(&parts);
    let (bt, ba) = (body(&m, 1), body(&m, 2));
    (m, bt, ba)
}

#[test]
fn a_driven_axle_on_a_turntable_stays_put_in_its_hole() {
    // The first axle is driven by its own motor, so it is another island than the turntable. The
    // turntable sweeps it along X: its slide must not run to cancel that (it ran into its end stop
    // and froze the axle's motor, the 8094 arm's while the base turned).
    let (mut m, bt, ba) = axles_on_a_turntable();
    let slide = m.bodies[ba as usize].slide_coord.expect("the axle slides in its hole");
    let turn = m.bodies[ba as usize].coord.expect("and turns in it");
    m.set_driver(bt, 1.0);
    m.set_driver(ba, 2.0);
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    assert!(m.q[slide].abs() < 1e-6, "the axle stayed where it was in its hole: slid {}", m.q[slide]);
    assert!((m.q[turn].abs() - 2.0).abs() < 1e-3, "and turned at its own speed: {}", m.q[turn]);
}

#[test]
fn a_value_resting_on_its_stop_and_pushed_past_does_not_freeze_its_island() {
    // The axle's slide rests on its end stop; a step turns the axle and something else (another
    // island's slide on a shared loop, in the 8094 arm) pushes the slide a hair past the stop.
    // The step goes through and the slide is put back on the stop: shortening the step to land
    // on the stop gave 0 every step, and the axle's motor never turned again.
    let (mut m, _, ba) = axles_on_a_turntable();
    let slide = m.bodies[ba as usize].slide_coord.expect("the axle slides in its hole");
    let turn = m.bodies[ba as usize].coord.expect("and turns in it");
    let li = m.limits.iter().position(|l| l.on == crate::LimitOn::Coord(slide)).expect("the slide has an end stop");
    let hi = m.limits[li].hi;
    m.set_driver(ba, 2.0);
    m.step(1.0 / 240.0);
    let ii = m.island_of[turn];
    assert_eq!(m.islands[ii].state, IslandState::Moving);
    m.q[slide] = hi;
    m.update_poses();
    let before = m.q.clone();
    let values_before: Vec<f64> = (0..m.limits.len()).map(|l| m.limit_value(l)).collect();
    m.q[turn] += 0.1;
    m.q[slide] = hi + 0.05;
    m.update_poses();
    m.stop_at_limits(&before, &values_before);
    assert!((m.q[turn] - before[turn] - 0.1).abs() < 1e-9, "the axle turned on: {}", m.q[turn] - before[turn]);
    assert!((m.q[slide] - hi).abs() < 1e-9, "and its slide is back on the stop: {}", m.q[slide]);
}

/// A motor housing (output at the origin, round hole on the 24T shaft at x = 40) and a bracket
/// that holds both shafts and is pinned to the frame at (40, −40).
fn hung_motor(housing_on_shaft: bool) -> Vec<PartInst> {
    let frame = part(
        vec![
            cyl(DVec3::new(40.0, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0),
            cyl(DVec3::new(40.0, -40.0, -30.0), Gender::Female, SecKind::Round, 20.0),
        ],
        vec![],
    );
    let shaft24 =
        part(vec![cyl(DVec3::new(40.0, 0.0, -30.0), Gender::Male, SecKind::Axle, 70.0)], vec![gear_feat(24, DVec3::new(40.0, 0.0, 0.0))]);
    let output = part(vec![cyl(DVec3::new(0.0, 0.0, -5.0), Gender::Male, SecKind::Axle, 45.0)], vec![gear_feat(8, DVec3::ZERO)]);
    let bracket = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, 10.0), Gender::Female, SecKind::Round, 10.0),
            cyl(DVec3::new(40.0, 0.0, 10.0), Gender::Female, SecKind::Round, 10.0),
            cyl(DVec3::new(40.0, -40.0, -30.0), Gender::Male, SecKind::Axle, 50.0),
        ],
        vec![],
    );
    let mut out_hole = cyl(DVec3::new(0.0, 0.0, 25.0), Gender::Female, SecKind::Axle, 10.0);
    out_hole.spins = true;
    let mut conns = vec![out_hole];
    if housing_on_shaft {
        conns.push(cyl(DVec3::new(40.0, 0.0, 25.0), Gender::Female, SecKind::Round, 10.0));
    }
    let housing = part(
        conns,
        vec![FeatureR::Motor {
            id: "motor".into(),
            model: "pf_m".into(),
            outputs: vec![DVec3::new(0.0, 0.0, 30.0)],
            rpm: 60.0 / std::f64::consts::TAU,
            rotor: None,
        }],
    );
    vec![frame, shaft24, output, bracket, housing]
}

#[test]
fn a_motor_drives_its_output_against_its_housing() {
    // The housing hangs on the 24T shaft and the output, and the bracket holds both shafts: the
    // output turns at 1 rad/s against the housing, the 24T at −1/3, and housing and bracket stay
    // put instead of orbiting the 24T.
    let parts = hung_motor(true);
    let mut m = mech(&parts);
    let (b24, bout, bbr, bh) = (body(&m, 1), body(&m, 2), body(&m, 3), body(&m, 4));
    assert_eq!(m.motors.len(), 1);
    assert_eq!((m.motors[0].housing, m.motors[0].output), (bh, bout));
    assert_eq!(m.run_motors(), 1);
    m.step(0.1);
    let w = |b: u32| m.angular_velocity(b);
    assert!((w(bout).z.abs() - 1.0).abs() < 1e-6, "{:?}", w(bout));
    assert!((w(b24).z + w(bout).z / 3.0).abs() < 1e-6, "{:?} {:?}", w(b24), w(bout));
    assert!(w(bh).length() < 1e-6 && w(bbr).length() < 1e-6, "{:?} {:?}", w(bh), w(bbr));
}

#[test]
fn a_motor_hanging_on_its_output_alone_is_held_still() {
    // The housing touches nothing but its output (unmodelled mounting): it is held, not spun.
    let parts = hung_motor(false);
    let mut m = mech(&parts);
    let (b24, bout, bh) = (body(&m, 1), body(&m, 2), body(&m, 4));
    assert_eq!(m.run_motors(), 1);
    m.step(0.1);
    let w = |b: u32| m.angular_velocity(b);
    assert!((w(bout).z.abs() - 1.0).abs() < 1e-6, "{:?}", w(bout));
    assert!((w(b24).z + w(bout).z / 3.0).abs() < 1e-6);
    assert!(w(bh).length() < 1e-6, "{:?}", w(bh));
}

/// A frame (one round hole for the shaft at `shaft_x`, a peg at x = 40 that holds the motor), a
/// shaft in that hole, and a motor housing on the peg with its output at the origin.
fn motor_on_a_frame(shaft_x: f64, extra_housing: Vec<Conn>) -> Vec<PartInst> {
    let frame = part(
        vec![
            cyl(DVec3::new(shaft_x, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0),
            cyl(DVec3::new(40.0, 0.0, 20.0), Gender::Male, SecKind::Axle, 15.0),
        ],
        vec![],
    );
    let shaft = part(vec![cyl(DVec3::new(shaft_x, 0.0, -30.0), Gender::Male, SecKind::Axle, 65.0)], vec![]);
    let mut out_hole = cyl(DVec3::new(0.0, 0.0, 25.0), Gender::Female, SecKind::Axle, 10.0);
    out_hole.spins = true;
    let mut conns = vec![out_hole, cyl(DVec3::new(40.0, 0.0, 25.0), Gender::Female, SecKind::Axle, 10.0)];
    conns.extend(extra_housing);
    let housing = part(
        conns,
        vec![FeatureR::Motor {
            id: "motor".into(),
            model: "pf_m".into(),
            outputs: vec![DVec3::new(0.0, 0.0, 30.0)],
            rpm: 60.0 / TAU,
            rotor: None,
        }],
    );
    vec![frame, shaft, housing]
}

#[test]
fn an_axle_a_little_off_the_output_axis_is_still_turned_by_the_motor() {
    // The shaft stands 2 LDU off the output's axis (a model placed with some slop): it is in the
    // output all the same, and turns in its own hole, on its own line.
    for off in [0.0, 0.5000001, 2.0] {
        let parts = motor_on_a_frame(off, vec![]);
        let mut m = mech(&parts);
        assert_eq!((m.motors.len(), m.unconnected_motors.len()), (1, 0), "{off} LDU off");
        let shaft = body(&m, 1);
        assert_eq!((m.motors[0].output, m.motors[0].housing), (shaft, m.ground));
        assert_eq!(m.run_motors(), 1);
        m.step(0.1);
        assert!((m.angular_velocity(shaft).z.abs() - 1.0).abs() < 1e-6, "{off} LDU off: {:?}", m.angular_velocity(shaft));
        // About its own line: its centre has not moved.
        let p = DVec3::new(off, 0.0, 0.0);
        assert!(m.poses[shaft as usize].transform_point3(p).distance(p) < 1e-9);
    }
    // Further off than a near miss, it is another hole's axle.
    let m = mech(&motor_on_a_frame(4.0, vec![]));
    assert_eq!((m.motors.len(), m.unconnected_motors.len()), (0, 1));
}

#[test]
fn a_pin_across_the_housing_through_the_output_point_is_not_the_output() {
    // A pin in a hole across the housing whose line passes through the output point (an XL
    // motor's front pin holes): the motor does not turn it. Nothing is in the output.
    let across = |gender, len| Conn { axis: DVec3::X, ..cyl(DVec3::new(-10.0, 0.0, 30.0), gender, SecKind::Round, len) };
    let mut parts = motor_on_a_frame(100.0, vec![across(Gender::Female, 20.0)]);
    parts.push(part(vec![across(Gender::Male, 40.0)], vec![]));
    let m = mech(&parts);
    assert_ne!(body(&m, 3), body(&m, 2), "the pin turns in the housing");
    assert_eq!((m.motors.len(), m.unconnected_motors.len()), (0, 1));
}

#[test]
fn geared_parallel_cranks_pass_their_change_points() {
    // Two 16T cranks (r = 20, pins at +Y) at x = 0 and 80, geared 1:1 through a 16T idler, carry
    // a coupler bar: a parallelogram that is also geared, like a parallel-crank lift. Its change
    // points (cranks along the line of centres) are singular for the loop alone; the gears carry
    // it through. The second crank is tilted by a rounding-sized angle, as model rotations are:
    // that noise must not pull the geared cranks out of phase.
    let r = 20.0;
    let tilt = 1e-6;
    let crank = |x: f64| {
        part(
            vec![
                cyl(DVec3::new(x, 0.0, -30.0), Gender::Male, SecKind::Axle, 40.0),
                cyl(DVec3::new(x, r, 15.0), Gender::Female, SecKind::Round, 10.0),
            ],
            vec![gear_feat(16, DVec3::new(x, 0.0, 0.0))],
        )
    };
    let mut tilted = crank(80.0);
    let pivot = DVec3::new(80.0, 0.0, 0.0);
    tilted.xform = DAffine3::from_translation(pivot) * DAffine3::from_rotation_x(tilt) * DAffine3::from_translation(-pivot);
    let parts = [
        frame(&[(0.0, 0.0), (40.0, 0.0), (80.0, 0.0)]),
        crank(0.0),
        geared_shaft(40.0, 0.0, 16),
        tilted,
        bar(&[(0.0, r, 15.0), (80.0, r, 15.0)], &[]),
    ];
    let mut m = mech(&parts);
    let (c1, c2) = (body(&m, 1), body(&m, 3));
    assert_eq!(m.closures.len(), 1, "one loop");
    assert!(m.set_driver(c1, 1.0));
    let isl = m.island_of[m.bodies[c1 as usize].coord.unwrap()];
    let dt = 1.0 / 120.0;
    // Three turns: six change points.
    for step in 1..=(3.0 * std::f64::consts::TAU / dt) as usize {
        m.step(dt);
        assert_eq!(m.islands[isl].state, IslandState::Moving, "step {step}, crank at {:.3} rad", m.t);
        let angle = |b: u32| {
            let x = m.poses[b as usize].matrix3 * DVec3::X;
            x.y.datan2(x.x)
        };
        let phase = (angle(c2) - angle(c1) + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
        assert!(phase.abs() < 1e-6, "cranks in phase at step {step}: {phase:e}");
        assert!(m.islands[isl].loop_error < 0.01, "step {step}: loop error {}", m.islands[isl].loop_error);
    }
}

/// Sun–target distance in the swing fixtures: with a 40 LDU arm and a 40 LDU mesh, the arm meets
/// a target 45° from the line to it.
const SWING_D: f64 = 40.0 * std::f64::consts::SQRT_2;

/// Arm angle from the line to a target at which the planet is `gap` LDU off mesh (degrees).
fn swing_off(gap: f64) -> f64 {
    ((1600.0 + SWING_D * SWING_D - (40.0 + gap).powi(2)) / (2.0 * 40.0 * SWING_D)).dacos().to_degrees()
}

/// A shaft turning in the frame hole at (x, y) with gears (teeth, z) up to z = 25.
fn tall_shaft(x: f64, y: f64, gears: &[(u32, f64)]) -> PartInst {
    part(
        vec![cyl(DVec3::new(x, y, -30.0), Gender::Male, SecKind::Axle, 55.0)],
        gears.iter().map(|&(t, z)| gear_feat(t, DVec3::new(x, y, z))).collect(),
    )
}

fn at(deg: f64, r: f64) -> (f64, f64) {
    let a = deg.to_radians();
    (r * a.dcos(), r * a.dsin())
}

/// A swing gear: a 12T sun on a shaft in the frame at the origin (part 1), an arm turning on that
/// shaft (part 2) at `arm_deg`, and a 20T planet on a shaft in the arm 40 LDU out (part 3). Each
/// target (part 4…) is a 12T at `SWING_D` and the given angle, with an optional upper gear at
/// z = 20. `pin`: also tie the arm to the frame by a link (a linkage, not a swing).
fn swing_parts(arm_deg: f64, targets: &[(f64, Option<u32>)], pin: bool) -> Vec<PartInst> {
    let (px, py) = at(arm_deg, 40.0);
    let (lx, ly) = at(arm_deg + 180.0, 20.0);
    let (kx, ky) = (lx, ly - 30.0);
    let mut holes: Vec<(f64, f64)> = vec![(0.0, 0.0)];
    holes.extend(targets.iter().map(|&(deg, _)| at(deg, SWING_D)));
    if pin {
        holes.push((kx, ky));
    }
    let mut arm_holes = vec![(0.0, 0.0), (px, py)];
    if pin {
        arm_holes.push((lx, ly));
    }
    let arm = part(arm_holes.iter().map(|&(x, y)| cyl(DVec3::new(x, y, 4.0), Gender::Female, SecKind::Round, 6.0)).collect(), vec![]);
    let planet = part(vec![cyl(DVec3::new(px, py, -5.0), Gender::Male, SecKind::Axle, 15.0)], vec![gear_feat(20, DVec3::new(px, py, 0.0))]);
    let mut parts = vec![frame(&holes), tall_shaft(0.0, 0.0, &[(12, 0.0)]), arm, planet];
    for &(deg, upper) in targets {
        let (x, y) = at(deg, SWING_D);
        let mut gears = vec![(12, 0.0)];
        gears.extend(upper.map(|t| (t, 20.0)));
        parts.push(tall_shaft(x, y, &gears));
    }
    if pin {
        let pins = vec![
            cyl(DVec3::new(lx, ly, 4.0), Gender::Male, SecKind::Round, 6.0),
            cyl(DVec3::new(kx, ky, -30.0), Gender::Male, SecKind::Round, 20.0),
        ];
        parts.push(part(pins, vec![]));
    }
    parts
}

/// The one-way fixture: one target at 0°, the arm modelled `gap` LDU off mesh above it.
fn one_way(gap: f64) -> Vec<PartInst> {
    swing_parts(swing_off(gap), &[(0.0, None)], false)
}

/// The reverser: targets either side of the arm (at 90°), their upper gears (36T, 32T) meshing.
fn reverser() -> Vec<PartInst> {
    let x = swing_off(2.5);
    swing_parts(90.0, &[(90.0 - x, Some(36)), (90.0 + x, Some(32))], false)
}

#[test]
fn swing_gear_is_detected_with_its_target() {
    let m = mech(&one_way(2.5));
    assert_eq!(m.swings.len(), 1, "one swing");
    let s = &m.swings[0];
    assert_eq!((s.arm, s.sun, s.planet), (body(&m, 2), body(&m, 1), body(&m, 3)));
    assert_eq!(s.base, body(&m, 0));
    let t = s.targets[0].as_ref().expect("a target turning the arm back (−)");
    assert!(s.targets[1].is_none(), "one-way");
    assert_eq!(t.body, body(&m, 4));
    assert!((t.angle.to_degrees() - (45.0 - swing_off(2.5))).abs() < 1e-6, "mesh angle {}", t.angle.to_degrees());
    assert!((t.line_angle.to_degrees() - 45.0).abs() < 1e-6);
    assert!((t.off_mesh - 2.5).abs() < 1e-6);
    assert!(t.mesh.is_none());
    let clear = s.clear[1].expect("a clear angle the other way");
    assert!(clear > 0.0, "the arm swings out past its modelled pose: {}", clear.to_degrees());
    assert_eq!(m.couplings.len(), 1, "only the sun–planet mesh");
}

/// A swing whose planet axle carries a second gear (a double gear, as White Lifter's), with a
/// frame gear 5 LDU clear of that second gear: the swing decides when its gears mesh, so the pair
/// is no press mesh (its stop would hold the arm against the swing).
#[test]
fn a_swing_planets_second_gear_is_no_press_mesh() {
    let arm = swing_off(2.5);
    let mut parts = swing_parts(arm, &[(0.0, None)], false);
    let (px, py) = at(arm, 40.0);
    let (dx, dy) = at(arm + 60.0, 50.0);
    let (ex, ey) = (px + dx, py + dy);
    parts[3] = part(
        vec![cyl(DVec3::new(px, py, -5.0), Gender::Male, SecKind::Axle, 35.0)],
        vec![gear_feat(20, DVec3::new(px, py, 0.0)), gear_feat(20, DVec3::new(px, py, 20.0))],
    );
    parts[0] = frame(&[(0.0, 0.0), at(0.0, SWING_D), (ex, ey)]);
    parts.push(tall_shaft(ex, ey, &[(16, 20.0)]));
    let m = mech(&parts);
    assert_eq!(m.swings.len(), 1, "still a swing");
    assert!(m.presses.is_empty(), "no press mesh on the swing's planet: {:?}", m.presses.iter().map(|p| p.gears).collect::<Vec<_>>());
}

#[test]
fn swing_reverser_has_two_targets() {
    let m = mech(&reverser());
    assert_eq!(m.swings.len(), 1);
    let s = &m.swings[0];
    assert_eq!(s.targets[0].as_ref().map(|t| t.body), Some(body(&m, 4)));
    assert_eq!(s.targets[1].as_ref().map(|t| t.body), Some(body(&m, 5)));
}

#[test]
fn swing_modelled_in_mesh_takes_the_mesh_over() {
    let parts = one_way(0.0);
    let g = build(&parts);
    assert_eq!(g.meshes.len(), 2, "connectivity meshes the planet with its target");
    let m = mech(&parts);
    assert_eq!(m.swings.len(), 1);
    let t = m.swings[0].targets[0].as_ref().unwrap();
    assert!(t.mesh.is_some() && t.angle.abs() < 1e-6);
    assert_eq!(m.couplings.len(), 1, "the planet–target mesh is the swing's, not a coupling");
}

#[test]
fn arm_on_a_linkage_is_not_a_swing() {
    let m = mech(&swing_parts(swing_off(2.5), &[(0.0, None)], true));
    assert!(!m.closures.is_empty(), "the pin closes a loop");
    assert!(m.swings.is_empty());
    assert_eq!(m.couplings.len(), 1);
}

/// Runs `m` for `secs` at 240 Hz.
fn run(m: &mut Mechanism, secs: f64) {
    for _ in 0..(secs * 240.0).round() as usize {
        m.step(1.0 / 240.0);
    }
}

/// Planet–target centre distance now (the planet is part 3, its gear at z 0).
fn swing_gap(m: &Mechanism, parts: &[PartInst], target: u32) -> f64 {
    let s = &m.swings[0];
    let rest = DVec3::new(parts[3].data.conns[0].origin.x, parts[3].data.conns[0].origin.y, 0.0);
    let c = m.poses[s.planet as usize].transform_point3(rest);
    let t = parts[target as usize].data.conns[0].origin;
    c.truncate().distance(t.truncate())
}

/// Drives the sun `dir` (±1 about the pivot) at 30 rpm.
fn drive_sun(m: &mut Mechanism, dir: i8) {
    let w = 30.0 * std::f64::consts::TAU / 60.0 * m.swings[0].sun_sign(m, dir);
    let sun = m.swings[0].sun;
    assert!(m.set_driver(sun, w));
}

/// Forward (towards the target) for one second: the target turns with the sun (two meshes, equal
/// teeth), the arm sits at the mesh angle.
fn check_forward(parts: &[PartInst]) {
    let mut m = mech(parts);
    let (sun, target) = (m.swings[0].sun, body(&m, 4));
    drive_sun(&mut m, -1);
    for _ in 0..240 {
        m.step(1.0 / 240.0);
        // Swinging, the arm stays in the sun's train; engaged, it sits exactly on its angle.
        assert!(m.islands.iter().all(|i| i.state != IslandState::Locked));
        if let crate::SwingState::Engaged(_) = m.swings[0].state {
            assert!((m.swing_angle(0) - m.swings[0].hold).abs() < 1e-9, "on the mesh angle in the step it engages");
        }
    }
    assert_eq!(m.swings[0].state, crate::SwingState::Engaged(-1));
    let (ws, wt) = (m.angular_velocity(sun).z, m.angular_velocity(target).z);
    assert!(ws.abs() > 3.0 && (wt - ws * 12.0 / 12.0).abs() < 1e-9, "target {wt} for sun {ws}");
    let gap = swing_gap(&m, parts, 4);
    assert!((gap - 40.0).abs() < 0.1, "in mesh: {gap}");
    let angle = m.swing_angle(0);
    run(&mut m, 1.0);
    assert!((m.swing_angle(0) - angle).abs() < 1e-9, "the arm stays");
    assert!(m.islands.iter().all(|i| i.state != IslandState::Jammed));
}

#[test]
fn swing_gear_drives_forward() {
    check_forward(&one_way(2.5));
}

#[test]
fn swing_gear_modelled_in_mesh() {
    check_forward(&one_way(0.0));
}

#[test]
fn swing_gear_stops_in_reverse() {
    let parts = one_way(2.5);
    let mut m = mech(&parts);
    let target = body(&m, 4);
    drive_sun(&mut m, 1);
    run(&mut m, 1.0);
    assert_eq!(m.swings[0].state, crate::SwingState::Clear(1));
    assert_eq!(m.relative_speed(target), Some(0.0));
    assert_eq!(m.q[m.bodies[target as usize].coord.unwrap()], 0.0, "the target never moved");
    let clear = m.swings[0].clear[1].unwrap();
    assert!((m.swing_angle(0) - clear).abs() < 1e-9, "the arm waits at its clear angle");
    assert!((swing_gap(&m, &parts, 4) - 46.0).abs() < 0.1, "tips clear by a tooth depth");
    run(&mut m, 1.0);
    assert!((m.swing_angle(0) - clear).abs() < 1e-9);
}

#[test]
fn swing_gear_reversal_mid_run() {
    let parts = one_way(2.5);
    let mut m = mech(&parts);
    let target = body(&m, 4);
    let k = m.bodies[target as usize].coord.unwrap();
    let w = 30.0 * std::f64::consts::TAU / 60.0;
    let mut states = Vec::new();
    for dir in [-1, 1, -1] {
        drive_sun(&mut m, dir);
        for _ in 0..240 {
            let q0 = m.q[k];
            m.step(1.0 / 240.0);
            // No jumps: the target moves at most at its speed, and not at all in reverse.
            assert!((m.q[k] - q0).abs() <= w / 240.0 * (1.0 + 1e-9), "jump {}", m.q[k] - q0);
            if dir == 1 {
                assert_eq!(m.q[k], q0, "the target is still while the sun runs backwards");
            }
        }
        states.push(m.swings[0].state);
    }
    use crate::SwingState::{Clear, Engaged};
    assert_eq!(states, [Engaged(-1), Clear(1), Engaged(-1)]);
    assert!((swing_gap(&m, &parts, 4) - 40.0).abs() < 0.1);
}

#[test]
fn swing_reverser_keeps_direction() {
    let parts = reverser();
    let mut out = Vec::new();
    for dir in [-1, 1] {
        let mut m = mech(&parts);
        drive_sun(&mut m, dir);
        run(&mut m, 1.0);
        assert!(matches!(m.swings[0].state, crate::SwingState::Engaged(d) if d == dir));
        out.push(m.angular_velocity(body(&m, 4)).z);
    }
    assert!(out[0].abs() > 1.0 && out[1].abs() > 1.0, "{out:?}");
    assert_eq!(out[0].signum(), out[1].signum(), "the output turns the same way: {out:?}");
}

#[test]
fn gears_on_moving_axes_are_flagged_while_they_move() {
    // The one-way fixture in mesh without a sun gear: the planet's mesh with the frame gear has no
    // body in which both axes stand still, and turning the arm moves one axis around the other.
    let mut parts = one_way(0.0);
    parts[1] = tall_shaft(0.0, 0.0, &[]);
    let mut m = mech(&parts);
    assert!(m.swings.is_empty());
    assert_eq!(m.couplings.len(), 1);
    assert!(!m.couplings[0].carrier_exact);
    assert!(!m.coupling_axes_move(0), "nothing turns yet");
    m.set_driver(body(&m, 2), 1.0);
    assert!(m.coupling_axes_move(0));
}

/// A scotch yoke: a crank (r 20, about Z at the origin) carries a roller (radius 10) on its pin,
/// between two beams 20 LDU apart (faces at y = ±10, plus `gap` on the upper one). The beams are
/// held together by two axles that slide along Y in the frame's round holes at x = ±80.
fn scotch_yoke(gap: f64) -> Vec<PartInst> {
    let r = 20.0;
    let along_y =
        |x: f64, y: f64, gender: Gender, kind: SecKind, len: f64| Conn { axis: DVec3::Y, ..cyl(DVec3::new(x, y, 0.0), gender, kind, len) };
    let frame = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0),
            along_y(-80.0, -80.0, Gender::Female, SecKind::Round, 20.0),
            along_y(80.0, -80.0, Gender::Female, SecKind::Round, 20.0),
        ],
        vec![],
    );
    let crank = bar(&[(0.0, 0.0, -30.0)], &[(r, 0.0, -10.0)]);
    let roller = part(
        vec![cyl(DVec3::new(r, 0.0, -10.0), Gender::Male, SecKind::Round, 20.0)],
        vec![FeatureR::Roller { id: "roller".into(), center: DVec3::new(r, 0.0, 0.0), axis: DVec3::Z, radius: 10.0, length: 20.0 }],
    );
    // A beam in its own frame: y = 0..20, with axle holes along Y at x = ±80.
    let beam = |y: f64| PartInst {
        xform: DAffine3::from_translation(DVec3::new(0.0, y, 0.0)),
        bounds: Some((DVec3::new(-100.0, 0.0, -10.0), DVec3::new(100.0, 20.0, 10.0))),
        ..part(
            vec![along_y(-80.0, 0.0, Gender::Female, SecKind::Axle, 20.0), along_y(80.0, 0.0, Gender::Female, SecKind::Axle, 20.0)],
            vec![],
        )
    };
    // The axles run from below the frame's holes (y = −80..−60, clear of the lower beam over the
    // stroke) through both beams, long enough to stay in the holes over the whole stroke.
    let axles = part(
        vec![
            along_y(-80.0, -100.0, Gender::Male, SecKind::Axle, 160.0 + gap),
            along_y(80.0, -100.0, Gender::Male, SecKind::Axle, 160.0 + gap),
        ],
        vec![],
    );
    vec![frame, crank, roller, beam(10.0 + gap), beam(-30.0), axles]
}

#[test]
fn scotch_yoke_follows_the_crank_pin_across_its_channel() {
    let parts = scotch_yoke(0.0);
    let g = build(&parts);
    assert_eq!(g.channels.len(), 1, "{:?}", g.channels);
    assert_eq!(g.channels[0].roller, 2);
    assert!(g.channels[0].along.abs().distance(DVec3::X) < 1e-9, "the roller travels along the beams: {:?}", g.channels[0].along);
    let mut m = mech(&parts);
    let (bc, by) = (body(&m, 1), body(&m, 3));
    assert_eq!(by, body(&m, 4), "the beams and axles are one yoke");
    assert!(m.bodies[by as usize].slide.is_some() && m.bodies[by as usize].coord.is_some(), "the yoke's slide is unlocked");
    let isl = m.island_of[m.bodies[bc as usize].coord.unwrap()];
    assert_eq!(m.islands[isl].free_dof, 1, "the crank alone (the roller's spin on its pin moves nothing)");
    m.set_driver(bc, 1.0);
    let sign = m.bodies[bc as usize].axis.unwrap().dir.z.signum();
    for step in 1..=1508 {
        m.step(1.0 / 240.0);
        assert_eq!(m.islands[isl].state, IslandState::Moving, "step {step}");
        if step % 60 == 0 {
            let t = m.poses[by as usize].translation;
            let expect = 20.0 * (sign * m.t).dsin();
            assert!(t.x.abs() < 1e-6 && t.z.abs() < 1e-6, "the yoke only slides along Y: {t:?}");
            assert!((t.y - expect).abs() < 1e-4, "the yoke follows the pin at step {step}: {} vs {expect}", t.y);
        }
    }
}

#[test]
fn a_roller_on_one_face_is_not_a_channel() {
    // The upper beam 3 LDU higher: the roller only rests on the lower one, which pushes one way.
    let parts = scotch_yoke(3.0);
    let g = build(&parts);
    assert!(g.channels.is_empty(), "{:?}", g.channels);
    let m = mech(&parts);
    assert_eq!(m.bodies[body(&m, 3) as usize].coord, None, "the beams stay put");
}

// Overrides (plan joint-editor J0): the user's joints, meshes, ratios and frame.

use kb_connect::{ForcedJoint, JointOverride, Line3, MeshOverride, Overrides, RatioOverride};

/// The mechanism with overrides, the frame (part 0) as ground unless the overrides name one.
pub(crate) fn mech_with(parts: &[PartInst], ov: &Overrides) -> (kb_connect::ConnectivityGraph, Mechanism) {
    let (g, problems) = kb_connect::build_with(parts, &[], ov);
    assert!(problems.is_empty(), "{problems:?}");
    let ground = if ov.ground.is_empty() { Some(g.cluster_of[0]) } else { None };
    let m = Mechanism::build(&g, parts, ground);
    (g, m)
}

/// A frame hole at the origin (z = −30..−10), a pin through it and through the hole of an arm
/// in front of it (z = −10..10). The pin's box is `reach` from its axis.
fn arm_on_a_pin(reach: f64) -> (kb_connect::ConnectivityGraph, Mechanism) {
    let mut pin = part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Round, 40.0)], vec![]);
    pin.bounds = Some((DVec3::new(-reach, -reach, -30.0), DVec3::new(reach, reach, 10.0)));
    let arm = part(vec![cyl(DVec3::new(0.0, 0.0, -10.0), Gender::Female, SecKind::Round, 20.0)], vec![]);
    mech_with(&[frame(&[(0.0, 0.0)]), pin, arm], &Overrides::default())
}

#[test]
fn a_pin_stays_with_what_it_sits_in_and_the_part_on_it_turns() {
    // The pin has no joint of its own: it is a fixed leaf of the frame, and the arm turns on
    // the frame about the pin's line.
    let (_, m) = arm_on_a_pin(6.0);
    let (pin, arm) = (body(&m, 1), body(&m, 2));
    assert_eq!(m.still_pins, vec![pin]);
    let p = &m.bodies[pin as usize];
    assert_eq!((p.parent, p.coord, p.axis), (Some(m.ground), None, None));
    let a = &m.bodies[arm as usize];
    assert_eq!(a.parent, Some(m.ground), "the arm hangs on the frame");
    assert!(a.coord.is_some() && a.axis.is_some_and(|l| l.dir.z.abs() > 0.999 && l.point.truncate().length() < 1e-9));
    assert_eq!(m.q.len(), 1, "one joint: the arm's");
    // Turned, the arm goes round and the pin stays.
    let mut m = m;
    assert!(m.set_driver(arm, 1.0));
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    assert!((m.q[0].abs() - 1.0).abs() < 1e-9);
    assert_eq!(m.poses[pin as usize], DAffine3::IDENTITY);
}

#[test]
fn a_part_too_wide_for_a_pin_or_with_a_gear_keeps_its_joint() {
    // A wheel-sized part on the same line turns, and the arm on it.
    let (_, m) = arm_on_a_pin(30.0);
    assert!(m.still_pins.is_empty());
    assert_eq!(m.q.len(), 2);
    // So does a shaft with a gear (and one whose size is not known).
    let m = mech(&[frame(&[(0.0, 0.0)]), geared_shaft(0.0, 0.0, 24)]);
    assert!(m.still_pins.is_empty());
    assert_eq!(m.q.len(), 1);
}

/// A loose pin along Z through the holes at (x, y) from `z` to `z + 40`.
fn loose_pin(x: f64, y: f64, z: f64) -> PartInst {
    let mut pin = part(vec![cyl(DVec3::new(x, y, z), Gender::Male, SecKind::Round, 40.0)], vec![]);
    pin.bounds = Some((DVec3::new(x - 6.0, y - 6.0, z), DVec3::new(x + 6.0, y + 6.0, z + 40.0)));
    pin
}

#[test]
fn a_four_bar_on_loose_pins_has_only_its_bars_joints() {
    // The crank-rocker of `four_bar_crank_rocker_follows_closed_form`, its bars joined by four
    // loose pins. The pins are on the loop and stay still all the same: three joints, one freedom.
    let c0 = four_bar_c(std::f64::consts::FRAC_PI_2, DVec3::new(60.0, 40.0, 0.0));
    let frame = bar(&[], &[(0.0, 0.0, -30.0), (60.0, 0.0, -30.0)]);
    let crank = bar(&[], &[(0.0, 0.0, -10.0), (0.0, 20.0, -10.0)]);
    let coupler = bar(&[], &[(0.0, 20.0, 10.0), (c0.x, c0.y, 10.0)]);
    let rocker = bar(&[], &[(60.0, 0.0, -10.0), (c0.x, c0.y, -10.0)]);
    let pins = [loose_pin(0.0, 0.0, -30.0), loose_pin(0.0, 20.0, -10.0), loose_pin(c0.x, c0.y, -10.0), loose_pin(60.0, 0.0, -30.0)];
    let mut parts = vec![frame, crank, coupler, rocker];
    parts.extend(pins);
    let mut m = mech(&parts);
    assert_eq!(m.still_pins.len(), 4, "{:?}", m.still_pins);
    assert_eq!((m.q.len(), m.closures.len()), (3, 1));
    let (bc, bk, br) = (body(&m, 1), body(&m, 2), body(&m, 3));
    let isl = m.island_of[m.bodies[bc as usize].coord.unwrap()];
    assert_eq!(m.islands[isl].free_dof, 1);
    assert!(m.set_driver(bc, 1.0));
    let sign = m.bodies[bc as usize].axis.unwrap().dir.z.signum();
    let mut c_prev = c0;
    for step in 1..=1508 {
        m.step(1.0 / 240.0);
        assert_eq!(m.islands[isl].state, IslandState::Moving, "step {step}");
        if step % 60 == 0 {
            let c_expect = four_bar_c(std::f64::consts::FRAC_PI_2 + sign * m.t, c_prev);
            let (c_rocker, c_coupler) = (m.poses[br as usize].transform_point3(c0), m.poses[bk as usize].transform_point3(c0));
            assert!(c_rocker.distance(c_coupler) < 1e-6, "the loop stays closed");
            assert!(c_rocker.distance(c_expect) < 1e-4, "step {step}: {c_rocker:?} vs {c_expect:?}");
            // Each pin has gone with the bar it sits in.
            for &pin in &m.still_pins {
                let parent = m.bodies[pin as usize].parent.unwrap();
                assert_eq!(m.poses[pin as usize], m.poses[parent as usize]);
            }
            c_prev = c_expect;
        }
    }
}

#[test]
fn bars_pinned_into_a_triangle_are_a_rigid_frame_and_no_problem() {
    // Two bars from the frame's holes meet at a third pin: with the pins still nothing is left
    // to move, and that is not a linkage that binds.
    let frame = bar(&[], &[(0.0, 0.0, -30.0), (60.0, 0.0, -30.0)]);
    let left = bar(&[], &[(0.0, 0.0, -10.0), (30.0, 40.0, -10.0)]);
    let right = bar(&[], &[(60.0, 0.0, -10.0), (30.0, 40.0, 10.0)]);
    let m = mech(&[frame, left, right, loose_pin(0.0, 0.0, -30.0), loose_pin(60.0, 0.0, -30.0), loose_pin(30.0, 40.0, -10.0)]);
    assert_eq!(m.still_pins.len(), 3);
    let isl = &m.islands[m.island_of[m.bodies[body(&m, 1) as usize].coord.unwrap()]];
    assert_eq!((isl.free_dof, isl.state), (0, IslandState::Idle));
}

fn z_line(x: f64, y: f64) -> Line3 {
    Line3 { point: DVec3::new(x, y, 0.0), dir: DVec3::Z }
}

fn joint(a: u32, b: u32, kind: ForcedJoint) -> Overrides {
    Overrides { joints: vec![JointOverride { a, b, kind }], ..Default::default() }
}

/// A shock as connectivity sees it: a cylinder (the frame) with a 40 LDU axle slot along Z from
/// z = −30 whose stroke data keeps 10 to 30 LDU of rod in it, and a rod from z = −10 (20 in),
/// joined by a slide (as the shock helper forces it).
pub(crate) fn shock_parts() -> ([PartInst; 2], Overrides) {
    let cylinder = part(
        vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Female, SecKind::Axle, 40.0)],
        vec![FeatureR::JointLimit { id: "stroke".into(), conn: "c".into(), insert: (10.0, 30.0) }],
    );
    let rod = part(vec![cyl(DVec3::new(0.0, 0.0, -10.0), Gender::Male, SecKind::Axle, 40.0)], vec![]);
    ([cylinder, rod], joint(0, 1, ForcedJoint::Slide(Some(z_line(0.0, 0.0)))))
}

#[test]
fn a_free_shock_springs_back_to_rest() {
    let (parts, ov) = shock_parts();
    let (_, mut m) = mech_with(&parts, &ov);
    let (cyl_body, rod_body) = (body(&m, 0), body(&m, 1));
    assert_ne!(cyl_body, rod_body, "the rod slides");
    // Pushed 6 LDU in from its rest: its ends 60 apart, resting at 66.
    let (pa, pb) = (DVec3::new(0.0, 0.0, -30.0), DVec3::new(0.0, 0.0, 30.0));
    m.springs.push(crate::Spring { a: cyl_body, b: rod_body, pa, pb, rest: 66.0, min: 0.0, ..Default::default() });
    let length = |m: &Mechanism| m.poses[cyl_body as usize].transform_point3(pa).distance(m.poses[rod_body as usize].transform_point3(pb));
    for _ in 0..60 {
        m.step(1.0 / 30.0);
    }
    assert!((length(&m) - 66.0).abs() < 0.05, "{}", length(&m));
    // Asked past its stroke, it stops where the rod would leave the slot (10 LDU in: 70 apart).
    m.springs[0].rest = 90.0;
    for _ in 0..60 {
        m.step(1.0 / 30.0);
    }
    assert!((length(&m) - 70.0).abs() < 0.05, "{}", length(&m));
}

#[test]
fn a_shock_held_by_a_drive_keeps_the_drive() {
    // A driver on the rod's slide wins over its spring.
    let (parts, ov) = shock_parts();
    let (_, mut m) = mech_with(&parts, &ov);
    let (cyl_body, rod_body) = (body(&m, 0), body(&m, 1));
    m.springs.push(crate::Spring {
        a: cyl_body,
        b: rod_body,
        pa: DVec3::new(0.0, 0.0, -30.0),
        pb: DVec3::new(0.0, 0.0, 30.0),
        rest: 70.0,
        min: 0.0,
        ..Default::default()
    });
    let k = m.bodies[rod_body as usize].slide_coord.or(m.bodies[rod_body as usize].coord).expect("the rod has a coordinate");
    m.drivers.push(crate::Driver { body: rod_body, speed: 0.0, reference: None });
    m.rebuild_islands();
    for _ in 0..30 {
        m.step(1.0 / 30.0);
    }
    assert!(m.q[k].abs() < 1e-9, "held: {}", m.q[k]);
}

/// The shock of [`shock_parts`] with a real spring resting at `rest` (its ends 60 apart now), its
/// rod weighing `kg`, and the given rates and gravity. Returns it, the spring's length, and the
/// rod's island.
fn real_shock(rest: f64, kg: f64, k: f64, c: f64, gravity: DVec3) -> (Mechanism, impl Fn(&Mechanism) -> f64, usize) {
    let (parts, ov) = shock_parts();
    let (_, mut m) = mech_with(&parts, &ov);
    let (cyl_body, rod_body) = (body(&m, 0), body(&m, 1));
    let (pa, pb) = (DVec3::new(0.0, 0.0, -30.0), DVec3::new(0.0, 0.0, 30.0));
    m.springs.push(crate::Spring { a: cyl_body, b: rod_body, pa, pb, rest, min: 50.0, ..Default::default() });
    let mut masses = vec![crate::dynamics::BodyMass::default(); m.bodies.len()];
    masses[rod_body as usize] = crate::dynamics::BodyMass { mass_kg: kg, com: DVec3::ZERO, inertia: glam::DMat3::IDENTITY * 1e-6 };
    m.spring_physics = Some(crate::dynamics::SpringPhysics { masses, stiffness: k, damping: c, gravity, coulomb: Vec::new() });
    // Weight from the start (not only once something moves it): the physics under test.
    m.weight = vec![Some(true); m.bodies.len()];
    let length =
        move |m: &Mechanism| m.poses[cyl_body as usize].transform_point3(pa).distance(m.poses[rod_body as usize].transform_point3(pb));
    let k = m.bodies[rod_body as usize].coord.unwrap();
    let island = m.island_of[k];
    (m, length, island)
}

#[test]
fn a_weight_on_a_real_spring_settles_where_the_spring_carries_it() {
    // 100 g on a 0.5 N/mm spring pushed down by gravity: it gives 0.1·9.81/500 m = 4.905 LDU, and
    // comes to rest there (from 60, below it), then stops counting as moving.
    let (mut m, length, island) = real_shock(66.0, 0.1, 500.0, 1.0, DVec3::new(0.0, 0.0, -9.81));
    for _ in 0..480 {
        m.step(1.0 / 240.0);
    }
    assert!((length(&m) - (66.0 - 4.905)).abs() < 0.02, "{}", length(&m));
    assert_eq!(m.islands[island].state, IslandState::Idle, "settled");
    // Without gravity it goes back to its rest length.
    m.spring_physics.as_mut().unwrap().gravity = DVec3::ZERO;
    for _ in 0..480 {
        m.step(1.0 / 240.0);
    }
    assert!((length(&m) - 66.0).abs() < 0.02, "{}", length(&m));
}

#[test]
fn a_real_spring_bounces_at_its_own_rate() {
    // 1 kg on 50 N/m, undamped, let go 4 LDU short of rest: it swings past rest to about 68 half a
    // period later (π·√(m/k) = 0.444 s), not straight to rest as a kinematic spring would.
    let (mut m, length, _) = real_shock(64.0, 1.0, 50.0, 0.0, DVec3::ZERO);
    let (mut peak, mut when) = (0.0, 0.0);
    for _ in 0..(0.7 * 240.0) as usize {
        m.step(1.0 / 240.0);
        if length(&m) > peak {
            (peak, when) = (length(&m), m.t);
        }
    }
    assert!(peak > 67.5 && peak < 68.05, "{peak}");
    assert!((when - 0.444).abs() < 0.03, "{when}");
}

#[test]
fn a_real_spring_stops_at_the_end_of_its_stroke_and_springs_back() {
    // Let go 14 LDU short of a rest beyond its stroke (the rod can come out to 70): it runs out to
    // the stop, stays there, and moves no further.
    let (mut m, length, island) = real_shock(80.0, 0.05, 500.0, 1.0, DVec3::ZERO);
    for _ in 0..240 {
        m.step(1.0 / 240.0);
        assert!(length(&m) < 70.0 + 1e-6, "{}", length(&m));
    }
    assert!((length(&m) - 70.0).abs() < 1e-6, "{}", length(&m));
    assert_ne!(m.islands[island].state, IslandState::Moving, "held at the stop");
}

#[test]
fn a_lever_hung_on_a_real_spring_sags_until_the_spring_holds_it() {
    // A lever on a pin at the origin, 10 g centred 50 out, its end 100 out hung from a spring to a
    // point 100 above it (LDraw's −Y is up; gravity pulls +Y). At 50 N/m the spring stretches
    // until k·Δ·100 = m·g·50 (small angles): Δ = 0.01·9.81·50/(50·100) m = 2.45 LDU.
    let parts = [frame(&[(0.0, 0.0)]), bar(&[(0.0, 0.0, -30.0)], &[])];
    let mut m = mech(&parts);
    let lever = body(&m, 1);
    let (end, hook) = (DVec3::new(100.0, 0.0, 0.0), DVec3::new(100.0, -100.0, 0.0));
    m.springs.push(crate::Spring { a: m.ground, b: lever, pa: hook, pb: end, rest: 100.0, min: 0.0, ..Default::default() });
    let mut masses = vec![crate::dynamics::BodyMass::default(); m.bodies.len()];
    let inertia = glam::DMat3::from_diagonal(DVec3::new(0.0, 1.0, 1.0)) * (0.01 * (0.1 * crate::dynamics::LDU_M).powi(2) / 12.0);
    masses[lever as usize] = crate::dynamics::BodyMass { mass_kg: 0.01, com: DVec3::new(50.0, 0.0, 0.0), inertia };
    m.spring_physics = Some(crate::dynamics::SpringPhysics {
        masses,
        stiffness: 50.0,
        damping: 0.05,
        gravity: crate::dynamics::GRAVITY,
        coulomb: Vec::new(),
    });
    // Weight from the start (not only once something moves it): the physics under test.
    m.weight = vec![Some(true); m.bodies.len()];
    m.rebuild_islands();
    for _ in 0..960 {
        m.step(1.0 / 240.0);
    }
    let y = m.poses[lever as usize].transform_point3(end).y;
    assert!((y - 2.45).abs() < 0.05, "{y}");
    let island = m.island_of[m.bodies[lever as usize].coord.unwrap()];
    assert_eq!(m.islands[island].state, IslandState::Idle, "settled");
}

/// A lever on a pin at the origin, 10 g centred 50 out, with a band from a hook 100 above its end
/// (100 out) whose own length is `rest` and stiffness 50 N/m (the shocks' rate is none), no
/// gravity. Returns it and its lever's body.
fn band_lever(rest: f64) -> (Mechanism, crate::BodyId) {
    let parts = [frame(&[(0.0, 0.0)]), bar(&[(0.0, 0.0, -30.0)], &[])];
    let mut m = mech(&parts);
    let lever = body(&m, 1);
    let (end, hook) = (DVec3::new(100.0, 0.0, 0.0), DVec3::new(100.0, -100.0, 0.0));
    m.springs.push(crate::Spring {
        a: m.ground,
        b: lever,
        pa: hook,
        pb: end,
        rest,
        rate: Some((50.0, 0.05)),
        slack: true,
        ..Default::default()
    });
    let mut masses = vec![crate::dynamics::BodyMass::default(); m.bodies.len()];
    let inertia = glam::DMat3::from_diagonal(DVec3::new(0.0, 1.0, 1.0)) * (0.01 * (0.1 * crate::dynamics::LDU_M).powi(2) / 12.0);
    masses[lever as usize] = crate::dynamics::BodyMass { mass_kg: 0.01, com: DVec3::new(50.0, 0.0, 0.0), inertia };
    m.spring_physics =
        Some(crate::dynamics::SpringPhysics { masses, stiffness: 0.0, damping: 0.0, gravity: DVec3::ZERO, coulomb: Vec::new() });
    m.rebuild_islands();
    (m, lever)
}

#[test]
fn a_band_longer_than_its_anchors_are_apart_is_slack_and_pulls_nothing() {
    let (mut m, lever) = band_lever(110.0);
    for _ in 0..60 {
        m.step(1.0 / 240.0);
    }
    assert!(m.q[m.bodies[lever as usize].coord.unwrap()].abs() < 1e-9, "the lever stays put");
}

#[test]
fn a_stretched_band_pulls_by_its_own_stiffness_and_lets_go_once_slack() {
    // Stretched 10 LDU it pulls the lever's end up towards the hook, with 50 N/m of its own (the
    // shocks' stiffness is 0); once shorter than itself it pulls no more, and the lever coasts.
    let (mut m, lever) = band_lever(90.0);
    let end = DVec3::new(100.0, 0.0, 0.0);
    m.step(1.0 / 240.0);
    let k = m.bodies[lever as usize].coord.unwrap();
    assert!(m.poses[lever as usize].transform_point3(end).y < 0.0, "pulled towards the hook");
    let mut slack_speed = None;
    for _ in 0..240 {
        m.step(1.0 / 240.0);
        if m.spring_length(0) < 90.0 - 1.0 {
            slack_speed.get_or_insert(m.qd[k]);
        }
    }
    let v = slack_speed.expect("it went slack");
    assert!(v.abs() > 0.1, "still moving once slack: {v}");
    assert!(m.overstretched.is_empty());
}

#[test]
fn a_band_round_three_points_is_as_long_as_its_whole_loop() {
    let (mut m, lever) = band_lever(90.0);
    let s = &mut m.springs[0];
    (s.b, s.pb) = (s.a, s.pa);
    s.via = vec![(lever, DVec3::new(100.0, 0.0, 0.0)), (m.ground, DVec3::new(0.0, -100.0, 0.0))];
    // Hook (100, −100) → end (100, 0) → (0, −100) → hook: 100 + 141.42 + 100.
    assert!((m.spring_length(0) - (200.0 + 100.0 * 2f64.sqrt())).abs() < 1e-9, "{}", m.spring_length(0));
    m.springs[0].limit = 300.0;
    m.note_overstretched();
    assert_eq!(m.overstretched, vec![0], "past its limit");
}

/// A motor's 8T at the origin turning a 24T at x = 40 whose shaft carries a crank point 30 up,
/// and a lever on a pin at x = 200 whose point 30 up is 160 from the crank's: a spring between
/// them resting at 150 pulls them together. Returns it, the spring's length, and the bodies of
/// the 24T and the lever.
fn crank_lever_spring(motor: bool) -> (Mechanism, impl Fn(&Mechanism) -> f64, crate::BodyId, crate::BodyId) {
    let parts = [
        frame(&[(0.0, 0.0), (40.0, 0.0), (200.0, 0.0)]),
        geared_shaft(0.0, 0.0, 8),
        geared_shaft(40.0, 0.0, 24),
        bar(&[(200.0, 0.0, -30.0)], &[]),
    ];
    let mut m = mech(&parts);
    let (pinion, crank, lever) = (body(&m, 1), body(&m, 2), body(&m, 3));
    if motor {
        let axis = m.bodies[pinion as usize].axis.unwrap().dir;
        m.motors.push(crate::MotorInfo { part: 1, model: "m".into(), housing: m.ground, output: pinion, axis, rpm: 100.0 });
    }
    let (pa, pb) = (DVec3::new(40.0, 30.0, 0.0), DVec3::new(200.0, 30.0, 0.0));
    m.springs.push(crate::Spring { a: crank, b: lever, pa, pb, rest: 150.0, min: 0.0, ..Default::default() });
    let mut masses = vec![crate::dynamics::BodyMass::default(); m.bodies.len()];
    let small = glam::DMat3::IDENTITY * 1e-7;
    masses[crank as usize] = crate::dynamics::BodyMass { mass_kg: 0.002, com: DVec3::new(40.0, 0.0, 0.0), inertia: small };
    masses[lever as usize] = crate::dynamics::BodyMass { mass_kg: 0.01, com: DVec3::new(200.0, 15.0, 0.0), inertia: small };
    m.spring_physics =
        Some(crate::dynamics::SpringPhysics { masses, stiffness: 500.0, damping: 1.0, gravity: DVec3::ZERO, coulomb: Vec::new() });
    m.rebuild_islands();
    let length = move |m: &Mechanism| m.poses[crank as usize].transform_point3(pa).distance(m.poses[lever as usize].transform_point3(pb));
    (m, length, crank, lever)
}

#[test]
fn a_stopped_motor_holds_its_train_against_a_real_spring() {
    // The motor is off: its gears hold, so the spring pulls the lever round to it, quickly.
    let (mut m, length, crank, _) = crank_lever_spring(true);
    for _ in 0..60 {
        m.step(1.0 / 240.0);
    }
    assert!((length(&m) - 150.0).abs() < 0.05, "{}", length(&m));
    let k = m.bodies[crank as usize].coord.unwrap();
    assert!(m.q[k].abs() < 1e-4, "the crank held: {}", m.q[k]);
    // Without a motor the light crank turns too.
    let (mut m, _, crank, _) = crank_lever_spring(false);
    for _ in 0..60 {
        m.step(1.0 / 240.0);
    }
    let k = m.bodies[crank as usize].coord.unwrap();
    assert!(m.q[k].abs() > 1e-3, "the crank turned: {}", m.q[k]);
}

#[test]
fn a_gear_turned_by_hand_turns_its_stopped_motor_and_the_springs_keep_their_length() {
    // Driving the 24T (as a drag does) back-drives the stopped motor: nothing holds the train,
    // and the light lever follows the crank rather than the stiff spring giving.
    let (mut m, length, crank, _) = crank_lever_spring(true);
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    let rest = length(&m);
    m.drivers.push(crate::Driver { body: crank, speed: 1.0, reference: None });
    m.rebuild_islands();
    let k = m.bodies[crank as usize].coord.unwrap();
    let start = m.q[k];
    for _ in 0..120 {
        m.step(1.0 / 240.0);
        assert!((length(&m) - rest).abs() < 0.5, "the spring kept its length: {}", length(&m));
    }
    assert!((m.q[k] - start - 0.5).abs() < 1e-6, "the crank turned as driven: {}", m.q[k] - start);
}

#[test]
fn a_drive_holds_a_real_spring() {
    // A driver on the rod's slide wins over a real spring as over a kinematic one.
    let (mut m, length, _) = real_shock(70.0, 0.1, 500.0, 1.0, DVec3::new(0.0, 0.0, -9.81));
    let rod_body = body(&m, 1);
    m.drivers.push(crate::Driver { body: rod_body, speed: 0.0, reference: None });
    m.rebuild_islands();
    for _ in 0..60 {
        m.step(1.0 / 240.0);
    }
    assert!((length(&m) - 60.0).abs() < 1e-9, "held: {}", length(&m));
}

#[test]
fn a_shaft_forced_rigid_joins_the_frame() {
    let parts = [frame(&[(0.0, 0.0), (40.0, 0.0)]), geared_shaft(0.0, 0.0, 8), geared_shaft(40.0, 0.0, 24)];
    let (g, m) = mech_with(&parts, &joint(0, 1, ForcedJoint::Rigid));
    assert_eq!(g.cluster_of[1], g.cluster_of[0], "the shaft is part of the frame");
    let j = g.joints_of(1).find(|j| j.a == 0 || j.b == 0).unwrap();
    assert!(matches!(j.source, kb_connect::JointSource::Forced { inferred: Some(kb_connect::JointKind::Revolute { .. }) }));
    // The other shaft meshes with a gear fixed to the frame: it can't turn.
    assert_eq!(m.coord_count(), 1);
    assert_eq!(m.islands[m.island_of[m.bodies[body(&m, 2) as usize].coord.unwrap()]].free_dof, 0);
}

#[test]
fn a_rigid_pair_forced_to_turn_turns() {
    // An axle in an axle hole is rigid; the user says it turns.
    let frame = part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Female, SecKind::Axle, 20.0)], vec![]);
    let parts = [frame, geared_shaft(0.0, 0.0, 8)];
    let (g, _) = mech_with(&parts, &Overrides::default());
    assert_eq!(g.cluster_of[1], g.cluster_of[0], "inferred: rigid");
    let (g, mut m) = mech_with(&parts, &joint(1, 0, ForcedJoint::Turn(Some(z_line(0.0, 0.0)))));
    assert_ne!(g.cluster_of[1], g.cluster_of[0]);
    let b = body(&m, 1);
    assert!(m.set_driver(b, 1.0));
    m.step(0.25);
    assert!((m.relative_speed(b).unwrap() - 1.0).abs() < 1e-12);
}

#[test]
fn a_pair_made_not_connected_loses_its_joint() {
    let parts = [frame(&[(0.0, 0.0)]), geared_shaft(0.0, 0.0, 8)];
    let (g, _) = mech_with(&parts, &joint(0, 1, ForcedJoint::None));
    assert!(g.joints_of(1).next().is_none());
    assert_eq!(g.removed.len(), 1);
    assert!(matches!(g.removed[0], (0, 1, Some(kb_connect::JointKind::Revolute { .. }))));
    assert!(g.relations.is_empty());
}

#[test]
fn a_forced_turn_beats_rigidity_through_intermediates() {
    // A beam pinned to the frame by two pins: rigid through the pins, unless the user says the beam
    // turns about the first pin.
    let frame = bar(&[], &[(0.0, 0.0, -30.0), (40.0, 0.0, -30.0)]);
    let beam = bar(&[], &[(0.0, 0.0, -10.0), (40.0, 0.0, -10.0)]);
    let pin = |x: f64| part(vec![cyl(DVec3::new(x, 0.0, -30.0), Gender::Male, SecKind::Round, 40.0)], vec![]);
    let parts = [frame, beam, pin(0.0), pin(40.0)];
    let (g, _) = mech_with(&parts, &Overrides::default());
    assert_eq!(g.cluster_of[1], g.cluster_of[0], "inferred: rigid through the pins");
    let (g, m) = mech_with(&parts, &joint(0, 1, ForcedJoint::Turn(Some(z_line(0.0, 0.0)))));
    assert_ne!(g.cluster_of[1], g.cluster_of[0]);
    assert!(m.bodies[body(&m, 1) as usize].coord.is_some(), "the beam turns");
}

#[test]
fn a_mesh_turned_off_decouples_and_one_turned_on_couples() {
    let parts = [frame(&[(0.0, 0.0), (40.0, 0.0)]), geared_shaft(0.0, 0.0, 8), geared_shaft(40.0, 0.0, 24)];
    let off = Overrides { meshes: vec![MeshOverride { a: (2, 0), b: (1, 0), on: false }], ..Default::default() };
    let (_, m) = mech_with(&parts, &off);
    assert!(m.couplings.is_empty());
    // 60 LDU apart the 8T and 24T don't mesh (pitch radii 10 + 30); forced on, they do.
    let parts = [frame(&[(0.0, 0.0), (60.0, 0.0)]), geared_shaft(0.0, 0.0, 8), geared_shaft(60.0, 0.0, 24)];
    assert!(mech(&parts).couplings.is_empty());
    let on = Overrides { meshes: vec![MeshOverride { a: (1, 0), b: (2, 0), on: true }], ..Default::default() };
    let (g, mut m) = mech_with(&parts, &on);
    assert!(g.meshes[0].forced);
    let (b1, b2) = (body(&m, 1), body(&m, 2));
    assert!(m.set_driver(b1, 1.0));
    m.step(0.25);
    assert!((m.relative_speed(b2).unwrap() + 1.0 / 3.0).abs() < 1e-12, "{:?}", m.relative_speed(b2));
}

#[test]
fn couplings_taken_out_leave_islands_that_solve() {
    // The chain tool takes a model's chain meshes out of a copy and resets it: the islands held
    // the old mesh numbers, and the reset solved with them past the end of the list (a crash).
    let parts = [
        frame(&[(0.0, 0.0), (40.0, 0.0), (80.0, 0.0)]),
        geared_shaft(0.0, 0.0, 8),
        geared_shaft(40.0, 0.0, 24),
        geared_shaft(80.0, 0.0, 8),
    ];
    let mut m = mech(&parts);
    let (b1, b2, b3) = (body(&m, 1), body(&m, 2), body(&m, 3));
    assert_eq!(m.couplings.len(), 2);
    assert!(m.set_driver(b1, 1.0));
    m.retain_couplings(|c| c.a != b3 && c.b != b3);
    assert_eq!(m.couplings.len(), 1);
    assert!(m.islands.iter().flat_map(|i| &i.couplings).all(|&ci| ci < m.couplings.len()));
    m.reset();
    m.step(0.25);
    let s = |b| m.relative_speed(b).unwrap_or(0.0);
    assert!((s(b2) + 1.0 / 3.0).abs() < 1e-12, "{}", s(b2));
    assert!(s(b3).abs() < 1e-12, "{}", s(b3));
}

#[test]
fn a_ratio_coupling_turns_the_other_shaft() {
    // Two shafts far apart, a belt between them at 2:1.
    let parts = [frame(&[(0.0, 0.0), (200.0, 0.0)]), geared_shaft(0.0, 0.0, 8), geared_shaft(200.0, 0.0, 8)];
    let ratio = RatioOverride { a: 1, b: 2, a_axis: z_line(0.0, 0.0), b_axis: z_line(200.0, 0.0), ratio: 0.5 };
    let (g, mut m) = mech_with(&parts, &Overrides { ratios: vec![ratio], ..Default::default() });
    assert_eq!(g.meshes.len(), 1);
    assert_eq!(g.meshes[0].kind, kb_connect::MeshKind::Ratio);
    let (b1, b2) = (body(&m, 1), body(&m, 2));
    assert!(m.set_driver(b1, 1.0));
    m.step(0.25);
    assert!((m.relative_speed(b2).unwrap() - 0.5).abs() < 1e-12, "{:?}", m.relative_speed(b2));
}

#[test]
fn a_cv_joint_turns_the_other_shaft_one_to_one() {
    // A drive shaft above a ball (z = 20..60), the socket's shaft below it (z = âˆ’60..âˆ’20), each
    // turning in its own frame hole: the ball in its socket passes the turning on 1:1.
    let ball = |gender| Conn {
        id: "ball".into(),
        spins: false,
        group: None,
        origin: DVec3::ZERO,
        axis: DVec3::Z,
        kind: ConnKind::Ball { gender, radius: 6.0 },
    };
    let frame = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, 20.0), Gender::Female, SecKind::Round, 40.0),
            cyl(DVec3::new(0.0, 0.0, -60.0), Gender::Female, SecKind::Round, 40.0),
        ],
        vec![],
    );
    let driver = part(vec![cyl(DVec3::new(0.0, 0.0, 20.0), Gender::Male, SecKind::Axle, 40.0), ball(Gender::Male)], vec![]);
    let hub = part(vec![ball(Gender::Female), cyl(DVec3::new(0.0, 0.0, -60.0), Gender::Male, SecKind::Axle, 40.0)], vec![]);
    let (g, mut m) = mech_with(&[frame, driver, hub], &Overrides::default());
    assert_eq!(g.meshes.len(), 1, "{:?}", g.meshes);
    assert_eq!(g.meshes[0].kind, kb_connect::MeshKind::Cv);
    let (b1, b2) = (body(&m, 1), body(&m, 2));
    assert_ne!(b1, b2);
    assert!(m.set_driver(b1, 1.0));
    m.step(0.25);
    assert!((m.relative_speed(b2).unwrap() - 1.0).abs() < 1e-9, "{:?}", m.relative_speed(b2));
}

#[test]
fn a_forced_joint_without_an_axis_takes_the_inferred_one() {
    let parts = [frame(&[(0.0, 0.0)]), geared_shaft(0.0, 0.0, 8)];
    let (g, _) = mech_with(&parts, &joint(0, 1, ForcedJoint::TurnSlide(None)));
    let j = g.joints_of(1).next().unwrap();
    let kb_connect::JointKind::Revolute { axis, slides: true, .. } = j.kind else { panic!("{:?}", j.kind) };
    assert!(axis.same_as(&z_line(0.0, 0.0), 0.5));
    // A rigid pair has no axis to take: the override is reported, the joint left as inferred.
    let frame = part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Female, SecKind::Axle, 20.0)], vec![]);
    let (g, problems) = kb_connect::build_with(&[frame, geared_shaft(0.0, 0.0, 8)], &[], &joint(0, 1, ForcedJoint::Turn(None)));
    assert_eq!(problems.len(), 1, "{problems:?}");
    assert_eq!(g.cluster_of[0], g.cluster_of[1]);
}

#[test]
fn the_frame_can_be_named() {
    let parts = [frame(&[(0.0, 0.0), (40.0, 0.0)]), geared_shaft(0.0, 0.0, 8), geared_shaft(40.0, 0.0, 24)];
    let (g, m) = mech_with(&parts, &Overrides { ground: vec![2], ..Default::default() });
    assert_eq!(g.ground, Some(g.cluster_of[2]));
    assert_eq!(m.ground, body(&m, 2));
}

// ------------------------------------------------------------------- chains (conveyors C2)

const PITCH: f64 = 16.0;

/// A closed chain (Technic chain data: one link per two teeth) round wheels given as (centre,
/// teeth, wrapped from outside), in the z = 0 plane: links every `L / n` along the ideal path.
fn chain(wheels: &[(DVec3, u32, bool)]) -> Vec<PartInst> {
    chain_n(wheels, 0)
}

/// [`chain`] with `extra` more links than fit (slack), still evenly spaced.
fn chain_n(wheels: &[(DVec3, u32, bool)], extra: usize) -> Vec<PartInst> {
    use kb_connect::{ChainPath, PathWheel};
    let link = kb_partdata::flex::LinkR {
        family: "chain".into(),
        pitch: PITCH,
        gear_teeth_per_link: Some(2),
        rear: DVec3::ZERO,
        front: DVec3::new(0.0, 0.0, PITCH),
        axis: DVec3::X,
    };
    let data = Arc::new(ResolvedPart { link: Some(link), ..Default::default() });
    let pw: Vec<PathWheel> = wheels
        .iter()
        .map(|&(c, teeth, outside)| {
            let n = teeth / 2;
            PathWheel {
                centre: c,
                pin_radius: kb_partdata::flex::pin_circle_radius(PITCH, n),
                links_per_rev: f64::from(n),
                outside,
                wrap: None,
            }
        })
        .collect();
    let path = ChainPath::new(&pw, DVec3::Z);
    let n = (path.length / PITCH).round() as usize + extra;
    let pins: Vec<DVec3> = (0..n).map(|k| path.point(k as f64 * path.length / n as f64)).collect();
    (0..n)
        .map(|k| {
            let (a, b) = (pins[k], pins[(k + 1) % n]);
            let z = (b - a).normalize();
            let xform = DAffine3::from_mat3_translation(glam::DMat3::from_cols(DVec3::Z, z.cross(DVec3::Z), z), a);
            PartInst { xform, data: data.clone(), bounds: None }
        })
        .collect()
}

#[test]
fn a_chain_from_8t_to_24t_turns_the_24t_a_third_as_fast_the_same_way() {
    // 200 LDU apart: the gears don't mesh, only the chain couples them.
    let mut parts = vec![frame(&[(0.0, 0.0), (200.0, 0.0)]), geared_shaft(0.0, 0.0, 8), geared_shaft(200.0, 0.0, 24)];
    parts.extend(chain(&[(DVec3::ZERO, 8, false), (DVec3::new(200.0, 0.0, 0.0), 24, false)]));
    let g = build(&parts);
    assert_eq!(g.conveyors.len(), 1, "{:?}", g.conveyors);
    assert!(g.meshes.iter().any(|m| matches!(m.kind, kb_connect::MeshKind::Chain(0))));
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    let (b1, b2) = (body(&m, 1), body(&m, 2));
    assert!(m.set_driver(b1, 1.0));
    m.step(0.25);
    let w = |b: u32| m.angular_velocity(b).z;
    assert!((w(b1) - 1.0).abs() < 1e-9);
    assert!((w(b2) - 1.0 / 3.0).abs() < 1e-9, "{}", w(b2));
}

#[test]
fn a_tensioner_from_outside_turns_backwards() {
    let r12 = kb_partdata::flex::pin_circle_radius(PITCH, 12);
    let r8 = kb_partdata::flex::pin_circle_radius(PITCH, 8);
    let t = DVec3::new(120.0, -r12 - r8 + 12.0, 0.0);
    let mut parts = vec![
        frame(&[(0.0, 0.0), (t.x, t.y), (240.0, 0.0)]),
        geared_shaft(0.0, 0.0, 24),
        geared_shaft(t.x, t.y, 16),
        geared_shaft(240.0, 0.0, 24),
    ];
    parts.extend(chain(&[(DVec3::ZERO, 24, false), (t, 16, true), (DVec3::new(240.0, 0.0, 0.0), 24, false)]));
    let g = build(&parts);
    assert!(g.conveyors[0].problems.is_empty(), "{:?}", g.conveyors[0].problems);
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    assert!(m.set_driver(body(&m, 1), 1.0));
    m.step(0.25);
    let w = |p: u32| m.angular_velocity(body(&m, p)).z;
    assert!((w(3) - 1.0).abs() < 1e-9, "the other 24T: {}", w(3));
    assert!((w(2) + 12.0 / 8.0).abs() < 1e-9, "the tensioner turns backwards, 12:8 faster: {}", w(2));
}

#[test]
fn ganged_loops_run_at_one_speed() {
    use kb_connect::{ForcedJoint, JointOverride, Overrides};
    // Two separate loops 200 LDU apart, each round its own pair of 16T shafts, tied by a bar
    // rigid with a link of each (a paddle across two chains). Only the first loop is driven.
    let mut parts = vec![
        frame(&[(0.0, 0.0), (160.0, 0.0), (0.0, 200.0), (160.0, 200.0)]),
        geared_shaft(0.0, 0.0, 16),
        geared_shaft(160.0, 0.0, 16),
        geared_shaft(0.0, 200.0, 16),
        geared_shaft(160.0, 200.0, 16),
    ];
    let first = parts.len() as u32;
    parts.extend(chain(&[(DVec3::ZERO, 16, false), (DVec3::new(160.0, 0.0, 0.0), 16, false)]));
    let second = parts.len() as u32;
    parts.extend(chain(&[(DVec3::new(0.0, 200.0, 0.0), 16, false), (DVec3::new(160.0, 200.0, 0.0), 16, false)]));
    let bar = parts.len() as u32;
    parts.push(part(vec![], vec![]));
    let rigid = |a: u32, b: u32| JointOverride { a, b, kind: ForcedJoint::Rigid };
    let ov = Overrides { joints: vec![rigid(bar, first), rigid(bar, second)], ..Default::default() };
    let (g, problems) = kb_connect::build_with(&parts, &[], &ov);
    assert!(problems.is_empty(), "{problems:?}");
    assert_eq!(g.conveyors.len(), 2);
    assert_eq!(g.conveyors[0].ganged, vec![1]);
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    assert!(m.set_driver(body(&m, 1), 1.0));
    m.step(0.25);
    let w = |p: u32| m.angular_velocity(body(&m, p)).z;
    for p in 2..=4 {
        assert!((w(p) - 1.0).abs() < 1e-9, "shaft {p}: {}", w(p));
    }
}

// ------------------------------------------------------------------- chains moving (C3)

/// Two 16T shafts 160 LDU apart in a frame, with a chain round them; the link parts start at
/// index 3.
fn chain_rig(extra: usize) -> Vec<PartInst> {
    let mut parts = vec![frame(&[(0.0, 0.0), (160.0, 0.0)]), geared_shaft(0.0, 0.0, 16), geared_shaft(160.0, 0.0, 16)];
    parts.extend(chain_n(&[(DVec3::ZERO, 16, false), (DVec3::new(160.0, 0.0, 0.0), 16, false)], extra));
    parts
}

/// Each link's world transform now.
fn link_poses(m: &Mechanism, parts: &[PartInst]) -> Vec<DAffine3> {
    (3..parts.len()).map(|p| m.poses[body(m, p as u32) as usize] * parts[p].xform).collect()
}

fn near(a: &DAffine3, b: &DAffine3, tol: f64) -> bool {
    a.translation.distance(b.translation) < tol && (a.matrix3 - b.matrix3).abs().to_cols_array().iter().all(|v| *v < tol)
}

/// Turns the first shaft by `angle` (one step at 1 rad/s).
fn turn_wheel(m: &mut Mechanism, parts: &[PartInst], angle: f64) {
    let _ = parts;
    assert!(m.set_driver(body(m, 1), 1.0));
    m.step(angle);
}

#[test]
fn chain_links_travel_one_link_per_two_teeth() {
    let parts = chain_rig(0);
    let mut m = mech(&parts);
    assert_eq!(m.chains.len(), 1);
    let rest = link_poses(&m, &parts);
    let n = rest.len();
    // A 16T turns 1/8 of a turn per link.
    turn_wheel(&mut m, &parts, TAU / 8.0);
    let now = link_poses(&m, &parts);
    for k in 0..n {
        // Each link sits where its neighbour along the path was (one way or the other).
        let fits = near(&now[k], &rest[(k + 1) % n], 0.01) || near(&now[k], &rest[(k + n - 1) % n], 0.01);
        assert!(fits, "link {k}: {:?} vs {:?}", now[k].translation, rest[(k + 1) % n].translation);
    }
    // The other shaft turns with it, and a full turn of the loop brings every link home.
    assert!((m.angular_velocity(body(&m, 2)).z - 1.0).abs() < 1e-9);
    turn_wheel(&mut m, &parts, TAU / 8.0 * (n as f64 - 1.0) / 2.0);
    turn_wheel(&mut m, &parts, TAU / 8.0 * (n as f64 - 1.0) / 2.0);
    let home = link_poses(&m, &parts);
    for k in 0..n {
        assert!(near(&home[k], &rest[k], 0.01), "link {k}");
    }
}

#[test]
fn a_chain_of_mixed_link_parts_travels_as_one() {
    // Every third link another part of the family (a swapped link, as the chain helper writes
    // it), with its pins the other way round in its own frame and placed turned to match.
    let mut parts = chain_rig(0);
    let plain = parts[3].data.link.clone().unwrap();
    let other = Arc::new(ResolvedPart {
        link: Some(kb_partdata::flex::LinkR { rear: plain.front, front: plain.rear, ..plain.clone() }),
        ..Default::default()
    });
    // Half a turn about the pin axis through the link's middle swaps its two pins.
    let mid = (plain.rear + plain.front) * 0.5;
    let flip = DAffine3::from_translation(mid) * DAffine3::from_rotation_x(std::f64::consts::PI) * DAffine3::from_translation(-mid);
    for p in parts.iter_mut().skip(3).step_by(3) {
        p.data = other.clone();
        p.xform *= flip;
    }
    let g = build(&parts);
    assert_eq!(g.conveyors.len(), 1, "{:?}", g.conveyors);
    assert!(g.conveyors[0].closed && g.conveyors[0].links.len() == parts.len() - 3, "{:?}", g.conveyors[0]);
    let mut m = mech(&parts);
    assert_eq!(m.chains.len(), 1);
    // The pins of each link, as a set (a swapped link's rear is a plain one's front).
    let pins = |m: &Mechanism| -> Vec<[DVec3; 2]> {
        (3..parts.len())
            .map(|p| {
                let x = m.poses[body(m, p as u32) as usize] * parts[p].xform;
                let l = parts[p].data.link.as_ref().unwrap();
                [x.transform_point3(l.rear), x.transform_point3(l.front)]
            })
            .collect()
    };
    let same = |a: &[DVec3; 2], b: &[DVec3; 2]| {
        (a[0].distance(b[0]) < 0.01 && a[1].distance(b[1]) < 0.01) || (a[0].distance(b[1]) < 0.01 && a[1].distance(b[0]) < 0.01)
    };
    let rest = pins(&m);
    let n = rest.len();
    turn_wheel(&mut m, &parts, TAU / 8.0);
    let now = pins(&m);
    for k in 0..n {
        assert!(same(&now[k], &rest[(k + 1) % n]) || same(&now[k], &rest[(k + n - 1) % n]), "link {k} travels to its neighbour's place");
    }
}

#[test]
fn links_whose_data_joins_them_to_each_other_still_travel_round_the_wheels() {
    // Part data that hinges each link to the next (a pin at its rear, a hole at its front, as
    // 3711 has from the shadow library): the chain still moves every link along its path.
    let mut parts = chain_rig(0);
    let pin = |origin: DVec3, gender: Gender| Conn {
        id: "c".into(),
        spins: false,
        group: None,
        origin: origin - DVec3::X * 4.0,
        axis: DVec3::X,
        kind: ConnKind::Cyl {
            gender,
            sections: vec![Section { kind: SecKind::Round, radius: 4.0, length: 8.0 }],
            caps: (false, false),
            friction: false,
        },
    };
    let link = parts[3].data.link.clone().unwrap();
    let data = Arc::new(ResolvedPart {
        conns: vec![pin(link.rear, Gender::Male), pin(link.front, Gender::Female)],
        link: Some(link),
        ..Default::default()
    });
    for p in parts.iter_mut().skip(3) {
        p.data = data.clone();
    }
    let g = build(&parts);
    let hinged = g
        .relations
        .iter()
        .filter(|&&(a, b, _)| a != b && g.clusters[a as usize].parts[0] >= 3 && g.clusters[b as usize].parts[0] >= 3)
        .count();
    assert!(hinged > 0, "the links are joined to each other");
    let mut m = mech(&parts);
    assert_eq!(m.chains.len(), 1);
    let rest = link_poses(&m, &parts);
    let n = rest.len();
    turn_wheel(&mut m, &parts, TAU / 8.0);
    let now = link_poses(&m, &parts);
    for k in 0..n {
        let fits = near(&now[k], &rest[(k + 1) % n], 0.01) || near(&now[k], &rest[(k + n - 1) % n], 0.01);
        assert!(fits, "link {k} travels to its neighbour's place: {:?}", now[k].translation);
    }
}

#[test]
fn sloppy_links_start_where_modelled_and_join_the_path_within_a_pitch() {
    let mut parts = chain_rig(0);
    // Model slop: links up to 1 LDU off along their pins and 0.5 LDU off across.
    for (k, p) in parts.iter_mut().enumerate().skip(3) {
        p.xform.translation += DVec3::new(0.0, 0.0, (k % 3) as f64 - 1.0) + DVec3::X * ((k % 2) as f64 - 0.5);
    }
    let mut m = mech(&parts);
    assert_eq!(m.chains.len(), 1);
    m.update_poses();
    for (k, pose) in link_poses(&m, &parts).iter().enumerate() {
        assert!(near(pose, &parts[k + 3].xform, 1e-6), "link {k} moved at rest");
    }
    turn_wheel(&mut m, &parts, TAU / 8.0 * 1.5);
    // After more than a pitch every link's pins are on one plane, the path's (through the
    // links' mean, off z = 0 by the slop's average).
    let link = parts[3].data.link.clone().unwrap();
    let zs: Vec<f64> =
        link_poses(&m, &parts).iter().flat_map(|p| [p.transform_point3(link.rear).z, p.transform_point3(link.front).z]).collect();
    assert!(zs.iter().all(|z| (z - zs[0]).abs() < 1e-6 && z.abs() < 0.5), "{zs:?}");
    // Back to rest: modelled again.
    m.reset();
    for (k, pose) in link_poses(&m, &parts).iter().enumerate() {
        assert!(near(pose, &parts[k + 3].xform, 1e-6), "link {k} after reset");
    }
}

#[test]
fn a_slack_chain_runs_with_its_links_joined_in_its_sag() {
    let parts = chain_rig(2);
    let mut m = mech(&parts);
    let g = build(&parts);
    assert!(g.conveyors[0].length_residual.unwrap() > 1.5 * PITCH, "{:?}", g.conveyors[0].length_residual);
    assert_eq!(m.chains.len(), 1);
    // Two links over: the slack hangs in a sag on the low run. Links placed straight move onto
    // it over the first link of travel; past that, each sits on the path.
    turn_wheel(&mut m, &parts, 2.0);
    let link = parts[3].data.link.clone().unwrap();
    let rears: Vec<DVec3> = link_poses(&m, &parts).iter().map(|p| p.transform_point3(link.rear)).collect();
    let fronts: Vec<DVec3> = link_poses(&m, &parts).iter().map(|p| p.transform_point3(link.front)).collect();
    // Every front pin is on the next link's rear pin.
    let n = rears.len();
    for k in 0..n {
        let gap = fronts[k].distance(rears[(k + 1) % n]).min(fronts[k].distance(rears[(k + n - 1) % n]));
        assert!(gap < 0.2 * PITCH, "link {k}: gap {gap}");
    }
}

/// White Lifter's backlash arm: two 12T suns on one shaft, two 20T planets on one axle in an arm
/// whose pivot sits `slop` LDU off the sun shaft (joined by a turn override, as the suggested
/// fix makes it), and a 12T target `gap` LDU off mesh. One swing gear, despite the two sun meshes
/// and the slop.
fn double_swing(slop: f64, gap: f64) -> (Vec<PartInst>, Overrides) {
    let arm_deg = swing_off(gap);
    let (px, py) = at(arm_deg, 40.0);
    // `off`: how far the arm's planet hole is off the planet axle (placement slop).
    let arm_at = |z: f64, off: f64| {
        part(
            [(slop, 0.0), (px + slop + off, py)]
                .iter()
                .map(|&(x, y)| cyl(DVec3::new(x, y, z), Gender::Female, SecKind::Round, 6.0))
                .collect(),
            vec![],
        )
    };
    let arm = arm_at(4.0, 0.0);
    let planet = part(
        vec![cyl(DVec3::new(px + slop, py, -5.0), Gender::Male, SecKind::Axle, 35.0)],
        vec![gear_feat(20, DVec3::new(px + slop, py, 0.0)), gear_feat(20, DVec3::new(px + slop, py, 20.0))],
    );
    let (tx, ty) = at(0.0, SWING_D);
    let parts = vec![
        frame(&[(0.0, 0.0), (tx, ty)]),
        tall_shaft(0.0, 0.0, &[(12, 0.0), (12, 20.0)]),
        arm,
        planet,
        tall_shaft(tx, ty, &[(12, 0.0)]),
        // A second arm plate above, on the shaft and the planet's axle 0.4 LDU off: a loop with
        // slop, which the arm and the planet axle (in round holes) could take up by sliding.
        arm_at(19.0, 0.4),
    ];
    let pivot = Line3 { point: DVec3::new(slop, 0.0, 0.0), dir: DVec3::Z };
    let turn = |a: u32| JointOverride { a, b: 1, kind: ForcedJoint::TurnSlide(Some(pivot)) };
    (parts, Overrides { joints: vec![turn(2), turn(5)], ..Default::default() })
}

#[test]
fn a_double_gear_swing_arm_off_its_shaft_is_one_swing_gear() {
    let (parts, ov) = double_swing(0.7, 2.5);
    let (_, mut m) = mech_with(&parts, &ov);
    assert_eq!(m.swings.len(), 1, "one swing for the arm, not one per sun mesh");
    let (sun, target) = (m.swings[0].sun, body(&m, 4));
    assert_eq!(sun, body(&m, 1));
    // Towards the target: engaged, the target turning with the sun (12:20:12).
    drive_sun(&mut m, -1);
    run(&mut m, 1.0);
    assert_eq!(m.swings[0].state, crate::SwingState::Engaged(-1));
    let (ws, wt) = (m.angular_velocity(sun).z, m.angular_velocity(target).z);
    assert!(ws.abs() > 3.0 && (wt - ws).abs() < 1e-9, "target {wt} for sun {ws}");
    // Away from it: the arm clears and the target stops.
    drive_sun(&mut m, 1);
    run(&mut m, 1.0);
    assert_eq!(m.swings[0].state, crate::SwingState::Clear(1));
    assert_eq!(m.relative_speed(target), Some(0.0));
    // Nothing swinging with the arm slid along its shaft, either way: the swing holds every
    // slide in its group. (White Lifter's near-parallel axes made the solver send them flying.)
    let slides: Vec<usize> = m.bodies.iter().filter_map(|b| b.slide_coord).collect();
    assert!(!slides.is_empty(), "the fixture has sliding joints");
    assert_eq!(m.swings[0].slides.len(), slides.len(), "the swing holds them all");
    for k in slides {
        assert!(m.q[k].abs() < 1e-6, "slide {k} moved {}", m.q[k]);
    }
}

// ------------------------------------------------------------------- guides (Tiny Stepper)

/// A stepper: two cranks (radius 40, at x = 0 and 80) turned in phase through an idler gear,
/// a rod on each up to a lifter pinned to both, and (with `walls`) frame parts touching the
/// lifter's ends. Parts: 0 frame, 1/2/3 shafts, 4/5 rods, 6 lifter, 7/8 walls.
fn stepper(walls: bool) -> (Vec<PartInst>, Overrides) {
    let round = |x: f64, y: f64, gender: Gender| cyl(DVec3::new(x, y, 10.0), gender, SecKind::Round, 10.0);
    let crank = |x: f64| {
        part(
            vec![cyl(DVec3::new(x, 0.0, -30.0), Gender::Male, SecKind::Axle, 40.0), round(x, 40.0, Gender::Male)],
            vec![gear_feat(16, DVec3::new(x, 0.0, 0.0))],
        )
    };
    let rod = |x: f64| part(vec![round(x, 40.0, Gender::Female), round(x, 120.0, Gender::Female)], vec![]);
    let mut lifter = part(vec![round(0.0, 120.0, Gender::Male), round(80.0, 120.0, Gender::Male)], vec![]);
    lifter.bounds = Some((DVec3::new(-10.0, 110.0, 20.0), DVec3::new(90.0, 130.0, 40.0)));
    let wall = |x0: f64, x1: f64| {
        let mut w = part(vec![], vec![]);
        w.bounds = Some((DVec3::new(x0, 100.0, 20.0), DVec3::new(x1, 160.0, 40.0)));
        w
    };
    let mut parts = vec![
        frame(&[(0.0, 0.0), (40.0, 0.0), (80.0, 0.0)]),
        crank(0.0),
        geared_shaft(40.0, 0.0, 16),
        crank(80.0),
        rod(0.0),
        rod(80.0),
        lifter,
    ];
    let mut ov = Overrides::default();
    if walls {
        parts.push(wall(-30.0, -10.0));
        parts.push(wall(90.0, 110.0));
        let rigid = |b: u32| JointOverride { a: 0, b, kind: ForcedJoint::Rigid };
        ov.joints = vec![rigid(7), rigid(8)];
    }
    (parts, ov)
}

/// Where the lifter's middle is after turning the cranks by `angle`.
fn lifter_after(walls: bool, angle: f64) -> (DVec3, Mechanism) {
    let (parts, ov) = stepper(walls);
    let (_, mut m) = mech_with(&parts, &ov);
    assert!(m.set_driver(body(&m, 1), 1.0));
    m.step(angle);
    let mid = DVec3::new(40.0, 120.0, 15.0);
    (m.poses[body(&m, 6) as usize].transform_point3(mid), m)
}

#[test]
fn a_lifter_between_walls_goes_straight_up_and_down() {
    let angle = 0.5;
    // Without the walls the lifter is free to swing sideways with its rods (a parallelogram):
    // nothing holds it in line.
    let (_, free) = lifter_after(false, angle);
    assert!(free.closures.iter().all(|c| c.kind != crate::ClosureKind::Slide));
    // Between the walls it only slides along them: no sideways motion, and the cranks lift it.
    let (p, m) = lifter_after(true, angle);
    assert!(m.closures.iter().any(|c| c.kind == crate::ClosureKind::Slide), "the walls guide it");
    assert!(m.islands.iter().all(|i| i.state != IslandState::Jammed && i.state != IslandState::Locked));
    assert!((p.x - 40.0).abs() < 1e-6, "no sideways motion: {p:?}");
    let rise = 40.0 * angle.dcos() + (80.0f64.powi(2) - (40.0 * angle.dsin()).powi(2)).sqrt() - 120.0;
    assert!((p.y - 120.0 - rise).abs() < 0.05, "slider-crank height: {} vs {}", p.y - 120.0, rise);
}

fn torque_table() -> kb_partdata::torque::TorqueTable {
    kb_partdata::torque::TorqueTable::load(&std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")).unwrap()
}

fn source(body: u32, stall: f64, working: f64) -> crate::torque::TorqueSource {
    crate::torque::TorqueSource { body, stall_ncm: stall, working_ncm: working, label: "test".into() }
}

#[test]
fn torque_triples_through_8_to_24_less_the_mesh_loss_and_a_clutch_gear_slips() {
    use crate::torque::{Strain, analyse};
    let parts = [frame(&[(0.0, 0.0), (40.0, 0.0)]), geared_shaft(0.0, 0.0, 8), geared_shaft(40.0, 0.0, 24)];
    let g = build(&parts);
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    let (input, output) = (body(&m, 1), body(&m, 2));
    m.set_driver(input, 1.0);
    m.step(1.0 / 240.0);
    let table = torque_table();
    let eta = table.efficiency.spur.eta;
    // A plain 24T: three times the torque, less one mesh's loss.
    let plain = |_| "x".to_string();
    let r = analyse(&m, &g, &parts, &table, &[source(input, 2.0, 1.0)], &plain);
    let out = r.shafts.iter().find(|s| s.body == output).unwrap();
    assert!((out.ideal_ncm - 6.0).abs() < 1e-9, "{out:?}");
    assert!((out.stall_ncm - 6.0 * eta).abs() < 1e-9, "{out:?}");
    assert!((out.working_ncm - 3.0 * eta).abs() < 1e-9, "{out:?}");
    assert_eq!((out.meshes, out.strain, out.limited_by), (1, Strain::Ok, None));
    let mesh = &r.meshes[0];
    assert_eq!((mesh.driver, mesh.driven, mesh.teeth), (input, output, (Some(8), Some(24))));
    assert!((mesh.in_ncm - 2.0).abs() < 1e-9 && (mesh.out_ncm - 6.0 * eta).abs() < 1e-9, "{mesh:?}");
    // The 24T a clutch gear (76019): 5.7 arrives, over its 5 N·cm, so it slips and passes 5.
    let clutch = |p: u32| if p == 2 { "76019".to_string() } else { "x".to_string() };
    let r = analyse(&m, &g, &parts, &table, &[source(input, 2.0, 1.0)], &clutch);
    let out = r.shafts.iter().find(|s| s.body == output).unwrap();
    assert!((out.demand_ncm - 6.0 * eta).abs() < 1e-9 && (out.stall_ncm - 5.0).abs() < 1e-9, "{out:?}");
    assert_eq!((out.strain, out.working_strain, out.limited_by), (Strain::Over, Strain::Near, Some(output)));
    // At 1.5 N·cm stall the clutch gear sees 4.3: between 2.5 and 5, it may slip.
    let r = analyse(&m, &g, &parts, &table, &[source(input, 1.5, 1.0)], &clutch);
    assert_eq!(r.shafts.iter().find(|s| s.body == output).unwrap().strain, Strain::Near);
    // A line per source, mesh and shaft.
    assert_eq!(r.lines(&|b| format!("body {b}")).len(), 1 + 1 + 2);
}

#[test]
fn a_worm_passes_torque_from_the_worm_and_self_locks_from_the_wheel() {
    let frame = part(
        vec![
            Conn { axis: DVec3::X, ..cyl(DVec3::new(-30.0, 0.0, 0.0), Gender::Female, SecKind::Round, 20.0) },
            cyl(DVec3::new(0.0, 37.5, -30.0), Gender::Female, SecKind::Round, 20.0),
        ],
        vec![],
    );
    let worm = part(
        vec![Conn { axis: DVec3::X, ..cyl(DVec3::new(-30.0, 0.0, 0.0), Gender::Male, SecKind::Axle, 60.0) }],
        vec![FeatureR::Worm { id: "w".into(), starts: 1, center: DVec3::ZERO, axis: DVec3::X, pitch_radius: 7.5, length: 40.0 }],
    );
    let parts = [frame, worm, geared_shaft(0.0, 37.5, 24)];
    let g = build(&parts);
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    let (bw, bg) = (body(&m, 1), body(&m, 2));
    m.set_driver(bw, 24.0);
    m.step(1.0 / 240.0);
    let table = torque_table();
    let stem = |_| String::new();
    let r = crate::torque::analyse(&m, &g, &parts, &table, &[source(bw, 1.0, 0.5)], &stem);
    let wheel = r.shafts.iter().find(|s| s.body == bg).unwrap();
    assert!((wheel.stall_ncm - 24.0 * table.efficiency.worm.eta).abs() < 1e-9, "{wheel:?}");
    assert!(!r.meshes[0].self_locking);
    // Driven from the wheel: nothing reaches the worm.
    let r = crate::torque::analyse(&m, &g, &parts, &table, &[source(bg, 1.0, 0.5)], &stem);
    assert!(r.meshes[0].self_locking, "{:?}", r.meshes);
    assert!(r.shafts.iter().all(|s| s.body != bw));
}

#[test]
fn a_rig_stands_on_the_part_holding_its_shafts_and_a_separate_rig_on_its_own() {
    // A bush on the first shaft makes that shaft's body the largest (two parts): the frame is
    // still the part the shafts turn in.
    let bush = |x: f64| part(vec![cyl(DVec3::new(x, 0.0, 2.0), Gender::Female, SecKind::Axle, 4.0)], vec![]);
    let rig = |dx: f64| vec![frame(&[(dx, 0.0), (dx + 40.0, 0.0)]), geared_shaft(dx, 0.0, 8), geared_shaft(dx + 40.0, 0.0, 24), bush(dx)];
    let mut parts = rig(0.0);
    parts.extend(rig(1000.0));
    parts.push(part(vec![], vec![]));
    let g = build(&parts);
    let mut m = Mechanism::build(&g, &parts, None);
    assert_eq!(body(&m, 1), body(&m, 3), "the bush is fixed on its shaft");
    // The rigs are alike: either is the model's ground, the other stands on its own frame.
    let (a, b) = (body(&m, 0), body(&m, 4));
    assert!(m.ground == a || m.ground == b, "a frame, not a shaft with its bush: {}", m.ground);
    assert_eq!(m.frames, vec![if m.ground == a { b } else { a }]);
    assert!(m.bodies[a as usize].grounded && m.bodies[b as usize].grounded);
    assert!(!m.bodies[body(&m, 8) as usize].grounded, "a part joined to nothing stays loose");
    // The second rig's gears turn while its frame holds still.
    assert!(m.set_driver(body(&m, 5), 1.0));
    m.step(0.1);
    assert!(m.poses[body(&m, 4) as usize].abs_diff_eq(DAffine3::IDENTITY, 1e-12));
    assert!(!m.poses[body(&m, 5) as usize].abs_diff_eq(DAffine3::IDENTITY, 1e-3));
}

/// A 24T gear on a frame shaft (axis Z at the origin, pitch radius 30) under racks along X whose
/// pitch line is at y = 30. The racks are one part sliding along X on two frame axles; `racks`
/// gives each rack's centre x and length.
fn rack_rig(racks: &[(f64, f64)]) -> [PartInst; 3] {
    rack_rig_at(racks, 30.0)
}

/// [`rack_rig`] with the racks' pitch line at y = `pitch_y` (30 meshes).
fn rack_rig_at(racks: &[(f64, f64)], pitch_y: f64) -> [PartInst; 3] {
    let along_x = |c: Conn| Conn { axis: DVec3::X, ..c };
    let frame = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0),
            along_x(cyl(DVec3::new(-150.0, 50.0, 10.0), Gender::Male, SecKind::Axle, 300.0)),
            along_x(cyl(DVec3::new(-150.0, 50.0, -10.0), Gender::Male, SecKind::Axle, 300.0)),
        ],
        vec![],
    );
    let features = racks
        .iter()
        .map(|&(x, length)| FeatureR::Rack {
            id: "r".into(),
            center: DVec3::new(x, pitch_y, 0.0),
            dir: DVec3::X,
            normal: DVec3::NEG_Y,
            length,
            face_width: 20.0,
            teeth: (length / 8.0) as u32,
        })
        .collect();
    let rack = part(
        vec![
            along_x(cyl(DVec3::new(-10.0, 50.0, 10.0), Gender::Female, SecKind::Round, 20.0)),
            along_x(cyl(DVec3::new(-10.0, 50.0, -10.0), Gender::Female, SecKind::Round, 20.0)),
        ],
        features,
    );
    [frame, geared_shaft(0.0, 0.0, 24), rack]
}

#[test]
fn a_rack_moves_a_pitch_radius_for_each_radian_of_its_gear() {
    // Two 1×4 racks end to end make one row of teeth; the gear starts halfway along the first.
    let parts = rack_rig(&[(0.0, 80.0), (80.0, 80.0)]);
    let g = build(&parts);
    assert_eq!(g.racks.len(), 1, "{:?}", g.racks);
    assert_eq!(g.racks[0].racks.len(), 2, "both racks are one row");
    assert!((g.racks[0].length - 160.0).abs() < 1e-9);
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    let (gear, rack) = (body(&m, 1), body(&m, 2));
    assert!(m.bodies[rack as usize].slide.is_some(), "the rack slides on the axles");
    assert!(m.set_driver(gear, 1.0));
    // A quarter turn: the rack moves 15π (47 LDU), across the joint between the two racks.
    for _ in 0..240 {
        m.step(std::f64::consts::FRAC_PI_2 / 240.0);
    }
    let w = m.angular_velocity(gear).z;
    let moved = m.poses[rack as usize].translation;
    // The pitch point (0, 30) moves as ω ẑ × (0, 30, 0) = (−30ω, 0, 0); so does the rack.
    assert!((moved.x + 15.0 * std::f64::consts::PI * w.signum()).abs() < 1e-6, "{moved:?}, ω {w}");
    assert!(moved.y.abs() < 1e-9 && moved.z.abs() < 1e-9);
    assert!(m.off_racks().is_empty());
}

#[test]
fn a_rack_a_little_off_its_gear_is_a_near_miss() {
    // Meshed: a rack mesh, no miss.
    let parts = rack_rig_at(&[(0.0, 80.0)], 30.0);
    let g = build(&parts);
    assert_eq!((g.racks.len(), kb_connect::rack_misses(&parts, &g).len()), (1, 0));
    // 4 LDU too far (the Saw a user sent): no mesh, one miss saying how far and which way.
    let parts = rack_rig_at(&[(0.0, 80.0)], 34.0);
    let g = build(&parts);
    assert!(g.racks.is_empty());
    let misses = kb_connect::rack_misses(&parts, &g);
    assert_eq!(misses.len(), 1, "{misses:?}");
    assert!((misses[0].off - 4.0).abs() < 1e-9, "{misses:?}");
    // 2 LDU into the gear: too close.
    let parts = rack_rig_at(&[(0.0, 80.0)], 28.0);
    let g = build(&parts);
    assert!((kb_connect::rack_misses(&parts, &g)[0].off + 2.0).abs() < 1e-9);
    // Far off: not taken for a miss.
    let parts = rack_rig_at(&[(0.0, 80.0)], 40.0);
    assert!(kb_connect::rack_misses(&parts, &build(&parts)).is_empty());
}

#[test]
fn a_gear_past_the_end_of_its_rack_turns_freely() {
    // A short rack: 20 LDU of teeth on either side of the gear (+ the slack) runs out in under
    // a radian.
    let parts = rack_rig(&[(0.0, 40.0)]);
    let mut m = mech(&parts);
    let (gear, rack) = (body(&m, 1), body(&m, 2));
    assert_eq!(m.racks.len(), 1);
    assert!(m.set_driver(gear, 1.0));
    for _ in 0..480 {
        m.step(1.0 / 240.0);
    }
    assert_eq!(m.off_racks(), vec![0], "two radians roll 60 LDU: off the teeth");
    let stopped = m.poses[rack as usize].translation.x;
    assert!(stopped.abs() > 20.0 && stopped.abs() < 23.0, "the rack stops where the teeth end: {stopped}");
    // The gear keeps turning; the rack stays.
    m.step(1.0 / 240.0);
    assert!((m.angular_velocity(gear).z.abs() - 1.0).abs() < 1e-9);
    assert!((m.poses[rack as usize].translation.x - stopped).abs() < 1e-12);
}

#[test]
fn a_wheel_cannot_turn_its_worm() {
    // The worm drives the 24T wheel; an 8T on the wheel is driven instead. A worm is self-locking:
    // nothing drives it from its own side, so it holds the wheel and the train cannot turn.
    let frame = part(
        vec![
            Conn { axis: DVec3::X, ..cyl(DVec3::new(-30.0, 0.0, 0.0), Gender::Female, SecKind::Round, 20.0) },
            cyl(DVec3::new(0.0, 37.5, -30.0), Gender::Female, SecKind::Round, 20.0),
            cyl(DVec3::new(0.0, 77.5, -30.0), Gender::Female, SecKind::Round, 20.0),
        ],
        vec![],
    );
    let worm = part(
        vec![Conn { axis: DVec3::X, ..cyl(DVec3::new(-30.0, 0.0, 0.0), Gender::Male, SecKind::Axle, 60.0) }],
        vec![FeatureR::Worm { id: "w".into(), starts: 1, center: DVec3::ZERO, axis: DVec3::X, pitch_radius: 7.5, length: 40.0 }],
    );
    let parts = [frame, worm, geared_shaft(0.0, 37.5, 24), geared_shaft(0.0, 77.5, 8)];
    let mut m = mech(&parts);
    let (bw, bg, bd) = (body(&m, 1), body(&m, 2), body(&m, 3));
    assert!(m.set_driver(bd, 1.0));
    m.step(0.1);
    let isl = m.island_of[m.bodies[bd as usize].coord.unwrap()];
    assert_eq!(m.islands[isl].state, IslandState::Jammed);
    assert_eq!(m.relative_speed(bw), Some(0.0));
    assert_eq!(m.relative_speed(bg), Some(0.0));
    // The worm's mesh is what stops it.
    assert!(m.conflicting_constraints(isl).iter().any(|o| matches!(o, crate::Origin::Coupling(ci) if m.couplings[*ci].worm)));
    // Driving the worm turns the train as before.
    m.remove_driver(bd);
    assert!(m.set_driver(bw, 24.0));
    m.step(0.1);
    assert!((m.relative_speed(bg).unwrap().abs() - 1.0).abs() < 1e-9);
    assert!((m.relative_speed(bd).unwrap().abs() - 3.0).abs() < 1e-9);
}

#[test]
fn a_rocker_driven_at_the_end_of_its_swing_starts_once_moved_off_the_dead_point() {
    // The crank-rocker above built at the rocker's end of swing: crank and coupler in line
    // (|AC| = 20 + 60 = 80, |DC| = 40: C = (70, 38.73), B a quarter of the way to it). Driving the
    // rocker there contradicts the loop: it binds.
    let c0 = DVec3::new(70.0, 1500f64.sqrt(), 0.0);
    let b0 = c0 * 0.25;
    let frame = bar(&[], &[(0.0, 0.0, -30.0), (60.0, 0.0, -30.0)]);
    let crank = bar(&[(0.0, 0.0, -30.0)], &[(b0.x, b0.y, -10.0)]);
    let coupler = bar(&[(b0.x, b0.y, -10.0)], &[(c0.x, c0.y, 10.0)]);
    let rocker = bar(&[(60.0, 0.0, -30.0), (c0.x, c0.y, 10.0)], &[]);
    let parts = [frame, crank, coupler, rocker];
    let mut m = mech(&parts);
    assert_eq!(m.closures.len(), 1, "one loop");
    let br = body(&m, 3);
    m.set_driver(br, 1.0);
    m.step(1.0 / 240.0);
    let isl = m.island_of[m.bodies[br as usize].coord.unwrap()];
    assert_eq!(m.islands[isl].state, IslandState::Bound, "at the dead point");
    // Turned back from the end of its swing (the way past it does not close), it runs.
    let (b, dq) = m.off_dead_point().expect("a pose nearby starts");
    assert_eq!(b, br);
    assert!(dq.abs() <= 5f64.to_radians(), "{}°", dq.to_degrees());
    assert_eq!(m.islands[isl].state, IslandState::Moving);
    for _ in 0..10 {
        m.step(1.0 / 240.0);
        assert_eq!(m.islands[isl].state, IslandState::Moving);
    }
}

/// The gears of an eccentric-gear linkage (a four-bar with a gear at each moving pivot): a
/// handle shaft A with a 40T and a crank shaft P turn in a stud-built wall; the crank carries a
/// 20T at C (20 LDU off P), a link from A holds a 24T idler at B in mesh with the 40T, and a link
/// from B holds it in mesh with the 20T. Parts: 0 wall, 1 brick on its stud, 2 handle shaft,
/// 3 crank arm, 4 crank shaft, 5 C shaft, 6 link BC, 7 B shaft, 8 link AB, 9 flag on the crank.
fn eccentric_gear_linkage() -> Vec<PartInst> {
    let (a, p) = (DVec3::ZERO, DVec3::new(-100.0, 24.0, 0.0));
    let c = p + DVec3::new(11.4, -16.4, 0.0).normalize() * 20.0;
    // B: 80 from A (40T + 24T) and 55 from C (24T + 20T), on the upper side.
    let (d, ac) = (c.distance(a), (c - a).normalize());
    let along = (80.0 * 80.0 - 55.0 * 55.0 + d * d) / (2.0 * d);
    let b = a + ac * along + DVec3::new(-ac.y, ac.x, 0.0) * (80.0 * 80.0 - along * along).sqrt();
    let b = if b.y > a.y { b } else { a + ac * along - DVec3::new(-ac.y, ac.x, 0.0) * (80.0 * 80.0 - along * along).sqrt() };
    let at = |v: DVec3, z: f64| DVec3::new(v.x, v.y, z);
    let hole = |v: DVec3, z: f64, kind| cyl(at(v, z), Gender::Female, kind, 10.0);
    let shaft = |v: DVec3, z: f64, len: f64, gear: Option<u32>| {
        part(vec![cyl(at(v, z), Gender::Male, SecKind::Axle, len)], gear.map(|t| gear_feat(t, at(v, 0.0))).into_iter().collect())
    };
    let stud = Conn {
        id: "stud".into(),
        spins: false,
        group: None,
        origin: DVec3::new(200.0, 0.0, 100.0),
        axis: -DVec3::Y,
        kind: ConnKind::Stud { height: 4.0 },
    };
    let wall = PartInst {
        bounds: Some((DVec3::new(190.0, 0.0, 90.0), DVec3::new(210.0, 8.0, 110.0))),
        ..part(vec![hole(a, -50.0, SecKind::Round), hole(p, -50.0, SecKind::Round), stud], vec![])
    };
    let brick = PartInst {
        xform: DAffine3::from_translation(DVec3::new(200.0, -24.0, 100.0)),
        data: Arc::new(ResolvedPart {
            conns: vec![],
            features: vec![],
            dropped: 0,
            takes_studs: Some(true),
            link: None,
            under: Default::default(),
        }),
        bounds: Some((DVec3::new(-10.0, 0.0, -10.0), DVec3::new(10.0, 24.0, 10.0))),
    };
    let q = p + DVec3::new(0.0, -40.0, 0.0);
    let crank = part(
        vec![hole(p, -30.0, SecKind::Axle), hole(c, -30.0, SecKind::Axle), cyl(at(q, -40.0), Gender::Male, SecKind::Round, 20.0)],
        vec![],
    );
    let flag = part(vec![hole(q, -40.0, SecKind::Round)], vec![]);
    vec![
        wall,
        brick,
        shaft(a, -50.0, 70.0, Some(40)),
        crank,
        shaft(p, -50.0, 30.0, None),
        shaft(c, -30.0, 35.0, Some(20)),
        part(vec![hole(b, -20.0, SecKind::Round), hole(c, -20.0, SecKind::Round)], vec![]),
        shaft(b, -20.0, 40.0, Some(24)),
        part(vec![hole(a, 10.0, SecKind::Round), hole(b, 10.0, SecKind::Round)], vec![]),
        flag,
    ]
}

#[test]
fn an_eccentric_gear_linkage_stands_on_its_wall_and_turns_exactly() {
    let parts = eccentric_gear_linkage();
    let g = build(&parts);
    let mut m = Mechanism::build(&g, &parts, None);
    // The crank joins more bodies (wall, link, flag) than the wall does, but the wall is built
    // with studs.
    assert_eq!(m.ground, body(&m, 0));
    assert_eq!(m.closures.len(), 1, "the four-bar closes");
    assert!(m.couplings.iter().all(|c| c.carrier_exact), "each mesh has the link holding both shafts as its carrier");
    let (handle, crank) = (body(&m, 2), body(&m, 4));
    let angle = |m: &Mechanism, b: u32| m.q[m.bodies[b as usize].coord.unwrap()];
    // One crank turn: the handle turns half a turn on the whole (40T to 20T through an idler),
    // unevenly, without binding.
    assert!(m.set_driver(crank, TAU));
    let isl = m.island_of[m.bodies[crank as usize].coord.unwrap()];
    for _ in 0..240 {
        m.step(1.0 / 240.0);
        assert_eq!(m.islands[isl].state, IslandState::Moving);
    }
    let (turned, handle_turned) = (angle(&m, crank), angle(&m, handle));
    assert!((turned.abs() - TAU).abs() < 1e-3, "{turned}");
    assert!((handle_turned / turned - 0.5).abs() < 1e-3, "handle {handle_turned} for crank {turned}");
}

#[test]
fn driving_an_eccentric_gear_linkage_by_its_handle_reaches_a_dead_point() {
    // The handle's speed against the crank's passes through zero twice a crank turn.
    let parts = eccentric_gear_linkage();
    let g = build(&parts);
    let mut m = Mechanism::build(&g, &parts, None);
    let handle = body(&m, 2);
    assert!(m.set_driver(handle, TAU / 2.0));
    let isl = m.island_of[m.bodies[handle as usize].coord.unwrap()];
    let bound = (0..480).any(|_| {
        m.step(1.0 / 240.0);
        m.islands[isl].state == IslandState::Bound
    });
    assert!(bound, "{:?}", m.islands[isl].state);
}

/// A two-way gearbox along X: an axle with a ridged extension in the middle and a driving ring on
/// it (ends at x = ±28), two 16T clutch gears free on the axle beside it (faces at x = ±29, so 1
/// LDU short of the ring), each meshing an output gear above it, and a lever turning about Z at
/// (0, −40) whose tongue (22 LDU out, at y = −18) rides in the ring's groove.
fn gearbox() -> Vec<PartInst> {
    let along = |axis: DVec3, origin: DVec3, gender: Gender, kind: SecKind, len: f64| Conn { axis, ..cyl(origin, gender, kind, len) };
    let x = |ox: f64, oy: f64, gender, kind, len| along(DVec3::X, DVec3::new(ox, oy, 0.0), gender, kind, len);
    let gear_x = |cx: f64, cy: f64| FeatureR::Gear {
        id: "g".into(),
        teeth: 16,
        kind: GearKind::Spur,
        center: DVec3::new(cx, cy, 0.0),
        axis: DVec3::X,
        pitch_radius: 20.0,
        face_width: 9.5,
        ref_dir: DVec3::Y,
        tooth_phase_deg: 0.0,
    };
    let clutch = |cx: f64, dir: f64| FeatureR::Clutch {
        id: "clutch".into(),
        center: DVec3::new(cx, 0.0, 0.0),
        axis: DVec3::X * dir,
        engage: 9.0,
        depth: 12.0,
    };
    let grouped = |c: Conn| Conn { group: Some("drivingring2".into()), ..c };
    let frame = part(
        vec![
            x(-100.0, 0.0, Gender::Female, SecKind::Round, 20.0),
            x(80.0, 0.0, Gender::Female, SecKind::Round, 20.0),
            x(-70.0, 40.0, Gender::Female, SecKind::Round, 15.0),
            x(55.0, 40.0, Gender::Female, SecKind::Round, 15.0),
            cyl(DVec3::new(0.0, -40.0, -30.0), Gender::Female, SecKind::Round, 20.0),
        ],
        vec![],
    );
    let axle =
        part(vec![x(-110.0, 0.0, Gender::Male, SecKind::Axle, 220.0), grouped(x(-30.0, 0.0, Gender::Male, SecKind::Axle, 60.0))], vec![]);
    let ring = part(
        vec![grouped(x(-28.0, 0.0, Gender::Female, SecKind::Axle, 56.0))],
        vec![FeatureR::DrivingRing {
            id: "ring".into(),
            center: DVec3::ZERO,
            axis: DVec3::X,
            groove_inner: 12.0,
            groove_outer: 18.0,
            groove_width: 10.0,
            half_length: 28.0,
        }],
    );
    let gear_a = part(vec![x(-49.0, 0.0, Gender::Female, SecKind::Round, 20.0)], vec![gear_x(-39.0, 0.0), clutch(-29.0, 1.0)]);
    let gear_b = part(vec![x(29.0, 0.0, Gender::Female, SecKind::Round, 20.0)], vec![gear_x(39.0, 0.0), clutch(29.0, -1.0)]);
    let out_a = part(vec![x(-60.0, 40.0, Gender::Male, SecKind::Axle, 30.0)], vec![gear_x(-39.0, 40.0)]);
    let out_b = part(vec![x(30.0, 40.0, Gender::Male, SecKind::Axle, 30.0)], vec![gear_x(39.0, 40.0)]);
    let lever = part(
        vec![cyl(DVec3::new(0.0, -40.0, -30.0), Gender::Male, SecKind::Axle, 40.0)],
        vec![FeatureR::Roller { id: "tongue".into(), center: DVec3::new(0.0, -18.0, 0.0), axis: DVec3::Z, radius: 2.0, length: 20.0 }],
    );
    vec![frame, axle, ring, gear_a, gear_b, out_a, out_b, lever]
}

#[test]
fn a_lever_shifts_a_driving_ring_between_two_clutch_gears() {
    use crate::ShiftState::{Engaged, Neutral};
    let parts = gearbox();
    let mut m = mech(&parts);
    assert_eq!(m.shifts.len(), 1);
    let r = &m.shifts[0];
    assert!(r.sides.iter().all(|s| s.as_ref().is_some_and(|s| (s.gap - 1.0).abs() < 1e-9)), "{:?}", r.sides);
    assert_eq!(r.state, Neutral);
    let (axle, out_a, out_b, lever) = (body(&m, 1), body(&m, 5), body(&m, 6), body(&m, 7));
    assert_eq!(m.shift_lever(0), Some(lever));
    let speed = |m: &Mechanism, b: u32| m.angular_velocity(b).x;
    m.set_driver(axle, 1.0);
    m.step(1.0 / 240.0);
    assert!(speed(&m, out_a).abs() < 1e-9 && speed(&m, out_b).abs() < 1e-9, "neutral drives nothing");

    // Into side 1 (+X): the lever turns until the ring is home in gear B, 1 + 12 LDU along.
    assert!(m.shift_to(0, Engaged(1)));
    assert!((m.shift_offset(0) - 13.0).abs() < 0.1, "{}", m.shift_offset(0));
    m.step(1.0 / 240.0);
    assert!((speed(&m, out_b) + 1.0).abs() < 1e-6, "B drives its output at −1: {}", speed(&m, out_b));
    assert!(speed(&m, out_a).abs() < 1e-9);
    // The stop holds the ring, however far the lever is pushed.
    m.set_driver(lever, if m.shift_rate(0) > 0.0 { 1.0 } else { -1.0 });
    for _ in 0..60 {
        m.step(1.0 / 240.0);
    }
    assert!(m.shift_offset(0) < 13.05, "{}", m.shift_offset(0));
    m.remove_driver(lever);

    // Over to side 0, then back to neutral.
    assert!(m.shift_to(0, Engaged(0)));
    m.step(1.0 / 240.0);
    assert!((speed(&m, out_a) + 1.0).abs() < 1e-6 && speed(&m, out_b).abs() < 1e-9);
    assert!(m.shift_to(0, Neutral));
    m.step(1.0 / 240.0);
    assert!(speed(&m, out_a).abs() < 1e-9 && speed(&m, out_b).abs() < 1e-9);

    // Let go half way in: it clicks back to the nearer detent (neutral at 5 LDU of 13). From
    // neutral, either way takes it out.
    m.set_driver(lever, 0.5);
    for _ in 0..240 {
        if m.shift_offset(0).abs() >= 5.0 {
            break;
        }
        m.step(1.0 / 240.0);
    }
    m.remove_driver(lever);
    assert!(m.shift_offset(0).abs() >= 5.0, "{}", m.shift_offset(0));
    assert_eq!(m.nearest_detent(0), Neutral);
    m.settle_shifts(lever);
    assert!(m.shift_offset(0).abs() < 0.1, "{}", m.shift_offset(0));
}

#[test]
fn a_gearbox_shifts_while_its_input_is_driven() {
    use crate::ShiftState::{Engaged, Neutral};
    let parts = gearbox();
    let mut m = mech(&parts);
    let (axle, out_a, out_b, lever) = (body(&m, 1), body(&m, 5), body(&m, 6), body(&m, 7));
    let speed = |m: &Mechanism, b: u32| m.angular_velocity(b).x;
    // The motor keeps the input turning; a hand turns the lever at the same time (as a Drive mode
    // drag of the lever does).
    m.set_driver(axle, 2.0);
    m.set_driver(lever, 1.0);
    let toward = if m.shift_rate(0) > 0.0 { 1 } else { 0 };
    for _ in 0..240 {
        m.step(1.0 / 240.0);
        if m.shifts[0].state != Neutral {
            break;
        }
    }
    assert_eq!(m.shifts[0].state, Engaged(toward));
    m.step(1.0 / 240.0);
    let (driven, idle) = if toward == 1 { (out_b, out_a) } else { (out_a, out_b) };
    assert!((speed(&m, driven) + 2.0).abs() < 1e-6, "the engaged side's output takes the drive: {}", speed(&m, driven));
    assert!(speed(&m, idle).abs() < 1e-9);
    // Back through neutral to the other side, still under drive: each output stops as the other
    // starts.
    m.set_driver(lever, -1.0);
    for _ in 0..480 {
        m.step(1.0 / 240.0);
        if m.shifts[0].state == Engaged(1 - toward) {
            break;
        }
    }
    assert_eq!(m.shifts[0].state, Engaged(1 - toward));
    m.step(1.0 / 240.0);
    assert!((speed(&m, idle) + 2.0).abs() < 1e-6 && speed(&m, driven).abs() < 1e-9);
    assert!((speed(&m, axle) - 2.0).abs() < 1e-9, "the input never slowed: {}", speed(&m, axle));
}

/// Contact stops: a collision world of boxes, each `(part, lo, hi)` on that part's body.
fn boxes(m: &Mechanism, items: &[(u32, [f32; 3], [f32; 3])]) -> crate::Collider {
    let items: Vec<kb_collide::Item> = items
        .iter()
        .map(|&(p, lo, hi)| kb_collide::Item {
            proxy: Arc::new(kb_collide::Proxy::cuboid(lo, hi, kb_collide::INSET)),
            xform: DAffine3::IDENTITY,
            body: body(m, p),
        })
        .collect();
    let item_part: Vec<u32> = items.iter().map(|it| m.bodies[it.body as usize].parts[0]).collect();
    let pairs = item_part.iter().flat_map(|&a| item_part.iter().map(move |&b| (a, b))).filter(|(a, b)| a < b).collect();
    crate::Collider {
        world: Arc::new(kb_collide::World::new(items, Vec::new(), &|_, _| None)),
        item_part: Arc::new(item_part),
        pairs,
        all: false,
        skip: Vec::new(),
        own_only: Vec::new(),
        gears: Vec::new(),
    }
}

/// The deepest overlap between parts of different bodies now (LDU): a stop holds parts touching,
/// within a hundredth of an LDU.
fn deepest_overlap(m: &Mechanism) -> f64 {
    let world = &m.collider.as_ref().unwrap().world;
    world.check(&m.poses).into_iter().filter_map(|(i, j)| world.touch(i, j, &m.poses, 1.0)).map(|t| -t.dist).fold(0.0, f64::max)
}

/// The way (±1 about Z) body `b` turns in the world when its island is driven as set up.
fn turns_about_z(m: &mut Mechanism, b: u32) -> f64 {
    m.step(1.0 / 240.0);
    let s = m.angular_velocity(b).z.signum();
    m.reset();
    s
}

#[test]
fn a_free_arm_stopped_by_the_frame_lets_its_planet_turn() {
    // Catch and Spin's robots in small: an arm turning freely on the driven shaft carries a 20T
    // planet meshing with the shaft's 12T. Nothing holds the arm, so least motion turns it with
    // the shaft (the planet stands still on it), until it meets a block on the frame 30° on.
    // Then the arm stands still and the drive goes into the planet instead.
    let parts = swing_parts(0.0, &[], false);
    let mut m = mech(&parts);
    assert!(m.swings.is_empty(), "no target: not a swing gear");
    let (sun, arm, planet) = (body(&m, 1), body(&m, 2), body(&m, 3));
    assert!(m.set_driver(sun, 1.0));
    let way = turns_about_z(&mut m, arm);
    assert!(way != 0.0, "the arm turns with the shaft");
    // The arm: a bar along +X through the shaft and the planet. The block: 10 LDU square, its
    // near side 30° round from the bar at 40 LDU out.
    let (bx, by) = at(30.0 * way, 45.0);
    let collider = boxes(
        &m,
        &[
            (2, [-10.0, -4.0, 2.0], [50.0, 4.0, 8.0]),
            (0, [bx as f32 - 5.0, by as f32 - 5.0, 0.0], [bx as f32 + 5.0, by as f32 + 5.0, 10.0]),
        ],
    );
    m.set_collider(Some(collider));
    let arm_angle = |m: &Mechanism| {
        let p = m.poses[arm as usize].transform_point3(DVec3::new(40.0, 0.0, 0.0));
        p.y.datan2(p.x).to_degrees() * way
    };
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    let stopped = arm_angle(&m);
    assert!(stopped > 15.0 && stopped < 30.0, "the arm stops short of the block: {stopped:.2}°");
    // Held where the arm meets the block's face (measured again each step: a point or a few).
    assert!(!m.stops.is_empty() && m.stops.iter().all(|s| s.parts == m.stops[0].parts), "{:?}", m.stops);
    assert!(deepest_overlap(&m) < 0.02, "nothing passes into the block: {}", deepest_overlap(&m));
    // Held: still in the world while the shaft turns, and the planet turns on it (12:20).
    m.step(1.0 / 240.0);
    let isl = m.island_of[m.bodies[sun as usize].coord.unwrap()];
    assert_eq!(m.islands[isl].state, IslandState::Moving);
    assert!(m.angular_velocity(arm).length() < 1e-3, "{:?}", m.angular_velocity(arm));
    assert!((m.angular_velocity(planet).z.abs() - 0.6).abs() < 1e-3, "{:?}", m.angular_velocity(planet));
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    assert!((arm_angle(&m) - stopped).abs() < 0.05, "{:.4}° → {:.4}°", stopped, arm_angle(&m));
    // Reversed, the arm leaves the block (a stop pushes, never pulls) and turns with the shaft.
    m.reverse_drivers();
    for _ in 0..24 {
        m.step(1.0 / 240.0);
    }
    assert!(m.stops.is_empty(), "released");
    assert!(arm_angle(&m) < stopped - 1.0, "{:.2}°", arm_angle(&m));
    assert!(m.angular_velocity(planet).z.abs() < 1e-6 || (m.angular_velocity(planet) - m.angular_velocity(arm)).length() < 1e-6);
}

#[test]
fn a_crank_driven_into_the_frame_stops_there() {
    // A driven shaft with a crank arm rigidly on it: the only freedom is the drive. A block on
    // the frame is in its way and named as a stop. Every contact holds (plan `sim-engine.md`,
    // D2a): the island stops at the block and says which stop holds it; nothing passes through.
    let parts = [frame(&[(0.0, 0.0)]), geared_shaft(0.0, 0.0, 8)];
    let mut m = mech(&parts);
    let shaft = body(&m, 1);
    assert!(m.set_driver(shaft, 1.0));
    let way = turns_about_z(&mut m, shaft);
    let (bx, by) = at(20.0 * way, 35.0);
    let collider = boxes(
        &m,
        &[(1, [-4.0, -4.0, 2.0], [40.0, 4.0, 8.0]), (0, [bx as f32 - 5.0, by as f32 - 5.0, 0.0], [bx as f32 + 5.0, by as f32 + 5.0, 10.0])],
    );
    m.set_collider(Some(collider));
    let k = m.bodies[shaft as usize].coord.unwrap();
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    let ii = m.island_of[k];
    assert_eq!(m.islands[ii].state, IslandState::AtLimit, "the drive is stopped");
    assert!(!m.islands[ii].at_stop.is_empty(), "by the stop at the block");
    assert_eq!(m.stops[m.islands[ii].at_stop[0]].parts, (1, 0));
    // The block starts about 10° round: the crank stands there, not past it.
    let turned = m.q[k].abs().to_degrees();
    assert!((5.0..25.0).contains(&turned), "{turned:.1}°");
    let held = m.q[k];
    for _ in 0..120 {
        m.step(1.0 / 240.0);
    }
    assert!((m.q[k] - held).abs() < 1e-6, "and stays: {} then {}", held, m.q[k]);
}

/// A four-bar driven by its crank and a two-gear train, run 2 s at 240 Hz, hash the state. With
/// the engine's `deterministic` build (the workspace's tests have it through `kb_engine`) every
/// platform must give these bits (plan engine-split E3).
#[test]
fn deterministic_run_gives_the_same_bits_everywhere() {
    if !kb_math::det::ON {
        return;
    }
    let b0 = DVec3::new(0.0, 20.0, 0.0);
    let c0 = four_bar_c(std::f64::consts::FRAC_PI_2, DVec3::new(60.0, 40.0, 0.0));
    let parts = [
        bar(&[], &[(0.0, 0.0, -30.0), (60.0, 0.0, -30.0)]),
        bar(&[(0.0, 0.0, -30.0)], &[(b0.x, b0.y, -10.0)]),
        bar(&[(b0.x, b0.y, -10.0)], &[(c0.x, c0.y, 10.0)]),
        bar(&[(60.0, 0.0, -30.0), (c0.x, c0.y, 10.0)], &[]),
    ];
    let mut m = mech(&parts);
    m.set_driver(body(&m, 1), 1.3);
    let gears = [frame(&[(0.0, 0.0), (40.0, 0.0)]), geared_shaft(0.0, 0.0, 8), geared_shaft(40.0, 0.0, 24)];
    let mut g = mech(&gears);
    g.set_driver(body(&g, 1), 2.0);
    let mut h = kb_math::det::StateHash::default();
    for _ in 0..480 {
        m.step(1.0 / 240.0);
        g.step(1.0 / 240.0);
    }
    assert!(m.q.iter().any(|q| q.abs() > 1.0) && g.q.iter().any(|q| q.abs() > 1.0), "both moved");
    for x in [&m, &g] {
        h.f64(x.t);
        h.f64s(&x.q);
        h.f64s(&x.qd);
        for p in &x.poses {
            h.affine(p);
        }
    }
    assert_eq!(h.finish(), 0x8F67_8155_7E29_9609, "state hash after 2 s: {:#X}", h.finish());
}

/// A crank-rocker whose crank is a 24T gear on a shaft, with an 8T on a shaft beside it. Ground
/// A = (0, 0), D = (100, 0); crank 40, coupler 120, rocker 100. `idler_first` puts the 8T's shaft
/// before the crank in the parts, which changes the body tree.
fn geared_crank_rocker(idler_first: bool) -> Vec<PartInst> {
    let (b0, c0) = (DVec3::new(0.0, 40.0, 0.0), {
        // |C - B| = 120, |C - D| = 100, the upper branch.
        let (b, d) = (DVec3::new(0.0, 40.0, 0.0), DVec3::new(100.0, 0.0, 0.0));
        let dist = b.distance(d);
        let a = (120.0_f64.powi(2) - 100.0_f64.powi(2) + dist * dist) / (2.0 * dist);
        let h = (120.0_f64.powi(2) - a * a).sqrt();
        b + (d - b) * (a / dist) + DVec3::new((d - b).y, -(d - b).x, 0.0) / dist * h * -1.0
    });
    let crank = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Axle, 40.0),
            cyl(DVec3::new(b0.x, b0.y, -10.0), Gender::Female, SecKind::Round, 20.0),
        ],
        vec![gear_feat(24, DVec3::ZERO)],
    );
    let idler = geared_shaft(-40.0, 0.0, 8);
    let coupler = bar(&[(b0.x, b0.y, -10.0)], &[(c0.x, c0.y, 10.0)]);
    // Two free pins, turning in both parts: the rocker's bearing and the joint at C.
    let rocker = bar(&[], &[(100.0, 0.0, -10.0), (c0.x, c0.y, -10.0)]);
    let pin_d = bar(&[(100.0, 0.0, -30.0), (100.0, 0.0, -10.0)], &[]);
    let pin_c = bar(&[(c0.x, c0.y, -10.0), (c0.x, c0.y, 10.0)], &[]);
    let frame = frame(&[(-40.0, 0.0), (0.0, 0.0), (100.0, 0.0)]);
    if idler_first {
        vec![frame, idler, crank, coupler, rocker, pin_d, pin_c]
    } else {
        vec![frame, crank, idler, coupler, rocker, pin_d, pin_c]
    }
}

#[test]
fn a_crank_rocker_driven_through_a_gear_passes_the_ends_of_the_rockers_swing() {
    let dt = 1.0 / 240.0;
    for idler_first in [true, false] {
        for rpm in [15.0, 30.0, 60.0, 90.0, 150.0, 300.0, 450.0] {
            let parts = geared_crank_rocker(idler_first);
            let mut m = mech(&parts);
            assert_eq!(m.closures.len(), 1, "one loop");
            let driven = body(&m, if idler_first { 1 } else { 2 });
            assert!(m.set_driver(driven, rpm * std::f64::consts::TAU / 60.0));
            let isl = m.island_of[m.bodies[driven as usize].coord.unwrap()];
            // Three crank turns, nine of the 8T.
            for step in 1..=(9.0 * 60.0 / rpm / dt) as usize {
                m.step(dt);
                assert_eq!(
                    m.islands[isl].state,
                    IslandState::Moving,
                    "idler first {idler_first}, {rpm} rpm, step {step}, residual {}, loop error {}",
                    m.islands[isl].velocity_residual,
                    m.islands[isl].loop_error
                );
            }
        }
    }
}

// Linear actuators' screws.

/// A frame with a shaft turning in its hole at the origin (the input) and a rod sliding along Z
/// at x = 40, tied by a screw of 3 LDU a turn that lets the rod go `travel` in and out. Returns
/// it and the input's and the rod's bodies.
fn actuator(travel: (f64, f64)) -> (Mechanism, crate::BodyId, crate::BodyId) {
    let rod = part(vec![cyl(DVec3::new(40.0, 0.0, -10.0), Gender::Male, SecKind::Axle, 40.0)], vec![]);
    let parts = [frame(&[(0.0, 0.0)]), geared_shaft(0.0, 0.0, 8), rod];
    let (_, mut m) = mech_with(&parts, &joint(0, 2, ForcedJoint::Slide(Some(z_line(40.0, 0.0)))));
    let (input, rod) = (body(&m, 1), body(&m, 2));
    let line = Line3 { point: DVec3::new(40.0, 0.0, 0.0), dir: DVec3::Z };
    m.add_screw(crate::screw::ScrewCoupling { body: m.ground, input, rod, line, lead: 3.0, travel });
    (m, input, rod)
}

#[test]
fn turning_an_actuators_input_moves_its_piston_by_the_lead() {
    let (mut m, input, _) = actuator((-50.0, 50.0));
    m.set_driver(input, std::f64::consts::TAU);
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    // One turn: 3 LDU out.
    assert!((m.screw_out(0) - 3.0).abs() < 1e-6, "{}", m.screw_out(0));
}

#[test]
fn pushing_an_actuators_piston_does_not_turn_it() {
    let (mut m, input, rod) = actuator((-50.0, 50.0));
    m.set_driver(rod, 10.0);
    for _ in 0..60 {
        m.step(1.0 / 240.0);
    }
    assert!(m.screw_out(0).abs() < 1e-9, "the piston held: {}", m.screw_out(0));
    let k = m.bodies[input as usize].coord.unwrap();
    assert!(m.q[k].abs() < 1e-9, "the input held: {}", m.q[k]);
    assert_ne!(m.islands[m.island_of[k]].state, IslandState::Moving);
}

#[test]
fn at_the_end_of_its_stroke_an_actuators_clutch_slips_and_turning_back_engages_it() {
    // 3 LDU of travel out: a turn takes it to the end, the input turns on for the second.
    let (mut m, input, _) = actuator((-50.0, 3.0));
    let k = m.bodies[input as usize].coord.unwrap();
    m.set_driver(input, std::f64::consts::TAU);
    for _ in 0..480 {
        m.step(1.0 / 240.0);
        assert!(m.screw_out(0) <= 3.0 + 1e-6, "{}", m.screw_out(0));
    }
    assert!((m.screw_out(0) - 3.0).abs() < 1e-3, "at the end: {}", m.screw_out(0));
    assert!((m.q[k] - 2.0 * std::f64::consts::TAU).abs() < 1e-6, "the input turned on: {}", m.q[k]);
    assert_eq!(m.islands[m.island_of[k]].state, IslandState::Moving, "nothing jams");
    // Turned back, the piston comes in at once.
    m.set_driver(input, -std::f64::consts::TAU);
    for _ in 0..120 {
        m.step(1.0 / 240.0);
    }
    assert!((m.screw_out(0) - 1.5).abs() < 0.05, "half a turn back: {}", m.screw_out(0));
}

// Cams.

/// A shaft turning in the frame at the origin (the cam) and an arm on a frame pin at x = 60 (the
/// follower); a lobe 0.3 rad high over half a turn, the hub (0) for the other half. With `kg`,
/// the arm weighs that much 40 LDU towards the cam, so it rests on it.
fn cam_and_arm(kg: f64) -> (Mechanism, usize, usize, crate::BodyId) {
    let parts = [frame(&[(0.0, 0.0), (60.0, 0.0)]), geared_shaft(0.0, 0.0, 8), bar(&[(60.0, 0.0, -30.0)], &[])];
    let mut m = mech(&parts);
    let (cam, arm) = (body(&m, 1), body(&m, 2));
    let n = 720;
    let profile: Vec<f64> = (0..n)
        .map(|i| {
            let a = i as f64 / n as f64;
            0.3 * if a < 0.25 {
                a * 4.0
            } else if a < 0.5 {
                (0.5 - a) * 4.0
            } else {
                0.0
            }
        })
        .collect();
    if kg > 0.0 {
        let mut masses = vec![crate::dynamics::BodyMass::default(); m.bodies.len()];
        masses[arm as usize] =
            crate::dynamics::BodyMass { mass_kg: kg, com: DVec3::new(20.0, 0.0, 0.0), inertia: glam::DMat3::IDENTITY * 1e-9 };
        m.spring_physics = Some(crate::dynamics::SpringPhysics {
            masses,
            stiffness: 0.0,
            damping: 0.0,
            gravity: crate::dynamics::GRAVITY,
            coulomb: Vec::new(),
        });
        // Weight from the start (not only once something moves it): the physics under test.
        m.weight = vec![Some(true); m.bodies.len()];
    }
    m.set_cams(vec![crate::cam::Cam {
        cam,
        follower: arm,
        profile,
        side: 1.0,
        parts: (1, 2),
        step: 0.0,
        far: false,
        travel: None,
        chain: None,
    }]);
    let (kc, kf) = (m.bodies[cam as usize].coord.unwrap(), m.bodies[arm as usize].coord.unwrap());
    assert_eq!(m.island_of[kc], m.island_of[kf], "the cam joins them in one island");
    m.set_driver(cam, TAU / 2.0);
    (m, kc, kf, cam)
}

#[test]
fn a_cam_lifts_its_follower_and_one_with_nothing_pulling_it_down_stays_up() {
    let (mut m, kc, kf, _) = cam_and_arm(0.0);
    let mut top: f64 = 0.0;
    for _ in 0..480 {
        m.step(1.0 / 240.0);
        let surface = m.cams[0].at(m.q[kc]).unwrap().0;
        assert!(m.q[kf] >= surface - 1e-3, "never into the lobe at {:.3}: {} vs {surface}", m.q[kc], m.q[kf]);
        top = top.max(m.q[kf]);
    }
    // Lifted to the top of the lobe, and left there: nothing brings it back down.
    assert!((top - 0.3).abs() < 0.01, "{top}");
    assert!((m.q[kf] - top).abs() < 1e-3, "stays up: {}", m.q[kf]);
}

#[test]
fn a_cam_lifts_a_follower_with_weight_and_it_falls_back_onto_the_hub() {
    let (mut m, kc, kf, cam) = cam_and_arm(0.02);
    let mut top: f64 = 0.0;
    let mut back_on_hub = false;
    for i in 0..480 {
        m.step(1.0 / 240.0);
        let surface = m.cams[0].at(m.q[kc]).unwrap().0;
        assert!(m.q[kf] >= surface - 1e-3, "never into the lobe at {:.3}: {} vs {surface}", m.q[kc], m.q[kf]);
        top = top.max(m.q[kf]);
        // Over the hub half of the turn it rests on the hub.
        if i > 300 && (m.q[kc] / TAU).fract() > 0.6 {
            back_on_hub |= m.q[kf].abs() < 1e-3;
        }
    }
    assert!((top - 0.3).abs() < 0.01, "lifted to the top of the lobe: {top}");
    assert!(back_on_hub, "fell back onto the hub: {}", m.q[kf]);
    // Turned back, it rides the lobe backwards too.
    m.set_driver(cam, -TAU / 2.0);
    for _ in 0..240 {
        m.step(1.0 / 240.0);
        let surface = m.cams[0].at(m.q[kc]).unwrap().0;
        assert!(m.q[kf] >= surface - 1e-3, "{} vs {surface}", m.q[kf]);
    }
}

#[test]
fn a_follower_built_on_the_top_of_its_lobe_has_weight_and_comes_down_with_it() {
    // Built resting on the lobe's highest point: the surface is under it all the way round.
    // Nothing set (Auto) and nothing has moved it, yet the cam holds it up, so gravity pulls it
    // from the start and it rides down the lobe as the cam turns.
    let (mut m, kc, kf, cam) = cam_and_arm(0.02);
    m.weight.clear();
    let n = 720;
    let mut cams = m.cams.clone();
    cams[0].profile = (0..n).map(|i| -0.15 * (1.0 - (TAU * i as f64 / n as f64).cos())).collect();
    m.set_cams(cams);
    let arm = m.cams[0].follower;
    assert!(m.on_cam(arm) && m.weighs(arm), "a follower on its cam weighs from the start");
    assert!(!m.weighs(cam), "the cam itself still waits to be moved");
    for _ in 0..240 {
        m.step(1.0 / 240.0);
        let surface = m.cams[0].at(m.q[kc]).unwrap().0;
        assert!(m.q[kf] >= surface - 1e-3, "never into the lobe: {} vs {surface}", m.q[kf]);
    }
    // Half a turn on: the lobe is 0.3 lower there, and the follower came down onto it.
    assert!(m.q[kf] < -0.25, "it fell with the lobe rather than float where it was built: {}", m.q[kf]);
    // Set never, it does float.
    m.reset();
    m.weight = vec![Some(false); m.bodies.len()];
    for _ in 0..240 {
        m.step(1.0 / 240.0);
    }
    assert!(m.q[kf].abs() < 1e-3, "never: it stays where it is built: {}", m.q[kf]);
}

/// An axle turning and sliding in a beam's round hole, with keyed parts on it either side of the
/// beam (touching it on the left, `gap` LDU off it on the right), and the axle's slide limit as
/// it is found when the joint has a slide coordinate (in a linkage loop, as in a model).
fn boxed_axle(gap: f64) -> (Mechanism, crate::BodyId, crate::BodyId) {
    let hole = |x: f64, sec: SecKind, g: Gender, len: f64| Conn { axis: DVec3::X, ..cyl(DVec3::new(x, 0.0, 0.0), g, sec, len) };
    let parts = [
        part(vec![hole(0.0, SecKind::Round, Gender::Female, 10.0)], vec![]),
        part(vec![hole(-15.0, SecKind::Axle, Gender::Male, 60.0)], vec![]),
        part(vec![hole(-10.0, SecKind::Axle, Gender::Female, 10.0)], vec![]),
        part(vec![hole(10.0 + gap, SecKind::Axle, Gender::Female, 10.0)], vec![]),
    ];
    let g = build(&parts);
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    let (beam, axle) = (body(&m, 0), body(&m, 1));
    assert_eq!((body(&m, 2), body(&m, 3)), (axle, axle), "the keyed parts move with the axle");
    let (lo, hi, source) = crate::limits::slide_travel(&g, &parts, axle, beam, DVec3::X, &|o| o == beam).expect("a travel");
    // Only a loop gives the turn its slide coordinate: give it one by hand.
    let k = m.coord_body.len();
    m.coord_body.push(axle);
    m.bodies[axle as usize].slide_coord = Some(k);
    m.limits.push(crate::Limit { on: crate::LimitOn::Coord(k), lo, hi, source, body: axle });
    (m, beam, axle)
}

#[test]
fn an_axle_boxed_in_on_its_beam_only_turns() {
    // Parts on the axle touch the beam on both sides: it slides only by the play, so the joint
    // is a turn, with the slide kept as a hidden limit.
    let (m, beam, axle) = boxed_axle(0.0);
    let l = m.limits.last().unwrap();
    assert_eq!(l.source, (crate::LimitSource::Blocked, crate::LimitSource::Blocked));
    assert!(m.limit_is_play(l), "{} .. {} is play", l.lo, l.hi);
    assert!(m.slide_is_play(axle, beam) && m.slide_is_play(beam, axle));
}

#[test]
fn an_axle_with_room_on_its_beam_still_slides() {
    // 10 LDU of room on one side: a real slide, listed with its limit.
    let (m, beam, axle) = boxed_axle(10.0);
    let l = m.limits.last().unwrap();
    assert!(!m.limit_is_play(l), "{} .. {} is a slide", l.lo, l.hi);
    assert!(!m.slide_is_play(axle, beam));
}

#[test]
fn the_test_drive_turns_the_fastest_shaft_of_the_train() {
    // 24 teeth on 8: the small gear's shaft is where a motor would be.
    let m = mech(&[frame(&[(0.0, 0.0), (40.0, 0.0)]), geared_shaft(0.0, 0.0, 24), geared_shaft(40.0, 0.0, 8)]);
    assert_eq!(m.test_drive_body(), Some(body(&m, 2)));
}

#[test]
fn of_two_trains_alike_the_test_drive_is_on_the_first_in_the_file() {
    // Two trains of 24 teeth on 8 that share nothing: the first listed is driven, whichever
    // way round they stand.
    for (first, second) in [(0.0, 200.0), (200.0, 0.0)] {
        let m = mech(&[
            frame(&[(0.0, first), (40.0, first), (0.0, second), (40.0, second)]),
            geared_shaft(0.0, first, 24),
            geared_shaft(40.0, first, 8),
            geared_shaft(0.0, second, 24),
            geared_shaft(40.0, second, 8),
        ]);
        assert_eq!(m.islands.iter().filter(|i| !i.couplings.is_empty()).count(), 2, "two trains");
        assert_eq!(m.test_drive_body(), Some(body(&m, 2)), "the first train's small gear");
    }
}

#[test]
fn the_test_drive_is_on_the_longer_of_two_runs_of_gears_a_linkage_joins() {
    // Two gears at y = 200 and three at y = 0, their first shafts joined by a coupler on crank
    // pins: one island. The run of three is the drive, though the other is listed first.
    let crank_pin = |mut shaft: PartInst, x: f64, y: f64| {
        let mut data = (*shaft.data).clone();
        data.conns.push(cyl(DVec3::new(x + 10.0, y, 10.0), Gender::Male, SecKind::Round, 20.0));
        shaft.data = Arc::new(data);
        shaft
    };
    let parts = [
        frame(&[(0.0, 200.0), (40.0, 200.0), (0.0, 0.0), (40.0, 0.0), (80.0, 0.0)]),
        crank_pin(geared_shaft(0.0, 200.0, 24), 0.0, 200.0),
        geared_shaft(40.0, 200.0, 8),
        crank_pin(geared_shaft(0.0, 0.0, 24), 0.0, 0.0),
        geared_shaft(40.0, 0.0, 8),
        geared_shaft(80.0, 0.0, 24),
        bar(&[], &[(10.0, 200.0, 10.0), (10.0, 0.0, 10.0)]),
    ];
    let m = mech(&parts);
    let isl = &m.islands[m.island_of[m.bodies[body(&m, 1) as usize].coord.unwrap()]];
    assert_eq!(isl.couplings.len(), 3, "one island with both runs");
    assert_eq!(m.test_drive_body(), Some(body(&m, 4)), "the small gear of the run of three");
}

/// A plunger sliding up and down (along Y, gravity's way) beside two shafts, each with a cam
/// under it: as a stepper's step on two crankshafts.
fn plunger_on_two_cams(kg: f64) -> (Mechanism, crate::BodyId, crate::BodyId, crate::BodyId) {
    let rod = part(vec![cyl(DVec3::new(30.0, 0.0, -30.0), Gender::Male, SecKind::Axle, 20.0)], vec![]);
    let parts = [frame(&[(0.0, 0.0), (60.0, 0.0)]), geared_shaft(0.0, 0.0, 8), geared_shaft(60.0, 0.0, 8), rod];
    let line = Line3 { point: DVec3::new(30.0, 0.0, 0.0), dir: DVec3::Y };
    let (_, mut m) = mech_with(&parts, &joint(0, 3, ForcedJoint::Slide(Some(line))));
    let (a, b, rod) = (body(&m, 1), body(&m, 2), body(&m, 3));
    let n = 360;
    // Lifts it 10 LDU (−Y) and back each turn.
    let profile: Vec<f64> = (0..n).map(|i| -5.0 * (1.0 - (TAU * i as f64 / n as f64).cos())).collect();
    let cam = |c, p| crate::cam::Cam {
        cam: c,
        follower: rod,
        profile: profile.clone(),
        side: -1.0,
        parts: (p, 3),
        step: 0.0,
        far: false,
        travel: None,
        chain: None,
    };
    if kg > 0.0 {
        let mut masses = vec![crate::dynamics::BodyMass::default(); m.bodies.len()];
        masses[rod as usize] =
            crate::dynamics::BodyMass { mass_kg: kg, com: DVec3::new(30.0, 0.0, 0.0), inertia: glam::DMat3::IDENTITY * 1e-9 };
        m.spring_physics = Some(crate::dynamics::SpringPhysics {
            masses,
            stiffness: 0.0,
            damping: 0.0,
            gravity: crate::dynamics::GRAVITY,
            coulomb: Vec::new(),
        });
        m.weight = vec![Some(true); m.bodies.len()];
    }
    m.set_cams(vec![cam(a, 1), cam(b, 2)]);
    m.set_driver(a, TAU);
    m.set_driver(b, TAU);
    (m, a, b, rod)
}

#[test]
fn a_plunger_on_two_cams_rides_both() {
    for kg in [0.0, 0.02] {
        let (mut m, a, _, rod) = plunger_on_two_cams(kg);
        let (ka, kr) = (m.bodies[a as usize].coord.unwrap(), m.bodies[rod as usize].coord.unwrap());
        let t = std::time::Instant::now();
        let mut top: f64 = 0.0;
        for _ in 0..240 {
            m.step(1.0 / 240.0);
            top = top.min(m.q[kr]);
            assert!(t.elapsed().as_secs() < 5, "kg {kg}: too slow at {:.3}", m.q[ka]);
        }
        eprintln!("kg {kg}: {:?} top {top} q {} cam {}", t.elapsed(), m.q[kr], m.q[ka]);
        assert!((top + 10.0).abs() < 0.2, "kg {kg}: lifted 10: {top}");
    }
}

// ------------------------------------------------------------------- chain cams

/// [`chain_rig`] with a shaft turning in a third hole of the frame (part 3, the follower; the
/// links start at 4), and a chain cam on it with a link's two faces made by hand: from a fifth
/// to two fifths of the way round, a link 0.2 rad thick crosses the follower's travel from
/// −0.25 to 0.25. Returns the mechanism, the follower's coordinate, and the speed of the first
/// shaft that takes the chain forward at 80 LDU/s.
fn chain_and_follower() -> (Mechanism, usize, f64) {
    let mut parts = vec![
        frame(&[(0.0, 0.0), (160.0, 0.0), (80.0, 200.0)]),
        geared_shaft(0.0, 0.0, 16),
        geared_shaft(160.0, 0.0, 16),
        part(vec![cyl(DVec3::new(80.0, 200.0, -30.0), Gender::Male, SecKind::Axle, 40.0)], vec![]),
    ];
    parts.extend(chain_n(&[(DVec3::ZERO, 16, false), (DVec3::new(160.0, 0.0, 0.0), 16, false)], 0));
    let mut m = mech(&parts);
    assert_eq!(m.chains.len(), 1);
    let length = m.chains[0].length();
    let (_, per) = m.chains[0].coef().expect("the chain follows its first shaft's coordinate");
    let n = 400;
    let face = |half: f64| -> Vec<f64> {
        (0..n)
            .map(|i| {
                let u = (i as f64 / n as f64 - 0.2) / 0.2;
                if (0.0..=1.0).contains(&u) { 0.5 * (u - 0.5) + half } else { f64::NAN }
            })
            .collect()
    };
    let (lo, hi) = (face(-0.1), face(0.1));
    let (link, follower) = (body(&m, 4), body(&m, 3));
    let cam = |profile: &[f64], other: &[f64], side: f64| crate::cam::Cam {
        cam: link,
        follower,
        profile: profile.to_vec(),
        side,
        parts: (4, 3),
        step: 0.0,
        far: side < 0.0,
        travel: None,
        chain: Some(crate::cam::ChainRide { drive: 0, length, other: other.to_vec() }),
    };
    m.set_cams(vec![cam(&hi, &lo, 1.0), cam(&lo, &hi, -1.0)]);
    let kf = m.bodies[follower as usize].coord.unwrap();
    let kw = m.bodies[body(&m, 1) as usize].coord.unwrap();
    assert_eq!(m.island_of[kf], m.island_of[kw], "the cam joins the follower to the chain's wheel");
    (m, kf, 80.0 / per)
}

/// Runs the chain `loops` times round at `speed` of its first shaft.
fn run_chain(m: &mut Mechanism, speed: f64, loops: f64) {
    let wheel = body(m, 1);
    m.drivers.clear();
    assert!(m.set_driver(wheel, speed));
    let length = m.chains[0].length();
    for _ in 0..(loops * length / 80.0 * 240.0) as usize {
        m.step(1.0 / 240.0);
    }
}

#[test]
fn a_chain_link_shoves_a_follower_and_leaves_it_where_it_pushed_it() {
    let (mut m, kf, speed) = chain_and_follower();
    // Half way round: the link's leading face met the follower at 0 and took it to 0.35.
    run_chain(&mut m, speed, 0.5);
    assert!((m.q[kf] - 0.35).abs() < 5e-3, "shoved to the end of the link's reach: {}", m.q[kf]);
    // The link gone, and round again: nothing brings it back, and the link passes under it.
    run_chain(&mut m, speed, 1.5);
    assert!((m.q[kf] - 0.35).abs() < 5e-3, "left where it was pushed: {}", m.q[kf]);
    assert!(m.chain_s(0).unwrap() > 1.9 * m.chains[0].length(), "the chain kept going");
}

#[test]
fn a_chain_link_coming_the_other_way_shoves_the_follower_back() {
    let (mut m, kf, speed) = chain_and_follower();
    // Backwards the link comes in above the follower (0.15..0.35) and its other face takes it
    // down to −0.35.
    run_chain(&mut m, -speed, 1.0);
    assert!((m.q[kf] + 0.35).abs() < 5e-3, "shoved the other way: {}", m.q[kf]);
    // Forwards again the link comes in over it and goes on up: it stays, clear of the link.
    run_chain(&mut m, speed, 1.0);
    assert!((m.q[kf] + 0.35).abs() < 5e-3, "left there: {}", m.q[kf]);
    // Set back in the link's way, it is taken up to 0.35.
    m.q[kf] = 0.0;
    m.update_poses();
    run_chain(&mut m, speed, 1.0);
    assert!((m.q[kf] - 0.35).abs() < 5e-3, "and back: {}", m.q[kf]);
}

#[test]
fn a_follower_the_link_arrives_across_goes_the_way_the_link_travels() {
    let (mut m, kf, speed) = chain_and_follower();
    // The link comes in at −0.35..−0.15: the follower at −0.3 is nearer its lower face, but the
    // link is going up.
    m.q[kf] = -0.3;
    m.update_poses();
    run_chain(&mut m, speed, 0.5);
    assert!((m.q[kf] - 0.35).abs() < 5e-3, "taken along with the link: {}", m.q[kf]);
}

/// A slotted lever: a crank (r = 20, about the origin) whose pin rides in the slot of a lever
/// turning on the frame 60 below it, set by hand as a pin in a slot.
fn slotted_lever() -> ([PartInst; 3], Overrides, Line3) {
    let frame = frame(&[(0.0, 0.0), (0.0, -60.0)]);
    let mut crank = part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Round, 20.0)], vec![]);
    crank.bounds = Some((DVec3::new(-5.0, -5.0, -10.0), DVec3::new(5.0, 25.0, -5.0)));
    let mut lever = part(vec![cyl(DVec3::new(0.0, -60.0, -30.0), Gender::Male, SecKind::Round, 20.0)], vec![]);
    lever.bounds = Some((DVec3::new(-5.0, -70.0, -5.0), DVec3::new(5.0, 90.0, 5.0)));
    let pin = Line3 { point: DVec3::new(0.0, 20.0, -5.0), dir: DVec3::Z };
    (
        [frame, crank, lever],
        Overrides { joints: vec![JointOverride { a: 2, b: 1, kind: ForcedJoint::Slot(Some(pin)) }], ..Default::default() },
        pin,
    )
}

#[test]
fn a_crank_drives_a_slotted_lever_through_a_pin_in_its_slot() {
    let (parts, ov, pin) = slotted_lever();
    let (g, mut m) = mech_with(&parts, &ov);
    let ch = g.channels.iter().find(|c| c.ends.is_some()).expect("the slot is a channel");
    assert_eq!((ch.roller, ch.sides.0), (1, 2), "the pin is the crank's, the slot the lever's");
    let (bc, bl) = (body(&m, 1), body(&m, 2));
    let isl = m.island_of[m.bodies[bc as usize].coord.unwrap()];
    assert_eq!(m.islands[isl].free_dof, 1, "crank and lever move as one");
    m.set_driver(bc, 1.0);
    let sign = m.bodies[bc as usize].axis.unwrap().dir.z.signum();
    for step in 1..=1508 {
        m.step(1.0 / 240.0);
        assert_eq!(m.islands[isl].state, IslandState::Moving, "step {step}");
        if step % 60 == 0 {
            let phi = std::f64::consts::FRAC_PI_2 + sign * m.t;
            let p = DVec3::new(20.0 * phi.cos(), 20.0 * phi.sin(), 0.0);
            // The lever points from its pivot at the pin: its long side (Y) turned that way.
            let want = (p - DVec3::new(0.0, -60.0, 0.0)).normalize();
            let got = m.poses[bl as usize].matrix3 * DVec3::Y;
            assert!(got.dot(want) > 1.0 - 1e-8, "step {step}: lever {got:?}, pin at {p:?}");
            // The pin stays on the slot's line.
            let at = m.poses[bc as usize].transform_point3(pin.point);
            let off = (at - m.poses[bl as usize].transform_point3(DVec3::new(0.0, -60.0, -5.0))).reject_from(got);
            assert!(off.truncate().length() < 1e-4, "step {step}: pin {off:?} off the slot");
        }
    }
}

#[test]
fn a_pin_stops_at_the_end_of_its_slot() {
    // The lever's slot ends 10 short of its end at y = 90: 60 past where the pin is built.
    let (parts, ov, _) = slotted_lever();
    let (g, m) = mech_with(&parts, &ov);
    let ends = g.channels.iter().find_map(|c| c.ends).unwrap();
    assert!((ends.0 + 80.0).abs() < 1e-9 && (ends.1 - 60.0).abs() < 1e-9, "{ends:?}");
    let l = m.limits.iter().find(|l| l.source.0 == crate::LimitSource::SlotEnd).expect("the slot's ends are a limit");
    assert_eq!((l.lo, l.hi), ends);
}

#[test]
fn a_nudge_carries_a_block_sideways_through_its_rod_and_crank_without_turning_it() {
    // A crank (about the origin), a rod on its pin and a block on the rod's end, all about Z.
    let frame = frame(&[(0.0, 0.0)]);
    let crank = bar(&[(0.0, 0.0, -30.0)], &[(0.0, 20.0, -10.0)]);
    let rod = bar(&[(0.0, 20.0, -10.0)], &[(0.0, 80.0, 10.0)]);
    let block = bar(&[(0.0, 80.0, 10.0)], &[]);
    let mut m = mech(&[frame, crank, rod, block]);
    let b = body(&m, 3);
    let gap = m.nudge(b, DVec3::new(4.0, 0.0, 0.0), DVec3::Y);
    assert!(gap < 1e-3, "{gap}");
    let pose = m.poses[b as usize];
    // Across to x = 4; along the slide (y) wherever the rod puts it.
    let knob = pose.transform_point3(DVec3::new(0.0, 80.0, 10.0));
    assert!((knob.x - 4.0).abs() < 1e-3 && knob.z == 10.0 && knob.y < 80.0, "{knob:?}");
    assert!((pose.matrix3 * DVec3::Y).dot(DVec3::Y) > 1.0 - 1e-6, "the block does not turn");
    assert!(m.closures.is_empty(), "nothing is left joined");
}

#[test]
fn a_rack_resting_on_its_gear_tilts_and_slides_over_it_and_stays_in_mesh() {
    // A saw: a crank (r = 20, about (150, 30)) carries one end of a frame whose rack lies on a
    // 24T gear (pitch radius 30, about the origin). Nothing but the gear holds the other end up.
    let frame = frame(&[(0.0, 0.0), (150.0, 30.0)]);
    let crank = bar(&[(150.0, 30.0, -30.0)], &[(150.0, 50.0, -10.0)]);
    let saw = part(
        vec![cyl(DVec3::new(150.0, 50.0, -10.0), Gender::Male, SecKind::Round, 20.0)],
        vec![FeatureR::Rack {
            id: "r".into(),
            center: DVec3::new(0.0, 30.0, 0.0),
            dir: DVec3::X,
            normal: DVec3::NEG_Y,
            length: 160.0,
            face_width: 20.0,
            teeth: 20,
        }],
    );
    let mut m = mech(&[frame, geared_shaft(0.0, 0.0, 24), crank, saw]);
    let (gear, crank, saw) = (body(&m, 1), body(&m, 2), body(&m, 3));
    assert_eq!(m.racks.len(), 1);
    let isl = m.island_of[m.bodies[crank as usize].coord.unwrap()];
    assert_eq!(m.islands[isl].free_dof, 1, "crank, saw and gear move as one");
    assert!(m.set_driver(crank, 1.0));
    let (mut tilt, mut turned): (f64, f64) = (0.0, 0.0);
    for step in 1..=1508 {
        m.step(1.0 / 240.0);
        assert_eq!(m.islands[isl].state, IslandState::Moving, "step {step}");
        assert!(m.off_racks().is_empty(), "step {step}: off the rack");
        // The gear's centre stays a pitch radius from the rack's pitch line.
        let pose = m.poses[saw as usize];
        let off = -(pose.matrix3 * DVec3::Y).dot(DVec3::ZERO - pose.transform_point3(DVec3::new(0.0, 30.0, 0.0))) - 30.0;
        assert!(off.abs() < 1e-3, "step {step}: {off} off mesh");
        tilt = tilt.max((pose.matrix3 * DVec3::X).y.abs());
        turned = turned.max((m.poses[gear as usize].matrix3 * DVec3::X).y.abs());
    }
    assert!(tilt > 0.1, "the frame rocks: {tilt}");
    assert!(turned > 0.3, "and rolls the gear: {turned}");
}
