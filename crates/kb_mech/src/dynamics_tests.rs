//! Motor dynamics benchmarks (plan `docs/plans/p6-dynamics.md` §3) on synthetic gear trains.

use crate::dynamics::{BodyMass, DynInputs, DynReport, Engine, ExtForce, GRAVITY, LDU_M, Losses, MotorDrive, MotorDynamics};
use crate::tests::{body, cyl, frame, gear_feat, geared_shaft, mech, part};
use crate::{Mechanism, MotorInfo};
use glam::{DMat3, DVec3};
use kb_connect::PartInst;
use kb_math::det::Det;
use kb_partdata::motors::{DcParams, MotorCatalogue};
use kb_partdata::{Conn, FeatureR, Gender, SecKind};

const DT: f64 = 1.0 / 240.0;

fn pf_m() -> DcParams {
    let cat = MotorCatalogue::load(&std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")).unwrap();
    DcParams::fit(cat.get("pf_m").unwrap()).unwrap()
}

/// The motor's drive at supply `v` (the electrics' linearization, S07 §3).
fn drive(dc: &DcParams, v: f64) -> MotorDrive {
    let eta_kv = dc.gearbox_eff * dc.k_v;
    MotorDrive {
        torque0: eta_kv * v / dc.r_ohm,
        slope: eta_kv * dc.k_v / dc.r_ohm,
        friction: eta_kv * dc.i_noload_a,
        rotor_inertia: dc.rotor_inertia,
    }
}

/// A shaft turning in the frame hole at (x, y) with gears `(teeth, z)`.
fn shaft(x: f64, y: f64, gears: &[(u32, f64)]) -> PartInst {
    part(
        vec![cyl(DVec3::new(x, y, -30.0), Gender::Male, SecKind::Axle, 70.0)],
        gears.iter().map(|&(t, z)| gear_feat(t, DVec3::new(x, y, z))).collect(),
    )
}

/// Adds a motor on the frame turning `output`'s shaft.
fn add_motor(m: &mut Mechanism, part: u32, output: u32) {
    let axis = m.bodies[output as usize].axis.unwrap().dir;
    let ground = m.ground;
    m.motors.push(MotorInfo { part, model: "pf_m".into(), housing: ground, output, axis, rpm: 405.0 });
}

/// The 1:25 winch's parts.
fn winch_parts() -> [PartInst; 4] {
    [
        frame(&[(0.0, 0.0), (60.0, 0.0), (60.0, 60.0)]),
        shaft(0.0, 0.0, &[(8, 0.0)]),
        shaft(60.0, 0.0, &[(40, 0.0), (8, 10.0)]),
        shaft(60.0, 60.0, &[(40, 10.0)]),
    ]
}

/// The 1:25 winch: motor on an 8T, 8T:40T twice, a drum of radius [`DRUM_R`] on the last shaft.
/// Returns the mechanism, the drum body and the drum centre.
fn winch() -> (Mechanism, u32, DVec3) {
    let parts = winch_parts();
    let mut m = mech(&parts);
    let (a, c) = (body(&m, 1), body(&m, 3));
    add_motor(&mut m, 1, a);
    (m, c, DVec3::new(60.0, 60.0, 0.0))
}

const DRUM_R: f64 = 20.0;

/// Steady motor speed (rad/s) lifting `mass` kg on the winch after `secs`, with the rope on the
/// side the motor lifts when it turns forward. Also returns the reports.
fn lift(mass: f64, secs: f64, volts: f64) -> (f64, Vec<DynReport>) {
    lift_with(mass, secs, volts, Losses::default())
}

/// [`lift`] with mesh and joint losses.
fn lift_with(mass: f64, secs: f64, volts: f64, losses: Losses) -> (f64, Vec<DynReport>) {
    let (mut m, drum, centre) = winch();
    let dc = pf_m();
    // Which side lifts: turn the motor forward kinematically and see which way the rim moves.
    let side = {
        let mut k = m.clone();
        k.run_motors();
        k.step(DT);
        if k.point_velocity(drum, centre + DVec3::new(DRUM_R, 0.0, 0.0)).y < 0.0 { 1.0 } else { -1.0 }
    };
    let rim = centre + DVec3::new(side * DRUM_R, 0.0, 0.0);
    let mut dynamics = MotorDynamics::new(vec![], losses);
    let force = [ExtForce { body: drum, point: rim, force: GRAVITY * mass }];
    let motors = [drive(&dc, volts)];
    let mut reports = Vec::new();
    for _ in 0..(secs / DT) as usize {
        reports.push(dynamics.step(&mut m, &DynInputs { motors: &motors, forces: &force, gravity: GRAVITY }, DT));
    }
    (reports.last().unwrap().motor_omega[0], reports)
}

/// The analytic stall mass on the winch: `τ_stall·G/(g·r)` (no mesh losses yet, η = 1).
fn stall_mass() -> f64 {
    pf_m().stall_torque(9.0) * 25.0 / (GRAVITY.y * DRUM_R * LDU_M)
}

#[test]
fn a_pf_medium_through_1_to_25_stalls_at_the_predicted_load() {
    let m0 = stall_mass();
    // 11 N·cm × 25 / (9.81 m/s² × 8 mm) = 35 kg.
    assert!((m0 - 35.04).abs() < 0.1, "{m0}");
    let (below, _) = lift(0.97 * m0, 1.0, 9.0);
    let (above, r) = lift(1.03 * m0, 1.0, 9.0);
    assert!(below > 0.05, "lifts below the stall load: {below} rad/s");
    assert!(above.abs() < 1e-3, "holds above it: {above} rad/s");
    assert!(r.last().unwrap().stalled[0]);
}

#[test]
fn half_the_stall_load_runs_at_the_dc_operating_point() {
    let dc = pf_m();
    let (w, reports) = lift(0.5 * stall_mass(), 1.0, 9.0);
    let load = 0.5 * dc.stall_torque(9.0);
    let (expect, amps) = dc.operating_point(9.0, load);
    assert!((w / expect - 1.0).abs() < 0.02, "{w} vs {expect} rad/s");
    let t = reports.last().unwrap().motor_torque[0];
    assert!((t / load - 1.0).abs() < 0.02, "{t} vs {load} N·m");
    assert!((dc.current(9.0, w) / amps - 1.0).abs() < 0.02);
}

#[test]
fn a_flywheel_spins_up_with_the_motor_time_constant() {
    let parts = [frame(&[(0.0, 0.0)]), geared_shaft(0.0, 0.0, 8)];
    let mut m = mech(&parts);
    let a = body(&m, 1);
    add_motor(&mut m, 1, a);
    let dc = pf_m();
    let fly = 2e-4; // kg·m², about four times the rotor's
    let mut masses = vec![BodyMass::default(); m.bodies.len()];
    masses[a as usize] = BodyMass { mass_kg: 0.0, com: DVec3::ZERO, inertia: DMat3::from_diagonal(DVec3::splat(fly)) };
    let mut d = MotorDynamics::new(masses, Losses::default());
    let motors = [drive(&dc, 9.0)];
    let w0 = dc.no_load_speed(9.0);
    let t_expect = (fly + dc.rotor_inertia) * w0 / dc.stall_torque(9.0);
    let mut t = 0.0;
    let mut w = 0.0;
    while w < (1.0 - (-1.0f64).dexp()) * w0 && t < 1.0 {
        w = d.step(&mut m, &DynInputs { motors: &motors, forces: &[], gravity: GRAVITY }, DT / 10.0).motor_omega[0];
        t += DT / 10.0;
    }
    assert!((t / t_expect - 1.0).abs() < 0.05, "63% at {t} s, expected {t_expect} s");
}

/// Two motors on 24T:24T, the second at `v2` volts.
fn fight(v2: f64) -> DynReport {
    let parts = [frame(&[(0.0, 0.0), (60.0, 0.0)]), geared_shaft(0.0, 0.0, 24), geared_shaft(60.0, 0.0, 24)];
    let mut m = mech(&parts);
    let (a, b) = (body(&m, 1), body(&m, 2));
    add_motor(&mut m, 1, a);
    add_motor(&mut m, 2, b);
    let dc = pf_m();
    let mut d = MotorDynamics::new(vec![], Losses::default());
    let motors = [drive(&dc, 9.0), drive(&dc, v2)];
    let mut r = DynReport::default();
    for _ in 0..240 {
        r = d.step(&mut m, &DynInputs { motors: &motors, forces: &[], gravity: GRAVITY }, DT);
    }
    assert_eq!(d.leads().len(), 1, "one train, one lead");
    r
}

#[test]
fn two_motors_fighting_through_gears_stall_and_draw_stall_current() {
    let dc = pf_m();
    // Same voltage on both, on gears that turn opposite ways: they push against each other.
    let r = fight(9.0);
    assert!(r.motor_omega.iter().all(|w| w.abs() < 1e-3), "{r:?}");
    assert!(r.stalled.iter().all(|&s| s));
    for &w in &r.motor_omega {
        let amps = dc.current(9.0, w);
        assert!((amps / 0.85 - 1.0).abs() < 0.02, "{amps} A");
    }
    // Wired to help each other they turn at no-load speed, drawing no-load current.
    let r = fight(-9.0);
    let w0 = dc.no_load_speed(9.0);
    assert!((r.motor_omega[0].abs() / w0 - 1.0).abs() < 0.02, "{r:?}");
    assert!((r.motor_omega[1] + r.motor_omega[0]).abs() < 1e-9);
    assert!((dc.current(9.0, r.motor_omega[0].abs()) / 0.065 - 1.0).abs() < 0.05);
}

#[test]
fn energy_in_equals_energy_gained() {
    // Half the stall load for 10 s (no losses yet). The hanging weight is a force, not a body: the
    // work it takes from the drum is its potential energy gained, so motor work plus the force's
    // work (`work_in`) is the kinetic energy at the end.
    let (_, reports) = lift(0.5 * stall_mass(), 10.0, 9.0);
    let motor_work: f64 = reports.iter().map(|r| r.motor_torque[0] * r.motor_omega[0] * DT).sum();
    let net: f64 = reports.iter().map(|r| r.work_in).sum();
    let kinetic = reports.last().unwrap().kinetic;
    assert!(motor_work > 1.0, "{motor_work} J");
    assert!((net - kinetic).abs() < 0.01 * motor_work, "motor {motor_work} J, net {net} J, kinetic {kinetic} J");
}

/// Spur meshes at 95% (`data/torque.ron`), no joint drag: the winch's two meshes.
fn spur_losses() -> Losses {
    Losses { mesh_eta: vec![0.95; 8], ..Losses::default() }
}

#[test]
fn mesh_losses_lower_the_stall_load_by_the_train_efficiency() {
    let m0 = stall_mass() * 0.95 * 0.95;
    let (below, _) = lift_with(0.97 * m0, 1.0, 9.0, spur_losses());
    let (above, _) = lift_with(1.03 * m0, 1.0, 9.0, spur_losses());
    assert!(below > 0.05, "lifts below: {below} rad/s");
    assert!(above.abs() < 1e-3, "holds above: {above} rad/s");
    // The table gives the winch's two spur meshes 95%.
    let table = kb_partdata::torque::TorqueTable::load(&std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")).unwrap();
    let losses = Losses::from_table(&kb_connect::build(&winch_parts()), &table);
    assert_eq!(losses.mesh_eta, vec![0.95, 0.95]);
    assert!(losses.bushing_drag > 0.0 && losses.friction_joints.is_empty());
}

#[test]
fn energy_balances_with_losses_counted() {
    let losses = Losses { bushing_drag: 0.0002, ..spur_losses() };
    let (_, reports) = lift_with(0.5 * stall_mass() * 0.9, 10.0, 9.0, losses);
    let motor_work: f64 = reports.iter().map(|r| r.motor_torque[0] * r.motor_omega[0] * DT).sum();
    let net: f64 = reports.iter().map(|r| r.work_in - r.loss).sum();
    let lost: f64 = reports.iter().map(|r| r.loss).sum();
    let kinetic = reports.last().unwrap().kinetic;
    // About a tenth of the motor's work goes in the two meshes.
    assert!(lost > 0.08 * motor_work && lost < 0.12 * motor_work, "lost {lost} J of {motor_work} J");
    assert!((net - kinetic).abs() < 0.01 * motor_work, "motor {motor_work} J, net {net} J, kinetic {kinetic} J");
}

/// A worm on a motor (axis X at the origin) and a 24T wheel above it, with a weight of `mass` kg
/// hanging 20 LDU out on the wheel. Returns the motor's speed after a second at `volts`, with the
/// worm at 40% (or no losses at all).
fn worm_lift(mass: f64, volts: f64, losses: bool) -> f64 {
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
    let mut m = mech(&parts);
    let (w, wheel) = (body(&m, 1), body(&m, 2));
    add_motor(&mut m, 1, w);
    let dc = pf_m();
    let mut d = MotorDynamics::new(vec![], if losses { Losses { mesh_eta: vec![0.4; 4], ..Losses::default() } } else { Losses::default() });
    let force = [ExtForce { body: wheel, point: DVec3::new(20.0, 37.5, 0.0), force: GRAVITY * mass }];
    let motors = [if volts == 0.0 { MotorDrive::FREE } else { drive(&dc, volts) }];
    let mut r = DynReport::default();
    for _ in 0..240 {
        r = d.step(&mut m, &DynInputs { motors: &motors, forces: &force, gravity: GRAVITY }, DT);
    }
    r.motor_omega[0]
}

#[test]
fn a_weight_on_a_worm_wheel_does_not_turn_the_worm() {
    // 2 kg at 8 mm on the wheel: 0.16 N·m, far above the motor's friction.
    assert!(worm_lift(2.0, 0.0, true).abs() < 1e-6);
    // Without losses (no self-locking either) it would run back.
    assert!(worm_lift(2.0, 0.0, false).abs() > 1.0);
    // Powered, the motor lifts it either way round (24:1), paying the worm's 40%.
    let fwd = worm_lift(2.0, 9.0, true);
    let back = worm_lift(2.0, -9.0, true);
    assert!(fwd.abs() > 1.0 && back.abs() > 1.0, "{fwd} {back}");
    // One way lifts (costing load/0.4), the other lowers (the worm holding back): lifting is slower.
    assert!((fwd.abs() - back.abs()).abs() > 0.5, "{fwd} {back}");
}

#[test]
fn a_motor_winding_a_spring_stops_where_the_spring_holds_it() {
    // A motor turns a shaft with an arm; a spring from the arm's end (20 LDU out) to a point on the
    // frame 100 LDU away pulls back as the motor winds it. At 3 V the motor stops where the
    // spring's torque meets its own (within its friction).
    let parts = [frame(&[(0.0, 0.0)]), geared_shaft(0.0, 0.0, 8)];
    let mut m = mech(&parts);
    let a = body(&m, 1);
    add_motor(&mut m, 1, a);
    let (pa, pb) = (DVec3::new(20.0, 0.0, 0.0), DVec3::new(20.0, -100.0, 0.0));
    let ground = m.ground;
    m.springs.push(crate::Spring { a, b: ground, pa, pb, rest: 100.0, min: 0.0, ..Default::default() });
    let k = 4000.0; // N/m
    let mut d = MotorDynamics::new(vec![], Losses { springs: Some((k, 0.5)), ..Losses::default() });
    let dc = pf_m();
    let motors = [drive(&dc, 3.0)];
    let mut r = DynReport::default();
    for _ in 0..2400 {
        r = d.step(&mut m, &DynInputs { motors: &motors, forces: &[], gravity: GRAVITY }, DT);
    }
    assert!(r.motor_omega[0].abs() < 1e-3, "{r:?}");
    // The spring's torque about the shaft: r × F, F = k·stretch along the spring.
    let (wa, wb) = (m.poses[a as usize].transform_point3(pa), pb);
    let f = (wb - wa).normalize() * k * (wa.distance(wb) - 100.0) * LDU_M;
    let axis = m.poses[ground as usize].matrix3 * m.motors[0].axis;
    let spring = (wa * LDU_M).cross(f).dot(axis);
    let motor = motors[0].torque0;
    assert!(wa.distance(wb) > 101.0, "the spring is stretched: {}", wa.distance(wb));
    assert!((spring.abs() - motor).abs() <= motors[0].friction * 1.01, "spring {spring} N·m, motor {motor} N·m");
}

#[test]
fn a_free_friction_pin_in_a_turning_part_does_not_drag_the_motor() {
    // A motor turns a shaft that carries a round hole 20 LDU out, with a friction pin free in it
    // (BasketBall Shooter's case). Nothing holds the pin, so its friction carries it round with
    // the shaft: no relative motion, no drag at the motor.
    let mut hole = cyl(DVec3::new(20.0, 0.0, -10.0), Gender::Female, SecKind::Round, 20.0);
    hole.id = "h".into();
    let shaft = part(
        vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Axle, 40.0), hole],
        vec![gear_feat(8, DVec3::new(0.0, 0.0, 0.0))],
    );
    let mut pin = cyl(DVec3::new(20.0, 0.0, -10.0), Gender::Male, SecKind::Round, 20.0);
    if let kb_partdata::ConnKind::Cyl { friction, .. } = &mut pin.kind {
        *friction = true;
    }
    let parts = [frame(&[(0.0, 0.0)]), shaft, part(vec![pin], vec![])];
    let g = kb_connect::build(&parts);
    let mut m = crate::Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    let a = body(&m, 1);
    add_motor(&mut m, 1, a);
    let table = kb_partdata::torque::TorqueTable::load(&std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")).unwrap();
    let losses = Losses::from_table(&g, &table);
    assert_eq!(losses.friction_joints.len(), 1, "the pin turns on a friction joint");
    let dc = pf_m();
    let mut d = MotorDynamics::new(vec![], Losses { bushing_drag: 0.0, ..losses });
    let motors = [drive(&dc, 9.0)];
    let mut r = DynReport::default();
    for _ in 0..240 {
        r = d.step(&mut m, &DynInputs { motors: &motors, forces: &[], gravity: GRAVITY }, DT);
    }
    let w0 = dc.no_load_speed(9.0);
    assert!((r.motor_omega[0] / w0 - 1.0).abs() < 0.01, "{} vs {w0} rad/s", r.motor_omega[0]);
    assert!(r.loss.abs() < 1e-9, "{}", r.loss);
}

/// A motor on a shaft in the frame, and a winch drum of radius [`DRUM_R`] on it, held by a slip
/// clutch slipping at `limit` N·m (`None`: a clutch that only slips to save a jam). Returns the
/// mechanism, the shaft's and the drum's bodies, and the clutch's coupling.
fn clutch_winch(limit: Option<f64>) -> (Mechanism, u32, u32, usize) {
    use kb_connect::{ForcedJoint, JointOverride, Line3, Overrides, RatioOverride};
    let parts = [
        frame(&[(0.0, 0.0)]),
        part(vec![cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Male, SecKind::Axle, 70.0)], vec![]),
        part(vec![cyl(DVec3::new(0.0, 0.0, 0.0), Gender::Female, SecKind::Axle, 10.0)], vec![]),
    ];
    let line = Line3 { point: DVec3::new(0.0, 0.0, 5.0), dir: DVec3::Z };
    let ov = Overrides {
        joints: vec![JointOverride { a: 1, b: 2, kind: ForcedJoint::Turn(Some(line)) }],
        clutches: vec![RatioOverride { a: 1, b: 2, a_axis: line, b_axis: line, ratio: 1.0 }],
        ..Overrides::default()
    };
    let (g, problems) = kb_connect::build_with(&parts, &[], &ov);
    assert!(problems.is_empty(), "{problems:?}");
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    let (shaft, drum) = (body(&m, 1), body(&m, 2));
    assert_ne!(shaft, drum, "the drum turns on the shaft");
    add_motor(&mut m, 1, shaft);
    m.clutch_torque = limit;
    let clutch = m.couplings.iter().position(|c| c.clutch).expect("a clutch coupling");
    (m, shaft, drum, clutch)
}

/// After a second lifting `mass` kg on the clutch winch: how far the shaft and the drum turned
/// (rad), and whether the clutch was slipping.
fn clutch_lift(mass: f64) -> (f64, f64, bool) {
    let (mut m, shaft, drum, clutch) = clutch_winch(Some(0.0375));
    let rim = DVec3::new(DRUM_R, 0.0, 0.0);
    // The rope hangs on the side that rises as the motor turns forward.
    let side = {
        let mut k = m.clone();
        k.run_motors();
        k.step(DT);
        if k.point_velocity(drum, rim).y < 0.0 { 1.0 } else { -1.0 }
    };
    let force = [ExtForce { body: drum, point: rim * side, force: GRAVITY * mass }];
    let mut dynamics = MotorDynamics::new(vec![], Losses::default());
    let motors = [drive(&pf_m(), 9.0)];
    let turned = |m: &Mechanism, b: u32| m.angular_velocity(b).length();
    let (mut a, mut d) = (0.0, 0.0);
    for _ in 0..240 {
        dynamics.step(&mut m, &DynInputs { motors: &motors, forces: &force, gravity: GRAVITY }, DT);
        a += turned(&m, shaft) * DT;
        d += turned(&m, drum) * DT;
    }
    (a, d, m.is_slipping(clutch))
}

#[test]
fn a_slip_clutch_lifts_a_light_load_and_slips_under_a_heavy_one() {
    // 3.75 N·cm on an 8 mm drum holds 0.48 kg; a PF Medium alone lifts several kilograms.
    let (shaft, drum, slipping) = clutch_lift(0.3);
    assert!(shaft > 1.0 && (drum - shaft).abs() < 1e-6 && !slipping, "lifts: shaft {shaft}, drum {drum}");
    let (shaft, drum, slipping) = clutch_lift(0.7);
    assert!(shaft > 1.0, "the motor runs on: {shaft}");
    assert!(drum < 0.05 * shaft && slipping, "the drum stays: shaft {shaft}, drum {drum}");
}

#[test]
fn an_ideal_motor_turns_a_clutch_on_until_its_drum_reaches_a_limit_then_the_clutch_slips() {
    let (mut m, shaft, drum, clutch) = clutch_winch(None);
    let (k, ks) = (m.bodies[drum as usize].coord.unwrap(), m.bodies[shaft as usize].coord.unwrap());
    // The drum turns on the shaft: its turn in the world is both together.
    assert_eq!(m.bodies[drum as usize].parent, Some(shaft));
    m.set_coaxial_limit(ks, k, 1, Some((-1.0, 0.5)), crate::LimitSource::Override);
    m.set_driver(shaft, 1.0);
    for _ in 0..240 {
        m.step(DT);
    }
    assert!((m.q[ks] - 1.0).abs() < 1e-6, "the shaft keeps its speed: {}", m.q[ks]);
    assert!(m.is_slipping(clutch), "slipping at the limit");
    // The drum's own coordinate turns it against the shaft: in the world it stopped at the limit.
    let world = m.q[ks] + m.q[k];
    assert!(world < 0.5 + 1e-3, "held at the limit: {world}");
}
