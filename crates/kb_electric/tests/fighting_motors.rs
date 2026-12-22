//! Roadmap P6 benchmark: two motors fighting through gears stall and draw current correctly, on a
//! shared PF battery box (plan `p6-dynamics.md` §3 test 3).

use glam::{DAffine3, DVec3};
use kb_connect::{PartInst, build};
use kb_electric::{Command, Electrics};
use kb_mech::dynamics::{DynInputs, Engine, GRAVITY, Losses, MotorDynamics};
use kb_mech::{Mechanism, MotorInfo};
use kb_partdata::motors::{DcParams, MotorCatalogue};
use kb_partdata::power::PowerTable;
use kb_partdata::{Conn, ConnKind, FeatureR, GearKind, Gender, ResolvedPart, SecKind, Section};
use std::sync::Arc;

fn data() -> std::path::PathBuf {
    std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")
}

fn cyl(origin: DVec3, gender: Gender, kind: SecKind, len: f64) -> Conn {
    Conn {
        id: "c".into(),
        spins: false,
        group: None,
        origin,
        axis: DVec3::Z,
        kind: ConnKind::Cyl { gender, sections: vec![Section { kind, radius: 6.0, length: len }], caps: (false, false), friction: false },
    }
}

fn part(conns: Vec<Conn>, features: Vec<FeatureR>) -> PartInst {
    PartInst {
        xform: DAffine3::IDENTITY,
        data: Arc::new(ResolvedPart { conns, features, dropped: 0, takes_studs: None, link: None, under: Default::default() }),
        bounds: None,
    }
}

/// A 24T on a shaft turning in a frame hole at x.
fn shaft24(x: f64) -> PartInst {
    let gear = FeatureR::Gear {
        id: "g".into(),
        teeth: 24,
        kind: GearKind::Spur,
        center: DVec3::new(x, 0.0, 0.0),
        axis: DVec3::Z,
        pitch_radius: 30.0,
        face_width: 9.5,
        ref_dir: DVec3::X,
        tooth_phase_deg: 0.0,
    };
    part(vec![cyl(DVec3::new(x, 0.0, -30.0), Gender::Male, SecKind::Axle, 40.0)], vec![gear])
}

/// Two PF Medium motors on 24T:24T, on one PF AA box; the second at `second`. Runs a second and
/// returns the electrics.
fn run(second: Command) -> (Electrics, Vec<f64>) {
    let frame = part(
        vec![
            cyl(DVec3::new(0.0, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0),
            cyl(DVec3::new(60.0, 0.0, -30.0), Gender::Female, SecKind::Round, 20.0),
        ],
        vec![],
    );
    let parts = [frame, shaft24(0.0), shaft24(60.0)];
    let g = build(&parts);
    let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
    for p in [1u32, 2] {
        let out = g.cluster_of[p as usize];
        let axis = m.bodies[out as usize].axis.unwrap().dir;
        let ground = m.ground;
        m.motors.push(MotorInfo { part: p, model: "pf_m".into(), housing: ground, output: out, axis, rpm: 405.0 });
    }
    let dc = DcParams::fit(MotorCatalogue::load(&data()).unwrap().get("pf_m").unwrap()).unwrap();
    let mut e = Electrics::new(vec![Some(dc), Some(dc)], PowerTable::load(&data()).unwrap().get("pf_aa_box").unwrap().clone());
    e.set(1, second);
    let mut d = MotorDynamics::new(vec![], Losses::default());
    let dt = 1.0 / 240.0;
    let mut omega = vec![0.0, 0.0];
    for _ in 0..240 {
        let drives = e.linearize(&omega, dt);
        let r = d.step(&mut m, &DynInputs { motors: &drives, forces: &[], gravity: GRAVITY }, dt);
        e.commit(&r.motor_omega, &r.motor_torque, dt);
        omega = r.motor_omega;
    }
    (e, omega)
}

#[test]
fn two_motors_fighting_on_one_battery_box_stall_and_sag_it() {
    let (e, omega) = run(Command::Run(1.0));
    assert!(omega.iter().all(|w| w.abs() < 1e-3), "{omega:?}");
    // Each draws V/R at stall, and the box sags by R_int · 2i: i = 9 / (R + 2·R_int).
    let r = e.ports[0].dc.unwrap().r_ohm;
    let i = 9.0 / (r + 2.0 * 0.9);
    for p in &e.ports {
        assert!((p.amps / i - 1.0).abs() < 0.01, "{} A vs {i} A", p.amps);
    }
    assert!((e.supplies[0].volts - (9.0 - 0.9 * 2.0 * i)).abs() < 0.01, "{} V", e.supplies[0].volts);
    assert!((e.supplies[0].amps / (2.0 * i) - 1.0).abs() < 0.01);
}

#[test]
fn reversed_they_help_each_other_at_no_load() {
    let (e, omega) = run(Command::Run(-1.0));
    let dc = e.ports[0].dc.unwrap();
    let w0 = dc.no_load_speed(e.supplies[0].volts);
    assert!((omega[0].abs() / w0 - 1.0).abs() < 0.02, "{omega:?} vs {w0}");
    assert!(e.ports.iter().all(|p| (p.amps.abs() / 0.065 - 1.0).abs() < 0.1), "{:?}", e.ports.iter().map(|p| p.amps).collect::<Vec<_>>());
}
