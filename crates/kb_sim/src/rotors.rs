//! Motors' own output pieces (the orange axle hub of a PF motor, [`kb_partdata::schema::Motor::rotor`])
//! turning as the motor runs. A motor with an axle in it turns its hub with the axle; one with
//! nothing in it ([`kb_mech::UnconnectedMotor`]) still turns its hub, as the real motor does.
//! The part is drawn with that piece turned ([`rotors`] says how far); nothing else moves.

use glam::{DMat3, DVec3};
use kb_connect::PartInst;
use kb_mech::Mechanism;
use kb_partdata::FeatureR;
use smol_str::SmolStr;

/// A motor's output piece and how far it has turned from where the model has it.
#[derive(Debug, Clone, PartialEq)]
pub struct Rotor {
    /// The motor's graph part.
    pub part: u32,
    /// The piece's file in the motor's LDraw file (`47157.dat`).
    pub file: SmolStr,
    /// A point on the output axis and its direction, in the part's own frame.
    pub point: DVec3,
    pub axis: DVec3,
    /// How far it has turned about `axis` (rad), relative to the motor's housing.
    pub angle: f64,
}

/// Every motor's output piece that has turned, with its angle: an unconnected motor's from its
/// own run ([`kb_mech::UnconnectedMotor::angle`]), a connected one's from its output body
/// against its housing.
pub fn rotors(mech: &Mechanism, parts: &[PartInst]) -> Vec<Rotor> {
    let mut out = Vec::new();
    let mut push = |part: u32, axis: DVec3, angle: f64| {
        let Some(p) = parts.get(part as usize) else { return };
        let Some((outputs, file)) = p.data.features.iter().find_map(|f| match f {
            FeatureR::Motor { outputs, rotor: Some(file), .. } => Some((outputs, file)),
            _ => None,
        }) else {
            return;
        };
        let Some(&point) = outputs.first() else { return };
        let to_local = p.xform.matrix3.inverse();
        out.push(Rotor { part, file: file.clone(), point, axis: (to_local * axis).normalize_or(DVec3::Z), angle });
    };
    for m in &mech.unconnected_motors {
        push(m.part, m.axis, m.angle);
    }
    for m in &mech.motors {
        let (Some(h), Some(o)) = (mech.poses.get(m.housing as usize), mech.poses.get(m.output as usize)) else { continue };
        push(m.part, m.axis, turned_about(h.matrix3.inverse() * o.matrix3, m.axis));
    }
    out
}

/// How far `rot` turns about `axis` (rad, right-handed).
fn turned_about(rot: DMat3, axis: DVec3) -> f64 {
    let a = axis.normalize_or(DVec3::Z);
    let u = a.any_orthonormal_vector();
    let v = rot * u;
    a.dot(u.cross(v)).atan2(u.dot(v))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::timeline::Timeline;
    use glam::DAffine3;
    use kb_partdata::{Conn, ConnKind, Gender, ResolvedPart, SecKind, Section};
    use std::f64::consts::TAU;
    use std::sync::Arc;

    /// A PF M motor as its part data has it: an axle hole at its output that spins, and the
    /// orange hub `47157.dat` there. Turned so its output faces model −Y.
    fn motor() -> PartInst {
        let hole = Conn {
            id: "out".into(),
            spins: true,
            group: None,
            origin: DVec3::new(0.0, 0.0, 10.0),
            axis: DVec3::Z,
            kind: ConnKind::Cyl {
                gender: Gender::Female,
                sections: vec![Section { kind: SecKind::Axle, radius: 6.0, length: 10.0 }],
                caps: (false, false),
                friction: false,
            },
        };
        let feature = FeatureR::Motor {
            id: "motor".into(),
            model: "pf_m".into(),
            outputs: vec![DVec3::new(0.0, 0.0, 10.0)],
            rpm: 405.0,
            rotor: Some("47157.dat".into()),
        };
        PartInst {
            xform: DAffine3::from_rotation_x(TAU / 4.0),
            data: Arc::new(ResolvedPart {
                conns: vec![hole],
                features: vec![feature],
                dropped: 0,
                takes_studs: None,
                link: None,
                under: Default::default(),
            }),
            bounds: None,
        }
    }

    fn mech(parts: &[PartInst]) -> Mechanism {
        let g = kb_connect::build(parts);
        Mechanism::build(&g, parts, Some(g.cluster_of[0]))
    }

    #[test]
    fn a_motor_with_nothing_in_it_has_a_track_that_runs_it() {
        use crate::timeline::Target;
        let parts = [motor()];
        let mut m = mech(&parts);
        // Every motor has a track, so it shows on the Play tab: this one too.
        let mut tl = Timeline::for_mechanism(&m);
        assert_eq!(tl.tracks.iter().map(|t| t.target).collect::<Vec<_>>(), [Target::FreeMotor(0)]);
        let w = 405.0 * TAU / 60.0;
        tl.apply(&mut m, None, 0.0);
        assert!((m.unconnected_motors[0].speed - w).abs() < 1e-9);
        // Its knob: half speed backwards; paused, then off, it stands still.
        tl.tracks[0].rate = -0.5;
        tl.apply(&mut m, None, 0.0);
        assert!((m.unconnected_motors[0].speed + w / 2.0).abs() < 1e-9);
        tl.tracks[0].paused = true;
        tl.apply(&mut m, None, 0.0);
        assert_eq!(m.unconnected_motors[0].speed, 0.0);
        (tl.tracks[0].paused, tl.tracks[0].on) = (false, false);
        tl.apply(&mut m, None, 0.0);
        assert_eq!(m.unconnected_motors[0].speed, 0.0);
        // A controller wired to it has the say.
        tl.wired_free.insert(0, 1.0);
        tl.apply(&mut m, None, 0.0);
        assert!((m.unconnected_motors[0].speed - w).abs() < 1e-9);
    }

    #[test]
    fn a_motor_with_nothing_in_it_turns_its_own_hub() {
        let parts = [motor()];
        let mut m = mech(&parts);
        assert!(m.motors.is_empty(), "nothing is on its output");
        assert_eq!(m.unconnected_motors.len(), 1);
        // At rest nothing has turned.
        assert_eq!(rotors(&m, &parts)[0].angle, 0.0);

        // Simulate: the timeline runs it at its nominal speed, though it has no track.
        let tl = Timeline::default();
        let dt = 0.01;
        for _ in 0..3 {
            let t = m.t;
            tl.apply(&mut m, None, t);
            m.step(dt);
        }
        let r = &rotors(&m, &parts)[0];
        let w = 405.0 * TAU / 60.0;
        assert!((r.angle - w * 3.0 * dt).abs() < 1e-9, "{} vs {}", r.angle, w * 3.0 * dt);
        // About the output axis in the part's own frame, through the hub.
        assert_eq!((r.file.as_str(), r.point), ("47157.dat", DVec3::new(0.0, 0.0, 10.0)));
        assert!((r.axis - DVec3::Z).length() < 1e-9, "{:?}", r.axis);

        // A controller wired to it turned back half way: it turns the other way at half speed.
        let before = r.angle;
        let tl = Timeline { wired_free: [(0, -0.5)].into(), ..Timeline::default() };
        let t = m.t;
        tl.apply(&mut m, None, t);
        m.step(dt);
        let after = rotors(&m, &parts)[0].angle;
        assert!((after - (before - 0.5 * w * dt)).abs() < 1e-9, "{after}");

        // Switched off it stops; a reset puts it back where the model has it.
        let tl = Timeline { wired_free: [(0, 0.0)].into(), ..Timeline::default() };
        let t = m.t;
        tl.apply(&mut m, None, t);
        m.step(dt);
        assert_eq!(rotors(&m, &parts)[0].angle, after);
        m.reset();
        assert_eq!(rotors(&m, &parts)[0].angle, 0.0);
    }

    #[test]
    fn run_motors_and_the_motor_scale_turn_the_hub_too() {
        let parts = [motor()];
        let mut m = mech(&parts);
        m.run_motors();
        m.set_motor_scale(-2.0);
        m.step(0.01);
        let w = 405.0 * TAU / 60.0;
        assert!((rotors(&m, &parts)[0].angle + 2.0 * w * 0.01).abs() < 1e-9);
    }

    #[test]
    fn a_motor_turning_an_axle_turns_its_hub_with_it() {
        // An axle through the output hole: the hub turns as far as the axle does.
        let shaft = Conn {
            id: "axle".into(),
            spins: false,
            group: None,
            origin: DVec3::new(0.0, 0.0, 0.0),
            axis: DVec3::Z,
            kind: ConnKind::Cyl {
                gender: Gender::Male,
                sections: vec![Section { kind: SecKind::Axle, radius: 6.0, length: 40.0 }],
                caps: (false, false),
                friction: false,
            },
        };
        let axle = PartInst {
            xform: DAffine3::from_rotation_x(TAU / 4.0),
            data: Arc::new(ResolvedPart {
                conns: vec![shaft],
                features: vec![],
                dropped: 0,
                takes_studs: None,
                link: None,
                under: Default::default(),
            }),
            bounds: None,
        };
        let parts = [motor(), axle];
        let mut m = mech(&parts);
        assert_eq!((m.motors.len(), m.unconnected_motors.len()), (1, 0));
        assert_eq!(m.run_motors(), 1);
        m.step(0.01);
        let w = 405.0 * TAU / 60.0;
        let r = &rotors(&m, &parts)[0];
        assert!((r.angle.abs() - w * 0.01).abs() < 1e-6, "{}", r.angle);
    }

    #[test]
    fn the_angle_about_an_axis_is_signed() {
        let a = DVec3::new(0.0, -1.0, 0.0);
        assert!((turned_about(DMat3::from_axis_angle(a, 0.3), a) - 0.3).abs() < 1e-12);
        assert!((turned_about(DMat3::from_axis_angle(a, -0.3), a) + 0.3).abs() < 1e-12);
    }
}
