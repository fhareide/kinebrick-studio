//! U-joint ends bent onto their axles. A complete universal joint from Studio or LDraw (61903) is
//! one part drawn straight; split into its ends, an end whose axle comes in at an angle (the joint
//! is meant to bend) misses that axle and joins nothing. Such an end is turned about its cross
//! centre to line up with the axle, and set onto it (a small shift: the Cardan joint between the
//! ends only ties their angles, not where their crosses are).

use crate::PartInst;
use glam::{DAffine3, DQuat, DVec3};
use kb_math::det::Det;
use kb_partdata::{ConnKind, FeatureR, Gender, SecKind};

/// An end lines up with an axle at most this far off its shaft line (degrees, at least
/// [`MIN_TILT`]), and at most this far from its hole (LDU).
const MAX_TILT: f64 = 30.0;
const MIN_TILT: f64 = 0.5;
const REACH: f64 = 4.0;
/// The most an end is shifted onto its axle (LDU).
const MAX_SHIFT: f64 = 3.0;
/// Parts further than this from an end are not looked at (LDU).
const NEAR: f64 = 200.0;

/// For each part that `movable` allows (the pieces of split assemblies) and that is a U-joint end
/// whose axle comes in tilted: its transform bent onto the axle. Applied to `parts`, and returned
/// (part index, new transform).
pub fn bend_ujoint_ends(parts: &mut [PartInst], movable: &[bool]) -> Vec<(usize, DAffine3)> {
    let mut out = Vec::new();
    for i in 0..parts.len() {
        if !movable.get(i).copied().unwrap_or(false) {
            continue;
        }
        let Some(fit) = fit(parts, i) else { continue };
        parts[i].xform = fit;
        out.push((i, fit));
    }
    out
}

/// Part `i`'s transform bent onto the axle in its shaft hole, if it is a U-joint end with one.
fn fit(parts: &[PartInst], i: usize) -> Option<DAffine3> {
    let p = &parts[i];
    let (center, axis) = p.data.features.iter().find_map(|f| match f {
        FeatureR::UJoint { center, axis, .. } => Some((*center, *axis)),
        _ => None,
    })?;
    let c = p.xform.transform_point3(center);
    let a = (p.xform.matrix3 * axis).normalize_or_zero();
    // The middle of its shaft hole: its own axle hole along the shaft, else 20 LDU out (62520).
    let hole = p
        .data
        .conns
        .iter()
        .find_map(|k| match &k.kind {
            ConnKind::Cyl { gender: Gender::Female, .. } if (p.xform.matrix3 * k.axis).normalize_or_zero().dot(a).abs() > 0.999 => {
                Some(p.xform.transform_point3(k.origin + k.axis * k.length() * 0.5))
            }
            _ => None,
        })
        .unwrap_or(c + a * 20.0);
    // The nearest axle through the hole, tilted (if it were in line it would join already).
    let mut best: Option<(f64, DVec3, DVec3)> = None;
    for (j, q) in parts.iter().enumerate() {
        if j == i || q.xform.translation.distance(c) > NEAR {
            continue;
        }
        for k in &q.data.conns {
            let ConnKind::Cyl { gender: Gender::Male, sections, .. } = &k.kind else { continue };
            if !sections.iter().any(|s| s.kind == SecKind::Axle) {
                continue;
            }
            let o = q.xform.transform_point3(k.origin);
            let d = (q.xform.matrix3 * k.axis).normalize_or_zero();
            let tilt = d.dot(a).abs().min(1.0).dacos().to_degrees();
            let t = (hole - o).dot(d);
            let off = ((hole - o) - d * t).length();
            if !(MIN_TILT..=MAX_TILT).contains(&tilt) || off > REACH || t < 0.0 || t > k.length() {
                continue;
            }
            let score = off + tilt / 10.0;
            if best.is_none_or(|b| score < b.0) {
                best = Some((score, o, d * d.dot(a).signum()));
            }
        }
    }
    let (_, o, d) = best?;
    // Turned about the cross centre onto the axle's direction, then set onto its line.
    let turn = DAffine3::from_translation(c) * DAffine3::from_quat(DQuat::from_rotation_arc(a, d)) * DAffine3::from_translation(-c);
    let h = turn.transform_point3(hole);
    let shift = (o + d * (h - o).dot(d)) - h;
    (shift.length() <= MAX_SHIFT).then(|| DAffine3::from_translation(shift) * turn * p.xform)
}

#[cfg(test)]
mod tests {
    use super::*;
    use kb_partdata::{Conn, ResolvedPart, Section};
    use std::sync::Arc;

    fn part(xform: DAffine3, conns: Vec<Conn>, features: Vec<FeatureR>) -> PartInst {
        PartInst {
            xform,
            data: Arc::new(ResolvedPart { conns, features, dropped: 0, takes_studs: None, link: None, under: Default::default() }),
            bounds: None,
        }
    }

    #[test]
    fn an_end_bends_onto_the_tilted_axle_in_its_hole() {
        // The end's shaft points up (−y) from its cross at the origin; an axle comes into its hole
        // 4° off and 2 LDU aside (Flipswitch's flex joint).
        let end = part(
            DAffine3::from_rotation_x(std::f64::consts::FRAC_PI_2),
            vec![],
            vec![FeatureR::UJoint { id: "u".into(), center: DVec3::ZERO, axis: DVec3::Z, yoke: DVec3::X }],
        );
        let tilt = 4f64.to_radians();
        let d = DVec3::new(tilt.dsin(), -tilt.dcos(), 0.0);
        let axle = Conn {
            id: "a".into(),
            spins: false,
            group: None,
            origin: DVec3::new(2.0, 0.0, 0.0) - d * 10.0,
            axis: d,
            kind: ConnKind::Cyl {
                gender: Gender::Male,
                sections: vec![Section { kind: SecKind::Axle, radius: 6.0, length: 60.0 }],
                caps: (false, false),
                friction: false,
            },
        };
        let mut parts = vec![end, part(DAffine3::IDENTITY, vec![axle], vec![])];
        let a0 = (parts[0].xform.matrix3 * DVec3::Z).normalize();
        assert!((a0 - DVec3::NEG_Y).length() < 1e-9, "{a0}");
        let bent = bend_ujoint_ends(&mut parts, &[true, false]);
        assert_eq!(bent.len(), 1);
        let a1 = (parts[0].xform.matrix3 * DVec3::Z).normalize();
        assert!((a1 - d).length() < 1e-9, "along the axle now: {a1}");
        // Its hole is on the axle's line.
        let h = parts[0].xform.transform_point3(DVec3::Z * 20.0);
        let o = DVec3::new(2.0, 0.0, 0.0);
        assert!(((h - o) - d * (h - o).dot(d)).length() < 1e-9);
        // A part that may not move, or an axle already in line, is left alone.
        let mut again = parts.clone();
        assert!(bend_ujoint_ends(&mut again, &[true, false]).is_empty(), "in line now");
        assert!(bend_ujoint_ends(&mut parts, &[false, false]).is_empty());
    }
}
