//! *Connect to…*: what the geometry suggests between two parts (a joint, a gear mesh), and the
//! override set with a suggestion or an edited joint applied (`!KINEBRICK JOINT/MESH`).

use crate::conn_view::ConnView;
use kb_connect::{ForcedJoint, JointOverride, Line3, MeshOverride, Overrides};
use kb_partdata::{ConnKind, FeatureR};

/// The joint override of a pair (either order), if any.
pub fn joint_override(ov: &Overrides, a: u32, b: u32) -> Option<&JointOverride> {
    ov.joints.iter().find(|j| (j.a, j.b) == (a, b) || (j.a, j.b) == (b, a))
}

/// `ov` with the cam between graph parts `pair` switched on or off. Off is saved (`CAM … off`)
/// and holds when cams are looked for again; on, the pair is a saved cam again, to be measured.
pub fn with_cam(ov: &Overrides, pair: (u32, u32), on: bool) -> Overrides {
    let same = |x: (u32, u32)| x == pair || x == (pair.1, pair.0);
    let mut out = ov.clone();
    out.cams_off.retain(|&x| !same(x));
    if !on {
        out.cams_off.push(pair);
    } else if !out.cams.iter().any(|&x| same(x)) {
        out.cams.push(pair);
    }
    out
}

/// `ov` with the pair's joint override replaced (`None`: back to automatic).
pub fn with_joint(ov: &Overrides, a: u32, b: u32, kind: Option<ForcedJoint>) -> Overrides {
    let mut out = ov.clone();
    out.joints.retain(|j| !((j.a, j.b) == (a, b) || (j.a, j.b) == (b, a)));
    if let Some(kind) = kind {
        out.joints.push(JointOverride { a, b, kind });
    }
    out
}

/// What a proposal rests on, strongest first.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Basis {
    /// A connector line both parts share (or nearly).
    SharedAxis,
    /// Gears in mesh range.
    GearMesh,
    /// The parts touch.
    Touch,
    /// Nothing: they don't touch.
    Apart,
}

/// What *Connect to…* proposes between two parts.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Proposal {
    Joint(ForcedJoint),
    /// Drop the pair's edited joint: back to what the geometry gives.
    Remove,
    /// A gear mesh between two gear features (part, feature).
    Mesh((u32, u32), (u32, u32)),
    /// The first part slides on the second (its guide) along the line: a step of a stepper
    /// between its walls. What pushes it (a cam) and its weight move it; it doesn't stop against
    /// the walls it rubs along. Gravity comes on with it, for its weight to bring it back.
    SlideOn(kb_connect::Line3),
}

/// How far apart (LDU) and how far off parallel two connector lines may be to count as shared:
/// the near misses a pin a little out of its hole leaves.
const SHARED_DIST: f64 = 3.0;
const SHARED_COS: f64 = 0.9994; // 2°

/// The connection the geometry suggests between parts `p` and `q`, and why:
/// 1. a connector line they share (or nearly): an axle in an axle hole is rigid, anything else
///    turns about it;
/// 2. gears in mesh range: a gear mesh;
/// 3. the parts touch: rigid;
/// 4. otherwise rigid, flagged as not touching.
pub fn propose(c: &ConnView, p: u32, q: u32) -> Option<(Proposal, Basis, String)> {
    use kb_partdata::SecKind;
    // Pieces of one split assembly come from one line: an override can't name them apart.
    if c.line_of.get(p as usize)? == c.line_of.get(q as usize)? {
        return None;
    }
    let (pa, pb) = (c.parts.get(p as usize)?, c.parts.get(q as usize)?);
    // Cylinder connectors in world space: (the connector, its line, start and end points).
    let cyls = |part: &'_ kb_connect::PartInst| -> Vec<(kb_partdata::Conn, Line3, glam::DVec3, glam::DVec3)> {
        part.data
            .conns
            .iter()
            .filter(|k| matches!(k.kind, ConnKind::Cyl { .. }))
            .map(|k| {
                let o = part.xform.transform_point3(k.origin);
                let d = (part.xform.matrix3 * k.axis).normalize();
                (k.clone(), Line3 { point: o, dir: d }, o, o + d * k.length())
            })
            .collect()
    };
    let mut best: Option<(f64, Line3, bool)> = None;
    for (ka, la, sa, ea) in cyls(pa) {
        for (kb, lb, sb, eb) in cyls(pb) {
            if la.dir.dot(lb.dir).abs() < SHARED_COS {
                continue;
            }
            let dist = (lb.point - la.point).reject_from(la.dir).length();
            // Their stretches along the line overlap (within a little slack).
            let t = |x: glam::DVec3| (x - la.point).dot(la.dir);
            let (a0, a1) = (t(sa).min(t(ea)), t(sa).max(t(ea)));
            let (b0, b1) = (t(sb).min(t(eb)), t(sb).max(t(eb)));
            if dist > SHARED_DIST || a0 > b1 + 4.0 || b0 > a1 + 4.0 || best.is_some_and(|(d, ..)| dist >= d) {
                continue;
            }
            // In the middle of the overlap, an axle section in an axle section locks them.
            let mid = la.point + la.dir * ((a0.max(b0) + a1.min(b1)) * 0.5);
            let section =
                |k: &kb_partdata::Conn, line: &Line3| k.section_at((mid - line.point).dot(line.dir).clamp(0.0, k.length())).map(|s| s.kind);
            let locked = section(&ka, &la) == Some(SecKind::Axle) && section(&kb, &lb) == Some(SecKind::Axle);
            best = Some((dist, la, locked));
        }
    }
    if let Some((dist, line, axles)) = best {
        let off = if dist > 0.5 { format!(" ({dist:.1} LDU apart: a near miss)") } else { String::new() };
        return Some(if axles {
            (Proposal::Joint(ForcedJoint::Rigid), Basis::SharedAxis, format!("an axle in an axle hole: rigid{off}"))
        } else {
            (Proposal::Joint(ForcedJoint::Turn(Some(line))), Basis::SharedAxis, format!("they share an axis: turns about it{off}"))
        });
    }
    // Gears in mesh range.
    let gears = |part: &kb_connect::PartInst| -> Vec<(u32, glam::DVec3, glam::DVec3, f64)> {
        part.data
            .features
            .iter()
            .enumerate()
            .filter_map(|(i, f)| match f {
                FeatureR::Gear { center, axis, pitch_radius, .. } => {
                    Some((i as u32, part.xform.transform_point3(*center), (part.xform.matrix3 * *axis).normalize(), *pitch_radius))
                }
                _ => None,
            })
            .collect()
    };
    for (fa, ca, aa, ra) in gears(pa) {
        for (fb, cb, ab, rb) in gears(pb) {
            let dot = aa.dot(ab).abs();
            let d = (cb - ca).reject_from(aa).length();
            let parallel = dot > SHARED_COS && (d - (ra + rb)).abs() <= 3.0;
            let crossed = dot < 0.0524 && ca.distance(cb) <= ra + rb + 3.0;
            if parallel || crossed {
                return Some((Proposal::Mesh((p, fa), (q, fb)), Basis::GearMesh, "their gears are in mesh range: a gear mesh".into()));
            }
        }
    }
    // Touching: their boxes overlap (1 LDU slack).
    let world_box = |part: &kb_connect::PartInst| {
        let (lo, hi) = part.bounds?;
        let corners = (0..8).map(|i| {
            part.xform.transform_point3(glam::DVec3::new(
                if i & 1 == 0 { lo.x } else { hi.x },
                if i & 2 == 0 { lo.y } else { hi.y },
                if i & 4 == 0 { lo.z } else { hi.z },
            ))
        });
        Some(corners.fold((glam::DVec3::MAX, glam::DVec3::MIN), |(a, b), x| (a.min(x), b.max(x))))
    };
    let touch = match (world_box(pa), world_box(pb)) {
        (Some((a0, a1)), Some((b0, b1))) => (0..3).all(|k| a0[k] <= b1[k] + 1.0 && b0[k] <= a1[k] + 1.0),
        _ => false,
    };
    Some(if touch {
        (Proposal::Joint(ForcedJoint::Rigid), Basis::Touch, "they touch: rigid".into())
    } else {
        (Proposal::Joint(ForcedJoint::Rigid), Basis::Apart, "rigid, though they don't touch: check this is the part you meant".into())
    })
}

/// `ov` with a proposal applied between `p` and `q`.
pub fn with_proposal(ov: &Overrides, p: u32, q: u32, prop: Proposal) -> Overrides {
    match prop {
        Proposal::Joint(kind) => with_joint(ov, p, q, Some(kind)),
        Proposal::Remove => {
            let mut out = ov.clone();
            out.joints.retain(|j| !((j.a, j.b) == (p, q) || (j.a, j.b) == (q, p)));
            out
        }
        Proposal::Mesh(a, b) => {
            let mut out = ov.clone();
            out.meshes.retain(|o| !((o.a, o.b) == (a, b) || (o.a, o.b) == (b, a)));
            out.meshes.push(MeshOverride { a, b, on: true });
            out
        }
        Proposal::SlideOn(line) => {
            let mut out = with_joint(ov, p, q, Some(ForcedJoint::Slide(Some(line))));
            // Pushed up by a cam, it comes back down by its weight.
            out.set_gravity(true);
            out
        }
    }
}

#[cfg(test)]
mod cam_tests {
    use super::*;

    #[test]
    fn a_cam_switched_off_stays_off_and_one_switched_back_on_is_saved_again() {
        let saved = Overrides { cams: vec![(3, 8)], ..Default::default() };
        let off = with_cam(&saved, (3, 8), false);
        assert_eq!(off.cams_off, vec![(3, 8)]);
        // Off twice is one line, and the pair named the other way round is the same cam.
        assert_eq!(with_cam(&off, (8, 3), false).cams_off.len(), 1);
        // Its saved line may be gone by now (off is written alone): on puts it back.
        let read_back = Overrides { cams_off: vec![(3, 8)], ..Default::default() };
        let on = with_cam(&read_back, (3, 8), true);
        assert!(on.cams_off.is_empty());
        assert_eq!(on.cams, vec![(3, 8)]);
    }
}
