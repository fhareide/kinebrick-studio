//! Slip clutches (plan `mechanism-coverage.md`, phase 4): the 24-tooth clutch gear (76019 /
//! 60c01 / 76244) turns its axle until the train past it would jam, then slips on it. In the
//! graph the gear turns on its axle (a joint) and a clutch coupling holds the two 1:1; the
//! mechanism lets go of that coupling while gripping would jam (or, with Real motors, while the
//! torque through it passes its rating). A clutch locked by the model (`CLUTCH a=… locked`)
//! stays keyed to its axle like any gear.

use glam::DVec3;
use kb_connect::{ForcedJoint, JointOverride, Line3, PartInst, RatioOverride};
use kb_mesh::{MeshKey, Scene};
use kb_partdata::torque::LimitKind;
use kb_partdata::{ConnKind, Gender, SecKind};

/// An axle this near the hole's line, and inside it, passes through it (LDU).
const THROUGH: f64 = 2.0;

/// The part stems the torque table rates as slipping, and the torque they slip at (N·m): the
/// middle of the rated range.
fn rated() -> Vec<(String, f64)> {
    let Ok(data) = crate::real_motors::data() else { return Vec::new() };
    data.torque
        .limits
        .iter()
        .filter(|l| l.kind == LimitKind::Slip)
        .flat_map(|l| l.parts.iter().map(move |p| (p.to_ascii_lowercase(), (l.low_ncm + l.high_ncm) * 0.5 / 100.0)))
        .collect()
}

/// The torque a slip clutch slips at (N·m), when the data has one.
pub fn slip_torque() -> Option<f64> {
    rated().first().map(|&(_, t)| t)
}

/// The graph parts that are slip clutches.
pub fn clutch_parts(scene: &Scene, part_of: &[Option<u32>]) -> Vec<u32> {
    let rated = rated();
    scene
        .instances
        .iter()
        .zip(part_of)
        .filter_map(|(inst, &p)| match &inst.mesh {
            MeshKey::Library(n) if rated.iter().any(|(s, _)| s.eq_ignore_ascii_case(n.stem())) => p,
            _ => None,
        })
        .collect()
}

/// Clutch gear `p`'s axle: the part whose axle passes through its axle hole, and the hole's line.
fn axle_of(parts: &[PartInst], p: u32) -> Option<(u32, Line3)> {
    let gear = &parts[p as usize];
    gear.data.conns.iter().find_map(|h| {
        let ConnKind::Cyl { gender: Gender::Female, sections, .. } = &h.kind else { return None };
        if !sections.iter().any(|s| s.kind == SecKind::Axle) {
            return None;
        }
        let dir = (gear.xform.matrix3 * h.axis).normalize_or_zero();
        let centre = gear.xform.transform_point3(h.origin) + dir * (h.length() * 0.5);
        let q = parts.iter().enumerate().find_map(|(qi, q)| {
            (qi as u32 != p
                && q.data.conns.iter().any(|c| {
                    let ConnKind::Cyl { gender: Gender::Male, sections, .. } = &c.kind else { return false };
                    if !sections.iter().any(|s| s.kind == SecKind::Axle) {
                        return false;
                    }
                    let origin = q.xform.transform_point3(c.origin);
                    let axis = (q.xform.matrix3 * c.axis).normalize_or_zero();
                    let t = (centre - origin).dot(axis);
                    axis.dot(dir).abs() > 0.99
                        && (-THROUGH..=c.length() + THROUGH).contains(&t)
                        && (centre - origin - axis * t).length() < THROUGH
                }))
            .then_some(qi as u32)
        })?;
        Some((q, Line3 { point: centre, dir }))
    })
}

/// The joints and clutch couplings the slip clutches make: each gear turns on its axle, held to
/// it 1:1 by its clutch. Those in `locked` are left keyed, and so is one whose joint with its
/// axle was set by hand (in `hand`): that joint holds it instead (rigid: it never slips).
pub fn clutches(
    scene: &Scene,
    part_of: &[Option<u32>],
    parts: &[PartInst],
    locked: &[u32],
    hand: &[JointOverride],
) -> (Vec<RatioOverride>, Vec<JointOverride>) {
    let (mut ratios, mut joints) = (Vec::new(), Vec::new());
    for p in clutch_parts(scene, part_of).into_iter().filter(|p| !locked.contains(p)) {
        let Some((axle, line)) = axle_of(parts, p) else { continue };
        if hand.iter().any(|j| (j.a, j.b) == (axle, p) || (j.a, j.b) == (p, axle)) {
            continue;
        }
        joints.push(JointOverride { a: axle, b: p, kind: ForcedJoint::Turn(Some(line)) });
        ratios.push(RatioOverride { a: axle, b: p, a_axis: line, b_axis: line, ratio: 1.0 });
    }
    (ratios, joints)
}

/// The middle of a slip clutch, to draw it by: the centre of its axle hole.
pub fn centre(parts: &[PartInst], p: u32) -> Option<DVec3> {
    axle_of(parts, p).map(|(_, l)| l.point)
}

#[cfg(test)]
mod tests {
    use kb_connect::{JointKind, MeshKind};

    /// A 24T clutch gear on an axle 5; `joint` is an extra line (a joint set by hand).
    fn model(joint: &str) -> String {
        format!(
            "0 FILE main.ldr\n\
             0 !KINEBRICK ID p1\n\
             1 0 0 0 0 1 0 0 0 1 0 0 0 1 32073.dat\n\
             0 !KINEBRICK ID p2\n\
             1 15 0 0 0 0 0 1 0 1 0 -1 0 0 76019.dat\n\
             {joint}0 NOFILE\n"
        )
    }

    /// Whether the gear is held to its axle by a slip clutch, and the joint between them.
    fn clutch_and_joint(text: &str) -> (bool, Option<(JointKind, bool)>) {
        let lib = crate::paths::open_library(None).unwrap();
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("model.mpd");
        std::fs::write(&path, text).unwrap();
        let args = crate::RunArgs { model: Some(path), ..Default::default() };
        let (m, _cache) = crate::export::load_posed(&lib, &args).unwrap();
        let c = m.conn.as_ref().unwrap();
        let pair = |a: u32, b: u32| (a.min(b), a.max(b)) == (0, 1);
        let clutch = c.graph.meshes.iter().any(|g| g.kind == MeshKind::Clutch && pair(g.a.0, g.b.0));
        let joint = c.graph.joints.iter().find(|j| pair(j.a, j.b)).map(|j| (j.kind, c.joint_by_hand(j)));
        (clutch, joint)
    }

    /// A clutch gear turns on its axle, held by its clutch, and that joint is the app's, not the
    /// builder's; a rigid joint set by hand keys it instead, so it never slips.
    /// `cargo test -p kb_sim --release clutch_held -- --ignored`.
    #[test]
    #[ignore = "needs the LDraw library"]
    fn clutch_held_by_a_hand_joint() {
        let (clutch, joint) = clutch_and_joint(&model(""));
        assert!(clutch, "a clutch holds the gear");
        let (kind, by_hand) = joint.expect("a joint");
        assert!(matches!(kind, JointKind::Revolute { .. }), "{kind:?}");
        assert!(!by_hand, "the clutch's joint is the app's");

        let (clutch, joint) = clutch_and_joint(&model("0 !KINEBRICK JOINT a=p2 b=p1 kind=rigid\n"));
        assert!(!clutch, "the hand joint replaces the clutch");
        let (kind, by_hand) = joint.expect("a joint");
        assert!(matches!(kind, JointKind::Rigid), "{kind:?}");
        assert!(by_hand);
    }
}
