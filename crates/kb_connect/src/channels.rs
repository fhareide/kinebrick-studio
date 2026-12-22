//! Channels: a roller (a round outer surface from part data, such as a round pin joiner) held
//! between two parallel flat faces of parts on another body. The roller may turn and slide along
//! the channel, but its axis stays on the channel's mid-plane: a scotch yoke's pin pushes the
//! slotted body across, both ways.
//!
//! Faces come from the parts' local bounding boxes, which is exact for the long flat sides of
//! beams and liftarms. Only a roller touching two opposite faces counts, so a roller merely
//! resting on one face (a cam pushing a follower one way) is not a channel.

use crate::{ConnectivityGraph, Line3, PartInst};
use glam::DVec3;
use kb_partdata::FeatureR;

/// How far a roller may be from touching a face (LDU), like the contact tolerance.
const TOUCH_TOL: f64 = 0.5;
/// Sine of the largest angle between the roller axis and a face (about 1°).
const PARALLEL_SIN: f64 = 0.0175;
/// How much of the roller's length must lie on a face (LDU).
const MIN_OVERLAP: f64 = 1.0;

/// A roller between two faces of another body.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Channel {
    /// The part carrying the roller.
    pub roller: u32,
    /// The parts whose faces form the channel (both in one cluster).
    pub sides: (u32, u32),
    /// The roller's axis (model space): it stays on the channel's mid-plane.
    pub axis: Line3,
    /// The mid-plane's normal (model space, from `sides.0` towards the roller).
    pub normal: DVec3,
    /// The direction the roller travels along the channel (model space): the roller's axis
    /// crossed with `normal`.
    pub along: DVec3,
    /// How far the roller may travel along `along` from where it is built, each way (LDU): the
    /// ends of a slot a pin rides in ([`slots`]). `None`: no ends.
    pub ends: Option<(f64, f64)>,
}

/// One face a roller touches: the part and the face's outward normal.
struct Touch {
    part: u32,
    normal: DVec3,
}

/// Finds every channel (at most one per roller and body).
pub(crate) fn find_channels(parts: &[PartInst], graph: &ConnectivityGraph) -> Vec<Channel> {
    let mut out = Vec::new();
    for (ri, rp) in parts.iter().enumerate() {
        for f in &rp.data.features {
            let FeatureR::Roller { center, axis, radius, length, .. } = f else { continue };
            let c = rp.xform.transform_point3(*center);
            let a = (rp.xform.matrix3 * *axis).normalize();
            let reach = radius + length * 0.5;
            let mine = graph.cluster_of[ri];
            let mut touches: Vec<Touch> = Vec::new();
            for (pi, p) in parts.iter().enumerate() {
                if graph.cluster_of[pi] == mine {
                    continue;
                }
                let Some((lo, hi)) = p.bounds else { continue };
                // Cheap rejection: the box's world centre and half diagonal.
                let half = (hi - lo) * 0.5;
                let world_centre = p.xform.transform_point3((lo + hi) * 0.5);
                if world_centre.distance(c) > reach + (p.xform.matrix3 * half).length() + TOUCH_TOL {
                    continue;
                }
                for normal in face_touches(p, lo, hi, c, a, *radius, *length) {
                    touches.push(Touch { part: pi as u32, normal });
                }
            }
            // Two opposite faces of different parts on one body.
            let mut found: Vec<u32> = Vec::new();
            for (i, t) in touches.iter().enumerate() {
                for u in &touches[i + 1..] {
                    let body = graph.cluster_of[t.part as usize];
                    if t.part == u.part
                        || graph.cluster_of[u.part as usize] != body
                        || t.normal.dot(u.normal) > -0.9998
                        || found.contains(&body)
                    {
                        continue;
                    }
                    found.push(body);
                    out.push(Channel {
                        roller: ri as u32,
                        sides: (t.part, u.part),
                        axis: Line3 { point: c, dir: a },
                        normal: t.normal,
                        along: a.cross(t.normal).normalize(),
                        ends: None,
                    });
                }
            }
        }
    }
    out
}

/// Forks: a roller (a changeover catch's tongue) in a driving ring's groove, across the ring's axis.
/// The tongue stays on the groove's mid-plane, so turning the catch slides the ring along its
/// axle; the ring may turn under it. A channel whose two sides are the ring.
pub(crate) fn find_forks(parts: &[PartInst], graph: &ConnectivityGraph) -> Vec<Channel> {
    let rings: Vec<(u32, DVec3, DVec3, f64, f64, f64)> = parts
        .iter()
        .enumerate()
        .flat_map(|(pi, p)| {
            p.data.features.iter().filter_map(move |f| match f {
                FeatureR::DrivingRing { center, axis, groove_inner, groove_outer, groove_width, .. } => Some((
                    pi as u32,
                    p.xform.transform_point3(*center),
                    (p.xform.matrix3 * *axis).normalize(),
                    *groove_inner,
                    *groove_outer,
                    *groove_width,
                )),
                _ => None,
            })
        })
        .collect();
    let mut out = Vec::new();
    for (ri, rp) in parts.iter().enumerate() {
        for f in &rp.data.features {
            let FeatureR::Roller { center, axis, radius, .. } = f else { continue };
            let c = rp.xform.transform_point3(*center);
            let a = (rp.xform.matrix3 * *axis).normalize();
            for &(ring, gc, ga, inner, outer, width) in &rings {
                if graph.cluster_of[ring as usize] == graph.cluster_of[ri] || a.dot(ga).abs() > PARALLEL_SIN {
                    continue;
                }
                // In the groove: within its width along the ring, between its floor and just
                // past its rim across it.
                let along = (c - gc).dot(ga);
                let across = (c - gc).reject_from(ga).length();
                if along.abs() + radius > width * 0.5 + TOUCH_TOL || across < inner - TOUCH_TOL || across > outer + radius + TOUCH_TOL {
                    continue;
                }
                out.push(Channel {
                    roller: ri as u32,
                    sides: (ring, ring),
                    axis: Line3 { point: c, dir: a },
                    normal: ga,
                    along: a.cross(ga).normalize(),
                    ends: None,
                });
            }
        }
    }
    out
}

/// The outward normals (model space) of the faces of part `p`'s box `lo..hi` that a roller
/// (centre `c`, axis `a`, `radius`, `length`) touches from outside, lying along them.
fn face_touches(p: &PartInst, lo: DVec3, hi: DVec3, c: DVec3, a: DVec3, radius: f64, length: f64) -> Vec<DVec3> {
    let inv = p.xform.inverse();
    let lc = inv.transform_point3(c);
    let la = (inv.matrix3 * a).normalize();
    let mut out = Vec::new();
    for i in 0..3 {
        for (side, plane) in [(-1.0, lo[i]), (1.0, hi[i])] {
            // The roller lies along the face, outside it, at its radius.
            if la[i].abs() > PARALLEL_SIN {
                continue;
            }
            let gap = (lc[i] - plane) * side;
            if (gap - radius).abs() > TOUCH_TOL {
                continue;
            }
            // The line of contact lies on the face: inside it across the roller, and overlapping
            // it along the roller.
            let (j, k) = ((i + 1) % 3, (i + 2) % 3);
            let along = |axis: usize| {
                let (s, e) = (lc[axis] - la[axis].abs() * length * 0.5, lc[axis] + la[axis].abs() * length * 0.5);
                (s.max(lo[axis]), e.min(hi[axis]))
            };
            let inside = [j, k].iter().all(|&ax| {
                let (s, e) = along(ax);
                if la[ax].abs() > 0.5 { e - s >= MIN_OVERLAP } else { lc[ax] > lo[ax] && lc[ax] < hi[ax] }
            });
            if !inside {
                continue;
            }
            let mut n = DVec3::ZERO;
            n[i] = side;
            // Through the inverse transpose, so a mirrored or scaled placement keeps it a normal.
            out.push((inv.matrix3.transpose() * n).normalize());
        }
    }
    out
}

/// How far short of the slotted part's end a pin's travel stops (LDU): a beam's end is half a
/// stud past its last hole.
const SLOT_END: f64 = 10.0;

/// The slots the overrides set ([`crate::ForcedJoint::Slot`]): a channel each, the pin the
/// roller, the slotted part both sides. The slotted part is the one of the two with the longer
/// side across the pin; the slot runs along that side, its ends half a stud short of the ends of
/// the slotted body (the parts rigid with it). `removed`: the pairs the
/// overrides disconnected, with the joint inferred before (the pin's axis when none is given).
/// Returns the channels and the overrides that could not be made slots.
pub(crate) fn slots(
    parts: &[PartInst],
    graph: &ConnectivityGraph,
    joints: &[crate::JointOverride],
) -> (Vec<Channel>, Vec<crate::OverrideProblem>) {
    let mut out = Vec::new();
    let mut problems = Vec::new();
    for (oi, o) in joints.iter().enumerate() {
        let crate::ForcedJoint::Slot(given) = o.kind else { continue };
        let mut fail = |why: &str| problems.push((crate::OverrideRef::Joint(oi), why.to_string()));
        if o.a as usize >= parts.len() || o.b as usize >= parts.len() {
            continue;
        }
        let inferred = graph.removed.iter().find(|r| (r.0, r.1) == (o.a.min(o.b), o.a.max(o.b))).and_then(|r| match r.2 {
            Some(crate::JointKind::Revolute { axis, .. } | crate::JointKind::Prismatic { axis }) => Some(axis),
            _ => None,
        });
        let Some(pin) = given.or(inferred) else { continue };
        if graph.cluster_of[o.a as usize] == graph.cluster_of[o.b as usize] {
            fail("the pin and the slot are held rigidly together by other parts");
            continue;
        }
        // The slot is in the part with the longer side across the pin, whichever way round the
        // override names them.
        let across = |pi: u32| -> Option<(f64, DVec3, DVec3)> {
            let p = &parts[pi as usize];
            let (lo, hi) = p.bounds?;
            let size = hi - lo;
            (0..3)
                .map(|i| (size[i], (p.xform.matrix3 * DVec3::AXES[i]).normalize_or_zero()))
                .filter(|(_, w)| w.dot(pin.dir).abs() < 0.5)
                .max_by(|x, y| x.0.total_cmp(&y.0))
                .map(|(len, w)| (len, w, p.xform.transform_point3((lo + hi) * 0.5)))
        };
        let (slot, roller, (len, w, mid)) = match (across(o.a), across(o.b)) {
            (Some(x), Some(y)) if y.0 > x.0 => (o.b, o.a, y),
            (Some(x), _) => (o.a, o.b, x),
            (None, Some(y)) => (o.b, o.a, y),
            (None, None) => {
                fail("neither part has a side across the pin to take the slot from");
                continue;
            }
        };
        let along = w.reject_from(pin.dir).normalize();
        let normal = along.cross(pin.dir).normalize();
        // The slot's ends: the slotted body's ends along it (every part rigid with the slotted
        // one), from where the pin is built.
        let body = graph.cluster_of[slot as usize];
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for (pi, p) in parts.iter().enumerate() {
            let Some((a, b)) = p.bounds.filter(|_| graph.cluster_of[pi] == body) else { continue };
            for k in 0..8 {
                let corner =
                    DVec3::new(if k & 1 == 0 { a.x } else { b.x }, if k & 2 == 0 { a.y } else { b.y }, if k & 4 == 0 { a.z } else { b.z });
                let s = (p.xform.transform_point3(corner) - pin.point).dot(along);
                (lo, hi) = (lo.min(s), hi.max(s));
            }
        }
        if !lo.is_finite() {
            let at = (pin.point - mid).dot(along);
            (lo, hi) = (-len * 0.5 - at, len * 0.5 - at);
        }
        let ends = ((lo + SLOT_END).min(0.0), (hi - SLOT_END).max(0.0));
        out.push(Channel { roller, sides: (slot, slot), axis: pin, normal, along: pin.dir.cross(normal), ends: Some(ends) });
    }
    (out, problems)
}
