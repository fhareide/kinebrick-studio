//! Gear mesh detection (S04 §6): spur/internal on parallel axes, bevel/crown on intersecting
//! perpendicular axes, worm on skew perpendicular axes, and universal joints (two ends sharing a
//! cross). Ratios are signed with respect to each gear's own axis direction: `ω_b = ratio · ω_a`.

use crate::graph::{ConnectivityGraph, JointKind, Line3};
use crate::{PartInst, RatioOverride};
use glam::DVec3;
use kb_math::det::Det;
use kb_partdata::{FeatureR, GearKind};
use std::f64::consts::TAU;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MeshKind {
    Spur,
    Bevel,
    Worm,
    /// Two universal-joint ends on one cross: equal speeds (exact for straight shafts, the average
    /// for a bent joint, whose speed ripple is not modelled).
    UJoint,
    /// A fixed ratio set by an override (a belt, a rubber band): no features, its own axes.
    Ratio,
    /// Two wheels of conveyor `n` (an index into `ConnectivityGraph::conveyors`): the chain
    /// makes them turn at the inverse ratio of their links per revolution, about their own
    /// axes (the side of a wheel with no part data is `NO_FEATURE`).
    Chain(u32),
    /// Two round parts (wheels, tyres, pulleys) touching rim to rim on parallel axles: one turns
    /// the other by rubbing, at the inverse ratio of their radii, about their own axes.
    Friction,
    /// Two knob wheels: 1:1, side by side or crossed.
    Knob,
    /// A constant-velocity joint: a ball keyed to one shaft in a socket keyed to another, 1:1
    /// about their own shafts at any angle. No features, its own axes.
    Cv,
    /// A slip clutch: a clutch gear turning on its axle, held to it 1:1 until the train past it
    /// would jam (or, with Real motors, the torque through it passes its rating). No features.
    Clutch,
}

/// No feature: the side of a ratio coupling.
pub const NO_FEATURE: u32 = u32::MAX;

#[derive(Debug, Clone, PartialEq)]
pub struct GearMesh {
    /// (part, feature index); the feature is [`NO_FEATURE`] for a ratio coupling.
    pub a: (u32, u32),
    pub b: (u32, u32),
    pub kind: MeshKind,
    /// `ω_b = ratio · ω_a`, each about its own axis direction.
    pub ratio: f64,
    /// World-space contact point (on the pitch circles).
    pub contact: DVec3,
    /// Spur meshes: 0 = tooth meets gap exactly, 0.5 = tooth on tooth. `None` when unknown.
    pub phase_error: Option<f64>,
    /// Added by an override (not found from the geometry).
    pub forced: bool,
    /// A ratio coupling's two axes (model space); `None` for gears, which have their features'.
    pub axes: Option<(Line3, Line3)>,
}

/// A spur gear on a rack: the rack features of one body that line up into one row of teeth, and
/// the gear on another body that meshes with them at rest.
#[derive(Debug, Clone, PartialEq)]
pub struct RackMesh {
    /// (part, feature) of the gear.
    pub gear: (u32, u32),
    /// (part, feature) of each rack in the row, in order along it.
    pub racks: Vec<(u32, u32)>,
    /// The row's pitch line (model space): from the start of its teeth along them.
    pub line: Line3,
    /// Out of the teeth, towards the gear.
    pub normal: DVec3,
    /// Toothed length along `line` (LDU).
    pub length: f64,
    /// Where the pitch circle touches the pitch line.
    pub contact: DVec3,
}

/// A row of teeth: rack features of one body in line, end to end.
struct RackRow {
    racks: Vec<(u32, u32)>,
    line: Line3,
    normal: DVec3,
    length: f64,
    face_width: f64,
}

/// Racks of one body whose ends are at most this far apart (LDU) make one row.
const RACK_JOIN: f64 = 1.0;

/// The rows of teeth of the parts' rack features.
fn rack_rows(parts: &[PartInst], g: &ConnectivityGraph) -> Vec<RackRow> {
    // (body, part, feature, pitch-line centre, direction, normal, length, face width)
    let mut racks = Vec::new();
    for (pi, p) in parts.iter().enumerate() {
        let m = p.xform.matrix3;
        for (fi, f) in p.data.features.iter().enumerate() {
            if let FeatureR::Rack { center, dir, normal, length, face_width, .. } = f {
                let d = (m * *dir).normalize_or_zero();
                let n = (m * *normal).normalize_or_zero();
                racks.push((g.cluster_of[pi], pi as u32, fi as u32, p.xform.transform_point3(*center), d, n, *length, *face_width));
            }
        }
    }
    let mut used = vec![false; racks.len()];
    let mut rows = Vec::new();
    for i in 0..racks.len() {
        if used[i] {
            continue;
        }
        let (body, _, _, c, d, n, _, w) = racks[i];
        // Racks on the same pitch line, facing the same way: their spans along `d` from `c`.
        let mut spans: Vec<(f64, f64, usize)> = Vec::new();
        for (k, &(b, _, _, ck, dk, nk, lk, _)) in racks.iter().enumerate().skip(i) {
            let off = ck - c;
            if used[k] || b != body || dk.dot(d).abs() < 0.9994 || nk.dot(n) < 0.9994 || off.reject_from(d).length() > 0.5 {
                continue;
            }
            let s = off.dot(d);
            spans.push((s - lk * 0.5, s + lk * 0.5, k));
        }
        spans.sort_by(|a, b| a.0.total_cmp(&b.0));
        // Join end to end from the span holding rack `i`.
        let at = spans.iter().position(|s| s.2 == i).expect("rack i is in its own row");
        let (mut lo, mut hi) = (at, at);
        while lo > 0 && spans[lo - 1].1 >= spans[lo].0 - RACK_JOIN {
            lo -= 1;
        }
        while hi + 1 < spans.len() && spans[hi + 1].0 <= spans[hi].1 + RACK_JOIN {
            hi += 1;
        }
        let row = &spans[lo..=hi];
        let (start, end) = (row[0].0, row.iter().map(|s| s.1).fold(f64::MIN, f64::max));
        for s in row {
            used[s.2] = true;
        }
        rows.push(RackRow {
            racks: row.iter().map(|s| (racks[s.2].1, racks[s.2].2)).collect(),
            line: Line3 { point: c + d * start, dir: d },
            normal: n,
            length: end - start,
            face_width: w,
        });
    }
    rows
}

/// Spur gears meshing with a row of rack teeth at rest: the gear axis across the rack, its centre
/// a pitch radius out from the pitch line over the teeth, the tooth faces overlapping.
pub(crate) fn find_racks(parts: &[PartInst], g: &ConnectivityGraph) -> Vec<RackMesh> {
    let rows = rack_rows(parts, g);
    if rows.is_empty() {
        return Vec::new();
    }
    let gears = world_gears(parts);
    let mut out = Vec::new();
    for row in &rows {
        let body = g.cluster_of[row.racks[0].0 as usize];
        let across = row.line.dir.cross(row.normal);
        for gr in gears.iter().filter(|gr| gr.spur_capable() && g.cluster_of[gr.part as usize] != body) {
            if gr.axis.dot(across).abs() < 0.9994 {
                continue;
            }
            let rel = gr.center - row.line.point;
            let s = rel.dot(row.line.dir);
            if (rel.dot(row.normal) - gr.radius).abs() > 1.0
                || rel.dot(across).abs() > (gr.width + row.face_width) * 0.5 - 0.5
                || s < -1.0
                || s > row.length + 1.0
            {
                continue;
            }
            out.push(RackMesh {
                gear: (gr.part, gr.feat),
                racks: row.racks.clone(),
                line: row.line,
                normal: row.normal,
                length: row.length,
                contact: gr.center - row.normal * gr.radius,
            });
        }
    }
    out
}

/// A rack and a spur gear lined up to mesh but for the distance: how far the pitch line misses.
#[derive(Debug, Clone, PartialEq)]
pub struct RackMiss {
    /// (part, feature) of the gear.
    pub gear: (u32, u32),
    /// (part, feature) of each rack in the row.
    pub racks: Vec<(u32, u32)>,
    /// How much farther the gear's centre is from the pitch line than its pitch radius (LDU):
    /// positive too far, negative too close.
    pub off: f64,
    /// Out of the teeth, towards the gear: the way to move the rack by `off` to mesh.
    pub normal: DVec3,
}

/// Rack and gear further off the meshing distance than this (LDU) are not taken for a near miss.
const RACK_MISS: f64 = 6.0;

/// Spur gears over a row of rack teeth, axis across it and faces overlapping, whose centre is off
/// the meshing distance by more than [`find_racks`] allows but at most [`RACK_MISS`]: a rack built
/// a little too far from (or into) its gear, which never drives it.
pub fn rack_misses(parts: &[PartInst], g: &ConnectivityGraph) -> Vec<RackMiss> {
    let rows = rack_rows(parts, g);
    if rows.is_empty() {
        return Vec::new();
    }
    let gears = world_gears(parts);
    let mut out = Vec::new();
    for row in &rows {
        let body = g.cluster_of[row.racks[0].0 as usize];
        let across = row.line.dir.cross(row.normal);
        for gr in gears.iter().filter(|gr| gr.spur_capable() && g.cluster_of[gr.part as usize] != body) {
            if gr.axis.dot(across).abs() < 0.9994 || g.racks.iter().any(|r| r.gear == (gr.part, gr.feat)) {
                continue;
            }
            let rel = gr.center - row.line.point;
            let s = rel.dot(row.line.dir);
            let off = rel.dot(row.normal) - gr.radius;
            if off.abs() <= 1.0
                || off.abs() > RACK_MISS
                || rel.dot(across).abs() > (gr.width + row.face_width) * 0.5 - 0.5
                || s < -1.0
                || s > row.length + 1.0
            {
                continue;
            }
            out.push(RackMiss { gear: (gr.part, gr.feat), racks: row.racks.clone(), off, normal: row.normal });
        }
    }
    out
}

/// How much farther gear `gear` (part, feature)'s centre is from the pitch line of rack `rack`
/// than its pitch radius (LDU; positive too far, negative too close), the parts where `parts`
/// have them: what [`RackMiss::off`] measures, for any distance. `None` when either is missing.
pub fn rack_offset(parts: &[PartInst], gear: (u32, u32), rack: (u32, u32)) -> Option<f64> {
    let gr = world_gears(parts).into_iter().find(|g| (g.part, g.feat) == gear)?;
    let p = parts.get(rack.0 as usize)?;
    let FeatureR::Rack { center, normal, .. } = p.data.features.get(rack.1 as usize)? else { return None };
    let n = (p.xform.matrix3 * *normal).normalize_or_zero();
    Some((gr.center - p.xform.transform_point3(*center)).dot(n) - gr.radius)
}

/// A gear feature in world (model) space.
#[derive(Debug, Clone)]
pub struct WorldGear {
    /// Graph part index and feature index.
    pub part: u32,
    pub feat: u32,
    pub teeth: u32,
    pub kind: GearKind,
    pub center: DVec3,
    /// Unit axis direction.
    pub axis: DVec3,
    /// Pitch radius and face width (LDU).
    pub radius: f64,
    pub width: f64,
    pub ref_dir: DVec3,
    /// Tooth phase about the axis from `ref_dir` (radians).
    pub phase: f64,
}

impl WorldGear {
    /// Spur, double-bevel and crown gears mesh on parallel axes (a crown's teeth reach out past
    /// its rim, so it also works as a spur gear).
    pub fn spur_capable(&self) -> bool {
        matches!(self.kind, GearKind::Spur | GearKind::DoubleBevel | GearKind::Crown)
    }
}

/// Every gear feature of the parts in world space.
pub fn world_gears(parts: &[PartInst]) -> Vec<WorldGear> {
    world_features(parts).0
}

#[derive(Debug, Clone)]
struct Ww {
    part: u32,
    feat: u32,
    starts: u32,
    center: DVec3,
    axis: DVec3,
    radius: f64,
    length: f64,
}

/// A universal-joint end in world space: (part, feature, cross centre, shaft direction away from it).
type Wu = (u32, u32, DVec3, DVec3);

/// Gear feature `fi` of part `pi` in world space, if it is a gear.
fn world_gear(parts: &[PartInst], pi: usize, fi: usize) -> Option<WorldGear> {
    let p = &parts[pi];
    let m = p.xform.matrix3;
    let dir = |v: DVec3| (m * v).normalize_or_zero();
    let FeatureR::Gear { teeth, kind, center, axis, pitch_radius, face_width, ref_dir, tooth_phase_deg, .. } = p.data.features.get(fi)?
    else {
        return None;
    };
    // A mirrored placement reverses the angular sense of the stored phase.
    let phase = if m.determinant() < 0.0 { -tooth_phase_deg } else { *tooth_phase_deg };
    Some(WorldGear {
        part: pi as u32,
        feat: fi as u32,
        teeth: *teeth,
        kind: *kind,
        center: p.xform.transform_point3(*center),
        axis: dir(*axis),
        radius: *pitch_radius,
        width: *face_width,
        ref_dir: dir(*ref_dir),
        phase: phase.to_radians(),
    })
}

/// The gears of one part placed at `xform`, as part `part`.
pub fn part_gears(part: u32, xform: glam::DAffine3, data: &std::sync::Arc<kb_partdata::ResolvedPart>) -> Vec<WorldGear> {
    let one = [PartInst { xform, data: data.clone(), bounds: None }];
    (0..data.features.len()).filter_map(|fi| world_gear(&one, 0, fi)).map(|g| WorldGear { part, ..g }).collect()
}

fn world_features(parts: &[PartInst]) -> (Vec<WorldGear>, Vec<Ww>, Vec<Wu>) {
    let (mut gears, mut worms, mut ujoints) = (Vec::new(), Vec::new(), Vec::new());
    for (pi, p) in parts.iter().enumerate() {
        let m = p.xform.matrix3;
        let dir = |v: DVec3| (m * v).normalize_or_zero();
        for (fi, f) in p.data.features.iter().enumerate() {
            match f {
                FeatureR::Gear { .. } => gears.extend(world_gear(parts, pi, fi)),
                FeatureR::Motor { .. }
                | FeatureR::UJointCross { .. }
                | FeatureR::JointLimit { .. }
                | FeatureR::Roller { .. }
                | FeatureR::Sprocket { .. }
                | FeatureR::Pulley { .. }
                | FeatureR::Rack { .. }
                | FeatureR::Telescope { .. }
                | FeatureR::DrivingRing { .. }
                | FeatureR::Clutch { .. }
                | FeatureR::Air { .. }
                | FeatureR::Electric { .. }
                | FeatureR::Track { .. } => {}
                FeatureR::UJoint { center, axis, .. } => {
                    ujoints.push((pi as u32, fi as u32, p.xform.transform_point3(*center), dir(*axis)))
                }
                FeatureR::Worm { starts, center, axis, pitch_radius, length, .. } => worms.push(Ww {
                    part: pi as u32,
                    feat: fi as u32,
                    starts: *starts,
                    center: p.xform.transform_point3(*center),
                    axis: dir(*axis),
                    radius: *pitch_radius,
                    length: *length,
                }),
            }
        }
    }
    (gears, worms, ujoints)
}

/// Half the radial depth of a tooth zone around the pitch circle (LDU), and the slack allowed.
const TOOTH_HALF_DEPTH: f64 = 2.5;
const ZONE_SLACK: f64 = 1.5;

/// Whether a point lies in a gear's tooth zone: within its face width axially and within a
/// tooth depth of its pitch circle radially (plus slack).
fn in_tooth_zone(g: &WorldGear, p: DVec3) -> bool {
    let rel = p - g.center;
    let axial = rel.dot(g.axis);
    let radial = rel.reject_from(g.axis).length();
    axial.abs() <= g.width * 0.5 + ZONE_SLACK && (radial - g.radius).abs() <= TOOTH_HALF_DEPTH + ZONE_SLACK
}

/// Mean of the points of `a`'s tooth zone that also lie in `b`'s, if any. Used for gears at
/// right angles, where LEGO's double-bevel geometry does not follow textbook pitch cones (two 12T
/// double bevels mesh with their centres one stud from the other's axis).
fn tooth_zone_overlap(a: &WorldGear, b: &WorldGear) -> Option<DVec3> {
    let u = a.axis.any_orthonormal_vector();
    let v = a.axis.cross(u);
    let (mut sum, mut n) = (DVec3::ZERO, 0u32);
    for i in 0..72 {
        let t = TAU * f64::from(i) / 72.0;
        let dir = u * t.dcos() + v * t.dsin();
        for ax in [-0.5, 0.0, 0.5] {
            for dr in [-TOOTH_HALF_DEPTH, 0.0, TOOTH_HALF_DEPTH] {
                let p = a.center + a.axis * (ax * a.width) + dir * (a.radius + dr);
                if in_tooth_zone(b, p) {
                    sum += p;
                    n += 1;
                }
            }
        }
    }
    (n > 0).then(|| sum / f64::from(n))
}

/// Angle of direction `d` about `axis`, measured from `ref_dir`.
fn angle_about(axis: DVec3, ref_dir: DVec3, d: DVec3) -> f64 {
    let other = axis.cross(ref_dir);
    d.dot(other).datan2(d.dot(ref_dir))
}

/// Tangential surface velocity direction at `p` for a unit positive rotation about `axis`.
fn surface_dir(center: DVec3, axis: DVec3, p: DVec3) -> DVec3 {
    axis.cross(p - center)
}

/// How far two spur gears' centre distance may be from `r_a + r_b` and still mesh (LDU). Gears
/// set diagonally off the stud grid (a 20T and a 24T two studs over and two down, 56.6 for 55)
/// sit up to about 1.6 off in real models and mesh in real bricks; 2 takes them without false
/// meshes across the example and test models.
pub const SPUR_CENTRE_TOL: f64 = 2.0;

/// Spur gears `a` and `b` on parallel axes that mesh (centre distance `r_a + r_b`, tooth faces
/// overlapping along the axis): the direction from `a` to `b`, and their tooth phase, 0.5 when a
/// tooth of each faces a gap of the other and 0 when tooth meets tooth (S04 §6).
fn spur_phase(a: &WorldGear, b: &WorldGear) -> Option<(DVec3, f64)> {
    let dot = a.axis.dot(b.axis);
    if dot.abs() <= 0.9994 || !a.spur_capable() || !b.spur_capable() {
        return None;
    }
    let delta = b.center - a.center;
    let axial = delta.dot(a.axis).abs();
    let radial = delta.reject_from(a.axis);
    let d = radial.length();
    if (d - (a.radius + b.radius)).abs() > SPUR_CENTRE_TOL || axial > (a.width + b.width) * 0.5 - 0.5 {
        return None;
    }
    let u = radial / d;
    let fa = (angle_about(a.axis, a.ref_dir, u) - a.phase) / (TAU / f64::from(a.teeth));
    let fb = (angle_about(b.axis, b.ref_dir, -u) - b.phase) / (TAU / f64::from(b.teeth));
    Some((u, (fa + dot.signum() * fb).rem_euclid(1.0)))
}

/// How far to turn gear `b` about its own axis (radians, right-handed about `b.axis`, at most
/// half a tooth either way) for its teeth to sit in the gaps of `a`. `None`: they are not spur
/// gears that mesh.
pub fn spur_turn(a: &WorldGear, b: &WorldGear) -> Option<f64> {
    let (_, inv) = spur_phase(a, b)?;
    Some(a.axis.dot(b.axis).signum() * TAU / f64::from(b.teeth) * (inv - 0.5))
}

impl WorldGear {
    /// This gear turned by `angle` (radians) about its own axis.
    pub fn turned(&self, angle: f64) -> WorldGear {
        WorldGear { ref_dir: glam::DQuat::from_axis_angle(self.axis, angle) * self.ref_dir, ..self.clone() }
    }

    /// Its axis as a line through its centre.
    pub fn line(&self) -> Line3 {
        Line3 { point: self.center, dir: self.axis }
    }
}

/// A mesh within this of a tooth (as [`GearMesh::phase_error`]) needs no turn.
const PHASE_OK: f64 = 0.02;

/// What turns the teeth of spur mesh `(a, b)` into each other's gaps: each gear part to turn
/// about its gear's axis, and by how much (radians). Of the two gears the one with fewer other
/// meshes turns; a gear it meshes with that would now meet it tooth on tooth turns next, and so
/// on out along the train, each gear once (a train that closes in a loop may be left with one
/// mesh tooth on tooth). Only a gear held by connections on its own axis turns: one pinned to a
/// beam off its axis stays. Empty: nothing can turn, or the teeth already interleave.
pub fn mesh_turns(g: &ConnectivityGraph, gears: &[WorldGear], a: (u32, u32), b: (u32, u32)) -> Vec<(u32, Line3, f64)> {
    let find = |k: (u32, u32)| gears.iter().find(|w| (w.part, w.feat) == k).cloned();
    let spur: Vec<((u32, u32), (u32, u32))> =
        g.meshes.iter().filter(|m| m.kind == MeshKind::Spur && m.phase_error.is_some()).map(|m| (m.a, m.b)).collect();
    // A part turns alone when every connection it has is on its gear's axis.
    let free = |w: &WorldGear| {
        let line = w.line();
        g.contacts
            .iter()
            .filter(|c| c.male == w.part || c.female == w.part)
            .all(|c| Line3 { point: c.point, dir: c.dir }.same_as(&line, 1.0))
    };
    let others = |k: (u32, u32)| spur.iter().filter(|&&(x, y)| (x == k || y == k) && !((x, y) == (a, b) || (y, x) == (a, b))).count();
    let (Some(ga), Some(gb)) = (find(a), find(b)) else { return Vec::new() };
    let mut order = [(gb.clone(), ga.clone()), (ga, gb)];
    if others(a) < others(b) {
        order.swap(0, 1);
    }
    let Some((turn, from)) = order.into_iter().find(|(t, _)| free(t)) else { return Vec::new() };
    let mut out: Vec<(u32, Line3, f64)> = Vec::new();
    let mut seen = vec![from.part];
    // (gear to set, the gear it must sit against as that one is now).
    let mut queue = std::collections::VecDeque::from([(turn, from)]);
    while let Some((t, f)) = queue.pop_front() {
        if seen.contains(&t.part) {
            continue;
        }
        seen.push(t.part);
        let Some(angle) = spur_turn(&f, &t) else { continue };
        if angle.abs() <= PHASE_OK * TAU / f64::from(t.teeth) {
            continue;
        }
        out.push((t.part, t.line(), angle));
        let now = t.turned(angle);
        // The gears this one meshes with, past the one it was set against.
        for &(x, y) in &spur {
            let next = if x == (now.part, now.feat) {
                y
            } else if y == (now.part, now.feat) {
                x
            } else {
                continue;
            };
            if let Some(n) = find(next).filter(|n| !seen.contains(&n.part) && free(n)) {
                queue.push_back((n, now.clone()));
            }
        }
    }
    out
}

/// Whether gears `a` and `b` (on different bodies) mesh, and how.
fn gear_pair(a: &WorldGear, b: &WorldGear) -> Option<GearMesh> {
    let dot = a.axis.dot(b.axis);
    if a.kind == GearKind::Knob || b.kind == GearKind::Knob {
        return (a.kind == b.kind).then(|| knob_pair(a, b, dot)).flatten();
    }
    if a.kind == GearKind::Internal || b.kind == GearKind::Internal {
        return internal_pair(a, b, dot);
    }
    if dot.abs() > 0.9994 && a.spur_capable() && b.spur_capable() {
        let (u, inv) = spur_phase(a, b)?;
        let contact = a.center + u * a.radius;
        let ratio = -f64::from(a.teeth) / f64::from(b.teeth) * dot.signum();
        let phase_error = Some((inv - 0.5).abs());
        Some(GearMesh {
            a: (a.part, a.feat),
            b: (b.part, b.feat),
            kind: MeshKind::Spur,
            ratio,
            contact,
            phase_error,
            forced: false,
            axes: None,
        })
    } else if dot.abs() < 0.0524 {
        // Perpendicular: bevel, double-bevel or crown gears (a spur gear meshes at 90° only
        // with a crown gear) on intersecting axes whose tooth zones overlap.
        if (a.kind == GearKind::Spur && b.kind != GearKind::Crown) || (b.kind == GearKind::Spur && a.kind != GearKind::Crown) {
            return None;
        }
        let n = a.axis.cross(b.axis).normalize_or_zero();
        if (b.center - a.center).dot(n).abs() > 1.0 {
            return None; // skew axes: not a bevel pair
        }
        let contact = tooth_zone_overlap(a, b)?;
        let va = surface_dir(a.center, a.axis, contact).normalize_or_zero() * a.radius;
        let vb = surface_dir(b.center, b.axis, contact).normalize_or_zero() * b.radius;
        let sign = if va.dot(vb) >= 0.0 { 1.0 } else { -1.0 };
        let ratio = sign * f64::from(a.teeth) / f64::from(b.teeth);
        Some(GearMesh {
            a: (a.part, a.feat),
            b: (b.part, b.feat),
            kind: MeshKind::Bevel,
            ratio,
            contact,
            phase_error: None,
            forced: false,
            axes: None,
        })
    } else if [a.kind, b.kind].iter().any(|k| matches!(k, GearKind::Bevel | GearKind::DoubleBevel)) {
        // Tilted: a bevelled gear's sloped teeth take another gear at any angle, as in Akiyuki's
        // Five Tilted Rings (a 24T 14° off an upright 20T double bevel, two 12T double bevels 3°
        // apart). The axes must intersect and the tooth bands overlap on one side only, not all
        // round as two gears nearly on one axle would.
        let n = a.axis.cross(b.axis).normalize_or_zero();
        if (b.center - a.center).dot(n).abs() > 1.0 {
            return None;
        }
        let contact = tooth_zone_overlap(a, b)?;
        let off_axis = |g: &WorldGear| (contact - g.center).reject_from(g.axis).length() > g.radius * 0.7;
        if !off_axis(a) || !off_axis(b) {
            return None;
        }
        let va = surface_dir(a.center, a.axis, contact).normalize_or_zero();
        let vb = surface_dir(b.center, b.axis, contact).normalize_or_zero();
        let sign = if va.dot(vb) >= 0.0 { 1.0 } else { -1.0 };
        Some(GearMesh {
            a: (a.part, a.feat),
            b: (b.part, b.feat),
            kind: MeshKind::Bevel,
            ratio: sign * f64::from(a.teeth) / f64::from(b.teeth),
            contact,
            phase_error: None,
            forced: false,
            axes: None,
        })
    } else {
        None
    }
}

/// Slip clutches: each a 1:1 coupling between the axle's body and the gear's, about the axle.
pub(crate) fn add_clutches(g: &mut ConnectivityGraph, clutches: &[RatioOverride]) {
    for r in clutches {
        let (a, b) = (r.a as usize, r.b as usize);
        if a >= g.cluster_of.len() || b >= g.cluster_of.len() || g.cluster_of[a] == g.cluster_of[b] {
            continue;
        }
        g.meshes.push(GearMesh {
            a: (r.a, NO_FEATURE),
            b: (r.b, NO_FEATURE),
            kind: MeshKind::Clutch,
            ratio: r.ratio,
            contact: r.b_axis.point,
            phase_error: None,
            forced: true,
            axes: Some((r.a_axis, r.b_axis)),
        });
    }
}

/// Two knob wheels' centre distance side by side (LDU): the knobs (tips at radius 30) reach into
/// the gaps of the other (the hub, about radius 10), two studs apart.
const KNOB_APART: f64 = 40.0;
/// How far a crossed knob wheel's centre sits from where the axles meet (LDU): about a stud.
const KNOB_CROSSED: std::ops::RangeInclusive<f64> = 12.0..=28.0;

/// Two knob wheels: side by side, [`KNOB_APART`] between the axles (within 4 LDU) and their
/// faces overlapping, turning opposite ways; or crossed at a right angle, the axles meeting and
/// each wheel [`KNOB_CROSSED`] from there, knobs meeting where each reaches into the other's
/// plane. Always 1:1.
fn knob_pair(a: &WorldGear, b: &WorldGear, dot: f64) -> Option<GearMesh> {
    let mesh = |ratio: f64, contact: DVec3| GearMesh {
        a: (a.part, a.feat),
        b: (b.part, b.feat),
        kind: MeshKind::Knob,
        ratio,
        contact,
        phase_error: None,
        forced: false,
        axes: None,
    };
    let delta = b.center - a.center;
    if dot.abs() > 0.9994 {
        let axial = delta.dot(a.axis).abs();
        let radial = delta.reject_from(a.axis);
        let d = radial.length();
        if (d - KNOB_APART).abs() > 4.0 || axial > (a.width + b.width) * 0.5 - 0.5 {
            return None;
        }
        return Some(mesh(-dot.signum(), a.center + radial * 0.5));
    }
    if dot.abs() > 0.0524 {
        return None;
    }
    // Where the axles meet: the point of a's axis nearest b's (they must pass within 1.5 LDU).
    let n = a.axis.cross(b.axis).normalize_or_zero();
    if delta.dot(n).abs() > 1.5 {
        return None;
    }
    let meet = a.center + a.axis * (delta.dot(a.axis) - delta.dot(b.axis) * dot) / (1.0 - dot * dot);
    let (da, db) = ((a.center - meet).length(), (b.center - meet).length());
    if !KNOB_CROSSED.contains(&da) || !KNOB_CROSSED.contains(&db) {
        return None;
    }
    // Each wheel's knobs reach to the other's plane: they meet at a + b − meet.
    let contact = a.center + b.center - meet;
    let va = surface_dir(a.center, a.axis, contact);
    let vb = surface_dir(b.center, b.axis, contact);
    Some(mesh(if va.dot(vb) >= 0.0 { 1.0 } else { -1.0 }, contact))
}

/// An internal (ring) gear and a spur-type gear inside it on a parallel axis: the centres
/// `R - r` apart (within the slack of a large ring: Akiyuki's Five Tilted Rings sits its 20T
/// double bevels 149-152 LDU into a 175 LDU ring), the tooth faces overlapping axially. Both
/// turn the same way.
fn internal_pair(a: &WorldGear, b: &WorldGear, dot: f64) -> Option<GearMesh> {
    let (ring, pinion) = if a.kind == GearKind::Internal { (a, b) } else { (b, a) };
    if dot.abs() <= 0.9994 || !pinion.spur_capable() {
        return None;
    }
    let delta = pinion.center - ring.center;
    let axial = delta.dot(ring.axis).abs();
    let radial = delta.reject_from(ring.axis);
    let d = radial.length();
    if (d - (ring.radius - pinion.radius)).abs() > 2.5 || axial > (ring.width + pinion.width) * 0.5 - 0.5 {
        return None;
    }
    Some(GearMesh {
        a: (a.part, a.feat),
        b: (b.part, b.feat),
        kind: MeshKind::Spur,
        ratio: f64::from(a.teeth) / f64::from(b.teeth) * dot.signum(),
        contact: ring.center + radial / d * ring.radius,
        phase_error: None,
        forced: false,
        axes: None,
    })
}

/// Bearings for rings held only by the gears inside them (Akiyuki's Five Tilted Rings: each
/// ring rests on four 20T gears, its pins only turning in it): a body with an internal gear whose
/// joints never reach the frame a meshing gear's shaft turns in turns about the ring's axis on
/// that frame. Returns (ring part, frame part, axis) per such body.
pub(crate) fn ring_bearings(parts: &[PartInst], g: &ConnectivityGraph) -> Vec<(u32, u32, Line3)> {
    let cluster = |p: u32| g.cluster_of[p as usize];
    // The bodies joined to `c`, through any number of joints.
    let reach = |c: u32| {
        let mut seen = vec![c];
        let mut i = 0;
        while i < seen.len() {
            let x = seen[i];
            for &(a, b, _) in &g.relations {
                let other = if a == x {
                    b
                } else if b == x {
                    a
                } else {
                    continue;
                };
                if !seen.contains(&other) {
                    seen.push(other);
                }
            }
            i += 1;
        }
        seen
    };
    let mut out: Vec<(u32, u32, Line3)> = Vec::new();
    for m in &g.meshes {
        if m.kind != MeshKind::Spur {
            continue;
        }
        let (Some(a), Some(b)) = (world_gear(parts, m.a.0 as usize, m.a.1 as usize), world_gear(parts, m.b.0 as usize, m.b.1 as usize))
        else {
            continue;
        };
        let (ring, pinion) = match (a.kind, b.kind) {
            (GearKind::Internal, _) => (a, b),
            (_, GearKind::Internal) => (b, a),
            _ => continue,
        };
        let rc = cluster(ring.part);
        if out.iter().any(|&(r, ..)| cluster(r) == rc) {
            continue;
        }
        // The pinion's shaft turns about the pinion's axis in the frame: the largest body it
        // turns in that way.
        let pc = cluster(pinion.part);
        let frame = g
            .relations
            .iter()
            .filter_map(|&(a, b, kind)| {
                let JointKind::Revolute { axis, .. } = kind else { return None };
                let other = if a == pc {
                    b
                } else if b == pc {
                    a
                } else {
                    return None;
                };
                (axis.dir.dot(pinion.axis).abs() > 0.9994).then_some(other)
            })
            .max_by_key(|&c| g.clusters[c as usize].parts.len());
        if let Some(frame) = frame
            && !reach(rc).contains(&frame)
        {
            out.push((ring.part, g.clusters[frame as usize].parts[0], Line3 { point: ring.center, dir: ring.axis }));
        }
    }
    out
}

/// How far a crown gear's teeth reach along its axis from its centre (LDU): its part's far
/// face that way (the teeth point along the axis). 0 without bounds.
fn crown_tips(part: &PartInst, g: &WorldGear) -> f64 {
    let Some((lo, hi)) = part.bounds else { return 0.0 };
    (0..8)
        .map(|k| {
            let corner = DVec3::new(
                if k & 1 == 0 { lo.x } else { hi.x },
                if k & 2 == 0 { lo.y } else { hi.y },
                if k & 4 == 0 { lo.z } else { hi.z },
            );
            (part.xform.transform_point3(corner) - g.center).dot(g.axis)
        })
        .fold(0.0, f64::max)
}

/// Whether gear mesh `m` still holds after its gear on part `moved` moves by `t` (model space).
/// Only gear pairs are checked: worm and universal-joint meshes are taken to hold.
pub(crate) fn mesh_holds_after(parts: &[PartInst], m: &GearMesh, moved: u32, t: DVec3) -> bool {
    if !matches!(m.kind, MeshKind::Spur | MeshKind::Bevel) {
        return true;
    }
    let (Some(mut a), Some(mut b)) = (world_gear(parts, m.a.0 as usize, m.a.1 as usize), world_gear(parts, m.b.0 as usize, m.b.1 as usize))
    else {
        return true;
    };
    for g in [&mut a, &mut b] {
        if g.part == moved {
            g.center += t;
        }
    }
    gear_pair(&a, &b).is_some()
}

pub(crate) fn find_meshes(parts: &[PartInst], g: &ConnectivityGraph) -> Vec<GearMesh> {
    let (gears, worms, ujoints) = world_features(parts);
    let same_body = |a: u32, b: u32| g.cluster_of[a as usize] == g.cluster_of[b as usize];
    let mut out = Vec::new();
    for i in 0..gears.len() {
        for k in i + 1..gears.len() {
            let (a, b) = (&gears[i], &gears[k]);
            if a.part == b.part || same_body(a.part, b.part) {
                continue;
            }
            if a.center.distance(b.center) > a.radius + b.radius + 10.0 {
                continue;
            }
            out.extend(gear_pair(a, b));
        }
    }
    for w in &worms {
        for gr in &gears {
            if w.part == gr.part || same_body(w.part, gr.part) || w.axis.dot(gr.axis).abs() > 0.0524 {
                continue;
            }
            // Common perpendicular between the worm axis and the wheel axis.
            let n = w.axis.cross(gr.axis).normalize_or_zero();
            let sep = (gr.center - w.center).dot(n);
            if (sep.abs() - (w.radius + gr.radius)).abs() > 1.5 {
                continue;
            }
            // The worm axis must pass through the wheel's teeth, within the worm's length: its
            // face width, and on a crown gear up to the tips of the crown teeth, whose outsides
            // take a worm too (8094's turntable drive).
            let along_wheel_axis = (w.center - gr.center).dot(gr.axis);
            let reach = if gr.kind == GearKind::Crown { crown_tips(&parts[gr.part as usize], gr) } else { 0.0 };
            if along_wheel_axis < -(gr.width * 0.5 + 1.0) || along_wheel_axis > (gr.width * 0.5).max(reach) + 1.0 {
                continue;
            }
            let contact = gr.center + gr.axis * along_wheel_axis - n * sep.signum() * gr.radius;
            let t = (contact - w.center).dot(w.axis);
            if t.abs() > w.length * 0.5 + 1.0 {
                continue;
            }
            // Right-handed thread (as LDraw draws the worm: the thread climbs +axis as it goes
            // round +axis, a lead of 8 LDU on 4716). Turned about its axis, the thread at the
            // contact moves back along it, a lead per turn, and the wheel's surface with it.
            let lead = f64::from(w.starts) * std::f64::consts::PI * 2.5;
            let wheel_dir = surface_dir(gr.center, gr.axis, contact);
            let ratio = -lead / TAU * w.axis.dot(wheel_dir) / (gr.radius * gr.radius);
            out.push(GearMesh {
                a: (w.part, w.feat),
                b: (gr.part, gr.feat),
                kind: MeshKind::Worm,
                ratio,
                contact,
                phase_error: None,
                forced: false,
                axes: None,
            });
        }
    }
    // Universal joints: two ends whose crosses coincide (within 3 LDU: an end bent onto a tilted
    // axle is set onto it, see `bend_ujoint_ends`), shafts within 45° of straight. Seen along
    // each shaft (pointing away from the cross), both turn the same way: with the axes opposed,
    // `ω_b·b̂ = −ω_a·â`.
    for i in 0..ujoints.len() {
        for k in i + 1..ujoints.len() {
            let ((pa, fa, ca, aa), (pb, fb, cb, ab)) = (ujoints[i], ujoints[k]);
            if pa == pb || same_body(pa, pb) || ca.distance(cb) > 3.0 || aa.dot(ab) > -0.707 {
                continue;
            }
            out.push(GearMesh {
                a: (pa, fa),
                b: (pb, fb),
                kind: MeshKind::UJoint,
                ratio: -1.0,
                contact: ca,
                phase_error: None,
                forced: false,
                axes: None,
            });
        }
    }
    // Friction drives: round parts of two bodies touching rim to rim, axles parallel.
    let rounds = round_parts(parts, g);
    for i in 0..rounds.len() {
        for k in i + 1..rounds.len() {
            let (a, b) = (&rounds[i], &rounds[k]);
            if same_body(a.part, b.part) || a.axis.dir.dot(b.axis.dir).abs() < 0.9994 {
                continue;
            }
            let apart = (b.axis.point - a.axis.point).reject_from(a.axis.dir).length();
            if (apart - (a.radius + b.radius)).abs() > FRICTION_GAP {
                continue;
            }
            // Side by side along the axles, not one past the other.
            let (ta, tb) = (a.axis.point.dot(a.axis.dir), b.axis.point.dot(a.axis.dir));
            if (ta - tb).abs() > a.half_width + b.half_width {
                continue;
            }
            let dot = a.axis.dir.dot(b.axis.dir);
            let towards = (b.axis.point - a.axis.point).reject_from(a.axis.dir).normalize_or_zero();
            out.push(GearMesh {
                a: (a.part, NO_FEATURE),
                b: (b.part, NO_FEATURE),
                kind: MeshKind::Friction,
                ratio: -(a.radius / b.radius) * dot.signum(),
                contact: a.axis.point + towards * a.radius,
                phase_error: None,
                forced: false,
                axes: Some((a.axis, b.axis)),
            });
        }
    }
    out
}

/// Rims this far apart (LDU) or closer still drive each other by friction (low-detail boxes are
/// a little off).
const FRICTION_GAP: f64 = 1.5;
/// Round parts smaller than this (radius, LDU) are pins, axles, bushes and round pin joiners,
/// not wheels: anything a stud across.
const MIN_WHEEL: f64 = 12.0;

/// A round part: its axis (model space), radius and half width along the axis.
struct Round {
    part: u32,
    axis: Line3,
    radius: f64,
    half_width: f64,
}

/// The round parts that can drive by friction: a part whose box is round about a pin or axle
/// hole through its middle (a wheel, a pulley), or one with no holes round about a line another
/// part of its body turns on (a tyre on its wheel). Gears are left out (they mesh). Per body and
/// line, the biggest.
/// A box round about local axis `i` through its centre: its radius, half width and centre.
fn round_about(lo: DVec3, hi: DVec3, i: usize) -> Option<(f64, f64, DVec3)> {
    let (e, c) = ((hi - lo) * 0.5, (hi + lo) * 0.5);
    let others: Vec<usize> = (0..3).filter(|&x| x != i).collect();
    ((e[others[0]] - e[others[1]]).abs() < 1.0).then(|| (e[others[0]], e[i], c))
}

/// The line a part is round about, through a pin or axle hole in its middle, with its radius and
/// half width (model space): a wheel, a disk, a pulley, also a pin or bush. `None` for a gear (it
/// meshes) or a part not round about its hole.
pub fn round_part(part: &PartInst) -> Option<(Line3, f64, f64)> {
    let (lo, hi) = part.bounds?;
    if part.data.features.iter().any(|f| matches!(f, FeatureR::Gear { .. } | FeatureR::Worm { .. })) {
        return None;
    }
    part.data.conns.iter().filter(|c| matches!(c.kind, kb_partdata::ConnKind::Cyl { .. })).find_map(|c| {
        let i = (0..3).find(|&i| c.axis[i].abs() > 0.999)?;
        let (r, w, centre) = round_about(lo, hi, i)?;
        let mut along = DVec3::ZERO;
        along[i] = (c.origin - centre)[i];
        ((c.origin - centre - along).length() <= 0.5)
            .then(|| (Line3 { point: part.xform.transform_point3(centre), dir: (part.xform.matrix3 * c.axis).normalize() }, r, w))
    })
}

/// Tyres with no connectors (most have no rim data) round a rim: a part with no pin or axle
/// connector, round about a line through a rim's hole, bigger than the rim and centred within its
/// width. Returns `(tyre, rim)` pairs, the tyre to ride with the rim (the biggest rim that fits).
pub(crate) fn tyre_riders(parts: &[PartInst]) -> Vec<(u32, u32)> {
    let rims: Vec<(u32, Line3, f64, f64)> = parts
        .iter()
        .enumerate()
        .filter_map(|(q, part)| round_part(part).map(|(l, r, w)| (q as u32, l, r, w)))
        .filter(|x| x.2 >= MIN_WHEEL * 0.5)
        .collect();
    let mut out = Vec::new();
    for (p, part) in parts.iter().enumerate() {
        let Some((lo, hi)) = part.bounds else { continue };
        if part.data.conns.iter().any(|c| matches!(c.kind, kb_partdata::ConnKind::Cyl { .. })) {
            continue;
        }
        let mut best: Option<(u32, f64)> = None;
        for i in 0..3 {
            let Some((r, w, centre)) = round_about(lo, hi, i) else { continue };
            if r < MIN_WHEEL || w >= r {
                continue;
            }
            let mut d = DVec3::ZERO;
            d[i] = 1.0;
            let axis = Line3 { point: part.xform.transform_point3(centre), dir: (part.xform.matrix3 * d).normalize() };
            for &(q, ref line, rr, rw) in &rims {
                let along = (axis.point - line.point).dot(line.dir).abs();
                if q as usize != p
                    && line.same_as(&axis, 1.0)
                    && rr < r
                    && rr > r * 0.3
                    && along <= rw + 1.0
                    && best.is_none_or(|b| rr > b.1)
                {
                    best = Some((q, rr));
                }
            }
        }
        if let Some((q, _)) = best {
            out.push((p as u32, q));
        }
    }
    out
}

/// A wheel that can stand on a floor: a disc of its radius and width about its axis (model
/// space, where built).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wheel {
    /// The tyre, or the wheel itself where it has none.
    pub part: u32,
    pub axis: Line3,
    pub radius: f64,
    pub half_width: f64,
    /// A tyre on a rim (rubber: it grips), not a bare wheel or dish (plastic: it rubs).
    pub tyre: bool,
}

impl Wheel {
    /// The lowest points of the disc's two rims with `down` (a unit vector) pointing down. A
    /// wheel lying flat has none: it does not roll.
    pub fn rim_points(&self, down: DVec3) -> Option<[DVec3; 2]> {
        let radial = (down - self.axis.dir * down.dot(self.axis.dir)).try_normalize()?;
        Some([-1.0, 1.0].map(|s| self.axis.point + self.axis.dir * (s * self.half_width) + radial * self.radius))
    }
}

/// The floor a model stands on (plan `sim-engine.md`, SE9): flat, at height `y` (model space;
/// +Y is down), under the lowest of its wheels.
#[derive(Debug, Clone, PartialEq)]
pub struct FloorSpec {
    pub y: f64,
    pub wheels: Vec<Wheel>,
    /// The lines the vehicle keeps to: the track laid in the model, a path drawn on the floor.
    pub paths: Vec<crate::PathLine>,
    /// The parts that are track (they stay where they are built, and the vehicle passes over them).
    pub track_parts: Vec<u32>,
}

/// Loose groups that rest on the model (plan `sim-engine.md`, SE10): a part of each, and the
/// model's discs (wheels, tyres, dishes), which roll on what they rest on.
#[derive(Debug, Clone, PartialEq)]
pub struct RestSpec {
    pub parts: Vec<u32>,
    pub discs: Vec<Wheel>,
}

/// The tyres on rims among `parts`: `(tyre, rim)` pairs. A model with some can be put on a floor.
pub fn tyres(parts: &[PartInst]) -> Vec<(u32, u32)> {
    tyre_riders(parts)
}

/// The model's wheels (per body and line the biggest round part: a tyre round its rim) and the
/// floor under the lowest of them. `None` without a wheel standing upright.
pub fn floor(parts: &[PartInst], g: &ConnectivityGraph) -> Option<FloorSpec> {
    let wheels = discs(parts, g);
    let y = wheels.iter().filter_map(|w| w.rim_points(DVec3::Y)).flatten().map(|p| p.y).fold(f64::NEG_INFINITY, f64::max);
    y.is_finite().then_some(FloorSpec { y, wheels, paths: Vec::new(), track_parts: Vec::new() })
}

/// The model's discs: its wheel-sized round parts, each one that can roll on its own.
pub fn discs(parts: &[PartInst], g: &ConnectivityGraph) -> Vec<Wheel> {
    let tyres = tyre_riders(parts);
    // Of the round parts of one body on one line, those side by side are each a wheel (two on
    // one axle); of those inside each other the biggest is (a tyre round its rim).
    let mut wheels: Vec<Wheel> = Vec::new();
    for r in all_rounds(parts, g) {
        let same = |k: &Wheel| {
            g.cluster_of[k.part as usize] == g.cluster_of[r.part as usize]
                && k.axis.same_as(&r.axis, 1.0)
                && (k.axis.point - r.axis.point).dot(r.axis.dir).abs() < k.half_width + r.half_width
        };
        let new =
            Wheel { part: r.part, axis: r.axis, radius: r.radius, half_width: r.half_width, tyre: tyres.iter().any(|t| t.0 == r.part) };
        match wheels.iter_mut().find(|k| same(k)) {
            Some(k) if r.radius > k.radius => *k = new,
            Some(_) => {}
            None => wheels.push(new),
        }
    }
    wheels
}

fn round_parts(parts: &[PartInst], g: &ConnectivityGraph) -> Vec<Round> {
    // The biggest per body and line: a tyre round its wheel drives, not the wheel inside it.
    let mut keep: Vec<Round> = Vec::new();
    for r in all_rounds(parts, g) {
        match keep.iter_mut().find(|k| g.cluster_of[k.part as usize] == g.cluster_of[r.part as usize] && k.axis.same_as(&r.axis, 1.0)) {
            Some(k) if r.radius > k.radius => *k = r,
            Some(_) => {}
            None => keep.push(r),
        }
    }
    keep
}

/// Every wheel-sized round part: those with a hole through their middle, and tyres.
fn all_rounds(parts: &[PartInst], g: &ConnectivityGraph) -> Vec<Round> {
    let mut lines: Vec<(u32, Line3)> = Vec::new();
    let mut out: Vec<Round> = Vec::new();
    for (p, part) in parts.iter().enumerate() {
        let Some((axis, r, w)) = round_part(part) else { continue };
        lines.push((g.cluster_of[p], axis));
        // A wheel is wider than it is thick (a round pin joiner side by side with another is not).
        if r >= MIN_WHEEL && w < r {
            out.push(Round { part: p as u32, axis, radius: r, half_width: w });
        }
    }
    // Tyres: no holes, round about a line their body turns on.
    for (p, part) in parts.iter().enumerate() {
        let Some((lo, hi)) = part.bounds else { continue };
        if part.data.conns.iter().any(|c| matches!(c.kind, kb_partdata::ConnKind::Cyl { .. })) {
            continue;
        }
        for i in 0..3 {
            let Some((r, w, centre)) = round_about(lo, hi, i) else { continue };
            if r < MIN_WHEEL || w >= r {
                continue;
            }
            let mut d = DVec3::ZERO;
            d[i] = 1.0;
            let axis = Line3 { point: part.xform.transform_point3(centre), dir: (part.xform.matrix3 * d).normalize() };
            if lines.iter().any(|(b, l)| *b == g.cluster_of[p] && l.same_as(&axis, 1.0)) {
                out.push(Round { part: p as u32, axis, radius: r, half_width: w });
                break;
            }
        }
    }
    out
}

/// Applies mesh overrides and ratio couplings to the meshes found. A mesh turned off goes; a mesh
/// forced on between two gears is the geometric mesh if they have one, else one from their teeth
/// (on parallel axes the gears turn opposite ways, otherwise the same way about their axes).
/// Returns the overrides that could not be applied (not two gears, or the same body).
pub(crate) fn apply_overrides(
    parts: &[PartInst],
    g: &mut ConnectivityGraph,
    meshes: &[crate::MeshOverride],
    ratios: &[crate::RatioOverride],
) -> Vec<crate::OverrideProblem> {
    use crate::OverrideRef;
    let same = |m: &GearMesh, a: (u32, u32), b: (u32, u32)| (m.a, m.b) == (a, b) || (m.a, m.b) == (b, a);
    let mut problems = Vec::new();
    for (oi, o) in meshes.iter().enumerate() {
        let had = g.meshes.iter().position(|m| same(m, o.a, o.b));
        match (o.on, had) {
            (false, Some(i)) => {
                g.meshes.remove(i);
            }
            (false, None) | (true, Some(_)) => {}
            (true, None) => {
                let gears = (world_gear(parts, o.a.0 as usize, o.a.1 as usize), world_gear(parts, o.b.0 as usize, o.b.1 as usize));
                let (Some(a), Some(b)) = gears else {
                    problems.push((OverrideRef::Mesh(oi), "both sides must be gears".to_string()));
                    continue;
                };
                if g.cluster_of[a.part as usize] == g.cluster_of[b.part as usize] {
                    problems.push((OverrideRef::Mesh(oi), "the gears are on one body".to_string()));
                    continue;
                }
                let mesh = gear_pair(&a, &b).unwrap_or_else(|| {
                    let teeth = f64::from(a.teeth) / f64::from(b.teeth);
                    let dot = a.axis.dot(b.axis);
                    // An internal gear turns the same way as the gear inside it.
                    let inside = if a.kind == GearKind::Internal || b.kind == GearKind::Internal { -1.0 } else { 1.0 };
                    let (kind, ratio) =
                        if dot.abs() > 0.9994 { (MeshKind::Spur, -teeth * dot.signum() * inside) } else { (MeshKind::Bevel, teeth) };
                    GearMesh {
                        a: (a.part, a.feat),
                        b: (b.part, b.feat),
                        kind,
                        ratio,
                        contact: (a.center + b.center) * 0.5,
                        phase_error: None,
                        forced: true,
                        axes: None,
                    }
                });
                g.meshes.push(GearMesh { forced: true, ..mesh });
            }
        }
    }
    for (ri, r) in ratios.iter().enumerate() {
        if r.a as usize >= g.cluster_of.len()
            || r.b as usize >= g.cluster_of.len()
            || g.cluster_of[r.a as usize] == g.cluster_of[r.b as usize]
        {
            problems.push((OverrideRef::Ratio(ri), "the parts are not two bodies".to_string()));
            continue;
        }
        g.meshes.push(GearMesh {
            a: (r.a, NO_FEATURE),
            b: (r.b, NO_FEATURE),
            kind: MeshKind::Ratio,
            ratio: r.ratio,
            contact: (r.a_axis.point + r.b_axis.point) * 0.5,
            phase_error: None,
            forced: true,
            axes: Some((r.a_axis, r.b_axis)),
        });
    }
    problems
}
