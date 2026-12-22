//! Connector instancing, spatial hashing and contact tests (S04 §2–§3).

use crate::{Line3, PartInst};
use glam::DVec3;
use kb_math::det::Det;
use kb_partdata::{Conn, ConnKind, Gender, SecKind};
use std::collections::{HashMap, HashSet};

/// A connector placed in model space.
#[derive(Debug, Clone)]
pub(crate) struct ConnInst {
    pub part: u32,
    pub index: u32,
    pub origin: DVec3,
    pub axis: DVec3,
}

impl ConnInst {
    pub fn def<'a>(&self, parts: &'a [PartInst]) -> &'a Conn {
        &parts[self.part as usize].data.conns[self.index as usize]
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ContactKind {
    /// Rotation keyed (axle in axle hole, stud in a part): no relative motion.
    Locked,
    /// Free rotation about the shared axis (pin in hole, axle in round hole).
    Free,
    /// Rotation keyed, sliding along the axis free: a driving ring on its ridged extension.
    Slide,
}

/// Two connectors that engage.
#[derive(Debug, Clone, PartialEq)]
pub struct Contact {
    /// The part with the male connector (or the stud).
    pub male: u32,
    /// The part with the female connector (or the part a stud is inserted into).
    pub female: u32,
    pub kind: ContactKind,
    /// A point on the shared axis and its direction.
    pub point: DVec3,
    pub dir: DVec3,
    /// The male connector's own axis (oriented like `dir`), level with `point`. An axle whose
    /// bearings' lines disagree (holes placed a little tilted or apart, each within the contact
    /// tolerance) turns about it.
    pub axle: Line3,
    pub friction: bool,
    /// An axle in a round hole: besides turning, it can slide along the axis.
    pub slides: bool,
    /// Engaged length along the axis (LDU); 0 for studs.
    pub overlap: f64,
    /// The male and female connectors' extents along `dir`, measured from `point` (LDU).
    pub male_range: (f64, f64),
    pub female_range: (f64, f64),
    /// Connector indices within each part's resolved data (`None`: a stud's receiving part).
    pub male_ci: u32,
    pub female_ci: Option<u32>,
    pub male_conn: u32,
    pub female_conn: Option<u32>,
}

pub(crate) fn instance_connectors(parts: &[PartInst]) -> Vec<ConnInst> {
    let mut out = Vec::new();
    for (pi, p) in parts.iter().enumerate() {
        for (ci, c) in p.data.conns.iter().enumerate() {
            let axis = (p.xform.matrix3 * c.axis).normalize_or_zero();
            out.push(ConnInst { part: pi as u32, index: ci as u32, origin: p.xform.transform_point3(c.origin), axis });
        }
    }
    out
}

const CELL: f64 = 20.0;

fn cell_of(p: DVec3) -> (i32, i32, i32) {
    ((p.x / CELL).floor() as i32, (p.y / CELL).floor() as i32, (p.z / CELL).floor() as i32)
}

/// Points every `step` LDU along a cylinder connector (both ends included).
fn samples(c: &ConnInst, len: f64, step: f64) -> impl Iterator<Item = DVec3> + '_ {
    let n = (len / step).ceil().max(1.0) as u32;
    (0..=n).map(move |i| c.origin + c.axis * (len * f64::from(i) / f64::from(n)))
}

/// Cosine of the angle tolerance for parallel axes (1°).
const PARALLEL_COS: f64 = 0.999_847_7;
/// Maximum distance between two axis lines to count as colinear (LDU). Wider tolerances join parts
/// that are merely near each other in models built with some slop (1 LDU bound CardanLift; a
/// looser pass for unattached parts tripled TRON-Steppers' loops). Slop is for the user to fix.
const COLINEAR_DIST: f64 = 0.5;
/// The same for a shaft turning in a round hole of a part that holds two meshed gears' shafts
/// (LDU): the holes across a bent beam's bend are not on the 20 LDU grid (54.4 across a 4 x 4
/// bend), so such a beam holding gears at their pitch distance (55) misses one shaft by about 0.5.
/// Only taken where the mesh explains it ([`slop_contacts`], then `mesh_held`), not everywhere.
pub(crate) const MESH_SLOP_DIST: f64 = 0.75;
/// Minimum engagement length (LDU).
const MIN_OVERLAP: f64 = 1.0;
/// Largest round section that counts as a bar (3.18 mm bars are 4 LDU in radius).
const BAR_RADIUS: f64 = 4.5;
/// A round hole wider than its male by more than this does not hold it (LDU): an axle through a
/// 60-tooth turntable's open centre (radius 37). Counterbores (8 around a 4 LDU bar) still do.
const LOOSE_GAP: f64 = 8.0;

pub(crate) fn find_contacts(parts: &[PartInst], conns: &[ConnInst]) -> Vec<Contact> {
    let mut out = cylinder_contacts(parts, conns, COLINEAR_DIST, PARALLEL_COS);
    let in_holes = stud_in_hole_contacts(parts, conns);
    // A stud in a clip (LDCad's `SNAP_CLP`: an old piston block's clips on its rod's side
    // knobs) turns in it: no lock from the stud sitting inside the clip's part as well.
    let clipped: HashSet<(u32, u32)> = in_holes
        .iter()
        .filter(|c| c.female_conn.is_some_and(|f| matches!(conns[f as usize].def(parts).kind, ConnKind::Cyl { friction: true, .. })))
        .map(|c| (c.male_conn, c.female))
        .collect();
    out.extend(stud_contacts(parts, conns).into_iter().filter(|c| !clipped.contains(&(c.male_conn, c.female))));
    out.extend(in_holes);
    out
}

/// Males turning in round holes between [`COLINEAR_DIST`] and [`MESH_SLOP_DIST`] off: candidates
/// for contacts a gear mesh explains.
pub(crate) fn slop_contacts(parts: &[PartInst], conns: &[ConnInst]) -> Vec<Contact> {
    cylinder_contacts(parts, conns, MESH_SLOP_DIST, PARALLEL_COS)
        .into_iter()
        .filter(|c| {
            let (m, f) = (&conns[c.male_conn as usize], &conns[c.female_conn.unwrap_or(0) as usize]);
            c.female_conn.is_some() && (m.origin - f.origin).reject_from(f.axis).length() > COLINEAR_DIST
        })
        .collect()
}

/// Axles in a motor's output between [`COLINEAR_DIST`] and [`NEAR_MAX`] off its axis. An axle
/// that far inside the output's axle hole can be nowhere else (the two overlap), so the motor
/// turns it; without this a model placed with a little slop has a motor that turns nothing (plan
/// `sim-engine.md`, SE4a). The contact is put on the axle's own line, where its other holes are,
/// so the output is one more bearing on that line and not a second, misaligned one.
pub(crate) fn output_contacts(parts: &[PartInst], conns: &[ConnInst]) -> Vec<Contact> {
    let has_axle =
        |d: &kb_partdata::Conn| matches!(&d.kind, ConnKind::Cyl { sections, .. } if sections.iter().any(|s| s.kind == SecKind::Axle));
    let outputs: Vec<(usize, &ConnInst)> = conns
        .iter()
        .enumerate()
        .filter(|(_, c)| {
            let d = c.def(parts);
            d.spins && has_axle(d) && matches!(d.kind, ConnKind::Cyl { gender: Gender::Female, .. })
        })
        .collect();
    let mut out = Vec::new();
    for &(fi, f) in &outputs {
        for (mi, m) in conns.iter().enumerate() {
            let md = m.def(parts);
            if m.part == f.part || !has_axle(md) || !matches!(md.kind, ConnKind::Cyl { gender: Gender::Male, .. }) {
                continue;
            }
            // (Cheap first: most axles are nowhere near.)
            if (m.origin - f.origin).reject_from(f.axis).length() <= COLINEAR_DIST || m.origin.distance(f.origin) > md.length() + 40.0 {
                continue;
            }
            let Some(c) = cylinder_contact(parts, m, f, NEAR_MAX, PARALLEL_COS) else { continue };
            if c.kind == ContactKind::Free && !c.slides && !c.friction {
                out.push(Contact { point: c.axle.point, male_conn: mi as u32, female_conn: Some(fi as u32), ..c });
            }
        }
    }
    out
}

/// Cosine of the angle tolerance for near misses (2°).
const NEAR_PARALLEL_COS: f64 = 0.999_390_8;
/// Axes further apart than this are not a near miss but simply different holes (LDU).
pub(crate) const NEAR_MAX: f64 = 3.0;

/// A male and a female cylinder that would engage if one part moved a little: parallel within
/// 2°, overlapping and fitting in profile, with axes 0.5–3 LDU apart (or 1–2° out of parallel).
#[derive(Debug, Clone)]
pub struct NearMiss {
    pub male: u32,
    pub female: u32,
    /// The female's axis direction.
    pub dir: DVec3,
    /// A point on the female's axis, in the middle of the would-be engagement.
    pub point: DVec3,
    /// How far to move the male part (across the axis) to put its axis on the female's.
    pub offset: DVec3,
    /// Angle between the axes (degrees).
    pub angle_deg: f64,
}

/// Near misses between cylinder connectors (see [`NearMiss`]).
pub(crate) fn near_misses(parts: &[PartInst], conns: &[ConnInst]) -> Vec<NearMiss> {
    cylinder_contacts(parts, conns, NEAR_MAX, NEAR_PARALLEL_COS)
        .into_iter()
        .filter_map(|c| {
            let (m, f) = (&conns[c.male_conn as usize], &conns[c.female_conn? as usize]);
            // The male axis point level with the engagement middle on the female axis.
            let s = (c.point - m.origin).dot(m.axis);
            let offset = (c.point - (m.origin + m.axis * s)).reject_from(f.axis);
            let angle_deg = m.axis.dot(f.axis).abs().min(1.0).dacos().to_degrees();
            let exact = offset.length() <= COLINEAR_DIST && m.axis.dot(f.axis).abs() >= PARALLEL_COS;
            (!exact).then_some(NearMiss { male: m.part, female: f.part, dir: f.axis, point: c.point, offset, angle_deg })
        })
        .collect()
}

/// Cylinder contacts whose axes lie within `tol` and are parallel within `cos_tol`.
fn cylinder_contacts(parts: &[PartInst], conns: &[ConnInst], tol: f64, cos_tol: f64) -> Vec<Contact> {
    // Female cylinders by cell, sampled densely enough that any overlapping male sample hits
    // a cell that contains a sample of the female. Each sample also goes into the cells within
    // `tol` of it: parts are placed to about 1e-3 LDU, so a male and a female axis lying on a
    // cell boundary (z = −180 vs −180.00012) would otherwise land in neighbouring cells.
    let mut female_cells: HashMap<(i32, i32, i32), Vec<u32>> = HashMap::new();
    for (i, c) in conns.iter().enumerate() {
        let d = c.def(parts);
        if let ConnKind::Cyl { gender: Gender::Female, .. } = d.kind {
            let mut seen = HashSet::new();
            for p in samples(c, d.length(), 4.0) {
                for corner in 0..8 {
                    let pad = |bit: i32| if corner & bit == 0 { -tol } else { tol };
                    let cell = cell_of(p + DVec3::new(pad(1), pad(2), pad(4)));
                    if seen.insert(cell) {
                        female_cells.entry(cell).or_default().push(i as u32);
                    }
                }
            }
        }
    }
    let mut out = Vec::new();
    let mut tested: HashSet<(u32, u32)> = HashSet::new();
    for (mi, m) in conns.iter().enumerate() {
        let md = m.def(parts);
        let ConnKind::Cyl { gender: Gender::Male, .. } = md.kind else { continue };
        for p in samples(m, md.length(), 4.0) {
            let Some(cands) = female_cells.get(&cell_of(p)) else { continue };
            for &fi in cands {
                let f = &conns[fi as usize];
                if f.part == m.part || !tested.insert((mi as u32, fi)) {
                    continue;
                }
                if let Some(c) = cylinder_contact(parts, m, f, tol, cos_tol) {
                    out.push(Contact { male_conn: mi as u32, female_conn: Some(fi), ..c });
                }
            }
        }
    }
    out
}

/// The S04 §3 cylinder test: colinear axes (within `tol`), enough axial overlap, and profiles
/// that fit.
fn cylinder_contact(parts: &[PartInst], m: &ConnInst, f: &ConnInst, tol: f64, cos_tol: f64) -> Option<Contact> {
    if m.axis.dot(f.axis).abs() < cos_tol {
        return None;
    }
    let off_axis = (m.origin - f.origin).reject_from(f.axis).length();
    if off_axis > tol {
        return None;
    }
    let (md, fd) = (m.def(parts), f.def(parts));
    if md.group != fd.group {
        return None;
    }
    let (ml, fl) = (md.length(), fd.length());
    // Male interval in the female's axial coordinate.
    let t0 = (m.origin - f.origin).dot(f.axis);
    let t1 = t0 + ml * m.axis.dot(f.axis).signum();
    let (lo, hi) = (t0.min(t1).max(0.0), t0.max(t1).min(fl));
    let overlap = hi - lo;
    if overlap < MIN_OVERLAP {
        return None;
    }
    // Profiles at the middle of the engaged range.
    let mid_f = (lo + hi) * 0.5;
    let mid_m = (mid_f - t0).abs();
    // A grouped pair fits by its group (LDCad's rule, `kb_partdata::ldcad::group_joint`): a hinge
    // brick's round pin turns in its round hole about the connector's axis; keyed sections hold
    // (a mast) or slide (a driving ring on its ridges) as the group says.
    // Not a link clipped on the next of its kind, nor on another chain link (a chain's or a
    // tread's links hinge so, and a tread link or an attachment link takes the chain link's
    // clips: 3873 in a run of 3711).
    let (md_part, fd_part) = (&parts[m.part as usize].data, &parts[f.part as usize].data);
    let links = std::sync::Arc::ptr_eq(md_part, fd_part) || (md_part.link.is_some() && fd_part.link.is_some());
    let clip = matches!(fd.kind, ConnKind::Cyl { friction: true, .. }) && !links;
    let fit = |ms: &kb_partdata::Section, fs: &kb_partdata::Section| -> Option<ContactKind> {
        let clip = clip && fs.radius <= BAR_RADIUS + 0.6;
        let group_joint = md.group.as_deref().map(|g| kb_partdata::ldcad::group_joint(g, ms.kind, fs.kind));
        Some(match (ms.kind, fs.kind) {
            _ if group_joint.is_some() => match group_joint {
                Some((true, _)) => ContactKind::Free,
                Some((false, true)) => ContactKind::Slide,
                _ => ContactKind::Locked,
            },
            // A motor output turns relative to its housing even with an axle in it.
            (SecKind::Axle, SecKind::Axle) if (ms.radius - fs.radius).abs() < 0.6 && (md.spins || fd.spins) => ContactKind::Free,
            (SecKind::Axle, SecKind::Axle) if (ms.radius - fs.radius).abs() < 0.6 => ContactKind::Locked,
            // A bar in a clip (LDCad's `SNAP_CLP`: a bar-sized round female that grips): the clip
            // holds it fast, as a model means it; a hinge made of one is a joint set by hand.
            (SecKind::Round, SecKind::Round) if clip && ms.radius <= fs.radius + 0.6 && fs.radius - ms.radius <= LOOSE_GAP => {
                ContactKind::Locked
            }
            (_, SecKind::Round) if ms.radius <= fs.radius + 0.6 && fs.radius - ms.radius <= LOOSE_GAP => ContactKind::Free,
            // A bar (antenna, handle) pushed into an axle hole: the cross ribs grip it.
            (SecKind::Round, SecKind::Axle) if ms.radius <= BAR_RADIUS => ContactKind::Free,
            _ => return None,
        })
    };
    let (mut ms, mut fs) = (md.section_at(mid_m)?, fd.section_at(mid_f)?);
    let mut kind = fit(ms, fs);
    // Where the middle doesn't hold it (an axle through a round brick's wide underside), the
    // section along the engaged range that holds it best: an axle hole at the brick's top.
    if md.group.is_none()
        && let ConnKind::Cyl { sections, .. } = &fd.kind
    {
        let rank = |k: Option<ContactKind>| match k {
            Some(ContactKind::Locked) => 3,
            Some(ContactKind::Slide) => 2,
            Some(ContactKind::Free) => 1,
            None => 0,
        };
        let mut at: f64 = 0.0;
        for sec in sections {
            let (a, b) = (at.max(lo), (at + sec.length).min(hi));
            at += sec.length;
            if b - a < MIN_OVERLAP {
                continue;
            }
            let t = (a + b) * 0.5;
            let Some(m_sec) = md.section_at((t - t0).abs()) else { continue };
            let k = fit(m_sec, sec);
            if rank(k) > rank(kind) {
                (ms, fs, kind) = (m_sec, sec, k);
            }
        }
    }
    let kind = kind?;
    let group_joint = md.group.as_deref().map(|g| kb_partdata::ldcad::group_joint(g, ms.kind, fs.kind));
    // Only a male turning in a round hole gets the mesh slop (the near-miss pass asks with its own,
    // wider tolerance).
    if off_axis > COLINEAR_DIST && tol <= MESH_SLOP_DIST && !(kind == ContactKind::Free && fs.kind == SecKind::Round) {
        return None;
    }
    let gripped = ms.kind == SecKind::Round && fs.kind == SecKind::Axle;
    let point = f.origin + f.axis * mid_f;
    let axle_dir = m.axis * m.axis.dot(f.axis).signum();
    let axle = Line3 { point: m.origin + m.axis * (point - m.origin).dot(m.axis), dir: axle_dir };
    let friction =
        gripped || matches!(md.kind, ConnKind::Cyl { friction: true, .. }) || matches!(fd.kind, ConnKind::Cyl { friction: true, .. });
    Some(Contact {
        male: m.part,
        female: f.part,
        kind,
        point,
        dir: f.axis,
        axle,
        friction,
        slides: kind == ContactKind::Slide
            || (kind == ContactKind::Free && ms.kind == SecKind::Axle && fs.kind == SecKind::Round)
            || (kind == ContactKind::Free && group_joint.is_some_and(|(_, slides)| slides)),
        overlap,
        male_range: (t0.min(t1) - mid_f, t0.max(t1) - mid_f),
        female_range: (-mid_f, fl - mid_f),
        male_ci: m.index,
        female_ci: Some(f.index),
        male_conn: 0,
        female_conn: None,
    })
}

/// A LEGO stud's radius (LDU): it fits a Technic pin hole.
const STUD_RADIUS: f64 = 6.0;

/// Studs pushed into a Technic pin hole (a minifig telescope's stud in a tread link's hole): the
/// stud's middle lies on the axis of a round female cylinder, inside it, where the hole is at
/// least stud-sized; the hole also has a pin-sized section (a pin hole, not a bigger bore). The
/// stud holds by friction and can turn, like a friction pin.
///
/// Stud-sized holes in a group are grooves that take studs only all together: a 3713 bush's
/// grooved flange wedged between four studs. A group holds when every groove of it takes a stud of
/// one part (its contacts on parallel axes then lock the two), and otherwise is no connection.
fn stud_in_hole_contacts(parts: &[PartInst], conns: &[ConnInst]) -> Vec<Contact> {
    let pin_hole = |d: &Conn| match &d.kind {
        ConnKind::Cyl { gender: Gender::Female, sections, .. } => {
            sections.iter().all(|s| s.kind == SecKind::Round) && sections.iter().any(|s| (s.radius - STUD_RADIUS).abs() < 0.6)
        }
        _ => false,
    };
    let mut holes: HashMap<(i32, i32, i32), Vec<u32>> = HashMap::new();
    for (i, c) in conns.iter().enumerate() {
        let d = c.def(parts);
        if pin_hole(d) {
            let mut seen = HashSet::new();
            for p in samples(c, d.length(), 4.0) {
                if seen.insert(cell_of(p)) {
                    holes.entry(cell_of(p)).or_default().push(i as u32);
                }
            }
        }
    }
    let mut out = Vec::new();
    for (ci, c) in conns.iter().enumerate() {
        let ConnKind::Stud { height } = c.def(parts).kind else { continue };
        let probe = c.origin + c.axis * (height * 0.5);
        let Some(cands) = holes.get(&cell_of(probe)) else { continue };
        let mut hit: Vec<u32> = Vec::new();
        for &fi in cands {
            let f = &conns[fi as usize];
            if f.part == c.part || hit.contains(&f.part) || c.axis.dot(f.axis).abs() < PARALLEL_COS {
                continue;
            }
            let fd = f.def(parts);
            let t = (probe - f.origin).dot(f.axis);
            if (probe - f.origin).reject_from(f.axis).length() > COLINEAR_DIST || t < 0.0 || t > fd.length() {
                continue;
            }
            if !fd.section_at(t).is_some_and(|s| s.radius >= STUD_RADIUS - 0.1) {
                continue;
            }
            hit.push(f.part);
            let point = f.origin + f.axis * t;
            out.push(Contact {
                male: c.part,
                female: f.part,
                kind: ContactKind::Free,
                point,
                dir: f.axis,
                axle: Line3 { point, dir: f.axis },
                friction: true,
                slides: false,
                overlap: height,
                male_range: (-height * 0.5, height * 0.5),
                female_range: (-t, fd.length() - t),
                male_ci: c.index,
                female_ci: Some(f.index),
                male_conn: ci as u32,
                female_conn: Some(fi),
            });
        }
    }
    // Grooves hold only when all of their group take studs of one part.
    let group_of = |c: &Contact| parts[c.female as usize].data.conns[c.female_ci.unwrap_or(0) as usize].group.clone();
    let complete = |c: &Contact| {
        let Some(g) = group_of(c) else { return true };
        let size = parts[c.female as usize].data.conns.iter().filter(|d| d.group.as_ref() == Some(&g)).count();
        let mut taken: Vec<u32> = out
            .iter()
            .filter(|o| (o.female, o.male) == (c.female, c.male) && group_of(o).as_ref() == Some(&g))
            .filter_map(|o| o.female_ci)
            .collect();
        taken.sort_unstable();
        taken.dedup();
        taken.len() == size
    };
    let keep: Vec<bool> = out.iter().map(complete).collect();
    out.into_iter().zip(keep).filter_map(|(c, k)| k.then_some(c)).collect()
}

/// Whether a stud based at `base`, along `axis` in part `p`'s frame, has nothing of `p` at it: no
/// declared socket there, and none of its surface within the stud's width.
fn in_thin_air(p: &PartInst, base: DVec3, axis: DVec3) -> bool {
    let Some(surface) = p.data.under.surface.as_deref() else { return false };
    let socket = p.data.under.sockets.iter().any(|s| s.at.distance(base) < 1.0 && s.axis.dot(axis) > 0.98);
    !socket && !surface.touches(base, axis)
}

/// Studs connect to whatever part their middle sits inside (by its bounding box: a stud also goes
/// in half a stud off the declared sockets), unless there is nothing of the part where the stud is
/// (the air under an arch, the open corner of a curved brick). Not onto a smooth top: a
/// stud pointing down into a part without studs of its own (an axle's stud end resting on a tile)
/// is no connection, unless it goes into a hole there. Studs into a part's underside, sideways
/// into side anti-studs (a plate on headlight bricks), and down onto a studded top (models built
/// in Studio join those) are.
/// A stud within 60° of pointing straight down into a part goes onto its top.
const STUD_DOWN_COS: f64 = 0.5;
/// How far above the base of a part's top studs another stud's base counts as level with them (LDU).
const STUD_LEVEL_TOL: f64 = 1.0;

/// Whether a stud based at `base`, along `axis` in part `p`'s frame, stands up level with `p`'s own
/// top studs. The bounds take those in, but that is beside the part, not in it: a plate in a
/// corner plate's notch.
fn beside_own_studs(p: &PartInst, base: DVec3, axis: DVec3) -> bool {
    let up = |a: DVec3| a.dot(DVec3::NEG_Y) > 0.99;
    let own = p.data.conns.iter().filter(|o| matches!(o.kind, ConnKind::Stud { .. }) && up(o.axis)).map(|o| o.origin.y);
    up(axis) && own.reduce(f64::min).is_some_and(|top| base.y <= top + STUD_LEVEL_TOL)
}

fn stud_contacts(parts: &[PartInst], conns: &[ConnInst]) -> Vec<Contact> {
    // World AABB cells of every part with bounds.
    let mut cells: HashMap<(i32, i32, i32), Vec<u32>> = HashMap::new();
    for (pi, p) in parts.iter().enumerate() {
        let Some((lo, hi)) = p.bounds else { continue };
        // Only System-style parts take studs: parts with studs of their own (bricks, plates,
        // Technic bricks) or without Technic connectors (tiles, slopes, panels). Gears, beams,
        // axles and pins have air in their bounding boxes and no anti-studs.
        if !p.data.takes_studs() {
            continue;
        }
        let corners = (0..8).map(|i| {
            p.xform.transform_point3(DVec3::new(
                if i & 1 == 0 { lo.x } else { hi.x },
                if i & 2 == 0 { lo.y } else { hi.y },
                if i & 4 == 0 { lo.z } else { hi.z },
            ))
        });
        let (wlo, whi) = corners.fold((DVec3::MAX, DVec3::MIN), |(a, b), c| (a.min(c), b.max(c)));
        let (c0, c1) = (cell_of(wlo), cell_of(whi));
        if (c1.0 - c0.0 + 1) * (c1.1 - c0.1 + 1) * (c1.2 - c0.2 + 1) > 4096 {
            continue; // enormous parts (baseplates) are skipped for now
        }
        for x in c0.0..=c1.0 {
            for y in c0.1..=c1.1 {
                for z in c0.2..=c1.2 {
                    cells.entry((x, y, z)).or_default().push(pi as u32);
                }
            }
        }
    }
    let mut out = Vec::new();
    for (ci, c) in conns.iter().enumerate() {
        let ConnKind::Stud { height } = c.def(parts).kind else { continue };
        let probe = c.origin + c.axis * (height * 0.5);
        let Some(cands) = cells.get(&cell_of(probe)) else { continue };
        let mut hit: Vec<u32> = Vec::new();
        for &pi in cands {
            if pi == c.part || hit.contains(&pi) {
                continue;
            }
            let p = &parts[pi as usize];
            let Some((lo, hi)) = p.bounds else { continue };
            let inv = p.xform.inverse();
            let local = inv.transform_point3(probe);
            let inside = local.cmpge(lo + DVec3::splat(0.5)).all() && local.cmple(hi - DVec3::splat(0.5)).all();
            // Down onto a smooth top (LDraw +Y is down), and not into a hole of it?
            let down = inv.transform_vector3(c.axis).normalize_or_zero().dot(DVec3::Y) > STUD_DOWN_COS
                && !p.data.conns.iter().any(|h| matches!(h.kind, ConnKind::Stud { .. }))
                && !p.data.conns.iter().any(|h| {
                    let ConnKind::Cyl { gender: Gender::Female, .. } = h.kind else { return false };
                    let (o, d) = (p.xform.transform_point3(h.origin), (p.xform.matrix3 * h.axis).normalize_or_zero());
                    d.dot(c.axis).abs() > 0.98 && (c.origin - o).reject_from(d).length() < 3.0
                });
            let local_axis = inv.transform_vector3(c.axis).normalize_or_zero();
            let base = inv.transform_point3(c.origin);
            if inside && !down && !beside_own_studs(p, base, local_axis) && !in_thin_air(p, base, local_axis) {
                hit.push(pi);
                out.push(Contact {
                    male: c.part,
                    female: pi,
                    kind: ContactKind::Locked,
                    point: probe,
                    dir: c.axis,
                    axle: Line3 { point: probe, dir: c.axis },
                    friction: false,
                    slides: false,
                    overlap: 0.0,
                    male_range: (0.0, 0.0),
                    female_range: (0.0, 0.0),
                    male_ci: c.index,
                    female_ci: None,
                    male_conn: ci as u32,
                    female_conn: None,
                });
            }
        }
    }
    out
}
