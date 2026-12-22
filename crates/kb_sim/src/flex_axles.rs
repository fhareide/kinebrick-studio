//! Flexible axles made other ways than our `CURVE` helper (plan `mechanism-coverage.md`, phase 4):
//! a straight flex axle part (32580 and its family), or a bent one LDCad made as a submodel of
//! the same pieces. Each carries the turn end to end: the parts its two ends sit in turn 1:1, as
//! a `CURVE` axle does (`overrides::curve_couplings`). The axle itself joins nothing; it is drawn
//! turning with the part one end sits in ([`FlexSpin`]), its cross axle's ridges going round.
//!
//! An end is found from its pieces, as LDCad and the library draw them: the round tip
//! (`stud3a.dat`) and next to it the first piece of the cross axle (`s\faxle1.dat`), which give
//! the way in along the axle; the cross axle's middle, the family's `seat` from the tip, sits in
//! the hole. The round tip beyond it, poking out of that part, turns in the round hole it passes
//! into: there the part the end sits in turns, about the end's line, as on a pin.

use glam::{DAffine3, DVec3};
use kb_connect::{ForcedJoint, JointOverride, Line3, PartInst, RatioOverride};
use kb_ldraw::{Library, Line, PartName};
use kb_mesh::{MeshKey, Scene};
use kb_partdata::flex::{FlexCatalogue, PathFamily};
use kb_partdata::{ConnKind, Gender, SecKind};

/// What flexible axles couple: 1:1 ratios and joints, each with the axle's id.
pub type Couplings = (Vec<(RatioOverride, String)>, Vec<(JointOverride, String)>);

/// The cross axle's first piece is this near its tip's piece (LDU).
const NEXT_PIECE: f64 = 8.0;
/// An end's middle this near a hole's line, and inside its length, sits in it (LDU).
const IN_HOLE: f64 = 2.0;

/// A flexible axle and its two ends in world space: where each end's middle is and the way in
/// along the axle from there.
#[derive(Debug, Clone)]
pub struct FlexAxle {
    /// The scene instances that draw it (left out of the parts that join).
    pub instances: Vec<usize>,
    pub ends: [(DVec3, DVec3); 2],
    /// What it is, for messages: the part or the file.
    pub name: String,
    /// The submodel placement that draws it, when it is a submodel of its pieces (LDCad's).
    pub placement: Option<u32>,
}

impl FlexAxle {
    /// The parts (graph indices) its ends sit in by their cross axles.
    pub fn held(&self, parts: &[PartInst]) -> [Option<u32>; 2] {
        self.ends.map(|(p, d)| hole_of(parts, p, d, true, None))
    }

    /// Its pieces' places in order along it from its first end, in the model (one per place):
    /// the shape it is bent to.
    pub fn points(&self, scene: &Scene) -> Vec<DVec3> {
        let (start, inward) = self.ends[0];
        let mut out: Vec<DVec3> = Vec::new();
        for (_, p, _) in walk(&self.instances, start, inward, |i| scene.instances[i].xform) {
            if out.last().is_none_or(|q| q.distance(p) > 0.01) {
                out.push(p);
            }
        }
        out
    }
}

/// Whether `name` is the piece file `piece` (`s\faxle1.dat`, either slash, any case).
fn is_piece(name: &PartName, piece: &str) -> bool {
    name.as_str().replace('/', "\\").eq_ignore_ascii_case(&piece.replace('/', "\\"))
}

/// The two ends of an axle drawn by `pieces` (each a placed file), in the frame they are in.
fn ends_of<'a>(fam: &PathFamily, pieces: impl Iterator<Item = (DAffine3, &'a PartName)> + Clone) -> Option<[(DVec3, DVec3); 2]> {
    let (tip, next) = (fam.start.first()?, fam.start.get(1)?);
    let tips: Vec<DVec3> = pieces.clone().filter(|(_, n)| is_piece(n, &tip.file)).map(|(x, _)| x.translation).collect();
    let nexts: Vec<DVec3> = pieces.filter(|(_, n)| is_piece(n, &next.file)).map(|(x, _)| x.translation).collect();
    let ends: Vec<(DVec3, DVec3)> = tips
        .iter()
        .filter_map(|&p| {
            let q = nexts.iter().copied().filter(|q| q.distance(p) < NEXT_PIECE).min_by(|a, b| a.distance(p).total_cmp(&b.distance(p)))?;
            let inward = (q - p).normalize_or_zero();
            Some((p + inward * (fam.seat - tip.s), inward))
        })
        .collect();
    <[(DVec3, DVec3); 2]>::try_from(ends).ok()
}

/// The pieces a file places: its type-1 lines.
fn pieces(file: &kb_ldraw::LdFile) -> Vec<(DAffine3, PartName)> {
    file.lines
        .iter()
        .filter_map(|e| match &e.line {
            Line::Ref { xform, file, .. } => Some((*xform, file.clone())),
            _ => None,
        })
        .collect()
}

/// `ends` moved by `xf` into the model.
fn placed(xf: &DAffine3, ends: [(DVec3, DVec3); 2]) -> [(DVec3, DVec3); 2] {
    ends.map(|(p, d)| (xf.transform_point3(p), (xf.matrix3 * d).normalize_or_zero()))
}

/// Every flexible axle in the scene that is not a `CURVE` helper's (`curve_files`: the files those
/// write).
pub fn find(lib: &Library, scene: &Scene, flex: Option<&FlexCatalogue>, curve_files: &[String]) -> Vec<FlexAxle> {
    let Some(cat) = flex else { return Vec::new() };
    let families: Vec<&PathFamily> = cat.families.iter().filter_map(|f| f.path.as_ref()).filter(|p| p.transmits).collect();
    if families.is_empty() {
        return Vec::new();
    }
    let ends_in = |list: &[(DAffine3, PartName)]| families.iter().find_map(|fam| ends_of(fam, list.iter().map(|(x, n)| (*x, n))));
    let is_curve = |f: &kb_ldraw::LdFile| f.name.as_ref().is_some_and(|n| curve_files.iter().any(|c| n.as_str().eq_ignore_ascii_case(c)));
    let mut out = Vec::new();
    // A part of a family, or a part-like file of its pieces, placed whole.
    for (i, inst) in scene.instances.iter().enumerate() {
        let (list, name) = match &inst.mesh {
            MeshKey::Library(n) => {
                if !families.iter().any(|f| f.parts.iter().any(|p| p.part.eq_ignore_ascii_case(n.stem()))) {
                    continue;
                }
                let Ok(doc) = lib.load(n) else { continue };
                let Some(f) = doc.files.first() else { continue };
                (pieces(f), n.to_string())
            }
            &MeshKey::Doc { doc, file } => {
                let Some((_, f)) = scene.doc_file(doc, file).filter(|(_, f)| !is_curve(f)) else { continue };
                (pieces(f), f.name.as_ref().map_or_else(String::new, |n| n.to_string()))
            }
        };
        if let Some(ends) = ends_in(&list) {
            out.push(FlexAxle { instances: vec![i], ends: placed(&inst.xform, ends), name, placement: None });
        }
    }
    // A submodel of its pieces, each placed as an instance of its own.
    for (pi, pl) in scene.placements.iter().enumerate() {
        let Some((_, f)) = scene.doc_file(pl.file.0, pl.file.1).filter(|(_, f)| !is_curve(f)) else { continue };
        let Some(ends) = ends_in(&pieces(f)) else { continue };
        let instances: Vec<usize> = (0..scene.instances.len()).filter(|&i| scene.instances[i].parent == Some(pi as u32)).collect();
        let name = f.name.as_ref().map_or_else(String::new, |n| n.to_string());
        out.push(FlexAxle { instances, ends: placed(&pl.xform, ends), name, placement: Some(pi as u32) });
    }
    out
}

/// The round tip's middle, this far out from the end's middle (LDU): the tip is the outer 20.
const TIP_OUT: f64 = 20.0;

/// The part (not `but`) with a hole of kind `axle` (else round) that `(at, inward)` sits in.
fn hole_of(parts: &[PartInst], at: DVec3, inward: DVec3, axle: bool, but: Option<u32>) -> Option<u32> {
    parts.iter().enumerate().filter(|&(pi, _)| Some(pi as u32) != but).find_map(|(pi, p)| {
        p.data
            .conns
            .iter()
            .any(|c| {
                let ConnKind::Cyl { gender: Gender::Female, sections, .. } = &c.kind else { return false };
                if sections.iter().any(|s| s.kind == SecKind::Axle) != axle {
                    return false;
                }
                let origin = p.xform.transform_point3(c.origin);
                let axis = (p.xform.matrix3 * c.axis).normalize_or_zero();
                let t = (at - origin).dot(axis);
                axis.dot(inward).abs() > 0.98
                    && (-IN_HOLE..=c.length() + IN_HOLE).contains(&t)
                    && (at - origin - axis * t).length() < IN_HOLE
            })
            .then_some(pi as u32)
    })
}

/// Where an end (its middle `at`, the way in along the axle `inward`, sitting in `part`) has its
/// round tip in another part's round hole: `part` turns there, on the tip, as on a pin.
pub fn tip_joint(parts: &[PartInst], at: DVec3, inward: DVec3, part: u32) -> Option<JointOverride> {
    let tip = at - inward * TIP_OUT;
    let bearing = hole_of(parts, tip, inward, false, Some(part))?;
    Some(JointOverride { a: bearing, b: part, kind: ForcedJoint::Turn(Some(Line3 { point: tip, dir: inward })) })
}

/// What the axles make: the parts both ends sit in turn 1:1, each about its hole (the shaft spins
/// one way along its length: in at the first end, out at the second); and where an end's round
/// tip passes into a round hole, the part the end sits in turns there.
pub fn couplings(axles: &[FlexAxle], parts: &[PartInst]) -> Couplings {
    let (mut ratios, mut joints) = (Vec::new(), Vec::new());
    for ax in axles {
        let text = format!("flexible axle {}", ax.name);
        let held: Vec<Option<u32>> = ax.ends.iter().map(|&(p, d)| hole_of(parts, p, d, true, None)).collect();
        for (&(p, d), &part) in ax.ends.iter().zip(&held) {
            if let Some(j) = part.and_then(|part| tip_joint(parts, p, d, part)) {
                joints.push((j, text.clone()));
            }
        }
        let [(pa, da), (pb, db)] = ax.ends;
        if let [Some(a), Some(b)] = held[..]
            && a != b
        {
            let r = RatioOverride { a, b, a_axis: Line3 { point: pa, dir: da }, b_axis: Line3 { point: pb, dir: -db }, ratio: 1.0 };
            ratios.push((r, text));
        }
    }
    (ratios, joints)
}

/// A flexible axle drawn turning (Simulate): its pieces spin about the axle's line as the part
/// one end sits in turns. The cross axle's ridges show it, so it can't stay as drawn.
#[derive(Debug, Clone)]
pub struct FlexSpin {
    /// The graph part that drives it: one its ends sit in.
    pub driver: u32,
    /// The driver's axis there: the way in along the axle.
    axis: DVec3,
    /// Each piece: its scene instance, a point on the axle's line through it and the line's way
    /// there (from the driven end on).
    pieces: Vec<(usize, DVec3, DVec3)>,
}

impl FlexSpin {
    /// The scene instances it draws with.
    pub fn instances(&self) -> impl Iterator<Item = usize> + '_ {
        self.pieces.iter().map(|&(i, _, _)| i)
    }

    /// How far the driver has turned about the axle (radians), given how its body moved from rest.
    pub fn angle(&self, moved: &DAffine3) -> f64 {
        let d = self.axis;
        let u = d.any_orthonormal_vector();
        let v = moved.matrix3 * u;
        let v = v - d * v.dot(d);
        d.dot(u.cross(v)).atan2(u.dot(v))
    }

    /// Where each piece goes (instance, world transform) turned by `angle`, from where it rests.
    pub fn posed(&self, angle: f64, rest: impl Fn(usize) -> DAffine3) -> Vec<(usize, DAffine3)> {
        self.pieces
            .iter()
            .map(|&(i, p, d)| {
                let turn = DAffine3::from_translation(p) * DAffine3::from_axis_angle(d, angle) * DAffine3::from_translation(-p);
                (i, turn * rest(i))
            })
            .collect()
    }
}

/// How the axles turn: each driven by a part an end sits in. A whole part (or a part-like file)
/// turns about the line through its ends; a submodel of pieces bends, so each piece turns about
/// the axle where it is, walked from the driven end.
pub fn spins(axles: &[FlexAxle], parts: &[PartInst], scene: &Scene) -> Vec<FlexSpin> {
    let mut out = Vec::new();
    for ax in axles {
        let held = ax.ends.iter().map(|&(p, d)| hole_of(parts, p, d, true, None));
        let Some((k, driver)) = held.enumerate().find_map(|(k, h)| Some((k, h?))) else { continue };
        let (start, axis) = ax.ends[k];
        let rest = |i: usize| scene.instances[i].xform;
        let pieces = if let [i] = ax.instances[..] { vec![(i, start, axis)] } else { walk(&ax.instances, start, axis, rest) };
        out.push(FlexSpin { driver, axis, pieces });
    }
    out
}

/// The pieces in order along the axle from `start` (each to the nearest one left), each with the
/// way on there: its own axis nearest the walk's way, pointed along it.
fn walk(instances: &[usize], start: DVec3, inward: DVec3, rest: impl Fn(usize) -> DAffine3) -> Vec<(usize, DVec3, DVec3)> {
    // Pieces at one place (a cross axle's last piece and the bend's first) go together.
    let mut spots: Vec<(DVec3, Vec<usize>)> = Vec::new();
    for &i in instances {
        let p = rest(i).translation;
        match spots.iter_mut().find(|(q, _)| q.distance(p) < 0.01) {
            Some((_, list)) => list.push(i),
            None => spots.push((p, vec![i])),
        }
    }
    let mut order = Vec::with_capacity(spots.len());
    let mut at = start - inward * TIP_OUT * 2.0;
    while !spots.is_empty() {
        let n = (0..spots.len()).min_by(|&a, &b| spots[a].0.distance(at).total_cmp(&spots[b].0.distance(at))).unwrap_or(0);
        let spot = spots.swap_remove(n);
        at = spot.0;
        order.push(spot);
    }
    let mut out = Vec::new();
    for (k, (p, list)) in order.iter().enumerate() {
        let prev = if k == 0 { *p - inward } else { order[k - 1].0 };
        let next = order.get(k + 1).map_or(*p + (*p - prev), |n| n.0);
        let way = (next - prev).normalize_or(inward);
        for &i in list {
            let m = rest(i).matrix3;
            let own = [m.x_axis, m.y_axis, m.z_axis]
                .map(|c| c.normalize_or_zero())
                .into_iter()
                .max_by(|a, b| a.dot(way).abs().total_cmp(&b.dot(way).abs()))
                .filter(|c| c.dot(way).abs() > 0.9)
                .map_or(way, |c| c * c.dot(way).signum());
            out.push((i, *p, own));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_ends_of_a_straight_flex_axle_are_its_cross_axles_middles_pointing_in() {
        let cat = FlexCatalogue::load(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")).unwrap();
        let fam = cat.get("technic_axle_flexible").and_then(|f| f.path.as_ref()).unwrap();
        // 32580's ends, as the library draws them: the tips' pieces 50 out each way, the cross
        // axles' first pieces 4 further in.
        let at = |x: f64| DAffine3::from_translation(DVec3::new(x, 0.0, 0.0));
        let list = [
            (at(-50.0), PartName::new("stud3a.dat")),
            (at(-46.0), PartName::new("s\\faxle1.dat")),
            (at(-30.0), PartName::new("axlehol8.dat")),
            (at(46.0), PartName::new("S/FAXLE1.DAT")),
            (at(50.0), PartName::new("stud3a.dat")),
        ];
        let [(a, da), (b, db)] = ends_of(fam, list.iter().map(|(x, n)| (*x, n))).unwrap();
        assert!(a.distance(DVec3::new(-40.0, 0.0, 0.0)) < 1e-9 && da.distance(DVec3::X) < 1e-9, "{a} {da}");
        assert!(b.distance(DVec3::new(40.0, 0.0, 0.0)) < 1e-9 && db.distance(-DVec3::X) < 1e-9, "{b} {db}");
        assert!(ends_of(fam, list[..3].iter().map(|(x, n)| (*x, n))).is_none(), "one end only");
    }

    #[test]
    fn a_bent_axles_pieces_turn_about_the_axle_where_each_is_with_the_part_driving_it() {
        // Along X, then round a corner onto Z, listed out of order; each piece's own Y along it.
        let along_x = glam::DMat3::from_cols(DVec3::Y, DVec3::X, DVec3::Z);
        let along_z = glam::DMat3::from_cols(DVec3::X, DVec3::Z, DVec3::Y);
        let at = |m: glam::DMat3, x: f64, z: f64| DAffine3::from_mat3_translation(m, DVec3::new(x, 0.0, z));
        let rests =
            [at(along_z, 40.0, 20.0), at(along_x, 0.0, 0.0), at(along_z, 40.0, 40.0), at(along_x, 20.0, 0.0), at(along_x, 40.0, 0.0)];
        let pieces = walk(&[0, 1, 2, 3, 4], DVec3::new(10.0, 0.0, 0.0), DVec3::X, |i| rests[i]);
        let order: Vec<usize> = pieces.iter().map(|p| p.0).collect();
        assert_eq!(order, [1, 3, 4, 0, 2]);
        assert!(pieces[1].2.distance(DVec3::X) < 1e-9 && pieces[3].2.distance(DVec3::Z) < 1e-9, "{pieces:?}");
        let spin = FlexSpin { driver: 0, axis: DVec3::X, pieces: pieces.clone() };
        let turned = DAffine3::from_axis_angle(DVec3::X, 0.5) * DAffine3::from_translation(DVec3::Y * 7.0);
        assert!((spin.angle(&turned) - 0.5).abs() < 1e-9);
        // Each turns in place, about its own stretch of the axle.
        for ((i, x), (_, _, way)) in spin.posed(0.5, |i| rests[i]).into_iter().zip(&pieces) {
            assert!(x.translation.distance(rests[i].translation) < 1e-9);
            let turn = x.matrix3 * rests[i].matrix3.inverse();
            assert!((turn * *way).distance(*way) < 1e-9 && (turn * DVec3::Y).angle_between(DVec3::Y) > 0.4);
        }
    }
}
