//! Parts riding a flexible axle: a gear (anything with a cross hole) slid onto a `CURVE` flexible
//! axle's bent middle sits on its path, turned to it. It follows when the axle is laid out again
//! (an end moved, its length or points changed), staying as far along it and turned the same way
//! to it; in Simulate it turns with the axle ([`crate::overrides::curve_rider_couplings`]).
//!
//! A rider is a part with a cross hole on the axle's path, along it, between its round tips, that
//! is not one its ends or points sit in. Nothing is written for it: as with
//! [`crate::chain_riders`], it is found from the model as it is before each edit, and after the
//! edit it is put back on the axle where it was along it, unless the edit moved it itself.

use crate::model::Model;
use glam::{DAffine3, DVec3};
use kb_editor::curve::{Curve, CurveHelper, CurvePath};
use kb_editor::helpers::IdStr as SmolStr;
use kb_editor::snap::PortKind;
use kb_editor::{At, LineId, helpers};
use kb_partdata::flex::{FlexCatalogue, PathFamily};
use kb_partdata::{ResolvedPart, SecKind};
use std::collections::{BTreeSet, HashSet};

/// A hole's middle this near the path is on it (LDU).
pub const ON_PATH: f64 = 1.5;
/// A hole this near along the path (the cosine between them) is along it.
const ALONG_COS: f64 = 0.97;

/// The frame a rider is posed from, `s` along `path`: +X along the path, turning smoothly.
pub fn rider_frame(path: &CurvePath, s: f64) -> DAffine3 {
    path.smooth_frame(s.clamp(0.0, path.length))
}

/// How far along `path` its point nearest `p` is (between its samples).
pub fn nearest_s(path: &CurvePath, p: DVec3) -> f64 {
    let (pts, dist) = (path.points(), path.distances());
    let mut best = (f64::MAX, 0.0);
    for k in 0..pts.len().saturating_sub(1) {
        let (a, b) = (pts[k], pts[k + 1]);
        let d = b - a;
        let t = if d.length_squared() > 1e-12 { ((p - a).dot(d) / d.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
        let e = (a + d * t).distance_squared(p);
        if e < best.0 {
            best = (e, dist[k] + (dist[k + 1] - dist[k]) * t);
        }
    }
    best.1
}

/// How long each round tip of a flexible axle is: a rider sits between them.
pub fn tip_length(fam: &PathFamily) -> f64 {
    fam.start.first().map_or(0.0, |p| p.s)
}

/// How far along `path` a part (`data` at `xform`) rides it: one of its cross holes has its
/// middle on the path, along it, between the round tips.
pub fn seat_on(path: &CurvePath, fam: &PathFamily, data: &ResolvedPart, bounds: Option<(DVec3, DVec3)>, xform: &DAffine3) -> Option<f64> {
    let tip = tip_length(fam);
    kb_editor::snap::ports(data, bounds).iter().find_map(|p| {
        let PortKind::Female { sections, .. } = &p.kind else { return None };
        if !sections.iter().any(|s| s.kind == SecKind::Axle) {
            return None;
        }
        let m = xform.transform_point3(p.middle());
        let a = (xform.matrix3 * p.axis).normalize_or_zero();
        let s = nearest_s(path, m);
        if s < tip || s > path.length - tip {
            return None;
        }
        let f = rider_frame(path, s);
        (f.translation.distance(m) <= ON_PATH && a.dot(f.matrix3.x_axis).abs() >= ALONG_COS).then_some(s)
    })
}

/// A flexible axle helper's path as it is laid out now (in its file's frame), with its family.
pub fn axle_path(doc: &kb_editor::EditDoc, cat: &FlexCatalogue, b: &helpers::Block) -> Option<(Curve, PathFamily, CurvePath)> {
    let curve = Curve::parse(&b.intent(doc))?;
    let h = CurveHelper::new(curve, cat)?;
    if !h.family.transmits {
        return None;
    }
    let (d, f) = b.file;
    let poses = helpers::anchor_poses(doc, d, f, &h).ok()?;
    let path = h.curve.layout(&h.family, &poses).ok()?;
    Some((h.curve, h.family, path))
}

/// The riders of one flexible axle helper (in the main model's main file).
#[derive(Debug, Clone)]
pub struct AxleRiders {
    /// The helper's id (`c1`).
    pub id: SmolStr,
    pub family: PathFamily,
    /// Each riding line, how far along the axle it is, and its pose from the frame there.
    pub riders: Vec<(LineId, f64, DAffine3)>,
}

/// The box round points, grown by `pad`.
fn bounds_of(pts: impl IntoIterator<Item = DVec3>, pad: f64) -> (DVec3, DVec3) {
    let (mut lo, mut hi) = (DVec3::splat(f64::MAX), DVec3::splat(f64::MIN));
    for p in pts {
        lo = lo.min(p);
        hi = hi.max(p);
    }
    (lo - pad, hi + pad)
}

impl Model {
    /// What rides each intact flexible axle in the main file, from the parts as they are (empty
    /// while connectivity is out of date or not built).
    pub fn axle_riders(&self) -> Vec<AxleRiders> {
        let (Some(c), Some(cat)) = (&self.conn, self.flex.as_deref()) else { return Vec::new() };
        let scene = &self.loaded.scene;
        if self.conn_busy() || c.part_of.len() != scene.instances.len() {
            return Vec::new();
        }
        let doc = self.editor.doc();
        let blocks = helpers::blocks(doc, 0, 0);
        let axles: Vec<_> = blocks
            .iter()
            .filter(|b| b.word.eq_ignore_ascii_case(kb_editor::curve::WORD) && b.intact(doc))
            .filter_map(|b| Some((b.id.clone()?, axle_path(doc, cat, b)?)))
            .collect();
        if axles.is_empty() {
            return Vec::new();
        }
        let generated: HashSet<At> = blocks.iter().flat_map(|b| b.part_lines(doc)).collect();
        let mut out = Vec::new();
        for (id, (curve, family, path)) in axles {
            let held: HashSet<At> = curve.anchors().iter().filter_map(|a| helpers::find_id(doc, 0, 0, a)).collect();
            let (lo, hi) = bounds_of(path.points().iter().copied(), ON_PATH + 1.0);
            let mut riders = Vec::new();
            for (k, inst) in scene.instances.iter().enumerate() {
                if inst.parent.is_some() || inst.assembly.is_some() || (inst.origin.0, inst.origin.1) != (0, 0) {
                    continue;
                }
                if generated.contains(&inst.origin) || held.contains(&inst.origin) {
                    continue;
                }
                let Some(part) = c.part_of.get(k).copied().flatten().and_then(|p| c.parts.get(p as usize)) else { continue };
                // Only parts near the axle are looked at closely.
                if let Some((a, b)) = part.bounds {
                    let corners = (0..8).map(|i| {
                        let v = DVec3::new(
                            if i & 1 == 0 { a.x } else { b.x },
                            if i & 2 == 0 { a.y } else { b.y },
                            if i & 4 == 0 { a.z } else { b.z },
                        );
                        inst.xform.transform_point3(v)
                    });
                    let (plo, phi) = bounds_of(corners, 0.0);
                    if plo.cmpgt(hi).any() || phi.cmplt(lo).any() {
                        continue;
                    }
                }
                let Some(s) = seat_on(&path, &family, &part.data, part.bounds, &inst.xform) else { continue };
                let Some(line) = doc.line_id(inst.origin) else { continue };
                riders.push((line, s, rider_frame(&path, s).inverse() * inst.xform));
            }
            if !riders.is_empty() {
                out.push(AxleRiders { id, family, riders });
            }
        }
        out
    }
}

/// Puts each rider back on its axle as the axle lies after an edit: as far along it, turned the
/// same way to it. Lines in `skip` (moved by the edit itself) stay. Returns how many moved.
pub fn carry(tx: &mut kb_editor::Tx, axles: &[AxleRiders], skip: &BTreeSet<LineId>) -> Result<usize, kb_editor::EditError> {
    let mut moved = 0;
    for a in axles {
        let doc = tx.doc();
        let Some(b) = helpers::find_block(doc, 0, &a.id).filter(|b| b.file == (0, 0)) else { continue };
        let Some(curve) = Curve::parse(&b.intent(doc)) else { continue };
        let h = CurveHelper { curve, family: a.family.clone(), meshes: None, kept: None };
        let Ok(poses) = helpers::anchor_poses(doc, 0, 0, &h) else { continue };
        let Ok(path) = h.curve.layout(&a.family, &poses) else { continue };
        for (line, s, rel) in &a.riders {
            if skip.contains(line) {
                continue;
            }
            let Some(at) = tx.doc().find(*line) else { continue };
            let new = rider_frame(&path, *s) * *rel;
            let x = kb_editor::lines::transform(tx.doc(), at)?;
            if x.abs_diff_eq(new, 1e-6) {
                continue;
            }
            let cmd = kb_editor::lines::set_transform(tx.doc(), at, new)?;
            tx.apply(cmd)?;
            moved += 1;
        }
    }
    Ok(moved)
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DMat3;
    use kb_editor::curve::{CurveEnd, Hole, Size};
    use kb_partdata::{Conn, ConnKind};
    use kb_partdata::{Gender, Section};
    use std::sync::Arc;

    /// An 11-stud flexible axle bent round a corner, its ends free.
    fn bent() -> (PathFamily, CurvePath) {
        let cat = FlexCatalogue::load(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")).unwrap();
        let fam = cat.get("technic_axle_flexible").unwrap().path.clone().unwrap();
        let end = |at: DVec3, axis: DVec3| CurveEnd { on: None, at, axis, hole: Hole::Axle, w: 1.0, up: None };
        let c = Curve {
            family: "technic_axle_flexible".into(),
            part: "32199".into(),
            colour: 0,
            size: Size::Length(220.0),
            file: "kb-c1.dat".into(),
            ends: [end(DVec3::ZERO, DVec3::X), end(DVec3::new(100.0, 0.0, 100.0), -DVec3::Z)],
            guides: Vec::new(),
        };
        let path = c.layout(&fam, &[]).unwrap();
        (fam, path)
    }

    /// A gear: one cross hole 8 deep along its Y, its middle at its origin.
    fn gear() -> Arc<ResolvedPart> {
        let hole = Conn {
            id: "hole".into(),
            spins: false,
            group: None,
            origin: DVec3::new(0.0, -4.0, 0.0),
            axis: DVec3::Y,
            kind: ConnKind::Cyl {
                gender: Gender::Female,
                sections: vec![Section { kind: SecKind::Axle, radius: 4.0, length: 8.0 }],
                caps: (false, false),
                friction: false,
            },
        };
        Arc::new(ResolvedPart { conns: vec![hole], features: vec![], dropped: 0, takes_studs: None, link: None, under: Default::default() })
    }

    /// The gear at `s` along the path, its hole along it.
    fn at(path: &CurvePath, s: f64) -> DAffine3 {
        rider_frame(path, s) * DAffine3::from_mat3(DMat3::from_cols(DVec3::Y, -DVec3::X, DVec3::Z))
    }

    #[test]
    fn a_gear_on_a_bent_axles_middle_rides_it_and_one_off_it_or_on_a_round_tip_does_not() {
        let (fam, path) = bent();
        let g = gear();
        for s in [45.0, 110.0, 170.0] {
            let got = seat_on(&path, &fam, &g, None, &at(&path, s)).unwrap();
            assert!((got - s).abs() < 0.5, "{s}: {got}");
        }
        // On a round tip: not a rider (the tip turns in its hole).
        assert_eq!(seat_on(&path, &fam, &g, None, &at(&path, 8.0)), None);
        // Beside the axle, or across it: not on it.
        assert_eq!(seat_on(&path, &fam, &g, None, &(DAffine3::from_translation(DVec3::new(0.0, 6.0, 0.0)) * at(&path, 110.0))), None);
        let across = at(&path, 110.0) * DAffine3::from_rotation_z(std::f64::consts::FRAC_PI_2);
        assert_eq!(seat_on(&path, &fam, &g, None, &across), None);
    }

    #[test]
    fn a_rider_put_back_on_a_reshaped_axle_keeps_how_far_along_and_how_turned() {
        let (fam, path) = bent();
        let s = 110.0;
        let twist = DAffine3::from_rotation_y(0.3);
        let pose = at(&path, s) * twist;
        let rel = rider_frame(&path, s).inverse() * pose;
        // The other end moved: the path changes, the gear stays on it, along it.
        let end = |at: DVec3, axis: DVec3| CurveEnd { on: None, at, axis, hole: Hole::Axle, w: 1.0, up: None };
        let c = Curve {
            family: "technic_axle_flexible".into(),
            part: "32199".into(),
            colour: 0,
            size: Size::Length(220.0),
            file: "kb-c1.dat".into(),
            ends: [end(DVec3::ZERO, DVec3::X), end(DVec3::new(120.0, 0.0, 80.0), -DVec3::Z)],
            guides: Vec::new(),
        };
        let moved = c.layout(&fam, &[]).unwrap();
        let new = rider_frame(&moved, s) * rel;
        assert!((seat_on(&moved, &fam, &gear(), None, &new).unwrap() - s).abs() < 0.5);
        assert!(new.translation.distance(moved.point(s)) < 1e-6);
    }
}
