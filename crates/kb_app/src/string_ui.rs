//! *Add string* (plan `mechanism-coverage.md` phase 6): the selected parts get a string from the
//! part it is tied to, over the selected pulleys, to the other end, written as a `STRING` helper.
//!
//! - **Ends:** a selected part without a pulley groove is a tied end: the string's end stud sits
//!   in its hole nearest the string. With one such part, the far end is wound on the last
//!   pulley, its drum. The pulleys go in the order that keeps the string shortest from the tied
//!   end.
//! - **Sides:** a pulley between two others is on the outside of the string's bend; a drum lets
//!   the string off its top.
//! - **Part:** the shortest end-stud string that reaches (wound on a drum, with a little to
//!   spare). It goes in at once as one undo entry; Ctrl+Z takes it off.

use crate::view::ModelView;
use glam::{DAffine3, DVec3};
use kb_editor::helpers;
use kb_editor::string::{PointKind, StringHelper, StringPoint};
use kb_ldraw::Library;
use kb_partdata::FeatureR;
use kb_render::Renderer;
use std::sync::Arc;

/// The string family in `data/flex.ron`.
const FAMILY: &str = "string_end_studs";
/// String kept on a drum beyond what the path uses, at least (LDU).
const SPARE: f64 = 20.0;

/// A selected part: its line, transform, and its groove (centre, axis, radius) if it has one.
struct Picked {
    at: kb_editor::At,
    xform: DAffine3,
    groove: Option<(DVec3, DVec3, f64)>,
    /// Its connectors' middles (part frame: a hole's centre), for a tied end.
    holes: Vec<DVec3>,
}

impl Picked {
    fn centre(&self) -> DVec3 {
        self.xform.transform_point3(self.groove.map_or(DVec3::ZERO, |g| g.0))
    }
}

fn lengths(m: &ModelView) -> Vec<(String, f64)> {
    let Some(cat) = m.model.flex.as_deref() else { return Vec::new() };
    let mut out: Vec<(String, f64)> = cat
        .families
        .iter()
        .find(|f| f.id == FAMILY)
        .and_then(|f| f.path.as_ref())
        .map(|p| p.parts.iter().map(|x| (x.part.clone(), x.length)).collect())
        .unwrap_or_default();
    out.sort_by(|a, b| a.1.total_cmp(&b.1));
    out
}

/// The selected top-level parts.
fn picked(m: &ModelView) -> Vec<Picked> {
    let Some(c) = &m.model.conn else { return Vec::new() };
    let scene = &m.model.loaded.scene;
    m.selection
        .iter()
        .filter_map(|&i| {
            let inst = &scene.instances[i];
            if inst.parent.is_some() || inst.assembly.is_some() || (inst.origin.0, inst.origin.1) != (0, 0) {
                return None;
            }
            let p = c.part_of.get(i).copied().flatten()?;
            let data = &c.parts[p as usize].data;
            let groove = data.features.iter().find_map(|f| match f {
                FeatureR::Pulley { groove_radius, center, axis, .. } => Some((*center, *axis, *groove_radius)),
                _ => None,
            });
            Some(Picked {
                at: inst.origin,
                xform: inst.xform,
                groove,
                holes: data.conns.iter().map(|c| c.origin + c.axis * (c.length() * 0.5)).collect(),
            })
        })
        .collect()
}

/// True when two or more parts are selected, one of them with a pulley groove (the action shows).
pub fn can_add(m: &ModelView) -> bool {
    if !m.build || m.band.is_some() || m.chain.is_some() || lengths(m).is_empty() {
        return false;
    }
    // Pulleys and the one or two parts it is tied to, nothing else.
    let p = picked(m);
    let tied = p.iter().filter(|x| x.groove.is_none()).count();
    p.len() >= 2 && p.len() == m.selection.len() && tied <= 2 && p.iter().any(|x| x.groove.is_some())
}

/// The string's plan from the selection: its points in order (with ids still to be given) and
/// each one's transform.
fn plan(picked: Vec<Picked>) -> Result<Vec<(Picked, StringPoint)>, String> {
    let (mut ends, mut pulleys): (Vec<Picked>, Vec<Picked>) = picked.into_iter().partition(|p| p.groove.is_none());
    if ends.is_empty() {
        return Err("select the part the string is tied to (one without a pulley groove)".into());
    }
    if ends.len() > 2 {
        return Err("a string has two ends: select at most two parts without a pulley groove".into());
    }
    let far = (ends.len() == 2).then(|| ends.remove(1));
    let start = ends.remove(0);
    // Pulleys nearest first from the tied end.
    let mut order = vec![start];
    while !pulleys.is_empty() {
        let last = order.last().map(Picked::centre).unwrap_or_default();
        let k = (0..pulleys.len())
            .min_by(|&a, &b| pulleys[a].centre().distance(last).total_cmp(&pulleys[b].centre().distance(last)))
            .unwrap_or(0);
        order.push(pulleys.remove(k));
    }
    let drum = far.is_none();
    if let Some(f) = far {
        order.push(f);
    }
    if order.len() < 2 {
        return Err("select a pulley or drum for the string".into());
    }
    let centres: Vec<DVec3> = order.iter().map(Picked::centre).collect();
    let normal = order.iter().find_map(|p| p.groove.map(|g| (p.xform.matrix3 * g.1).normalize_or_zero())).unwrap_or(DVec3::Z);
    let n = order.len();
    let mut out = Vec::new();
    for (i, p) in order.into_iter().enumerate() {
        let point = match p.groove {
            None => {
                // Tied in its hole nearest the next (or last) point.
                let to = centres[if i == 0 { 1 } else { i - 1 }];
                let at = p
                    .holes
                    .iter()
                    .copied()
                    .min_by(|a, b| p.xform.transform_point3(*a).distance(to).total_cmp(&p.xform.transform_point3(*b).distance(to)));
                StringPoint { id: "s".into(), kind: PointKind::End, at: at.unwrap_or(DVec3::ZERO), axis: DVec3::Z, r: 0.0, left: true }
            }
            Some((centre, axis, r)) => {
                let own = (p.xform.matrix3 * axis).normalize_or_zero();
                let left_world = if i == 0 || i + 1 == n {
                    // A drum: the string leaves its top (LDraw's −Y is up).
                    let d = if i == 0 { centres[1] - centres[0] } else { centres[i] - centres[i - 1] };
                    normal.cross(d.normalize_or_zero()).y > 0.0
                } else {
                    // Outside the bend: the centre on the far side of the chord.
                    let side = normal.dot((centres[i + 1] - centres[i - 1]).cross(centres[i] - centres[i - 1]));
                    side <= 0.0
                };
                let kind = if i + 1 == n && drum { PointKind::Drum } else { PointKind::Pulley };
                StringPoint { id: "s".into(), kind, at: centre, axis, r, left: left_world == (own.dot(normal) >= 0.0) }
            }
        };
        out.push((p, point));
    }
    Ok(out)
}

fn next_key() -> u64 {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1 << 42);
    NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

/// Puts a string through the selected parts.
pub fn add(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
) -> Result<String, String> {
    let sizes = lengths(m);
    let (Some(first), Some(longest)) = (sizes.first().cloned(), sizes.last().cloned()) else {
        return Err("no strings in the part data".into());
    };
    let plan = plan(picked(m))?;
    let poses: Vec<DAffine3> = plan.iter().map(|(p, _)| p.xform).collect();
    let trial = StringHelper {
        part: first.0.as_str().into(),
        colour: 0,
        length: first.1,
        file: "x".into(),
        points: plan.iter().map(|(_, s)| s.clone()).collect(),
    };
    let layout = trial.layout(&poses)?;
    let need = layout.length + if trial.wound() { SPARE } else { 0.0 };
    let (part, length) = sizes.iter().find(|s| s.1 >= need).cloned().unwrap_or(longest);
    let note = if length < need {
        format!("Even the longest string ({length:.0} LDU) is {:.0} LDU short: it is stretched", need - length)
    } else {
        format!("String {part}: {length:.0} LDU")
    };
    let name = m.model.loaded.path.file_name().map_or_else(|| "model.ldr".to_string(), |f| f.to_string_lossy().into_owned());
    // ID lines go in from the bottom up, so the parts above keep their lines.
    let mut by_line: Vec<usize> = (0..plan.len()).collect();
    by_line.sort_by_key(|&i| std::cmp::Reverse(plan[i].0.at));
    m.edit_merged(r, lib, cache, store, "Add string", next_key(), |tx| {
        let mut points: Vec<StringPoint> = plan.iter().map(|(_, s)| s.clone()).collect();
        for &i in &by_line {
            let (pid, _) = helpers::ensure_id(tx, plan[i].0.at)?;
            points[i].id = pid;
        }
        tx.make_mpd(0, &name)?;
        let id = helpers::free_id(tx.doc(), 0, "s").to_string();
        let s = StringHelper { part: part.as_str().into(), colour: 0, length, file: format!("kb-{id}.dat").into(), points };
        let end = tx.doc().end_of(0, 0).unwrap_or(0);
        helpers::insert(tx, (0, 0), end, &id, &s).map(|_| ())
    })?;
    Ok(note)
}
