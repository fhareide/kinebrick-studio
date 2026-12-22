//! *Convert flexible axles*: a flexible axle bent the way LDCad makes one (a submodel of the
//! axle's pieces, [`kb_sim::flex_axles`]) becomes one of ours, a `CURVE` helper on the same two
//! parts, through the same shape. It is then drawn as one smooth sweep (the pieces leave gaps on
//! the outside of a bend), turns in Simulate and can be edited like any other.
//!
//! Each end sits in the part whose cross hole it is in, else stays free where it is. The axle's
//! part is the one of its length; its shape is kept by guide points ([`Curve::through_shape`]).
//! It goes into the innermost file placing both its parts; the submodel's placement goes, and
//! the submodel too once nothing else places it. All of it is one undo step, as with
//! [`crate::pneumatic_convert`] and [`crate::shock_convert`], which run with it when a model
//! opens (unless the setting is off); then the Mechanics pane's Checks tab offers it.

use crate::pneumatic_convert as pc;
use crate::view::ModelView;
use glam::{DAffine3, DVec3};
use kb_editor::curve::{Curve, CurveEnd, CurveHelper, Hole, Size};
use kb_editor::helpers;
use kb_editor::{At, LineId};
use kb_ldraw::Library;
use kb_partdata::PartDataStore;
use kb_partdata::flex::PathFamily;
use kb_render::Renderer;
use std::collections::BTreeSet;
use std::sync::Arc;

/// Each axle's placement line, and its ends' parts' lines (`None`: a free end).
type Lines = Vec<(LineId, [Option<LineId>; 2])>;

/// A converted shape keeps within this of the pieces (LDU).
const SHAPE_TOL: f64 = 1.5;
/// The pieces' length is a part's within this (LDU).
const LENGTH_SLOP: f64 = 4.0;

/// An LDCad flexible axle and the helper it becomes.
#[derive(Debug, Clone)]
struct Found {
    /// The placement line of its submodel, and the submodel's name.
    line: At,
    member: String,
    /// Each end's part instance (`None`: a free end).
    held: [Option<usize>; 2],
    /// The innermost file placing both its parts, and that copy's pose in the model.
    file: (u32, u32),
    /// The helper, its ends' `on` to be filled with the parts' ids.
    curve: Curve,
    family: PathFamily,
}

/// The family that transmits (flexible axles), with its id.
fn axle_family(m: &ModelView) -> Option<(String, PathFamily)> {
    let cat = m.model.flex.as_deref()?;
    cat.families.iter().find_map(|f| Some((f.id.to_string(), f.path.as_ref().filter(|p| p.transmits)?.clone())))
}

/// The LDCad flexible axles in the open model that can become ours, and those that can't, with
/// why.
fn find(m: &ModelView, lib: &Library) -> (Vec<Found>, Vec<String>) {
    let (mut out, mut left) = (Vec::new(), Vec::new());
    let Some(conn) = &m.model.conn else { return (out, left) };
    let Some((family_id, fam)) = axle_family(m) else { return (out, left) };
    let scene = &m.model.loaded.scene;
    let doc = m.model.editor.doc();
    let curve_files = kb_sim::overrides::curve_files(scene);
    let mut seen = BTreeSet::new();
    for ax in kb_sim::flex_axles::find(lib, scene, m.model.flex.as_deref(), &curve_files) {
        let Some(pi) = ax.placement else { continue };
        let pl = &scene.placements[pi as usize];
        // A submodel used more than once: its first copy.
        if !seen.insert(pl.origin) {
            continue;
        }
        let held: [Option<usize>; 2] = ax.held(&conn.parts).map(|p| p.map(|p| conn.inst_of[p as usize] as usize));
        // The innermost file placing both its parts (and where the axle is, for a free end).
        let chain = |inst: Option<usize>| pc::chain_of(scene, inst.map_or(pl.parent, |i| scene.instances[i].parent));
        let (file, copy) = pc::file_of(scene, &pc::common(&chain(held[0]), &chain(held[1])));
        let to_file = copy.inverse();
        // Its length tip to tip: along its pieces, and the tips' own way past them.
        let pts = ax.points(scene);
        let tip = fam.start.first().map_or(0.0, |p| p.s) + fam.end.last().map_or(0.0, |p| p.s);
        let length = pts.windows(2).map(|w| w[0].distance(w[1])).sum::<f64>() + tip;
        let Some(part) = fam.parts.iter().min_by(|a, b| (a.length - length).abs().total_cmp(&(b.length - length).abs())) else {
            continue;
        };
        if (part.length - length).abs() > LENGTH_SLOP {
            left.push(format!("{}: {length:.0} LDU long, no flexible axle is", ax.name));
            continue;
        }
        let ends = [0, 1].map(|k| {
            let (at, dir) = ax.ends[k];
            match held[k] {
                Some(i) => {
                    let x = scene.instances[i].xform.inverse();
                    CurveEnd {
                        on: Some("?".into()),
                        at: x.transform_point3(at),
                        axis: (x.matrix3 * dir).normalize(),
                        hole: Hole::Axle,
                        w: 1.0,
                        up: None,
                    }
                }
                None => CurveEnd {
                    on: None,
                    at: to_file.transform_point3(at),
                    axis: (to_file.matrix3 * dir).normalize(),
                    hole: Hole::Axle,
                    w: 1.0,
                    up: None,
                },
            }
        });
        let colour = match pc::line_ref(doc, pl.origin) {
            Some((c, _, _)) if c.0 != 16 => c.0,
            _ => 0,
        };
        let plain = Curve {
            family: family_id.as_str().into(),
            part: part.part.as_str().into(),
            colour,
            size: Size::Length(part.length),
            file: "x".into(),
            ends,
            guides: Vec::new(),
        };
        // Its shape, through guide points, in the file's frame.
        let anchors: Vec<DAffine3> = held.iter().flatten().map(|&i| to_file * scene.instances[i].xform).collect();
        let local: Vec<DVec3> = pts.iter().map(|&p| to_file.transform_point3(p)).collect();
        let curve = match plain.through_shape(&fam, &anchors, &local, SHAPE_TOL) {
            Ok(c) => c,
            Err(_) if plain.layout(&fam, &anchors).is_ok() => plain,
            Err(e) => {
                left.push(format!("{}: {e}", ax.name));
                continue;
            }
        };
        out.push(Found { line: pl.origin, member: ax.name.clone(), held, file, curve, family: fam.clone() });
    }
    (out, left)
}

/// How many the open model has to convert.
pub fn count(m: &ModelView, lib: &Library) -> usize {
    find(m, lib).0.len()
}

/// Converts the open model's LDCad flexible axles, as one undo step. `None`: there were none.
/// Otherwise the note saying what changed.
pub fn convert(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<PartDataStore>,
) -> Option<Result<String, String>> {
    let (found, left) = find(m, lib);
    if found.is_empty() {
        return None;
    }
    m.model.ensure_piece_meshes(lib);
    let meshes = m.model.piece_meshes.clone();
    let scene = m.model.loaded.scene.clone();
    let doc = m.model.editor.doc();
    let lid = |at: At| doc.line_id(at).ok_or_else(|| format!("line {at:?} is gone"));
    let lines: Result<Lines, String> = found
        .iter()
        .map(|f| {
            let end = |k: usize| f.held[k].map(|i| lid(scene.instances[i].origin)).transpose();
            Ok((lid(f.line)?, [end(0)?, end(1)?]))
        })
        .collect();
    let lines = match lines {
        Ok(l) => l,
        Err(e) => return Some(Err(e)),
    };
    let mut made = 0;
    let res = m.edit(r, lib, cache, store, "Convert flexible axles", |tx| {
        let before = pc::override_targets(tx.doc());
        let find =
            |tx: &kb_editor::Tx, l: LineId| tx.doc().find(l).ok_or_else(|| kb_editor::EditError::Helper("a line went missing".into()));
        for (f, (line, ends)) in found.iter().zip(&lines) {
            let mut curve = f.curve.clone();
            for (e, l) in curve.ends.iter_mut().zip(ends) {
                if let Some(l) = l {
                    e.on = Some(pc::id_for(tx, find(tx, *l)?)?.into());
                }
            }
            pc::remove_part(tx, find(tx, *line)?)?;
            let id = helpers::free_id(tx.doc(), 0, "c").to_string();
            curve.file = format!("kb-{id}.dat").into();
            let end = tx.doc().end_of(f.file.0, f.file.1).unwrap_or(0);
            helpers::insert(tx, f.file, end, &id, &CurveHelper { curve, family: f.family.clone(), meshes: meshes.clone(), kept: None })?;
            made += 1;
        }
        let members: Vec<_> = found.iter().map(|f| f.member.as_str().into()).collect();
        helpers::remove_unused_files(tx, 0, &members)?;
        pc::drop_overrides(tx, &before, &BTreeSet::new()).map(|_| ())
    });
    m.flex_axle_sets = 0;
    let left = if left.is_empty() { String::new() } else { format!(" Left as they are: {}.", left.join("; ")) };
    Some(res.map(|_| {
        let s = if made == 1 { "" } else { "s" };
        let it = if made == 1 { "it" } else { "them" };
        format!("Converted {made} flexible axle{s} made in LDCad: drawn smooth, and editable like one added here. Edit › Undo puts {it} back.{left}")
    }))
}

/// The Checks tab's offer, with its button; true when it was clicked.
pub fn checks_note(ui: &mut egui::Ui, m: &ModelView) -> bool {
    let n = m.flex_axle_sets;
    if n == 0 {
        return false;
    }
    crate::kit::gap(ui);
    let (s, is) = if n == 1 { ("", "is") } else { ("s", "are") };
    let text = format!(
        "{n} flexible axle{s} {is} drawn as LDCad's pieces, which leave gaps where it bends. Convert flexible axles makes each one ours on the same parts and in the same shape: drawn smooth, and editable (one Undo puts them back)."
    );
    crate::kit::note(ui, crate::kit::Tone::Plain, &text, None);
    ui.add_space(crate::theme::space::S);
    ui.add(crate::kit::Btn::primary("Convert flexible axles")).on_hover_text("Makes each LDCad flexible axle one of ours").clicked()
}
