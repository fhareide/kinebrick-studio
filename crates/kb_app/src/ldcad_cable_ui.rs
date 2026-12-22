//! *Make LDCad cables editable* (plan `play-controls.md` §3, step 3e): an LDCad cable in the open
//! model (a member holding `0 !LDCAD CONTENT [type=path]`, placed in the main file) becomes one of
//! our cables when its caps say which: a plug at each end (PF, 9V) an extension wire, a device and
//! its plug (PF, Powered Up) the device's own wire, the device then a part of its own. Each end
//! sits on the socket (or device) it is on in the model, else stays free where the plug is. The
//! path's inner points become the cable's points; LDCad's fallback mesh goes, and ours is made.

use crate::view::ModelView;
use glam::{DAffine3, DVec3};
use kb_editor::curve::{CUT_HANDLE, Curve, CurveEnd, CurveHelper, CurveKind, Guide, Hole, Size};
use kb_editor::helpers;
use kb_editor::ldcad_path::{self, LdcadPath};
use kb_ldraw::{Library, Line, PartName};
use kb_partdata::schema::PlugSystem;
use kb_render::Renderer;
use std::sync::Arc;

/// A cable plug part (LDCad's cap) and its system.
fn plug_system(part: &str) -> Option<PlugSystem> {
    match part.trim_end_matches(".dat") {
        "58124c01" | "58124c02" => Some(PlugSystem::Pf),
        "6625c01" => Some(PlugSystem::NineV),
        "23816" | "23816c01" => Some(PlugSystem::Pf2),
        _ => None,
    }
}

/// The socket system a plug cap sits on: a PF plug with a 9V bottom (58124c02) on a 9V one.
fn plug_sits(part: &str) -> Option<PlugSystem> {
    match part.trim_end_matches(".dat") {
        "58124c02" => Some(PlugSystem::NineV),
        p => plug_system(p),
    }
}

/// Caps that go with a plug and are made with it (the 9V plug's bottom).
fn rides_along(part: &str) -> bool {
    matches!(part.trim_end_matches(".dat"), "2727ac01" | "2727a")
}

/// One end of an LDCad cable, read.
#[derive(Debug, Clone)]
enum End {
    /// A plug of `system`, where it is (model space), and the socket system it sits on.
    Plug(PlugSystem, DAffine3, PlugSystem),
    /// The device the wire leaves: its file, colour and pose (model space), and its wire's exit
    /// (its frame).
    Device { part: String, colour: u32, pose: DAffine3, exit: CurveEnd, system: PlugSystem },
}

impl End {
    fn system(&self) -> PlugSystem {
        match self {
            End::Plug(s, _, _) | End::Device { system: s, .. } => *s,
        }
    }

    /// Where the wire leaves it, the way it leaves and its flat's up (model space).
    fn exit(&self) -> (DVec3, DVec3, DVec3) {
        match self {
            End::Plug(s, p, _) => {
                let (at, way) = crate::curve_ui::wire_exit(*s);
                (p.transform_point3(at), (p.matrix3 * way).normalize_or_zero(), p.matrix3.y_axis.normalize_or_zero())
            }
            End::Device { pose, exit, .. } => (
                pose.transform_point3(exit.at),
                (pose.matrix3 * exit.axis).normalize_or_zero(),
                pose.matrix3 * exit.up.unwrap_or(DVec3::NEG_Y),
            ),
        }
    }
}

/// An LDCad cable placed in the main file that we can take over.
#[derive(Debug, Clone)]
pub struct Found {
    /// Its line in the main file.
    at: kb_editor::At,
    member: String,
    colour: u32,
    kind: CurveKind,
    ends: [End; 2],
    /// Its inner points (model space): where, and the way it runs.
    points: Vec<(DVec3, DVec3)>,
}

/// The path a member holds, if it is LDCad path content.
fn member_path(m: &ModelView, name: &str) -> Option<LdcadPath> {
    let doc = m.model.editor.doc();
    let f = doc.file_named(0, name)?;
    let n = doc.file_len(0, f)?;
    // The content line comes first: a member without it within its first lines is no path.
    let head: Vec<String> = (0..n.min(8)).filter_map(|l| doc.text((0, f, l))).collect();
    if !head.iter().any(|l| l.contains("!LDCAD CONTENT") && l.contains("type=path")) {
        return None;
    }
    let lines: Vec<String> = (0..n).filter_map(|l| doc.text((0, f, l))).take_while(|l| !l.contains("!LDCAD GENERATED")).collect();
    ldcad_path::parse(&lines)
}

/// The ends a path's caps make (model space, `x` the member's placement); None when a cap is not
/// a plug, a known rider or a device with its own wire.
fn read_ends(store: &kb_partdata::PartDataStore, path: &LdcadPath, x: DAffine3) -> Option<[End; 2]> {
    let mut ends: [Option<End>; 2] = [None, None];
    for cap in &path.caps {
        let k = if cap.start { 0 } else { 1 };
        let pose = x * cap.pose;
        let end = if let Some(s) = plug_system(&cap.part) {
            End::Plug(s, pose, plug_sits(&cap.part).unwrap_or(s))
        } else if rides_along(&cap.part) {
            continue;
        } else {
            let data = store.get(&PartName::new(&cap.part))?;
            let (system, exit) = data.features.iter().find_map(|f| match f {
                kb_partdata::schema::Feature::Electric(e) => e.cable.as_ref().map(|c| {
                    let v = |a: [f64; 3]| DVec3::from_array(a);
                    (
                        c.system,
                        CurveEnd {
                            on: None,
                            at: v(c.at),
                            axis: v(c.dir).normalize_or_zero(),
                            hole: Hole::Round,
                            w: 1.0,
                            up: Some(v(c.up)),
                        },
                    )
                }),
                _ => None,
            })?;
            End::Device { part: cap.part.clone(), colour: cap.colour, pose, exit, system }
        };
        if ends[k].replace(end).is_some() {
            return None;
        }
    }
    let [Some(a), Some(b)] = ends else { return None };
    Some([a, b])
}

/// The LDCad cables in the main file we can take over.
pub fn found(m: &ModelView, store: &kb_partdata::PartDataStore) -> Vec<Found> {
    let doc = m.model.editor.doc();
    let Some(main) = doc.docs().first().and_then(|d| d.files.first()) else { return Vec::new() };
    let mut out = Vec::new();
    for (l, e) in main.lines.iter().enumerate() {
        let Line::Ref { color, xform, file } = &e.line else { continue };
        let Some(path) = member_path(m, file.as_str()) else { continue };
        let Some(mut ends) = read_ends(store, &path, *xform) else { continue };
        let kind = match (&ends[0], &ends[1]) {
            (End::Plug(a, _, _), End::Plug(b, _, _)) if a == b && *a != PlugSystem::Pf2 => CurveKind::Cable(*a),
            (End::Device { system, .. }, End::Plug(s, _, _)) | (End::Plug(s, _, _), End::Device { system, .. })
                if s == system && *s != PlugSystem::NineV =>
            {
                CurveKind::Lead(*s)
            }
            _ => continue,
        };
        // A lead starts at its device, a PF extension wire at its 9V end.
        if matches!(ends[1], End::Device { .. })
            || matches!((&ends[0], &ends[1]), (End::Plug(_, _, a), End::Plug(_, _, b)) if a != b && *b == PlugSystem::NineV)
        {
            ends.swap(0, 1);
        }
        let exits = [ends[0].exit().0, ends[1].exit().0];
        let points = path
            .points
            .iter()
            .map(|p| (xform.transform_point3(p.at), (xform.matrix3 * p.dir).normalize_or_zero()))
            .filter(|(p, _)| exits.iter().all(|e| e.distance(*p) > 1.0))
            .collect();
        let colour = if color.0 == 16 { 0 } else { color.0 };
        out.push(Found { at: (0, 0, l as u32), member: file.to_string(), colour, kind, ends, points });
    }
    out
}

/// Whether the selection is (in) an LDCad cable with a plug at an end (whether it can be taken
/// over is known on trying: a device cap needs its part data).
pub fn can_convert(m: &ModelView) -> bool {
    let doc = m.model.editor.doc();
    let scene = &m.model.loaded.scene;
    m.selection.iter().any(|&i| {
        let (d, f, l) = scene.instances[i].origin;
        if d != 0 {
            return false;
        }
        // A part inside the member, or the member's own line.
        let name = if f != 0 {
            doc.docs()[0].files.get(f as usize).and_then(|x| x.name.as_ref()).map(|n| n.to_string())
        } else {
            match doc.docs()[0].files[0].lines.get(l as usize).map(|e| &e.line) {
                Some(Line::Ref { file, .. }) => Some(file.to_string()),
                _ => None,
            }
        };
        name.is_some_and(|n| member_path(m, &n).is_some_and(|p| p.caps.iter().any(|c| plug_system(&c.part).is_some())))
    })
}

/// Takes over every LDCad cable in the main file we can, as one undo step. Says how many, and
/// which ends sit on nothing.
pub fn convert(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
) -> Result<String, String> {
    let cables = found(m, store);
    if cables.is_empty() {
        return Err("no LDCad cable in the main file with plugs (or a device and its plug) at its ends".into());
    }
    let cat = m.model.flex.clone().ok_or("no path families")?;
    m.model.ensure_piece_meshes(lib);
    let meshes = m.model.piece_meshes.clone();
    // Each end: the socket (or device) it sits on, before any line moves.
    let doc = m.model.editor.doc();
    let id_of = |at: kb_editor::At| doc.line_id(at);
    let mut plan = Vec::new();
    for c in &cables {
        let on: Vec<Option<(kb_editor::LineId, CurveEnd)>> = c
            .ends
            .iter()
            .map(|e| match e {
                End::Device { .. } => None,
                End::Plug(_, _, sits) => {
                    let (at, axis, _) = e.exit();
                    let (part, end) = crate::curve_ui::socket_at(m, *sits, e.system(), false, at, axis)?;
                    Some((id_of(part)?, end))
                }
            })
            .collect();
        plan.push((id_of(c.at).ok_or("a cable's line")?, on));
    }
    let name = m.model.loaded.path.file_name().map_or_else(|| "model.ldr".to_string(), |f| f.to_string_lossy().into_owned());
    let (mut made, mut loose) = (0usize, 0usize);
    m.edit(r, lib, cache, store, "Make LDCad cables editable", |tx| {
        tx.make_mpd(0, &name)?;
        for (c, (line, on)) in cables.iter().zip(&plan) {
            let Some(fam) = cat.get(c.kind.family()).and_then(|f| f.path.clone()) else { continue };
            let mut ends: Vec<CurveEnd> = Vec::new();
            for (k, e) in c.ends.iter().enumerate() {
                let end = match (e, &on[k]) {
                    (End::Device { part, colour, pose, exit, .. }, _) => {
                        // The device comes out of the member: a part of its own, the wire on it.
                        let Some(at) = tx.doc().find(*line) else { continue };
                        let id = helpers::free_id(tx.doc(), 0, "p").to_string();
                        let placed = kb_ldraw::format_line(&Line::Ref {
                            color: kb_ldraw::ColorCode(*colour),
                            xform: *pose,
                            file: PartName::new(part),
                        });
                        tx.insert(at, [format!("0 !KINEBRICK ID {id}"), placed])?;
                        CurveEnd { on: Some(id.into()), ..exit.clone() }
                    }
                    (_, Some((part, end))) => {
                        let Some(at) = tx.doc().find(*part) else { continue };
                        let id = helpers::ensure_id(tx, at)?.0;
                        CurveEnd { on: Some(id), ..end.clone() }
                    }
                    (_, None) => {
                        loose += 1;
                        let (at, axis, up) = e.exit();
                        CurveEnd { on: None, at, axis, hole: Hole::Round, w: 1.0, up: Some(up) }
                    }
                };
                ends.push(end);
            }
            let Ok(ends) = <[CurveEnd; 2]>::try_from(ends) else { continue };
            let Some(at) = tx.doc().find(*line) else { continue };
            let id = helpers::free_id(tx.doc(), 0, "c").to_string();
            let guides =
                c.points.iter().map(|(p, d)| Guide::Point { on: None, at: *p, dir: Some(*d), w_in: 1.0, w_out: 1.0, up: None }).collect();
            let curve = Curve {
                family: c.kind.family().into(),
                part: "".into(),
                colour: c.colour,
                size: Size::Handle(CUT_HANDLE),
                file: format!("kb-{id}.dat").into(),
                ends,
                guides,
            };
            tx.remove(at, 1)?;
            helpers::insert(tx, (0, 0), at.2, &id, &CurveHelper { curve, family: fam, meshes: meshes.clone(), kept: None })?;
            made += 1;
        }
        let members: Vec<_> = cables.iter().map(|c| c.member.as_str().into()).collect();
        helpers::remove_unused_files(tx, 0, &members)
    })?;
    let loose = if loose > 0 { format!(" {loose} end(s) sit on no socket: they stay where the plug was.") } else { String::new() };
    Ok(format!("{made} LDCad cable(s) are now editable cables (E edits the points).{loose}"))
}
