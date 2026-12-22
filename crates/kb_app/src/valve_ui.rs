//! *Split valve* (plan `mechanism-coverage.md` phase 7): a pneumatic valve drawn in one position
//! (a shortcut part such as 19474-f1, its lever fixed) becomes its box and its lever as two
//! parts, where the shortcut draws them. In Simulate the lever then turns on its pivot and works
//! the valve (a timeline track or a drag turns it); the shortcut stays held as drawn.

use crate::view::ModelView;
use glam::DAffine3;
use kb_ldraw::{ColorCode, Library, Line, PartName};
use kb_partdata::FeatureR;
use kb_render::Renderer;
use std::sync::Arc;

/// The selected valve shortcut: its line and the parts it splits into (colour, where, file).
struct Split {
    at: kb_editor::At,
    parts: Vec<(ColorCode, DAffine3, PartName)>,
}

/// A file's type-1 references, through files that hold just one (`4694c01` → `4694c01-f1`).
pub(crate) fn pieces(lib: &Library, name: &PartName, colour: ColorCode, xform: DAffine3) -> Vec<(ColorCode, DAffine3, PartName)> {
    let mut at = (colour, xform, name.clone());
    for _ in 0..4 {
        let Ok(doc) = lib.load(&at.2) else { return Vec::new() };
        let refs: Vec<_> = doc
            .files
            .first()
            .map(|f| {
                f.lines
                    .iter()
                    .filter_map(|e| match &e.line {
                        Line::Ref { color, xform, file } => {
                            let c = if color.0 == 16 { at.0 } else { *color };
                            Some((c, at.1 * *xform, file.clone()))
                        }
                        _ => None,
                    })
                    .collect()
            })
            .unwrap_or_default();
        match refs.len() {
            1 => at = refs.into_iter().next().unwrap_or(at),
            _ => return refs,
        }
    }
    Vec::new()
}

/// The one selected valve held in a position: its scene instance.
fn held(m: &ModelView) -> Option<usize> {
    let &[i] = &m.selection.iter().copied().collect::<Vec<_>>()[..] else { return None };
    is_held(m, i).then_some(i)
}

/// Whether scene instance `i` is a valve held in a position (a shortcut part in the main file).
pub fn is_held(m: &ModelView, i: usize) -> bool {
    held_at(m, i).is_some()
}

fn held_at(m: &ModelView, i: usize) -> Option<usize> {
    let c = m.model.conn.as_ref()?;
    let inst = &m.model.loaded.scene.instances[i];
    if inst.parent.is_some() || inst.assembly.is_some() || (inst.origin.0, inst.origin.1) != (0, 0) {
        return None;
    }
    let kb_mesh::MeshKey::Library(_) = &inst.mesh else { return None };
    let part = c.part_of.get(i).copied().flatten()?;
    c.parts[part as usize]
        .data
        .features
        .iter()
        .any(|f| matches!(f, FeatureR::Air { kind: kb_partdata::AirKind::Valve, state: Some(_), .. }))
        .then_some(i)
}

/// What the selected valve splits into.
fn selected(m: &ModelView, lib: &Library) -> Option<Split> {
    let inst = &m.model.loaded.scene.instances[held(m)?];
    let kb_mesh::MeshKey::Library(name) = &inst.mesh else { return None };
    let parts = pieces(lib, name, inst.color, inst.xform);
    (parts.len() >= 2).then_some(Split { at: inst.origin, parts })
}

/// Whether the selection is a valve held in a position (a shortcut part).
pub fn can_split(m: &ModelView) -> bool {
    held(m).is_some()
}

/// Splits the selected valve shortcut into its parts, as one undo entry; the box keeps the
/// valve's id, the lever gets its own (for a timeline track).
pub fn split(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
) -> Result<String, String> {
    let s = selected(m, lib).ok_or("select one valve drawn in a position (a shortcut part)")?;
    let mut lever = String::new();
    m.edit(r, lib, cache, store, "Split valve", |tx| {
        let id = kb_editor::helpers::free_id(tx.doc(), 0, "l").to_string();
        let mut lines = Vec::new();
        for (k, (colour, xform, file)) in s.parts.iter().enumerate() {
            if k > 0 {
                lines.push(format!("0 !KINEBRICK ID {id}{}", if k > 1 { format!("_{k}") } else { String::new() }));
            }
            lines.push(kb_ldraw::format_line(&Line::Ref { color: *colour, xform: *xform, file: file.clone() }));
        }
        tx.remove(s.at, 1)?;
        tx.insert(s.at, lines)?;
        lever = id;
        Ok(())
    })
    .map_err(|e| e.to_string())?;
    Ok(format!("The valve is now its box and its lever ({lever}): in Simulate the lever works it."))
}
