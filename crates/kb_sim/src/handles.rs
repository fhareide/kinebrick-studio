//! Part handles for agents (`docs/plans/agent-tools.md`): names for a model's parts that stay
//! the same while the model is edited, unlike scene instances, graph parts and line numbers.
//!
//! - `p3`: the part line's `0 !KINEBRICK ID` (also a helper's pieces, `f1.2`). Saved with the
//!   file, and what override lines name.
//! - `L812`: a line without an id, by the editor's [`kb_editor::LineId`]. Lasts while the window
//!   is open (through moves, removals elsewhere, undo and redo), not in the file.
//!   Written `L812~` when an id in the file is spelt `L812`.
//! - `@2` after either: the second placed copy, when the line is in a submodel placed more than
//!   once. Without it, a handle names every copy.
//!
//! Pieces of a split assembly (a U-joint's halves) share their line, so one handle names them all.

use crate::model::Model;
use crate::overrides::{Origin, ids};
use std::collections::HashMap;

/// Handles of every scene instance, worked out once for a reply.
#[derive(Debug, Clone, Default)]
pub struct Handles {
    /// Each instance's handle; `None` for a part of a library model (not the user's file).
    pub of: Vec<Option<String>>,
    /// Each instance's `L<n>` handle (with `@k`), also when it has an id: a part keeps answering
    /// to the handle it had before an edit gave it an id.
    pub lines: Vec<Option<String>>,
}

impl Handles {
    pub fn new(m: &Model) -> Self {
        let scene = &m.loaded.scene;
        let own = m.editor.docs().len() as u32;
        // The plain `ID` before a helper's piece name, when a line has both.
        let mut named: HashMap<Origin, String> = HashMap::new();
        for (id, origin) in ids(scene) {
            let e = named.entry(origin).or_insert_with(|| id.clone());
            if e.contains('.') && !id.contains('.') || (e.contains('.') == id.contains('.') && id < *e) {
                *e = id;
            }
        }
        let taken: std::collections::HashSet<String> = named.values().cloned().collect();
        // The copies of each line, in order: one per distinct placement.
        let mut copies: HashMap<Origin, Vec<Option<u32>>> = HashMap::new();
        for i in &scene.instances {
            let c = copies.entry(i.origin).or_default();
            if !c.contains(&i.parent) {
                c.push(i.parent);
            }
        }
        let copy = |i: &kb_mesh::SceneInstance, base: String| {
            let c = &copies[&i.origin];
            if c.len() > 1 {
                let k = c.iter().position(|p| *p == i.parent).unwrap_or(0) + 1;
                format!("{base}@{k}")
            } else {
                base
            }
        };
        let lines = scene
            .instances
            .iter()
            .map(|i| {
                let id = (i.origin.0 < own).then(|| m.editor.doc().line_id(i.origin)).flatten()?;
                Some(copy(i, format!("L{}", id.0)))
            })
            .collect();
        let of = scene
            .instances
            .iter()
            .map(|i| {
                let base = match named.get(&i.origin) {
                    Some(id) => id.clone(),
                    None if i.origin.0 < own => {
                        let l = format!("L{}", m.editor.doc().line_id(i.origin)?.0);
                        // An id may be spelt like this (ids are any word): kept apart.
                        if taken.contains(&l) { format!("{l}~") } else { l }
                    }
                    None => return None,
                };
                Some(copy(i, base))
            })
            .collect();
        Self { of, lines }
    }

    /// The instance's handle.
    pub fn get(&self, inst: usize) -> Option<&str> {
        self.of.get(inst)?.as_deref()
    }

    /// The handle of a graph part (its instance's).
    pub fn of_part(&self, m: &Model, part: u32) -> Option<&str> {
        let c = m.conn.as_ref()?;
        self.get(*c.inst_of.get(part as usize)? as usize)
    }

    /// The instances a handle names: every copy, or the one copy `@k` picks, each with all its
    /// pieces. An error says why nothing matched.
    pub fn resolve(&self, handle: &str) -> Result<Vec<usize>, String> {
        let handle = handle.trim();
        let find = |names: &[Option<String>]| -> Vec<usize> {
            names
                .iter()
                .enumerate()
                .filter(|(_, h)| {
                    h.as_deref()
                        .is_some_and(|h| h == handle || !handle.contains('@') && h.split_once('@').is_some_and(|(b, _)| b == handle))
                })
                .map(|(i, _)| i)
                .collect()
        };
        let mut hits = find(&self.of);
        // A part that had no id when the agent listed it.
        if hits.is_empty() && handle.starts_with('L') {
            hits = find(&self.lines);
        }
        if hits.is_empty() {
            return Err(format!("no part is {handle} (it may have been removed; list the parts again)"));
        }
        Ok(hits)
    }
}

/// Parts whose handle changed between two answers (an edit gave them an id): old → new.
pub fn renames(before: &Handles, after: &Handles) -> Vec<(String, String)> {
    let now: HashMap<&str, &str> = after.lines.iter().zip(&after.of).filter_map(|(l, h)| Some((l.as_deref()?, h.as_deref()?))).collect();
    let mut out: Vec<(String, String)> = before
        .lines
        .iter()
        .zip(&before.of)
        .filter_map(|(l, h)| {
            let (l, h) = (l.as_deref()?, h.as_deref()?);
            let n = now.get(l)?;
            (*n != h).then(|| (h.to_string(), n.to_string()))
        })
        .collect();
    out.sort();
    out.dedup();
    out
}

/// Handles of parts in `after` whose line was not in `before` (new parts).
pub fn added(before: &Handles, after: &Handles) -> Vec<String> {
    let old: std::collections::HashSet<&str> = before.lines.iter().filter_map(|l| l.as_deref()).collect();
    let mut out: Vec<String> =
        after.lines.iter().zip(&after.of).filter_map(|(l, h)| (!old.contains(l.as_deref()?)).then(|| h.clone()).flatten()).collect();
    out.dedup();
    out
}

/// The handle's line: the id or [`kb_editor::LineId`] part, without a copy.
pub fn line_of(m: &Model, handle: &str) -> Result<Origin, String> {
    let base = handle.trim().split_once('@').map_or(handle.trim(), |(b, _)| b);
    if let Some(&at) = ids(&m.loaded.scene).get(base) {
        return Ok(at);
    }
    if let Some(n) = base.strip_prefix('L').and_then(|n| n.trim_end_matches('~').parse::<u64>().ok()) {
        return m.editor.doc().find(kb_editor::LineId(n)).ok_or_else(|| format!("no part is {base} (it was removed)"));
    }
    Err(format!("no part has the id {base}"))
}
