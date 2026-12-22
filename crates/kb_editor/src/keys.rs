//! Instance identity across edits. A flattened instance is named by the lines that place it (the
//! submodel lines down to its own line) and, for the pieces of a split assembly, its piece number.
//! Indices shift when parts come and go; these keys don't.

use crate::doc::{EditDoc, LineId};
use kb_mesh::Scene;
use std::collections::HashMap;

#[derive(Debug, Clone, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct InstKey {
    /// The placing lines, outermost first, the instance's own line last.
    pub chain: Vec<LineId>,
    /// Which piece of the line's part (0 unless the part splits into an assembly).
    pub piece: u32,
}

/// Each placement's key: its placing lines, outermost first (`None` when one is not in `doc`).
pub fn placement_keys(scene: &Scene, doc: &EditDoc) -> Vec<Option<Vec<LineId>>> {
    let mut placement_chain: Vec<Option<Vec<LineId>>> = Vec::with_capacity(scene.placements.len());
    // Placements are listed parents first.
    for p in &scene.placements {
        let parent = match p.parent {
            Some(pi) => placement_chain.get(pi as usize).cloned().flatten(),
            None => Some(Vec::new()),
        };
        placement_chain.push(parent.and_then(|mut c| {
            c.push(doc.line_id(p.origin)?);
            Some(c)
        }));
    }
    placement_chain
}

/// Each instance's key (`None` for an instance whose lines are not in `doc`).
pub fn instance_keys(scene: &Scene, doc: &EditDoc) -> Vec<Option<InstKey>> {
    let placement_chain = placement_keys(scene, doc);
    let mut seen: HashMap<Vec<LineId>, u32> = HashMap::new();
    scene
        .instances
        .iter()
        .map(|inst| {
            let mut chain = match inst.parent {
                Some(pi) => placement_chain.get(pi as usize).cloned().flatten()?,
                None => Vec::new(),
            };
            chain.push(doc.line_id(inst.origin)?);
            let n = seen.entry(chain.clone()).or_insert(0);
            let piece = *n;
            *n += 1;
            Some(InstKey { chain, piece })
        })
        .collect()
}

/// For each old instance, its index among the new ones (`None` once removed).
pub fn remap(old: &[Option<InstKey>], new: &[Option<InstKey>]) -> Vec<Option<usize>> {
    let index: HashMap<&InstKey, usize> = new.iter().enumerate().filter_map(|(i, k)| Some((k.as_ref()?, i))).collect();
    old.iter().map(|k| index.get(k.as_ref()?).copied()).collect()
}
