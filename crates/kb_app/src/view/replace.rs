//! Replace part (`kb_editor::replace`): the selected part swapped for the palette's chosen part,
//! which takes its place joined to everything it was joined to. Shift+R (the keymap's), the
//! action bar and menus, the palette tile's menu, or the part on the cursor let go over the
//! selected part (it shows where the new part would go) all run it; one undo entry.

use super::ModelView;
use glam::{DAffine3, DVec2, DVec3};
use kb_editor::At;
use kb_editor::snap::{SnapPart, View};
use kb_ldraw::{Library, Line, PartName};
use kb_mesh::MeshKey;
use kb_render::Renderer;
use std::collections::BTreeSet;
use std::sync::Arc;

/// A replacement worked out for the selected part.
#[derive(Debug, Clone)]
pub struct ReplacePlan {
    /// The part replaced (its instance and line), and the part names.
    pub inst: usize,
    pub line: At,
    pub old: PartName,
    pub new: PartName,
    /// The new part's pose (model space) and the connections it keeps, or why it can't go there.
    pub fit: Result<(DAffine3, usize), String>,
    /// The old part's pose and mesh bounds (its frame): where the pointer finds it.
    pub xform: DAffine3,
    pub bounds: Option<(DVec3, DVec3)>,
}

impl ReplacePlan {
    /// Whether the pointer's ray (`proj`, pixel `px`) passes through the old part's box.
    pub fn under(&self, proj: &crate::drag::Projector, px: DVec2) -> bool {
        let Some((lo, hi)) = self.bounds else { return false };
        let (o, d) = View::ray(proj, px);
        let inv = self.xform.inverse();
        ray_box(inv.transform_point3(o), inv.transform_vector3(d), lo - DVec3::splat(1.0), hi + DVec3::splat(1.0))
    }

    /// What a click or a drop over the old part does, for the hint by the pointer.
    pub fn hint(&self, drop: bool) -> String {
        let (old, new) = (self.old.stem(), self.new.stem());
        match &self.fit {
            Ok(_) => format!("{} to replace {old} with {new}", if drop { "Let go" } else { "Click" }),
            Err(e) => format!("Can't replace {old} with {new}: {e}"),
        }
    }
}

/// Whether the ray from `o` along `d` meets the box `lo`..`hi` in front of `o` (slab test).
fn ray_box(o: DVec3, d: DVec3, lo: DVec3, hi: DVec3) -> bool {
    let (mut t0, mut t1) = (0.0f64, f64::INFINITY);
    for k in 0..3 {
        if d[k].abs() < 1e-12 {
            if o[k] < lo[k] || o[k] > hi[k] {
                return false;
            }
            continue;
        }
        let (a, b) = ((lo[k] - o[k]) / d[k], (hi[k] - o[k]) / d[k]);
        t0 = t0.max(a.min(b));
        t1 = t1.min(a.max(b));
    }
    t0 <= t1
}

impl ModelView {
    /// The part Replace acts on: the one selected part, a library part placed by its own line
    /// (not a submodel, nor a helper's generated part). Returns its instance, line and name.
    pub fn replace_target(&self) -> Result<(usize, At, PartName), String> {
        let lines = self.selected_lines();
        let at = match lines.iter().copied().collect::<Vec<_>>()[..] {
            [at] => at,
            [] => return Err("Select the part to replace first.".to_string()),
            _ => return Err("Select one part to replace (a helper's parts or a submodel go as a whole).".to_string()),
        };
        let scene = &self.model.loaded.scene;
        let insts = kb_editor::ops::instances_of_in(scene, &lines, self.within());
        let [inst] = insts[..] else { return Err("A submodel can't be replaced: enter it and select one of its parts.".to_string()) };
        let MeshKey::Library(name) = &scene.instances[inst].mesh else {
            return Err("Only library parts can be replaced.".to_string());
        };
        match self.model.editor.doc().entry(at).map(|e| &e.line) {
            Some(Line::Ref { file, .. }) if file == name => Ok((inst, at, name.clone())),
            _ => Err("A submodel can't be replaced: enter it and select one of its parts.".to_string()),
        }
    }

    /// Where `new` would go in place of the selected part.
    pub fn plan_replace(
        &mut self,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        new: &PartName,
    ) -> Result<ReplacePlan, String> {
        let (inst, line, old) = self.replace_target()?;
        if lib.entry(new).is_none() {
            return Err(format!("{} is not in the library.", new.stem()));
        }
        let old_part = self.snap_part(lib, store, inst).ok_or("Its connections are still being worked out; try again in a moment.")?;
        let key = MeshKey::Library(new.clone());
        let bounds =
            self.model.loaded.keys.iter().position(|k| *k == key).and_then(|k| self.model.key_bounds.get(k).copied().flatten()).or_else(
                || {
                    let m = cache.get(lib, new, &kb_mesh::BakeSettings::default())?;
                    Some((DVec3::from(m.bounds_min.map(f64::from)), DVec3::from(m.bounds_max.map(f64::from))))
                },
            );
        let fit = if old == *new {
            Err(format!("it is a {} already", new.stem()))
        } else {
            let new_part = SnapPart { xform: DAffine3::IDENTITY, data: self.part_data(lib, store, new), bounds };
            let world = self.snap_world(lib, store, &BTreeSet::from([inst]));
            kb_editor::replace::fit(&world, &old_part, &new_part).map(|f| (f.pose, f.kept)).map_err(|r| r.to_string())
        };
        Ok(ReplacePlan { inst, line, old, new: new.clone(), fit, xform: old_part.xform, bounds: old_part.bounds })
    }

    /// Puts the planned part in the old one's place (one undo entry) and selects it. Its line
    /// keeps its colour, its id and the overrides naming it. Returns what happened.
    pub fn apply_replace(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        plan: &ReplacePlan,
    ) -> Result<String, String> {
        let (old, new) = (plan.old.stem(), plan.new.stem());
        let (pose, kept) = plan.fit.clone().map_err(|e| format!("Can't replace {old} with {new}: {e}."))?;
        let local = self.local_delta_in(self.within(), pose * plan.xform.inverse());
        let id = self.model.editor.doc().line_id(plan.line);
        self.edit(renderer, lib, cache, store, "Replace part", |tx| {
            let x = kb_editor::lines::transform(tx.doc(), plan.line)?;
            let cmd = kb_editor::replace::set_part(tx.doc(), plan.line, local * x, &plan.new)?;
            tx.apply(cmd)
        })?;
        if let Some(id) = id {
            self.select_new_lines(renderer, &[id]);
        }
        Ok(match kept {
            0 => format!("Replaced {old} with {new} where it was (it was joined to nothing)."),
            1 => format!("Replaced {old} with {new}: its connection is kept."),
            n => format!("Replaced {old} with {new}: its {n} connections are kept."),
        })
    }

    /// Replace part: the selected part becomes `new` (see [`ModelView::plan_replace`]).
    pub fn replace_selected(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        new: &PartName,
    ) -> Result<String, String> {
        self.cancel_place(renderer);
        let plan = self.plan_replace(lib, cache, store, new)?;
        self.apply_replace(renderer, lib, cache, store, &plan)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_ray_meets_a_box_in_front_only() {
        let (lo, hi) = (DVec3::splat(-10.0), DVec3::splat(10.0));
        assert!(ray_box(DVec3::new(0.0, -100.0, 0.0), DVec3::Y, lo, hi));
        assert!(!ray_box(DVec3::new(30.0, -100.0, 0.0), DVec3::Y, lo, hi));
        assert!(!ray_box(DVec3::new(0.0, 100.0, 0.0), DVec3::Y, lo, hi), "behind the eye");
        assert!(ray_box(DVec3::ZERO, DVec3::X, lo, hi), "from inside");
    }
}
