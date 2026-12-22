//! Submodels in context (editor plan E5): a double-click enters a placed submodel, so clicks
//! select and edits change the parts inside it; the rest of the model is dimmed and can't be
//! picked. Esc leaves one level, the breadcrumb any number. An edit inside changes every copy of
//! the submodel (they are linked); *Make unique* gives the entered copy a file of its own.
//! *Make submodel* and *Release submodel* (`kb_editor::submodel`) turn selected parts into one and
//! back, as Studio's Create and Release do.

use super::ModelView;
use glam::DAffine3;
use kb_editor::LineId;
use kb_ldraw::Library;
use kb_render::Renderer;
use std::collections::BTreeSet;
use std::sync::Arc;

/// The submodel placement being edited.
#[derive(Debug, Clone, PartialEq)]
pub struct Entered {
    /// Its placing lines, outermost first: they name it across edits.
    pub chain: Vec<LineId>,
    /// Its index in the scene's placements now.
    pub placement: u32,
}

/// One level of the breadcrumb: the file shown there, and how many placements of it there are.
pub struct Crumb {
    pub name: String,
    pub copies: usize,
}

impl ModelView {
    /// The placement edits go to: a part's submodel edited in place, else the entered one
    /// (`None`: the model itself).
    pub fn within(&self) -> Option<u32> {
        self.inline.as_ref().or(self.entered.as_ref()).map(|e| e.placement)
    }

    /// The entered placement (`None`: the model itself): the rest is locked and dimmed.
    pub fn context(&self) -> Option<u32> {
        self.entered.as_ref().map(|e| e.placement)
    }

    /// Whether the rest of the model is dimmed while inside a submodel (it stays locked either way).
    pub fn set_dim_outside(&mut self, on: bool) {
        if self.dim_outside != on {
            self.dim_outside = on;
            self.view_sig = None;
        }
    }

    /// The entered submodel's frame in model space (identity at the top).
    pub fn frame(&self) -> DAffine3 {
        self.within().map_or(DAffine3::IDENTITY, |p| self.model.loaded.scene.placements[p as usize].xform)
    }

    /// A change made in model space, as the lines of placement `level`'s file take it (`None`:
    /// the model's own).
    pub fn local_delta_in(&self, level: Option<u32>, delta: DAffine3) -> DAffine3 {
        let w = level.map_or(DAffine3::IDENTITY, |p| self.model.loaded.scene.placements[p as usize].xform);
        w.inverse() * delta * w
    }

    /// True when instance `i` can be picked: it is inside the entered submodel (or nothing is
    /// entered).
    pub fn pickable(&self, i: usize) -> bool {
        self.context().is_none_or(|p| kb_editor::ops::unit_line_in(&self.model.loaded.scene, i, Some(p)).is_some())
    }

    /// The submodel a double-click on instance `i` would enter: the placement holding it one
    /// level below the entered one, when its file is the model's own (not a library model).
    pub fn enterable(&self, i: usize) -> Option<u32> {
        if !self.build || i >= self.model.loaded.scene.instances.len() || !self.pickable(i) {
            return None;
        }
        let scene = &self.model.loaded.scene;
        let p = kb_editor::ops::child_placement(scene, i, self.context())?;
        let file = scene.placements[p as usize].file;
        ((file.0 as usize) < self.model.editor.docs().len()).then_some(p)
    }

    /// Enters the submodel instance `i` sits in (one level). False when there is none.
    pub fn enter(&mut self, renderer: &mut Renderer, i: usize) -> bool {
        let Some(p) = self.enterable(i) else { return false };
        self.set_entered(renderer, Some(p));
        true
    }

    /// Leaves the entered submodel for the level above (the submodel just left is selected).
    /// False when nothing was entered.
    pub fn leave(&mut self, renderer: &mut Renderer) -> bool {
        let Some(p) = self.context() else { return false };
        let up = self.model.loaded.scene.placements[p as usize].parent;
        self.set_entered(renderer, up);
        // Select what was left: everything the placing line places, at the level above.
        let line: BTreeSet<kb_editor::At> = [self.model.loaded.scene.placements[p as usize].origin].into();
        let set: BTreeSet<usize> = kb_editor::ops::instances_of_in(&self.model.loaded.scene, &line, up).into_iter().collect();
        let primary = set.iter().next().copied();
        self.set_selection(renderer, set, primary);
        true
    }

    /// Leaves to breadcrumb level `depth` (0: the model).
    pub fn leave_to(&mut self, renderer: &mut Renderer, depth: usize) {
        while self.entered.as_ref().is_some_and(|e| e.chain.len() > depth) {
            self.leave(renderer);
        }
    }

    pub(super) fn set_entered(&mut self, renderer: &mut Renderer, placement: Option<u32>) {
        self.cancel_place(renderer);
        self.set_selection(renderer, BTreeSet::new(), None);
        self.entered = placement.and_then(|p| {
            let keys = kb_editor::placement_keys(&self.model.loaded.scene, self.model.editor.doc());
            Some(Entered { chain: keys.get(p as usize).cloned().flatten()?, placement: p })
        });
        self.view_sig = None;
    }

    /// After the scene was flattened again: the entered placement's new index, or leaves when
    /// it is gone (deleted, or undone away).
    pub(super) fn refind_entered(&mut self) {
        let keys = kb_editor::placement_keys(&self.model.loaded.scene, self.model.editor.doc());
        for e in [&mut self.entered, &mut self.inline] {
            if let Some(x) = e {
                match keys.iter().position(|k| k.as_ref() == Some(&x.chain)) {
                    Some(p) => x.placement = p as u32,
                    None => *e = None,
                }
            }
        }
    }

    /// The model, then each entered level: what it shows and how many copies of it there are.
    pub fn breadcrumb(&self) -> Vec<Crumb> {
        let scene = &self.model.loaded.scene;
        let name = |(d, f): (u32, u32)| {
            let file = scene.docs.get(d as usize).and_then(|doc| doc.files.get(f as usize));
            match file.and_then(|x| x.name.as_ref()) {
                Some(n) => n.to_string(),
                None => scene
                    .paths
                    .get(d as usize)
                    .cloned()
                    .flatten()
                    .and_then(|p| Some(p.file_name()?.to_string_lossy().into_owned()))
                    .unwrap_or_else(|| "model".into()),
            }
        };
        let mut out = Vec::new();
        let mut p = self.context();
        while let Some(pi) = p {
            let pl = &scene.placements[pi as usize];
            out.push(Crumb { name: name(pl.file), copies: kb_editor::ops::copies(scene, pl.file) });
            p = pl.parent;
        }
        let model = self.model.loaded.path.file_name().map_or_else(|| name((0, 0)), |n| n.to_string_lossy().into_owned());
        out.push(Crumb { name: model, copies: 1 });
        out.reverse();
        out
    }

    /// How many copies an edit inside the entered submodel changes (1 when it is unique).
    pub fn entered_copies(&self) -> usize {
        self.context().map_or(1, |p| {
            let scene = &self.model.loaded.scene;
            kb_editor::ops::copies(scene, scene.placements[p as usize].file)
        })
    }

    /// How many copies an edit to the part edited in place changes (1 when none is, or unique).
    pub fn inline_copies(&self) -> usize {
        self.inline.as_ref().map_or(1, |e| {
            let scene = &self.model.loaded.scene;
            kb_editor::ops::copies(scene, scene.placements[e.placement as usize].file)
        })
    }

    /// *Make unique*: the entered copy gets a file of its own (one undo entry) and stays
    /// entered. Returns the new file's name, `None` when it was the only copy.
    pub fn make_unique(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
    ) -> Result<Option<String>, String> {
        let Some(p) = self.context() else { return Ok(None) };
        if self.entered_copies() < 2 {
            return Ok(None);
        }
        let scene = self.model.loaded.scene.clone();
        let mut name = String::new();
        self.edit(renderer, lib, cache, store, "Make unique", |tx| {
            name = kb_editor::ops::make_unique(tx, &scene, p)?;
            Ok(())
        })?;
        Ok(Some(name))
    }

    /// The selected submodels at this level whose file other copies share (*Make unique* on the
    /// right-click menu).
    pub fn uniquable(&self) -> Vec<u32> {
        let scene = &self.model.loaded.scene;
        let docs = self.model.editor.docs().len();
        let lines = self.selected_lines();
        let here = self.within();
        let fits = |p: &u32| {
            let pl = &scene.placements[*p as usize];
            (pl.file.0 as usize) < docs && kb_editor::ops::copies(scene, pl.file) > 1
        };
        let selected: Vec<u32> = (0..scene.placements.len() as u32)
            .filter(|&p| {
                let pl = &scene.placements[p as usize];
                pl.parent == here && lines.contains(&pl.origin)
            })
            .filter(fits)
            .collect();
        if !selected.is_empty() {
            return selected;
        }
        // A part picked inside a copy (edited in place), or the copy entered with nothing picked.
        let around = self.inline.as_ref().map(|e| e.placement).or(self.context().filter(|_| self.selection.is_empty()));
        around.filter(fits).into_iter().collect()
    }

    /// Gives each of [`Self::uniquable`] a file of its own (one undo entry, or part of the open
    /// one with merge `key`), and selects them again. Returns the new files' names.
    pub fn make_selected_unique(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        label: &str,
        key: Option<u64>,
    ) -> Result<Vec<String>, String> {
        // Each one is found again by its placing line, which keeps its id as the others change.
        let keys = kb_editor::placement_keys(&self.model.loaded.scene, self.model.editor.doc());
        let targets: Vec<Vec<kb_editor::LineId>> =
            self.uniquable().into_iter().filter_map(|p| keys.get(p as usize).cloned().flatten()).collect();
        let key = key.unwrap_or_else(unique_key);
        let mut names = Vec::new();
        for t in &targets {
            let scene = self.model.loaded.scene.clone();
            let keys = kb_editor::placement_keys(&scene, self.model.editor.doc());
            let Some(p) = keys.iter().position(|k| k.as_ref() == Some(t)) else { continue };
            if kb_editor::ops::copies(&scene, scene.placements[p].file) < 2 {
                continue;
            }
            let mut name = String::new();
            self.edit_merged(renderer, lib, cache, store, label, key, |tx| {
                name = kb_editor::ops::make_unique(tx, &scene, p as u32)?;
                Ok(())
            })?;
            names.push(name);
        }
        self.model.editor.seal();
        // Their parts have new ids now: select them by the placing lines.
        let set: BTreeSet<usize> = self
            .model
            .inst_keys
            .iter()
            .enumerate()
            .filter(|(_, k)| k.as_ref().is_some_and(|k| targets.iter().any(|t| k.chain.starts_with(t))))
            .map(|(i, _)| i)
            .collect();
        if !set.is_empty() {
            let primary = set.iter().next().copied();
            self.set_selection(renderer, set, primary);
        }
        Ok(names)
    }

    /// A name for a new submodel, for the dialog to start from.
    pub fn suggest_submodel_name(&self) -> String {
        let (d, ..) = self.selected_lines().into_iter().next().unwrap_or_default();
        kb_editor::submodel::free_name(self.model.editor.doc(), d, &|n| self.name_beside_model(n))
    }

    /// A file of that name beside the model, which a member of that name would hide, or the model.
    fn name_beside_model(&self, name: &str) -> bool {
        let here = &self.model.loaded.path;
        here.file_name().is_some_and(|n| n.to_string_lossy().eq_ignore_ascii_case(name))
            || here.parent().is_some_and(|d| d.join(name).is_file())
    }

    /// The file a typed submodel name stands for, or why it can't be used.
    pub fn submodel_file(&self, lib: &Library, text: &str) -> Result<String, String> {
        let name = kb_editor::submodel::file_name(text).ok_or("Type a name without / \\ or quotes.")?;
        let (d, ..) = self.selected_lines().into_iter().next().unwrap_or_default();
        if self.model.editor.doc().file_named(d, &name).is_some() || self.name_beside_model(&name) {
            return Err(format!("This model already has a {name}."));
        }
        if lib.entry(&kb_ldraw::PartName::new(&name)).is_some() {
            return Err(format!("The parts library has a {name}."));
        }
        Ok(name)
    }

    /// Why the selection can't become a submodel.
    pub fn cannot_make_submodel(&self) -> Option<String> {
        // Parts on the pointer (pasted, duplicated, moving) aren't in the model yet, and its
        // dialog's clicks would put them down instead.
        if self.placing.is_some() {
            return Some("Put the parts down first (click), or Esc to drop them, then make the submodel.".into());
        }
        kb_editor::submodel::check_make(self.model.editor.doc(), &self.selected_lines())
    }

    /// How many more parts *Make submodel* would take: helpers go whole, with what they run on.
    pub fn submodel_extra_parts(&self) -> usize {
        let lines = self.selected_lines();
        kb_editor::submodel::with_helpers(self.model.editor.doc(), &lines).len() - lines.len()
    }

    /// The selected parts become submodel `name`, placed where they were, and it is selected (one
    /// undo entry). Returns how many parts it holds, and how many of them came with a helper.
    pub fn make_submodel(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        name: &str,
    ) -> Result<(usize, usize), String> {
        let lines = self.selected_lines();
        let name = self.submodel_file(lib, name)?;
        let scene = self.model.loaded.scene.clone();
        let parts = self.selection.len();
        let mut id = None;
        self.edit(renderer, lib, cache, store, "Make submodel", |tx| {
            id = Some(kb_editor::submodel::make(tx, &scene, &lines, &name)?);
            Ok(())
        })?;
        self.select_new_lines(renderer, &Vec::from_iter(id));
        Ok((self.selection.len(), self.selection.len().saturating_sub(parts)))
    }

    /// What *Release submodel* takes: the submodels selected at the level being edited; else the
    /// one holding the part edited in place, or the entered one with nothing selected. Library
    /// models stay whole.
    pub fn releasable(&self) -> Vec<u32> {
        let scene = &self.model.loaded.scene;
        let own = |p: &u32| (scene.placements[*p as usize].file.0 as usize) < self.model.editor.docs().len();
        let lines = self.selected_lines();
        let here = self.within();
        let selected: Vec<u32> = (0..scene.placements.len() as u32)
            .filter(|&p| {
                let pl = &scene.placements[p as usize];
                pl.parent == here && lines.contains(&pl.origin)
            })
            .filter(own)
            .collect();
        if !selected.is_empty() {
            return selected;
        }
        let around = self.inline.as_ref().map(|e| e.placement).or(self.context().filter(|_| self.selection.is_empty()));
        around.filter(own).into_iter().collect()
    }

    /// Releases [`Self::releasable`]: their parts become lines of the level above, where they
    /// are, and are selected (one undo entry). Returns the lines still placing a released file
    /// (the copies that stay a submodel) and how many submodels went, `None` with nothing to
    /// release.
    pub fn release_submodel(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
    ) -> Result<Option<(usize, usize)>, String> {
        let list = self.releasable();
        let Some(&first) = list.first() else { return Ok(None) };
        let scene = self.model.loaded.scene.clone();
        if let Some(why) = kb_editor::submodel::check_release(self.model.editor.doc(), &scene, &list) {
            return Err(why);
        }
        // The level the parts land on is the one edited from here on.
        let level = scene.placements[first as usize].parent;
        if self.context() == Some(first) {
            self.set_entered(renderer, level);
        }
        self.set_selection(renderer, BTreeSet::new(), None);
        let keys = kb_editor::placement_keys(&scene, self.model.editor.doc());
        self.inline = level
            .filter(|&p| Some(p) != self.context())
            .and_then(|p| Some(Entered { chain: keys.get(p as usize).cloned().flatten()?, placement: p }));
        let mut done = kb_editor::submodel::Released::default();
        self.edit(renderer, lib, cache, store, "Release submodel", |tx| {
            done = kb_editor::submodel::release(tx, &scene, &list)?;
            Ok(())
        })?;
        self.select_new_lines(renderer, &done.lines);
        Ok(Some((done.kept, list.len())))
    }
}

/// A merge key for an undo entry *Make unique* adds to (see [`ModelView::edit_merged`]).
pub fn unique_key() -> u64 {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1 << 42);
    NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}
