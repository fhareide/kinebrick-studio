//! Model diff (plan: `docs/plans/model-diff.md`): headless report and the window's diff view.

use crate::loader::{LoadedScene, load_scene};
use crate::theme::P;
use crate::view::pack;
use glam::DMat4;
use kb_ldraw::Library;
use kb_mesh::diff::{Change, ChangeKind, DiffOptions, ModelDiff, Source, diff_scenes, part_name};
use kb_mesh::{Lod, MeshCache, MeshKey, PartMesh, Scene};
use kb_render::{INST_GHOST, INST_GHOST_TINT, INST_HIDDEN, Instance, Renderer, SlotId};
use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, channel};
use std::time::Instant;

/// `kinebrick-studio A --diff B`: prints a summary and one line per change.
pub fn print_diff(lib: &Library, a: &Path, b: &Path, opts: &DiffOptions) -> Result<(), String> {
    let store = crate::load_store();
    let t0 = Instant::now();
    let la = load_scene(lib, &store, a)?;
    let lb = load_scene(lib, &store, b)?;
    let t1 = Instant::now();
    let d = diff_scenes(lib, &la.scene, &lb.scene, opts);
    let t2 = Instant::now();
    println!("A: {} ({} parts)", a.display(), la.scene.instances.len());
    println!("B: {} ({} parts)", b.display(), lb.scene.instances.len());
    println!("{}", summary(&d));
    for c in &d.changes {
        println!("{}", change_line(lib, &la.scene, &lb.scene, c));
    }
    eprintln!("diff: load {:.0} ms, match {:.1} ms", (t1 - t0).as_secs_f64() * 1e3, (t2 - t1).as_secs_f64() * 1e3);
    Ok(())
}

pub fn summary(d: &ModelDiff) -> String {
    let n = |k: ChangeKind| {
        let parts: usize = d.changes.iter().filter(|c| c.kind == k).map(|c| c.a.len().max(c.b.len())).sum();
        format!("{} {} ({parts} parts)", k.label(), d.count(k))
    };
    let kinds = [ChangeKind::Moved, ChangeKind::Recoloured, ChangeKind::Swapped, ChangeKind::Added, ChangeKind::Removed];
    format!("unchanged {} parts; {}", d.unchanged(), kinds.map(n).join(", "))
}

/// What a change is, e.g. `submodel group 12 (13 parts)` or `4519.dat`.
pub fn change_name(lib: &Library, a: &Scene, b: &Scene, c: &Change) -> String {
    let (s, insts, src) = if c.b.is_empty() { (a, &c.a, c.source_a) } else { (b, &c.b, c.source_b) };
    let first = part_name(lib, s, &s.instances[insts[0] as usize].mesh);
    let name = match src {
        Some(Source::Placement(p)) => {
            let (doc, file) = s.placements[p as usize].file;
            s.doc_file(doc, file).and_then(|(_, f)| f.name.as_ref()).map_or("submodel".into(), ToString::to_string)
        }
        _ => first.to_string(),
    };
    match (c.kind, insts.len()) {
        (ChangeKind::Swapped, _) => format!("{} → {name}", part_name(lib, a, &a.instances[c.a[0] as usize].mesh)),
        (_, 1) => name,
        (_, n) => format!("{name} ({n} parts)"),
    }
}

/// `A line → B line` of a change.
pub fn change_lines(a: &Scene, b: &Scene, c: &Change) -> String {
    let src = |s: &Scene, src: Option<Source>, n: usize| src.map_or("-".into(), |x| x.label(s, n));
    format!("{} → {}", src(a, c.source_a, c.a.len()), src(b, c.source_b, c.b.len()))
}

/// How far and which way a change moved, or its colours.
pub fn change_detail(c: &Change) -> String {
    match c.kind {
        ChangeKind::Moved => {
            let o = c.offset;
            let mut t = format!("Δ {:.2} LDU ({:.2}, {:.2}, {:.2})", o.length(), o.x, o.y, o.z);
            if c.rotation.0 > 0.0 {
                let ax = c.rotation.1;
                t += &format!(", {:.1}° about ({:.2}, {:.2}, {:.2})", c.rotation.0, ax.x, ax.y, ax.z);
            }
            t
        }
        ChangeKind::Recoloured => c.colours.map_or(String::new(), |(x, y)| format!("colour {} → {}", x.0, y.0)),
        _ => String::new(),
    }
}

pub fn change_line(lib: &Library, a: &Scene, b: &Scene, c: &Change) -> String {
    format!("{:<10} {:<40} {:<44} {}", c.kind.label(), change_name(lib, a, b, c), change_lines(a, b, c), change_detail(c))
}

/// One row of the diff panel.
pub struct Row {
    pub kind: ChangeKind,
    pub title: String,
    /// `A line → B line`.
    pub lines: String,
    pub detail: String,
}

/// The model diff in the window: the opened model is B (after); A (before) is loaded alongside.
/// A's parts that are gone from B's place (removed, swapped out, old places of moved parts) are
/// extra renderer instances after B's, which are never picked.
pub struct DiffView {
    pub before: LoadedScene,
    pub diff: ModelDiff,
    pub rows: Vec<Row>,
    /// A instances drawn as extras: renderer index `n_b + k` for `extras[k]`.
    pub extras: Vec<u32>,
    /// Slot per A mesh key (B's slot where B has the same library part).
    a_slots: Vec<SlotId>,
    /// The change each B / A instance belongs to (moved before recoloured).
    pub change_of_b: Vec<Option<u32>>,
    change_of_a: Vec<Option<u32>>,
    /// (main, edge) colour of every A instance.
    a_colours: Vec<(u32, u32)>,
    /// A meshes B does not have, baking on a worker thread: (A key, mesh).
    bake: Option<Receiver<(u32, Arc<PartMesh>)>>,
    cancel: Arc<AtomicBool>,
    bake_left: usize,
    /// Focused row, Before/After preview of it, ghosting of unchanged parts.
    pub focus: Option<usize>,
    pub after: bool,
    pub ghost_unchanged: bool,
    /// Flags and colours for every renderer instance (B, then the extras), from [`Self::update`].
    pub flags: Vec<u32>,
    pub colours: Vec<(u32, u32)>,
    /// B instances drawn at A's transform (Before preview): (B instance, A transform).
    pub preview: Vec<(usize, glam::DAffine3)>,
}

impl Drop for DiffView {
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
}

pub fn kind_colour(k: ChangeKind) -> egui::Color32 {
    match k {
        ChangeKind::Added => P.diff_added,
        ChangeKind::Removed => P.diff_removed,
        ChangeKind::Moved => P.diff_moved,
        ChangeKind::Recoloured | ChangeKind::Swapped => P.diff_changed,
    }
}

/// Packed (main, edge) colours for a diff colour.
fn packed(c: egui::Color32, alpha: u8) -> (u32, u32) {
    (pack([c.r(), c.g(), c.b(), alpha]), pack([c.r() / 3, c.g() / 3, c.b() / 3, 255]))
}

impl DiffView {
    /// Compares `before` with the opened model and starts baking the meshes only A has.
    /// `b_slot` gives B's slot for a library part B already has.
    pub fn new(
        before: LoadedScene,
        after: &Scene,
        lib: &Arc<Library>,
        cache: &Arc<MeshCache>,
        renderer: &mut Renderer,
        b_slot: &dyn Fn(&MeshKey) -> Option<SlotId>,
        opts: &DiffOptions,
    ) -> Self {
        let a = &before.scene;
        let diff = diff_scenes(lib, a, after, opts);
        let rows = diff
            .changes
            .iter()
            .map(|c| Row { kind: c.kind, title: change_name(lib, a, after, c), lines: change_lines(a, after, c), detail: change_detail(c) })
            .collect();
        let mut change_of_b = vec![None; after.instances.len()];
        let mut change_of_a = vec![None; a.instances.len()];
        for (k, c) in diff.changes.iter().enumerate() {
            for &j in &c.b {
                change_of_b[j as usize].get_or_insert(k as u32);
            }
            for &i in &c.a {
                change_of_a[i as usize].get_or_insert(k as u32);
            }
        }
        let mut extras: Vec<u32> = diff.removed.iter().copied().chain(diff.swapped.iter().map(|s| s.0)).collect();
        extras.extend(diff.pairs.iter().filter(|p| p.moved).map(|p| p.a));
        extras.sort_unstable();
        extras.dedup();

        let mut bake_keys = Vec::new();
        let a_slots = before
            .keys
            .iter()
            .enumerate()
            .map(|(k, key)| {
                b_slot(key).unwrap_or_else(|| {
                    bake_keys.push((k as u32, key.clone()));
                    renderer.create_slot()
                })
            })
            .collect();
        let cancel = Arc::new(AtomicBool::new(false));
        let bake_left = bake_keys.len();
        let bake = (!bake_keys.is_empty()).then(|| {
            let (tx, rx) = channel();
            let (lib, cache, c) = (lib.clone(), cache.clone(), cancel.clone());
            let docs = Scene { docs: a.docs.clone(), ..Default::default() };
            std::thread::spawn(move || {
                let keys: Vec<MeshKey> = bake_keys.iter().map(|(_, k)| k.clone()).collect();
                let tx = std::sync::Mutex::new(tx);
                crate::loader::bake_all(&lib, &cache, &docs, &keys, Lod::Normal, &c, &|i, mesh| {
                    let _ = tx.lock().expect("sender poisoned").send((bake_keys[i as usize].0, mesh));
                });
            });
            rx
        });
        let a_colours = a.instances.iter().map(|i| crate::view::colours_of(lib, i.color)).collect();
        Self {
            before,
            diff,
            rows,
            extras,
            a_slots,
            change_of_b,
            change_of_a,
            a_colours,
            bake,
            cancel,
            bake_left,
            focus: None,
            after: true,
            ghost_unchanged: true,
            flags: Vec::new(),
            colours: Vec::new(),
            preview: Vec::new(),
        }
    }

    /// The renderer instances for the extras (they go after B's instances).
    pub fn extra_instances(&self) -> Vec<Instance> {
        self.extras
            .iter()
            .map(|&i| {
                let inst = &self.before.scene.instances[i as usize];
                let slot = self.a_slots[self.before.instance_key[i as usize] as usize];
                let (color, edge) = self.a_colours[i as usize];
                Instance { slot, model: DMat4::from(inst.xform).as_mat4(), color, edge, pick: 0, flags: INST_GHOST }
            })
            .collect()
    }

    /// Uploads A's meshes that finished baking.
    pub fn poll(&mut self, renderer: &mut Renderer) {
        let Some(rx) = &self.bake else { return };
        while let Ok((k, mesh)) = rx.try_recv() {
            renderer.set_slot_lod(self.a_slots[k as usize], Lod::Normal, &mesh);
            self.bake_left = self.bake_left.saturating_sub(1);
        }
        if self.bake_left == 0 {
            self.bake = None;
        }
    }

    pub fn meshes_ready(&self) -> bool {
        self.bake_left == 0
    }

    /// Recomputes flags, colours and the Before preview for the current focus and toggles.
    /// `b_colours` are B's own colours.
    pub fn update(&mut self, b_colours: &[(u32, u32)]) {
        let n_b = b_colours.len();
        let a = &self.before.scene;
        let mut flags = vec![0u32; n_b + self.extras.len()];
        let mut colours: Vec<(u32, u32)> = b_colours.to_vec();
        colours.extend(self.extras.iter().map(|&i| self.a_colours[i as usize]));
        self.preview.clear();
        let kind = |k: Option<u32>| k.map(|k| self.diff.changes[k as usize].kind);
        match self.focus.filter(|&f| f < self.diff.changes.len()) {
            None => {
                for j in 0..n_b {
                    match kind(self.change_of_b[j]) {
                        None if self.ghost_unchanged && !self.diff.changes.is_empty() => flags[j] = INST_GHOST,
                        None => {}
                        Some(k) => colours[j] = packed(kind_colour(k), 255),
                    }
                }
                for (e, &i) in self.extras.iter().enumerate() {
                    let k = kind(self.change_of_a[i as usize]).unwrap_or(ChangeKind::Removed);
                    let alpha = match k {
                        ChangeKind::Removed => 110,
                        ChangeKind::Moved => 45,
                        _ => 80,
                    };
                    flags[n_b + e] = INST_GHOST | INST_GHOST_TINT;
                    colours[n_b + e] = packed(kind_colour(k), alpha);
                }
            }
            Some(f) => {
                // Everything else as grey ghosts; the change in its real colours, before or after.
                flags[..n_b].fill(INST_GHOST);
                flags[n_b..].fill(INST_HIDDEN);
                let c = &self.diff.changes[f];
                let pair_of_b: std::collections::HashMap<u32, u32> = self.diff.pairs.iter().map(|p| (p.b, p.a)).collect();
                for &j in &c.b {
                    let j = j as usize;
                    match (self.after, c.kind, pair_of_b.get(&(j as u32))) {
                        (true, ..) => flags[j] = 0,
                        (false, ChangeKind::Moved | ChangeKind::Recoloured, Some(&i)) => {
                            flags[j] = 0;
                            colours[j] = self.a_colours[i as usize];
                            self.preview.push((j, a.instances[i as usize].xform));
                        }
                        _ => flags[j] = INST_HIDDEN,
                    }
                }
                for &i in &c.a {
                    let Ok(e) = self.extras.binary_search(&i) else { continue };
                    flags[n_b + e] = match (self.after, c.kind) {
                        (true, k) => {
                            colours[n_b + e] = packed(kind_colour(k), if k == ChangeKind::Moved { 70 } else { 110 });
                            INST_GHOST | INST_GHOST_TINT
                        }
                        (false, ChangeKind::Moved) => INST_HIDDEN,
                        (false, _) => 0,
                    };
                }
            }
        }
        self.flags = flags;
        self.colours = colours;
    }

    /// Bounding sphere of a change (both sides), padded for framing.
    pub fn bounds(&self, row: usize, after: &Scene) -> Option<(glam::Vec3, f32)> {
        let c = self.diff.changes.get(row)?;
        let pts: Vec<glam::DVec3> =
            c.a.iter()
                .map(|&i| self.before.scene.instances[i as usize].xform.translation)
                .chain(c.b.iter().map(|&j| after.instances[j as usize].xform.translation))
                .collect();
        let lo = pts.iter().fold(glam::DVec3::MAX, |a, &p| a.min(p));
        let hi = pts.iter().fold(glam::DVec3::MIN, |a, &p| a.max(p));
        (!pts.is_empty()).then(|| (((lo + hi) * 0.5).as_vec3(), ((hi - lo).length() * 0.5 + 100.0) as f32))
    }

    /// Move arrows from the centre of a moved group's parts before to after, with the move
    /// written on it: the focused change only, or every move.
    pub fn arrows(&self, after: &Scene) -> Vec<(glam::Vec3, glam::Vec3, String)> {
        let centre =
            |s: &Scene, v: &[u32]| v.iter().map(|&i| s.instances[i as usize].xform.translation).sum::<glam::DVec3>() / v.len() as f64;
        self.diff
            .changes
            .iter()
            .enumerate()
            .filter(|(k, c)| c.kind == ChangeKind::Moved && self.focus.is_none_or(|f| f == *k))
            .map(|(_, c)| {
                let label = match c.rotation.0 {
                    r if r > 0.05 => format!("{:.2} LDU, {r:.0}°", c.offset.length()),
                    _ => format!("{:.2} LDU", c.offset.length()),
                };
                (centre(&self.before.scene, &c.a).as_vec3(), centre(after, &c.b).as_vec3(), label)
            })
            .collect()
    }
}
