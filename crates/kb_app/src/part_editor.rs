//! The Parts workspace: one library part at a time, with its connectors drawn and listed, and its
//! own data file (`data/parts/<part>.ron`, or `data/p/` for a primitive that has one) edited and
//! saved. Connectors it inherits from the primitives it is drawn with are shown too, read-only.
//!
//! The part is picked in the palette under the view. Three panes beside it: the parts of the open
//! model that have no connector data or are attached to nothing, the part's 3D view (its own
//! renderer, drawn into the viewport in place of the model, with the points the app makes of the
//! part as the Connect tool draws them) and the connector inspector.

use crate::conn_view::find_data_dir;
use crate::theme;
use crate::view::ModelView;
use glam::{DVec3, Vec3};
use kb_ldraw::{Library, PartName};
use kb_partdata::schema::{Connector, Gender, PartData, SecKind, Section, Shape};
use kb_partdata::{ConnKind, PartDataStore, ResolvedPart};
use kb_render::OrbitCamera;
use std::path::PathBuf;
use std::sync::Arc;

/// What the panes ask for this frame.
#[derive(Debug, Default)]
pub struct Actions {
    /// Open this part in the editor.
    pub open: Option<PartName>,
    /// Write the draft to its file (then reload the part data).
    pub save: bool,
    /// Where the view is (target pixels), for the renderer.
    pub viewport: Option<kb_render::Viewport>,
    /// The view's camera moved.
    pub camera_moved: bool,
}

/// The editor's state between frames.
#[derive(Debug)]
pub struct PartEditor {
    pub part: Option<PartName>,
    /// The part's own data as being edited (`None`: it has no file and none is started).
    pub draft: Option<PartData>,
    /// As on disk.
    saved: Option<PartData>,
    /// The connector of the draft being edited.
    pub selected: Option<usize>,
    pub camera: OrbitCamera,
    /// The points the app makes of the part (anti-studs included), `step` apart along long ones.
    points: Vec<kb_sim::connect::Conn>,
    pub step: f64,
    /// The part (or its connectors) changed: the view's mesh and lines are set again.
    pub view_stale: bool,
    pub note: Option<String>,
    /// Connectors proposed from the geometry, each with whether it is ticked to add.
    pub detected: Option<Vec<(Connector, bool)>>,
    /// Parts with data this one might share it with (Copy from a similar part).
    pub similar: Option<Vec<(PartName, usize)>>,
}

impl Default for PartEditor {
    fn default() -> Self {
        Self {
            part: None,
            draft: None,
            saved: None,
            selected: None,
            camera: OrbitCamera::default(),
            points: Vec::new(),
            step: kb_sim::connect::MIN_STEP,
            view_stale: true,
            note: None,
            detected: None,
            similar: None,
        }
    }
}

impl PartEditor {
    /// Shows `name`: its data file as the draft (unsaved changes to the previous part are lost).
    pub fn open(&mut self, name: PartName, store: &PartDataStore) {
        self.saved = store.get(&name).cloned();
        self.draft = self.saved.clone();
        self.part = Some(name);
        self.selected = None;
        self.view_stale = true;
        self.note = None;
        self.detected = None;
        self.similar = None;
    }

    pub fn dirty(&self) -> bool {
        self.draft != self.saved
    }

    /// The draft was written: it is what is on disk now.
    pub fn mark_saved(&mut self) {
        self.saved = self.draft.clone();
    }

    /// Where the part's file goes: `p/` when a primitive's file is there, else `parts/`, with
    /// sub-folders as the library has them (`s/3001s01`), in the user's data
    /// ([`crate::conn_view::user_data_dir`]: the checkout's `data/`, or the AppData overlay).
    pub fn file_path(&self) -> Option<PathBuf> {
        let name = self.part.as_ref()?;
        let rel = name.to_string().replace('\\', "/");
        let rel = rel.strip_suffix(".dat").unwrap_or(&rel).to_string() + ".ron";
        // The shipped file says which folder (`p` or `parts`); it is written in the user's data.
        let shipped = find_data_dir().is_some_and(|d| d.join("p").join(&rel).exists());
        let user = crate::conn_view::user_data_dir()?;
        Some(user.join(if shipped { "p" } else { "parts" }).join(rel))
    }

    /// Writes the draft to its file. Returns the path written.
    pub fn save(&mut self, lib: &Library) -> Result<PathBuf, String> {
        let (Some(name), Some(draft), Some(path)) = (&self.part, &self.draft, self.file_path()) else {
            return Err("nothing to save".into());
        };
        let comment = lib.entry(name).map_or_else(|| name.to_string(), |e| e.description.to_string());
        let text = draft.to_file_text(&comment)?;
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        }
        std::fs::write(&path, text).map_err(|e| format!("{}: {e}", path.display()))?;
        self.mark_saved();
        Ok(path)
    }

    /// The connectors the part inherits from what it references (its own file left out).
    fn inherited(&self, lib: &Library, store: &PartDataStore) -> Option<ResolvedPart> {
        Some(store.resolve_with(lib, self.part.as_ref()?, None))
    }

    /// LDCad's connectors for the part, when they are the ones used: no hand fix (the draft
    /// included), and LDCad has some.
    fn ldcad_conns(&self, lib: &Library, store: &PartDataStore) -> Option<ResolvedPart> {
        let name = self.part.as_ref()?;
        let draft = self.draft.as_ref().is_some_and(PartData::fixes_connectors);
        store.ldcad_for(lib, name, draft).map(|r| (*r).clone())
    }

    /// The draft's connectors LDCad's data lacks, as files to contribute to LDCad's shadow
    /// library, written into a folder the user picks.
    fn give_back(&mut self, lib: &Library, store: &PartDataStore) {
        let (Some(name), Some(draft)) = (&self.part, &self.draft) else { return };
        let ours = store.resolve_with(lib, name, Some(draft));
        let ldcad = store.ldcad().map(|l| (*l.resolve(lib, name)).clone()).unwrap_or_default();
        let text = store.ldcad_dir().and_then(|d| std::fs::read(d.join("parts").join(name.as_str())).ok());
        let text = text.map(|b| String::from_utf8_lossy(&b).into_owned());
        let description = lib.entry(name).map_or_else(|| name.to_string(), |e| e.description.to_string());
        let author = git_user().unwrap_or_else(|| "Kinebrick Studio".into());
        let date = kb_partdata::giveback::today();
        let mut g = kb_partdata::giveback::give_back(name, &description, &ours, &ldcad, text.as_deref(), &author, &date);
        g.note = draft.notes.clone();
        if g.file.is_none() {
            self.note = Some(match g.ldcad_only.len() {
                0 => "LDCad's data already has all of this part's connectors: nothing to give back.".into(),
                n => format!(
                    "Nothing to add, but LDCad has {n} connectors this part's data does not (Export from the command line lists them)."
                ),
            });
            return;
        }
        let Some(dir) = rfd::FileDialog::new().set_title("Folder for the LDCad shadow library files").pick_folder() else { return };
        self.note = Some(match kb_partdata::giveback::write(&dir, &[g]) {
            Ok(_) => format!("Written to {}: parts/{} and CHANGES.md (check them in LDCad before sending).", dir.display(), name.as_str()),
            Err(e) => format!("Could not write the files: {e}"),
        });
    }

    /// The part as the app sees it, unsaved connectors included.
    fn effective(&self, lib: &Library, store: &PartDataStore) -> Option<Arc<ResolvedPart>> {
        let name = self.part.as_ref()?;
        if self.dirty() && self.draft.as_ref().is_none_or(PartData::fixes_connectors) {
            Some(Arc::new(store.resolve_with(lib, name, self.draft.as_ref())))
        } else {
            Some(store.resolve(lib, name))
        }
    }

    /// The view's lines, over the points: ball joints (which have no point), the connector being
    /// edited (yellow) and those detected (magenta).
    pub fn lines(&self, lib: &Library, store: &PartDataStore) -> Vec<(Vec3, Vec3, u32)> {
        let mut out = Vec::new();
        for c in self.effective(lib, store).iter().flat_map(|r| &r.conns) {
            if matches!(c.kind, ConnKind::Ball { .. }) {
                glyph(&mut out, c.origin, c.axis, &shape_of(&c.kind), false, false);
            }
        }
        if let Some(c) = self.selected.and_then(|i| self.draft.as_ref()?.connectors.get(i)) {
            for (origin, _) in placements(c) {
                glyph(&mut out, origin, DVec3::from(c.axis).normalize_or(DVec3::Y), &c.shape, false, true);
            }
        }
        // Detected and ticked, not added yet: magenta.
        let magenta = pack([255, 70, 230, 255]);
        for (c, on) in self.detected.iter().flatten() {
            if *on {
                let mut lines = Vec::new();
                glyph(&mut lines, DVec3::from(c.pos), DVec3::from(c.axis).normalize_or(DVec3::Y), &c.shape, false, false);
                out.extend(lines.into_iter().map(|(a, b, _)| (a, b, magenta)));
            }
        }
        out
    }
}

/// Parts this one might share its data with: the part a `~Moved to` alias points to, and parts of
/// the same mould by number (`3001p01` → `3001`, `32524a` → `32524b`) that have a data file. With
/// how many own connectors each has.
pub fn similar(lib: &Library, store: &PartDataStore, name: &PartName) -> Vec<(PartName, usize)> {
    let mut out: Vec<(PartName, usize)> = Vec::new();
    let mut push = |n: &PartName| {
        if n != name
            && !out.iter().any(|(x, _)| x == n)
            && let Some(d) = store.get(n)
        {
            out.push((n.clone(), d.connectors.len()));
        }
    };
    if let Some(target) = lib.entry(name).and_then(|e| e.moved_to.clone()) {
        push(&target);
    }
    let stem = name.stem().to_ascii_lowercase();
    let base: String = stem.chars().take_while(char::is_ascii_digit).collect();
    if base.len() >= 3 {
        let mut same: Vec<&PartName> = store
            .files()
            .map(|(n, _)| n)
            .filter(|n| {
                let s = n.stem().to_ascii_lowercase();
                s.starts_with(&base) && !s[base.len()..].starts_with(|c: char| c.is_ascii_digit())
            })
            .collect();
        same.sort_by_key(|n| n.to_string());
        for n in same {
            push(n);
        }
    }
    out
}

/// A connector's places: its position, or each cell of its grid (with the cell's index).
fn placements(c: &Connector) -> Vec<(DVec3, usize)> {
    let pos = DVec3::from(c.pos);
    let Some(g) = c.grid else { return vec![(pos, 0)] };
    let mut out = Vec::new();
    let half = |n: u32, step: f64| if g.centered { (f64::from(n) - 1.0) * step * 0.5 } else { 0.0 };
    for x in 0..g.count[0].max(1) {
        for y in 0..g.count[1].max(1) {
            for z in 0..g.count[2].max(1) {
                let off = DVec3::new(
                    f64::from(x) * g.step[0] - half(g.count[0], g.step[0]),
                    f64::from(y) * g.step[1] - half(g.count[1], g.step[1]),
                    f64::from(z) * g.step[2] - half(g.count[2], g.step[2]),
                );
                out.push((pos + off, out.len()));
            }
        }
    }
    out
}

/// A resolved connector's shape, for drawing.
fn shape_of(k: &ConnKind) -> Shape {
    match k {
        ConnKind::Cyl { gender, sections, caps, friction } => {
            Shape::Cyl { gender: *gender, sections: sections.clone(), caps: *caps, friction: *friction }
        }
        ConnKind::Stud { height } => Shape::Stud { height: *height },
        ConnKind::Ball { gender, radius } => Shape::Ball { gender: *gender, radius: *radius },
    }
}

fn pack(c: [u8; 4]) -> u32 {
    crate::view::pack(c)
}

/// The colour of a shape: male green, female blue, axle sections orange, studs white, balls
/// pink; dim when inherited, yellow when selected.
fn colour(shape: &Shape, axle: bool, dim: bool, selected: bool) -> u32 {
    let rgb = if selected {
        [255, 220, 40]
    } else {
        match shape {
            _ if axle => [255, 150, 40],
            Shape::Cyl { gender: Gender::Male, .. } => [80, 220, 110],
            Shape::Cyl { gender: Gender::Female, .. } => [80, 160, 255],
            Shape::Stud { .. } => [235, 235, 235],
            Shape::Ball { .. } => [240, 120, 200],
        }
    };
    let rgb = if dim && !selected { rgb.map(|v| (u32::from(v) * 65 / 100) as u8) } else { rgb };
    pack([rgb[0], rgb[1], rgb[2], 255])
}

/// Draws a connector: its axis, and a ring at each section boundary (sized to the section), a
/// stud's base and tip rings, or a ball's three great circles.
fn glyph(out: &mut Vec<(Vec3, Vec3, u32)>, origin: DVec3, axis: DVec3, shape: &Shape, dim: bool, selected: bool) {
    let (u, v) = {
        let u = axis.any_orthonormal_vector();
        (u, axis.cross(u))
    };
    let ring = |out: &mut Vec<(Vec3, Vec3, u32)>, c: DVec3, r: f64, col: u32| {
        let n = 20;
        for k in 0..n {
            let a = |k: usize| std::f64::consts::TAU * k as f64 / n as f64;
            let p = |t: f64| c + (u * t.cos() + v * t.sin()) * r;
            out.push((p(a(k)).as_vec3(), p(a(k + 1)).as_vec3(), col));
        }
    };
    match shape {
        Shape::Cyl { sections, .. } => {
            let mut t = 0.0;
            for s in sections {
                let col = colour(shape, s.kind == SecKind::Axle, dim, selected);
                let (a, b) = (origin + axis * t, origin + axis * (t + s.length));
                out.push((a.as_vec3(), b.as_vec3(), col));
                ring(out, a, s.radius, col);
                ring(out, b, s.radius, col);
                t += s.length;
            }
        }
        Shape::Stud { height } => {
            let col = colour(shape, false, dim, selected);
            out.push((origin.as_vec3(), (origin + axis * *height).as_vec3(), col));
            ring(out, origin, 6.0, col);
            ring(out, origin + axis * *height, 6.0, col);
        }
        Shape::Ball { radius, .. } => {
            let col = colour(shape, false, dim, selected);
            ring(out, origin, *radius, col);
            let mut w = |a: DVec3, b: DVec3| {
                for k in 0..20 {
                    let t0 = std::f64::consts::TAU * k as f64 / 20.0;
                    let t1 = std::f64::consts::TAU * (k + 1) as f64 / 20.0;
                    let p = |t: f64| origin + (a * t.cos() + b * t.sin()) * *radius;
                    out.push((p(t0).as_vec3(), p(t1).as_vec3(), col));
                }
            };
            w(axis, u);
            w(axis, v);
        }
    }
}

/// The parts of the open model that lack data.
pub fn list_pane(
    ui: &mut egui::Ui,
    ed: &mut PartEditor,
    lib: &Library,
    store: &PartDataStore,
    model: Option<&ModelView>,
    act: &mut Actions,
) {
    egui::ScrollArea::vertical().id_salt("part_list").auto_shrink([false, false]).show(ui, |ui| {
        let Some(m) = model else {
            ui.weak("Pick a part in the palette, or open a model to list the parts it has no data for.");
            return;
        };
        let missing = missing_in_model(m, lib);
        if missing.is_empty() {
            ui.weak(if m.model.conn.is_some() {
                "Every part of the open model has connector data and is attached."
            } else {
                "Finding the model's connections…"
            });
            return;
        }
        ui.strong("In the open model");
        ui.weak("No connector data (red) or attached to nothing (amber), most used first.");
        for (name, n, has_data) in missing {
            part_row(ui, ed, lib, store, &name, (n, has_data), act);
        }
    });
}

/// One part of the list: its number and description, how many times the model uses it and
/// whether it has data.
fn part_row(
    ui: &mut egui::Ui,
    ed: &PartEditor,
    lib: &Library,
    store: &PartDataStore,
    name: &PartName,
    (used, has_data): (usize, bool),
    act: &mut Actions,
) {
    let desc = lib.entry(name).map_or(String::new(), |e| e.description.split_whitespace().collect::<Vec<_>>().join(" "));
    let own = store.get(name).is_some();
    let col = if has_data { theme::P.warn } else { theme::P.error };
    let text = egui::RichText::new(format!("{} ×{used}  {desc}", name.stem())).color(col);
    let on = ed.part.as_ref() == Some(name);
    if ui.selectable_label(on, text).on_hover_text(if own { "Has its own data file" } else { "No data file of its own" }).clicked() {
        act.open = Some(name.clone());
    }
}

/// The open model's parts without connector data or attached to nothing: (part, uses, has data),
/// most used first.
pub fn missing_in_model(m: &ModelView, lib: &Library) -> Vec<(PartName, usize, bool)> {
    let Some(c) = &m.model.conn else { return Vec::new() };
    let mut joined = vec![false; c.parts.len()];
    for j in &c.graph.joints {
        joined[j.a as usize] = true;
        joined[j.b as usize] = true;
    }
    let mut by: std::collections::HashMap<PartName, (usize, bool)> = Default::default();
    for (pi, &inst) in c.inst_of.iter().enumerate() {
        let has = !c.parts[pi].data.conns.is_empty();
        if has && joined[pi] {
            continue;
        }
        let kb_mesh::MeshKey::Library(name) = &m.model.loaded.scene.instances[inst as usize].mesh else { continue };
        if lib.entry(name).is_none() {
            continue;
        }
        let e = by.entry(name.clone()).or_insert((0, has));
        e.0 += 1;
    }
    let mut v: Vec<_> = by.into_iter().map(|(n, (k, h))| (n, k, h)).collect();
    v.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.to_string().cmp(&b.0.to_string())));
    v
}

/// New connectors from the Add menu.
fn preset(kind: &str, n: usize) -> Connector {
    let round = |r, l| Section { kind: SecKind::Round, radius: r, length: l };
    let axle = |l| Section { kind: SecKind::Axle, radius: 6.0, length: l };
    let (id, shape) = match kind {
        "hole" => (
            "hole",
            Shape::Cyl {
                gender: Gender::Female,
                sections: vec![round(8.0, 2.0), round(6.0, 16.0), round(8.0, 2.0)],
                caps: (false, false),
                friction: false,
            },
        ),
        "axlehole" => {
            ("axlehole", Shape::Cyl { gender: Gender::Female, sections: vec![axle(20.0)], caps: (false, false), friction: false })
        }
        "pin" => ("pin", Shape::Cyl { gender: Gender::Male, sections: vec![round(6.0, 20.0)], caps: (false, false), friction: true }),
        "axle" => ("axle", Shape::Cyl { gender: Gender::Male, sections: vec![axle(20.0)], caps: (false, false), friction: false }),
        "bar" => ("bar", Shape::Cyl { gender: Gender::Male, sections: vec![round(4.0, 20.0)], caps: (false, false), friction: false }),
        "clip" => ("clip", Shape::Cyl { gender: Gender::Female, sections: vec![round(4.0, 8.0)], caps: (false, false), friction: true }),
        "stud" => ("stud", Shape::Stud { height: 4.0 }),
        _ => ("ball", Shape::Ball { gender: Gender::Male, radius: 8.0 }),
    };
    Connector {
        id: format!("{id}{n}").into(),
        pos: [0.0; 3],
        axis: [0.0, 1.0, 0.0],
        shape,
        grid: None,
        scale: Default::default(),
        gender_by_winding: false,
        group: None,
    }
}

/// The connector inspector: the part, its file, its own connectors (editable) and what it
/// inherits.
pub fn inspector_pane(ui: &mut egui::Ui, ed: &mut PartEditor, lib: &Library, store: &PartDataStore, act: &mut Actions) {
    let Some(name) = ed.part.clone() else {
        ui.weak("Pick a part in the palette, or use Edit connectors on a part selected in Build.");
        return;
    };
    let desc = lib.entry(&name).map_or(String::new(), |e| e.description.to_string());
    ui.heading(name.stem());
    ui.label(desc);
    let path = ed.file_path();
    let rel = path.as_ref().map_or("no data folder".to_string(), |p| {
        let s = p.to_string_lossy().replace('\\', "/");
        let rel = s.rfind("/data/").map_or(s.clone(), |i| s[i + 1..].to_string());
        // Saved in the AppData overlay rather than the shipped (or checkout's) data.
        if crate::conn_view::find_data_dir() == crate::conn_view::user_data_dir() { rel } else { format!("your {rel}") }
    });
    let state = match (&ed.saved, ed.dirty()) {
        (_, true) => "changed, not saved",
        (Some(_), false) => "saved",
        (None, false) => "no file of its own",
    };
    ui.weak(format!("{rel} · {state}"));
    if let Some(n) = &ed.note {
        ui.colored_label(theme::P.warn, n);
    }
    ui.horizontal(|ui| {
        if ui
            .add_enabled(ed.dirty() && ed.draft.is_some(), egui::Button::new("Save"))
            .on_hover_text("Write the file and use it at once")
            .clicked()
        {
            act.save = true;
        }
        if ui.add_enabled(ed.dirty(), egui::Button::new("Revert")).clicked() {
            ed.draft = ed.saved.clone();
            ed.selected = None;
            ed.view_stale = true;
        }
    });
    ui.separator();
    if ed.draft.is_none() {
        ui.weak("This part has no data file: what it has comes from the primitives it is drawn with.");
        if ui.button("Start a data file").clicked() {
            ed.draft = Some(PartData { provenance: Some("measured".into()), ..PartData::new() });
            ed.view_stale = true;
        }
    }
    let before = ed.draft.clone();
    if let Some(d) = &mut ed.draft {
        part_fields(ui, d);
        if !d.features.is_empty() {
            ui.weak(format!("{} feature(s) (gear teeth, motor outputs…): kept as they are, edit them in the file.", d.features.len()));
        }
        ui.separator();
        ui.horizontal(|ui| {
            ui.strong(format!("Own connectors ({})", d.connectors.len()));
            ui.menu_button("Add", |ui| {
                for (k, label) in [
                    ("hole", "Round hole (beam)"),
                    ("axlehole", "Axle hole"),
                    ("pin", "Pin"),
                    ("axle", "Axle"),
                    ("bar", "Bar (4 LDU)"),
                    ("clip", "Clip (grips a bar)"),
                    ("stud", "Stud"),
                    ("ball", "Ball"),
                ] {
                    if ui.button(label).clicked() {
                        d.connectors.push(preset(k, d.connectors.len()));
                        ed.selected = Some(d.connectors.len() - 1);
                        ui.close();
                    }
                }
            });
        });
        let mut remove = None;
        let mut duplicate = None;
        for i in 0..d.connectors.len() {
            let c = &mut d.connectors[i];
            let on = ed.selected == Some(i);
            let id = ui.make_persistent_id(("part_conn", i));
            let mut state = egui::collapsing_header::CollapsingState::load_with_default_open(ui.ctx(), id, false);
            if on {
                state.set_open(true);
            }
            state
                .show_header(ui, |ui| {
                    if ui.selectable_label(on, format!("{}  {}", c.id, kind_label(&c.shape))).clicked() {
                        ed.selected = if on { None } else { Some(i) };
                    }
                })
                .body(|ui| {
                    connector_fields(ui, c);
                    ui.horizontal(|ui| {
                        if ui.small_button("Duplicate").clicked() {
                            duplicate = Some(i);
                        }
                        if ui.small_button("Delete").clicked() {
                            remove = Some(i);
                        }
                    });
                });
        }
        if let Some(i) = duplicate {
            let mut c = d.connectors[i].clone();
            c.id = format!("{}b", c.id).into();
            d.connectors.insert(i + 1, c);
            ed.selected = Some(i + 1);
        }
        if let Some(i) = remove {
            d.connectors.remove(i);
            ed.selected = None;
        }
        let issues = kb_partdata::validate(&name, d, Some(lib));
        for issue in issues {
            let col = if matches!(issue.severity, kb_partdata::Severity::Error) { theme::P.error } else { theme::P.warn };
            ui.colored_label(col, issue.message);
        }
    }
    if ed.draft != before {
        ed.view_stale = true;
    }
    ui.separator();
    suggestions(ui, ed, lib, store);
    ui.separator();
    if store.ldcad().is_some() && ed.draft.as_ref().is_some_and(PartData::fixes_connectors) {
        if ui
            .button("Export for LDCad shadow library…")
            .on_hover_text(
                "Write this part's connectors that LDCad's data lacks as an LDCad shadow file (with a CHANGES.md saying what was \
                 added and what to check), to send to github.com/RolandMelkert/LDCadShadowLibrary. \
                 `cargo xtask shadow-giveback` does it for every hand fix.",
            )
            .clicked()
        {
            ed.give_back(lib, store);
        }
        ui.separator();
    }
    if let Some(l) = ed.ldcad_conns(lib, store) {
        ui.colored_label(theme::P.accent_hover, format!("From LDCad's shadow library ({} connectors)", l.conns.len())).on_hover_text(
            "This part has no hand fix of ours, so LDCad's connectors are used (github.com/RolandMelkert/LDCadShadowLibrary, \
             CC BY-SA 4.0). Copy them into our file to fix them.",
        );
        if ui
            .button("Copy into our file")
            .on_hover_text(
                "Make them this part's own connectors, to adjust and save (the file then carries LDCad's CC BY-SA 4.0 licence note)",
            )
            .clicked()
        {
            let d = ed.draft.get_or_insert_with(PartData::new);
            d.connectors = l
                .conns
                .iter()
                .enumerate()
                .map(|(i, c)| Connector {
                    id: if c.id.is_empty() { format!("conn{i}").into() } else { c.id.clone() },
                    pos: c.origin.to_array(),
                    axis: c.axis.to_array(),
                    shape: shape_of(&c.kind),
                    grid: None,
                    scale: Default::default(),
                    gender_by_winding: false,
                    group: None,
                })
                .collect();
            // What it inherits from our primitives is in these already.
            d.clear = kb_partdata::schema::Clear::All;
            d.provenance = Some("ldcad-shadow".into());
            let note = "Connectors from LDCad's shadow library (github.com/RolandMelkert/LDCadShadowLibrary), CC BY-SA 4.0.";
            d.notes = Some(match d.notes.take() {
                Some(n) if !n.contains("LDCad") => format!("{n} {note}"),
                Some(n) => n,
                None => note.to_string(),
            });
            ed.selected = None;
            ed.view_stale = true;
        }
        ui.separator();
    }
    if let Some(inh) = ed.inherited(lib, store) {
        ui.collapsing(format!("Inherited from its primitives ({})", inh.conns.len()), |ui| {
            for c in &inh.conns {
                let o = c.origin;
                ui.label(
                    egui::RichText::new(format!("{}  {}  at ({:.0}, {:.0}, {:.0})", c.id, kind_label(&shape_of(&c.kind)), o.x, o.y, o.z))
                        .small(),
                );
            }
        });
    }
}

/// Detect from geometry and Copy from a similar part.
fn suggestions(ui: &mut egui::Ui, ed: &mut PartEditor, lib: &Library, store: &PartDataStore) {
    let Some(name) = ed.part.clone() else { return };
    ui.strong("Suggestions");
    ui.horizontal_wrapped(|ui| {
        if ui
            .button("Detect from geometry")
            .on_hover_text("Holes, pins and bars drawn with plain cylinders (r 4, 6, 8) that the part has no connector for yet")
            .clicked()
        {
            ed.detected = Some(kb_partdata::detect::detect(lib, store, &name).into_iter().map(|c| (c, true)).collect());
            ed.view_stale = true;
        }
        if ui
            .button("Copy from a similar part")
            .on_hover_text(
                "Parts with a data file of the same mould: what a moved part points to, or the same number with another letter or print",
            )
            .clicked()
        {
            ed.similar = Some(similar(lib, store, &name));
        }
    });
    if let Some(found) = &mut ed.detected {
        if found.is_empty() {
            ui.weak("Nothing found that the part does not have.");
        } else {
            ui.weak("Magenta in the view while ticked:");
            let mut changed = false;
            for (c, on) in found.iter_mut() {
                let p = c.pos;
                changed |= ui.checkbox(on, format!("{}  at ({:.0}, {:.0}, {:.0})", kind_label(&c.shape), p[0], p[1], p[2])).changed();
            }
            if changed {
                ed.view_stale = true;
            }
            if ui.button("Add ticked").clicked() {
                let d = ed.draft.get_or_insert_with(|| PartData { provenance: Some("from-geometry".into()), ..PartData::new() });
                for (c, on) in found.drain(..) {
                    if on {
                        let n = d.connectors.len();
                        d.connectors.push(Connector { id: format!("conn{n}").into(), ..c });
                    }
                }
                ed.detected = None;
                ed.view_stale = true;
            }
        }
    }
    if let Some(list) = &ed.similar {
        if list.is_empty() {
            ui.weak("No similar part has a data file.");
        }
        let mut copy = None;
        for (n, k) in list {
            ui.horizontal(|ui| {
                let desc = lib.entry(n).map_or(String::new(), |e| e.description.split_whitespace().collect::<Vec<_>>().join(" "));
                if ui
                    .small_button("Copy")
                    .on_hover_text("Use its connectors, its features (gear teeth, motor outputs) and whether it takes studs, in place of this part's own")
                    .clicked()
                {
                    copy = Some(n.clone());
                }
                ui.label(format!("{}  {desc} ({k} connectors)", n.stem()));
            });
        }
        if let Some(n) = copy
            && let Some(src) = store.get(&n)
        {
            let d = ed.draft.get_or_insert_with(PartData::new);
            d.connectors = src.connectors.clone();
            d.features = src.features.clone();
            d.takes_studs = src.takes_studs;
            d.provenance = Some(format!("copied from {}", n.stem()).into());
            ed.similar = None;
            ed.selected = None;
            ed.view_stale = true;
        }
    }
}

fn kind_label(s: &Shape) -> String {
    match s {
        Shape::Cyl { gender, sections, .. } => {
            let axle = sections.iter().any(|x| x.kind == SecKind::Axle);
            let len: f64 = sections.iter().map(|x| x.length).sum();
            let what = match (gender, axle) {
                (Gender::Male, false) => "pin/bar",
                (Gender::Male, true) => "axle",
                (Gender::Female, false) => "round hole",
                (Gender::Female, true) => "axle hole",
            };
            format!("{what} {len:.0} LDU")
        }
        Shape::Stud { .. } => "stud".into(),
        Shape::Ball { gender: Gender::Male, .. } => "ball".into(),
        Shape::Ball { gender: Gender::Female, .. } => "ball socket".into(),
    }
}

/// The part-wide fields: whether it takes studs, how the data was found, notes.
fn part_fields(ui: &mut egui::Ui, d: &mut PartData) {
    egui::Grid::new("part_fields").num_columns(2).spacing([8.0, 4.0]).show(ui, |ui| {
        ui.label("Takes studs").on_hover_text(
            "Whether studs of other parts lock into this part (by default: parts with studs of their own, or without Technic connectors)",
        );
        egui::ComboBox::from_id_salt("takes_studs")
            .selected_text(match d.takes_studs {
                None => "Default",
                Some(true) => "Yes",
                Some(false) => "No",
            })
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut d.takes_studs, None, "Default");
                ui.selectable_value(&mut d.takes_studs, Some(true), "Yes");
                ui.selectable_value(&mut d.takes_studs, Some(false), "No");
            });
        ui.end_row();
        ui.label("Provenance");
        let mut p = d.provenance.as_deref().unwrap_or("").to_string();
        if ui.add(egui::TextEdit::singleline(&mut p).hint_text("measured, from-geometry…").desired_width(160.0)).changed() {
            d.provenance = (!p.trim().is_empty()).then(|| p.trim().into());
        }
        ui.end_row();
        ui.label("Notes");
        let mut n = d.notes.clone().unwrap_or_default();
        if ui.add(egui::TextEdit::multiline(&mut n).desired_rows(2).desired_width(220.0)).changed() {
            d.notes = (!n.trim().is_empty()).then(|| n.trim().to_string());
        }
        ui.end_row();
    });
}

/// One connector's fields: id, position, axis (with quick directions), shape and its sections,
/// and an optional grid.
fn connector_fields(ui: &mut egui::Ui, c: &mut Connector) {
    let vec3 = |ui: &mut egui::Ui, v: &mut [f64; 3], speed: f64| {
        for x in v.iter_mut() {
            ui.add(egui::DragValue::new(x).speed(speed).max_decimals(3));
        }
    };
    egui::Grid::new(ui.next_auto_id()).num_columns(2).spacing([8.0, 4.0]).show(ui, |ui| {
        ui.label("Id");
        let mut id = c.id.to_string();
        if ui.add(egui::TextEdit::singleline(&mut id).desired_width(120.0)).changed() {
            c.id = id.into();
        }
        ui.end_row();
        ui.label("Position").on_hover_text("LDU in the part's frame: a cylinder's start, a stud's base, a ball's centre");
        ui.horizontal(|ui| vec3(ui, &mut c.pos, 0.5));
        ui.end_row();
        ui.label("Axis").on_hover_text("The direction the sections run (a stud: towards its tip)");
        ui.vertical(|ui| {
            ui.horizontal(|ui| vec3(ui, &mut c.axis, 0.01));
            ui.horizontal(|ui| {
                for (label, a) in [
                    ("+X", [1.0, 0.0, 0.0]),
                    ("−X", [-1.0, 0.0, 0.0]),
                    ("+Y", [0.0, 1.0, 0.0]),
                    ("−Y", [0.0, -1.0, 0.0]),
                    ("+Z", [0.0, 0.0, 1.0]),
                    ("−Z", [0.0, 0.0, -1.0]),
                ] {
                    if ui.small_button(label).clicked() {
                        c.axis = a;
                    }
                }
            });
        });
        ui.end_row();
        ui.label("Shape");
        let current = match c.shape {
            Shape::Cyl { .. } => 0,
            Shape::Stud { .. } => 1,
            Shape::Ball { .. } => 2,
        };
        let mut pick = current;
        egui::ComboBox::from_id_salt(ui.next_auto_id()).selected_text(["Cylinder", "Stud", "Ball"][current]).show_ui(ui, |ui| {
            ui.selectable_value(&mut pick, 0, "Cylinder");
            ui.selectable_value(&mut pick, 1, "Stud");
            ui.selectable_value(&mut pick, 2, "Ball");
        });
        if pick != current {
            c.shape = match pick {
                0 => Shape::Cyl {
                    gender: Gender::Female,
                    sections: vec![Section { kind: SecKind::Round, radius: 6.0, length: 20.0 }],
                    caps: (false, false),
                    friction: false,
                },
                1 => Shape::Stud { height: 4.0 },
                _ => Shape::Ball { gender: Gender::Male, radius: 8.0 },
            };
        }
        ui.end_row();
    });
    match &mut c.shape {
        Shape::Cyl { gender, sections, caps, friction } => {
            ui.horizontal(|ui| {
                ui.radio_value(gender, Gender::Male, "Male");
                ui.radio_value(gender, Gender::Female, "Female");
                ui.checkbox(friction, "Friction");
            });
            ui.horizontal(|ui| {
                ui.checkbox(&mut caps.0, "Closed start");
                ui.checkbox(&mut caps.1, "Closed end");
            });
            ui.label("Sections, from the position along the axis:");
            let mut remove = None;
            for (k, s) in sections.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    egui::ComboBox::from_id_salt(ui.next_auto_id())
                        .width(70.0)
                        .selected_text(if s.kind == SecKind::Axle { "Axle" } else { "Round" })
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut s.kind, SecKind::Round, "Round");
                            ui.selectable_value(&mut s.kind, SecKind::Axle, "Axle");
                        });
                    ui.label("r");
                    ui.add(egui::DragValue::new(&mut s.radius).speed(0.1).range(0.0..=100.0));
                    ui.label("len");
                    ui.add(egui::DragValue::new(&mut s.length).speed(0.5).range(0.0..=1000.0));
                    if ui.small_button("×").clicked() {
                        remove = Some(k);
                    }
                });
            }
            if let Some(k) = remove {
                sections.remove(k);
            }
            if ui.small_button("+ Section").clicked() {
                let last = sections.last().copied().unwrap_or(Section { kind: SecKind::Round, radius: 6.0, length: 20.0 });
                sections.push(last);
            }
        }
        Shape::Stud { height } => {
            ui.horizontal(|ui| {
                ui.label("Height");
                ui.add(egui::DragValue::new(height).speed(0.1).range(0.0..=40.0));
            });
        }
        Shape::Ball { gender, radius } => {
            ui.horizontal(|ui| {
                ui.radio_value(gender, Gender::Male, "Ball");
                ui.radio_value(gender, Gender::Female, "Socket");
                ui.label("r");
                ui.add(egui::DragValue::new(radius).speed(0.1).range(0.0..=100.0));
            });
        }
    }
    let mut grid = c.grid.is_some();
    if ui
        .checkbox(&mut grid, "Repeat on a grid")
        .on_hover_text("Copies of the connector at regular steps along the part's X, Y and Z")
        .changed()
    {
        c.grid = grid.then_some(kb_partdata::schema::Grid { count: [2, 1, 1], step: [20.0, 0.0, 0.0], centered: false });
    }
    if let Some(g) = &mut c.grid {
        ui.horizontal(|ui| {
            ui.label("Count");
            for n in g.count.iter_mut() {
                ui.add(egui::DragValue::new(n).range(1..=64));
            }
        });
        ui.horizontal(|ui| {
            ui.label("Step");
            for s in g.step.iter_mut() {
                ui.add(egui::DragValue::new(s).speed(0.5));
            }
            ui.checkbox(&mut g.centered, "Centred");
        });
    }
}

/// The part's 3D view: orbit, pan, zoom; a click selects the own connector nearest it.
pub fn viewport_pane(ui: &mut egui::Ui, ed: &mut PartEditor, act: &mut Actions, ppp: f32) {
    let rect = ui.max_rect();
    let resp = ui.allocate_rect(rect, egui::Sense::click_and_drag());
    act.viewport = Some(kb_render::Viewport { x: rect.min.x * ppp, y: rect.min.y * ppp, w: rect.width() * ppp, h: rect.height() * ppp });
    let delta = resp.drag_delta();
    if let Some(how) = crate::camera_drag(ui, &resp) {
        match how {
            crate::CameraDrag::Orbit => ed.camera.orbit(delta.x, delta.y),
            crate::CameraDrag::Pan => ed.camera.pan(delta.x * ppp, delta.y * ppp, rect.height() * ppp),
        }
        act.camera_moved = true;
    }
    if resp.hovered() {
        let steps = ui.input(|i| crate::zoom_steps(i.smooth_scroll_delta, i.modifiers));
        if steps != 0.0 {
            ed.camera.zoom(steps);
            act.camera_moved = true;
        }
    }
    let vp = ed.camera.view_proj(rect.width() / rect.height().max(1.0));
    let screen = |p: DVec3| {
        let c = vp * p.as_vec3().extend(1.0);
        (c.w > 1e-6).then(|| rect.min + egui::vec2((c.x / c.w * 0.5 + 0.5) * rect.width(), (0.5 - c.y / c.w * 0.5) * rect.height()))
    };
    if resp.clicked()
        && let (Some(p), Some(d)) = (resp.interact_pointer_pos(), &ed.draft)
    {
        // The connector whose axis passes nearest the click (within 12 points).
        let mut best: Option<(usize, f32)> = None;
        for (i, c) in d.connectors.iter().enumerate() {
            let axis = DVec3::from(c.axis).normalize_or(DVec3::Y);
            let len = match &c.shape {
                Shape::Cyl { sections, .. } => sections.iter().map(|s| s.length).sum(),
                Shape::Stud { height } => *height,
                Shape::Ball { .. } => 0.0,
            };
            for (o, _) in placements(c) {
                let (Some(a), Some(b)) = (screen(o), screen(o + axis * len)) else { continue };
                let ab = b - a;
                let t = if ab.length_sq() > 0.0 { ((p - a).dot(ab) / ab.length_sq()).clamp(0.0, 1.0) } else { 0.0 };
                let dist = (a + ab * t - p).length();
                if dist < 12.0 && best.is_none_or(|(_, d)| dist < d) {
                    best = Some((i, dist));
                }
            }
        }
        ed.selected = best.map(|(i, _)| i);
        ed.view_stale = true;
    }
    // What the app makes of the part, then the selected connector's name by it, and the controls.
    let painter = ui.painter_at(rect);
    crate::connect_ui::draw_points(&painter, &ed.camera, rect, &ed.points, ed.step, resp.hover_pos());
    if let (Some(i), Some(d)) = (ed.selected, &ed.draft)
        && let Some(c) = d.connectors.get(i)
        && let Some(p) = screen(DVec3::from(c.pos))
    {
        painter.text(
            p + egui::vec2(8.0, -8.0),
            egui::Align2::LEFT_BOTTOM,
            c.id.as_str(),
            egui::FontId::proportional(13.0),
            theme::P.overlay_label,
        );
    }
    let hint = if ed.part.is_some() {
        "Amber: studs (solid) and anti-studs (dashed) · blue: pins and axles (solid) and holes (dashed) · a cross: axle\n\
         Pink: ball · yellow: being edited · left drag: orbit · right drag: pan · wheel: zoom · click a connector to edit it"
    } else {
        "Pick a part in the palette to see its connectors"
    };
    let galley = painter.layout_no_wrap(hint.into(), egui::FontId::proportional(12.5), theme::P.overlay_label);
    let pos = egui::pos2(rect.center().x - galley.size().x * 0.5, rect.bottom() - galley.size().y - 10.0);
    painter.rect_filled(egui::Rect::from_min_size(pos, galley.size()).expand(6.0), 4.0, theme::P.overlay_bg);
    painter.galley(pos, galley, theme::P.overlay_label);
}

/// The part's own renderer: one instance of its mesh, and the connector lines over it.
pub struct PartView {
    pub renderer: kb_render::Renderer,
    slot: kb_render::SlotId,
    shown: Option<PartName>,
}

impl std::fmt::Debug for PartView {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PartView").field("shown", &self.shown).finish()
    }
}

impl PartView {
    pub fn new(device: &kb_render::wgpu::Device, queue: &kb_render::wgpu::Queue, format: kb_render::wgpu::TextureFormat) -> Self {
        let mut renderer = kb_render::Renderer::new(device, queue, format);
        renderer.keep_no_copy();
        renderer.settings.ground = false;
        renderer.settings.forced_lod = Some(kb_mesh::Lod::Normal);
        renderer.settings.edge_min_px = 0.0;
        // Connectors inside the part (holes) are drawn through it.
        renderer.settings.debug_xray = true;
        let slot = renderer.create_slot();
        Self { renderer, slot, shown: None }
    }

    /// Brings the view up to date with the editor: the part's mesh (framed, when it changed) and
    /// the connector lines.
    pub fn sync(&mut self, ed: &mut PartEditor, lib: &Arc<Library>, cache: &kb_mesh::MeshCache, store: &PartDataStore) {
        if !ed.view_stale {
            return;
        }
        ed.view_stale = false;
        if self.shown != ed.part {
            self.shown = ed.part.clone();
            match &ed.part {
                Some(name) => match cache.get(lib, name, &kb_mesh::BakeSettings::default()) {
                    Some(mesh) => {
                        self.renderer.set_slot_lod(self.slot, kb_mesh::Lod::Normal, &mesh);
                        let (color, edge) = crate::view::colours_of(lib, kb_ldraw::ColorCode(71));
                        self.renderer.set_instances(&[kb_render::Instance {
                            slot: self.slot,
                            model: glam::Mat4::IDENTITY,
                            color,
                            edge,
                            pick: 0,
                            flags: 0,
                        }]);
                        let (c, r) = mesh.sphere;
                        ed.camera = OrbitCamera::default();
                        ed.camera.frame(Vec3::from(c), r.max(10.0) * 1.15);
                    }
                    None => {
                        self.renderer.set_instances(&[]);
                        ed.note = Some("The part's mesh could not be made.".into());
                    }
                },
                None => self.renderer.set_instances(&[]),
            }
        }
        let mut bounds = None;
        if let Some(name) = &ed.part
            && let Some(mesh) = cache.get(lib, name, &kb_mesh::BakeSettings::default())
        {
            bounds = Some((Vec3::from(mesh.bounds_min).as_dvec3(), Vec3::from(mesh.bounds_max).as_dvec3()));
        }
        ed.points = ed.effective(lib, store).map_or_else(Vec::new, |data| {
            let part = kb_connect::PartInst { xform: glam::DAffine3::IDENTITY, data, bounds };
            crate::connect_ui::one_family(kb_sim::connect::connectors_of(&[part], ed.step))
        });
        self.renderer.set_debug_lines(&ed.lines(lib, store));
    }
}

/// `git config user.name`, for the `!HISTORY` line of a give-back file.
fn git_user() -> Option<String> {
    let o = std::process::Command::new("git").args(["config", "user.name"]).output().ok()?;
    let s = String::from_utf8_lossy(&o.stdout).trim().to_string();
    (!s.is_empty()).then_some(s)
}

#[cfg(test)]
mod tests {
    /// Detect and Similar on real parts: `cargo test -p kb_app suggestions_live -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn suggestions_live() {
        let lib = crate::open_library(None).expect("library");
        let store = crate::load_store();
        for p in [
            "32001", "3709b", "3738", "15535", "42610", "6636", "60601", "53585", "2540", "4081b", "30374", "3957a", "48729b", "61252",
            "11090", "32123b", "3648a", "32198c", "80", "44302", "3650d",
        ] {
            let name = kb_ldraw::PartName::new(&format!("{p}.dat"));
            let found = kb_partdata::detect::detect(&lib, &store, &name);
            let sim = super::similar(&lib, &store, &name);
            println!(
                "{p:>7}: {} detected {:?}; similar {:?}",
                found.len(),
                found.iter().map(|c| (super::kind_label(&c.shape), c.pos)).collect::<Vec<_>>(),
                sim
            );
        }
    }
}
