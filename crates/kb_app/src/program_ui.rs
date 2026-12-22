//! The Program pane: a programmable hub's Pybricks program (help topic `hubs`). It sets up which
//! hub runs which `.py` file with what on its ports (the model's `0 !KINEBRICK PROGRAM` line,
//! written as one undo step), edits the program (saved beside the model), and runs it: Play,
//! Restart, and Restart on save so an edit takes effect while the model plays. The program's
//! output and its error, with the line it points at, show under the code.

use crate::help::HelpExt;
use crate::kit::{MenuItem, icon};
use crate::theme;
use crate::view::ModelView;
use egui::text::{LayoutJob, TextFormat};
use egui::{Color32, FontId};
use kb_editor::At;
use kb_hub::{Device, PORTS};
use kb_ldraw::{Library, Line, Meta};
use kb_sim::hubs::{HubInfo, HubState, PF, ProgramError, ProgramLine};
use std::path::{Path, PathBuf};
use std::time::SystemTime;

/// Rows of output under the code.
const OUTPUT_ROWS: f32 = 8.0;

/// Whether a part is a hub a program can run on, by its LDraw description: the Powered Up hub
/// (88009), the Technic hub (Control+), the Boost Move hub and the SPIKE hubs, not their pieces.
pub fn is_hub(description: &str) -> bool {
    const HUBS: [&str; 6] = [
        "Electric Powered Up Hub",
        "Electric Control+ Hub",
        "Electric Power Functions 2.0 Boost Move Hub",
        "Electric Power Functions 2.0 Hub",
        "Electric Powered Up 6 Port Hub",
        "Electric Powered Up 2 Port Hub",
    ];
    HUBS.iter()
        .any(|h| description.strip_prefix(h).is_some_and(|rest| rest.is_empty() || rest.starts_with(" with") || rest == " Body Assembly"))
}

/// The part line of instance `i` when it is a hub (its line in its own file).
pub fn hub_line(m: &ModelView, lib: &Library, i: usize) -> Option<At> {
    let inst = m.model.loaded.scene.instances.get(i)?;
    let kb_mesh::MeshKey::Library(name) = &inst.mesh else { return None };
    is_hub(&lib.entry(name)?.description).then_some(inst.origin)
}

/// The hub the selection is (one part), if it is one.
pub fn selected_hub(m: &ModelView, lib: &Library) -> Option<At> {
    if m.selection.len() != 1 {
        return None;
    }
    hub_line(m, lib, *m.selection.first()?)
}

/// *Program this hub…*, for the view's right-click menu.
pub fn menu_item(ui: &mut egui::Ui, hub: Option<At>, act: &mut Actions) {
    let Some(hub) = hub else { return };
    crate::kit::menu_sep(ui);
    if MenuItem::new("Program this hub…").icon(icon::CODE).show(ui).help("hubs").clicked() {
        act.open = Some(hub);
        ui.close();
    }
}

/// Write the hub's `PROGRAM` line: run `file` with these parts (their lines) on its ports.
#[derive(Debug, Clone)]
pub struct Setup {
    pub hub: At,
    pub file: String,
    pub ports: [Option<At>; PORTS],
    /// The Power Functions motor on each infrared output ([`kb_sim::hubs::pf_key`] order).
    pub pf: [Option<At>; PF],
}

#[derive(Debug, Default)]
pub struct Actions {
    pub setup: Option<Setup>,
    /// Take the hub's program off (its `PROGRAM` line).
    pub remove: Option<At>,
    /// Start the programs again from the beginning (the file was saved).
    pub restart: bool,
    /// Play or pause the model.
    pub play: bool,
    /// Open the pane on this hub (its part line).
    pub open: Option<At>,
}

/// The pane's state between frames.
#[derive(Debug)]
pub struct ProgramUi {
    /// The hub programmed (its part line) in this model.
    hub: Option<At>,
    model: Option<std::time::Instant>,
    revision: u64,
    /// The setup being drafted: the file name and each port's part.
    file: String,
    ports: [Option<At>; PORTS],
    pf: [Option<At>; PF],
    /// The program: where it is, its text, as saved, and when the file was last changed.
    path: Option<PathBuf>,
    text: String,
    saved: String,
    modified: Option<SystemTime>,
    pub restart_on_save: bool,
    /// The compiler's error on the last save.
    check: Option<ProgramError>,
    note: Option<String>,
    /// Which copy's output shows (a hub in a submodel placed more than once).
    copy: usize,
    /// Bring this line (1 = the first) into view and put the cursor there.
    goto: Option<u32>,
}

impl Default for ProgramUi {
    fn default() -> Self {
        Self {
            hub: None,
            model: None,
            revision: 0,
            file: String::new(),
            ports: [None; PORTS],
            pf: [None; PF],
            path: None,
            text: String::new(),
            saved: String::new(),
            modified: None,
            restart_on_save: true,
            check: None,
            note: None,
            copy: 0,
            goto: None,
        }
    }
}

/// What the model says of a hub: its id and its `PROGRAM` line.
struct Current {
    id: Option<String>,
    line: Option<ProgramLine>,
}

/// The `!KINEBRICK` text of line `at`, if it is one.
fn kinebrick(m: &ModelView, at: At) -> Option<&str> {
    match &m.model.editor.doc().entry(at)?.line {
        Line::Meta(Meta::Kinebrick(t)) => Some(t.as_str()),
        _ => None,
    }
}

fn current(m: &ModelView, hub: At) -> Current {
    let (d, f, l) = hub;
    // The id: an `ID` line above the part (with any `NOSNAP` between).
    let mut id = None;
    let mut k = l;
    while k > 0 {
        let Some(t) = kinebrick(m, (d, f, k - 1)) else { break };
        let mut w = t.split_whitespace();
        match w.next() {
            Some(x) if x.eq_ignore_ascii_case("ID") => {
                id = w.next().map(str::to_string);
                break;
            }
            Some(x) if x.eq_ignore_ascii_case("NOSNAP") => k -= 1,
            _ => break,
        }
    }
    let line = id.as_ref().and_then(|id| program_lines(m, (d, f)).into_iter().map(|(_, p)| p).find(|p| &p.hub == id));
    Current { id, line }
}

/// The `PROGRAM` lines of file (`d`, `f`), with where they are.
fn program_lines(m: &ModelView, (d, f): (u32, u32)) -> Vec<(At, ProgramLine)> {
    let n = m.model.editor.doc().file_len(d, f).unwrap_or(0);
    (0..n).filter_map(|l| Some(((d, f, l), ProgramLine::parse(kinebrick(m, (d, f, l))?)?))).collect()
}

/// The hub named `id` in a `PROGRAM` line (its part line), for a hub card's *Edit program*.
pub fn hub_by_id(m: &ModelView, id: &str) -> Option<At> {
    let doc = m.model.editor.doc();
    for (d, file) in doc.docs().iter().enumerate() {
        for f in 0..file.files.len() {
            let (d, f) = (d as u32, f as u32);
            if program_lines(m, (d, f)).iter().any(|(_, p)| p.hub == id) {
                return kb_editor::helpers::find_id(doc, d, f, id);
            }
        }
    }
    None
}

/// The kind of hub the part on line `hub` is, if the app knows its part.
fn hub_kind(m: &ModelView, hub: At) -> Option<kb_sim::hubs::HubKind> {
    let inst = m.model.loaded.scene.instances.iter().find(|i| i.origin == hub)?;
    let kb_mesh::MeshKey::Library(name) = &inst.mesh else { return None };
    kb_sim::hubs::HubKind::of_part(name.as_str())
}

/// A part a port can have: one in the hub's file that is a motor or a device a hub knows.
struct Candidate {
    at: At,
    label: String,
    device: Device,
}

fn candidates(m: &ModelView, lib: &Library, (d, f): (u32, u32)) -> Vec<Candidate> {
    let Some(conn) = &m.model.conn else { return Vec::new() };
    let mut out: Vec<Candidate> = Vec::new();
    for (i, inst) in m.model.loaded.scene.instances.iter().enumerate() {
        if (inst.origin.0, inst.origin.1) != (d, f) || out.iter().any(|c| c.at == inst.origin) {
            continue;
        }
        let Some(part) = conn.part_of.get(i).copied().flatten() else { continue };
        let motor = m.model.mech.as_ref().and_then(|mech| mech.motors.iter().find(|mm| mm.part == part));
        let device = if let Some(mm) = motor {
            Device::Motor(kb_sim::hubs::type_id(&mm.model))
        } else if let Some((id, _)) = kb_sim::hubs::device_of(conn, part)
            && kb_sim::hubs::Sense::of(id).is_some()
        {
            Device::Sensor(id)
        } else {
            continue;
        };
        let kb_mesh::MeshKey::Library(name) = &inst.mesh else { continue };
        let desc = lib.entry(name).map(|e| e.description.to_string()).unwrap_or_default();
        let label = format!("{} {}", name.stem(), short_name(&desc));
        let label = match id_of(m, inst.origin) {
            Some(id) => format!("{id}: {label}"),
            None => label,
        };
        out.push(Candidate { at: inst.origin, label, device });
    }
    out
}

/// A part's description without the family words every hub part shares ("Electric Power
/// Functions 2.0 Boost Color and Distance Sensor": "Color and Distance Sensor").
fn short_name(description: &str) -> String {
    let mut d = description.trim();
    for prefix in ["Electric ", "Power Functions 2.0 ", "Powered Up ", "Boost "] {
        d = d.strip_prefix(prefix).unwrap_or(d);
    }
    d.split_whitespace().collect::<Vec<_>>().join(" ")
}

/// Part line `at`'s id, if it has one.
fn id_of(m: &ModelView, at: At) -> Option<String> {
    current(m, at).id
}

/// Whether `name` will do as the program's file: a `.py` name, without spaces or folders.
fn file_ok(name: &str) -> bool {
    name.len() > 3 && name.ends_with(".py") && !name.contains(char::is_whitespace) && !name.contains(['/', '\\', '"'])
}

impl ProgramUi {
    /// Programs this hub (its part line).
    pub fn open(&mut self, hub: At) {
        if self.hub != Some(hub) {
            self.hub = Some(hub);
            self.revision = u64::MAX;
            self.path = None;
            self.copy = 0;
        }
    }

    /// The hub's line moved (lines were written above it).
    pub fn moved(&mut self, hub: At) {
        self.hub = Some(hub);
    }

    fn dirty(&self) -> bool {
        self.text != self.saved
    }

    /// Takes the setup from the model again when it changed.
    fn sync(&mut self, m: &ModelView) {
        if self.model != Some(m.started) {
            *self = Self { restart_on_save: self.restart_on_save, ..Self::default() };
            self.model = Some(m.started);
            return;
        }
        let Some(hub) = self.hub else { return };
        if self.revision == m.model.revision {
            return;
        }
        self.revision = m.model.revision;
        if !matches!(m.model.editor.doc().entry(hub).map(|e| &e.line), Some(Line::Ref { .. })) {
            self.hub = None;
            return;
        }
        let cur = current(m, hub);
        let (d, f, _) = hub;
        match cur.line {
            Some(l) => {
                self.file = l.file.clone();
                let doc = m.model.editor.doc();
                self.ports = std::array::from_fn(|i| l.ports[i].as_ref().and_then(|id| kb_editor::helpers::find_id(doc, d, f, id)));
                self.pf = std::array::from_fn(|i| l.pf[i].as_ref().and_then(|id| kb_editor::helpers::find_id(doc, d, f, id)));
            }
            None => {
                if !file_ok(&self.file) {
                    self.file = format!("{}.py", cur.id.as_deref().unwrap_or("hub"));
                }
            }
        }
    }

    /// Loads the program from its file when it is another file, or the file changed on disk
    /// (another editor) and nothing here is unsaved.
    fn load(&mut self, dir: Option<&Path>) {
        let path = dir.filter(|_| file_ok(&self.file)).map(|d| d.join(&self.file));
        let modified = path.as_ref().and_then(|p| std::fs::metadata(p).and_then(|md| md.modified()).ok());
        if path != self.path || (modified != self.modified && !self.dirty()) {
            let text = path.as_ref().and_then(|p| std::fs::read_to_string(p).ok()).unwrap_or_default().replace("\r\n", "\n");
            if path != self.path {
                self.check = None;
            }
            self.path = path;
            self.text = text.clone();
            self.saved = text;
            self.modified = modified;
        }
    }

    /// Writes the program; with a compiler at hand, checks it.
    fn save(&mut self, act: &mut Actions) {
        let Some(path) = self.path.clone() else { return };
        match std::fs::write(&path, &self.text) {
            Ok(()) => {
                self.saved = self.text.clone();
                self.modified = std::fs::metadata(&path).and_then(|md| md.modified()).ok();
                self.note = None;
                self.check = match kb_hub::mpy_cross().map(|_| kb_hub::package(&path)) {
                    Some(Err(e)) => Some(kb_sim::hubs::parse_error(&e)),
                    _ => None,
                };
                if self.restart_on_save {
                    act.restart = true;
                }
            }
            Err(e) => self.note = Some(format!("Could not save {}: {e}", path.display())),
        }
    }
}

/// The model file's folder, when it has been saved.
fn model_dir(m: &ModelView) -> Option<&Path> {
    let p = &m.model.loaded.path;
    p.is_file().then(|| p.parent()).flatten()
}

pub fn pane(ui: &mut egui::Ui, st: &mut ProgramUi, m: &ModelView, lib: &Library, act: &mut Actions) {
    st.sync(m);
    let hubs: Vec<(At, String)> = {
        let mut seen: Vec<(At, String)> = Vec::new();
        for i in 0..m.model.loaded.scene.instances.len() {
            if let Some(at) = hub_line(m, lib, i)
                && !seen.iter().any(|s| s.0 == at)
            {
                let name = match &m.model.loaded.scene.instances[i].mesh {
                    kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                    _ => String::new(),
                };
                let label = match id_of(m, at) {
                    Some(id) => format!("{id} ({name})"),
                    None => format!("Hub {name}"),
                };
                seen.push((at, label));
            }
        }
        seen
    };
    // The hub: picked here, or from the view's menu or a hub's card.
    ui.horizontal(|ui| {
        ui.label("Hub");
        let shown = st.hub.and_then(|h| hubs.iter().find(|x| x.0 == h)).map_or("Pick a hub", |x| x.1.as_str()).to_string();
        let mut pick = None;
        egui::ComboBox::from_id_salt("program_hub").selected_text(shown).show_ui(ui, |ui| {
            for (at, label) in &hubs {
                if ui.selectable_label(st.hub == Some(*at), label).clicked() {
                    pick = Some(*at);
                }
            }
        });
        if let Some(h) = pick {
            st.open(h);
            st.sync(m);
        }
        ui.add_space(4.0);
        ui.weak("?").on_hover_text("A hub runs a Pybricks program while the model plays").help("hubs");
    });
    let Some(hub) = st.hub else {
        ui.add_space(8.0);
        if hubs.is_empty() {
            ui.weak("The model has no hub. Add a Powered Up hub (88009), a Technic, Move or SPIKE hub, with motors and sensors, and program it here.");
        } else {
            ui.weak("Pick a hub above, or right-click a hub in the view › Program this hub…");
        }
        return;
    };
    let dir = model_dir(m).map(Path::to_path_buf);
    let cur = current(m, hub);
    let cands = candidates(m, lib, (hub.0, hub.1));
    // The ports the hub has (all six for a hub the app doesn't know).
    let kind = hub_kind(m, hub);
    let port_count = kind.map_or(PORTS, kb_sim::hubs::HubKind::ports);

    // The setup: the file and what is on each port.
    egui::CollapsingHeader::new("Setup").id_salt("program_setup").default_open(cur.line.is_none()).show(ui, |ui| {
        egui::Grid::new("program_ports").num_columns(2).spacing([8.0, 4.0]).show(ui, |ui| {
            ui.label("Program");
            ui.add(egui::TextEdit::singleline(&mut st.file).desired_width(160.0).hint_text("name.py"));
            ui.end_row();
            for p in 0..port_count {
                ui.label(format!("Port {}", (b'A' + p as u8) as char));
                let shown = st.ports[p].and_then(|a| cands.iter().find(|c| c.at == a)).map_or("Nothing", |c| c.label.as_str());
                egui::ComboBox::from_id_salt(("program_port", p)).width(220.0).selected_text(shown).show_ui(ui, |ui| {
                    if ui.selectable_label(st.ports[p].is_none(), "Nothing").clicked() {
                        st.ports[p] = None;
                    }
                    for c in &cands {
                        let taken = st.ports.iter().enumerate().any(|(q, a)| q != p && *a == Some(c.at));
                        if ui.add_enabled(!taken, egui::Button::selectable(st.ports[p] == Some(c.at), &c.label)).clicked() {
                            st.ports[p] = Some(c.at);
                        }
                    }
                });
                ui.end_row();
            }
        });
        if cands.is_empty() {
            ui.weak("No motor, sensor or light beside this hub (in its file) yet.");
        }
        // Power Functions motors, once a Colour and Distance Sensor is on a port to send infrared.
        let ir = st.ports[..port_count]
            .iter()
            .flatten()
            .any(|a| cands.iter().any(|c| c.at == *a && c.device == Device::Sensor(kb_hub::COLOR_DISTANCE_SENSOR)));
        if ir {
            egui::CollapsingHeader::new("Power Functions motors")
                .id_salt("program_pf")
                .default_open(st.pf.iter().any(Option::is_some))
                .show(ui, |ui| {
                    ui.weak(
                        "Motors the Colour and Distance Sensor drives over infrared: PFMotor(sensor, channel, Color.RED or Color.BLUE).",
                    );
                    egui::Grid::new("program_pf_grid").num_columns(2).spacing([8.0, 4.0]).show(ui, |ui| {
                        for i in 0..PF {
                            ui.label(format!("Channel {} {}", i / 2 + 1, if i.is_multiple_of(2) { "red" } else { "blue" }));
                            let shown = st.pf[i].and_then(|a| cands.iter().find(|c| c.at == a)).map_or("Nothing", |c| c.label.as_str());
                            egui::ComboBox::from_id_salt(("program_pf", i)).width(180.0).selected_text(shown).show_ui(ui, |ui| {
                                if ui.selectable_label(st.pf[i].is_none(), "Nothing").clicked() {
                                    st.pf[i] = None;
                                }
                                for c in cands.iter().filter(|c| matches!(c.device, Device::Motor(_))) {
                                    let taken =
                                        st.ports.contains(&Some(c.at)) || st.pf.iter().enumerate().any(|(q, a)| q != i && *a == Some(c.at));
                                    if ui.add_enabled(!taken, egui::Button::selectable(st.pf[i] == Some(c.at), &c.label)).clicked() {
                                        st.pf[i] = Some(c.at);
                                    }
                                }
                            });
                            ui.end_row();
                        }
                    });
                });
        }
        let doc = m.model.editor.doc();
        let same = cur.line.as_ref().is_some_and(|l| {
            l.file == st.file
                && (0..PORTS).all(|i| l.ports[i].as_ref().and_then(|id| kb_editor::helpers::find_id(doc, hub.0, hub.1, id)) == st.ports[i])
                && (0..PF).all(|i| l.pf[i].as_ref().and_then(|id| kb_editor::helpers::find_id(doc, hub.0, hub.1, id)) == st.pf[i])
        });
        ui.horizontal(|ui| {
            let why = if dir.is_none() {
                Some("Save the model first: the program is a file beside it")
            } else if !file_ok(&st.file) {
                Some("The program's name ends in .py, without spaces")
            } else {
                None
            };
            let label = if cur.line.is_some() { "Apply" } else { "Give it this program" };
            let b = ui.add_enabled(why.is_none() && !same, egui::Button::new(label));
            let b = match why {
                Some(w) => b.on_disabled_hover_text(w),
                None => b.on_hover_text("Writes the hub's PROGRAM line in the model (one undo step)"),
            };
            if b.help("hubs").clicked() {
                act.setup = Some(Setup { hub, file: st.file.clone(), ports: st.ports, pf: st.pf });
            }
            if cur.line.is_some() && ui.button("Remove").on_hover_text("Takes the program off the hub; its file stays").clicked() {
                act.remove = Some(hub);
            }
        });
    });

    st.load(dir.as_deref());
    let info: Vec<HubInfo> = match (&m.model.hubs, &cur.id) {
        (Some(h), Some(id)) => h.info().into_iter().filter(|i| &i.hub == id).collect(),
        _ => Vec::new(),
    };
    if st.copy >= info.len() {
        st.copy = 0;
    }
    let playing = m.model.playing;

    // Run, restart and save.
    ui.horizontal(|ui| {
        let (i, t) = if playing { (icon::STOP, "Pause") } else { (icon::PLAY, "Play") };
        if ui.button(format!("{i} {t}")).on_hover_text("Plays the model: its hubs run their programs (Space)").clicked() {
            act.play = true;
        }
        if ui.button(format!("{} Restart", icon::UNDO)).on_hover_text("Starts the programs again from the beginning").clicked() {
            act.restart = true;
        }
        let save = ui
            .add_enabled(st.path.is_some() && st.dirty(), egui::Button::new(format!("{} Save", icon::FLOPPY_DISK)))
            .on_hover_text("Saves the program beside the model (Ctrl+S in the code)");
        if save.clicked() {
            st.save(act);
        }
        ui.checkbox(&mut st.restart_on_save, "Restart on save")
            .on_hover_text("Saving the program starts it again, so the change takes effect while the model plays");
    });
    if let Some(n) = &st.note {
        ui.colored_label(theme::P.error, n);
    }
    let Some(path) = st.path.clone() else {
        ui.weak("The program shows here once the hub has one (Setup).");
        return;
    };
    if !path.exists() {
        ui.horizontal(|ui| {
            ui.weak(format!("{} doesn't exist yet.", st.file));
            if ui
                .button(format!("{} Start from a template", icon::FILE_PLUS))
                .on_hover_text("A program that sets up what is on the ports")
                .clicked()
            {
                let devices: [Device; PORTS] =
                    std::array::from_fn(|i| st.ports[i].and_then(|a| cands.iter().find(|c| c.at == a)).map_or(Device::None, |c| c.device));
                st.text = kb_hub::template_for(&devices, kind.map(kb_sim::hubs::HubKind::class));
                st.save(act);
            }
        });
        return;
    }

    // The error to show: the last save's (the compiler's) or the running copy's.
    let error = st.check.clone().or_else(|| info.get(st.copy).and_then(|i| i.error.clone()));
    let error_line = error.as_ref().filter(|e| e.file.as_deref().is_none_or(|f| f == st.file)).and_then(|e| e.line);

    // The code, with its line numbers, over the output.
    let out_h = ui.text_style_height(&egui::TextStyle::Monospace) * OUTPUT_ROWS + 40.0;
    let code_h = (ui.available_height() - out_h).max(120.0);
    let id = ui.make_persistent_id("program_text");
    let focused = ui.memory(|mem| mem.has_focus(id));
    if focused && ui.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND, egui::Key::S)) {
        st.save(act);
    }
    let font = FontId::monospace(12.5);
    let mut layouter = |ui: &egui::Ui, text: &dyn egui::TextBuffer, _wrap: f32| {
        let mut job = highlight(text.as_str(), &font, error_line);
        job.wrap.max_width = f32::INFINITY;
        ui.fonts_mut(|f| f.layout_job(job))
    };
    egui::ScrollArea::both().id_salt("program_scroll").max_height(code_h).auto_shrink([false, false]).show(ui, |ui| {
        ui.horizontal_top(|ui| {
            // The line numbers, painted beside each row of the code once it is laid out.
            let digits = st.text.split('\n').count().to_string().len().max(2) as f32;
            let gutter_w = ui.fonts_mut(|f| f.glyph_width(&font, '0')) * (digits + 1.0);
            let (gutter, _) = ui.allocate_exact_size(egui::vec2(gutter_w, 0.0), egui::Sense::hover());
            let out = egui::TextEdit::multiline(&mut st.text)
                .id(id)
                .code_editor()
                .desired_width(f32::INFINITY)
                .desired_rows(12)
                .lock_focus(true)
                .layouter(&mut layouter)
                .show(ui);
            let painter = ui.painter();
            let mut line = 1;
            for (k, row) in out.galley.rows.iter().enumerate() {
                // A row that follows a line break starts a new line (no wrapping here).
                if k > 0 && !out.galley.rows[k - 1].ends_with_newline {
                    continue;
                }
                let y = out.galley_pos.y + row.rect().min.y;
                let colour = if error_line == Some(line) { theme::P.error } else { theme::P.text_faint };
                painter.text(egui::pos2(gutter.right() - 4.0, y), egui::Align2::RIGHT_TOP, line.to_string(), font.clone(), colour);
                line += 1;
            }
            if let Some(line) = st.goto.take() {
                let row = (line as usize).saturating_sub(1);
                if let Some(r) = out.galley.rows.get(row) {
                    let r = r.rect().translate(out.galley_pos.to_vec2());
                    ui.scroll_to_rect(egui::Rect::from_min_max(r.min, egui::pos2(r.min.x, r.max.y)), Some(egui::Align::Center));
                }
                let at: usize = st.text.split('\n').take(row).map(|l| l.chars().count() + 1).sum();
                let mut state = out.state;
                state.cursor.set_char_range(Some(egui::text::CCursorRange::one(egui::text::CCursor::new(at))));
                state.store(ui.ctx(), id);
                ui.memory_mut(|mem| mem.request_focus(id));
            }
        });
    });

    // What it printed, and its error.
    ui.separator();
    ui.horizontal(|ui| {
        if info.len() > 1 {
            egui::ComboBox::from_id_salt("program_copy").selected_text(&info[st.copy].name).show_ui(ui, |ui| {
                for (k, h) in info.iter().enumerate() {
                    ui.selectable_value(&mut st.copy, k, &h.name);
                }
            });
        }
        let (state, colour) = match info.get(st.copy).map(|i| &i.state) {
            None if cur.line.is_none() => ("Not set up yet".to_string(), theme::P.text_weak),
            None => ("Starts when the model plays".to_string(), theme::P.text_weak),
            Some(HubState::Waiting) => ("Starts when the model plays".to_string(), theme::P.text_weak),
            Some(HubState::Running(s)) => (format!("Running, {s:.1} s"), theme::P.accent),
            Some(HubState::Ended) => ("The program ended".to_string(), theme::P.text_weak),
            Some(HubState::Failed(_)) => ("Could not start".to_string(), theme::P.error),
        };
        ui.colored_label(colour, state);
        if st.dirty() {
            ui.colored_label(theme::P.warn, "Unsaved: the hub runs the saved program");
        }
    });
    if let Some(e) = &error {
        let at = match (&e.file, e.line) {
            (Some(f), Some(l)) if *f != st.file => format!("{f}, line {l}: "),
            (_, Some(l)) => format!("Line {l}: "),
            _ => String::new(),
        };
        let resp = ui.add(
            egui::Label::new(egui::RichText::new(format!("{at}{}", e.message)).color(theme::P.error).monospace())
                .sense(egui::Sense::click()),
        );
        if let Some(l) = error_line
            && resp.on_hover_text("Go to the line").clicked()
        {
            st.goto = Some(l);
        }
    }
    egui::ScrollArea::vertical().id_salt("program_output").stick_to_bottom(true).auto_shrink([false, false]).show(ui, |ui| {
        let lines = info.get(st.copy).map(|i| i.recent.as_slice()).unwrap_or_default();
        if lines.is_empty() {
            ui.weak("What the program prints (print) shows here.");
        }
        for l in lines {
            ui.label(egui::RichText::new(l).monospace().size(12.0));
        }
    });
}

/// The `PROGRAM` lines of file (`d`, `f`) of `doc` naming hub `id`.
fn lines_for(doc: &kb_editor::EditDoc, (d, f): (u32, u32), id: &str) -> Vec<u32> {
    let n = doc.file_len(d, f).unwrap_or(0);
    (0..n)
        .filter(|&l| match doc.entry((d, f, l)).map(|e| &e.line) {
            Some(Line::Meta(Meta::Kinebrick(t))) => ProgramLine::parse(t).is_some_and(|p| p.hub == id),
            _ => false,
        })
        .collect()
}

/// Writes setup `s` in the model: ids for the hub and its ports' parts where they have none, and
/// the hub's `PROGRAM` line (above its id, in place of the one it had). Returns the hub's part
/// line as it is after.
pub fn write_setup(tx: &mut kb_editor::Tx, s: &Setup) -> Result<At, kb_editor::EditError> {
    use kb_editor::helpers;
    let (d, f, _) = s.hub;
    // Ids from the bottom line up: an id line written lower down leaves the lines above in place.
    let mut parts: Vec<At> = std::iter::once(s.hub).chain(s.ports.iter().chain(&s.pf).flatten().copied()).collect();
    parts.sort_unstable_by(|a, b| b.cmp(a));
    parts.dedup();
    let mut ids = std::collections::HashMap::new();
    for at in parts {
        let (id, _) = helpers::ensure_id(tx, at)?;
        ids.insert(at, id.to_string());
    }
    let hub_id = ids[&s.hub].clone();
    let line = ProgramLine {
        hub: hub_id.clone(),
        file: s.file.clone(),
        ports: std::array::from_fn(|i| s.ports[i].and_then(|a| ids.get(&a).cloned())),
        pf: std::array::from_fn(|i| s.pf[i].and_then(|a| ids.get(&a).cloned())),
    };
    for l in lines_for(tx.doc(), (d, f), &hub_id).into_iter().rev() {
        tx.remove((d, f, l), 1)?;
    }
    let at = helpers::find_id(tx.doc(), d, f, &hub_id).ok_or_else(|| kb_editor::EditError::Helper(format!("no part {hub_id}")))?;
    // Above the hub's id line (and any `NOSNAP` with it).
    let mut top = at.2;
    while top > 0 {
        let word = match tx.doc().entry((d, f, top - 1)).map(|e| &e.line) {
            Some(Line::Meta(Meta::Kinebrick(t))) => t.split_whitespace().next().unwrap_or("").to_ascii_uppercase(),
            _ => String::new(),
        };
        if word != "ID" && word != "NOSNAP" {
            break;
        }
        top -= 1;
    }
    tx.insert((d, f, top), [line.to_line()])?;
    Ok((d, f, at.2 + 1))
}

/// Takes hub `hub`'s `PROGRAM` line out (its ids stay). Returns the hub's part line after.
pub fn remove_program(tx: &mut kb_editor::Tx, hub: At) -> Result<At, kb_editor::EditError> {
    let (d, f, l) = hub;
    let doc = tx.doc();
    let id = {
        let mut k = l;
        let mut id = None;
        while k > 0 {
            match doc.entry((d, f, k - 1)).map(|e| &e.line) {
                Some(Line::Meta(Meta::Kinebrick(t))) => {
                    let mut w = t.split_whitespace();
                    match w.next().map(str::to_ascii_uppercase).as_deref() {
                        Some("ID") => {
                            id = w.next().map(str::to_string);
                            break;
                        }
                        Some("NOSNAP") => k -= 1,
                        _ => break,
                    }
                }
                _ => break,
            }
        }
        id
    };
    let Some(id) = id else { return Ok(hub) };
    let gone = lines_for(doc, (d, f), &id);
    let above = gone.iter().filter(|&&x| x < l).count() as u32;
    for x in gone.into_iter().rev() {
        tx.remove((d, f, x), 1)?;
    }
    Ok((d, f, l - above))
}

const KEYWORDS: [&str; 35] = [
    "False", "None", "True", "and", "as", "assert", "async", "await", "break", "class", "continue", "def", "del", "elif", "else", "except",
    "finally", "for", "from", "global", "if", "import", "in", "is", "lambda", "nonlocal", "not", "or", "pass", "raise", "return", "try",
    "while", "with", "yield",
];

/// Python, coloured: keywords, strings, numbers and comments; the error's line marked.
fn highlight(text: &str, font: &FontId, error_line: Option<u32>) -> LayoutJob {
    let p = &theme::P;
    let mut job = LayoutJob::default();
    for (i, line) in text.split('\n').enumerate() {
        let background = if error_line == Some(i as u32 + 1) { p.error.gamma_multiply(0.25) } else { Color32::TRANSPARENT };
        let mut put = |s: &str, color: Color32| {
            job.append(s, 0.0, TextFormat { font_id: font.clone(), color, background, ..Default::default() });
        };
        if i > 0 {
            put("\n", p.text);
        }
        let b = line.as_bytes();
        let mut k = 0;
        while k < b.len() {
            let c = b[k];
            let start = k;
            if c == b'#' {
                put(&line[k..], p.text_faint);
                break;
            } else if c == b'"' || c == b'\'' {
                k += 1;
                while k < b.len() && b[k] != c {
                    k += if b[k] == b'\\' { 2 } else { 1 };
                }
                k = (k + 1).min(b.len());
                while !line.is_char_boundary(k) {
                    k += 1;
                }
                put(&line[start..k], p.ok);
            } else if c.is_ascii_digit() {
                while k < b.len() && (b[k].is_ascii_alphanumeric() || b[k] == b'.' || b[k] == b'_') {
                    k += 1;
                }
                put(&line[start..k], p.warn);
            } else if c.is_ascii_alphabetic() || c == b'_' {
                while k < b.len() && (b[k].is_ascii_alphanumeric() || b[k] == b'_') {
                    k += 1;
                }
                let w = &line[start..k];
                let colour = if KEYWORDS.contains(&w) {
                    p.accent
                } else if line[k..].starts_with('(') {
                    p.accent_hover
                } else {
                    p.text
                };
                put(w, colour);
            } else {
                // Up to the next character that starts a token (multi-byte characters stay whole).
                k += 1;
                while k < b.len() && !line.is_char_boundary(k) {
                    k += 1;
                }
                put(&line[start..k], p.text);
            }
        }
    }
    job
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hubs_are_the_whole_hubs_not_their_pieces() {
        assert!(is_hub("Electric Powered Up Hub"));
        assert!(is_hub("Electric Control+ Hub"));
        assert!(is_hub("Electric Powered Up 6 Port Hub with Yellow Bottom"));
        assert!(is_hub("Electric Power Functions 2.0 Boost Move Hub"));
        assert!(!is_hub("Electric Powered Up Hub Lid"));
        assert!(!is_hub("Electric Power Functions 2.0 Boost Move Hub Case"));
        assert!(!is_hub("Electric Powered Up Angular Motor Drive Hub"));
        assert!(!is_hub("Technic Large Wheel Hub"));
    }

    #[test]
    fn a_part_is_named_without_its_family_words() {
        assert_eq!(short_name("Electric Power Functions 2.0 Boost Color and Distance Sensor"), "Color and Distance Sensor");
        assert_eq!(short_name("Electric Power Functions 2.0 Medium Motor"), "Medium Motor");
    }

    #[test]
    fn highlighting_keeps_the_text() {
        let src = "from x import y  # note\nd = eye.distance()\nprint(\"é\", 3.5, 'a\\'b')\n";
        let job = highlight(src, &FontId::monospace(12.0), Some(2));
        assert_eq!(job.text, src);
    }

    #[test]
    fn a_program_file_is_a_py_name_without_spaces() {
        assert!(file_ok("acc.py"));
        assert!(!file_ok("my acc.py") && !file_ok("acc.txt") && !file_ok("../acc.py") && !file_ok(".py"));
    }
}
