//! Tabs: several models open in one window. The model in front lives in [`App`]'s own fields, as
//! when there was only one; the others wait in [`Parked`], each with everything that belongs to it
//! (its renderer, camera, recovery copy, what its panes were showing). Going to another tab swaps
//! the two, so nothing is loaded again. Only the model in front is stepped: the others stand still
//! until they are shown.

use crate::kit::{IconBtn, icon};
use crate::view::ModelView;
use crate::{App, autosave, gizmo, theme};
use kb_render::{OrbitCamera, Renderer, wgpu};
use kb_sim::loader::Loader;
use std::collections::BTreeSet;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

/// The tab in front, for [`id`].
static IN_FRONT: AtomicU64 = AtomicU64::new(0);

/// An egui id of the tab in front: what a pane keeps by it (a number half typed, a drag, a text's
/// undo) stays with that tab's model.
pub fn id(name: impl std::hash::Hash + std::fmt::Debug) -> egui::Id {
    egui::Id::unique(("tab", IN_FRONT.load(Ordering::Relaxed), name))
}

/// A tab as the tab row shows it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TabInfo {
    pub id: u64,
    pub name: String,
    /// Its file (`None`: never saved).
    pub path: Option<PathBuf>,
    pub unsaved: bool,
    pub front: bool,
}

struct Slot {
    id: u64,
    /// Told apart from other new models: "Untitled", "Untitled 2"…
    number: usize,
    /// `None`: the tab in front.
    parked: Option<Box<Parked>>,
}

pub struct Tabs {
    slots: Vec<Slot>,
    front: usize,
    next_id: u64,
    /// Files of the model in front that another tab has written since it was read.
    outdated: BTreeSet<PathBuf>,
}

impl Default for Tabs {
    fn default() -> Self {
        Self { slots: vec![Slot { id: 0, number: 1, parked: None }], front: 0, next_id: 1, outdated: BTreeSet::new() }
    }
}

/// The smallest number no other new model has.
fn free_number(used: impl Iterator<Item = usize>) -> usize {
    let used: BTreeSet<usize> = used.collect();
    (1..).find(|n| !used.contains(n)).unwrap_or(1)
}

/// The tab in front once tab `closed` of `len` is gone: the same one, or the one that takes the
/// closed one's place (the last one when it was the last).
fn front_after_close(front: usize, closed: usize, len: usize) -> usize {
    if closed < front || (closed == front && closed + 1 == len) { front.saturating_sub(1) } else { front }
}

/// Whether two paths are the same file (links and `..` resolved where the files exist).
fn same_file(a: &Path, b: &Path) -> bool {
    a == b || matches!((a.canonicalize(), b.canonicalize()), (Ok(a), Ok(b)) if a == b)
}

impl Tabs {
    /// The models not in front go on with another graphics device ([`Renderer::move_to`]).
    pub fn move_to(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, format: wgpu::TextureFormat) {
        for p in self.slots.iter_mut().filter_map(|s| s.parked.as_mut()) {
            p.renderer.move_to(device, queue, format);
        }
    }
}

/// A model that is not in front, with all that is its own.
struct Parked {
    renderer: Renderer,
    model: Option<ModelView>,
    loader: Option<Loader>,
    opening: Option<PathBuf>,
    reopen_view: Option<bool>,
    model_started: Instant,
    autosave: Option<autosave::Autosave>,
    diff_before: Option<PathBuf>,
    mpd_asked: Option<PathBuf>,
    snap_report: Option<crate::SnapBefore>,
    camera: OrbitCamera,
    camera_touched: bool,
    camera_head: Option<f64>,
    follow: Option<crate::follow_cam::Follow>,
    world_set: Option<String>,
    applied_overlay: Option<(crate::conn_view::OverlayOptions, bool, bool)>,
    links_xray: Option<bool>,
    links_sel: BTreeSet<usize>,
    slip_tinted: Vec<usize>,
    air_tinted: Vec<usize>,
    motion_shown: bool,
    tool: gizmo::Tool,
    drive_mode: bool,
    drive_was: bool,
    auto_run: bool,
    ball_ui: crate::BallUi,
    timeline_ui: crate::timeline_ui::State,
    parts_ui: crate::parts_ui::PartsUi,
    source_ui: crate::source_ui::SourceUi,
    program_ui: crate::program_ui::ProgramUi,
    outdated: BTreeSet<PathBuf>,
    /// To be read again when it is shown: the library, or a file it shares with another tab, changed.
    reload: bool,
    /// The part data, or how versions are compared, changed: brought up to date when it is shown.
    part_data: bool,
    compare: bool,
    /// Its ball run was going when it left the front: it goes on when shown.
    balls_on: bool,
}

impl Parked {
    /// A tab with nothing in it yet.
    fn empty(renderer: Renderer) -> Self {
        Self {
            renderer,
            model: None,
            loader: None,
            opening: None,
            reopen_view: None,
            model_started: Instant::now(),
            autosave: None,
            diff_before: None,
            mpd_asked: None,
            snap_report: None,
            camera: OrbitCamera::default(),
            camera_touched: false,
            camera_head: None,
            follow: None,
            world_set: None,
            applied_overlay: None,
            links_xray: None,
            links_sel: BTreeSet::new(),
            slip_tinted: Vec::new(),
            air_tinted: Vec::new(),
            motion_shown: false,
            tool: gizmo::Tool::default(),
            drive_mode: false,
            drive_was: false,
            auto_run: false,
            ball_ui: Default::default(),
            timeline_ui: Default::default(),
            parts_ui: Default::default(),
            source_ui: Default::default(),
            program_ui: Default::default(),
            outdated: BTreeSet::new(),
            reload: false,
            part_data: false,
            compare: false,
            balls_on: false,
        }
    }

    /// Trades places with the model in front.
    fn swap(&mut self, app: &mut App) {
        use std::mem::swap;
        if let Some(g) = &mut app.gfx {
            swap(&mut self.renderer, &mut g.renderer);
        }
        swap(&mut self.model, &mut app.model);
        swap(&mut self.loader, &mut app.loader);
        swap(&mut self.opening, &mut app.opening);
        swap(&mut self.reopen_view, &mut app.reopen_view);
        swap(&mut self.model_started, &mut app.model_started);
        swap(&mut self.autosave, &mut app.autosave);
        swap(&mut self.diff_before, &mut app.diff_before);
        swap(&mut self.mpd_asked, &mut app.mpd_asked);
        swap(&mut self.snap_report, &mut app.snap_report);
        swap(&mut self.camera, &mut app.camera);
        swap(&mut self.camera_touched, &mut app.camera_touched);
        swap(&mut self.camera_head, &mut app.camera_head);
        swap(&mut self.follow, &mut app.follow);
        swap(&mut self.world_set, &mut app.world_set);
        swap(&mut self.applied_overlay, &mut app.applied_overlay);
        swap(&mut self.links_xray, &mut app.links_xray);
        swap(&mut self.links_sel, &mut app.links_sel);
        swap(&mut self.slip_tinted, &mut app.slip_tinted);
        swap(&mut self.air_tinted, &mut app.air_tinted);
        swap(&mut self.motion_shown, &mut app.motion_shown);
        swap(&mut self.tool, &mut app.tool);
        swap(&mut self.drive_mode, &mut app.drive_mode);
        swap(&mut self.drive_was, &mut app.drive_was);
        swap(&mut self.auto_run, &mut app.auto_run);
        swap(&mut self.ball_ui, &mut app.ball_ui);
        swap(&mut self.timeline_ui, &mut app.timeline_ui);
        swap(&mut self.parts_ui, &mut app.parts_ui);
        swap(&mut self.source_ui, &mut app.source_ui);
        swap(&mut self.program_ui, &mut app.program_ui);
        swap(&mut self.outdated, &mut app.tabs.outdated);
        // A ball run goes by the clock on a thread of its own: it rests while its tab is not shown.
        let resume = std::mem::take(&mut self.balls_on);
        if let Some(run) = self.model.as_mut().and_then(|m| m.model.balls.as_mut()).filter(|r| !r.paused) {
            run.set_paused(true);
            self.balls_on = true;
        }
        if resume && let Some(run) = app.model.as_mut().and_then(|m| m.model.balls.as_mut()) {
            run.set_paused(false);
        }
    }

    fn unsaved(&self) -> bool {
        self.model.as_ref().is_some_and(unsaved)
    }

    fn path(&self) -> Option<&Path> {
        file(self.model.as_ref(), self.opening.as_deref())
    }

    /// Lets go of what was read; it is read again when the tab is shown, with the view as it was.
    fn unload(&mut self) {
        if let Some(m) = self.model.take() {
            self.opening = (!m.model.untitled).then(|| m.model.loaded.path.clone());
            self.reopen_view = Some(m.build);
        }
        self.loader = None;
        self.reload = true;
    }
}

fn unsaved(m: &ModelView) -> bool {
    !m.model.edited().is_empty()
}

/// A model's file: the open one's, or the one being read.
fn file<'a>(model: Option<&'a ModelView>, opening: Option<&'a Path>) -> Option<&'a Path> {
    match model {
        Some(m) if m.model.untitled => None,
        Some(m) => Some(&m.model.loaded.path),
        None => opening,
    }
}

fn file_name(p: &Path) -> String {
    p.file_name().map_or_else(|| p.display().to_string(), |n| n.to_string_lossy().into_owned())
}

impl App {
    /// The tabs, in the row's order.
    pub(crate) fn tab_list(&self) -> Vec<TabInfo> {
        let row = self.tabs.slots.iter().map(|s| {
            let (path, unsaved) = match &s.parked {
                Some(p) => (p.path(), p.unsaved()),
                None => (file(self.model.as_ref(), self.opening.as_deref()), self.model.as_ref().is_some_and(unsaved)),
            };
            let name = match path {
                Some(p) => file_name(p),
                None if s.number == 1 => "Untitled".to_string(),
                None => format!("Untitled {}", s.number),
            };
            TabInfo { id: s.id, name, path: path.map(Path::to_path_buf), unsaved, front: s.parked.is_none() }
        });
        row.collect()
    }

    /// The tab in front.
    pub(crate) fn front_tab(&self) -> u64 {
        self.tabs.slots[self.tabs.front].id
    }

    /// The names of the models with unsaved changes, in every tab.
    pub(crate) fn unsaved_models(&self) -> Vec<String> {
        self.tab_list().into_iter().filter(|t| t.unsaved).map(|t| t.name).collect()
    }

    /// The tab with this file.
    fn tab_of(&self, path: &Path) -> Option<usize> {
        self.tab_list().iter().position(|t| t.path.as_deref().is_some_and(|p| same_file(p, path)))
    }

    /// Whether the tab in front has this file.
    pub(crate) fn front_is(&self, path: &Path) -> bool {
        self.tab_of(path) == Some(self.tabs.front)
    }

    /// Whether another tab than the one in front has this file.
    pub(crate) fn in_other_tab(&self, path: &Path) -> bool {
        self.tab_of(path).is_some_and(|i| i != self.tabs.front)
    }

    /// Whether this file is open with unsaved changes.
    pub(crate) fn tab_unsaved(&self, path: &Path) -> bool {
        self.tab_of(path).is_some_and(|i| self.tab_list()[i].unsaved)
    }

    /// Says so and returns true when saving to `path` would write over another tab's model.
    pub(crate) fn refuse_taken(&mut self, path: &Path) -> bool {
        let taken = self.in_other_tab(path);
        if taken {
            self.message =
                Some(format!("Could not save: {} is open in another tab. Close that tab or choose another name.", file_name(path)));
        }
        taken
    }

    /// Goes to the tab with this file, or to one for another model.
    pub(crate) fn tab_for_file(&mut self, path: Option<&Path>) -> bool {
        match path.and_then(|p| self.tab_of(p)) {
            Some(i) => self.show_tab_at(i),
            None => self.tab_for_another(),
        }
    }

    /// Why the tab in front can't be left now, if it can't: something waits for an answer about its
    /// model, or a drag or a recording is going on in it.
    pub(crate) fn tab_held(&self) -> Option<&'static str> {
        if self.confirm_close
            || self.confirm_tab
            || self.confirm_save.is_some()
            || self.submodel_name.is_some()
            || self.new_tutorial.is_some()
        {
            Some("Answer the open dialog first.")
        } else if self.egui.input(|i| i.pointer.any_down()) {
            Some("Let go of the mouse button first.")
        } else if self.step_log.is_some() || self.tutor.as_ref().is_some_and(crate::tutorial_editor::Editor::busy) {
            Some("Finish recording the tutorial's step first.")
        } else if self.tour.as_ref().is_some_and(crate::tour::Tour::showing) {
            Some("The tutorial is showing a step: wait until it is done.")
        } else {
            None
        }
    }

    /// Says so and returns true when the tab in front can't be left now.
    fn tab_stays(&mut self) -> bool {
        let held = self.tab_held();
        if let Some(why) = held {
            self.message = Some(why.into());
        }
        held.is_some()
    }

    /// What must be over before another model takes the front: a save, and what the pointer and
    /// the agents were doing here.
    fn settle_tab(&mut self) {
        self.poll_save(Duration::MAX);
        self.write_autosave(true);
        self.grab = None;
        self.grab_hit = None;
        self.box_start = None;
        self.box_waiting = None;
        self.pick_link = None;
        self.pick_enter = false;
        self.links_pick = None;
        self.link_hover_wanted = false;
        self.connect_hover_wanted = false;
        self.palette_drag = false;
        self.drop_waiting("the builder went to another tab before this was finished: call live_status to see what is in front now");
        self.egui.memory_mut(|m| m.stop_text_input());
    }

    /// Shows tab `i`.
    fn show_tab_at(&mut self, i: usize) -> bool {
        if i == self.tabs.front {
            return true;
        }
        if i >= self.tabs.slots.len() || self.tab_stays() {
            return false;
        }
        self.settle_tab();
        let Some(mut p) = self.tabs.slots[i].parked.take() else { return false };
        p.swap(self);
        let (reload, part_data, compare) =
            (std::mem::take(&mut p.reload), std::mem::take(&mut p.part_data), std::mem::take(&mut p.compare));
        let front = self.tabs.front;
        self.tabs.slots[front].parked = Some(p);
        self.came_to_front(i);
        self.message = None;
        if reload {
            let (build, before) = (self.reopen_view.take(), self.diff_before.take());
            match self.opening.clone() {
                Some(path) => {
                    self.open_now(path);
                    (self.reopen_view, self.diff_before) = (build, before);
                }
                None => self.new_here(),
            }
        } else {
            if part_data && let (Some(m), Ok(lib)) = (&mut self.model, &self.lib) {
                m.model.part_data_changed(lib, &self.cache, &self.store);
            }
            if compare && let Some(before) = self.diff_before.clone() {
                self.compare(before);
            }
        }
        true
    }

    fn came_to_front(&mut self, i: usize) {
        self.tabs.front = i;
        IN_FRONT.store(self.tabs.slots[i].id, Ordering::Relaxed);
        // The overlays are the window's choice: drawn for this model as they are set now.
        self.applied_overlay = None;
        if let Some(g) = &self.gfx {
            g.window.request_redraw();
        }
    }

    pub(crate) fn show_tab(&mut self, id: u64) {
        if let Some(i) = self.tabs.slots.iter().position(|s| s.id == id) {
            self.show_tab_at(i);
        }
    }

    /// The tab `step` further along the row, round its ends.
    pub(crate) fn step_tab(&mut self, step: isize) {
        let n = self.tabs.slots.len() as isize;
        self.show_tab_at((self.tabs.front as isize + step).rem_euclid(n) as usize);
    }

    /// Makes room for another model: a tab of its own beside the one in front, unless that holds
    /// only a new model nothing was done to. `false`: the tab in front can't be left now.
    pub(crate) fn tab_for_another(&mut self) -> bool {
        let spare = match &self.model {
            Some(m) => m.model.untitled && !unsaved(m) && !m.model.can_undo(),
            None => self.loader.is_none(),
        };
        if spare {
            self.poll_save(Duration::MAX);
            return true;
        }
        if self.tab_stays() {
            return false;
        }
        let Some(g) = &self.gfx else { return false };
        let renderer = Renderer::new(&g.gpu.device, &g.gpu.queue, g.gpu.config.format);
        self.settle_tab();
        let mut p = Box::new(Parked::empty(renderer));
        p.swap(self);
        let front = self.tabs.front;
        self.tabs.slots[front].parked = Some(p);
        let id = self.tabs.next_id;
        self.tabs.next_id += 1;
        self.tabs.slots.insert(front + 1, Slot { id, number: 1, parked: None });
        self.came_to_front(front + 1);
        true
    }

    /// Gives the new model about to be made in the tab in front a number no other new model has.
    pub(crate) fn number_new_model(&mut self) {
        let others = self.tabs.slots.iter().filter(|s| s.parked.as_ref().is_some_and(|p| p.path().is_none()));
        let number = free_number(others.map(|s| s.number));
        self.tabs.slots[self.tabs.front].number = number;
    }

    /// Opens `path`: goes to its tab when it is open already, else reads it into a tab of its own.
    /// The file in front is read again, unless it has unsaved changes.
    pub(crate) fn open(&mut self, path: PathBuf) {
        match self.tab_of(&path) {
            Some(i) if i != self.tabs.front => {
                if self.show_tab_at(i) && self.model.is_none() && self.loader.is_none() {
                    self.open_now(path);
                }
            }
            Some(_) if self.model.as_ref().is_some_and(unsaved) => {
                self.message = Some(format!("{} is open already, with unsaved changes.", file_name(&path)));
            }
            Some(_) => self.open_now(path),
            None => {
                if self.tab_for_another() {
                    self.open_now(path);
                }
            }
        }
    }

    /// Opens `path` from its file, dropping changes made to it: a tutorial's working copy, started
    /// again. Only its own tab is touched.
    pub(crate) fn open_afresh(&mut self, path: PathBuf) {
        // The Tutorial editor's own model gives way to its next copy.
        let editors = self.tutor.as_ref().is_some_and(|e| self.model.as_ref().is_some_and(|m| m.model.loaded.path == e.path));
        if (editors && self.tab_of(&path).is_none()) || self.tab_for_file(Some(&path)) {
            self.open_now(path);
        }
    }

    /// Closes the tab, asking first when its model has unsaved changes (it is shown then).
    pub(crate) fn close_tab(&mut self, id: u64) {
        let Some(i) = self.tabs.slots.iter().position(|s| s.id == id) else { return };
        if self.tab_stays() {
            return;
        }
        self.poll_save(Duration::MAX);
        let unsaved = match &self.tabs.slots[i].parked {
            Some(p) => p.unsaved(),
            None => self.model.as_ref().is_some_and(unsaved),
        };
        if unsaved {
            if self.show_tab_at(i) {
                self.confirm_tab = true;
            }
        } else {
            self.drop_tab(i);
        }
    }

    /// Closes the tab in front with its unsaved changes (the dialog's *Discard and close*).
    pub(crate) fn discard_tab(&mut self) {
        self.confirm_tab = false;
        self.drop_tab(self.tabs.front);
    }

    fn drop_tab(&mut self, i: usize) {
        if i == self.tabs.front && self.tab_stays() {
            return;
        }
        let path = self.tab_list()[i].path.clone();
        if let Some(mut p) = self.tabs.slots[i].parked.take() {
            if let Some(a) = &mut p.autosave {
                a.clear();
            }
            self.tabs.slots.remove(i);
            if i < self.tabs.front {
                self.tabs.front -= 1;
            }
        } else {
            self.drop_autosave();
            if self.tabs.slots.len() == 1 {
                // The last one: a new model takes its place.
                self.new_here();
            } else {
                let next = if i + 1 == self.tabs.slots.len() { i - 1 } else { i + 1 };
                // Nothing of it is kept: no copy is written on the way out.
                self.model = None;
                if !self.show_tab_at(next) {
                    return;
                }
                let front = front_after_close(i, i, self.tabs.slots.len());
                self.tabs.slots.remove(i);
                self.tabs.front = front;
            }
        }
        // A tutorial ends with its model's tab.
        if self.tour.as_ref().is_some_and(|t| path.as_ref() == Some(&t.path)) {
            self.tour = None;
            self.tour_target = None;
        }
    }

    /// The recovery copies of every tab go: the window closes with their changes dropped.
    pub(crate) fn drop_every_autosave(&mut self) {
        self.drop_autosave();
        for s in &mut self.tabs.slots {
            if let Some(a) = s.parked.as_mut().and_then(|p| p.autosave.as_mut()) {
                a.clear();
            }
        }
    }

    /// Another library is in use: the models not in front are read again when they are shown.
    pub(crate) fn reload_parked(&mut self) {
        for p in self.tabs.slots.iter_mut().filter_map(|s| s.parked.as_mut()) {
            p.unload();
        }
    }

    /// The part data changed: the models not in front take it in when they are shown.
    pub(crate) fn part_data_for_parked(&mut self) {
        for p in self.tabs.slots.iter_mut().filter_map(|s| s.parked.as_mut()) {
            p.part_data = true;
        }
    }

    /// How versions are compared changed.
    pub(crate) fn compare_parked(&mut self) {
        for p in self.tabs.slots.iter_mut().filter_map(|s| s.parked.as_mut()) {
            p.compare = true;
        }
    }

    /// The model in front wrote `files`. Another tab that uses one (a shared submodel) reads it
    /// again when shown; with unsaved changes it keeps them, and is noted as behind its files.
    /// Returns the names of those.
    pub(crate) fn files_written(&mut self, files: &[PathBuf]) -> Vec<String> {
        self.tabs.outdated.retain(|p| !files.iter().any(|f| same_file(f, p)));
        let names: Vec<String> = self.tab_list().into_iter().map(|t| t.name).collect();
        let mut behind = Vec::new();
        for (s, name) in self.tabs.slots.iter_mut().zip(names) {
            let Some(p) = &mut s.parked else { continue };
            let Some(m) = &p.model else { continue };
            let shared: Vec<PathBuf> =
                m.model.loaded.scene.paths.iter().flatten().filter(|u| files.iter().any(|f| same_file(f, u))).cloned().collect();
            if shared.is_empty() {
                continue;
            }
            if p.unsaved() {
                p.outdated.extend(shared);
                behind.push(name);
            } else {
                p.unload();
            }
        }
        behind
    }

    /// The files saving the model in front would write over although another tab changed them since
    /// they were read here.
    pub(crate) fn would_undo(&self) -> Vec<String> {
        let Some(m) = &self.model else { return Vec::new() };
        let edited = m.model.edited().iter().filter_map(|&d| m.model.loaded.scene.paths.get(d as usize)?.as_deref());
        edited.filter(|p| self.tabs.outdated.iter().any(|o| same_file(o, p))).map(file_name).collect()
    }
}

/// What the save dialog adds when a shared file was saved from another tab meanwhile.
pub fn undo_warning(files: &[String]) -> String {
    match files {
        [] => String::new(),
        _ => format!(
            "\n\n{} was saved from another tab since it was opened here. Saving now replaces what was changed there.",
            files.join(", ")
        ),
    }
}

/// The tab row: a tab per open model, and + for a new one. A click shows a tab; its ×, or a middle
/// click, closes it.
pub fn row(ui: &mut egui::Ui, tabs: &[TabInfo], act: &mut crate::UiActions) {
    ui.spacing_mut().item_spacing.x = 2.0;
    // Room for the + after the last tab, however many there are.
    let width = (ui.available_width() - 34.0).max(60.0);
    egui::ScrollArea::horizontal()
        .id_salt("tab row")
        .max_width(width)
        .auto_shrink([true, true])
        .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::AlwaysHidden)
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                for t in tabs {
                    tab(ui, t, act);
                }
            });
        });
    if ui.add(IconBtn::new(icon::PLUS, "New model in a new tab (Ctrl+N)")).clicked() {
        act.new_model = true;
    }
}

const TAB_HEIGHT: f32 = 26.0;
const TAB_WIDEST: f32 = 200.0;

fn tab(ui: &mut egui::Ui, t: &TabInfo, act: &mut crate::UiActions) {
    let color = if t.front { theme::P.text } else { theme::P.text_weak };
    let text = egui::RichText::new(&t.name).size(12.5).color(color);
    let text = egui::WidgetText::from(text).into_galley(ui, Some(egui::TextWrapMode::Truncate), TAB_WIDEST - 40.0, egui::TextStyle::Button);
    let (rect, resp) = ui.allocate_exact_size(egui::vec2(text.size().x + 40.0, TAB_HEIGHT), egui::Sense::click());
    resp.widget_info(|| egui::WidgetInfo::selected(egui::Role::Button, true, t.front, &t.name));
    if t.front && ui.data(|d| d.get_temp::<u64>(shown_id())) != Some(t.id) {
        // Just come to the front: scrolled into the row's sight.
        resp.scroll_to_me(None);
        ui.data_mut(|d| d.insert_temp(shown_id(), t.id));
    }
    let over = ui.rect_contains_pointer(rect);
    let fill = match (t.front, over) {
        (true, _) => theme::P.sunken,
        (false, true) => theme::P.sunken.gamma_multiply(0.5),
        _ => egui::Color32::TRANSPARENT,
    };
    ui.painter().rect_filled(rect, 5.0, fill);
    if t.front {
        ui.painter().hline(rect.x_range().shrink(5.0), rect.bottom() - 1.0, egui::Stroke::new(2.0, theme::P.accent));
    }
    ui.painter().galley(egui::pos2(rect.left() + 10.0, rect.center().y - text.size().y / 2.0), text, color);
    let end = egui::Rect::from_center_size(egui::pos2(rect.right() - 14.0, rect.center().y), egui::Vec2::splat(18.0));
    let mut closed = resp.middle_clicked();
    if t.unsaved && !over {
        ui.painter().circle_filled(end.center(), 3.5, color);
    } else if t.front || over {
        let x = ui.interact(end, resp.id.with("close"), egui::Sense::click()).on_hover_text("Close this tab (Ctrl+W)");
        x.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, true, format!("Close {}", t.name)));
        if x.hovered() {
            ui.painter().rect_filled(end, 4.0, theme::P.border);
        }
        ui.painter().text(end.center(), egui::Align2::CENTER_CENTER, icon::X, crate::kit::font(12.0), color);
        closed |= x.clicked();
    }
    let tip = match (&t.path, t.unsaved) {
        (Some(p), true) => format!("{}\nUnsaved changes", p.display()),
        (Some(p), false) => p.display().to_string(),
        (None, _) => "A new model, not saved yet".to_string(),
    };
    let resp = resp.on_hover_text(tip);
    if closed {
        act.tab_close = Some(t.id);
    } else if resp.clicked() && !t.front {
        act.tab_show = Some(t.id);
    }
}

fn shown_id() -> egui::Id {
    egui::Id::unique("tab last shown")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn closing_a_tab_leaves_the_right_one_in_front() {
        // (front, closed, how many) and the front after.
        for (front, closed, len, after) in [(1, 0, 3, 0), (1, 2, 3, 1), (1, 1, 3, 1), (2, 2, 3, 1), (0, 0, 2, 0)] {
            assert_eq!(front_after_close(front, closed, len), after, "{closed} of {len} closed, {front} in front");
        }
    }

    #[test]
    fn new_models_take_the_first_free_number() {
        assert_eq!(free_number([].into_iter()), 1);
        assert_eq!(free_number([1, 2, 4].into_iter()), 3);
        assert_eq!(free_number([2].into_iter()), 1);
    }

    #[test]
    fn one_file_by_two_paths_is_one_file() {
        let dir = tempfile::tempdir().unwrap();
        let sub = dir.path().join("sub");
        std::fs::create_dir(&sub).unwrap();
        let (a, b) = (dir.path().join("a.ldr"), dir.path().join("b.ldr"));
        std::fs::write(&a, "0 A").unwrap();
        std::fs::write(&b, "0 B").unwrap();
        assert!(same_file(&a, &sub.join("../a.ldr")));
        assert!(!same_file(&a, &b));
        let gone = dir.path().join("gone.ldr");
        assert!(same_file(&gone, &gone) && !same_file(&gone, &a));
    }

    #[test]
    fn the_save_dialog_warns_only_about_files_saved_elsewhere() {
        assert_eq!(undo_warning(&[]), "");
        assert!(undo_warning(&["arm.ldr".into()]).contains("arm.ldr was saved from another tab"));
    }
}
