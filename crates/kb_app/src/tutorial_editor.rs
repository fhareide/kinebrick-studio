//! The Tutorial editor (`docs/plans/tutorials.md` §11): a pane on the right where an author
//! makes a tutorial by doing it. **Record step** puts the model at the step's start and writes
//! what the author does as the step's actions ([`crate::step_log`]), with checks from what
//! changed and a first draft of the words; the author rewrites the words beside it and saves the
//! recipe into `data/tutorials/`.
//!
//! For the app's authors: shown only when running from a source checkout (or with `--dev`).
//! Help › Tutorials › New tutorial… takes the model as it is now as the start; Edit opens one.
//! Either way the editor works on a copy of the start model ([`crate::examples::working_copy`]),
//! so the model file is never touched by recording.

use crate::keymap::{Cmd, Keymap};
use crate::kit::{self, Btn, Tone};
use crate::theme::{self, P, space};
use crate::tutorial::{self, Expect, Recipe, Step};
use std::cell::RefCell;
use std::path::{Path, PathBuf};
use std::sync::OnceLock;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Instant;

/// `--dev`: the editor is offered outside a source checkout too.
static DEV: AtomicBool = AtomicBool::new(false);
/// `--library`, passed on to the window that records the video.
static LIBRARY: OnceLock<PathBuf> = OnceLock::new();

thread_local! {
    /// What went wrong while the editor's actions played (an unknown action, a `ui:` with no
    /// control by that label), from the app's queue ([`trouble`]).
    static TROUBLE: RefCell<Vec<String>> = const { RefCell::new(Vec::new()) };
}

/// The app's queue could not play an action: the editor lists it under Check if it was playing.
pub fn trouble(what: String) {
    TROUBLE.with(|t| t.borrow_mut().push(what));
}

fn take_trouble() -> Vec<String> {
    TROUBLE.with(|t| std::mem::take(&mut *t.borrow_mut()))
}

pub fn set_library(p: &Path) {
    let _ = LIBRARY.set(p.to_path_buf());
}

/// The first line of a recipe the editor wrote (one that doesn't start so was written by hand).
const HEADER: &str = "Made in the Tutorial editor (docs/plans/tutorials.md §11); edit here or in the app.";
/// How long a wait lasts while the steps before a step are played to reach its start.
const FAST_WAIT: f64 = 0.4;
/// The pane's width (points).
const WIDTH: f32 = 380.0;
/// Ends the actions the editor queues (a comment line, which plays nothing): they are done once
/// it has left the queue.
pub const MARK: &str = "# the Tutorial editor's actions end here";

pub fn set_dev() {
    DEV.store(true, Ordering::Relaxed);
}

/// Whether Help › Tutorials offers New and Edit: in a source checkout, or with `--dev`.
pub fn available() -> bool {
    DEV.load(Ordering::Relaxed) || crate::conn_view::find_data_dir().is_some_and(|d| crate::conn_view::is_checkout(&d))
}

/// A tutorial id as a file name takes it: lower case letters, digits and `-`.
pub fn id_problem(id: &str) -> Option<String> {
    if id.is_empty() {
        return Some("Name it: lower case letters, digits and -, as gear-train.".into());
    }
    if !id.chars().all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-') || id.starts_with('-') {
        return Some("Only lower case letters, digits and -.".into());
    }
    let taken = tutorial::dir().is_some_and(|d| d.join(format!("{id}.ron")).exists());
    let model = crate::help::dir().is_some_and(|d| d.join("models").join(format!("{id}.ldr")).exists());
    if taken {
        return Some(format!("There is a tutorial {id} already: use Edit."));
    }
    if model {
        return Some(format!("data/help/models/{id}.ldr is taken: pick another name."));
    }
    None
}

/// The model as the app sees it this frame.
pub struct Now {
    /// The editor's working copy is open and ready.
    pub ready: bool,
    /// When that model was opened (a copy opened again has the same path: this tells them apart).
    pub opened: Instant,
    pub undo: usize,
    pub simulate: bool,
    pub playing: bool,
    /// The camera as `camera:` takes it.
    pub camera: String,
    /// No scripted actions are queued or resting.
    pub idle: bool,
}

/// What the editor asks of the app this frame.
#[derive(Default)]
pub struct Asks {
    /// Scripted actions to queue.
    pub queue: Vec<String>,
    pub camera: Option<String>,
    /// Simulate (true) or Build.
    pub mode: Option<bool>,
    /// Open a new working copy of the start model (the editor waits for it).
    pub reopen: bool,
    /// Start (true) or stop (false) recording.
    pub record: Option<bool>,
    /// Run as tour: the recipe is saved; start its tour.
    pub tour: bool,
    pub close: bool,
}

/// Record video: the window recording it (`--record-tutorial <id>`, a process of its own).
struct Video {
    child: std::process::Child,
    started: Instant,
}

/// The model at a step's start, as recorded this session: what going back to it undoes to.
#[derive(Clone)]
struct Mark {
    undo: usize,
    simulate: bool,
    playing: bool,
    camera: String,
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Goal {
    Record(usize),
    /// Play from here: the steps from this one to the end.
    Play(usize),
    /// Show me: this step alone, from its start.
    Show(usize),
}

#[derive(Clone, Copy, PartialEq, Debug)]
enum Stage {
    /// Deciding how to get to the step's start.
    Start,
    /// The start model is opening again; the steps before are played once it is.
    Reopening,
    /// Undos or steps queued: waiting for them to be done.
    Going,
    /// Play from here or Show me: the steps are playing.
    Playing,
}

#[derive(Clone, Copy, PartialEq)]
enum Field {
    Text,
    Caption,
}

/// One step's checks for the tour, each with whether it is kept.
type Checks = Vec<(String, bool)>;

/// The Tutorial editor (docs/plans/tutorials.md §11): a recipe open in the right pane.
pub struct Editor {
    pub id: String,
    pub recipe: Recipe,
    /// `data/tutorials/<id>.ron`.
    file: PathBuf,
    /// The working copy open; the editor starts once it is the model shown.
    pub path: PathBuf,
    started: bool,
    /// The start model was opened again then: a model opened before it is the old copy.
    reopened_at: Option<Instant>,
    /// The step shown below the list.
    pub step: usize,
    /// Each step's checks, ticked or not (the recipe has the ticked ones).
    checks: Vec<Vec<(String, bool)>>,
    /// Steps whose start may have moved (one before them was recorded again).
    stale: Vec<bool>,
    marks: Vec<Option<Mark>>,
    /// The steps the model has been through since the copy opened (it is at step `position`'s
    /// start, as far as the editor knows).
    position: usize,
    pub recording: Option<usize>,
    goal: Option<(Goal, Stage)>,
    pub ignore_camera: bool,
    dirty: bool,
    /// The file on disk was written by hand: saving over it loses its comments.
    hand_written: bool,
    warned: bool,
    note: Option<(Tone, String)>,
    /// Before each big change (a step recorded, deleted, moved): Undo edit puts it back.
    history: Vec<(Recipe, Vec<Checks>)>,
    /// The open step's actions, one a line, as typed.
    actions_text: String,
    actions_of: Option<usize>,
    add_check: String,
    last_field: Field,
    /// Where the pane was drawn (points): clicks there are not the tutorial's.
    pub panel: egui::Rect,
    /// Its tour runs (Run as tour): recording and playing wait until it ends.
    pub touring: bool,
    video: Option<Video>,
    /// The last video recorded: its folder, for Open folder.
    video_out: Option<PathBuf>,
    /// What could not be played the last time steps played (see [`trouble`]).
    played: Vec<String>,
}

impl Editor {
    /// An editor on `recipe` (saved as `<id>.ron`), over the working copy `path`.
    pub fn new(id: &str, recipe: Recipe, path: PathBuf) -> Self {
        let file = tutorial::dir().unwrap_or_default().join(format!("{id}.ron"));
        let hand_written = std::fs::read_to_string(&file).is_ok_and(|t| !t.starts_with(&format!("// {HEADER}")));
        let n = recipe.steps.len();
        let checks = recipe.steps.iter().map(|s| s.expect.iter().map(|e| (e.clone(), true)).collect()).collect();
        Self {
            id: id.to_string(),
            recipe,
            file,
            path,
            started: false,
            reopened_at: None,
            step: 0,
            checks,
            stale: vec![false; n],
            marks: vec![None; n],
            position: 0,
            recording: None,
            goal: None,
            ignore_camera: false,
            dirty: false,
            hand_written,
            warned: false,
            note: None,
            history: Vec::new(),
            actions_text: String::new(),
            actions_of: None,
            add_check: String::new(),
            last_field: Field::Text,
            panel: egui::Rect::NOTHING,
            touring: false,
            video: None,
            video_out: None,
            played: Vec::new(),
        }
    }

    /// A new tutorial starting from the model now (`model`: its file under `data/help/models`).
    pub fn blank(id: &str, model: &str, camera: String, simulate: bool, path: PathBuf) -> Self {
        let recipe = Recipe {
            title: "Kinebrick Studio: ".into(),
            summary: String::new(),
            model: model.to_string(),
            camera: Some(camera),
            simulate,
            thumbnail: None,
            steps: Vec::new(),
        };
        let mut e = Self::new(id, recipe, path);
        e.dirty = true;
        e
    }

    pub fn models_dir() -> PathBuf {
        crate::help::dir().unwrap_or_default().join("models")
    }

    /// The start model's file.
    pub fn model_file(&self) -> PathBuf {
        Self::models_dir().join(&self.recipe.model)
    }

    fn remember(&mut self) {
        self.history.push((self.recipe.clone(), self.checks.clone()));
        if self.history.len() > 50 {
            self.history.remove(0);
        }
    }

    fn sync_expect(&mut self, i: usize) {
        if let (Some(s), Some(c)) = (self.recipe.steps.get_mut(i), self.checks.get(i)) {
            s.expect = c.iter().filter(|(_, on)| *on).map(|(e, _)| e.clone()).collect();
        }
    }

    fn insert_step(&mut self, at: usize) {
        self.remember();
        let step = Step { title: String::new(), text: String::new(), caption: None, actions: Vec::new(), still: true, expect: Vec::new() };
        self.recipe.steps.insert(at, step);
        self.checks.insert(at, Vec::new());
        self.stale.insert(at, false);
        self.marks.insert(at, None);
        for s in &mut self.stale[at + 1..] {
            *s = true;
        }
        self.step = at;
        self.actions_of = None;
        self.dirty = true;
    }

    fn delete_step(&mut self, at: usize) {
        if at >= self.recipe.steps.len() {
            return;
        }
        self.remember();
        self.recipe.steps.remove(at);
        self.checks.remove(at);
        self.stale.remove(at);
        self.marks.remove(at);
        for s in &mut self.stale[at..] {
            *s = true;
        }
        self.position = self.position.min(at);
        self.step = self.step.min(self.recipe.steps.len().saturating_sub(1));
        self.actions_of = None;
        self.dirty = true;
    }

    fn swap_steps(&mut self, a: usize, b: usize) {
        if a.max(b) >= self.recipe.steps.len() {
            return;
        }
        self.remember();
        self.recipe.steps.swap(a, b);
        self.checks.swap(a, b);
        let lo = a.min(b);
        for s in &mut self.stale[lo..] {
            *s = true;
        }
        for m in &mut self.marks[lo..] {
            *m = None;
        }
        self.position = self.position.min(lo);
        self.step = b;
        self.actions_of = None;
        self.dirty = true;
    }

    /// A step's length in the video: its waits.
    pub fn length(s: &Step) -> f64 {
        s.actions.iter().filter_map(|a| a.strip_prefix("wait:")?.parse::<f64>().ok()).sum()
    }

    /// Starts recording step `i` (a new one at the end when `i` is the count).
    pub fn record(&mut self, i: usize) {
        if i >= self.recipe.steps.len() {
            self.insert_step(self.recipe.steps.len());
        }
        self.step = i.min(self.recipe.steps.len() - 1);
        self.goal = Some((Goal::Record(self.step), Stage::Start));
        self.note = None;
    }

    /// Plays the steps from `i` to the end, from step `i`'s start.
    pub fn play_from(&mut self, i: usize) {
        if i < self.recipe.steps.len() {
            self.goal = Some((Goal::Play(i), Stage::Start));
            self.note = None;
            self.played.clear();
        }
    }

    /// Show me: plays step `i` alone, from its start, at its own pace.
    pub fn show(&mut self, i: usize) {
        if i < self.recipe.steps.len() {
            self.goal = Some((Goal::Show(i), Stage::Start));
            self.note = None;
            self.played.clear();
        }
    }

    /// The tour started on the model (Run as tour): where the model is now is not known, so
    /// the next step's start is reached from the start model again.
    pub fn toured(&mut self) {
        self.goal = None;
        self.position = usize::MAX;
        self.marks.fill(None);
    }

    /// Steps are being played (to reach a step's start, or Play from here): the real pointer
    /// should not move the parts they hold.
    pub fn playing(&self) -> bool {
        self.goal.is_some_and(|(_, st)| st != Stage::Start)
    }

    pub fn busy(&self) -> bool {
        self.goal.is_some() || self.recording.is_some()
    }

    /// The pane's step buttons wait: the editor is busy or the tour runs.
    fn locked(&self) -> bool {
        self.busy() || self.touring
    }

    /// Recording stopped: the log's step becomes step `i`'s actions and checks. Words the
    /// author wrote stay; empty ones take the draft.
    pub fn finish(&mut self, recorded: Vec<Step>) {
        let Some(i) = self.recording.take() else { return };
        let Some(new) = recorded.into_iter().next() else {
            self.note = Some((Tone::Warn, "Nothing was recorded.".into()));
            return;
        };
        self.remember();
        let s = &mut self.recipe.steps[i];
        if s.title.trim().is_empty() {
            s.title = new.title;
        }
        if s.text.trim().is_empty() {
            s.text = new.text;
        }
        if s.caption.as_deref().is_none_or(|c| c.trim().is_empty()) {
            s.caption = new.caption;
        }
        s.actions = new.actions;
        self.checks[i] = new.expect.iter().map(|e| (e.clone(), true)).collect();
        self.sync_expect(i);
        self.stale[i] = false;
        for st in &mut self.stale[i + 1..] {
            *st = true;
        }
        for m in &mut self.marks[i + 1..] {
            *m = None;
        }
        self.position = i + 1;
        self.actions_of = None;
        self.dirty = true;
        let gaps = self.recipe.steps[i].actions.iter().filter(|a| a.starts_with('#')).count();
        self.note = Some(if gaps > 0 {
            (Tone::Warn, format!("Step {} recorded; {gaps} thing(s) could not be written as actions (the # lines).", i + 1))
        } else {
            (Tone::Ok, format!("Step {} recorded. Rewrite its words, then save.", i + 1))
        });
    }

    /// The actions that take the model through steps `0..i` quickly.
    fn fast_actions(&self, i: usize) -> Vec<String> {
        self.recipe.steps[..i]
            .iter()
            .flat_map(|s| s.actions.iter())
            .filter(|a| !a.starts_with('#'))
            .map(|a| match a.strip_prefix("wait:").and_then(|w| w.parse::<f64>().ok()) {
                Some(w) => format!("wait:{}", w.min(FAST_WAIT)),
                None => a.clone(),
            })
            .collect()
    }

    /// Looks at the model each frame: the start, going to a step's start, playing. Queued
    /// actions end with [`MARK`]; `now.idle` says it has gone.
    pub fn update(&mut self, now: &Now) -> Asks {
        let trouble = take_trouble();
        if self.playing() {
            for t in trouble {
                // Which step: the first whose actions have it.
                let action = t.split(": ").next().unwrap_or_default().to_string();
                let at = self.recipe.steps.iter().position(|s| s.actions.contains(&action));
                let line = match at {
                    Some(k) => format!("Step {}: {t}", k + 1),
                    None => t,
                };
                if !self.played.contains(&line) {
                    self.played.push(line);
                }
            }
        }
        let mut asks = self.step_on(now);
        if !asks.queue.is_empty() {
            asks.queue.push(MARK.into());
        }
        asks
    }

    fn step_on(&mut self, now: &Now) -> Asks {
        let mut asks = Asks::default();
        if !self.started {
            if now.ready && self.reopened_at.is_none_or(|t| now.opened > t) {
                self.started = true;
                self.position = 0;
                asks.camera = self.recipe.camera.clone();
                if now.simulate != self.recipe.simulate {
                    asks.mode = Some(self.recipe.simulate);
                }
            }
            return asks;
        }
        let Some((goal, stage)) = self.goal else { return asks };
        let i = match goal {
            Goal::Record(i) | Goal::Play(i) | Goal::Show(i) => i,
        };
        match stage {
            Stage::Start => {
                if self.position == i {
                    self.goal = Some((goal, Stage::Going));
                } else if let Some(m) = self.marks.get(i).cloned().flatten().filter(|m| self.position > i && now.undo >= m.undo) {
                    // Back by undoing to where the step began this session.
                    asks.queue.extend(std::iter::repeat_n("undo".to_string(), now.undo - m.undo));
                    if now.playing && !m.playing {
                        asks.queue.push("play".into());
                    }
                    if now.simulate != m.simulate {
                        asks.queue.push(if m.simulate { "simulate" } else { "build" }.into());
                    }
                    asks.camera = Some(m.camera);
                    self.position = i;
                    self.goal = Some((goal, Stage::Going));
                } else {
                    // From the start model: open it again and play the steps before.
                    asks.reopen = true;
                    self.started = false;
                    self.goal = Some((goal, Stage::Reopening));
                }
            }
            Stage::Reopening => {
                asks.queue = self.fast_actions(i);
                self.position = i;
                self.goal = Some((goal, Stage::Going));
            }
            Stage::Going if now.idle && now.ready => match goal {
                Goal::Record(i) => {
                    if let Some(m) = self.marks.get_mut(i) {
                        *m = Some(Mark { undo: now.undo, simulate: now.simulate, playing: now.playing, camera: now.camera.clone() });
                    }
                    self.recording = Some(i);
                    asks.record = Some(true);
                    self.goal = None;
                }
                Goal::Play(i) | Goal::Show(i) => {
                    let end = if matches!(goal, Goal::Show(_)) { i + 1 } else { self.recipe.steps.len() };
                    for s in &self.recipe.steps[i..end] {
                        asks.queue.extend(s.actions.iter().filter(|a| !a.starts_with('#')).cloned());
                    }
                    self.goal = Some((goal, Stage::Playing));
                }
            },
            Stage::Playing if now.idle => {
                let (end, done) = match goal {
                    Goal::Show(i) => (i + 1, format!("Showed step {}.", i + 1)),
                    _ => (self.recipe.steps.len(), "Played to the end.".to_string()),
                };
                self.position = end;
                self.goal = None;
                self.note = Some(if self.played.is_empty() {
                    (Tone::Ok, done)
                } else {
                    (Tone::Warn, format!("{done} Some actions could not be played: see Check."))
                });
            }
            _ => {}
        }
        asks
    }

    /// The working copy opened again (for [`Asks::reopen`]): the editor follows it.
    pub fn reopened(&mut self, path: PathBuf) {
        self.path = path;
        self.reopened_at = Some(Instant::now());
        self.started = false;
        self.position = 0;
    }

    /// Writes `<id>.ron`. The first save over a hand-written file only warns.
    pub fn save(&mut self) -> Result<bool, String> {
        if self.hand_written && !self.warned {
            self.warned = true;
            self.note = Some((
                Tone::Warn,
                "This recipe was written by hand: saving keeps everything but its comments. Save again to go on.".into(),
            ));
            return Ok(false);
        }
        for i in 0..self.recipe.steps.len() {
            self.sync_expect(i);
        }
        let text = tutorial::to_ron(&self.recipe, HEADER);
        std::fs::write(&self.file, text).map_err(|e| format!("{}: {e}", self.file.display()))?;
        self.hand_written = false;
        self.dirty = false;
        crate::tour::Tour::reload();
        self.note = Some((Tone::Ok, format!("Saved data/tutorials/{}.ron.", self.id)));
        Ok(true)
    }

    /// Record video: saves, then records it in a window of its own (`--record-tutorial`, which
    /// needs 1920×1080, 100% scale and its fixed clock, so not this window).
    fn record_video(&mut self) {
        match self.save() {
            Ok(true) => {}
            Ok(false) => return,
            Err(e) => {
                self.note = Some((Tone::Error, format!("Could not save: {e}")));
                return;
            }
        }
        let started = std::env::current_exe().and_then(|exe| {
            let mut cmd = std::process::Command::new(exe);
            cmd.args(["--record-tutorial", &self.id]);
            if let Some(l) = LIBRARY.get() {
                cmd.arg("--library").arg(l);
            }
            cmd.spawn()
        });
        match started {
            Ok(child) => {
                self.video = Some(Video { child, started: Instant::now() });
                self.video_out = None;
                self.note = None;
            }
            Err(e) => self.note = Some((Tone::Error, format!("Could not start recording the video: {e}"))),
        }
    }

    /// The video's window ended: where it went, or that it failed.
    fn poll_video(&mut self) {
        let Some(v) = &mut self.video else { return };
        let Ok(Some(status)) = v.child.try_wait() else { return };
        self.video = None;
        if status.success() {
            let out = crate::clip_record::default_tutorial_out().join(&self.id);
            self.note = Some((Tone::Ok, format!("Video recorded: {}", out.display())));
            self.video_out = Some(out);
        } else {
            self.note = Some((Tone::Error, "The video was not recorded: its window stopped (see the console).".into()));
        }
    }

    /// The problems `--check-tutorials` would list, for the pane.
    fn problems(&self) -> Vec<String> {
        self.recipe.problems(&Self::models_dir())
    }

    /// The pane, on the right of the window (inside `ui`, before the central panel).
    pub fn ui(&mut self, ui: &mut egui::Ui, now_camera: &str, now_simulate: bool) -> Asks {
        let mut asks = Asks::default();
        self.poll_video();
        if self.video.is_some() {
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(250));
        }
        let shown = egui::Panel::right("tutorial_editor")
            .resizable(true)
            .default_size(WIDTH)
            .size_range(300.0..=640.0)
            .frame(egui::Frame::new().fill(P.panel).inner_margin(egui::Margin::same(12)))
            .show(ui, |ui| {
                egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                    // Clear of the scroll bar on the right.
                    ui.set_max_width(ui.available_width() - space::XL);
                    ui.spacing_mut().item_spacing.y = space::M;
                    self.header(ui, &mut asks);
                    self.recipe_fields(ui, now_camera, now_simulate);
                    ui.add_space(space::XL);
                    self.step_list(ui);
                    ui.add_space(space::XL);
                    self.open_step(ui, &mut asks);
                    ui.add_space(space::XL);
                    self.problem_list(ui);
                });
            });
        self.panel = shown.response.rect;
        asks
    }

    fn header(&mut self, ui: &mut egui::Ui, asks: &mut Asks) {
        let sub = format!("data/tutorials/{}.ron{}", self.id, if self.dirty { " · not saved" } else { "" });
        kit::title(ui, "Tutorial editor", &sub, |ui| {
            if ui.add(kit::IconBtn::new(kit::icon::X, "Close the editor (the model stays open)")).clicked() {
                asks.close = true;
            }
            if ui.add_enabled(!self.history.is_empty(), kit::IconBtn::new(kit::icon::UNDO, "Undo the last step change")).clicked()
                && let Some((r, c)) = self.history.pop()
            {
                self.recipe = r;
                self.checks = c;
                let n = self.recipe.steps.len();
                self.stale.resize(n, true);
                self.marks.resize(n, None);
                self.step = self.step.min(n.saturating_sub(1));
                self.actions_of = None;
                self.dirty = true;
            }
        });
        ui.horizontal(|ui| {
            let save = if self.dirty { Btn::primary("Save") } else { Btn::secondary("Save") };
            if ui.add_enabled(self.recording.is_none(), save).on_hover_text("Write the recipe into data/tutorials").clicked()
                && let Err(e) = self.save()
            {
                self.note = Some((Tone::Error, format!("Could not save: {e}")));
            }
            let can = !self.locked() && self.video.is_none() && !self.recipe.steps.is_empty();
            if ui
                .add_enabled(can, Btn::secondary("Run as tour").icon(kit::icon::BOOK))
                .on_hover_text("Saves, then runs the tour from step 1 as a user gets it under Help › Tutorials")
                .clicked()
            {
                match self.save() {
                    Ok(true) => asks.tour = true,
                    Ok(false) => {}
                    Err(e) => self.note = Some((Tone::Error, format!("Could not save: {e}"))),
                }
            }
            if ui
                .add_enabled(can, Btn::secondary("Record video").icon(kit::icon::VIDEO_CAMERA))
                .on_hover_text("Saves, then records the YouTube video, description and written page in a window of its own")
                .clicked()
            {
                self.record_video();
            }
        });
        if let Some((goal, _)) = self.goal {
            let what = match goal {
                Goal::Record(i) => format!("Going to step {}'s start…", i + 1),
                Goal::Play(i) => format!("Playing from step {}…", i + 1),
                Goal::Show(i) => format!("Showing step {}…", i + 1),
            };
            ui.label(egui::RichText::new(what).color(P.text_weak));
        }
        if self.touring {
            kit::hint(ui, Some(kit::icon::INFO), "The tour runs: Stop it on its card to record or play here again.");
        }
        if let Some(v) = &mut self.video {
            let secs = v.started.elapsed().as_secs();
            let mut stop = false;
            ui.horizontal(|ui| {
                ui.add(egui::Spinner::new());
                ui.label(egui::RichText::new(format!("Recording the video in its own window… {secs} s")).color(P.text_weak));
                stop = ui.add(Btn::ghost("Stop").small()).clicked();
            });
            if stop {
                let _ = v.child.kill();
            }
        }
        if let Some((tone, text)) = self.note.clone()
            && kit::note(ui, tone, &text, Some("Hide")).1.is_some_and(|r| r.clicked())
        {
            self.note = None;
        }
        if let Some(out) = &self.video_out
            && ui.add(Btn::ghost("Open folder").icon(kit::icon::FOLDER_OPEN).small()).on_hover_text(out.display().to_string()).clicked()
        {
            crate::render::reveal(out, true);
        }
    }

    fn recipe_fields(&mut self, ui: &mut egui::Ui, now_camera: &str, now_simulate: bool) {
        kit::section(ui, "Tutorial", None, |_| {});
        let n = self.recipe.title.chars().count();
        field_label(ui, "Title", Some(format!("{n} / {}", tutorial::TITLE_MAX)), n > tutorial::TITLE_MAX);
        self.dirty |= ui.add(egui::TextEdit::singleline(&mut self.recipe.title).desired_width(ui.available_width())).changed();
        field_label(ui, "Summary", None, false);
        self.dirty |=
            ui.add(egui::TextEdit::multiline(&mut self.recipe.summary).desired_rows(2).desired_width(ui.available_width())).changed();
        ui.horizontal(|ui| {
            let start = format!(
                "Starts in {} at {}",
                if self.recipe.simulate { "Simulate" } else { "Build" },
                self.recipe.camera.as_deref().unwrap_or("the framed view")
            );
            ui.label(egui::RichText::new(start).size(theme::size::LABEL).color(P.text_weak));
            if ui
                .add(Btn::ghost("Use current view").small())
                .on_hover_text("The tutorial starts with the view and mode as they are now")
                .clicked()
            {
                self.recipe.camera = Some(now_camera.to_string());
                self.recipe.simulate = now_simulate;
                self.dirty = true;
            }
        });
        let steps = self.recipe.steps.len();
        if steps > 0 {
            ui.horizontal(|ui| {
                ui.label(egui::RichText::new("Thumbnail").size(theme::size::LABEL).color(P.text_weak));
                let mut t = self.recipe.thumbnail.unwrap_or(steps).clamp(1, steps);
                egui::ComboBox::from_id_salt("tutorial_thumb").selected_text(format!("Step {t}")).show_ui(ui, |ui| {
                    for k in 1..=steps {
                        ui.selectable_value(&mut t, k, format!("Step {k}"));
                    }
                });
                let want = (t != steps).then_some(t);
                if want != self.recipe.thumbnail {
                    self.recipe.thumbnail = want;
                    self.dirty = true;
                }
            });
        }
    }

    fn step_list(&mut self, ui: &mut egui::Ui) {
        let n = self.recipe.steps.len();
        let total: f64 = self.recipe.steps.iter().map(Self::length).sum();
        kit::section(ui, "Steps", Some(&format!("{n} · {:.0} s", total + 2.0)), |ui| {
            if ui
                .add_enabled(!self.locked(), Btn::ghost("Add step").icon(kit::icon::PLUS).small())
                .on_hover_text("A new step after the open one")
                .clicked()
            {
                let at = if n == 0 { 0 } else { self.step + 1 };
                self.insert_step(at);
            }
        });
        if n == 0 {
            kit::empty(ui, kit::icon::RECORD, "No steps yet", "Record step 1: do it in the app, and it is written as you go.");
        }
        for i in 0..n {
            let s = &self.recipe.steps[i];
            let title = if s.title.trim().is_empty() { "(no title)".to_string() } else { s.title.clone() };
            let len = Self::length(s);
            let name = format!("{}. {title}", i + 1);
            let mut row = kit::Row::new(&name).selected(i == self.step);
            let tag = if self.recording == Some(i) {
                "recording".to_string()
            } else if self.stale[i] {
                "check".to_string()
            } else {
                format!("{len:.0} s")
            };
            row = row.trailing(if self.recording == Some(i) {
                kit::Trailing::Tag(tag, Tone::Error)
            } else if self.stale[i] {
                kit::Trailing::Tag(tag, Tone::Warn)
            } else {
                kit::Trailing::Mono(tag, None)
            });
            let r = ui.add(row);
            let short = len < crate::step_log::STEP_MIN && !s.actions.is_empty();
            let r = if self.stale[i] {
                r.on_hover_text("An earlier step was recorded again: this one may not start where it did. Play from here to check it.")
            } else if short {
                r.on_hover_text("Under 10 s: YouTube joins it to the next chapter.")
            } else {
                r
            };
            if r.clicked() && !self.locked() {
                self.step = i;
                self.actions_of = None;
            }
        }
    }

    fn open_step(&mut self, ui: &mut egui::Ui, asks: &mut Asks) {
        let n = self.recipe.steps.len();
        if n == 0 {
            if ui.add_enabled(!self.locked(), Btn::primary("Record step 1").icon(kit::icon::RECORD)).clicked() {
                self.record(0);
            }
            return;
        }
        let i = self.step.min(n - 1);
        kit::section(ui, &format!("Step {}", i + 1), None, |ui| {
            if ui.add_enabled(!self.locked(), kit::IconBtn::new(kit::icon::TRASH, "Delete this step").danger()).clicked() {
                self.delete_step(i);
            }
            if ui.add_enabled(!self.locked() && i + 1 < n, kit::IconBtn::new(kit::icon::ARROW_DOWN, "Move it down")).clicked() {
                self.swap_steps(i, i + 1);
            }
            if ui.add_enabled(!self.locked() && i > 0, kit::IconBtn::new(kit::icon::ARROW_UP, "Move it up")).clicked() {
                self.swap_steps(i, i - 1);
            }
        });
        if self.step >= self.recipe.steps.len() {
            return;
        }
        // Recording.
        ui.horizontal(|ui| {
            if self.recording == Some(i) {
                if ui.add(Btn::danger("Stop recording").icon(kit::icon::STOP)).clicked() {
                    asks.record = Some(false);
                }
            } else {
                let has = !self.recipe.steps[i].actions.is_empty();
                let tip = "Puts the model at the step's start, then writes what you do as its actions until Stop";
                // Done, and the last: the next one is the thing to do.
                if has && i + 1 == n {
                    if ui
                        .add_enabled(!self.locked(), Btn::primary("Record next step").icon(kit::icon::RECORD))
                        .on_hover_text("A new step after this one, recorded from where this one ends")
                        .clicked()
                    {
                        self.record(n);
                    }
                    if ui.add_enabled(!self.locked(), Btn::secondary("Record again")).on_hover_text(tip).clicked() {
                        self.record(i);
                    }
                } else {
                    let label = if has { "Record again" } else { "Record step" };
                    if ui.add_enabled(!self.locked(), Btn::primary(label).icon(kit::icon::RECORD)).on_hover_text(tip).clicked() {
                        self.record(i);
                    }
                }
                if ui
                    .add_enabled(!self.locked() && has, Btn::secondary("Play from here").icon(kit::icon::PLAY))
                    .on_hover_text("Plays this step and the ones after it, from this step's start")
                    .clicked()
                {
                    self.play_from(i);
                }
                if ui
                    .add_enabled(!self.locked() && has, Btn::ghost("Show me").icon(kit::icon::EYE))
                    .on_hover_text("Plays this step alone from its start, at its own pace, as the tour's Show me does")
                    .clicked()
                {
                    self.show(i);
                }
            }
        });
        ui.checkbox(&mut self.ignore_camera, "Ignore camera moves")
            .on_hover_text("Orbiting and zooming while recording are not written as camera: actions");
        if self.recording == Some(i) {
            kit::hint(ui, Some(kit::icon::INFO), "Do the step in the app as a user would. Clicks in this pane are not recorded.");
        }
        // The words.
        let s = &mut self.recipe.steps[i];
        field_label(ui, "Title", None, false);
        self.dirty |= ui.add(egui::TextEdit::singleline(&mut s.title).desired_width(ui.available_width())).changed();
        field_label(ui, "Text", None, false);
        let t = ui.add(egui::TextEdit::multiline(&mut s.text).desired_rows(3).desired_width(ui.available_width()));
        if t.gained_focus() {
            self.last_field = Field::Text;
        }
        self.dirty |= t.changed();
        field_label(ui, "Caption (the video's lower third)", None, false);
        let mut caption = s.caption.clone().unwrap_or_default();
        let c = ui.add(egui::TextEdit::singleline(&mut caption).hint_text(s.title.as_str()).desired_width(ui.available_width()));
        if c.gained_focus() {
            self.last_field = Field::Caption;
        }
        if c.changed() {
            s.caption = (!caption.trim().is_empty()).then_some(caption);
            self.dirty = true;
        }
        ui.horizontal(|ui| {
            self.dirty |= ui.checkbox(&mut s.still, "Still for the written page").changed();
            let into = if self.last_field == Field::Caption { "caption" } else { "text" };
            let defaults = Keymap::default();
            egui::ComboBox::from_id_salt("tutorial_insert_key").selected_text("Insert key").width(110.0).show_ui(ui, |ui| {
                for &cmd in Cmd::ALL {
                    let Some(key) = defaults.label(cmd) else { continue };
                    if ui
                        .selectable_label(false, format!("{}  ({key})", cmd.label()))
                        .on_hover_text(format!("Adds {{key:{}}} to the {into}", cmd.id()))
                        .clicked()
                    {
                        let tag = format!("{{key:{}}}", cmd.id());
                        match self.last_field {
                            Field::Text => add_word(&mut s.text, &tag),
                            Field::Caption => add_word(s.caption.get_or_insert_with(String::new), &tag),
                        }
                        self.dirty = true;
                    }
                }
            });
        });
        // The preview: the tour card's text and the video's caption, with the default keys.
        let keys = Keymap::default();
        kit::card(ui, false, |ui| {
            ui.label(egui::RichText::new(format!("{}  {}", i + 1, s.title)).strong());
            match tutorial::expand(&s.text, &keys) {
                Ok(spans) => crate::tour::text(ui, &spans),
                Err(e) => {
                    kit::text(ui, e, P.warn);
                }
            }
            let caption = s.caption.as_deref().unwrap_or(&s.title);
            if let Ok(c) = tutorial::expand(caption, &keys) {
                kit::hint(ui, Some(kit::icon::VIDEO_CAMERA), &format!("Caption: {}", tutorial::plain(&c)));
            }
        });
        // The actions, one a line.
        if self.actions_of != Some(i) {
            self.actions_text = s.actions.join("\n");
            self.actions_of = Some(i);
        }
        kit::section(ui, "Actions", Some(&format!("{:.1} s", Self::length(s))), |_| {});
        let a = ui.add(
            egui::TextEdit::multiline(&mut self.actions_text)
                .font(egui::TextStyle::Monospace)
                .desired_rows(4)
                .desired_width(ui.available_width())
                .interactive(self.recording.is_none()),
        );
        if a.changed() {
            s.actions = self.actions_text.lines().map(str::trim).filter(|l| !l.is_empty()).map(str::to_string).collect();
            self.dirty = true;
        }
        // The checks the tour waits for.
        let checks = &mut self.checks[i];
        kit::section(ui, "Checks for the tour", Some(&checks.iter().filter(|c| c.1).count().to_string()), |_| {});
        if checks.is_empty() {
            kit::hint(ui, None, "None: the tour shows Next. Recording suggests checks from what changed.");
        }
        let mut changed = false;
        for (e, on) in checks.iter_mut() {
            let what = Expect::parse(e).map(|_| String::new()).unwrap_or_else(|why| format!(" ({why})"));
            changed |= ui.checkbox(on, format!("{e}{what}")).changed();
        }
        ui.horizontal(|ui| {
            let r = ui.add(
                egui::TextEdit::singleline(&mut self.add_check)
                    .hint_text("added:3647, mode:simulate, …")
                    .desired_width(ui.available_width() - 60.0),
            );
            let bad = Expect::parse(&self.add_check).err();
            let go = ui.add_enabled(!self.add_check.trim().is_empty() && bad.is_none(), Btn::ghost("Add").small()).clicked()
                || (r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) && bad.is_none());
            if go && !self.add_check.trim().is_empty() {
                checks.push((self.add_check.trim().to_string(), true));
                self.add_check.clear();
                changed = true;
            }
        });
        if changed {
            self.sync_expect(i);
            self.dirty = true;
        }
    }

    fn problem_list(&mut self, ui: &mut egui::Ui) {
        let problems = self.problems();
        let short: Vec<usize> = (0..self.recipe.steps.len())
            .filter(|&i| {
                let s = &self.recipe.steps[i];
                !s.actions.is_empty() && Self::length(s) < crate::step_log::STEP_MIN
            })
            .collect();
        let unnamed = crate::tour::name(&self.recipe.title).is_empty();
        let count = problems.len() + self.played.len() + usize::from(!short.is_empty()) + usize::from(unnamed);
        kit::section(ui, "Check", Some(&count.to_string()), |_| {});
        if count == 0 {
            kit::hint(ui, Some(kit::icon::CHECK), "Nothing to fix: --check-tutorials would pass it.");
        }
        for p in problems {
            kit::note(ui, Tone::Warn, &p, None);
        }
        if unnamed {
            kit::note(ui, Tone::Warn, "Give the tutorial a name after “Kinebrick Studio:”: the menu and the video use it.", None);
        }
        for p in &self.played {
            kit::note(ui, Tone::Warn, p, None);
        }
        if !short.is_empty() {
            let list = short.iter().map(|i| (i + 1).to_string()).collect::<Vec<_>>().join(", ");
            kit::note(ui, Tone::Plain, &format!("Step {list} under 10 s: YouTube joins it to the next chapter."), None);
        }
    }
}

/// A field's small grey label, with a count at its right (in the warn tone when over).
fn field_label(ui: &mut egui::Ui, text: &str, count: Option<String>, over: bool) {
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(text).size(theme::size::LABEL).color(P.text_weak));
        if let Some(c) = count {
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(egui::RichText::new(c).size(theme::size::SMALL).color(if over { P.warn } else { P.text_faint }));
            });
        }
    });
}

/// `word` at the end of `text`, a space between.
fn add_word(text: &mut String, word: &str) {
    if !text.is_empty() && !text.ends_with(' ') {
        text.push(' ');
    }
    text.push_str(word);
}

/// Writes the model as it is now into `data/help/models/<id>.ldr` (the new tutorial's start).
pub fn write_start_model(m: &crate::view::ModelView, id: &str) -> Result<(PathBuf, String), String> {
    let name = format!("{id}.ldr");
    let to = Editor::models_dir().join(&name);
    m.model.write_copy(&to)?;
    Ok((to, name))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn recipe(steps: usize) -> Recipe {
        Recipe {
            title: "Kinebrick Studio: test".into(),
            summary: "s".into(),
            model: "gear-train.ldr".into(),
            camera: Some("0.6;1;0.5".into()),
            simulate: false,
            thumbnail: None,
            steps: (0..steps)
                .map(|k| Step {
                    title: format!("step {k}"),
                    text: String::new(),
                    caption: None,
                    actions: vec![format!("select:{k}"), "wait:2".into()],
                    still: true,
                    expect: vec![format!("selected:{k}")],
                })
                .collect(),
        }
    }

    fn now(undo: usize) -> Now {
        Now { ready: true, opened: Instant::now(), undo, simulate: false, playing: false, camera: "0;0;1".into(), idle: true }
    }

    fn started(steps: usize) -> Editor {
        let mut e = Editor::new("test", recipe(steps), PathBuf::from("copy.ldr"));
        let a = e.update(&now(0));
        assert_eq!(a.camera.as_deref(), Some("0.6;1;0.5"), "the start view");
        e
    }

    fn recorded(title: &str, actions: &[&str], expect: &[&str]) -> Vec<Step> {
        vec![Step {
            title: title.into(),
            text: "drafted".into(),
            caption: Some("cap".into()),
            actions: actions.iter().map(|s| s.to_string()).collect(),
            still: true,
            expect: expect.iter().map(|s| s.to_string()).collect(),
        }]
    }

    #[test]
    fn recording_the_next_step_starts_where_the_model_is() {
        let mut e = started(0);
        e.record(0);
        assert_eq!(e.recipe.steps.len(), 1, "a first step to record into");
        assert!(e.update(&now(0)).queue.is_empty());
        let a = e.update(&now(0));
        assert_eq!(a.record, Some(true));
        e.finish(recorded("Add a gear", &["ui:Gear", "wait:10"], &["added:3647"]));
        let s = &e.recipe.steps[0];
        assert_eq!((s.title.as_str(), s.text.as_str()), ("Add a gear", "drafted"), "empty words take the draft");
        assert_eq!(s.expect, ["added:3647"]);
        // The next step goes on from here: nothing to undo or replay.
        e.record(1);
        assert!(e.update(&now(1)).queue.is_empty());
        assert_eq!(e.update(&now(1)).record, Some(true));
    }

    #[test]
    fn recording_again_keeps_the_words_and_marks_the_steps_after() {
        let mut e = started(3);
        e.position = 3;
        e.recipe.steps[1].text = "Mine.".into();
        // No mark this session: the start model opens again, and steps 1 plays quickly.
        e.record(1);
        let old = now(3);
        assert!(e.update(&old).reopen);
        e.reopened(PathBuf::from("copy.ldr"));
        assert!(e.update(&old).camera.is_none(), "the old copy, same path: still waiting");
        assert!(e.update(&now(0)).camera.is_some(), "the copy opened: its start view");
        let a = e.update(&now(0));
        assert_eq!(a.queue, ["select:0", "wait:0.4", MARK]);
        assert_eq!(e.update(&now(1)).record, Some(true));
        e.finish(recorded("New title", &["g", "wait:10"], &["moved:1"]));
        assert_eq!(e.recipe.steps[1].title, "step 1", "a title written stays");
        assert_eq!(e.recipe.steps[1].text, "Mine.");
        assert_eq!(e.recipe.steps[1].actions, ["g", "wait:10"]);
        assert!(e.stale[2] && !e.stale[1] && !e.stale[0]);
        // Back to step 1's start: undo to the mark kept when it was recorded.
        e.record(1);
        let a = e.update(&now(4));
        assert_eq!(a.queue, ["undo", "undo", "undo", MARK]);
        assert_eq!(a.camera.as_deref(), Some("0;0;1"));
    }

    #[test]
    fn play_from_here_plays_to_the_end() {
        let mut e = started(2);
        e.position = 1;
        e.play_from(1);
        assert!(e.update(&now(0)).queue.is_empty());
        let a = e.update(&now(0));
        assert_eq!(a.queue, ["select:1", "wait:2", MARK]);
        let mut busy = now(0);
        busy.idle = false;
        e.update(&busy);
        assert!(e.busy());
        e.update(&now(0));
        assert!(!e.busy());
        assert_eq!(e.position, 2);
    }

    #[test]
    fn show_me_plays_one_step_and_lists_what_could_not_play() {
        let mut e = started(3);
        e.position = 1;
        e.show(1);
        e.update(&now(0));
        let a = e.update(&now(0));
        assert_eq!(a.queue, ["select:1", "wait:2", MARK], "step 2 alone");
        let mut busy = now(0);
        busy.idle = false;
        trouble("select:1: not an action the app takes".into());
        e.update(&busy);
        e.update(&now(0));
        assert!(!e.busy());
        assert_eq!(e.position, 2, "at step 3's start");
        assert_eq!(e.played, ["Step 2: select:1: not an action the app takes"]);
        trouble("ignored: nothing plays".into());
        e.update(&now(0));
        assert_eq!(e.played.len(), 1, "trouble while not playing is not the editor's");
    }

    #[test]
    fn the_tour_leaves_the_model_where_the_editor_cannot_know() {
        let mut e = started(2);
        e.position = 2;
        e.toured();
        e.record(1);
        assert!(e.update(&now(0)).reopen, "from the start model again");
    }

    #[test]
    fn steps_move_and_delete_and_undo() {
        let mut e = started(3);
        e.swap_steps(0, 1);
        assert_eq!(e.recipe.steps[0].title, "step 1");
        assert!(e.stale.iter().all(|s| *s));
        e.delete_step(2);
        assert_eq!(e.recipe.steps.len(), 2);
        let (r, _) = e.history.pop().unwrap();
        assert_eq!(r.steps.len(), 3, "undo has the step back");
        e.checks[0][0].1 = false;
        e.sync_expect(0);
        assert!(e.recipe.steps[0].expect.is_empty(), "an unticked check is left out");
    }

    #[test]
    fn ids_are_file_names() {
        assert!(id_problem("").is_some());
        assert!(id_problem("Gear Train").is_some());
        assert!(id_problem("-x").is_some());
        assert!(id_problem("gear-train").is_some(), "taken");
        assert!(id_problem("a-new-one-9").is_none());
    }
}
