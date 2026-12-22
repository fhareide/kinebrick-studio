//! Recording a tutorial's steps (`docs/plans/tutorials.md` §11.3): what the author does in the
//! app, written as a recipe in the `--ui-actions` vocabulary, with checks suggested from what
//! changed and a first draft of the words.
//!
//! The log only listens, at the places that already see what happens:
//! - a press on a labelled control (from the frame's AccessKit output, as the tour finds
//!   controls) is `ui:<label>`;
//! - a keymap command's key ([`fired`], from [`crate::keymap::Keymap::pressed`]) is its verb
//!   (`g`, `hide`, `play`, …) or `press:<key>`;
//! - a scripted action that sets the app's state directly ([`scripted`]) is itself;
//! - the Palette's search text, a part put down (its snapped point: `hoverat:` then `click`), a
//!   move's keys, a camera drag and a click that selects a part are read from the app's state.
//!
//! What it can't turn into an action is written as a comment, `# not recorded: …`, so the gap
//! shows. `--record-steps out.ron` turns it on; the file is written as the steps go.

use crate::keymap::{Cmd, Keymap};
use crate::tutorial::{self, Recipe, Step};
use crate::tutorial_overlay::CMD_VERBS;
use egui::{Pos2, Rect, pos2};
use glam::DAffine3;
use std::cell::{Cell, RefCell};
use std::collections::BTreeSet;
use std::path::PathBuf;
use std::time::Instant;

/// The shortest and longest wait a pause becomes (seconds), and its step.
const WAIT_MIN: f64 = 0.5;
const WAIT_MAX: f64 = 3.0;
/// A step shorter than this gets a rest at its end (YouTube's chapters are at least 10 s).
pub const STEP_MIN: f64 = 10.0;

thread_local! {
    static ON: Cell<bool> = const { Cell::new(false) };
    static FIRED: RefCell<Vec<Cmd>> = const { RefCell::new(Vec::new()) };
    static SCRIPTED: RefCell<Vec<String>> = const { RefCell::new(Vec::new()) };
}

/// A keymap command's key was pressed (while a log is on).
pub fn fired(cmd: Cmd) {
    if ON.get() {
        FIRED.with(|f| f.borrow_mut().push(cmd));
    }
}

/// A scripted action ran (while a log is on). Only those that set the app's state directly are
/// kept: the rest (the pointer, a click, `search:`) are seen where they land.
pub fn scripted(a: &str) {
    if ON.get() && is_direct(a) {
        SCRIPTED.with(|s| s.borrow_mut().push(a.to_string()));
    }
}

/// Scripted verbs that skip the events the log listens to, so it takes them as they are.
fn is_direct(a: &str) -> bool {
    let verb = a.split_once(':').map_or(a, |(v, _)| v);
    CMD_VERBS.iter().any(|(v, _)| *v == a)
        || matches!(a, "build" | "simulate" | "tkeep" | "tcancel" | "tconn" | "tpivot" | "leave")
        || matches!(verb, "select" | "enter" | "taxis" | "ttype" | "tstep")
}

/// The verb a keymap command is written as: its own (`g`), else the key as pressed.
pub fn verb_of(cmd: Cmd) -> Option<String> {
    if let Some((v, _)) = CMD_VERBS.iter().find(|(_, c)| *c == cmd) {
        return Some(v.to_string());
    }
    Keymap::default().label(cmd).map(|k| format!("press:{k}"))
}

/// What the model is like, to compare a step's end with its start.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Snapshot {
    /// Each part's LDraw id (lower case, no `.dat`; `None`: not a library part) and placement.
    pub parts: Vec<(Option<String>, DAffine3)>,
    pub selection: BTreeSet<usize>,
    pub simulate: bool,
    pub playing: bool,
    /// The titles of the open panes.
    pub panes: Vec<String>,
}

/// Checks for the tour, from what changed between a step's start and end (plan §11.4). `cmd:`
/// is never suggested: a check on the result lets any way of doing the step pass.
pub fn suggest(start: &Snapshot, end: &Snapshot) -> Vec<String> {
    let mut out = Vec::new();
    // Parts added: a new id, or more of one.
    let count = |s: &Snapshot, id: &str| s.parts.iter().filter(|(p, _)| p.as_deref() == Some(id)).count();
    let mut seen = BTreeSet::new();
    for (id, _) in &end.parts {
        if let Some(id) = id
            && seen.insert(id.clone())
            && count(end, id) > count(start, id)
        {
            out.push(format!("added:{id}"));
        }
    }
    let mut changed = !out.is_empty();
    for (n, ((a, was), (b, now))) in start.parts.iter().zip(&end.parts).enumerate() {
        if a != b {
            continue;
        }
        if was.translation.distance(now.translation) > 1e-6 {
            out.push(format!("moved:{n}"));
            changed = true;
        } else if !was.matrix3.abs_diff_eq(now.matrix3, 1e-9) {
            out.push(format!("turned:{n}"));
            changed = true;
        }
    }
    if start.simulate != end.simulate {
        out.push(format!("mode:{}", if end.simulate { "simulate" } else { "build" }));
        changed = true;
    }
    if end.playing && !start.playing {
        out.push("playing".into());
        changed = true;
    }
    // A mode change shows that workspace's panes: not opened by the author.
    for p in end.panes.iter().filter(|_| start.simulate == end.simulate) {
        if !start.panes.contains(p) {
            out.push(format!("pane:{p}"));
            changed = true;
        }
    }
    if !changed && start.selection != end.selection {
        out.push(if end.selection.is_empty() {
            "selected-none".into()
        } else {
            format!("selected:{}", end.selection.iter().map(usize::to_string).collect::<Vec<_>>().join(","))
        });
    }
    out
}

/// A first draft of a step's title, text and caption from its actions (plan §11.9, 4): plain
/// sentences, keys as placeholders, for the author to rewrite.
pub fn draft(actions: &[String]) -> (String, String, String) {
    let mut d = Draft::default();
    let mut search: Option<&str> = None;
    let mut moving = false;
    let mut i = 0;
    while i < actions.len() {
        let a = actions[i].as_str();
        let (verb, arg) = a.split_once(':').unwrap_or((a, ""));
        match (verb, arg) {
            ("search", q) => search = Some(q),
            ("ui", label) => match search.take() {
                Some(q) if label.contains(&format!("({q}")) => d.say(
                    format!("In the Palette, search for {q} and click its tile."),
                    &format!("Add a {}", tile_name(label)),
                    "Click a tile",
                ),
                _ => d.say(format!("Click {label}."), label, label),
            },
            ("hoverat", _) if actions.get(i + 1).map(String::as_str) == Some("click") => {
                d.say("Point at where it goes: it snaps on. {key:click} to put it down.".into(), "Put it on", "{key:click}  Put it down");
                i += 1;
            }
            ("select", _) => d.say("Click the part to select it.".into(), "Select a part", "{key:click}  Select"),
            ("taxis", n) if moving => {
                let k = ["x", "y", "z"].get(n.trim_end_matches('s').parse::<usize>().unwrap_or(9)).copied().unwrap_or("x");
                d.said.push(format!("{{key:{k}}} keeps it on that axis."));
            }
            ("ttype", v) if moving => d.said.push(format!("Type {v}.")),
            ("tkeep", _) if moving => {
                d.said.push("{key:enter} keeps it there.".into());
                moving = false;
            }
            ("camera", _) => d.said.push("Turn the view to see it better.".into()),
            _ => {
                let keys = Keymap::default();
                let cmd = CMD_VERBS.iter().find(|(v, _)| *v == a).map(|(_, c)| *c).or_else(|| {
                    let k = arg.trim();
                    if verb == "press" { Cmd::ALL.iter().copied().find(|c| keys.label(*c).as_deref() == Some(k)) } else { None }
                });
                if let Some(c) = cmd {
                    moving |= c == Cmd::Grab;
                    let label = c.label().split(" (").next().unwrap_or(c.label()).to_string();
                    d.say(format!("Press {{key:{}}}: {}.", c.id(), lower_first(&label)), &label, &format!("{{key:{}}}  {label}", c.id()));
                } else if matches!(a, "build" | "simulate") {
                    let m = if a == "build" { "Build" } else { "Simulate" };
                    d.say(format!("Switch to {m}."), &format!("Switch to {m}"), m);
                }
            }
        }
        i += 1;
    }
    let title = d.title.unwrap_or_else(|| "A step".into());
    let caption = d.caption.unwrap_or_else(|| title.clone());
    (title, d.said.join(" "), caption)
}

/// A draft being written: its sentences, and the title and caption of the first thing done.
#[derive(Default)]
struct Draft {
    said: Vec<String>,
    title: Option<String>,
    caption: Option<String>,
}

impl Draft {
    fn say(&mut self, s: String, title: &str, caption: &str) {
        self.title.get_or_insert_with(|| title.to_string());
        self.caption.get_or_insert_with(|| caption.to_string());
        self.said.push(s);
    }
}

/// A Palette tile's label without its part number (`Technic Gear 8 Tooth (3647)`).
fn tile_name(label: &str) -> String {
    label.rsplit_once(" (").map_or(label, |(n, _)| n).trim().to_string()
}

fn lower_first(s: &str) -> String {
    let mut c = s.chars();
    c.next().map(|f| f.to_lowercase().chain(c).collect()).unwrap_or_default()
}

/// One recorded step.
struct Rec {
    /// Each action and when it was done (seconds since the log began).
    actions: Vec<(f64, String)>,
    start: Snapshot,
    began: f64,
}

/// What the app saw this frame, for [`StepLog::frame`].
pub struct Frame<'a> {
    pub now: Snapshot,
    /// The model is open and ready (the log starts then).
    pub ready: bool,
    /// The 3D view (points).
    pub view: Option<Rect>,
    /// Primary presses this frame (points), from the raw input.
    pub presses: &'a [Pos2],
    /// The Palette's search text.
    pub query: &'a str,
    /// The camera as `yaw;pitch;zoom` (zoom against the framed model), and whether a drag or
    /// scroll moved it this frame.
    pub camera: String,
    pub camera_moved: bool,
    /// A part was put down at this point (model coordinates).
    pub placed: Option<glam::DVec3>,
    /// A move or turn runs, and what its keys did this frame (as verbs: `taxis:1`, `ttype:-`,
    /// `tkeep`, …).
    pub transforming: bool,
    pub transform_keys: Vec<String>,
    /// A gizmo handle was grabbed (no action plays that back yet).
    pub gizmo: bool,
    /// Clicks here are not the tutorial's (the Tutorial editor's own pane).
    pub ignore: Option<Rect>,
}

pub struct StepLog {
    /// Where the recipe is written as it goes (`--record-steps`); none: the editor takes it.
    out: Option<PathBuf>,
    model: String,
    simulate: bool,
    camera: Option<String>,
    steps: Vec<Rec>,
    /// The labelled controls that take a click, from the last frame (points).
    widgets: Vec<(String, Rect)>,
    clock: Option<Instant>,
    query: String,
    /// The camera was being dragged.
    orbit: bool,
    /// A click landed in the view: its result (a selection) is written when it comes.
    view_press: Option<u32>,
    last: Snapshot,
    /// Something changed since the file was written.
    dirty: bool,
    /// `ignore camera`: camera drags are not written.
    pub ignore_camera: bool,
}

impl StepLog {
    /// A log writing to `out` (none: kept for [`StepLog::take_steps`]), for the model `model`
    /// (the recipe names its file).
    pub fn new(out: Option<PathBuf>, model: String) -> Self {
        ON.set(true);
        Self {
            out,
            model,
            simulate: false,
            camera: None,
            steps: Vec::new(),
            widgets: Vec::new(),
            clock: None,
            query: String::new(),
            orbit: false,
            view_press: None,
            last: Snapshot::default(),
            dirty: false,
            ignore_camera: false,
        }
    }

    fn secs(&self) -> f64 {
        self.clock.map_or(0.0, |c| c.elapsed().as_secs_f64())
    }

    /// Reads the controls that take a click out of a frame's AccessKit update.
    pub fn read_widgets(&mut self, out: &egui::PlatformOutput) {
        let Some(update) = &out.accesskit_update else { return };
        self.widgets = update
            .nodes
            .iter()
            .filter(|(_, n)| n.supports_action(egui::accesskit::Action::Click))
            .filter_map(|(_, n)| {
                let label = n.label().or_else(|| n.value())?.split_whitespace().collect::<Vec<_>>().join(" ");
                let b = n.bounds()?;
                (!label.is_empty() && b.x1 > b.x0)
                    .then(|| (label, Rect::from_min_max(pos2(b.x0 as f32, b.y0 as f32), pos2(b.x1 as f32, b.y1 as f32))))
            })
            .collect();
    }

    /// The smallest labelled control under `p`. In the view, only a small one (the view's own
    /// buttons), so a click on the model isn't taken for a click on the view's panel.
    fn control_at(&self, p: Pos2, view: Option<Rect>) -> Option<&str> {
        self.widgets
            .iter()
            .filter(|(_, r)| r.contains(p))
            .filter(|(_, r)| view.is_none_or(|v| !v.contains(p) || r.area() < v.area() * 0.05))
            .min_by(|a, b| a.1.area().total_cmp(&b.1.area()))
            .map(|(l, _)| l.as_str())
    }

    /// Starts a new step (`step:N` in a scripted run, Record step in the editor).
    pub fn begin_step(&mut self) {
        let began = self.secs();
        match self.steps.last_mut() {
            Some(s) if s.actions.is_empty() => {
                s.start = self.last.clone();
                s.began = began;
            }
            _ => self.steps.push(Rec { actions: Vec::new(), start: self.last.clone(), began }),
        }
        self.dirty = true;
    }

    fn push(&mut self, a: String) {
        let at = self.secs();
        if self.steps.is_empty() {
            self.begin_step();
        }
        let Some(step) = self.steps.last_mut() else { return };
        // The search box's text as it ends up, not each key typed.
        if a.starts_with("search:")
            && let Some((t, last)) = step.actions.last_mut()
            && last.starts_with("search:")
        {
            *last = a;
            *t = at;
        // Digits typed into a move in a row are one `ttype:`.
        } else if let Some(more) = a.strip_prefix("ttype:")
            && let Some((t, last)) = step.actions.last_mut()
            && last.starts_with("ttype:")
        {
            last.push_str(more);
            *t = at;
        } else {
            step.actions.push((at, a));
        }
        self.dirty = true;
    }

    /// Looks at the frame: what the author did, and the model's state.
    pub fn frame(&mut self, f: Frame) {
        let fired: Vec<Cmd> = FIRED.with(|v| std::mem::take(&mut *v.borrow_mut()));
        let scripted: Vec<String> = SCRIPTED.with(|v| std::mem::take(&mut *v.borrow_mut()));
        if self.clock.is_none() {
            // Until the model is first ready, only how it is: the tutorial starts from there.
            // (A part put down later bakes its mesh, so the log goes on while it does.)
            self.simulate = f.now.simulate;
            self.camera = Some(f.camera.clone());
            self.query = f.query.to_string();
            self.last = f.now;
            for s in &mut self.steps {
                s.start = self.last.clone();
            }
            if f.ready {
                self.clock = Some(Instant::now());
                self.dirty = true;
            }
            return;
        }
        for &p in f.presses.iter().filter(|p| !f.ignore.is_some_and(|r| r.contains(**p))) {
            match self.control_at(p, f.view).map(str::to_string) {
                Some(label) => {
                    // A Palette tile (`… (3647)`) clicked with no search in the step yet: the tile
                    // is there because of the search box's text, so the step writes it first.
                    let searched = self.steps.last().is_some_and(|s| s.actions.iter().any(|(_, a)| a.starts_with("search:")));
                    if label.ends_with(')') && label.contains(" (") && !searched && !self.query.is_empty() {
                        self.push(format!("search:{}", self.query));
                    }
                    self.push(format!("ui:{label}"));
                    self.view_press = None;
                }
                None if f.view.is_some_and(|v| v.contains(p)) => self.view_press = Some(0),
                None => self.push(format!("# not recorded: a click at {:.0};{:.0} on no labelled control", p.x, p.y)),
            }
        }
        if f.query != self.query {
            self.query = f.query.to_string();
            self.push(format!("search:{}", self.query));
        }
        let scripted_now = !scripted.is_empty();
        for a in scripted {
            if a.starts_with("select:") || a.starts_with("enter:") {
                self.view_press = None;
            }
            self.push(a);
        }
        let mut seen = BTreeSet::new();
        for c in fired {
            // Esc during a move puts it back (seen below), not "select none".
            if !seen.insert(c) || (f.transforming && c == Cmd::SelectNone) {
                continue;
            }
            match verb_of(c) {
                Some(v) => self.push(v),
                None => self.push(format!("# not recorded: {} (no key)", c.label())),
            }
        }
        // A move's own keys, unless a scripted action gave them (it is written as it is).
        if !scripted_now {
            for k in f.transform_keys {
                self.push(k);
            }
        }
        if f.gizmo {
            self.push("# not recorded: dragged a gizmo handle".into());
        }
        if let Some(p) = f.placed {
            self.push(format!("hoverat:{};{};{}", num(p.x), num(p.y), num(p.z)));
            self.push("click".into());
            self.view_press = None;
        }
        // A click in the view: the part it selected, a few frames on.
        if let Some(n) = self.view_press {
            if f.now.selection != self.last.selection {
                let sel: Vec<usize> = f.now.selection.iter().copied().collect();
                match sel[..] {
                    [one] => self.push(format!("select:{one}")),
                    [] => self.push("# not recorded: a click on nothing (selects nothing)".into()),
                    _ => self.push("# not recorded: a click that selected several parts".into()),
                }
                self.view_press = None;
            } else {
                self.view_press = (n < 10).then_some(n + 1);
            }
        }
        // A camera drag is written when it ends, as where it left the camera.
        if f.camera_moved {
            self.orbit = true;
        } else if std::mem::take(&mut self.orbit) && !self.ignore_camera {
            self.push(format!("camera:{}", f.camera));
        }
        if f.now != self.last {
            self.last = f.now;
            self.dirty = true;
        }
        if self.dirty {
            self.dirty = false;
            if let Err(e) = self.write() {
                eprintln!("record-steps: {e}");
            }
        }
    }

    /// The recipe so far: each step's actions with the author's pauses as waits, its checks from
    /// what changed, and a first draft of its words.
    pub fn recipe(&self) -> Recipe {
        let steps = self
            .steps
            .iter()
            .enumerate()
            .map(|(i, s)| {
                let end = self.steps.get(i + 1).map_or(&self.last, |n| &n.start);
                let ends = self.steps.get(i + 1).map_or(self.secs(), |n| n.began);
                let actions = with_waits(&s.actions, ends);
                let plain: Vec<String> = s.actions.iter().map(|(_, a)| a.clone()).collect();
                let (title, text, caption) = draft(&plain);
                Step { title, text, caption: Some(caption), actions, still: true, expect: suggest(&s.start, end) }
            })
            .collect();
        Recipe {
            title: "Kinebrick Studio: ".into(),
            summary: String::new(),
            model: self.model.clone(),
            camera: self.camera.clone(),
            simulate: self.simulate,
            thumbnail: None,
            steps,
        }
    }

    /// The steps recorded, as [`StepLog::recipe`] has them; the log stops.
    pub fn take_steps(mut self) -> Vec<Step> {
        let steps = self.recipe().steps;
        self.out = None;
        steps
    }

    fn write(&self) -> Result<(), String> {
        let Some(out) = &self.out else { return Ok(()) };
        let text = tutorial::to_ron(&self.recipe(), "Recorded with --record-steps: rewrite the words, check the actions.");
        std::fs::write(out, text).map_err(|e| format!("{}: {e}", out.display()))
    }
}

impl Drop for StepLog {
    fn drop(&mut self) {
        let _ = self.write();
        ON.set(false);
    }
}

/// A coordinate as short as it reads (`-20`, `12.5`).
fn num(v: f64) -> String {
    let r = (v * 100.0).round() / 100.0;
    let r = if r == 0.0 { 0.0 } else { r };
    format!("{r}")
}

/// A pause as a wait: rounded to half a second, between [`WAIT_MIN`] and [`WAIT_MAX`].
fn wait(secs: f64) -> f64 {
    ((secs * 2.0).round() / 2.0).clamp(WAIT_MIN, WAIT_MAX)
}

/// The step's actions with a wait after each for the pause that followed it, and a rest at the
/// end that brings the step to [`STEP_MIN`].
fn with_waits(actions: &[(f64, String)], ends: f64) -> Vec<String> {
    let mut out = Vec::new();
    let mut total = 0.0;
    for (i, (at, a)) in actions.iter().enumerate() {
        out.push(a.clone());
        if a.starts_with('#') {
            continue;
        }
        let next = actions[i + 1..].iter().find(|(_, a)| !a.starts_with('#')).map_or(ends, |(t, _)| *t);
        // A click and a part held over its place rest a second, so the viewer sees them.
        let w =
            if a == "click" || a.starts_with("hoverat:") || i + 1 == actions.len() { wait(next - at).max(1.0) } else { wait(next - at) };
        total += w;
        out.push(format!("wait:{w}"));
    }
    if total < STEP_MIN
        && let Some(last) = out.iter_mut().rev().find(|a| a.starts_with("wait:"))
    {
        let w: f64 = last["wait:".len()..].parse().unwrap_or(0.0);
        *last = format!("wait:{}", w + STEP_MIN - total);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DVec3;

    fn part(id: &str, at: DVec3) -> (Option<String>, DAffine3) {
        (Some(id.into()), DAffine3::from_translation(at))
    }

    fn frame<'a>(now: &Snapshot, presses: &'a [Pos2], query: &'a str) -> Frame<'a> {
        Frame {
            now: now.clone(),
            ready: true,
            view: Some(Rect::from_min_max(pos2(300.0, 0.0), pos2(1600.0, 1000.0))),
            presses,
            query,
            camera: "0.6;1;0.5".into(),
            camera_moved: false,
            placed: None,
            transforming: false,
            transform_keys: Vec::new(),
            gizmo: false,
            ignore: None,
        }
    }

    /// The shipped `gear-train` done through the log (the events the app would hand it) gives
    /// its own actions and checks back.
    #[test]
    fn recording_gear_train_gives_its_recipe_back() {
        let dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data/tutorials");
        let want = tutorial::load(&dir.join("gear-train.ron")).unwrap();
        let out = std::env::temp_dir().join(format!("step-log-test-{}.ron", std::process::id()));
        let mut log = StepLog::new(Some(out.clone()), "gear-train.ldr".into());
        let tiles = [("Technic Gear 8 Tooth (3647)", 3647), ("Technic Gear 24 Tooth with Single Axle Hole (3648b)", 3648)];
        log.widgets = vec![
            (tiles[0].0.into(), Rect::from_min_size(pos2(20.0, 100.0), egui::vec2(60.0, 60.0))),
            (tiles[1].0.into(), Rect::from_min_size(pos2(20.0, 170.0), egui::vec2(60.0, 60.0))),
            ("Simulate".into(), Rect::from_min_size(pos2(800.0, 5.0), egui::vec2(80.0, 24.0))),
            // A big labelled panel round the view: a click on the model is not a click on it.
            ("Viewport".into(), Rect::from_min_max(pos2(300.0, 0.0), pos2(1600.0, 1000.0))),
        ];
        let mut now = Snapshot { parts: vec![(Some("32278".into()), DAffine3::IDENTITY)], ..Default::default() };
        let mut f = frame(&now, &[], "");
        f.ready = false;
        log.frame(f);
        log.frame(frame(&now, &[], ""));
        let mut query = "";
        for (i, (label, n)) in tiles.iter().enumerate() {
            log.begin_step();
            query = if i == 0 { "3647" } else { "3648" };
            log.frame(frame(&now, &[], query));
            log.frame(frame(&now, &[pos2(50.0, 130.0 + 70.0 * i as f32)], query));
            let at = if i == 0 { DVec3::new(0.0, 0.0, -20.0) } else { DVec3::new(40.0, 0.0, -20.0) };
            now.parts.push((Some(if *n == 3647 { "3647".into() } else { "3648b".into() }), DAffine3::from_translation(at)));
            let press = [pos2(900.0, 500.0)];
            let mut f = frame(&now, &press, query);
            f.placed = Some(at);
            log.frame(f);
            let _ = label;
        }
        log.begin_step();
        log.frame(frame(&now, &[pos2(840.0, 15.0)], query));
        now.simulate = true;
        log.frame(frame(&now, &[], query));
        log.begin_step();
        scripted("play");
        now.playing = true;
        log.frame(frame(&now, &[], query));
        let got = log.recipe();
        let bare = |v: &[String]| v.iter().filter(|a| !a.starts_with("wait:")).cloned().collect::<Vec<_>>();
        assert_eq!(got.steps.len(), want.steps.len());
        for (g, w) in got.steps.iter().zip(&want.steps) {
            assert_eq!(bare(&g.actions), bare(&w.actions), "{}", w.title);
            assert_eq!(g.expect, w.expect, "{}", w.title);
            tutorial::expand(&g.text, &Keymap::default()).unwrap();
        }
        assert_eq!(got.camera.as_deref(), Some("0.6;1;0.5"));
        drop(log);
        let written = tutorial::load(&out).unwrap();
        assert_eq!(written.steps.len(), want.steps.len());
        let _ = std::fs::remove_file(out);
    }

    #[test]
    fn a_tile_clicked_without_a_search_writes_the_search_it_needs() {
        let mut log = StepLog::new(None, "m.ldr".into());
        log.widgets = vec![("Technic Gear 8 Tooth (3647)".into(), Rect::from_min_size(pos2(20.0, 100.0), egui::vec2(60.0, 60.0)))];
        let now = Snapshot::default();
        // The search box already says 3647 when recording starts (a step recorded again).
        let mut f = frame(&now, &[], "3647");
        f.ready = false;
        log.frame(f);
        log.frame(frame(&now, &[], "3647"));
        log.begin_step();
        log.frame(frame(&now, &[pos2(50.0, 130.0)], "3647"));
        let acts: Vec<String> = log.take_steps().remove(0).actions.into_iter().filter(|a| !a.starts_with("wait:")).collect();
        assert_eq!(acts, ["search:3647", "ui:Technic Gear 8 Tooth (3647)"]);
    }

    #[test]
    fn every_command_verb_shows_its_own_key() {
        let keys = Keymap::default();
        for (verb, cmd) in CMD_VERBS {
            assert_eq!(verb_of(*cmd).as_deref(), Some(*verb), "{verb}");
            assert_eq!(crate::tutorial_overlay::keys_of(verb), keys.label(*cmd).into_iter().collect::<Vec<_>>(), "{verb}");
        }
        // A command with no verb of its own is its key, which `press:` plays and shows.
        let other = Cmd::ALL.iter().copied().find(|c| !CMD_VERBS.iter().any(|(_, k)| k == c) && keys.label(*c).is_some()).unwrap();
        let v = verb_of(other).unwrap();
        assert_eq!(crate::tutorial_overlay::keys_of(&v), vec![keys.label(other).unwrap()]);
        assert!(crate::keymap::Chord::parse(&v["press:".len()..]).is_some(), "{v}");
    }

    #[test]
    fn checks_come_from_what_changed() {
        let start = Snapshot { parts: vec![part("32278", DVec3::ZERO), part("3705", DVec3::X)], ..Default::default() };
        let mut end = start.clone();
        end.parts.push(part("3647", DVec3::Z));
        assert_eq!(suggest(&start, &end), ["added:3647"]);
        let mut end = start.clone();
        end.parts[1].1 = DAffine3::from_translation(DVec3::Y);
        end.selection = [1].into();
        assert_eq!(suggest(&start, &end), ["moved:1"], "a move doesn't also ask for the selection");
        let mut end = start.clone();
        end.parts[0].1 = DAffine3::from_rotation_z(1.0);
        assert_eq!(suggest(&start, &end), ["turned:0"]);
        let end = Snapshot { simulate: true, playing: true, panes: vec!["Mechanism".into()], ..start.clone() };
        assert_eq!(suggest(&start, &end), ["mode:simulate", "playing"], "Simulate's own panes are not asked for");
        let end = Snapshot { panes: vec!["Mechanism".into()], ..start.clone() };
        assert_eq!(suggest(&start, &end), ["pane:Mechanism"]);
        let end = Snapshot { selection: [0, 1].into(), ..start.clone() };
        assert_eq!(suggest(&start, &end), ["selected:0,1"]);
        let was = Snapshot { selection: [0].into(), ..start.clone() };
        assert_eq!(suggest(&was, &start), ["selected-none"]);
        assert!(suggest(&start, &start).is_empty());
    }

    #[test]
    fn pauses_become_waits_and_a_short_step_rests_to_ten_seconds() {
        let acts = vec![(0.0, "search:3647".to_string()), (0.2, "search:3647".to_string()), (7.0, "ui:Simulate".to_string())];
        let out = with_waits(&acts, 7.4);
        assert_eq!(out, ["search:3647", "wait:0.5", "search:3647", "wait:3", "ui:Simulate", "wait:6.5"]);
        let long = vec![(0.0, "play".to_string()), (12.0, "undo".to_string())];
        assert_eq!(with_waits(&long, 30.0), ["play", "wait:3", "undo", "wait:7"]);
        assert_eq!(with_waits(&[(0.0, "# not recorded: x".to_string())], 1.0), ["# not recorded: x"]);
    }

    #[test]
    fn a_draft_says_what_was_done() {
        let a = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        let (title, text, caption) = draft(&a(&["search:3647", "ui:Technic Gear 8 Tooth (3647)", "hoverat:0;0;-20", "click"]));
        assert_eq!(title, "Add a Technic Gear 8 Tooth");
        assert_eq!(
            text,
            "In the Palette, search for 3647 and click its tile. Point at where it goes: it snaps on. {key:click} to put it down."
        );
        assert_eq!(caption, "Click a tile");
        let (title, text, caption) = draft(&a(&["play"]));
        assert_eq!((title.as_str(), caption.as_str()), ("Play / pause", "{key:play}  Play / pause"));
        assert_eq!(text, "Press {key:play}: play / pause.");
        let (_, text, _) = draft(&a(&["g", "taxis:1", "ttype:-16", "tkeep"]));
        assert_eq!(text, "Press {key:grab}: move freely. {key:y} keeps it on that axis. Type -16. {key:enter} keeps it there.");
        let (title, text, _) = draft(&a(&["ui:Simulate"]));
        assert_eq!((title.as_str(), text.as_str()), ("Simulate", "Click Simulate."));
        // Every draft's placeholders name real keys.
        let (_, text, caption) = draft(&a(&["play", "g", "taxis:2", "tkeep", "hide", "undo", "press:Ctrl+G"]));
        tutorial::expand(&text, &Keymap::default()).unwrap();
        tutorial::expand(&caption, &Keymap::default()).unwrap();
    }
}
