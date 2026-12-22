//! The guided tour (`docs/plans/tutorials.md` §7): a tutorial's recipe run in the app, one step at
//! a time, on a card over the view. The user does each step with their own keys; the tour moves on
//! when the step's `expect` checks pass (a step without any gets a Next button).
//!
//! **Show me** plays the step's actions (as the video does), then puts the model back as it was
//! at the step's start, so the user can do it themselves: as many undos as the actions added,
//! the selection and the mode as they were.
//!
//! Help › Tutorials starts one on a copy of its model ([`crate::examples::working_copy`]).

use crate::keymap::{Cmd, Keymap};
use crate::tutorial::{self, Expect, Recipe, Span};
use crate::{theme, tutorial_overlay};
use egui::{Color32, Pos2, Rect, Stroke, pos2};
use glam::DAffine3;
use kb_mesh::{MeshKey, SceneInstance};
use std::cell::{Cell, RefCell};
use std::collections::{BTreeSet, VecDeque};
use std::path::PathBuf;
use std::time::{Duration, Instant};

/// How long a passed step shows its tick before the next one comes.
const PASSED_SECS: f32 = 1.2;
/// How long Show me rests on the result before putting the model back.
const REST_SECS: f32 = 1.0;
/// The card's width (points).
const CARD_W: f32 = 340.0;
/// Room above the card for the view's own buttons and figures at its top right (points).
const CARD_TOP: f32 = 96.0;

thread_local! {
    /// The keymap commands whose key was pressed since the tour last looked.
    static FIRED: RefCell<Vec<Cmd>> = const { RefCell::new(Vec::new()) };
    /// Tours open (a new one is made before the old one goes): presses are noted while any is.
    static LISTENING: Cell<u32> = const { Cell::new(0) };
}

/// Notes that `cmd`'s key was pressed (from [`Keymap::pressed`]), while a tour is open.
pub fn fired(cmd: Cmd) {
    if LISTENING.get() > 0 {
        FIRED.with(|f| f.borrow_mut().push(cmd));
    }
}

fn take_fired() -> Vec<Cmd> {
    FIRED.with(|f| std::mem::take(&mut *f.borrow_mut()))
}

/// The recipes in `data/tutorials`, read when first asked for ([`Tour::list`]).
static LIST: std::sync::Mutex<Option<Recipes>> = std::sync::Mutex::new(None);

/// Each recipe in `data/tutorials` with its id (the file name).
pub type Recipes = std::sync::Arc<Vec<(String, Recipe)>>;

/// What the model is like now, for the checks.
pub struct Now<'a> {
    pub selection: &'a BTreeSet<usize>,
    pub instances: &'a [SceneInstance],
    pub simulate: bool,
    pub playing: bool,
    /// Undo entries on the stack.
    pub undo: usize,
    /// Whether the pane with that title is open.
    pub pane_open: &'a dyn Fn(&str) -> bool,
}

/// The model at a step's start: what `moved:` compares with, and what Show me puts back.
#[derive(Default)]
struct Start {
    selection: BTreeSet<usize>,
    xforms: Vec<DAffine3>,
    undo: usize,
    simulate: bool,
}

/// Show me, running.
struct Show {
    /// The step's actions still to go.
    actions: VecDeque<String>,
    /// A `wait:` until then.
    until: Option<Instant>,
    /// The actions are done: resting on the result, then putting the model back.
    rest: Option<Instant>,
}

/// What the card asks of the app this frame.
#[derive(Default)]
pub struct Asks {
    pub close: bool,
}

pub struct Tour {
    recipe: Recipe,
    /// The working copy the tour opened; the tour starts once it is the model shown.
    pub path: PathBuf,
    /// The step shown; `steps.len()` is the end card.
    step: usize,
    /// The model was ready and the tour has begun.
    started: bool,
    start: Start,
    /// Each check of the step, passed or not (a passed `cmd:` stays passed).
    passed: Vec<bool>,
    /// When every check of the step passed.
    done_at: Option<Instant>,
    show: Option<Show>,
    /// The camera to set (`yaw;pitch;zoom`), taken by the app.
    pub camera: Option<String>,
    /// Ask the app for this mode (Simulate: true), taken by the app.
    pub mode: Option<bool>,
    /// The controls drawn last frame, for `ui:` (from AccessKit, as the recorder reads them).
    widgets: tutorial_overlay::Overlay,
    /// Where the card was drawn last frame (its own controls are no target for `ui:`).
    card: Rect,
    /// The card's Back, Skip or Next: the step to go to, taken in [`Tour::update`].
    go: Option<usize>,
    /// Something Show me could not do, for the app's message line.
    pub problem: Option<String>,
}

impl Tour {
    pub fn new(recipe: Recipe, path: PathBuf) -> Self {
        LISTENING.set(LISTENING.get() + 1);
        Self {
            camera: recipe.camera.clone(),
            mode: Some(recipe.simulate),
            recipe,
            path,
            step: 0,
            started: false,
            start: Start::default(),
            passed: Vec::new(),
            done_at: None,
            show: None,
            widgets: tutorial_overlay::Overlay::default(),
            card: Rect::NOTHING,
            go: None,
            problem: None,
        }
    }

    /// The tutorials Help › Tutorials lists: id and title, in file order.
    pub fn list() -> Recipes {
        let mut list = LIST.lock().unwrap_or_else(|e| e.into_inner());
        list.get_or_insert_with(|| {
            let Some(dir) = tutorial::dir() else { return Default::default() };
            std::sync::Arc::new(
                tutorial::load_all(&dir)
                    .into_iter()
                    .filter_map(|(id, r)| match r {
                        Ok(r) => Some((id, r)),
                        Err(e) => {
                            eprintln!("tutorial {id}: {e}");
                            None
                        }
                    })
                    .collect(),
            )
        })
        .clone()
    }

    /// Reads the recipes again (the Tutorial editor saved one).
    pub fn reload() {
        *LIST.lock().unwrap_or_else(|e| e.into_inner()) = None;
    }

    /// The model file a tutorial opens (under `data/help/models/`).
    pub fn model_path(r: &Recipe) -> Option<PathBuf> {
        crate::help::dir().map(|d| d.join("models").join(&r.model))
    }

    /// Show me is running.
    pub fn showing(&self) -> bool {
        self.show.is_some()
    }

    /// The tour's model is open and ready: it begins (first time) at its first step.
    pub fn begin(&mut self, now: &Now) {
        if !self.started {
            self.started = true;
            self.enter(0, now);
        }
    }

    pub fn started(&self) -> bool {
        self.started
    }

    fn enter(&mut self, step: usize, now: &Now) {
        self.step = step.min(self.recipe.steps.len());
        self.start = Start {
            selection: now.selection.clone(),
            xforms: now.instances.iter().map(|i| i.xform).collect(),
            undo: now.undo,
            simulate: now.simulate,
        };
        self.passed = vec![false; self.checks().len()];
        self.done_at = None;
        self.show = None;
        take_fired();
    }

    /// The step's checks (a bad one was caught by `--check-tutorials`; it is left out here).
    fn checks(&self) -> Vec<Expect> {
        self.recipe.steps.get(self.step).map_or(Vec::new(), |s| s.expect.iter().filter_map(|e| Expect::parse(e).ok()).collect())
    }

    /// Looks at the model: marks the checks that pass, and moves on a while after all have.
    pub fn update(&mut self, now: &Now) {
        if let Some(n) = self.go.take() {
            self.enter(n, now);
        }
        if !self.started || self.show.is_some() {
            take_fired();
            return;
        }
        let fired = take_fired();
        let checks = self.checks();
        for (i, c) in checks.iter().enumerate() {
            let pass = match c {
                Expect::Cmd(cmd) => fired.contains(cmd),
                Expect::Selected(list) => now.selection.iter().copied().eq(list.iter().copied().collect::<BTreeSet<_>>()),
                Expect::SelectedNone => now.selection.is_empty(),
                Expect::Moved(n) => match (now.instances.get(*n), self.start.xforms.get(*n)) {
                    (Some(i), Some(was)) => i.xform.translation.distance(was.translation) > 1e-6,
                    _ => false,
                },
                Expect::Turned(n) => match (now.instances.get(*n), self.start.xforms.get(*n)) {
                    (Some(i), Some(was)) => !i.xform.matrix3.abs_diff_eq(was.matrix3, 1e-9),
                    _ => false,
                },
                Expect::Simulate(on) => now.simulate == *on,
                Expect::Pane(title) => (now.pane_open)(title),
                Expect::Playing => now.playing,
                Expect::Added(stem) => now.instances.iter().any(|i| matches!(&i.mesh, MeshKey::Library(p) if p.stem() == stem)),
            };
            // A command is an event: once seen, it stays done. The rest are states.
            self.passed[i] = if matches!(c, Expect::Cmd(_)) { self.passed[i] || pass } else { pass };
        }
        let all = !checks.is_empty() && self.passed.iter().all(|p| *p);
        match (all, self.done_at) {
            (true, None) => self.done_at = Some(Instant::now()),
            (true, Some(at)) if at.elapsed().as_secs_f32() >= PASSED_SECS => self.enter(self.step + 1, now),
            (false, _) => self.done_at = None,
            _ => {}
        }
    }

    /// Starts Show me: the step's actions, from the next [`Tour::feed`].
    fn show_me(&mut self) {
        if let Some(step) = self.recipe.steps.get(self.step) {
            self.show = Some(Show { actions: step.actions.iter().cloned().collect(), until: None, rest: None });
        }
    }

    /// Show me's next action for the app's queue, if any is due: the step's actions one at a time
    /// (`wait:` on the clock), then the undos and selection that put the model back.
    pub fn feed(&mut self, queue: &mut VecDeque<String>, now: &Now) {
        let Some(show) = &mut self.show else { return };
        if !queue.is_empty() || show.until.is_some_and(|t| Instant::now() < t) {
            return;
        }
        show.until = None;
        if let Some(rest) = show.rest {
            if rest.elapsed().as_secs_f32() < REST_SECS {
                return;
            }
            // Put the model back as it was at the step's start.
            for _ in self.start.undo..now.undo {
                queue.push_back("undo".into());
            }
            // A step that undid something: redo it.
            for _ in now.undo..self.start.undo {
                queue.push_back("redo".into());
            }
            if now.simulate != self.start.simulate {
                queue.push_back(if self.start.simulate { "simulate" } else { "build" }.into());
            }
            queue.push_back("none".into());
            for n in &self.start.selection {
                queue.push_back(format!("select:{n}"));
            }
            self.show = None;
            take_fired();
            return;
        }
        while let Some(a) = show.actions.pop_front() {
            if let Some(s) = a.strip_prefix("wait:") {
                show.until = Some(Instant::now() + Duration::from_secs_f32(s.parse().unwrap_or(0.0)));
                return;
            }
            // The video's own: no part of the tour.
            if ["caption:", "point:", "step:", "card:", "#"].iter().any(|w| a.starts_with(w)) {
                continue;
            }
            if let Some(c) = a.strip_prefix("camera:") {
                self.camera = Some(c.to_string());
                return;
            }
            if let Some(label) = a.strip_prefix("ui:") {
                match self.widgets.widget(label) {
                    Some(p) => {
                        queue.push_back(format!("pointer:{:.0};{:.0}", p.x, p.y));
                        queue.push_back("mousedown".into());
                        queue.push_back("mouseup".into());
                    }
                    None => self.problem = Some(format!("No control labelled “{label}” is in view.")),
                }
                return;
            }
            queue.push_back(a);
            return;
        }
        show.rest = Some(Instant::now());
    }

    /// The controls the frame drew (AccessKit is on while a tour runs); those in the Tutorial
    /// editor's pane (`editor`) are looked in last.
    pub fn read_widgets(&mut self, out: &egui::PlatformOutput, editor: Option<Rect>) {
        self.widgets.read_widgets(out);
        self.widgets.drop_widgets_in(self.card);
        if let Some(r) = editor {
            self.widgets.last_in(r);
        }
    }

    /// What the step points at (points): the control a `ui:` names, or a part `select:N` picks
    /// (placed by `part_at`; a rect of no size). `None`: it points nowhere (keys).
    pub fn target(&self, part_at: &dyn Fn(usize) -> Option<Pos2>) -> Option<Rect> {
        let step = self.recipe.steps.get(self.step)?;
        step.actions.iter().find_map(|a| match a.split_once(':') {
            Some(("ui", label)) => self.widgets.widget_rect(label),
            Some(("select" | "enter", n)) => part_at(n.trim().parse().ok()?).map(|p| Rect::from_min_max(p, p)),
            _ => None,
        })
    }

    /// Draws the card at the top right of `view` (points), and a ring round `target`.
    pub fn ui(&mut self, ctx: &egui::Context, view: Rect, keys: &Keymap, target: Option<Rect>) -> Asks {
        ctx.enable_accesskit();
        let mut asks = Asks::default();
        let total = self.recipe.steps.len();
        // Top right, or top left when what the step points at would be under it.
        let right = pos2(view.right() - CARD_W - theme::space::XL, view.top() + CARD_TOP);
        let height = if self.card.is_positive() { self.card.height() } else { 200.0 };
        let under = |at: Pos2| Rect::from_min_size(at, egui::vec2(CARD_W, height)).expand(24.0);
        let hidden = target.is_some_and(|t| under(right).intersects(t));
        let pos = if hidden { pos2(view.left() + theme::space::XL, right.y) } else { right };
        let mut go: Option<usize> = None;
        let mut show = false;
        let area = egui::Area::new(egui::Id::unique("tour card")).order(egui::Order::Foreground).fixed_pos(pos).show(ctx, |ui| {
            let frame = egui::Frame::new()
                // Opaque, as a toast: the view's bars must not show through.
                .fill(theme::P.card)
                .stroke(Stroke::new(1.0, theme::P.border))
                .corner_radius(theme::radius::CARD)
                .shadow(egui::Shadow { offset: [0, 4], blur: 16, spread: 0, color: Color32::from_black_alpha(90) })
                .inner_margin(theme::space::XL);
            frame.show(ui, |ui| {
                ui.set_width(CARD_W - 2.0 * theme::space::XL);
                ui.horizontal(|ui| {
                    let head = if !self.started {
                        "Opening the model…".to_string()
                    } else if self.step < total {
                        format!("STEP {} OF {total}", self.step + 1)
                    } else {
                        "DONE".to_string()
                    };
                    ui.label(egui::RichText::new(head).size(theme::size::CAPS).color(theme::P.accent));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.add(crate::kit::IconBtn::new(crate::kit::icon::X, "Close the tutorial")).clicked() {
                            asks.close = true;
                        }
                    });
                });
                ui.label(egui::RichText::new(name(&self.recipe.title)).size(theme::size::SMALL).color(theme::P.text_weak));
                ui.add_space(theme::space::M);
                if !self.started {
                    return;
                }
                let Some(step) = self.recipe.steps.get(self.step) else {
                    ui.label(egui::RichText::new("You have done it all.").size(theme::size::HEADING).family(theme::strong()));
                    ui.add_space(theme::space::S);
                    ui.label(egui::RichText::new(&self.recipe.summary).size(theme::size::BODY));
                    ui.add_space(theme::space::L);
                    ui.horizontal(|ui| {
                        if ui.add(crate::kit::Btn::ghost("Back")).clicked() {
                            go = Some(total - 1);
                        }
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.add(crate::kit::Btn::primary("Close")).clicked() {
                                asks.close = true;
                            }
                        });
                    });
                    return;
                };
                ui.label(egui::RichText::new(&step.title).size(theme::size::HEADING).family(theme::strong()));
                ui.add_space(theme::space::S);
                match tutorial::expand(&step.text, keys) {
                    Ok(spans) => text(ui, &spans),
                    Err(e) => {
                        ui.label(egui::RichText::new(e).color(theme::P.error));
                    }
                }
                // The checks: what is done, as ticks.
                let checks = self.checks();
                if checks.len() > 1 {
                    ui.add_space(theme::space::M);
                    for (c, done) in checks.iter().zip(&self.passed) {
                        let (mark, colour) = if *done { ("✔", theme::P.accent) } else { ("○", theme::P.text_weak) };
                        ui.horizontal(|ui| {
                            ui.label(egui::RichText::new(mark).color(colour));
                            ui.label(egui::RichText::new(check_label(c, keys)).size(theme::size::LABEL).color(theme::P.text_weak));
                        });
                    }
                }
                ui.add_space(theme::space::L);
                ui.horizontal(|ui| {
                    let busy = self.show.is_some();
                    ui.add_enabled_ui(!busy && self.step > 0, |ui| {
                        if ui.add(crate::kit::Btn::ghost("Back")).clicked() {
                            go = Some(self.step - 1);
                        }
                    });
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if self.done_at.is_some() {
                            ui.label(egui::RichText::new("✔ Done").color(theme::P.accent).family(theme::strong()));
                        } else if checks.is_empty() {
                            if ui.add_enabled(!busy, crate::kit::Btn::primary("Next")).clicked() {
                                go = Some(self.step + 1);
                            }
                        } else {
                            ui.add_enabled_ui(!busy, |ui| {
                                if ui.add(crate::kit::Btn::ghost("Skip")).clicked() {
                                    go = Some(self.step + 1);
                                }
                            });
                        }
                        let label = if busy { "Showing…" } else { "Show me" };
                        if ui.add_enabled(!busy && self.done_at.is_none(), crate::kit::Btn::secondary(label)).clicked() {
                            show = true;
                        }
                    });
                });
            });
        });
        self.card = area.response.rect;
        // Over the view's other floating bars (the context bar comes later and would be on top).
        ctx.move_to_top(area.response.layer_id);
        if go.is_some() {
            self.go = go;
        }
        if show {
            self.show_me();
        }
        // The ring round what the step points at, pulsing, while the user has it to do.
        if let Some(at) = target.filter(|_| self.started && self.show.is_none() && self.done_at.is_none() && self.step < total) {
            let t = ctx.input(|i| i.time) as f32;
            let k = 0.5 + 0.5 * (t * 3.0).sin();
            let painter = ctx.layer_painter(egui::LayerId::new(egui::Order::Foreground, egui::Id::unique("tour target")));
            let c = theme::P.accent;
            let stroke = Stroke::new(2.5, Color32::from_rgba_unmultiplied(c.r(), c.g(), c.b(), (120.0 + 120.0 * k) as u8));
            if at.area() > 0.0 {
                // A control: an outline round it.
                painter.rect_stroke(at.expand(3.0 + 3.0 * k), theme::radius::CARD, stroke, egui::StrokeKind::Outside);
            } else {
                painter.circle_stroke(at.center(), 16.0 + 6.0 * k, stroke);
            }
            ctx.request_repaint_after(Duration::from_millis(33));
        }
        if self.show.is_some() || self.done_at.is_some() || !self.started {
            ctx.request_repaint_after(Duration::from_millis(50));
        }
        asks
    }
}

impl Drop for Tour {
    fn drop(&mut self) {
        LISTENING.set(LISTENING.get().saturating_sub(1));
    }
}

/// The step's text as one label (one line for a screen reader), its keys as keycaps.
pub fn text(ui: &mut egui::Ui, spans: &[Span]) {
    let mut job = egui::text::LayoutJob::default();
    // Room between the lines for the keycaps' fill.
    let line_height = Some(20.0);
    let body = egui::TextFormat {
        font_id: egui::FontId::proportional(theme::size::BODY),
        color: theme::P.text,
        line_height,
        valign: egui::Align::Center,
        ..Default::default()
    };
    let key = egui::TextFormat {
        font_id: egui::FontId::monospace(11.5),
        color: theme::P.text,
        background: theme::P.raised_hover,
        expand_bg: 0.0,
        line_height,
        valign: egui::Align::Center,
        ..Default::default()
    };
    for s in spans {
        match s {
            Span::Text(t) => job.append(t, 0.0, body.clone()),
            // A little room each side inside the fill, so the letters do not touch its edge. In
            // front a no-break space in a tiny size (egui breaks a line after any other space,
            // which would leave a sliver of fill at the end of the line before), behind a thin one.
            Span::Key(k) => {
                let pad = egui::TextFormat { font_id: egui::FontId::monospace(4.0), ..key.clone() };
                job.append("\u{a0}", 0.0, pad);
                job.append(&format!("{k}\u{2009}"), 0.0, key.clone());
            }
        }
    }
    job.wrap.max_width = ui.available_width();
    ui.label(job);
}

/// A check in words, for the list of what is done.
fn check_label(c: &Expect, keys: &Keymap) -> String {
    match c {
        Expect::Cmd(cmd) => match keys.label(*cmd) {
            Some(k) => format!("{} ({k})", cmd.label()),
            None => cmd.label().to_string(),
        },
        Expect::Selected(list) => format!(
            "Select part{} {}",
            if list.len() > 1 { "s" } else { "" },
            list.iter().map(usize::to_string).collect::<Vec<_>>().join(", ")
        ),
        Expect::SelectedNone => "Select nothing".into(),
        Expect::Moved(_) => "Move it".into(),
        Expect::Turned(_) => "Turn it".into(),
        Expect::Simulate(true) => "Switch to Simulate".into(),
        Expect::Simulate(false) => "Switch to Build".into(),
        Expect::Pane(t) => format!("Open {t}"),
        Expect::Playing => "Play".into(),
        Expect::Added(p) => format!("Add a {p}"),
    }
}

/// A tutorial's title as the app shows it: without the "Kinebrick Studio: " the videos lead with.
pub fn name(title: &str) -> String {
    let t = title.strip_prefix("Kinebrick Studio:").unwrap_or(title).trim();
    let mut c = t.chars();
    c.next().map(|f| f.to_uppercase().chain(c).collect()).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DVec3;

    fn recipe() -> Recipe {
        let step = |title: &str, actions: &[&str], expect: &[&str]| tutorial::Step {
            title: title.into(),
            text: "Press {key:grab}.".into(),
            caption: None,
            actions: actions.iter().map(|a| a.to_string()).collect(),
            still: true,
            expect: expect.iter().map(|a| a.to_string()).collect(),
        };
        Recipe {
            title: "Kinebrick Studio: a test".into(),
            summary: "S".into(),
            model: "gears.ldr".into(),
            camera: None,
            simulate: false,
            thumbnail: None,
            steps: vec![
                step("Select", &["select:1", "wait:0.5"], &["selected:1"]),
                step("Move and undo", &["caption:x", "g", "ui:Nowhere", "undo"], &["moved:0", "cmd:undo"]),
                step("Look", &[], &[]),
            ],
        }
    }

    fn part(at: DVec3) -> SceneInstance {
        SceneInstance {
            mesh: MeshKey::Library(kb_ldraw::PartName::new("3648b.dat")),
            color: kb_ldraw::ColorCode(71),
            xform: DAffine3::from_translation(at),
            origin: (0, 0, 0),
            step: 0,
            assembly: None,
            parent: None,
        }
    }

    #[test]
    fn checks_tick_and_a_command_stays_ticked() {
        let no_panes = |_: &str| false;
        let inst = vec![part(DVec3::ZERO), part(DVec3::X)];
        let none = BTreeSet::new();
        let mut t = Tour::new(recipe(), PathBuf::from("a.ldr"));
        let n = Now { selection: &none, instances: &inst, simulate: false, playing: false, undo: 0, pane_open: &no_panes };
        t.begin(&n);
        t.update(&n);
        assert_eq!(t.passed, [false]);
        let sel = BTreeSet::from([1]);
        t.update(&Now { selection: &sel, instances: &inst, ..n });
        assert_eq!(t.passed, [true]);
        assert!(t.done_at.is_some(), "every check passed: the tick shows");

        // Step 2: moved compares with the step's start; a command, once pressed, stays done.
        t.go = Some(1);
        t.update(&Now { selection: &sel, instances: &inst, ..n });
        assert_eq!((t.step, t.passed.len()), (1, 2));
        fired(Cmd::Undo);
        t.update(&Now { selection: &sel, instances: &inst, ..n });
        assert_eq!(t.passed, [false, true]);
        let moved = vec![part(DVec3::Y), part(DVec3::X)];
        t.update(&Now { selection: &sel, instances: &moved, ..n });
        assert_eq!(t.passed, [true, true], "the undo stays ticked");
    }

    #[test]
    fn show_me_feeds_one_action_at_a_time() {
        let no_panes = |_: &str| false;
        let (sel, inst) = (BTreeSet::new(), vec![part(DVec3::ZERO), part(DVec3::X)]);
        let n = Now { selection: &sel, instances: &inst, simulate: false, playing: false, undo: 0, pane_open: &no_panes };
        let mut t = Tour::new(recipe(), PathBuf::from("a.ldr"));
        t.begin(&n);
        t.go = Some(1);
        t.update(&n);
        t.show_me();
        let mut q = VecDeque::new();
        t.feed(&mut q, &n);
        assert_eq!(q, ["g"], "the caption is the video's: left out");
        t.feed(&mut q, &n);
        assert_eq!(q.len(), 1, "the next waits for the queue to empty");
        q.clear();
        t.feed(&mut q, &n);
        assert!(q.is_empty() && t.problem.is_some(), "no control to click: said, not clicked");
        t.feed(&mut q, &n);
        assert_eq!(q, ["undo"]);
        assert!(t.showing());
    }

    #[test]
    fn names_drop_the_app() {
        assert_eq!(name("Kinebrick Studio: select, move and hide parts"), "Select, move and hide parts");
        assert_eq!(name("Gears"), "Gears");
    }
}
