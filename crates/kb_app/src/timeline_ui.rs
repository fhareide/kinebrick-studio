//! The Play pane: the Play tab in front (a knob per track, `play_ui`, plan
//! `docs/plans/play-controls.md`) and the timeline behind **Advanced** (plan
//! `docs/plans/sim-timeline.md`): play, the play head, and a track per
//! driven motor and part with its speed drawn as a line and its keys on it. Dragging on the ruler
//! scrubs; double-clicking a track adds a key; a key drags along it, and a click opens it to edit.
//! What is being dragged or typed is a working copy, written into the model when it settles.

use crate::help::HelpExt;
use crate::theme;
use crate::view::ModelView;
use egui::{Align2, Color32, FontId, Pos2, Rect, Sense, Shape, Stroke, StrokeKind, pos2, vec2};
use kb_mech::Mechanism;
use kb_sim::timeline::{Key, PART_SPEED, Target, Timeline, Track};

/// The track headers' width.
const HEAD_W: f32 = 230.0;
/// What a track's header keeps clear of its name, for Edit and remove.
const BUTTONS_W: f32 = 70.0;
const RULER_H: f32 = 24.0;
const ROW_H: f32 = 46.0;
/// Space at the lanes' ends, so the keys there show whole.
const PAD: f32 = 8.0;
/// How near (px) the pointer must be to a key to take it.
const KEY_HIT: f32 = 8.0;

/// What the pane keeps between frames.
#[derive(Default)]
pub struct State {
    /// The key open for editing (track, key), and where it is on screen.
    open: Option<(usize, usize, Pos2)>,
    /// The key being dragged (track, key).
    drag: Option<(usize, usize)>,
    /// Changed and not written yet (a drag, a field being typed in): drawn instead of the model's.
    working: Option<Timeline>,
    /// The Advanced tab (the timeline) is in front instead of Play.
    pub advanced: bool,
    /// The Balls tab is in front (it doesn't change what runs the model).
    pub balls: bool,
    play: crate::play_ui::State,
    /// The camera key open for editing, and where it is on screen.
    cam_open: Option<(usize, Pos2)>,
    /// The camera key being dragged.
    cam_drag: Option<usize>,
}

/// What the pane asks for this frame.
#[derive(Debug, Default)]
pub struct Act {
    /// Write this timeline into the model (one undo entry with this label).
    pub set: Option<(Timeline, &'static str)>,
    /// Play with this timeline, not written yet (a knob being turned).
    pub live: Option<Timeline>,
    /// Pose the mechanism at this time on the timeline.
    pub seek: Option<f64>,
    /// Move a cached ball run's play head to this time of the run (s).
    pub ball_seek: Option<f64>,
    /// Select this graph part (a track's name was clicked).
    pub select: Option<u32>,
    pub play: bool,
    pub reset: bool,
    pub keep_pose: bool,
    /// Set controller `k` (in [`kb_sim::controls::Controls::list`]) to this setting.
    pub control: Option<(usize, i32)>,
    /// The graph part to light up (a controller's card or handle under the pointer).
    pub hot: Option<u32>,
    /// Open the Program pane on this hub (its part id; a hub's card).
    pub edit_program: Option<String>,
    /// Set a camera key at this time to the view as it is now (one undo entry).
    pub camera_key: Option<f64>,
    /// Look as this camera key does.
    pub camera_look: Option<kb_sim::camera_path::CamKey>,
}

/// How a track's values read.
#[derive(Clone, Copy, PartialEq)]
enum Unit {
    /// A motor: share of its rated speed (or, with Real motors, of full power).
    Share,
    Rpm,
    /// A slide: LDU/s.
    Ldu,
    /// A pump run as a motor: strokes a minute, with no direction.
    Strokes,
}

impl Unit {
    fn of(target: Target, mech: &Mechanism) -> Self {
        match target {
            Target::Motor(_) | Target::FreeMotor(_) => Unit::Share,
            Target::Part { body, .. } if mech.bodies.get(body as usize).is_some_and(|b| b.axis.is_none()) => Unit::Ldu,
            Target::Part { .. } => Unit::Rpm,
            Target::Pump { .. } => Unit::Strokes,
        }
    }

    /// The value shown for `v` (unsigned: the direction is shown apart).
    fn shown(self, v: f64) -> f64 {
        if self == Unit::Share { v.abs() * 100.0 } else { v.abs() }
    }

    fn stored(self, shown: f64) -> f64 {
        if self == Unit::Share { shown / 100.0 } else { shown }
    }

    fn suffix(self) -> &'static str {
        match self {
            Unit::Share => " %",
            Unit::Rpm => " rpm",
            Unit::Ldu => " LDU/s",
            Unit::Strokes => " strokes/min",
        }
    }

    fn max(self) -> f64 {
        match self {
            Unit::Share => 200.0,
            Unit::Rpm => 600.0,
            Unit::Ldu => 400.0,
            Unit::Strokes => 300.0,
        }
    }

    /// A speed to start from when a stopped key is set going.
    fn default(self) -> f64 {
        match self {
            Unit::Share => 1.0,
            Unit::Strokes => kb_sim::timeline::PUMP_SPEED,
            _ => PART_SPEED,
        }
    }

    fn text(self, v: f64) -> String {
        match (v == 0.0, self) {
            (true, _) => "Stop".to_string(),
            (false, Unit::Strokes) => format!("{:.0}{}", self.shown(v), self.suffix()),
            _ => format!("{}{:.0}{}", if v < 0.0 { "−" } else { "+" }, self.shown(v), self.suffix()),
        }
    }
}

/// The time (s since the run began) the play head shows.
pub(crate) fn now(m: &ModelView, mech: &Mechanism) -> f64 {
    m.model.balls.as_ref().and_then(|b| b.frame.as_ref()).map_or(mech.t, |f| f.mech_t)
}

/// The pane. `label` names a track's motor or part; `selected` is the selected part's graph part
/// and body when that body can turn or slide, else why it can't have a track.
pub fn pane(
    ui: &mut egui::Ui,
    st: &mut State,
    m: &ModelView,
    mech: &Mechanism,
    label: &dyn Fn(Target) -> String,
    selected: Result<Target, &str>,
    act: &mut Act,
) -> bool {
    // The tab in use is what runs the model, saved with it: the knobs (steady speeds) or the
    // timeline (its keys). Balls is a tab of its own, beside them: true when it shows (the caller
    // draws it).
    let keyed = m.model.timeline.keyed;
    st.advanced = keyed;
    ui.horizontal(|ui| {
        let mut adv = keyed;
        let play = ui.selectable_label(!st.balls && !adv, "Play");
        let timeline = ui.selectable_label(!st.balls && adv, "Advanced · Timeline");
        let balls = ui.selectable_label(st.balls, "Balls");
        if play
            .on_hover_text("The knobs run the model: each motor and driven part steady at its own speed times its knob")
            .help("play")
            .clicked()
        {
            (st.balls, adv) = (false, false);
        }
        if timeline
            .on_hover_text("The timeline runs the model: speed keys over time, the play head and scrubbing")
            .help("timeline")
            .clicked()
        {
            (st.balls, adv) = (false, true);
        }
        if balls.on_hover_text("Run balls through the model: what feeds them in, loops and batches").help("balls").clicked() {
            st.balls = true;
        }
        if adv != keyed {
            (st.open, st.drag, st.working, st.cam_open, st.cam_drag) = (None, None, None, None, None);
            let tl = Timeline { keyed: adv, ..m.model.timeline.clone() };
            act.set = Some((tl, if adv { "Use the timeline" } else { "Use the knobs" }));
        }
    });
    ui.separator();
    if st.balls {
        return true;
    }
    if !st.advanced {
        let head = m.model.timeline.position(now(m, mech));
        crate::play_ui::tab(ui, &mut st.play, m, mech, head, label, selected, act);
        return false;
    }
    // A working copy from another mechanism (rebuilt since) is dropped.
    if st.working.as_ref().is_some_and(|w| w.tracks.len() != m.model.timeline.tracks.len()) {
        (st.open, st.drag, st.working) = (None, None, None);
    }
    let mut tl = st.working.clone().unwrap_or_else(|| m.model.timeline.clone());
    let balls = m.model.balls.is_some();
    // A cached ball run scrubs through what it has computed: its time is the timeline's less where
    // the mechanism was when it started.
    let cache = m.model.balls.as_ref().and_then(|b| Some((b.cache_state()?, b.frame.as_ref().map_or(0.0, |f| f.mech_t - f.t))));
    let head = tl.position(now(m, mech));
    let mut commit: Option<&'static str> = None;

    transport(ui, m, &mut tl, head, act, &mut commit);
    ui.add_space(4.0);

    let lane_w = (ui.available_width() - HEAD_W).max(120.0);
    let x_of = |rect: Rect, length: f64, t: f64| rect.left() + PAD + (t / length.max(1e-6)) as f32 * (rect.width() - 2.0 * PAD);
    let t_of =
        |rect: Rect, length: f64, x: f32| (((x - rect.left() - PAD) / (rect.width() - 2.0 * PAD)) as f64 * length).clamp(0.0, length);

    // The ruler: seconds, and the play head's handle. Dragging on it scrubs.
    let ruler = ui
        .horizontal(|ui| {
            ui.add_space(HEAD_W - ui.spacing().item_spacing.x);
            ui.allocate_exact_size(vec2(lane_w, RULER_H), if balls && cache.is_none() { Sense::hover() } else { Sense::click_and_drag() })
        })
        .inner;
    let (rr, resp) = ruler;
    paint_ruler(ui.painter(), rr, tl.length, &|t| x_of(rr, tl.length, t));
    if let Some((c, offset)) = cache {
        // What is cached: a line along the ruler's foot.
        let (a, b) = (offset.clamp(0.0, tl.length), (offset + c.cached).clamp(0.0, tl.length));
        let y = rr.bottom() - 2.0;
        ui.painter()
            .line_segment([pos2(x_of(rr, tl.length, 0.0), y), pos2(x_of(rr, tl.length, tl.length), y)], Stroke::new(3.0, theme::P.sunken));
        ui.painter().line_segment([pos2(x_of(rr, tl.length, a), y), pos2(x_of(rr, tl.length, b), y)], Stroke::new(3.0, theme::P.ok));
    }
    // Collisions found (a sweep, or while playing): a red mark at each pair's first hit.
    let marks: Vec<(f32, f64)> = m.model.hits.iter().map(|h| tl.position(h.t)).map(|t| (x_of(rr, tl.length, t), t)).collect();
    for &(x, _) in &marks {
        let mark = Rect::from_min_max(pos2(x - 2.5, rr.top()), pos2(x + 2.5, rr.top() + 9.0));
        ui.painter().rect_filled(mark, 1.0, theme::P.error);
    }
    if let Some((c, offset)) = cache
        && (resp.clicked() || resp.dragged())
        && let Some(p) = resp.interact_pointer_pos()
    {
        act.ball_seek = Some((t_of(rr, tl.length, p.x) - offset).clamp(0.0, c.cached));
    } else if !balls
        && (resp.clicked() || resp.dragged())
        && let Some(p) = resp.interact_pointer_pos()
    {
        // A click on a mark goes to its hit.
        let mark = marks.iter().filter(|(x, _)| (x - p.x).abs() <= 5.0).min_by(|a, b| (a.0 - p.x).abs().total_cmp(&(b.0 - p.x).abs()));
        act.seek = Some(match mark {
            Some(&(_, t)) if resp.clicked() => t,
            _ => t_of(rr, tl.length, p.x),
        });
    }
    let resp = match marks.iter().find(|(x, _)| resp.hover_pos().is_some_and(|p| (x - p.x).abs() <= 5.0)) {
        Some(&(_, t)) => resp.on_hover_text(format!("Parts collide at {t:.2} s: click to go there (the Problems list names them)")),
        None => resp,
    };
    let _ = if cache.is_some() {
        resp.on_hover_text("Drag to scrub through the ball cache (the green line)")
    } else if balls {
        resp.on_hover_text("Balls are running: the play head can only reset.")
    } else {
        resp.on_hover_text("Drag to scrub")
    };
    let head_x = x_of(rr, tl.length, head);
    let head_colour = if balls && cache.is_none() { theme::P.text_weak } else { theme::P.accent };
    let painter = ui.painter().clone();
    let mut lanes_rect = rr;

    let mut opened = false;
    let scrolled = egui::ScrollArea::vertical().auto_shrink([false, true]).max_height(ui.available_height() - 40.0).show(ui, |ui| {
        let n = tl.tracks.len();
        let mut remove: Option<usize> = None;
        let mut edit: Option<usize> = None;
        for ti in 0..n {
            let target = tl.tracks[ti].target;
            let unit = Unit::of(target, mech);
            let lane = ui
                .horizontal(|ui| {
                    ui.set_height(ROW_H);
                    let on_resp = ui.allocate_ui(vec2(HEAD_W - ui.spacing().item_spacing.x, ROW_H), |ui| {
                        header(ui, m, &mut tl.tracks[ti], target, unit, head, label, act, &mut remove, &mut edit, ti)
                    });
                    if on_resp.inner {
                        commit = Some("Turn track on or off");
                    }
                    ui.allocate_exact_size(vec2(lane_w, ROW_H), Sense::click_and_drag())
                })
                .inner;
            let (rect, resp) = lane;
            lanes_rect = lanes_rect.union(rect);
            let track = &tl.tracks[ti];
            let scale = track.keys.iter().map(|k| k.v.abs()).fold(unit.default().abs() * 0.5, f64::max);
            let y_of = |v: f64| rect.center().y - (v / scale) as f32 * (rect.height() * 0.5 - 9.0);
            let pts: Vec<Pos2> = track.keys.iter().map(|k| pos2(x_of(rect, tl.length, k.t), y_of(k.v))).collect();
            let hit = resp
                .hover_pos()
                .or(resp.interact_pointer_pos())
                .and_then(|p| {
                    pts.iter()
                        .enumerate()
                        .map(|(i, q)| (i, q.distance(p)))
                        .filter(|(_, d)| *d <= KEY_HIT)
                        .min_by(|a, b| a.1.total_cmp(&b.1))
                })
                .map(|(i, _)| i);
            let open_key = st.open.filter(|o| o.0 == ti).map(|o| o.1);
            paint_lane(ui.painter(), rect, track, &pts, &|t| x_of(rect, tl.length, t), &y_of, tl.length, unit, hit, open_key);

            // Edit opens the key in force at the play head.
            if edit == Some(ti) {
                let k = track.keys.iter().rposition(|k| k.t <= head).unwrap_or(0);
                st.open = Some((ti, k, pts[k]));
                opened = true;
                edit = None;
            }

            // Keys: drag along the track, click to edit; double-click the track to add one.
            if resp.drag_started()
                && let Some(k) = hit.filter(|&k| k > 0)
            {
                st.drag = Some((ti, k));
            }
            if let Some((dt, dk)) = st.drag.filter(|d| d.0 == ti) {
                if let Some(p) = resp.interact_pointer_pos()
                    && resp.dragged()
                {
                    let t = t_of(rect, tl.length, p.x);
                    let length = tl.length;
                    tl.tracks[dt].move_key(dk, t, length);
                }
                if resp.drag_stopped() {
                    st.drag = None;
                    commit = Some("Move key");
                }
            }
            if resp.clicked() {
                match hit {
                    Some(k) => {
                        st.open = Some((ti, k, pts[k]));
                        opened = true;
                    }
                    None => st.open = None,
                }
            }
            if resp.double_clicked()
                && hit.is_none()
                && let Some(p) = resp.interact_pointer_pos()
            {
                let length = tl.length;
                let k = tl.tracks[ti].add_key(t_of(rect, length, p.x), length);
                let key = tl.tracks[ti].keys[k];
                st.open = Some((ti, k, pos2(x_of(rect, length, key.t), y_of(key.v))));
                opened = true;
                commit = Some("Add key");
            }
            let resp = if hit.is_some() { resp.on_hover_cursor(egui::CursorIcon::Grab) } else { resp };
            resp.help("timeline");
        }
        if let Some(ti) = remove {
            tl.tracks.remove(ti);
            st.open = None;
            commit = Some("Remove track");
        }
        let rect = camera_row(ui, st, &mut tl, lane_w, head, act, &mut commit, &mut opened);
        lanes_rect = lanes_rect.union(rect);
    });

    // The play head, over the ruler and the tracks in view.
    let bottom = lanes_rect.bottom().min(scrolled.inner_rect.bottom());
    painter.line_segment([pos2(head_x, rr.top()), pos2(head_x, bottom)], Stroke::new(2.0, head_colour));
    let tag = format!("{head:.2} s");
    let galley = painter.layout_no_wrap(tag, FontId::proportional(11.0), theme::P.on_accent);
    let tag_rect = Rect::from_center_size(pos2(head_x, rr.top() + 9.0), galley.size() + vec2(10.0, 4.0));
    painter.rect_filled(tag_rect, 3.0, head_colour);
    painter.galley(tag_rect.center() - galley.size() * 0.5, galley, theme::P.on_accent);

    // The selected part gets a track, opened ready to set; when it can't, the row says why.
    ui.horizontal(|ui| {
        let can = selected.ok().filter(|t| t.body().is_some_and(|b| tl.track_of(mech, b).is_none()));
        let why = match selected {
            Ok(_) if can.is_none() => Some("The selected part already has a track: press Edit on it."),
            Ok(_) => None,
            Err(why) => Some(why),
        };
        let tip = match (why, can) {
            (Some(why), _) => why.to_string(),
            (None, Some(t)) => format!("Drive {} from the timeline.", label(t)),
            (None, None) => String::new(),
        };
        let add = ui
            .add_enabled(can.is_some(), egui::Button::new("+ Track (selected)"))
            .on_hover_text(tip.as_str())
            .on_disabled_hover_text(tip.as_str())
            .help("timeline");
        if add.clicked()
            && let Some(t) = can
        {
            tl.tracks.push(Track::new(t, t.own_speed()));
            st.open = Some((tl.tracks.len() - 1, 0, add.rect.right_top()));
            opened = true;
            commit = Some("Add track");
        }
        let hint = why.filter(|_| tl.tracks.is_empty() || m.selected.is_some());
        let hint = hint.unwrap_or("Edit: direction and speed · double-click a track to add a key · drag a key to move it");
        ui.add(egui::Label::new(egui::RichText::new(hint).weak()).truncate());
    });

    if let Some((ti, ki, at)) = st.open
        && ti < tl.tracks.len()
        && ki < tl.tracks[ti].keys.len()
    {
        let unit = Unit::of(tl.tracks[ti].target, mech);
        let name = label(tl.tracks[ti].target);
        let (close, settled, delete) = popover(ui.ctx(), &mut tl, ti, ki, at, unit, m.model.real.is_some(), &name, opened);
        if delete || (ui.input(|i| i.key_pressed(egui::Key::Delete)) && !ui.ctx().egui_wants_keyboard_input() && ki > 0) {
            tl.tracks[ti].remove_key(ki);
            st.open = None;
            commit = Some("Delete key");
        } else if close {
            st.open = None;
            if Some(&tl) != Some(&m.model.timeline) {
                commit = commit.or(Some("Edit key"));
            }
        } else if settled {
            commit = Some("Edit key");
        }
    } else {
        st.open = None;
    }
    if let Some((ki, at)) = st.cam_open
        && ki < tl.camera.keys.len()
    {
        let (close, settled, delete) = camera_popover(ui.ctx(), &mut tl, ki, at, act, opened);
        if delete || (ui.input(|i| i.key_pressed(egui::Key::Delete)) && !ui.ctx().egui_wants_keyboard_input()) {
            tl.camera.remove_key(ki);
            st.cam_open = None;
            commit = Some("Delete camera key");
        } else if close {
            st.cam_open = None;
            if tl != m.model.timeline {
                commit = commit.or(Some("Edit camera key"));
            }
        } else if settled {
            commit = Some("Edit camera key");
        }
    } else {
        st.cam_open = None;
    }

    match commit {
        Some(label) if tl != m.model.timeline => {
            act.set = Some((tl, label));
            st.working = None;
        }
        Some(_) => st.working = None,
        None if tl != m.model.timeline => st.working = Some(tl),
        None => st.working = None,
    }
    false
}

/// Reset, play, loop, the time, the length and Keep this pose.
fn transport(ui: &mut egui::Ui, m: &ModelView, tl: &mut Timeline, head: f64, act: &mut Act, commit: &mut Option<&'static str>) {
    let playing = match &m.model.balls {
        Some(run) => !run.paused,
        None => m.model.playing,
    };
    ui.horizontal(|ui| {
        if ui.button("Reset").on_hover_text("Back to 0 s and the rest pose").help("timeline").clicked() {
            act.reset = true;
        }
        let label = if playing { "Pause (Space)" } else { "Play (Space)" };
        if ui.add(egui::Button::new(egui::RichText::new(label).strong())).help("timeline").clicked() {
            act.play = true;
        }
        if ui.toggle_value(&mut tl.looped, "Loop").on_hover_text("Start again at 0 s after the end").clicked() {
            *commit = Some("Loop the timeline");
        }
        ui.label(egui::RichText::new(format!("{head:.2} / {:.2} s", tl.length)).monospace());
        ui.label("Length");
        let r = ui.add(egui::DragValue::new(&mut tl.length).range(1.0..=600.0).speed(0.1).fixed_decimals(1).suffix(" s"));
        if r.drag_stopped() || r.lost_focus() || (r.changed() && !r.dragged() && !r.has_focus()) {
            *commit = Some("Timeline length");
        }
        if m.model.scrub_binds && !playing {
            ui.add(egui::Label::new(egui::RichText::new("Binds").color(theme::P.warn)).truncate())
                .on_hover_text("A linkage binds before this time: it stopped there, as it does when playing. Play to see the problem.");
        } else if m.model.balls.as_ref().is_some_and(|b| b.is_cached()) {
            ui.weak("Balls are cached: scrub through the green line.");
        } else if m.model.balls.is_some() {
            ui.weak("Balls are running: the play head can only reset.");
        } else if m.model.real.is_some() {
            ui.weak("Real motors: a motor's keys set its power.");
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            // Playing in Build never keeps a pose: every part goes back when it stops.
            if !m.build_play && ui.add_enabled(m.model.posed(), egui::Button::new("Keep this pose")).help("simulate").clicked() {
                act.keep_pose = true;
            }
        });
    });
}

/// A track's header: on, its name, its speed at the play head, Edit, and remove (part tracks).
/// Returns whether it was turned on or off.
#[allow(clippy::too_many_arguments)]
fn header(
    ui: &mut egui::Ui,
    m: &ModelView,
    track: &mut Track,
    target: Target,
    unit: Unit,
    head: f64,
    label: &dyn Fn(Target) -> String,
    act: &mut Act,
    remove: &mut Option<usize>,
    edit: &mut Option<usize>,
    ti: usize,
) -> bool {
    let mut toggled = false;
    ui.horizontal_centered(|ui| {
        toggled = ui.checkbox(&mut track.on, "").on_hover_text("On: the track drives. Off: it is kept but drives nothing.").changed();
        let live = match (target, &m.model.real) {
            (Target::Motor(i), Some(r)) => r.motor(i).map_or_else(String::new, |t| format!("{:+.0} rpm", t.rpm)),
            _ if !track.on => "off".to_string(),
            _ => unit.text(track.value_at(head)),
        };
        // The name truncates: Edit and what follows it keep their room.
        let name_w = (ui.available_width() - BUTTONS_W).max(40.0);
        ui.allocate_ui(vec2(name_w, ROW_H), |ui| {
            ui.vertical(|ui| {
                ui.set_max_width(name_w);
                ui.add_space(4.0);
                let part = match target {
                    Target::Motor(i) => m.model.mech.as_deref().and_then(|mech| mech.motors.get(i)).map(|mo| mo.part),
                    Target::FreeMotor(k) => m.model.mech.as_deref().and_then(|mech| mech.unconnected_motors.get(k)).map(|mo| mo.part),
                    Target::Part { part, .. } | Target::Pump { part, .. } => Some(part),
                };
                let name = ui.add(egui::Label::new(label(target)).truncate().sense(Sense::click())).on_hover_text("Select it");
                if name.clicked() {
                    act.select = part;
                }
                ui.weak(egui::RichText::new(live).small());
            });
        });
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            match target {
                Target::Motor(_) | Target::FreeMotor(_) => {
                    ui.weak("auto").on_hover_text("Every motor has a track of its own.");
                }
                Target::Part { .. } | Target::Pump { .. } => {
                    if ui.small_button("×").on_hover_text("Remove the track (the part stops being driven)").clicked() {
                        *remove = Some(ti);
                    }
                }
            }
            if ui.small_button("Edit").on_hover_text("Direction, speed and timing of the key at the play head").help("timeline").clicked() {
                *edit = Some(ti);
            }
        });
    });
    toggled
}

/// The seconds along the ruler.
fn paint_ruler(p: &egui::Painter, r: Rect, length: f64, x: &dyn Fn(f64) -> f32) {
    p.rect_filled(r, 0.0, theme::P.raised);
    p.line_segment([r.left_bottom(), r.right_bottom()], Stroke::new(1.0, theme::P.border));
    let step = if length <= 20.0 {
        1.0
    } else if length <= 60.0 {
        5.0
    } else if length <= 180.0 {
        10.0
    } else {
        30.0
    };
    let mut s = 0.0;
    while s <= length + 1e-9 {
        let xs = x(s);
        p.line_segment([pos2(xs, r.bottom() - 8.0), pos2(xs, r.bottom())], Stroke::new(1.0, theme::P.text_weak));
        let half = x((s + step / 2.0).min(length));
        if s + step / 2.0 <= length {
            p.line_segment([pos2(half, r.bottom() - 4.0), pos2(half, r.bottom())], Stroke::new(1.0, theme::P.border));
        }
        let align = if s == 0.0 {
            Align2::LEFT_TOP
        } else if s + step > length + 1e-9 {
            Align2::RIGHT_TOP
        } else {
            Align2::CENTER_TOP
        };
        p.text(pos2(xs, r.top() + 3.0), align, format!("{s:.0} s"), FontId::proportional(11.0), theme::P.text);
        s += step;
    }
}

/// A track's lane: the seconds' grid, zero, the speed line and the keys on it.
#[allow(clippy::too_many_arguments)]
fn paint_lane(
    p: &egui::Painter,
    r: Rect,
    track: &Track,
    pts: &[Pos2],
    x: &dyn Fn(f64) -> f32,
    y: &dyn Fn(f64) -> f32,
    length: f64,
    unit: Unit,
    hover: Option<usize>,
    open: Option<usize>,
) {
    p.rect_filled(r, 0.0, theme::P.sunken);
    let mut s = 1.0;
    while s < length {
        p.line_segment([pos2(x(s), r.top()), pos2(x(s), r.bottom())], Stroke::new(1.0, Color32::from_gray(0x24)));
        s += if length <= 20.0 { 1.0 } else { 5.0 };
    }
    p.line_segment([r.left_bottom(), r.right_bottom()], Stroke::new(1.0, theme::P.border));
    p.extend(Shape::dashed_line(&[pos2(r.left(), y(0.0)), pos2(r.right(), y(0.0))], Stroke::new(1.0, theme::P.border), 3.0, 3.0));
    let line = if track.on { theme::P.accent } else { theme::P.text_weak.gamma_multiply(0.6) };
    // The line: each key steps (or ramps from the one before), the last runs to the end.
    let mut path = vec![pts[0]];
    for (k, q) in track.keys.iter().zip(pts).skip(1) {
        if !k.ramp {
            path.push(pos2(q.x, path.last().expect("starts with the first key").y));
        }
        path.push(*q);
    }
    path.push(pos2(x(length), path.last().expect("starts with the first key").y));
    let clip = p.with_clip_rect(r);
    clip.add(Shape::line(path, Stroke::new(2.0, line)));
    for (i, (k, q)) in track.keys.iter().zip(pts).enumerate() {
        let is_open = open == Some(i);
        let fill = if is_open {
            theme::P.accent
        } else if !track.on {
            theme::P.text_weak
        } else if hover == Some(i) {
            Color32::WHITE
        } else {
            theme::P.text
        };
        if is_open {
            clip.circle_stroke(*q, 9.0, Stroke::new(1.5, theme::P.accent));
        }
        if i == 0 {
            // The start key is fixed at 0.
            let kr = Rect::from_min_size(pos2(q.x - 1.0, q.y - 6.0), vec2(8.0, 12.0));
            clip.rect_filled(kr, 2.0, fill);
            clip.rect_stroke(kr, 2.0, Stroke::new(2.0, theme::P.sunken), StrokeKind::Outside);
        } else {
            let d = 6.0;
            let diamond = vec![pos2(q.x, q.y - d), pos2(q.x + d, q.y), pos2(q.x, q.y + d), pos2(q.x - d, q.y)];
            clip.add(Shape::convex_polygon(diamond, fill, Stroke::new(2.0, theme::P.sunken)));
        }
        // The label sits on the open side of the line, when it fits before the next key (always
        // for the key under the pointer or open).
        let below = q.y < r.center().y;
        let at = pos2(q.x + if i == 0 { 11.0 } else { 9.0 }, if below { q.y + 5.0 } else { q.y - 5.0 });
        let colour = if is_open { theme::P.accent } else { theme::P.text_weak };
        let galley = p.layout_no_wrap(unit.text(k.v), FontId::proportional(11.0), colour);
        let room = pts.get(i + 1).map_or(r.right(), |n| n.x - 8.0) - at.x;
        if galley.size().x <= room || is_open || hover == Some(i) {
            let top = if below { at.y } else { at.y - galley.size().y };
            clip.galley(pos2(at.x, top), galley, colour);
        }
    }
}

/// The open key's editor, next to it: time, direction, speed, step or ramp, delete. Returns
/// (closed, a change settled, delete asked).
#[allow(clippy::too_many_arguments)]
fn popover(
    ctx: &egui::Context,
    tl: &mut Timeline,
    ti: usize,
    ki: usize,
    at: Pos2,
    unit: Unit,
    real: bool,
    name: &str,
    just_opened: bool,
) -> (bool, bool, bool) {
    let (mut settled, mut delete, mut close) = (false, false, false);
    let n = tl.tracks[ti].keys.len();
    let length = tl.length;
    let area = egui::Area::new(egui::Id::unique("timeline key")).order(egui::Order::Foreground).fixed_pos(at + vec2(16.0, -60.0)).show(
        ctx,
        |ui| {
            egui::Frame::popup(ui.style()).show(ui, |ui| {
                ui.set_width(230.0);
                ui.horizontal(|ui| {
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("×").on_hover_text("Close (Esc)").clicked() {
                            close = true;
                        }
                        ui.weak(format!("{} of {n}", ki + 1));
                        ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                            ui.add(egui::Label::new(egui::RichText::new(format!("Key · {name}")).strong()).truncate());
                        });
                    });
                });
                let track = &mut tl.tracks[ti];
                egui::Grid::new("timeline key grid").num_columns(2).spacing(vec2(10.0, 6.0)).show(ui, |ui| {
                    ui.label("At");
                    if ki == 0 {
                        ui.weak("0 s (the start)");
                    } else {
                        let mut t = track.keys[ki].t;
                        let r = ui.add(egui::DragValue::new(&mut t).speed(0.05).fixed_decimals(2).suffix(" s"));
                        if r.changed() {
                            track.move_key(ki, t, length);
                        }
                        settled |= r.drag_stopped() || r.lost_focus();
                    }
                    ui.end_row();

                    let v = track.keys[ki].v;
                    ui.label("Direction");
                    ui.horizontal(|ui| {
                        let mag = if v == 0.0 { unit.default() } else { v.abs() };
                        let ways: &[(&str, f64)] = if unit == Unit::Strokes {
                            &[("Pump", mag), ("Stop", 0.0)]
                        } else {
                            &[("Forward", mag), ("Reverse", -mag), ("Stop", 0.0)]
                        };
                        for &(text, nv) in ways {
                            let on = if nv == 0.0 { v == 0.0 } else { v != 0.0 && (v > 0.0) == (nv > 0.0) };
                            if ui.selectable_label(on, text).clicked() && !on {
                                track.keys[ki].v = nv;
                                settled = true;
                            }
                        }
                    });
                    ui.end_row();

                    ui.label(if real && unit == Unit::Share { "Power" } else { "Speed" });
                    let mut shown = unit.shown(v);
                    let r = ui.add_enabled(
                        v != 0.0,
                        egui::DragValue::new(&mut shown).range(0.0..=unit.max()).speed(1.0).fixed_decimals(0).suffix(unit.suffix()),
                    );
                    if r.changed() {
                        track.keys[ki].v = unit.stored(shown) * if unit == Unit::Strokes { 1.0 } else { v.signum() };
                    }
                    settled |= r.drag_stopped() || r.lost_focus();
                    ui.end_row();

                    ui.label("Get there");
                    ui.add_enabled_ui(ki > 0, |ui| {
                        ui.horizontal(|ui| {
                            let ramp = track.keys[ki].ramp;
                            if ui.selectable_label(!ramp, "Step").on_hover_text("Hold the speed before, then change at the key").clicked()
                                && ramp
                            {
                                track.keys[ki].ramp = false;
                                settled = true;
                            }
                            if ui.selectable_label(ramp, "Ramp").on_hover_text("Change evenly from the key before").clicked() && !ramp {
                                track.keys[ki].ramp = true;
                                settled = true;
                            }
                        });
                    });
                    ui.end_row();
                });
                if ki > 0 {
                    let prev: Key = track.keys[ki - 1];
                    let k = track.keys[ki];
                    let how = if k.ramp {
                        format!("From {} at the {:.2} s key", unit.text(prev.v), prev.t)
                    } else {
                        format!("Until {:.2} s: {}", k.t, unit.text(prev.v))
                    };
                    ui.weak(how);
                    ui.horizontal(|ui| {
                        if ui.button("Delete key (Del)").clicked() {
                            delete = true;
                        }
                    });
                }
            });
        },
    );
    if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
        close = true;
    }
    // A press elsewhere closes it (not the click that opened it).
    let r = area.response.rect;
    if !just_opened && ctx.input(|i| i.pointer.any_pressed() && i.pointer.interact_pos().is_some_and(|p| !r.contains(p))) {
        close = true;
    }
    (close, settled, delete)
}

/// The camera track's row: its tick, **Set view** (a key at the play head from the view as it
/// is), and its keys along the lane, which drag, open on a click, and are added by a double-click
/// (from the view as it is). Returns the lane.
#[allow(clippy::too_many_arguments)]
fn camera_row(
    ui: &mut egui::Ui,
    st: &mut State,
    tl: &mut Timeline,
    lane_w: f32,
    head: f64,
    act: &mut Act,
    commit: &mut Option<&'static str>,
    opened: &mut bool,
) -> Rect {
    let length = tl.length;
    let x_of = |rect: Rect, t: f64| rect.left() + PAD + (t / length.max(1e-6)) as f32 * (rect.width() - 2.0 * PAD);
    let t_of = |rect: Rect, x: f32| (((x - rect.left() - PAD) / (rect.width() - 2.0 * PAD)) as f64 * length).clamp(0.0, length);
    let (rect, resp) = ui
        .horizontal(|ui| {
            ui.set_height(ROW_H);
            ui.allocate_ui(vec2(HEAD_W - ui.spacing().item_spacing.x, ROW_H), |ui| {
                ui.horizontal_centered(|ui| {
                    if ui
                        .checkbox(&mut tl.camera.on, "")
                        .on_hover_text(
                            "On: playing and scrubbing take the view from the camera keys. Off: the view stays yours (a recorded \
                             tutorial and a video still follow the keys).",
                        )
                        .help("timeline")
                        .changed()
                    {
                        *commit = Some("Turn camera track on or off");
                    }
                    ui.vertical(|ui| {
                        ui.add_space(4.0);
                        ui.label("Camera");
                        let n = tl.camera.keys.len();
                        let count = if n == 0 { "no keys".to_string() } else { format!("{n} key{}", if n == 1 { "" } else { "s" }) };
                        ui.weak(egui::RichText::new(count).small());
                    });
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui
                            .small_button("Set view")
                            .on_hover_text("A camera key at the play head, looking as the view does now (one there takes the view)")
                            .help("timeline")
                            .clicked()
                        {
                            act.camera_key = Some(head);
                        }
                    });
                });
            });
            ui.allocate_exact_size(vec2(lane_w, ROW_H), Sense::click_and_drag())
        })
        .inner;
    let y = rect.center().y;
    let pts: Vec<Pos2> = tl.camera.keys.iter().map(|k| pos2(x_of(rect, k.t), y)).collect();
    let hit = resp
        .hover_pos()
        .or(resp.interact_pointer_pos())
        .and_then(|p| {
            pts.iter().enumerate().map(|(i, q)| (i, q.distance(p))).filter(|(_, d)| *d <= KEY_HIT).min_by(|a, b| a.1.total_cmp(&b.1))
        })
        .map(|(i, _)| i);

    // The lane: the stretches between keys (dashed: at one steady speed), then the keys.
    let p = ui.painter().with_clip_rect(rect);
    p.rect_filled(rect, 0.0, theme::P.sunken);
    p.line_segment([rect.left_bottom(), rect.right_bottom()], Stroke::new(1.0, theme::P.border));
    let colour = if tl.camera.on { theme::P.accent } else { theme::P.text_weak.gamma_multiply(0.6) };
    for (w, k) in pts.windows(2).zip(tl.camera.keys.iter().skip(1)) {
        if k.linear {
            p.extend(Shape::dashed_line(&[w[0], w[1]], Stroke::new(2.0, colour), 5.0, 3.0));
        } else {
            p.line_segment([w[0], w[1]], Stroke::new(2.0, colour));
        }
    }
    let open = st.cam_open.map(|o| o.0);
    for (i, q) in pts.iter().enumerate() {
        let fill = if open == Some(i) {
            theme::P.accent
        } else if !tl.camera.on {
            theme::P.text_weak
        } else if hit == Some(i) {
            Color32::WHITE
        } else {
            theme::P.text
        };
        if open == Some(i) {
            p.circle_stroke(*q, 9.0, Stroke::new(1.5, theme::P.accent));
        }
        let d = 6.0;
        let diamond = vec![pos2(q.x, q.y - d), pos2(q.x + d, q.y), pos2(q.x, q.y + d), pos2(q.x - d, q.y)];
        p.add(Shape::convex_polygon(diamond, fill, Stroke::new(2.0, theme::P.sunken)));
    }
    if pts.is_empty() {
        p.text(
            rect.left_center() + vec2(PAD + 4.0, 0.0),
            Align2::LEFT_CENTER,
            "Set view, or double-click here: the camera looks so from that time",
            FontId::proportional(11.0),
            theme::P.text_weak,
        );
    }

    if resp.drag_started()
        && let Some(k) = hit
    {
        st.cam_drag = Some(k);
    }
    if let Some(k) = st.cam_drag {
        if let Some(pos) = resp.interact_pointer_pos()
            && resp.dragged()
        {
            tl.camera.move_key(k, t_of(rect, pos.x), length);
        }
        if resp.drag_stopped() {
            st.cam_drag = None;
            *commit = Some("Move camera key");
        }
    }
    if resp.clicked() {
        match hit {
            Some(k) => {
                st.cam_open = Some((k, pts[k]));
                st.open = None;
                *opened = true;
            }
            None => st.cam_open = None,
        }
    }
    if resp.double_clicked()
        && hit.is_none()
        && let Some(pos) = resp.interact_pointer_pos()
    {
        act.camera_key = Some(t_of(rect, pos.x));
    }
    let resp = if hit.is_some() { resp.on_hover_cursor(egui::CursorIcon::Grab) } else { resp };
    resp.help("timeline");
    rect
}

/// The open camera key's editor: its time, how the camera gets there, its turn, look as it does,
/// the view now in its place, delete. Returns (closed, a change settled, delete asked).
fn camera_popover(ctx: &egui::Context, tl: &mut Timeline, ki: usize, at: Pos2, act: &mut Act, just_opened: bool) -> (bool, bool, bool) {
    let (mut settled, mut delete, mut close) = (false, false, false);
    let n = tl.camera.keys.len();
    let length = tl.length;
    let area =
        egui::Area::new(egui::Id::unique("camera key")).order(egui::Order::Foreground).fixed_pos(at + vec2(16.0, -60.0)).show(ctx, |ui| {
            egui::Frame::popup(ui.style()).show(ui, |ui| {
                ui.set_width(230.0);
                ui.horizontal(|ui| {
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button("×").on_hover_text("Close (Esc)").clicked() {
                            close = true;
                        }
                        ui.weak(format!("{} of {n}", ki + 1));
                        ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                            ui.strong("Camera key");
                        });
                    });
                });
                let path = &mut tl.camera;
                egui::Grid::new("camera key grid").num_columns(2).spacing(vec2(10.0, 6.0)).show(ui, |ui| {
                    ui.label("At");
                    let mut t = path.keys[ki].t;
                    let r = ui.add(egui::DragValue::new(&mut t).speed(0.05).fixed_decimals(2).suffix(" s"));
                    if r.changed() {
                        path.move_key(ki, t, length);
                    }
                    settled |= r.drag_stopped() || r.lost_focus();
                    ui.end_row();

                    ui.label("Get there");
                    ui.add_enabled_ui(ki > 0, |ui| {
                        ui.horizontal(|ui| {
                            let linear = path.keys[ki].linear;
                            let ease =
                                ui.selectable_label(!linear, "Ease").on_hover_text("Start and stop gently: the camera rests on each key");
                            if ease.clicked() && linear {
                                path.keys[ki].linear = false;
                                settled = true;
                            }
                            let steady = ui
                                .selectable_label(linear, "Steady")
                                .on_hover_text("One speed all the way from the key before (a turntable)");
                            if steady.clicked() && !linear {
                                path.keys[ki].linear = true;
                                settled = true;
                            }
                        });
                    });
                    ui.end_row();

                    ui.label("Turn");
                    let mut deg = f64::from(path.keys[ki].yaw.to_degrees());
                    let r = ui
                        .add(egui::DragValue::new(&mut deg).speed(1.0).fixed_decimals(0).suffix("°"))
                        .on_hover_text("Round the upright. A key a full turn (360°) on from the one before takes the camera round once.");
                    if r.changed() {
                        path.keys[ki].yaw = (deg as f32).to_radians();
                    }
                    settled |= r.drag_stopped() || r.lost_focus();
                    ui.end_row();
                });
                ui.horizontal(|ui| {
                    if ui.button("Look").on_hover_text("Turn the view to this key").clicked() {
                        act.camera_look = Some(path.keys[ki]);
                    }
                    if ui.button("Set view").on_hover_text("This key looks as the view does now").clicked() {
                        act.camera_key = Some(path.keys[ki].t);
                    }
                    if ui.button("Delete (Del)").clicked() {
                        delete = true;
                    }
                });
            });
        });
    if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
        close = true;
    }
    let r = area.response.rect;
    if !just_opened && ctx.input(|i| i.pointer.any_pressed() && i.pointer.interact_pos().is_some_and(|p| !r.contains(p))) {
        close = true;
    }
    (close, settled, delete)
}
