//! The Play tab of the Play pane (plan `docs/plans/play-controls.md` §1): Play and Pause for
//! everything, and a card per track with its own play button and a knob, like a mixing desk. A knob's centre stops its
//! track, right runs it forward and left backward, at 1/16× to 4× its own speed (the keys under
//! Advanced, scaled). Turning a knob changes the speed at once; letting go writes it into the model
//! (one undo step). The selected part gets a knob of its own from the last card.

use crate::help::HelpExt;
use crate::theme;
use crate::timeline_ui::Act;
use crate::view::ModelView;
use egui::{Align2, Color32, FontId, Pos2, Rect, Sense, Shape, Stroke, pos2, vec2};
use kb_mech::Mechanism;
use kb_sim::timeline::{Target, Timeline, Track};

/// The knobs' stops, left to right; the middle one stops the track.
pub const RATES: [f64; 21] =
    [-4.0, -3.0, -2.0, -1.5, -1.0, -0.75, -0.5, -0.25, -0.125, -0.0625, 0.0, 0.0625, 0.125, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0, 4.0];
const STOP: usize = 10;
/// The knob's travel each side of the top (degrees).
const TRAVEL: f32 = 135.0;
/// Degrees between two stops.
const STEP: f32 = TRAVEL / STOP as f32;
const CARD_W: f32 = 180.0;
const KNOB_R: f32 = 32.0;
const SIDE_W: f32 = 160.0;

/// What the tab keeps between frames.
#[derive(Default)]
pub struct State {
    /// The knob being turned: its track, and the angle (degrees from the top, clockwise) the
    /// pointer holds it at.
    drag: Option<(usize, f32)>,
    /// The run was started from a card (a run of its own, not everything): the big button stays
    /// Play, offering to play everything, until the run stops.
    solo: bool,
    /// Playing last frame, to see the run stop.
    was_playing: bool,
}

/// The stop nearest `rate`.
pub fn stop_of(rate: f64) -> usize {
    RATES.iter().enumerate().min_by(|a, b| (a.1 - rate).abs().total_cmp(&(b.1 - rate).abs())).map_or(STOP, |(i, _)| i)
}

/// `rate` as the knob reads it: "Stopped", "▶ 1×", "◀ ½×".
pub fn rate_text(rate: f64) -> String {
    if rate == 0.0 {
        return "Stopped".to_string();
    }
    let a = rate.abs();
    let n = match a {
        0.0625 => "1/16".to_string(),
        0.125 => "⅛".to_string(),
        0.25 => "¼".to_string(),
        0.5 => "½".to_string(),
        0.75 => "¾".to_string(),
        1.5 => "1½".to_string(),
        _ if a.fract() == 0.0 => format!("{a:.0}"),
        _ => format!("{a:.2}"),
    };
    format!("{} {n}×", if rate < 0.0 { "◀" } else { "▶" })
}

/// The colour for a direction: forward lime, backward blue, stopped grey.
fn colour(rate: f64) -> Color32 {
    if rate > 0.0 {
        theme::P.accent
    } else if rate < 0.0 {
        theme::P.reverse
    } else {
        theme::P.text_weak
    }
}

/// The tab. `head` is the play head (s on the timeline); `label` names a track's motor or part;
/// `selected` is the selected part's graph part and body when it can turn or slide, else why not.
#[allow(clippy::too_many_arguments)]
pub fn tab(
    ui: &mut egui::Ui,
    st: &mut State,
    m: &ModelView,
    mech: &Mechanism,
    head: f64,
    label: &dyn Fn(Target) -> String,
    selected: Result<Target, &str>,
    act: &mut Act,
) {
    if st.drag.is_some_and(|d| d.0 >= m.model.timeline.tracks.len()) {
        st.drag = None;
    }
    let mut tl = m.model.timeline.clone();
    // What changed this frame: written with an undo step (`Some(label)`), or only played (a knob
    // being turned).
    let mut commit: Option<&'static str> = None;
    let mut live = false;
    let playing = match &m.model.balls {
        Some(run) => !run.paused,
        None => m.model.playing,
    };
    let sel_body = selected.ok().and_then(|t| t.body());
    if st.was_playing && !playing {
        st.solo = false;
    }
    st.was_playing = playing;

    egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
        ui.horizontal_top(|ui| {
            side(ui, st, m, &mut tl, playing, head, act, &mut commit, &mut live);
            ui.separator();
            egui::ScrollArea::horizontal().auto_shrink([false, true]).show(ui, |ui| {
                ui.horizontal_top(|ui| {
                    crate::controller_ui::hub_cards(ui, m, act);
                    crate::controller_ui::remote_card(ui, m);
                    crate::controller_ui::cards(ui, m, &|i| label(Target::Motor(i)), act);
                    let mut remove = None;
                    let hub_motors = m.model.hubs.as_ref().map(kb_sim::hubs::Hubs::motors).unwrap_or_default();
                    for ti in 0..tl.tracks.len() {
                        // A motor a controller or a hub runs has no knob: its controller's or
                        // hub's card is it.
                        if let Target::Motor(i) = tl.tracks[ti].target
                            && (m.model.controls.of_motor(i).is_some() || hub_motors.contains(&i))
                        {
                            continue;
                        }
                        // So has a motor with nothing in its output that a controller runs.
                        if let Target::FreeMotor(k) = tl.tracks[ti].target
                            && tl.wired_free.contains_key(&k)
                        {
                            continue;
                        }
                        let here = sel_body.is_some_and(|b| tl.track_of(mech, b) == Some(ti));
                        card(ui, st, m, mech, &mut tl, ti, head, here, playing, label, act, &mut commit, &mut live, &mut remove);
                    }
                    if let Some(ti) = remove {
                        tl.tracks.remove(ti);
                        st.drag = None;
                        commit = Some("Remove track");
                    }
                    add_selected(ui, mech, &mut tl, selected, label, playing, act, &mut commit);
                });
            });
        });
    });

    if let Some(label) = commit {
        if tl != m.model.timeline || live {
            act.set = Some((tl, label));
        }
    } else if live && tl != m.model.timeline {
        act.live = Some(tl);
    }
}

/// Play or pause all, the state and time, Reset, Stop all and Keep this pose.
#[allow(clippy::too_many_arguments)]
fn side(
    ui: &mut egui::Ui,
    st: &mut State,
    m: &ModelView,
    tl: &mut Timeline,
    playing: bool,
    head: f64,
    act: &mut Act,
    commit: &mut Option<&'static str>,
    live: &mut bool,
) {
    // A run started from a card, or tracks held out of it: the big button offers to play
    // everything instead of pausing.
    let solo = playing && (st.solo || tl.tracks.iter().any(|t| t.paused));
    ui.allocate_ui(vec2(SIDE_W, ui.available_height()), |ui| {
        ui.vertical(|ui| {
            ui.set_width(SIDE_W);
            ui.add_space(4.0);
            let (rect, resp) = ui.allocate_exact_size(vec2(48.0, 48.0), Sense::click());
            let p = ui.painter();
            let fill = if resp.hovered() { theme::P.accent_hover } else { theme::P.accent };
            p.circle_filled(rect.center(), 24.0, fill);
            let c = rect.center();
            if playing && !solo {
                for dx in [-5.0, 5.0] {
                    p.rect_filled(Rect::from_center_size(c + vec2(dx, 0.0), vec2(5.0, 18.0)), 1.0, theme::P.on_accent);
                }
            } else {
                let pts = vec![c + vec2(-6.0, -10.0), c + vec2(11.0, 0.0), c + vec2(-6.0, 10.0)];
                p.add(Shape::convex_polygon(pts, theme::P.on_accent, Stroke::NONE));
            }
            let tip = match (playing, solo) {
                (true, false) => "Pause everything (Space)",
                (true, true) => "Play everything: every track joins in (Space pauses)",
                (false, _) => "Play everything (Space): every track at its knob",
            };
            if resp.on_hover_text(tip).on_hover_cursor(egui::CursorIcon::PointingHand).help("play").clicked() {
                // Playing one track: the rest join in, it does not stop and start again.
                if !solo {
                    act.play = true;
                }
                if !(playing && !solo) {
                    for t in &mut tl.tracks {
                        t.paused = false;
                    }
                    *live = true;
                }
                st.solo = false;
            }
            ui.add_space(4.0);
            // Motors with nothing in them run too (their own hubs turn), unless a controller has them off.
            let wired = |t: &kb_sim::timeline::Track| matches!(t.target, Target::FreeMotor(k) if tl.wired_free.contains_key(&k));
            let free = tl.wired_free.values().filter(|&&v| v != 0.0).count();
            let running = tl.tracks.iter().filter(|t| t.running() && !wired(t)).count() + free;
            let state = match (playing, running) {
                (_, 0) => "Nothing set to run".to_string(),
                (true, n) if solo => format!("Running {n} of {}", tl.tracks.len()),
                (true, n) => format!("Playing · {n} running"),
                (false, _) => "Paused".to_string(),
            };
            ui.strong(state);
            ui.weak(format!("t = {head:.2} s · Space"));
            // A model that computes slower than it runs plays at real speed from what is computed ahead.
            if playing && m.model.computes_ahead() && m.model.speed < 0.95 {
                let text = match m.model.play_wait() {
                    Some((ready, needed)) => format!("Computing ahead: {ready:.1} of {needed:.1} s ready"),
                    None => format!("Real speed · {:.1} s computed ahead", m.model.play_ahead),
                };
                ui.colored_label(theme::P.warn, text).on_hover_text(format!(
                    "This model computes at {:.2}× real time. It plays at real speed from what is computed ahead, and waits now and then for more.",
                    m.model.speed
                ));
            }
            if m.model.balls.is_some() {
                ui.weak("Balls are running");
            }
            ui.horizontal_wrapped(|ui| {
                if ui.button("Reset").on_hover_text("Back to 0 s and the rest pose").help("play").clicked() {
                    act.reset = true;
                }
                let any = tl.tracks.iter().any(|t| t.rate != 0.0);
                if ui.add_enabled(any, egui::Button::new("Stop all")).on_hover_text("Turn every knob to stop").help("play").clicked() {
                    for t in &mut tl.tracks {
                        t.rate = 0.0;
                    }
                    *commit = Some("Stop all");
                }
                // Playing in Build never keeps a pose: every part goes back when it stops.
                if !m.build_play && ui.add_enabled(m.model.posed(), egui::Button::new("Keep this pose")).help("simulate").clicked() {
                    act.keep_pose = true;
                }
            });
        });
    });
}

/// A track's card: its play button, its name, the knob, ‹ and ›, its speed now.
#[allow(clippy::too_many_arguments)]
fn card(
    ui: &mut egui::Ui,
    st: &mut State,
    m: &ModelView,
    mech: &Mechanism,
    tl: &mut Timeline,
    ti: usize,
    head: f64,
    here: bool,
    playing: bool,
    label: &dyn Fn(Target) -> String,
    act: &mut Act,
    commit: &mut Option<&'static str>,
    live: &mut bool,
    remove: &mut Option<usize>,
) {
    let target = tl.tracks[ti].target;
    let rate = tl.tracks[ti].rate;
    let paused = tl.tracks[ti].paused;
    let border = if here {
        theme::P.accent
    } else if paused {
        theme::P.border
    } else if rate < 0.0 {
        theme::P.reverse_dim
    } else if rate > 0.0 {
        theme::P.accent_dim
    } else {
        theme::P.border
    };
    egui::Frame::new().fill(theme::P.raised).stroke(Stroke::new(1.0, border)).corner_radius(8.0).inner_margin(10.0).show(ui, |ui| {
        ui.set_width(CARD_W - 20.0);
        ui.vertical_centered(|ui| {
            ui.horizontal(|ui| {
                // Its own play button: with nothing playing, runs only this track (the rest hold
                // still); while playing, pauses it or lets it join in. Pausing the last one running
                // stops the run. None of it is saved in the model.
                let going = playing && !paused;
                let tip = match (playing, paused) {
                    (true, false) => "Pause this one (its part holds still; the knob stays)",
                    (true, true) => "Play this one too",
                    (false, _) => "Run only this one",
                };
                if track_button(ui, going, rate).on_hover_text(tip).help("play").clicked() {
                    if going {
                        tl.tracks[ti].paused = true;
                        if tl.tracks.iter().all(|t| t.paused) {
                            for t in &mut tl.tracks {
                                t.paused = false;
                            }
                            act.play = true;
                        }
                    } else if playing {
                        tl.tracks[ti].paused = false;
                    } else {
                        for (i, t) in tl.tracks.iter_mut().enumerate() {
                            t.paused = i != ti;
                        }
                        act.play = true;
                        st.solo = true;
                    }
                    *live = true;
                }
                let part = match target {
                    Target::Motor(i) => mech.motors.get(i).map(|mo| mo.part),
                    Target::FreeMotor(k) => mech.unconnected_motors.get(k).map(|mo| mo.part),
                    Target::Part { part, .. } | Target::Pump { part, .. } => Some(part),
                };
                let is_part = !matches!(target, Target::Motor(_) | Target::FreeMotor(_));
                let name_w = (ui.available_width() - if is_part { 24.0 } else { 0.0 }).max(40.0);
                let tip = match target {
                    Target::Motor(_) => "A connected motor (every one has a knob): click to select it",
                    Target::FreeMotor(_) => "A motor with nothing in its output: only its own output turns. Click to select it",
                    Target::Part { .. } => "Click to select it",
                    Target::Pump { .. } => "A pump run as a motor (either way pumps): click to select it",
                };
                let name = ui.add_sized(
                    vec2(name_w, 18.0),
                    egui::Label::new(egui::RichText::new(label(target)).strong()).truncate().sense(Sense::click()),
                );
                if name.on_hover_text(tip).clicked() {
                    act.select = part;
                }
                if is_part && ui.small_button("×").on_hover_text("Remove its knob and track (the part stops being driven)").clicked() {
                    *remove = Some(ti);
                }
            });

            // The knob: it turns to where the pointer is round it (1:1), snapping to the stops;
            // scroll steps it, double-click sets 1×.
            let size = 2.0 * KNOB_R + 18.0;
            let (rect, resp) = ui.allocate_exact_size(vec2(size, size), Sense::click_and_drag());
            let mut stop = stop_of(rate);
            if resp.drag_started() {
                st.drag = Some((ti, (stop as f32 - STOP as f32) * STEP));
            }
            if let Some(d) = st.drag.as_mut().filter(|d| d.0 == ti) {
                if let Some(p) = resp.interact_pointer_pos() {
                    d.1 = pointer_angle(p - rect.center(), d.1);
                }
                stop = ((d.1 / STEP).round() as i32 + STOP as i32).clamp(0, RATES.len() as i32 - 1) as usize;
                if resp.drag_stopped() {
                    st.drag = None;
                    *commit = Some("Turn knob");
                } else if RATES[stop] != rate {
                    *live = true;
                }
            }
            if resp.hovered() {
                // One stop per wheel event, whatever its size (a notch, or a touchpad's swipe).
                let wheel: f32 = ui.input(|i| {
                    i.events
                        .iter()
                        .filter_map(|e| match e {
                            egui::Event::MouseWheel { delta, .. } => Some((delta.y + delta.x).signum()),
                            _ => None,
                        })
                        .sum()
                });
                let notch = wheel as i32;
                if notch != 0 {
                    stop = (stop as i32 + notch).clamp(0, RATES.len() as i32 - 1) as usize;
                    *commit = Some("Turn knob");
                }
                ui.ctx().input_mut(|i| i.smooth_scroll_delta = egui::Vec2::ZERO);
            }
            if resp.double_clicked() {
                stop = stop_of(1.0);
                *commit = Some("Turn knob");
            }
            let held = st.drag.filter(|d| d.0 == ti).map(|d| d.1);
            let hovered = resp.hovered() || held.is_some();
            let cursor = if held.is_some() { egui::CursorIcon::Grabbing } else { egui::CursorIcon::Grab };
            resp.on_hover_text("Turn it round: right is forward, left backward, the top stops it. Scroll steps it; double-click for 1×.")
                .on_hover_cursor(cursor)
                .help("play");
            tl.tracks[ti].rate = RATES[stop];
            paint_knob(ui.painter(), rect.center(), RATES[stop], held, hovered, paused);

            ui.horizontal(|ui| {
                let w = ui.available_width();
                ui.add_space(((w - (26.0 * 2.0 + 90.0 + 2.0 * ui.spacing().item_spacing.x)) * 0.5).max(0.0));
                if ui.add_enabled(stop > 0, egui::Button::new("‹").min_size(vec2(26.0, 22.0))).on_hover_text("Turn left one step").clicked()
                {
                    tl.tracks[ti].rate = RATES[stop - 1];
                    *commit = Some("Turn knob");
                }
                let r = tl.tracks[ti].rate;
                ui.add_sized(vec2(90.0, 22.0), egui::Label::new(egui::RichText::new(rate_text(r)).strong().color(colour(r))));
                if ui
                    .add_enabled(stop + 1 < RATES.len(), egui::Button::new("›").min_size(vec2(26.0, 22.0)))
                    .on_hover_text("Turn right one step")
                    .clicked()
                {
                    tl.tracks[ti].rate = RATES[stop + 1];
                    *commit = Some("Turn knob");
                }
            });
            let tr = &tl.tracks[ti];
            ui.weak(live_text(m, mech, tr, head));
            if tr.keys.len() > 1 {
                ui.weak(egui::RichText::new(format!("{} speed keys · not played here", tr.keys.len())).small()).on_hover_text(
                    "Its speed keys run only with the Advanced · Timeline tab in use; here it runs steady at its own speed times the knob.",
                );
            }
        });
    });
}

/// The angle (degrees from the top, clockwise) of `v`, the pointer from the knob's centre,
/// within the knob's travel. Near the centre, or in the gap at the bottom, it stays at the end
/// it was nearest (`was`), so the knob never jumps from one end to the other.
fn pointer_angle(v: egui::Vec2, was: f32) -> f32 {
    if v.length() < 6.0 {
        return was;
    }
    let a = v.x.atan2(-v.y).to_degrees();
    if a.abs() <= TRAVEL {
        a
    } else if was >= 0.0 {
        TRAVEL
    } else {
        -TRAVEL
    }
}

/// A track's round play / pause button.
fn track_button(ui: &mut egui::Ui, going: bool, rate: f64) -> egui::Response {
    let (rect, resp) = ui.allocate_exact_size(vec2(24.0, 24.0), Sense::click());
    let p = ui.painter();
    let c = rect.center();
    let col = if going { colour(rate) } else { theme::P.text };
    let fill = if resp.hovered() { theme::P.raised_hover } else { theme::P.panel };
    p.circle(c, 11.0, fill, Stroke::new(1.5, col));
    if going {
        for dx in [-2.5, 2.5] {
            p.rect_filled(Rect::from_center_size(c + vec2(dx, 0.0), vec2(2.5, 9.0)), 0.5, col);
        }
    } else {
        let pts = vec![c + vec2(-3.0, -5.0), c + vec2(5.5, 0.0), c + vec2(-3.0, 5.0)];
        p.add(Shape::convex_polygon(pts, col, Stroke::NONE));
    }
    resp.on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// The track's speed now: a motor's rpm (measured with Real motors), a part's rpm or LDU/s.
fn live_text(m: &ModelView, mech: &Mechanism, tr: &Track, head: f64) -> String {
    if !tr.on {
        return "off".to_string();
    }
    if tr.paused {
        return "paused".to_string();
    }
    let v = m.model.timeline.speed_of(tr, head);
    match tr.target {
        Target::Motor(i) => match &m.model.real {
            Some(r) => r.motor(i).map_or_else(String::new, |t| format!("{:+.0} rpm", t.rpm)),
            None => format!("{:+.0} rpm", mech.motors.get(i).map_or(0.0, |mo| mo.rpm) * v),
        },
        Target::FreeMotor(k) => format!("{:+.0} rpm", mech.unconnected_motors.get(k).map_or(0.0, |mo| mo.rpm) * v),
        Target::Part { body, .. } if mech.bodies.get(body as usize).is_some_and(|b| b.axis.is_none()) => format!("{v:+.0} LDU/s"),
        Target::Part { .. } => format!("{v:+.0} rpm"),
        Target::Pump { .. } => format!("{:.0} strokes/min", v.abs()),
    }
}

/// The knob at `c`: the backward half of the scale blue, the forward half lime, brighter up to
/// the stop it is at, and the pointer (at `held`, the pointer's angle, while it is turned; dimmed
/// while the track is paused).
fn paint_knob(p: &egui::Painter, c: Pos2, rate: f64, held: Option<f32>, hovered: bool, paused: bool) {
    let stop = stop_of(rate) as i32 - STOP as i32;
    let long = |s: i32| [0.0, 1.0, 4.0].contains(&RATES[(s + STOP as i32) as usize].abs());
    paint_dial(p, c, STOP as i32, stop, held, hovered, paused, &long);
}

/// A dial at `c` with `n` steps each side of the top (off, or stopped): the backward half of the
/// scale blue, the forward half lime, brighter up to step `at`; a tick at every step, longer
/// where `long` says; the pointer at `held` (the pointer's angle) while it is turned, dimmed
/// with `dim`.
#[allow(clippy::too_many_arguments)]
fn paint_dial(p: &egui::Painter, c: Pos2, n: i32, at_step: i32, held: Option<f32>, hovered: bool, dim: bool, long: &dyn Fn(i32) -> bool) {
    let step = TRAVEL / n.max(1) as f32;
    let at = |deg: f32, r: f32| {
        let a = deg.to_radians();
        c + vec2(a.sin(), -a.cos()) * r
    };
    let arc = |from: f32, to: f32, r: f32| -> Vec<Pos2> {
        let n = ((to - from).abs() / 4.0).ceil().max(1.0) as usize;
        (0..=n).map(|k| at(from + (to - from) * k as f32 / n as f32, r)).collect()
    };
    let deg = at_step as f32 * step;
    p.add(Shape::line(arc(-TRAVEL, 0.0, KNOB_R), Stroke::new(5.0, theme::P.reverse_dim)));
    p.add(Shape::line(arc(0.0, TRAVEL, KNOB_R), Stroke::new(5.0, theme::P.accent_dim)));
    let col = colour(f64::from(at_step));
    let col = if dim { col.gamma_multiply(0.5) } else { col };
    if at_step != 0 {
        p.add(Shape::line(arc(0.0, deg, KNOB_R), Stroke::new(5.0, col)));
    }
    for s in -n..=n {
        let d = s as f32 * step;
        let (r0, w) = if long(s) { (KNOB_R + 9.0, 1.5) } else { (KNOB_R + 6.5, 1.0) };
        p.line_segment([at(d, KNOB_R + 4.0), at(d, r0)], Stroke::new(w, theme::P.text_weak));
    }
    let face = if hovered { theme::P.raised_hover } else { theme::P.panel };
    p.circle(c, KNOB_R - 8.0, face, Stroke::new(1.5, theme::P.border));
    // The pointer follows the hand while turning; a faint mark shows the step it will take.
    let needle = held.unwrap_or(deg);
    if held.is_some() {
        p.circle_filled(at(deg, KNOB_R - 13.0), 2.5, col);
    }
    p.line_segment([c, at(needle, KNOB_R - 11.0)], Stroke::new(3.5, col));
    p.circle_filled(c, 4.5, col);
}

/// A controller's dial (a speed regulator's), drawn like a track's knob: `n` steps each way of
/// off at the top. It turns to where the pointer is round it, snapping to the steps; scroll steps
/// it, double-click turns it off. Returns the response and the setting it was turned to this
/// frame, if it changed.
pub fn step_dial(ui: &mut egui::Ui, n: i32, setting: i32) -> (egui::Response, Option<i32>) {
    let n = n.max(1);
    let step = TRAVEL / n as f32;
    let size = 2.0 * KNOB_R + 18.0;
    let (rect, resp) = ui.allocate_exact_size(vec2(size, size), Sense::click_and_drag());
    // The angle the pointer holds it at, while it is turned.
    let id = resp.id.with("held");
    let mut held: Option<f32> = ui.ctx().data(|d| d.get_temp(id));
    let mut to = setting;
    if resp.drag_started() {
        held = Some(setting as f32 * step);
    }
    if let Some(h) = held.as_mut() {
        if let Some(p) = resp.interact_pointer_pos() {
            *h = pointer_angle(p - rect.center(), *h);
        }
        to = ((*h / step).round() as i32).clamp(-n, n);
    }
    if resp.drag_stopped() || !resp.dragged() && !resp.drag_started() {
        held = None;
    }
    ui.ctx().data_mut(|d| match held {
        Some(h) => {
            d.insert_temp(id, h);
        }
        None => d.remove::<f32>(id),
    });
    if resp.hovered() {
        let wheel: f32 = ui.input(|i| {
            i.events
                .iter()
                .filter_map(|e| match e {
                    egui::Event::MouseWheel { delta, .. } => Some((delta.y + delta.x).signum()),
                    _ => None,
                })
                .sum()
        });
        to = (to + wheel as i32).clamp(-n, n);
        ui.ctx().input_mut(|i| i.smooth_scroll_delta = egui::Vec2::ZERO);
    }
    if resp.double_clicked() {
        to = 0;
    }
    let hovered = resp.hovered() || held.is_some();
    let cursor = if held.is_some() { egui::CursorIcon::Grabbing } else { egui::CursorIcon::Grab };
    let resp = resp.on_hover_cursor(cursor);
    paint_dial(ui.painter(), rect.center(), n, to, held, hovered, false, &|s| s == 0 || s.abs() == n);
    (resp, (to != setting).then_some(to))
}

/// The last card: the selected part gets a knob (a track at 30 rpm, running), or why it can't.
#[allow(clippy::too_many_arguments)]
fn add_selected(
    ui: &mut egui::Ui,
    mech: &Mechanism,
    tl: &mut Timeline,
    selected: Result<Target, &str>,
    label: &dyn Fn(Target) -> String,
    playing: bool,
    act: &mut Act,
    commit: &mut Option<&'static str>,
) {
    let can = selected.ok().filter(|t| t.body().is_some_and(|b| tl.track_of(mech, b).is_none()));
    let (title, sub) = match (selected, can) {
        (Ok(_), None) => ("Selected".to_string(), "has its knob (outlined)".to_string()),
        (Ok(_), Some(t)) => ("+ Play selected".to_string(), label(t)),
        (Err(why), _) => ("+ Play selected".to_string(), why.to_string()),
    };
    let w = 140.0;
    let h = 2.0 * KNOB_R + 88.0;
    let (rect, resp) = ui.allocate_exact_size(vec2(w, h), if can.is_some() { Sense::click() } else { Sense::hover() });
    let p = ui.painter();
    let col = if can.is_some() { theme::P.accent } else { theme::P.border };
    let fill = if can.is_some() && resp.hovered() { theme::P.accent_bg } else { Color32::TRANSPARENT };
    p.rect_filled(rect, 8.0, fill);
    dashed(p, rect.shrink(0.5), Stroke::new(1.0, col));
    let text_col = if can.is_some() { theme::P.accent } else { theme::P.text_weak };
    p.text(rect.center() - vec2(0.0, 14.0), Align2::CENTER_CENTER, title, FontId::proportional(14.0), text_col);
    let galley = p.layout(sub, FontId::proportional(12.0), theme::P.text_weak, w - 20.0);
    let at = pos2(rect.center().x - galley.size().x * 0.5, rect.center().y + 2.0);
    p.galley(at, galley, theme::P.text_weak);
    let resp = resp.on_hover_text("Give the selected gear, axle or slide a knob and start it at 1×").help("play");
    if resp.clicked()
        && let Some(t) = can
    {
        tl.tracks.push(Track::new(t, t.own_speed()));
        *commit = Some("Play selected");
        if !playing {
            act.play = true;
        }
    }
}

/// A dashed rounded-off outline (straight dashes round the rectangle).
fn dashed(p: &egui::Painter, r: Rect, s: Stroke) {
    let corners = [r.left_top(), r.right_top(), r.right_bottom(), r.left_bottom(), r.left_top()];
    for w in corners.windows(2) {
        p.extend(Shape::dashed_line(&[w[0], w[1]], s, 6.0, 4.0));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_knob_follows_the_pointer_and_never_jumps_ends() {
        use egui::vec2;
        assert!((pointer_angle(vec2(0.0, -20.0), 0.0)).abs() < 1e-4);
        assert!((pointer_angle(vec2(20.0, 0.0), 0.0) - 90.0).abs() < 1e-4);
        assert!((pointer_angle(vec2(-20.0, 0.0), 0.0) + 90.0).abs() < 1e-4);
        // Below, in the gap: held at the end it came from.
        assert_eq!(pointer_angle(vec2(1.0, 20.0), 130.0), TRAVEL);
        assert_eq!(pointer_angle(vec2(1.0, 20.0), -130.0), -TRAVEL);
        // At the centre: where it was.
        assert_eq!(pointer_angle(vec2(1.0, 1.0), 40.0), 40.0);
    }

    #[test]
    fn stops_read_and_round() {
        assert_eq!(RATES[STOP], 0.0);
        assert_eq!(stop_of(1.0), 16);
        assert_eq!(rate_text(0.125), "▶ ⅛×");
        assert_eq!(rate_text(-0.0625), "◀ 1/16×");
        assert_eq!(stop_of(-0.3), 7);
        assert_eq!(rate_text(0.0), "Stopped");
        assert_eq!(rate_text(1.0), "▶ 1×");
        assert_eq!(rate_text(-0.5), "◀ ½×");
        assert_eq!(rate_text(1.5), "▶ 1½×");
    }
}
