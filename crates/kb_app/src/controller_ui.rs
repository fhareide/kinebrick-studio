//! Controllers (plan `docs/plans/play-controls.md` §4): a battery box's switch or a speed
//! regulator's dial, wired to motors by cables. A card for each in the Play tab, and a handle at
//! each in the view while simulating: ◀ setting ▶, scroll steps it. Changing it drives its motors
//! at once and writes the controller's `CONTROL` line (one undo step).

use crate::help::HelpExt;
use crate::theme;
use crate::timeline_ui::Act;
use crate::view::ModelView;
use egui::{Sense, vec2};
use kb_partdata::power::{ControlKind, PieceMotion};
use kb_render::OrbitCamera;
use kb_sim::controls::Controller;

/// `s` as the controller reads it: "Forward", "Off", "◀ 3 of 6".
pub fn setting_text(c: &Controller, s: i32) -> String {
    match (c.kind, s) {
        (_, 0) => "Off".to_string(),
        (ControlKind::Switch, s) if s > 0 => "Forward".to_string(),
        (ControlKind::Switch, _) => "Reverse".to_string(),
        (ControlKind::Dial(n), s) => format!("{} {} of {n}", if s > 0 { "▶" } else { "◀" }, s.abs()),
    }
}

fn colour(s: i32) -> egui::Color32 {
    match s.signum() {
        1 => theme::P.accent,
        -1 => theme::P.reverse,
        _ => theme::P.text_weak,
    }
}

/// One wheel notch's direction this frame (0 with none).
fn wheel(ui: &egui::Ui) -> i32 {
    let w: f32 = ui.input(|i| {
        i.events
            .iter()
            .filter_map(|e| match e {
                egui::Event::MouseWheel { delta, .. } => Some((delta.y + delta.x).signum()),
                _ => None,
            })
            .sum()
    });
    w as i32
}

/// A card for each programmable hub (`PROGRAM` lines): its program, its ports, whether it runs,
/// and the last lines the program printed.
pub fn hub_cards(ui: &mut egui::Ui, m: &ModelView, act: &mut Act) {
    use kb_sim::hubs::HubState;
    let Some(hubs) = &m.model.hubs else { return };
    for (k, h) in hubs.info().into_iter().enumerate() {
        let border = match h.state {
            HubState::Running(_) => theme::P.accent_dim,
            HubState::Failed(_) => theme::P.reverse_dim,
            _ => theme::P.border,
        };
        egui::Frame::new().fill(theme::P.raised).stroke(egui::Stroke::new(1.0, border)).corner_radius(8.0).inner_margin(10.0).show(
            ui,
            |ui| {
                ui.set_width(220.0);
                ui.vertical(|ui| {
                    ui.add(egui::Label::new(egui::RichText::new(&h.name).strong()).truncate())
                        .on_hover_text("A hub running a Pybricks program on the real Pybricks firmware")
                        .help("hubs");
                    ui.label(egui::RichText::new(&h.program).monospace());
                    let ports: Vec<String> = h.ports.iter().map(|(p, what)| format!("{p}: {what}")).collect();
                    ui.label(egui::RichText::new(ports.join(", ")).weak());
                    let (state, colour) = match &h.state {
                        HubState::Waiting => ("Starts when it plays".to_string(), theme::P.text_weak),
                        HubState::Running(s) => (format!("Running, {s:.1} s"), theme::P.accent),
                        HubState::Ended => ("The program ended".to_string(), theme::P.text_weak),
                        HubState::Failed(_) => ("Could not start".to_string(), theme::P.reverse),
                    };
                    ui.add(egui::Label::new(egui::RichText::new(state).color(colour)).wrap());
                    if let Some(e) = &h.error {
                        let at = e.line.map_or(String::new(), |l| format!("line {l}: "));
                        ui.add(egui::Label::new(egui::RichText::new(format!("{at}{}", e.message)).color(theme::P.error).small()).wrap());
                    }
                    hub_shows(ui, hubs, k, &h);
                    if ui
                        .button(format!("{} Edit program", crate::kit::icon::CODE))
                        .on_hover_text("Opens the program in the Program pane")
                        .help("hubs")
                        .clicked()
                    {
                        act.edit_program = Some(h.hub.clone());
                    }
                    if !h.recent.is_empty() {
                        ui.add_space(4.0);
                        for line in &h.recent[h.recent.len().saturating_sub(6)..] {
                            ui.add(egui::Label::new(egui::RichText::new(line).monospace().small()).truncate());
                        }
                    }
                });
            },
        );
    }
}

/// Buttons held down while the pointer is on them: each label and its flag, laid out in a row.
fn hold_buttons(ui: &mut egui::Ui, buttons: &[(&str, u8, &str)]) -> u8 {
    let mut held = 0;
    ui.horizontal(|ui| {
        for &(label, flag, tip) in buttons {
            let b = ui.add(egui::Button::new(label).min_size(egui::vec2(28.0, 22.0))).on_hover_text(tip);
            if b.is_pointer_button_down_on() {
                held |= flag;
            }
        }
    });
    held
}

/// The colour of a Colour Light Matrix's light: a LEGO colour id in the low four bits, its
/// brightness (0–10) in the high four.
fn colour_of_id(id: u8) -> egui::Color32 {
    let lit = f32::from((id >> 4).min(10)) / 10.0;
    let c = colour_of_lego(id & 0x0F);
    let dim = |v: u8| (30.0 + (f32::from(v) - 30.0).max(0.0) * lit) as u8;
    egui::Color32::from_rgb(dim(c.r()), dim(c.g()), dim(c.b()))
}

/// The colour of a LEGO colour id (0–10), as the hub's devices take them.
fn colour_of_lego(id: u8) -> egui::Color32 {
    match id {
        1 => egui::Color32::from_rgb(230, 80, 170),
        2 => egui::Color32::from_rgb(140, 70, 200),
        3 => egui::Color32::from_rgb(40, 90, 230),
        4 => egui::Color32::from_rgb(60, 190, 220),
        5 => egui::Color32::from_rgb(40, 180, 70),
        6 => egui::Color32::from_rgb(170, 210, 40),
        7 => egui::Color32::from_rgb(240, 210, 40),
        8 => egui::Color32::from_rgb(240, 130, 30),
        9 => egui::Color32::from_rgb(220, 40, 40),
        10 => egui::Color32::from_rgb(240, 240, 240),
        _ => egui::Color32::from_rgb(30, 30, 30),
    }
}

/// A grid of `cols` lit squares, row by row.
fn lit_grid(ui: &mut egui::Ui, cols: usize, cells: &[egui::Color32], size: f32) {
    let rows = cells.len().div_ceil(cols);
    let gap = 2.0;
    let (rect, _) = ui.allocate_exact_size(egui::vec2(cols as f32 * (size + gap), rows as f32 * (size + gap)), Sense::hover());
    for (i, c) in cells.iter().enumerate() {
        let (x, y) = ((i % cols) as f32, (i / cols) as f32);
        let min = rect.min + egui::vec2(x * (size + gap), y * (size + gap));
        ui.painter().rect_filled(egui::Rect::from_min_size(min, egui::vec2(size, size)), 2.0, *c);
    }
}

/// What hub `k` shows (its light, light matrix, tone, tilt and its devices' lights), and its
/// buttons to press.
fn hub_shows(ui: &mut egui::Ui, hubs: &kb_sim::hubs::Hubs, k: usize, h: &kb_sim::hubs::HubInfo) {
    use kb_sim::hubs::{Sense as S, button};
    let shown = &h.shown;
    ui.add_space(4.0);
    ui.horizontal(|ui| {
        let [r, g, b] = shown.hub.light;
        let (rect, _) = ui.allocate_exact_size(egui::vec2(14.0, 14.0), Sense::hover());
        ui.painter().circle_filled(rect.center(), 6.0, egui::Color32::from_rgb(r, g, b));
        ui.painter().circle_stroke(rect.center(), 6.0, egui::Stroke::new(1.0, theme::P.border));
        ui.weak("Light").on_hover_text("The hub's status light, as the program sets it (hub.light)");
        if shown.hub.beep_hz > 0 {
            ui.label(format!("♪ {} Hz", shown.hub.beep_hz)).on_hover_text("The tone the hub's speaker plays (hub.speaker)");
        }
    });
    if h.kind.is_some_and(kb_sim::hubs::HubKind::has_matrix) {
        let cells: Vec<egui::Color32> = shown
            .hub
            .matrix
            .iter()
            .map(|&v| {
                let v = (f32::from(v.min(100)) / 100.0 * 230.0) as u8;
                egui::Color32::from_rgb(25 + v, 25 + v / 2, 25)
            })
            .collect();
        lit_grid(ui, 5, &cells, 9.0);
    }
    if h.kind.is_some_and(kb_sim::hubs::HubKind::has_imu) {
        let [x, y, z] = shown.accel.map(f64::from);
        let g = (x * x + y * y + z * z).sqrt().max(1.0);
        // Whole degrees, without a "-0".
        let pitch = (-x).atan2((y * y + z * z).sqrt()).to_degrees().round() + 0.0;
        let roll = y.atan2(z).to_degrees().round() + 0.0;
        ui.label(egui::RichText::new(format!("Tilt {pitch:.0}° / {roll:.0}°, {:.2} g", g / 9806.65)).weak().small())
            .on_hover_text("What the hub's IMU reads: pitch and roll, and its acceleration (hub.imu)");
    }
    for &(port, sense) in &h.shows {
        let out = &shown.ports[port];
        let letter = (b'A' + port as u8) as char;
        ui.horizontal(|ui| {
            ui.weak(format!("{letter}:"));
            match sense {
                S::Light => {
                    let pct = if out.coast { 0 } else { i32::from(out.duty).abs() / 10 };
                    ui.label(format!("light {pct}%"));
                }
                S::Matrix => lit_grid(ui, 3, &out.lights.map(colour_of_id), 7.0),
                S::Distance => {
                    let cells: Vec<egui::Color32> =
                        out.lights[..4].iter().map(|&v| egui::Color32::from_gray(70 + (f32::from(v.min(100)) * 1.85) as u8)).collect();
                    lit_grid(ui, 4, &cells, 7.0);
                }
                S::Colour => {
                    let cells: Vec<egui::Color32> =
                        out.lights[..3].iter().map(|&v| egui::Color32::from_gray(70 + (f32::from(v.min(100)) * 1.85) as u8)).collect();
                    lit_grid(ui, 3, &cells, 7.0);
                }
                _ => {}
            }
        });
    }
    let held = hold_buttons(
        ui,
        &[
            ("◀", button::LEFT, "The hub's left button: held while you press it"),
            ("●", button::CENTER, "The hub's centre button: held while you press it (it doesn't stop the program here)"),
            ("▶", button::RIGHT, "The hub's right button: held while you press it"),
        ],
    );
    if held != h.buttons {
        hubs.set_buttons(k, held);
    }
}

/// A Powered Up Remote's card (a Remote in the model): its buttons, held while pressed.
pub fn remote_card(ui: &mut egui::Ui, m: &ModelView) {
    use kb_sim::hubs::button;
    let Some(hubs) = &m.model.hubs else { return };
    if !hubs.has_remote() {
        return;
    }
    egui::Frame::new().fill(theme::P.raised).stroke(egui::Stroke::new(1.0, theme::P.border)).corner_radius(8.0).inner_margin(10.0).show(
        ui,
        |ui| {
            ui.set_width(160.0);
            ui.vertical(|ui| {
                ui.label(egui::RichText::new("Remote").strong())
                    .on_hover_text("The Powered Up Remote in the model: a hub's program finds it with Remote()")
                    .help("hubs");
                let mut held = 0;
                ui.horizontal(|ui| {
                    ui.vertical(|ui| {
                        held |= hold_buttons(ui, &[("+", button::LEFT_PLUS, "Left +")]);
                        held |= hold_buttons(ui, &[("●", button::LEFT_RED, "Left red")]);
                        held |= hold_buttons(ui, &[("−", button::LEFT_MINUS, "Left −")]);
                    });
                    ui.vertical(|ui| {
                        ui.add_space(26.0);
                        held |= hold_buttons(ui, &[("●", button::GREEN, "The green centre button")]);
                    });
                    ui.vertical(|ui| {
                        held |= hold_buttons(ui, &[("+", button::RIGHT_PLUS, "Right +")]);
                        held |= hold_buttons(ui, &[("●", button::RIGHT_RED, "Right red")]);
                        held |= hold_buttons(ui, &[("−", button::RIGHT_MINUS, "Right −")]);
                    });
                });
                hubs.set_remote(held);
            });
        },
    );
}

/// The cards, one per controller (none without controllers). `motor` names motor `i`.
pub fn cards(ui: &mut egui::Ui, m: &ModelView, motor: &dyn Fn(usize) -> String, act: &mut Act) {
    for (k, c) in m.model.controls.list.iter().enumerate() {
        let border = match c.setting.signum() {
            1 => theme::P.accent_dim,
            -1 => theme::P.reverse_dim,
            _ => theme::P.border,
        };
        let resp = egui::Frame::new()
            .fill(theme::P.raised)
            .stroke(egui::Stroke::new(1.0, border))
            .corner_radius(8.0)
            .inner_margin(10.0)
            .show(ui, |ui| {
                ui.set_width(160.0);
                ui.vertical_centered(|ui| {
                    let name = ui.add(egui::Label::new(egui::RichText::new(&c.name).strong()).truncate().sense(Sense::click()));
                    if name.on_hover_text("A controller in the model: click to select it").help("controllers").clicked() {
                        act.select = Some(c.part);
                    }
                    ui.add_space(6.0);
                    match c.kind {
                        ControlKind::Switch => {
                            ui.horizontal(|ui| {
                                for (s, text) in [(-1, "Reverse"), (0, "Off"), (1, "Forward")] {
                                    let b = egui::Button::selectable(c.setting == s, text);
                                    if ui.add(b).help("controllers").clicked() && c.setting != s {
                                        act.control = Some((k, s));
                                    }
                                }
                            });
                        }
                        ControlKind::Dial(n) => {
                            let n = n as i32;
                            // The dial, turned like a track's knob: right forward, left reverse,
                            // the top off.
                            let (dial, to) = crate::play_ui::step_dial(ui, n, c.setting);
                            dial.on_hover_text(
                                "Turn it round: right is forward, left reverse, the top is off. Scroll steps it; double-click for off.",
                            )
                            .help("controllers");
                            if let Some(s) = to {
                                act.control = Some((k, s));
                            }
                            ui.horizontal(|ui| {
                                if ui.add_enabled(c.setting > -n, egui::Button::new("‹").min_size(vec2(26.0, 22.0))).clicked() {
                                    act.control = Some((k, c.setting - 1));
                                }
                                let l = ui.add_sized(
                                    vec2(80.0, 22.0),
                                    egui::Label::new(egui::RichText::new(setting_text(c, c.setting)).strong().color(colour(c.setting)))
                                        .sense(Sense::click()),
                                );
                                if l.hovered() {
                                    let w = wheel(ui);
                                    if w != 0 {
                                        act.control = Some((k, c.clamp(c.setting + w)));
                                    }
                                    ui.ctx().input_mut(|i| i.smooth_scroll_delta = egui::Vec2::ZERO);
                                }
                                if l.on_hover_text("Scroll to turn it; double-click for off").help("controllers").double_clicked() {
                                    act.control = Some((k, 0));
                                }
                                if ui.add_enabled(c.setting < n, egui::Button::new("›").min_size(vec2(26.0, 22.0))).clicked() {
                                    act.control = Some((k, c.setting + 1));
                                }
                            });
                        }
                    }
                    ui.add_space(4.0);
                    if c.motors.is_empty() && c.free.is_empty() {
                        ui.colored_label(theme::P.warn, "No motor wired to it").help("controllers");
                    } else {
                        let mut names: Vec<String> = c.motors.iter().map(|&i| motor(i)).collect();
                        match c.free.len() {
                            0 => {}
                            1 => names.push("a motor that turns nothing".into()),
                            n => names.push(format!("{n} motors that turn nothing")),
                        }
                        let runs = ui.weak(format!("Runs {}", names.join(", ")));
                        // A motor with nothing in it turns its own hub only.
                        if !c.free.is_empty() {
                            runs.help("motors");
                        }
                    }
                });
            })
            .response;
        if resp.contains_pointer() {
            act.hot = Some(c.part);
        }
    }
}

/// A handle at each controller in the view: ◀ setting ▶; a click on an arrow steps it, scroll
/// over it steps it.
pub fn handles(ui: &mut egui::Ui, rect: egui::Rect, m: &ModelView, camera: &OrbitCamera, act: &mut Act) {
    let (Some(mech), Some(conn)) = (&m.model.mech, &m.model.conn) else { return };
    let vp = camera.view_proj(rect.width() / rect.height().max(1.0));
    for (k, c) in m.model.controls.list.iter().enumerate() {
        let Some(&inst) = conn.inst_of.get(c.part as usize) else { continue };
        let inst = inst as usize;
        let pose = m.model.body_of_part(c.part).and_then(|b| mech.poses.get(b as usize)).copied().unwrap_or(glam::DAffine3::IDENTITY);
        let Some(i) = m.model.loaded.scene.instances.get(inst) else { continue };
        // Over its switch or dial when it has one, which is clicked itself; else at the part.
        let piece = c.piece.as_ref().zip(m.poses.piece(&c.file));
        let pos = match piece {
            Some((p, at)) => (pose * i.xform * at.line * p.motion.at(c.setting)).transform_point3((at.lo + at.hi) * 0.5).as_vec3(),
            None => (pose * i.xform).translation.as_vec3(),
        };
        let clip = vp * pos.extend(1.0);
        if clip.w <= 0.0 {
            continue;
        }
        let ndc = clip.truncate() / clip.w;
        let screen = egui::pos2(rect.min.x + (ndc.x * 0.5 + 0.5) * rect.width(), rect.min.y + (0.5 - ndc.y * 0.5) * rect.height());
        if !rect.contains(screen) {
            continue;
        }
        let n = c.kind.steps() as i32;
        egui::Area::new(ui.scope_id().with(("controller_handle", k)))
            .fixed_pos(screen - vec2(70.0, if piece.is_some() { 64.0 } else { 34.0 }))
            .order(egui::Order::Foreground)
            .show(ui.ctx(), |ui| {
                let r = egui::Frame::new()
                    .fill(theme::P.overlay_bg)
                    .stroke(egui::Stroke::new(1.0, colour(c.setting)))
                    .corner_radius(12.0)
                    .inner_margin(egui::Margin::symmetric(6, 2))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            if ui.add_enabled(c.setting > -n, egui::Button::new("◀").frame(false)).clicked() {
                                act.control = Some((k, c.setting - 1));
                            }
                            ui.label(egui::RichText::new(setting_text(c, c.setting)).strong().color(colour(c.setting)));
                            if ui.add_enabled(c.setting < n, egui::Button::new("▶").frame(false)).clicked() {
                                act.control = Some((k, c.setting + 1));
                            }
                        });
                    })
                    .response;
                if r.contains_pointer() {
                    act.hot = Some(c.part);
                    let w = wheel(ui);
                    if w != 0 {
                        act.control = Some((k, c.clamp(c.setting + w)));
                    }
                    ui.ctx().input_mut(|i| i.smooth_scroll_delta = egui::Vec2::ZERO);
                }
                r.on_hover_text(format!("{}: scroll or click the arrows to change it", c.name));
            });
    }
}

/// A controller piece being dragged: its setting when the drag began.
#[derive(Clone, Copy)]
struct Grab {
    start: i32,
}

/// The switch or dial itself, while simulating (or driving in Build): drag a switch along its slot or a dial round,
/// and it snaps to each setting; click a switch on or off (right-click for reverse), click a
/// dial up a step (right-click down); scroll over either to step it.
pub fn pieces(ui: &mut egui::Ui, rect: egui::Rect, m: &ModelView, camera: &OrbitCamera, act: &mut Act) {
    let (Some(mech), Some(conn)) = (&m.model.mech, &m.model.conn) else { return };
    let vp = camera.view_proj(rect.width() / rect.height().max(1.0));
    let screen = |p: glam::DVec3| -> Option<egui::Pos2> {
        let clip = vp * p.as_vec3().extend(1.0);
        if clip.w <= 0.0 {
            return None;
        }
        let ndc = clip.truncate() / clip.w;
        Some(egui::pos2(rect.min.x + (ndc.x * 0.5 + 0.5) * rect.width(), rect.min.y + (0.5 - ndc.y * 0.5) * rect.height()))
    };
    for (k, c) in m.model.controls.list.iter().enumerate() {
        let (Some(piece), Some(at)) = (&c.piece, m.poses.piece(&c.file)) else { continue };
        let Some(&inst) = conn.inst_of.get(c.part as usize) else { continue };
        let Some(i) = m.model.loaded.scene.instances.get(inst as usize) else { continue };
        let pose = m.model.body_of_part(c.part).and_then(|b| mech.poses.get(b as usize)).copied().unwrap_or(glam::DAffine3::IDENTITY);
        let base = pose * i.xform * at.line;
        let at_setting = |s: i32| base * piece.motion.at(s);
        let world = at_setting(c.setting);
        let mut area = egui::Rect::NOTHING;
        let mut behind = false;
        for n in 0..8 {
            let p = glam::DVec3::new(
                if n & 1 == 0 { at.lo.x } else { at.hi.x },
                if n & 2 == 0 { at.lo.y } else { at.hi.y },
                if n & 4 == 0 { at.lo.z } else { at.hi.z },
            );
            match screen(world.transform_point3(p)) {
                Some(q) => area.extend_with(q),
                None => behind = true,
            }
        }
        if behind || !rect.intersects(area) {
            continue;
        }
        // Small on screen: still a fair target.
        let area = area.expand2(((vec2(18.0, 18.0) - area.size()) * 0.5).max(egui::Vec2::ZERO)).intersect(rect);
        let id = ui.scope_id().with(("controller_piece", k));
        egui::Area::new(id).fixed_pos(area.min).order(egui::Order::Middle).show(ui.ctx(), |ui| {
            let (_, resp) = ui.allocate_exact_size(area.size(), Sense::click_and_drag());
            if resp.drag_started() {
                ui.ctx().data_mut(|d| d.insert_temp(id, Grab { start: c.setting }));
            }
            if resp.dragged()
                && let Some(grab) = ui.ctx().data(|d| d.get_temp::<Grab>(id))
                && let (Some(from), Some(now)) = ui.ctx().input(|i| (i.pointer.press_origin(), i.pointer.latest_pos()))
            {
                let steps = drag_steps(piece.motion, at, &at_setting, grab.start, &screen, from, now);
                let s = c.clamp(grab.start + steps);
                act.hot = Some(c.part);
                if s != c.setting {
                    act.control = Some((k, s));
                }
                ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
                return;
            }
            if resp.drag_stopped() {
                ui.ctx().data_mut(|d| d.remove::<Grab>(id));
            }
            if !resp.hovered() {
                return;
            }
            act.hot = Some(c.part);
            ui.ctx().set_cursor_icon(egui::CursorIcon::Grab);
            let w = wheel(ui);
            if w != 0 {
                act.control = Some((k, c.clamp(c.setting + w)));
            }
            ui.ctx().input_mut(|i| i.smooth_scroll_delta = egui::Vec2::ZERO);
            let (click, back) = match c.kind {
                ControlKind::Switch => (if c.setting == 0 { 1 } else { 0 }, if c.setting == 0 { -1 } else { 0 }),
                ControlKind::Dial(_) => (c.clamp(c.setting + 1), c.clamp(c.setting - 1)),
            };
            if resp.clicked() {
                act.control = Some((k, click));
            } else if resp.secondary_clicked() {
                act.control = Some((k, back));
            }
            let how = match c.kind {
                ControlKind::Switch => "drag it along its slot, or click: on or off, right-click: reverse",
                ControlKind::Dial(_) => "drag it round, or click: up a step, right-click: down",
            };
            resp.on_hover_text(format!("{}: {}\n{how}", c.name, setting_text(c, c.setting))).help("controllers");
        });
    }
}

/// How many settings a drag from `from` to `now` moves the piece from setting `start`: along the
/// slot's direction on screen for a slide, round the dial's centre on screen for a turn.
fn drag_steps(
    motion: PieceMotion,
    at: crate::control_pose::PieceAt,
    at_setting: &dyn Fn(i32) -> glam::DAffine3,
    start: i32,
    screen: &dyn Fn(glam::DVec3) -> Option<egui::Pos2>,
    from: egui::Pos2,
    now: egui::Pos2,
) -> i32 {
    let centre = (at.lo + at.hi) * 0.5;
    let (a, b) = (at_setting(start), at_setting(start + 1));
    match motion {
        PieceMotion::Slide { .. } => {
            let (Some(p0), Some(p1)) = (screen(a.transform_point3(centre)), screen(b.transform_point3(centre))) else { return 0 };
            let step = p1 - p0;
            if step.length() < 2.0 {
                return 0;
            }
            ((now - from).dot(step) / step.length_sq()).round() as i32
        }
        PieceMotion::Turn { axis: (x, y, z), .. } => {
            // A point on the rim, and the axis' foot under the centre.
            let axis = glam::DVec3::new(x, y, z).normalize_or_zero();
            let foot = axis * centre.dot(axis);
            let half = (at.hi - at.lo) * 0.5;
            let side = if axis.x.abs() > 0.9 { glam::DVec3::Y } else { glam::DVec3::X };
            let rim = foot + axis.cross(side).normalize_or_zero() * half.max_element();
            let (Some(o), Some(r0), Some(r1)) =
                (screen(a.transform_point3(foot)), screen(a.transform_point3(rim)), screen(b.transform_point3(rim)))
            else {
                return 0;
            };
            let wrap = |d: f32| (d + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI;
            let step = wrap((r1 - o).angle() - (r0 - o).angle());
            if step.abs() < 0.02 {
                // Seen edge on: drag up and down instead, a step per 20 points.
                return ((from.y - now.y) / 20.0).round() as i32;
            }
            if (from - o).length() < 4.0 {
                return 0;
            }
            (wrap((now - o).angle() - (from - o).angle()) / step).round() as i32
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control_pose::PieceAt;
    use glam::{DAffine3, DVec3};

    // Seen from above: screen x is model x, screen y is model z, one point per LDU.
    fn top(p: DVec3) -> Option<egui::Pos2> {
        Some(egui::pos2(p.x as f32, p.z as f32))
    }

    fn piece() -> PieceAt {
        PieceAt { line: DAffine3::IDENTITY, lo: DVec3::splat(-10.0), hi: DVec3::splat(10.0) }
    }

    #[test]
    fn a_switch_dragged_along_its_slot_steps_a_setting_a_step_and_across_it_none() {
        let motion = PieceMotion::Slide { axis: (1.0, 0.0, 0.0), step: 6.0 };
        let at = |s: i32| motion.at(s);
        let from = egui::pos2(0.0, 0.0);
        assert_eq!(drag_steps(motion, piece(), &at, 0, &top, from, egui::pos2(7.0, 0.0)), 1);
        assert_eq!(drag_steps(motion, piece(), &at, 0, &top, from, egui::pos2(-12.0, 1.0)), -2);
        assert_eq!(drag_steps(motion, piece(), &at, 0, &top, from, egui::pos2(2.0, 0.0)), 0, "snaps back short of half a step");
        assert_eq!(drag_steps(motion, piece(), &at, 0, &top, from, egui::pos2(0.0, 30.0)), 0, "across the slot");
    }

    #[test]
    fn a_dial_dragged_round_steps_the_way_it_turns() {
        let motion = PieceMotion::Turn { axis: (0.0, 1.0, 0.0), step: 30.0 };
        let at = |s: i32| motion.at(s);
        // The rim point at one setting, dragged to where it sits at another.
        let rim = |s: i32| top(motion.at(s).transform_point3(DVec3::new(10.0, 0.0, 0.0))).unwrap();
        assert_eq!(drag_steps(motion, piece(), &at, 0, &top, rim(0), rim(2)), 2);
        assert_eq!(drag_steps(motion, piece(), &at, 0, &top, rim(0), rim(-1)), -1);
        assert_eq!(drag_steps(motion, piece(), &at, 0, &top, rim(1), rim(3)), 2, "from wherever it is grabbed");
    }
}
