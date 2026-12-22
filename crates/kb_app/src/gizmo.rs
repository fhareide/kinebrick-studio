//! The tools on top of the view (Build) and their handles on the selection: Select (no handles;
//! floating under it while it is the tool, a toggle for whether a click takes the clicked part or its
//! whole submodel),
//! Move (an arrow along each model axis), Rotate (a ring round each) and Swing (no handles: a part
//! on a pin or axle swings on it when dragged, to close a loop onto another pin, and one that
//! can't says why; in the other tools dragging it moves it). Dragging a handle is a move or turn locked to its axis
//! (`view::Transform`): on the grid (the toolbar's Grid button), Ctrl off it, Shift finer, a typed number exact, the readout and the pose box
//! as usual; letting go keeps it.

use crate::help::HelpExt;
use crate::view::{ModelView, TransformMode};
use kb_editor::grid::{Grid, GridPreset, eval_degrees};
use kb_render::OrbitCamera;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Tool {
    #[default]
    Select,
    Move,
    Rotate,
    Swing,
    /// Joins a pin, hole or axle to another, moving what has to move (`connect_ui`).
    Connect,
}

/// A handle: a move along or a turn about model axis 0 (X), 1 (Y) or 2 (Z).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Handle {
    pub mode: TransformMode,
    pub axis: usize,
}

const COLOURS: [egui::Color32; 3] =
    [egui::Color32::from_rgb(230, 80, 80), egui::Color32::from_rgb(110, 200, 90), egui::Color32::from_rgb(90, 140, 240)];
const HOVER: egui::Color32 = egui::Color32::from_rgb(255, 210, 60);
/// A cable point's twist ring.
const TWIST: egui::Color32 = egui::Color32::from_rgb(230, 150, 50);
/// The handles' size, as a share of the camera's distance to its target.
const SIZE: f32 = 0.12;
/// Points round a ring.
const RING: usize = 64;
/// How near the pointer must be to take a handle (points).
const REACH: f32 = 8.0;

/// What the toolbar changed: the tool, what a click selects, the grid, the overlap toggle.
#[derive(Debug, Default)]
pub struct ToolbarPicks {
    pub tool: Option<Tool>,
    /// Clicks take only the clicked part (`false`: its whole submodel).
    pub select_parts: Option<bool>,
    /// Clicks take the part's whole body.
    pub pick_bodies: Option<bool>,
    pub grid: Option<Grid>,
    pub overlap: Option<bool>,
    /// Edit connections mode on or off.
    pub links: Option<bool>,
}

/// The tool strip, top left of the view level with its View and Overlays menus: the tools as
/// icons, then the grid, the overlap toggle and Edit connections; floating under Select while it
/// is the tool, its part / submodel toggle. Returns what was changed and the strip's bottom edge, so what else
/// stands in that corner can go under it. Each shows its help card on hover.
#[allow(clippy::too_many_arguments)]
pub fn toolbar(
    ui: &egui::Ui,
    view: egui::Rect,
    tool: Tool,
    select_parts: bool,
    pick_bodies: bool,
    grid: &Grid,
    overlap: bool,
    links: bool,
) -> (ToolbarPicks, f32) {
    let mut picks = ToolbarPicks::default();
    let mut select_at = None;
    let shown = egui::Area::new(egui::Id::unique("tools"))
        .order(egui::Order::Foreground)
        .fixed_pos(egui::pos2(view.left() + 8.0, view.top() + 6.0))
        .show(ui.ctx(), |ui| {
            egui::Frame::new().fill(crate::theme::P.overlay_bg).corner_radius(6.0).inner_margin(egui::Margin::same(3)).show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 2.0;
                    for (t, icon, topic) in [
                        (Tool::Select, Icon::Select, "select"),
                        (Tool::Move, Icon::Move, "move-rotate"),
                        (Tool::Rotate, Icon::Rotate, "move-rotate"),
                        (Tool::Swing, Icon::Swing, "swing"),
                        (Tool::Connect, Icon::Connect, "connect"),
                    ] {
                        let resp = icon_button(ui, icon, tool == t).help(topic);
                        if resp.clicked() {
                            picks.tool = Some(t);
                        }
                        if t == Tool::Select {
                            select_at = Some(resp.rect);
                        }
                    }
                    divider(ui);
                    picks.grid = grid_menu(ui, grid);
                    if icon_button(ui, Icon::Overlap, overlap).help("overlap").clicked() {
                        picks.overlap = Some(!overlap);
                    }
                    divider(ui);
                    if icon_button(ui, Icon::Links, links).help("edit-connections").clicked() {
                        picks.links = Some(!links);
                    }
                });
            });
        });
    let mut bottom = shown.response.rect.bottom();
    // Floating under Select while it is the tool: what a click takes, its icon showing which; a
    // click on it swaps.
    if let Some(select) = select_at.filter(|_| tool == Tool::Select) {
        let toggle = egui::Area::new(egui::Id::unique("select scope"))
            .order(egui::Order::Foreground)
            .fixed_pos(egui::pos2(select.left() - 4.0, bottom + 3.0))
            .show(ui.ctx(), |ui| {
                egui::Frame::new().fill(crate::theme::P.overlay_bg).corner_radius(6.0).inner_margin(egui::Margin::same(3)).show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 2.0;
                        let icon = if select_parts { Icon::SelectPart } else { Icon::SelectSubmodel };
                        if icon_button(ui, icon, false).help("select").clicked() {
                            picks.select_parts = Some(!select_parts);
                        }
                        // On: a click takes the part's whole body, and the Selection pane shows it.
                        if icon_button(ui, Icon::SelectBody, pick_bodies).help("pick-body").clicked() {
                            picks.pick_bodies = Some(!pick_bodies);
                        }
                    });
                });
            });
        bottom = toggle.response.rect.bottom();
    }
    (picks, bottom)
}

/// The tool strip's icons, drawn as lines so they need no icon font.
#[derive(Clone, Copy)]
enum Icon {
    Select,
    /// A click takes the whole submodel: two stacked bricks in a frame.
    SelectSubmodel,
    /// A click takes the part: one brick.
    SelectPart,
    /// A click takes the body: three bricks locked together, filled.
    SelectBody,
    Move,
    Rotate,
    Swing,
    Connect,
    Grid,
    Overlap,
    Links,
}

/// The size of a tool strip button (style guide › Toolbars).
const BUTTON: egui::Vec2 = egui::vec2(28.0, 28.0);

/// A tool strip button: `raised_hover` on hover, `accent_bg` while it is the tool or on.
fn icon_button(ui: &mut egui::Ui, icon: Icon, selected: bool) -> egui::Response {
    let (rect, resp) = ui.allocate_exact_size(BUTTON, egui::Sense::click());
    resp.widget_info(|| egui::WidgetInfo::selected(egui::Role::Button, ui.is_enabled(), selected, ""));
    let fill = match () {
        _ if selected => crate::theme::P.accent_bg,
        _ if resp.hovered() => crate::theme::P.raised_hover,
        _ => egui::Color32::TRANSPARENT,
    };
    ui.painter().rect_filled(rect, crate::theme::radius::CONTROL, fill);
    paint_icon(ui, &resp, icon, selected);
    resp
}

/// The line between groups of the strip.
fn divider(ui: &mut egui::Ui) {
    ui.add_space(2.0);
    let (r, _) = ui.allocate_exact_size(egui::vec2(1.0, 18.0), egui::Sense::hover());
    ui.painter().rect_filled(r, 0.0, crate::theme::P.border);
    ui.add_space(2.0);
}

/// Draws `icon` over a button: accent while on, white on hover, else the icon colour.
fn paint_icon(ui: &egui::Ui, resp: &egui::Response, icon: Icon, selected: bool) {
    let colour = match () {
        _ if selected => crate::theme::P.accent,
        _ if resp.hovered() => egui::Color32::WHITE,
        _ => crate::theme::P.icon,
    };
    let stroke = egui::Stroke::new(1.5, colour);
    let painter = ui.painter_at(resp.rect);
    let c = resp.rect.center();
    let r = 7.0;
    // A point in the icon's own square, -1..1 each way, y down.
    let p = |x: f32, y: f32| c + egui::vec2(x, y) * r;
    let arrow_head = |tip: egui::Pos2, dir: egui::Vec2| {
        let (d, n) = (dir.normalized() * 0.4 * r, dir.normalized().rot90() * 0.35 * r);
        painter.line(vec![tip - d + n, tip, tip - d - n], stroke);
    };
    match icon {
        Icon::Select => {
            let pts = [(-0.55, -0.95), (-0.55, 0.6), (-0.15, 0.25), (0.15, 0.9), (0.4, 0.78), (0.1, 0.15), (0.6, 0.15)];
            painter.add(egui::Shape::closed_line(pts.iter().map(|&(x, y)| p(x, y)).collect(), stroke));
        }
        Icon::SelectSubmodel | Icon::SelectPart => {
            // A brick from x0 to x1, its body from y0 to y1, two studs on top.
            let brick = |x0: f32, x1: f32, y0: f32, y1: f32| {
                painter.rect_stroke(egui::Rect::from_two_pos(p(x0, y0), p(x1, y1)), 0.0, stroke, egui::StrokeKind::Middle);
                let (w, stud) = (x1 - x0, 0.22 * (y1 - y0).min(0.6) / 0.6 + 0.08);
                for k in [0.28, 0.72] {
                    let x = x0 + w * k;
                    painter.line(vec![p(x - 0.13, y0), p(x - 0.13, y0 - stud), p(x + 0.13, y0 - stud), p(x + 0.13, y0)], stroke);
                }
            };
            if matches!(icon, Icon::SelectSubmodel) {
                brick(-0.55, 0.35, -0.3, 0.12);
                brick(-0.35, 0.55, 0.12, 0.55);
                let frame = egui::Stroke::new(1.0, colour.gamma_multiply(0.7));
                painter.rect_stroke(egui::Rect::from_two_pos(p(-1.0, -0.95), p(1.0, 0.85)), 2.0, frame, egui::StrokeKind::Middle);
            } else {
                painter.rect_filled(egui::Rect::from_two_pos(p(-0.8, -0.2), p(0.8, 0.6)), 0.0, colour.gamma_multiply(0.3));
                brick(-0.8, 0.8, -0.2, 0.6);
            }
        }
        Icon::SelectBody => {
            // An L of three blocks, one outline round them all: parts locked into one body.
            let fill = colour.gamma_multiply(0.3);
            painter.rect_filled(egui::Rect::from_two_pos(p(-0.85, 0.1), p(0.85, 0.7)), 0.0, fill);
            painter.rect_filled(egui::Rect::from_two_pos(p(-0.85, -0.75), p(-0.2, 0.1)), 0.0, fill);
            painter.line(
                vec![p(-0.85, -0.75), p(-0.2, -0.75), p(-0.2, 0.1), p(0.85, 0.1), p(0.85, 0.7), p(-0.85, 0.7), p(-0.85, -0.75)],
                stroke,
            );
            let seam = egui::Stroke::new(1.0, colour.gamma_multiply(0.6));
            painter.line_segment([p(-0.85, 0.1), p(-0.2, 0.1)], seam);
            painter.line_segment([p(0.0, 0.1), p(0.0, 0.7)], seam);
        }
        Icon::Move => {
            painter.line_segment([p(-1.0, 0.0), p(1.0, 0.0)], stroke);
            painter.line_segment([p(0.0, -1.0), p(0.0, 1.0)], stroke);
            for d in [egui::vec2(1.0, 0.0), egui::vec2(-1.0, 0.0), egui::vec2(0.0, 1.0), egui::vec2(0.0, -1.0)] {
                arrow_head(c + d * r, d);
            }
        }
        Icon::Rotate => {
            // Three quarters of a ring, open at the top right, with a head where it ends.
            let (from, to) = (-0.25 * std::f32::consts::PI, 1.25 * std::f32::consts::PI);
            let arc: Vec<egui::Pos2> =
                (0..=24).map(|i| from + (to - from) * i as f32 / 24.0).map(|a| p(0.85 * a.cos(), -0.85 * a.sin())).collect();
            let end = *arc.last().unwrap();
            painter.line(arc, stroke);
            arrow_head(end, egui::vec2(-to.sin(), -to.cos()));
        }
        Icon::Swing => {
            // A rod hanging from a pin, its bob, and the arc it swings on.
            let (pin, bob) = (p(0.0, -0.8), p(0.55, 0.45));
            painter.circle_stroke(pin, 0.18 * r, stroke);
            painter.line_segment([pin, bob], stroke);
            painter.circle_filled(bob, 0.28 * r, colour);
            let arc: Vec<egui::Pos2> = (0..=16)
                .map(|i| (-0.45 + 0.9 * i as f32 / 16.0) * std::f32::consts::PI * 0.5 + std::f32::consts::FRAC_PI_2)
                .map(|a| pin + egui::vec2(a.cos(), a.sin()) * 1.55 * r)
                .collect();
            painter.line(arc, egui::Stroke::new(1.0, colour.gamma_multiply(0.6)));
        }
        Icon::Connect => {
            // A pin going into a hole, with an arrow from one to the other.
            painter.circle_stroke(p(0.45, -0.45), 0.42 * r, stroke);
            painter.circle_filled(p(-0.55, 0.55), 0.3 * r, colour);
            painter.line_segment([p(-0.3, 0.3), p(0.15, -0.15)], stroke);
            arrow_head(p(0.15, -0.15), egui::vec2(0.7, -0.7));
        }
        Icon::Grid => {
            for k in [-0.9, -0.3, 0.3, 0.9] {
                painter.line_segment([p(k, -0.9), p(k, 0.9)], stroke);
                painter.line_segment([p(-0.9, k), p(0.9, k)], stroke);
            }
        }
        Icon::Links => {
            // Two parts joined by a link.
            painter.circle_stroke(p(-0.55, 0.45), 0.4 * r, stroke);
            painter.circle_stroke(p(0.55, -0.45), 0.4 * r, stroke);
            painter.line_segment([p(-0.25, 0.2), p(0.25, -0.2)], stroke);
        }
        Icon::Overlap => {
            painter.rect_stroke(egui::Rect::from_two_pos(p(-0.9, -0.9), p(0.35, 0.35)), 1.0, stroke, egui::StrokeKind::Middle);
            painter.rect_filled(egui::Rect::from_two_pos(p(-0.35, -0.35), p(0.9, 0.9)), 1.0, colour.gamma_multiply(0.35));
            painter.rect_stroke(egui::Rect::from_two_pos(p(-0.35, -0.35), p(0.9, 0.9)), 1.0, stroke, egui::StrokeKind::Middle);
        }
    }
}

/// The grid button: the presets, and the typed steps (Custom). Returns the grid when changed.
fn grid_menu(ui: &mut egui::Ui, grid: &Grid) -> Option<Grid> {
    let mut g = grid.clone();
    // The grid icon and a caret, a menu-look popover that stays open while the steps are typed.
    let button = egui::Button::new("").min_size(egui::vec2(BUTTON.x + 12.0, BUTTON.y)).frame_when_inactive(false);
    let stay = egui::containers::menu::MenuConfig::new().close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside);
    let (resp, _) = egui::containers::menu::MenuButton::from_button(button).config(stay).ui(ui, |ui| {
        crate::kit::menu_setup(ui);
        crate::kit::menu_header(ui, "Grid");
        for p in GridPreset::ALL {
            let shown = if p == GridPreset::Custom { "Custom".to_string() } else { Grid { preset: p, ..grid.clone() }.label() };
            if crate::kit::MenuItem::new(shown).radio(g.preset == p).show(ui).clicked() {
                g.preset = p;
            }
        }
        crate::kit::menu_sep(ui);
        crate::kit::menu_header(ui, "Custom steps");
        ui.spacing_mut().item_spacing.y = 4.0;
        // In from the edge, level with the rows above.
        egui::Frame::new().inner_margin(egui::Margin { left: 8, right: 8, top: 0, bottom: 6 }).show(ui, |ui| {
            egui::Grid::new("custom grid").num_columns(2).show(ui, |ui| {
                ui.label("Across (X, Z)");
                if ui.add(egui::DragValue::new(&mut g.across).range(0.0..=400.0).speed(0.5).suffix(" LDU")).changed() {
                    g.preset = GridPreset::Custom;
                }
                ui.end_row();
                ui.label("Up (Y)");
                if ui.add(egui::DragValue::new(&mut g.up).range(0.0..=400.0).speed(0.5).suffix(" LDU")).changed() {
                    g.preset = GridPreset::Custom;
                }
                ui.end_row();
                ui.label("Turn");
                let ok = g.turn.trim().is_empty() || eval_degrees(&g.turn).is_some();
                let edit = egui::TextEdit::singleline(&mut g.turn).desired_width(90.0).hint_text("degrees");
                let edit = if ok { edit } else { edit.text_color(ui.visuals().error_fg_color) };
                if ui.add(edit).on_hover_text("Degrees, or an expression: asin(0.8), atan(1/2), 360/7").changed() {
                    g.preset = GridPreset::Custom;
                }
                ui.end_row();
            });
            crate::kit::text(ui, "0 or empty: free. Ctrl while moving: off the grid.", crate::theme::P.text_weak);
        });
    });
    // The icon in the button's left square, the caret after it.
    let icon_at = egui::Rect::from_min_size(resp.rect.min, BUTTON);
    let at = egui::Response { rect: icon_at, ..resp.clone() };
    paint_icon(ui, &at, Icon::Grid, false);
    let caret = if resp.hovered() { egui::Color32::WHITE } else { crate::theme::P.text_weak };
    ui.painter().text(
        egui::pos2(icon_at.right() + 3.0, resp.rect.center().y),
        egui::Align2::CENTER_CENTER,
        crate::kit::icon::CARET_DOWN,
        egui::FontId::proportional(10.0),
        caret,
    );
    resp.help("grid");
    (g != *grid).then_some(g)
}

/// The model point the handles stand on: the middle of the selection.
fn centre(m: &ModelView) -> Option<glam::DVec3> {
    let n = m.selection.len();
    (n > 0).then(|| m.selection.iter().map(|&i| m.model.instance_world(i).translation).sum::<glam::DVec3>() / n as f64)
}

/// The handles of `tool` on the selection as screen polylines (points in the view).
pub fn handles(m: &ModelView, camera: &OrbitCamera, view: egui::Rect, tool: Tool) -> Vec<(Handle, Vec<egui::Pos2>)> {
    // The Rotate tool's rings sit on the connector picked to turn about, if one is.
    let about = m.turn_about.as_ref().and_then(|a| a.now(m)).filter(|_| tool == Tool::Rotate);
    let Some(c) = about.map(|(at, _)| at).or_else(|| centre(m)).map(|c| c.as_vec3()) else { return Vec::new() };
    if matches!(tool, Tool::Select | Tool::Swing | Tool::Connect) || !m.build {
        return Vec::new();
    }
    let vp = camera.view_proj(view.width() / view.height().max(1.0));
    let screen = |p: glam::Vec3| {
        let clip = vp * p.extend(1.0);
        (clip.w > 0.0).then(|| {
            let ndc = clip.truncate() / clip.w;
            egui::pos2(view.min.x + (ndc.x * 0.5 + 0.5) * view.width(), view.min.y + (0.5 - ndc.y * 0.5) * view.height())
        })
    };
    let size = camera.distance * SIZE;
    let axes = [glam::Vec3::X, glam::Vec3::Y, glam::Vec3::Z];
    let mut out = Vec::new();
    for (k, a) in axes.into_iter().enumerate() {
        let line: Option<Vec<egui::Pos2>> = match tool {
            Tool::Move => [c, c + a * size].into_iter().map(screen).collect(),
            Tool::Rotate => {
                let (u, v) = (axes[(k + 1) % 3], axes[(k + 2) % 3]);
                (0..=RING)
                    .map(|i| {
                        let t = std::f32::consts::TAU * i as f32 / RING as f32;
                        screen(c + (u * t.cos() + v * t.sin()) * size)
                    })
                    .collect()
            }
            Tool::Select | Tool::Swing | Tool::Connect => None,
        };
        let mode = if tool == Tool::Move { TransformMode::Move } else { TransformMode::Turn };
        if let Some(line) = line {
            out.push((Handle { mode, axis: k }, line));
        }
    }
    // And a fourth about the connector's own axis.
    out.extend(about.and_then(|(at, axis)| twist_ring(camera, view, at, axis)));
    out
}

/// The Move tool's three arrows at model point `c` (a tube or hose point being edited).
pub fn arrows(camera: &OrbitCamera, view: egui::Rect, c: glam::DVec3) -> Vec<(Handle, Vec<egui::Pos2>)> {
    let size = f64::from(camera.distance * SIZE);
    [glam::DVec3::X, glam::DVec3::Y, glam::DVec3::Z]
        .into_iter()
        .enumerate()
        .filter_map(|(k, a)| {
            let line = vec![to_screen(camera, view, c)?, to_screen(camera, view, c + a * size)?];
            Some((Handle { mode: TransformMode::Move, axis: k }, line))
        })
        .collect()
}

/// The Rotate tool's three rings at model point `c` (a tube or hose point being edited).
pub fn rings(camera: &OrbitCamera, view: egui::Rect, c: glam::DVec3) -> Vec<(Handle, Vec<egui::Pos2>)> {
    let size = f64::from(camera.distance * SIZE);
    let axes = [glam::DVec3::X, glam::DVec3::Y, glam::DVec3::Z];
    (0..3)
        .filter_map(|k| {
            let (u, v) = (axes[(k + 1) % 3], axes[(k + 2) % 3]);
            let line = (0..=RING)
                .map(|i| {
                    let t = std::f64::consts::TAU * i as f64 / RING as f64;
                    to_screen(camera, view, c + (u * t.cos() + v * t.sin()) * size)
                })
                .collect::<Option<Vec<_>>>()?;
            Some((Handle { mode: TransformMode::Turn, axis: k }, line))
        })
        .collect()
}

/// A cable point's twist ring at model point `c`, about `way` (the way the cable runs there), a
/// little larger than the rings so it stands clear of them: axis 3.
pub fn twist_ring(camera: &OrbitCamera, view: egui::Rect, c: glam::DVec3, way: glam::DVec3) -> Option<(Handle, Vec<egui::Pos2>)> {
    let size = f64::from(camera.distance * SIZE) * 0.7;
    let u = way.any_orthonormal_vector();
    let v = way.normalize_or_zero().cross(u);
    let line = (0..=RING)
        .map(|i| {
            let t = std::f64::consts::TAU * i as f64 / RING as f64;
            to_screen(camera, view, c + (u * t.cos() + v * t.sin()) * size)
        })
        .collect::<Option<Vec<_>>>()?;
    Some((Handle { mode: TransformMode::Turn, axis: crate::view::TWIST_AXIS }, line))
}

/// Blender's guide line for a locked axis: the line through model point `c` along `dir`, as far
/// as it shows in the view (cut where it passes behind the camera, then to the view).
pub fn guide_line(camera: &OrbitCamera, view: egui::Rect, c: glam::DVec3, dir: glam::DVec3) -> Option<[egui::Pos2; 2]> {
    let vp = camera.view_proj(view.width() / view.height().max(1.0)).as_dmat4();
    let a = vp * c.extend(1.0);
    let d = vp * (c + dir.normalize_or_zero()).extend(1.0) - a;
    // Along the line (LDU), as far as in front of the camera.
    let (mut t0, mut t1) = (-1e7, 1e7);
    let near = 1e-4;
    if d.w.abs() < 1e-12 {
        if a.w < near {
            return None;
        }
    } else {
        let tc = (near - a.w) / d.w;
        if d.w > 0.0 { t0 = f64::max(t0, tc) } else { t1 = f64::min(t1, tc) }
    }
    if t0 >= t1 {
        return None;
    }
    let (x0, y0, w, h) = (f64::from(view.min.x), f64::from(view.min.y), f64::from(view.width()), f64::from(view.height()));
    let px = |t: f64| {
        let p = a + d * t;
        glam::DVec2::new(x0 + (p.x / p.w * 0.5 + 0.5) * w, y0 + (0.5 - p.y / p.w * 0.5) * h)
    };
    let (p0, p1) = (px(t0), px(t1));
    // Liang–Barsky: the part of p0–p1 inside the view (a little past its edges).
    let (lo, hi) = (glam::DVec2::new(x0 - 8.0, y0 - 8.0), glam::DVec2::new(x0 + w + 8.0, y0 + h + 8.0));
    let dp = p1 - p0;
    let (mut u0, mut u1) = (0.0f64, 1.0f64);
    for (q, r) in [(-dp.x, p0.x - lo.x), (dp.x, hi.x - p0.x), (-dp.y, p0.y - lo.y), (dp.y, hi.y - p0.y)] {
        if q.abs() < 1e-12 {
            if r < 0.0 {
                return None;
            }
        } else if q < 0.0 {
            u0 = u0.max(r / q);
        } else {
            u1 = u1.min(r / q);
        }
    }
    if u0 >= u1 {
        return None;
    }
    let at = |u: f64| {
        let p = p0 + dp * u;
        egui::pos2(p.x as f32, p.y as f32)
    };
    Some([at(u0), at(u1)])
}

/// Draws a G's guide lines (`view::Transform::guides`): each locked axis through the part, in its
/// colour, as Blender does.
pub fn draw_guides(ui: &egui::Ui, view: egui::Rect, camera: &OrbitCamera, t: &crate::view::Transform) {
    // Not over the keys bar along the view's bottom.
    let mut clip = view;
    clip.max.y -= crate::keys_bar::HEIGHT;
    let painter = ui.painter_at(clip);
    for (k, dir) in t.guides() {
        if let Some(line) = guide_line(camera, view, t.centre(), dir) {
            let colour = COLOURS.get(k).copied().unwrap_or(TWIST);
            painter.line_segment(line, egui::Stroke::new(1.5, colour));
            if let Some(steps) = t.guide_steps(dir) {
                // Where the part is now along this line.
                let now = t.moved.dot(dir);
                draw_steps(&painter, camera, view, t.centre(), dir, now, steps, colour);
            }
        }
    }
}

/// Ticks closer than this (pixels, near the part) are thinned out to every 2nd, 5th, 10th ...
const TICK_GAP: f32 = 7.0;
/// Half a tick's length, and a stud's (every 20 LDU), in pixels.
const TICK: f32 = 2.5;
const STUD_TICK: f32 = 4.5;
/// Ticks show this far (LDU) either side of where the part is, fading out towards it.
const TICK_REACH: f64 = 120.0;
/// How strong the ticks are at the part (alpha, 0–1).
const TICK_ALPHA: f32 = 0.8;

/// Small ticks across a guide line where the move lands, at `centre + dir * (offset + m * step)`,
/// around where the part is now (`now`, LDU along the line from `centre`), fading out within
/// [`TICK_REACH`].
#[allow(clippy::too_many_arguments)]
fn draw_steps(
    painter: &egui::Painter,
    camera: &OrbitCamera,
    view: egui::Rect,
    centre: glam::DVec3,
    dir: glam::DVec3,
    now: f64,
    (offset, step): (f64, f64),
    colour: egui::Color32,
) {
    let along = |m: i64| offset + m as f64 * step;
    let at = |m: i64| to_screen(camera, view, centre + dir * along(m));
    let m0 = ((now - offset) / step).round() as i64;
    let (Some(a), Some(b)) = (at(m0), at(m0 + 1)) else { return };
    let gap = a.distance(b);
    if gap < 0.5 {
        return;
    }
    // Every `every`th tick, so they stay apart: 1, 2, 5, 10, 20, ...
    let every =
        [1i64, 2, 5].iter().flat_map(|&k| (0..6).map(move |e| k * 10i64.pow(e))).filter(|&k| gap * k as f32 >= TICK_GAP).min().unwrap_or(1);
    let across = (b - a).normalized().rot90();
    // A tick where the anchor is on a whole stud (its coordinate along a model axis, else the
    // distance moved, a multiple of 20 LDU) is longer, while the ticks are finer than studs.
    let stud = |m: i64| {
        let r = (m as f64 * step).rem_euclid(20.0);
        step * (every as f64) < 20.0 - 1e-6 && r.min(20.0 - r) < 1e-6
    };
    let reach = (TICK_REACH / step).ceil() as i64 + every;
    let first = (m0 - reach).div_euclid(every) * every;
    let mut m = first;
    while m <= m0 + reach {
        // Smooth falloff with the distance from the part along the line.
        let d = ((along(m) - now).abs() / TICK_REACH).min(1.0) as f32;
        let fade = TICK_ALPHA * (1.0 - d * d * (3.0 - 2.0 * d));
        if fade > 0.02
            && let Some(p) = at(m)
            && view.contains(p)
        {
            let h = if stud(m) { STUD_TICK } else { TICK };
            painter.line_segment([p - across * h, p + across * h], egui::Stroke::new(1.0, colour.gamma_multiply(fade)));
        }
        m += every;
    }
}

/// Distance from `p` to the polyline.
fn distance(line: &[egui::Pos2], p: egui::Pos2) -> f32 {
    line.windows(2)
        .map(|w| {
            let (a, b) = (w[0], w[1]);
            let d = b - a;
            let t = if d.length_sq() > 0.0 { ((p - a).dot(d) / d.length_sq()).clamp(0.0, 1.0) } else { 0.0 };
            (a + d * t).distance(p)
        })
        .fold(f32::MAX, f32::min)
}

/// The handle under `p`, if any (the nearest).
/// Where a model point lands in the view (`None` behind the camera).
pub fn to_screen(camera: &OrbitCamera, view: egui::Rect, p: glam::DVec3) -> Option<egui::Pos2> {
    let clip = camera.view_proj(view.width() / view.height().max(1.0)) * p.as_vec3().extend(1.0);
    (clip.w > 0.0).then(|| {
        let ndc = clip.truncate() / clip.w;
        egui::pos2(view.min.x + (ndc.x * 0.5 + 0.5) * view.width(), view.min.y + (0.5 - ndc.y * 0.5) * view.height())
    })
}

pub fn hit(handles: &[(Handle, Vec<egui::Pos2>)], p: egui::Pos2) -> Option<Handle> {
    handles.iter().map(|(h, l)| (*h, distance(l, p))).filter(|(_, d)| *d < REACH).min_by(|a, b| a.1.total_cmp(&b.1)).map(|(h, _)| h)
}

/// Draws the handles (`hot`: the one under the pointer or being dragged, lit).
pub fn draw(ui: &egui::Ui, view: egui::Rect, handles: &[(Handle, Vec<egui::Pos2>)], hot: Option<Handle>) {
    let painter = ui.painter_at(view);
    for (h, line) in handles {
        let colour = if hot == Some(*h) { HOVER } else { COLOURS.get(h.axis).copied().unwrap_or(TWIST) };
        let width = if hot == Some(*h) { 3.5 } else { 2.5 };
        painter.add(egui::Shape::line(line.clone(), egui::Stroke::new(width, colour)));
        if h.mode == TransformMode::Move
            && let [a, b] = line[..]
        {
            // The arrowhead.
            let d = (b - a).normalized();
            let n = egui::vec2(-d.y, d.x);
            painter.add(egui::Shape::convex_polygon(vec![b + d * 10.0, b + n * 5.0, b - n * 5.0], colour, egui::Stroke::NONE));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_nearest_handle_within_reach_is_hit() {
        let x = Handle { mode: TransformMode::Move, axis: 0 };
        let y = Handle { mode: TransformMode::Move, axis: 1 };
        let hs = vec![(x, vec![egui::pos2(0.0, 0.0), egui::pos2(100.0, 0.0)]), (y, vec![egui::pos2(0.0, 0.0), egui::pos2(0.0, -100.0)])];
        assert_eq!(hit(&hs, egui::pos2(50.0, 4.0)), Some(x));
        assert_eq!(hit(&hs, egui::pos2(3.0, -60.0)), Some(y));
        assert_eq!(hit(&hs, egui::pos2(50.0, 30.0)), None);
    }
}
