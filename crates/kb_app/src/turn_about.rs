//! Turning about a connection. R on a selection with no joint to turn on asks for one of its
//! pins, holes, axles or studs (a brick angled on a stud turns about it): click it, and the selection turns about that connector's axis with the
//! pointer (a click keeps it). With the Rotate tool (T), the selection's connectors near the
//! pointer show as dots: click one and the rings move there, with a fourth ring about its axis.

use crate::gizmo;
use crate::view::ModelView;
use glam::{DAffine3, DVec3};
use kb_editor::snap::PortKind;
use kb_partdata::SecKind;
use kb_render::OrbitCamera;

/// How near the pointer (points) a dot shows with the Rotate tool, and is picked.
const SHOW: f32 = 90.0;
const PICK: f32 = 10.0;
/// Connectors closer than this (LDU) on parallel axes show as one dot.
const SAME: f64 = 2.0;

/// A connector of the selection: the instance it is on, its middle (a stud's base) and axis
/// (model space, now), and what it is (for its marker).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point {
    pub inst: usize,
    pub at: DVec3,
    pub axis: DVec3,
    pub kind: Kind,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Pin,
    Hole,
    Axle,
    Stud,
    /// Under a brick, where a stud goes.
    AntiStud,
}

/// The connector picked to turn about, kept on its instance (so it moves with the part) for the
/// selection it was picked for.
#[derive(Debug, Clone)]
pub struct About {
    selection: Vec<usize>,
    inst: usize,
    at: DVec3,
    axis: DVec3,
}

impl About {
    pub fn new(m: &ModelView, p: Point) -> Self {
        let to_local = m.model.instance_world(p.inst).inverse();
        About {
            selection: m.selection.iter().copied().collect(),
            inst: p.inst,
            at: to_local.transform_point3(p.at),
            axis: to_local.transform_vector3(p.axis),
        }
    }

    /// Where it is now (point, axis), while the selection is the one it was picked for.
    pub fn now(&self, m: &ModelView) -> Option<(DVec3, DVec3)> {
        if !self.selection.iter().copied().eq(m.selection.iter().copied()) {
            return None;
        }
        let w: DAffine3 = m.model.instance_world(self.inst);
        Some((w.transform_point3(self.at), w.transform_vector3(self.axis).normalize_or_zero()))
    }
}

/// What the view asks: turn about this point now (R's pick, with the pointer there), set the
/// Rotate tool's point (or clear it), or stop picking.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Act {
    Turn(Point, (f32, f32)),
    About(Option<Point>),
    Cancel,
}

/// The selection's pins, holes, axles, studs and anti-studs, one dot for connectors that share
/// a place and axis.
pub fn points(m: &ModelView) -> Vec<Point> {
    let Some(c) = &m.model.conn else { return Vec::new() };
    let mut out: Vec<Point> = Vec::new();
    for (p, part) in c.parts.iter().enumerate() {
        let inst = c.inst_of[p] as usize;
        if !m.selection.contains(&inst) {
            continue;
        }
        // Where the mechanism has the part now.
        let body = m.model.body_of_part(p as u32).and_then(|b| m.model.mech.as_deref().map(|x| x.poses[b as usize]));
        let pose = body.unwrap_or(DAffine3::IDENTITY) * part.xform;
        for port in kb_editor::snap::ports(&part.data, part.bounds) {
            let (kind, length) = match &port.kind {
                PortKind::Male { sections } | PortKind::Female { sections, .. } => {
                    let axle = sections.iter().any(|s| s.kind == SecKind::Axle);
                    let kind = match (axle, matches!(port.kind, PortKind::Female { .. })) {
                        (true, _) => Kind::Axle,
                        (false, true) => Kind::Hole,
                        (false, false) => Kind::Pin,
                    };
                    (kind, sections.iter().map(|s| s.length).sum::<f64>())
                }
                PortKind::Stud => (Kind::Stud, 0.0),
                PortKind::AntiStud => (Kind::AntiStud, 0.0),
            };
            let axis = pose.transform_vector3(port.axis).normalize_or_zero();
            let at = pose.transform_point3(port.origin + port.axis * (length * 0.5));
            if out.iter().any(|q| q.at.distance(at) < SAME && q.axis.cross(axis).length() < 1e-3) {
                continue;
            }
            out.push(Point { inst, at, axis, kind });
        }
    }
    out
}

/// Draws the dots and turns clicks on them into an [`Act`]. True when the pointer's press or
/// click belongs to it (nothing else should grab or select with it).
pub fn draw(
    ui: &egui::Ui,
    rect: egui::Rect,
    resp: &egui::Response,
    camera: &OrbitCamera,
    m: &ModelView,
    tool: gizmo::Tool,
    act: &mut Option<Act>,
) -> bool {
    let picking = m.turn_pick.is_some();
    let rotating = tool == gizmo::Tool::Rotate
        && m.build
        && !m.selection.is_empty()
        && m.transform.is_none()
        && m.placing.is_none()
        && m.pivot.is_none()
        && m.links.is_none();
    if !picking && !rotating {
        return false;
    }
    let pointer = ui.input(|i| i.pointer.latest_pos()).filter(|p| rect.contains(*p));
    let painter = ui.painter_at(rect);
    let accent = ui.visuals().selection.stroke.color;
    let strong = ui.visuals().strong_text_color();
    let current = m.turn_about.as_ref().and_then(|a| a.now(m));
    let all = m.turn_pick.clone().unwrap_or_else(|| points(m));
    // R's pick shows them all; the Rotate tool those near the pointer.
    let shown: Vec<(Point, egui::Pos2)> = all
        .into_iter()
        .filter_map(|p| Some((p, gizmo::to_screen(camera, rect, p.at)?)))
        .filter(|(_, q)| picking || pointer.is_some_and(|p| q.distance(p) <= SHOW))
        .collect();
    let near = |at: egui::Pos2| {
        shown.iter().filter(|(_, q)| q.distance(at) <= PICK).min_by(|a, b| a.1.distance(at).total_cmp(&b.1.distance(at))).copied()
    };
    let hot = pointer.and_then(near);
    for (p, q) in &shown {
        let is_hot = hot.is_some_and(|(h, _)| h == *p);
        let colour = if is_hot { accent } else { strong.gamma_multiply(if picking { 0.8 } else { 0.55 }) };
        marker(&painter, *q, if is_hot { 7.0 } else { 4.5 }, p, colour);
    }
    // The axis it would turn about, through the dot under the pointer.
    if let Some((p, _)) = hot {
        axis_line(&painter, camera, rect, p.at, p.axis, accent);
    }
    // The Rotate tool's point now: ringed.
    if let Some((at, _)) = current.filter(|_| !picking)
        && let Some(q) = gizmo::to_screen(camera, rect, at)
    {
        painter.circle_stroke(q, 10.0, egui::Stroke::new(1.5, accent));
    }
    if picking {
        crate::text_banner(ui, rect, "Click the pin, hole, axle or stud to turn about (Esc: cancel)".to_string());
        if ui.input(|i| i.key_pressed(egui::Key::Escape) || i.pointer.secondary_clicked()) {
            *act = Some(Act::Cancel);
        }
        if resp.clicked() {
            let at = resp.interact_pointer_pos();
            *act = Some(match at.and_then(near) {
                Some((p, q)) => {
                    let ppp = ui.ctx().pixels_per_point();
                    Act::Turn(p, (q.x * ppp, q.y * ppp))
                }
                None => Act::Cancel,
            });
        }
        return true;
    }
    // The Rotate tool: a click on a dot puts the rings there (on the one there already, back).
    if resp.clicked()
        && let Some((p, _)) = resp.interact_pointer_pos().and_then(near)
    {
        let same = current.is_some_and(|(at, _)| at.distance(p.at) < SAME);
        *act = Some(Act::About((!same).then_some(p)));
    }
    let pressed = ui.input(|i| i.pointer.press_origin()).filter(|_| ui.input(|i| i.pointer.primary_down()));
    hot.is_some() || pressed.and_then(near).is_some()
}

/// A short line along `axis` through `at`, faint towards its ends.
fn axis_line(painter: &egui::Painter, camera: &OrbitCamera, rect: egui::Rect, at: DVec3, axis: DVec3, colour: egui::Color32) {
    let reach = f64::from(camera.distance) * 0.08;
    let (Some(a), Some(b), Some(c)) = (
        gizmo::to_screen(camera, rect, at - axis * reach),
        gizmo::to_screen(camera, rect, at),
        gizmo::to_screen(camera, rect, at + axis * reach),
    ) else {
        return;
    };
    let faint = colour.gamma_multiply(0.15);
    let mesh = |p: egui::Pos2, q: egui::Pos2, from: egui::Color32, to: egui::Color32| {
        let n = (q - p).normalized().rot90() * 0.9;
        let mut m = egui::Mesh::default();
        m.colored_vertex(p + n, from);
        m.colored_vertex(p - n, from);
        m.colored_vertex(q + n, to);
        m.colored_vertex(q - n, to);
        m.add_triangle(0, 1, 2);
        m.add_triangle(1, 3, 2);
        m
    };
    painter.add(mesh(a, b, faint, colour));
    painter.add(mesh(b, c, colour, faint));
}

/// A connector's marker, as the Connect tool draws them: a cross for an axle, a ring for a hole,
/// a dot for a pin; a square for a stud, and an open one for an anti-stud.
fn marker(painter: &egui::Painter, q: egui::Pos2, r: f32, p: &Point, colour: egui::Color32) {
    painter.circle_filled(q, r + 1.5, egui::Color32::from_black_alpha(140));
    let s = egui::Stroke::new(2.0, colour);
    let square = egui::Rect::from_center_size(q, egui::vec2(1.6 * r, 1.6 * r));
    match p.kind {
        Kind::Axle => {
            painter.line_segment([q + egui::vec2(-r, 0.0), q + egui::vec2(r, 0.0)], s);
            painter.line_segment([q + egui::vec2(0.0, -r), q + egui::vec2(0.0, r)], s);
        }
        Kind::Hole => {
            painter.circle_stroke(q, r, s);
        }
        Kind::Pin => {
            painter.circle_filled(q, r, colour);
        }
        Kind::Stud => {
            painter.rect_filled(square, 1.0, colour);
        }
        Kind::AntiStud => {
            painter.rect_stroke(square, 1.0, s, egui::StrokeKind::Middle);
        }
    }
}
