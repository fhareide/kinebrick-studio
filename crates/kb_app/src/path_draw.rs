//! Drawing the path a vehicle on the floor keeps to (Mechanics › Floor › **Path on the floor**,
//! View › **Draw floor path**): a click on the floor adds a point, a point dragged moves, a
//! right-click takes one away. Each change is one undo step that writes the model's
//! `!KINEBRICK PATH points=x,z;… [closed]` line; the vehicle keeps to the smooth curve through the
//! points (`kb_connect::drawn_path`) when it plays.
//!
//! The points are on the floor plane: the floor the model stands on when FLOOR is on, else the
//! ground under the model. A path needs two points: the first one clicked waits here
//! ([`PathDraw::first`]) until the second is.

use crate::UiActions;
use crate::theme;
use crate::view::ModelView;
use glam::{DVec2, DVec3};
use kb_sim::drag::Projector;

/// A point's grip reaches this far (points).
const PICK: f32 = 9.0;
/// A click this near the line (points) puts the new point in there, not at the end.
const LINE_PICK: f32 = 8.0;

/// The path tool, while it is on.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PathDraw {
    /// The first point of a new path, until a second makes it one.
    pub first: Option<[f64; 2]>,
}

/// What the UI asks of the path.
#[derive(Debug, Clone, PartialEq)]
pub enum Act {
    /// The tool on or off.
    Draw(bool),
    /// A point at `.1` (model LDU across the floor), put in at index `.0` (`None`: at the end).
    Add(Option<usize>, [f64; 2]),
    /// Point `.0` moved to `.1`.
    Move(usize, [f64; 2]),
    Remove(usize),
    Closed(bool),
    Clear,
}

/// A drag of one point (egui memory): its index and where it is now.
type Drag = (usize, [f64; 2]);

fn drag_id() -> egui::Id {
    egui::Id::unique("floor path point drag")
}

/// The floor's height the points are on (model space, +Y down).
pub fn floor_y(m: &ModelView) -> f64 {
    m.model.conn.as_ref().and_then(|c| c.graph.floor.as_ref()).map_or(m.ground_y, |f| f.y)
}

/// The saved path's points, and whether it is closed.
pub fn saved(m: &ModelView) -> (Vec<[f64; 2]>, bool) {
    m.model.conn.as_ref().map_or((Vec::new(), false), |c| (c.overrides.path.clone(), c.overrides.path_closed))
}

/// The points as they are drawn: the saved path, or the waiting first point.
fn shown(m: &ModelView) -> (Vec<[f64; 2]>, bool) {
    let (pts, closed) = saved(m);
    match m.path_draw.as_ref().and_then(|d| d.first) {
        Some(p) if pts.is_empty() => (vec![p], closed),
        _ => (pts, closed),
    }
}

/// Where the ray through `px` meets the floor at height `y`, across the floor (x, z), rounded
/// to whole LDU: `None` near or above the horizon.
pub fn floor_at(proj: &Projector, px: DVec2, y: f64) -> Option<[f64; 2]> {
    let (o, d) = proj.ray(px);
    if d.y.abs() < 0.02 {
        return None;
    }
    let t = (y - o.y) / d.y;
    let hit = o + d * t;
    (t > 0.0 && hit.distance(o) < 40_000.0).then(|| [hit.x.round(), hit.z.round()])
}

/// `points` with `p` put in at `at` (the end for `None`).
pub fn added(points: &[[f64; 2]], at: Option<usize>, p: [f64; 2]) -> Vec<[f64; 2]> {
    let mut out = points.to_vec();
    out.insert(at.unwrap_or(out.len()).min(out.len()), p);
    out
}

/// The span (between point `k` and `k + 1`) a sample of the drawn curve is on: a new point
/// clicked there goes in at `k + 1`.
pub fn span_of_sample(sample: usize, points: usize, closed: bool) -> usize {
    let spans = if closed { points } else { points.saturating_sub(1) };
    (sample / kb_connect::DRAWN_STEPS).min(spans.saturating_sub(1))
}

/// The path after `act`: its points and whether closed, and the waiting first point. `None`
/// for an act that does not change the path.
#[allow(clippy::type_complexity)]
pub fn after(points: &[[f64; 2]], closed: bool, first: Option<[f64; 2]>, act: &Act) -> Option<(Vec<[f64; 2]>, bool, Option<[f64; 2]>)> {
    let path = |pts: Vec<[f64; 2]>, closed: bool| {
        // One point on its own is not a path: it waits for the next.
        if pts.len() < 2 { (Vec::new(), closed, pts.first().copied()) } else { (pts, closed, None) }
    };
    Some(match *act {
        Act::Draw(_) => return None,
        Act::Add(_, p) if points.is_empty() => match first {
            Some(f) if f != p => path(vec![f, p], closed),
            Some(_) => return None,
            None => path(vec![p], closed),
        },
        Act::Add(at, p) => path(added(points, at, p), closed),
        Act::Move(i, p) if i < points.len() => {
            let mut pts = points.to_vec();
            pts[i] = p;
            path(pts, closed)
        }
        Act::Move(0, p) if first.is_some() => (Vec::new(), closed, Some(p)),
        Act::Remove(i) if i < points.len() => {
            let mut pts = points.to_vec();
            pts.remove(i);
            path(pts, closed)
        }
        Act::Remove(0) if first.is_some() => (Vec::new(), closed, None),
        Act::Closed(c) if c != closed => (points.to_vec(), c, first),
        Act::Clear if !points.is_empty() || first.is_some() => (Vec::new(), false, None),
        _ => return None,
    })
}

/// Applies a path act to the model view: the tool on or off here, a changed path as the
/// overrides to set (one undo step, `Floor path`).
pub fn apply(m: &mut ModelView, act: &Act) -> Option<kb_connect::Overrides> {
    if let Act::Draw(on) = *act {
        m.path_draw = on.then(PathDraw::default);
        return None;
    }
    let (pts, closed) = saved(m);
    let first = m.path_draw.as_ref().and_then(|d| d.first);
    let (pts, closed, first) = after(&pts, closed, first, act)?;
    if let Some(d) = m.path_draw.as_mut() {
        d.first = first;
    }
    // No path, no flag: the line goes away with it.
    let closed = closed && !pts.is_empty();
    let mut ov = m.model.connections();
    if ov.path == pts && ov.path_closed == closed {
        return None;
    }
    (ov.path, ov.path_closed) = (pts, closed);
    Some(ov)
}

/// The banner while the tool is on.
pub fn banner(m: &ModelView) -> Option<String> {
    m.path_draw.as_ref()?;
    let (pts, _) = shown(m);
    Some(match pts.len() {
        0 => "Floor path: click the floor where the path starts. Enter or Esc: done.".into(),
        1 => "Floor path: click the floor for the next point. Enter or Esc: done.".into(),
        _ => "Floor path: click the floor to add a point (on the line: in between), drag one to move it, right-click or Delete takes it away. Enter or Esc: done.".into(),
    })
}

fn to2(p: DVec2) -> egui::Pos2 {
    egui::pos2(p.x as f32, p.y as f32)
}

/// The path in the view (drawn whenever the model has one), and while the tool is on its points
/// and the presses on the floor. Returns whether the tool takes the view's presses (no part
/// is grabbed or picked meanwhile).
pub fn viewport(
    ui: &egui::Ui,
    rect: egui::Rect,
    resp: &egui::Response,
    camera: &crate::OrbitCamera,
    m: &ModelView,
    act: &mut UiActions,
) -> bool {
    let editing = m.path_draw.is_some();
    let (pts, closed) = shown(m);
    if pts.is_empty() && !editing {
        return false;
    }
    let proj = Projector::new(camera.view_proj(rect.width() / rect.height().max(1.0)), rect.min.x, rect.min.y, rect.width(), rect.height());
    let y = floor_y(m);
    let at3 = |p: [f64; 2]| DVec3::new(p[0], y, p[1]);
    let pointer = ui.input(|i| i.pointer.latest_pos()).filter(|p| rect.contains(*p));
    let mut drag: Option<Drag> = ui.data(|d| d.get_temp(drag_id())).filter(|d: &Drag| editing && d.0 < pts.len());
    let near_point = |p: egui::Pos2| {
        pts.iter()
            .enumerate()
            .filter_map(|(i, q)| Some((i, to2(proj.screen(at3(*q))?).distance(p))))
            .filter(|&(_, d)| d <= PICK)
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(i, _)| i)
    };
    if editing
        && drag.is_none()
        && resp.drag_started_by(egui::PointerButton::Primary)
        && let Some(i) = ui.input(|i| i.pointer.press_origin()).and_then(near_point)
    {
        drag = Some((i, pts[i]));
    }
    let mut drawn = pts.clone();
    if let Some((i, mut at)) = drag {
        if let Some(p) = pointer.and_then(|p| floor_at(&proj, DVec2::new(p.x.into(), p.y.into()), y)) {
            at = p;
        }
        drawn[i] = at;
        if ui.input(|i| i.pointer.primary_released()) {
            if at != pts[i] {
                act.path = Some(Act::Move(i, at));
            }
            ui.data_mut(|d| d.remove::<Drag>(drag_id()));
        } else {
            ui.data_mut(|d| d.insert_temp(drag_id(), (i, at)));
        }
    }

    // The curve the vehicle keeps to, faint unless the tool is on.
    let line = kb_connect::drawn_path(&drawn.iter().map(|&p| at3(p)).collect::<Vec<_>>(), closed);
    let screen: Vec<Option<egui::Pos2>> =
        line.as_ref().map(|l| l.points.iter().map(|&p| proj.screen(p).map(to2)).collect()).unwrap_or_default();
    let colour = if editing { theme::P.accent } else { theme::P.accent.gamma_multiply(0.45) };
    let stroke = egui::Stroke::new(if editing { 2.0 } else { 1.5 }, colour);
    let mut segs: Vec<[egui::Pos2; 2]> = screen.windows(2).filter_map(|w| Some([w[0]?, w[1]?])).collect();
    if line.as_ref().is_some_and(|l| l.closed)
        && let (Some(Some(a)), Some(Some(b))) = (screen.last(), screen.first())
    {
        segs.push([*a, *b]);
    }
    for s in &segs {
        ui.painter().line_segment(*s, stroke);
    }
    if !editing {
        return false;
    }

    // The points: squares, the one under the pointer (or dragged) lit, the first ringed.
    let hot = drag.map(|d| d.0).or_else(|| pointer.and_then(near_point));
    for (i, p) in drawn.iter().enumerate() {
        let Some(q) = proj.screen(at3(*p)).map(to2) else { continue };
        let lit = hot == Some(i);
        let r = if lit { 6.0 } else { 4.5 };
        let fill = if lit { ui.visuals().selection.stroke.color } else { ui.visuals().strong_text_color() };
        ui.painter().rect(
            egui::Rect::from_center_size(q, egui::vec2(2.0 * r, 2.0 * r)),
            1.0,
            fill,
            egui::Stroke::NONE,
            egui::StrokeKind::Middle,
        );
        if i == 0 {
            ui.painter().circle_stroke(q, r + 3.0, egui::Stroke::new(1.5, fill));
        }
    }

    if drag.is_none() {
        // A click on the floor: a point there, in the span it is on if it is on the line.
        if resp.clicked()
            && let Some(p) = resp.interact_pointer_pos()
            && near_point(p).is_none()
            && let Some(at) = floor_at(&proj, DVec2::new(p.x.into(), p.y.into()), y)
        {
            let on_line = screen
                .windows(2)
                .enumerate()
                .filter_map(|(k, w)| Some((k, dist_to_segment(p, w[0]?, w[1]?))))
                .filter(|&(_, d)| d <= LINE_PICK)
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .map(|(k, _)| span_of_sample(k, pts.len(), closed) + 1);
            act.path = Some(Act::Add(on_line, at));
        }
        // Right-click or Delete on a point takes it away.
        let off = resp
            .secondary_clicked()
            .then(|| resp.interact_pointer_pos().and_then(near_point))
            .flatten()
            .or_else(|| ui.input(|i| i.key_pressed(egui::Key::Delete) || i.key_pressed(egui::Key::Backspace)).then_some(hot).flatten());
        if let Some(i) = off {
            act.path = Some(Act::Remove(i));
        }
        if !ui.ctx().egui_wants_keyboard_input() && ui.input(|i| i.key_pressed(egui::Key::Escape) || i.key_pressed(egui::Key::Enter)) {
            act.path = Some(Act::Draw(false));
        }
    }
    true
}

fn dist_to_segment(p: egui::Pos2, a: egui::Pos2, b: egui::Pos2) -> f32 {
    let ab = b - a;
    let t = ((p - a).dot(ab) / ab.length_sq().max(1e-6)).clamp(0.0, 1.0);
    p.distance(a + ab * t)
}

/// The Floor fold's path part (Mechanics, nothing selected): draw, closed, clear.
pub fn fold_body(ui: &mut egui::Ui, m: &ModelView, act: &mut UiActions) {
    let (pts, closed) = saved(m);
    let drawing = m.path_draw.is_some();
    crate::kit::hint(
        ui,
        None,
        "A vehicle on the floor keeps to a path drawn under it: click the floor to add points, drag them to move, right-click to take one away. Its wheels lose their side grip on it: the path steers. Saved in the model (PATH).",
    );
    ui.horizontal(|ui| {
        if ui
            .selectable_label(drawing, if drawing { "Drawing…" } else { "Draw" })
            .on_hover_text("Click points on the floor in the view")
            .clicked()
        {
            act.path = Some(Act::Draw(!drawing));
        }
        let mut c = closed;
        if ui
            .add_enabled(pts.len() >= 3, egui::Checkbox::new(&mut c, "Closed"))
            .on_hover_text("Back from the last point to the first")
            .changed()
        {
            act.path = Some(Act::Closed(c));
        }
        if ui.add_enabled(!pts.is_empty(), egui::Button::new("Clear")).clicked() {
            act.path = Some(Act::Clear);
        }
    });
}

/// The Floor fold's summary of the path.
pub fn summary(m: &ModelView) -> String {
    let (pts, closed) = saved(m);
    match pts.len() {
        0 => "No path drawn".into(),
        n => format!("{n} points{}", if closed { ", closed" } else { "" }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_first_point_waits_for_the_second() {
        let one = after(&[], false, None, &Act::Add(None, [10.0, 0.0])).unwrap();
        assert_eq!(one, (Vec::new(), false, Some([10.0, 0.0])));
        let two = after(&[], false, one.2, &Act::Add(None, [50.0, 0.0])).unwrap();
        assert_eq!(two, (vec![[10.0, 0.0], [50.0, 0.0]], false, None));
        // The same spot twice is not a path.
        assert_eq!(after(&[], false, one.2, &Act::Add(None, [10.0, 0.0])), None);
    }

    #[test]
    fn points_go_in_moved_and_away() {
        let pts = [[0.0, 0.0], [100.0, 0.0], [100.0, 100.0]];
        let (p, ..) = after(&pts, false, None, &Act::Add(Some(1), [50.0, -10.0])).unwrap();
        assert_eq!(p[1], [50.0, -10.0]);
        let (p, ..) = after(&pts, false, None, &Act::Move(2, [0.0, 100.0])).unwrap();
        assert_eq!(p[2], [0.0, 100.0]);
        let (p, c, f) = after(&pts[..2], true, None, &Act::Remove(0)).unwrap();
        assert_eq!((p, c, f), (Vec::new(), true, Some([100.0, 0.0])), "the one left waits for another");
        assert!(after(&pts, false, None, &Act::Closed(true)).unwrap().1);
        assert_eq!(after(&pts, false, None, &Act::Closed(false)), None);
        assert_eq!(after(&pts, true, None, &Act::Clear).unwrap(), (Vec::new(), false, None));
    }

    #[test]
    fn a_sample_of_the_curve_names_its_span() {
        let n = kb_connect::DRAWN_STEPS;
        assert_eq!(span_of_sample(0, 3, false), 0);
        assert_eq!(span_of_sample(n + 1, 3, false), 1);
        // The last sample of an open path is the last span's.
        assert_eq!(span_of_sample(2 * n, 3, false), 1);
        assert_eq!(span_of_sample(2 * n + 3, 3, true), 2);
    }

    #[test]
    fn a_click_lands_on_the_floor_under_it() {
        let mut cam = crate::OrbitCamera::default();
        cam.frame(glam::Vec3::ZERO, 200.0);
        let proj = Projector::new(cam.view_proj(1.0), 0.0, 0.0, 800.0, 800.0);
        let target = DVec3::new(120.0, 24.0, -60.0);
        let px = proj.screen(target).unwrap();
        let hit = floor_at(&proj, px, 24.0).unwrap();
        assert!((hit[0] - 120.0).abs() <= 1.0 && (hit[1] + 60.0).abs() <= 1.0, "{hit:?}");
    }
}
