//! The Connect tool (S): the first click selects the part to move (or its submodel, which moves
//! whole, when clicks take submodels), and its points show as faint rings: one on each pin and
//! hole, one per grid step along an axle, a bar or a deep hole, one on each stud and anti-stud.
//! The one under the pointer lights up as a see-through cylinder a grid step long (a stud's its
//! own height). Studs and anti-studs are amber, pins and holes blue, and an axle or an axle hole
//! has a cross for its ends; what goes in (studs, pins, axles) is drawn solid, what takes it
//! (anti-studs, holes) dashed. A part with studs offers only its studs and anti-studs (a Technic
//! brick's holes are left out), so bricks go onto bricks.
//!
//! The second click picks a point (or Tab and Shift+Tab step through them; a part dropped in from
//! the palette has the point it was held by picked already), and the third where it goes: a point that fits on the part
//! under the pointer (only that part offers its points, so those behind it stay out of the way).
//! The part moves to join them ([`kb_sim::connect`]): point onto point, square to the other part,
//! kept at once as one undo step (Ctrl+Z puts it back). Out of reach, it stays where it was and
//! the status line says how far apart they stay.

use crate::gizmo;
use crate::view::ModelView;
use glam::DVec3;
use kb_partdata::Gender;
use kb_render::OrbitCamera;
use kb_sim::connect::{Choice, Conn, Kind, connectors, fits, solve};

/// How near the pointer (points) another part's points show; how near it one of what moves
/// lights up (and a click picks it); and how near a click picks where it goes.
const SHOW: f32 = 110.0;
const HOVER: f32 = 20.0;
const CATCH: f32 = 40.0;

/// A point's cylinder (LDU): around a pin or an axle, around a hole, a stud's; and a stud's
/// height.
const PIN_R: f64 = 7.0;
const HOLE_R: f64 = 8.5;
const STUD_R: f64 = 6.5;
const STUD_H: f64 = 4.0;

/// Studs and anti-studs, and pins, axles and holes; and the point picked.
const STUDS: egui::Color32 = egui::Color32::from_rgb(0xff, 0xb3, 0x2e);
const TECHNIC: egui::Color32 = egui::Color32::from_rgb(0x3d, 0xb8, 0xff);
const PICKED: egui::Color32 = egui::Color32::from_rgb(0xc6, 0xf0, 0x4a);

/// The tool's state on the model.
#[derive(Debug, Default)]
pub struct Connecting {
    /// The model's points, the connectivity they were read from ([`kb_sim::model::Model::conn_count`],
    /// none: `None`), and the grid step along long connectors.
    conns: Vec<Conn>,
    stamp: Option<u64>,
    step: f64,
    /// The instances selected, and their graph parts: what moves.
    selected: Vec<usize>,
    pub movers: Vec<u32>,
    /// The point picked on what moves (index into `conns`), and the one it goes to once picked.
    pub first: Option<usize>,
    pub second: Option<usize>,
    /// The way to connect them, previewed; and the quarter turns asked for past square.
    pub choices: Vec<Choice>,
    /// The two ends are allowed to follow their joints together.
    pub both: bool,
    pub roll: i32,
    /// The graph part under the pointer, kept while the pointer is over nothing (looking through
    /// a hole): its points are the ones offered.
    pub under: Option<u32>,
}

/// What the view asks of the tool.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Act {
    /// Picks the point on what moves (or, with none, forgets it).
    First(Option<usize>),
    /// Connects the first to this one.
    Second(usize),
    Meet(usize),
    /// Turns the part shown a quarter about the connection this many times more.
    Roll(i32),
    Keep,
    Cancel,
}

impl Connecting {
    /// Up to date with the model's connectivity, the grid step and the selection (what moves).
    pub fn refresh(&mut self, m: &ModelView, step: f64) {
        // The connectivity's place in the model stays the same when it is built again (a part
        // dropped in): its count says it is new.
        let stamp = m.model.conn.as_ref().map(|_| m.model.conn_count);
        let read = self.read_points(stamp, step, || one_family(connectors(&m.model, step)));
        if read && std::env::var_os("KB_CONNECT_DEBUG").is_some() {
            for k in &self.conns {
                println!(
                    "connect point {}:{}:{} {:?} {:?}{} at {:.1}",
                    k.part,
                    k.index,
                    k.point,
                    k.kind,
                    k.gender,
                    if k.axle { " axle" } else { "" },
                    k.middle(&m.model)
                );
            }
        }
        let selected = m.instances_of_lines(&m.selected_lines_by_level());
        if selected != self.selected {
            let part_of = m.model.conn.as_ref().map(|c| &c.part_of);
            self.movers = selected.iter().filter_map(|&i| part_of.and_then(|p| p.get(i).copied().flatten())).collect();
            self.selected = selected;
            self.first = None;
            self.second = None;
            self.choices.clear();
        }
    }

    /// Reads the points again (and forgets what was picked) when the connectivity (`stamp`) or
    /// the grid step changed. True when it did.
    fn read_points(&mut self, stamp: Option<u64>, step: f64, points: impl FnOnce() -> Vec<Conn>) -> bool {
        if stamp == self.stamp && step == self.step {
            return false;
        }
        *self = Connecting { conns: points(), stamp, step, ..Default::default() };
        true
    }

    /// What is under the pointer now (`None`: nothing, and the last part stays).
    pub fn set_under(&mut self, part: Option<u32>) {
        if part.is_some() {
            self.under = part;
        }
    }

    /// Whether point `k` is offered: before a point is picked, those of what moves (of a
    /// submodel, the part of it under the pointer, once there is one); after, those that fit it on
    /// the part under the pointer.
    fn offered(&self, k: &Conn, first: Option<&Conn>, fits: impl Fn(&Conn, &Conn) -> bool) -> bool {
        let mine = self.movers.contains(&k.part);
        match first {
            None => mine && (self.movers.len() < 2 || !self.under.is_some_and(|u| self.movers.contains(&u)) || self.under == Some(k.part)),
            Some(f) => {
                let pair = self.movers.len() == 2 && f.kind == Kind::Cyl && f.part != k.part;
                (!mine || pair) && self.under == Some(k.part) && fits(f, k)
            }
        }
    }

    /// The way being previewed.
    pub fn shown(&self) -> Option<&Choice> {
        self.choices.first()
    }

    pub fn conn(&self, i: usize) -> Option<&Conn> {
        self.conns.get(i)
    }

    /// The point of what moves a dropped part was held by: on connector `port` (as
    /// [`kb_editor::snap::ports`] lists them), the one nearest `at`; that connector left out (a
    /// studded part's holes), the nearest of its others.
    pub fn held_point(&self, m: &kb_sim::model::Model, port: usize, at: DVec3) -> Option<usize> {
        let mine = || self.conns.iter().enumerate().filter(|(_, k)| self.movers.contains(&k.part));
        let nearest = |it: &mut dyn Iterator<Item = (usize, &Conn)>| {
            it.map(|(i, k)| (i, k.middle(m).distance(at))).min_by(|a, b| a.1.total_cmp(&b.1)).map(|(i, _)| i)
        };
        nearest(&mut mine().filter(|(_, k)| k.index == port)).or_else(|| nearest(&mut mine()))
    }

    /// The point of what moves `by` on from the one picked (Tab, Shift+Tab), in the order the
    /// part lists them; with none picked, the first (or the last).
    pub fn cycled(&self, by: i32) -> Option<usize> {
        let mine: Vec<usize> = (0..self.conns.len()).filter(|&i| self.movers.contains(&self.conns[i].part)).collect();
        let n = mine.len() as i32;
        if n == 0 {
            return None;
        }
        let at = match self.first.and_then(|f| mine.iter().position(|&i| i == f)) {
            Some(p) => p as i32 + by,
            None if by > 0 => 0,
            None => n - 1,
        };
        Some(mine[at.rem_euclid(n) as usize])
    }

    /// Point `point` of connector `index` of graph part `part` (scripted picks).
    pub fn find(&self, part: u32, index: usize, point: usize) -> Option<usize> {
        self.conns.iter().position(|k| k.part == part && k.index == index && k.point == point)
    }
}

/// Draws the points to pick and turns the pointer's presses into [`Act`]s. True when it took the
/// press (nothing else should grab or select with it).
pub fn draw(
    ui: &mut egui::Ui,
    rect: egui::Rect,
    resp: &egui::Response,
    camera: &OrbitCamera,
    m: &ModelView,
    name: &dyn Fn(u32) -> String,
    act: &mut Option<Act>,
) -> bool {
    let Some(c) = &m.connect else { return false };
    let pointer = ui.input(|i| i.pointer.latest_pos()).filter(|p| rect.contains(*p));
    let painter = ui.painter_at(rect);
    // Keys: turning while a way shows, Esc to forget.
    let mut took = false;
    if !ui.ctx().egui_wants_keyboard_input() {
        ui.input_mut(|i| {
            if !c.choices.is_empty() {
                if i.consume_key(egui::Modifiers::NONE, egui::Key::ArrowLeft) {
                    *act = Some(Act::Roll(-1));
                }
                if i.consume_key(egui::Modifiers::NONE, egui::Key::ArrowRight) {
                    *act = Some(Act::Roll(1));
                }
                if i.key_pressed(egui::Key::Enter) && c.shown().is_some_and(Choice::closed) {
                    *act = Some(Act::Keep);
                }
            }
            // Tab, Shift+Tab: the next (or last) point of what moves.
            if c.choices.is_empty() && !c.movers.is_empty() {
                for (mods, by) in [(egui::Modifiers::NONE, 1), (egui::Modifiers::SHIFT, -1)] {
                    if i.consume_key(mods, egui::Key::Tab) {
                        *act = Some(Act::First(c.cycled(by)));
                    }
                }
            }
            if c.first.is_some() && i.consume_key(egui::Modifiers::NONE, egui::Key::Escape) {
                *act = Some(if c.choices.is_empty() { Act::First(None) } else { Act::Cancel });
            }
        });
    }
    // A way previewed: a click keeps it (or, out of reach, puts it back).
    if !c.choices.is_empty() {
        if resp.clicked() {
            *act = Some(if c.shown().is_some_and(Choice::closed) { Act::Keep } else { Act::Cancel });
        }
        banner(ui, rect, c, name);
        return true;
    }
    let to_screen = |k: &Conn| gizmo::to_screen(camera, rect, k.middle(&m.model));
    // Nothing to move yet: a click selects it, as anywhere.
    if c.movers.is_empty() {
        corner(ui, rect, "Connect: click the part to move (with Q, clicks take submodels: the submodel moves whole)");
        return false;
    }
    let first = c.first.and_then(|i| c.conn(i).map(|k| (i, k)));
    // The points to show: all of what moves, until one is picked; then those of other parts
    // near the pointer that fit it.
    let mut shown: Vec<(usize, egui::Pos2)> = Vec::new();
    for (i, k) in c.conns.iter().enumerate() {
        if !c.offered(k, first.map(|(_, f)| f), |a, b| fits(&m.model, a, b)) {
            continue;
        }
        let Some(q) = to_screen(k) else { continue };
        if first.is_some() && pointer.is_none_or(|p| q.distance(p) > SHOW) {
            continue;
        }
        shown.push((i, q));
    }
    let second = |i: usize| {
        if c.conns[i].kind == Kind::Cyl && (c.movers.contains(&c.conns[i].part) || ui.input(|s| s.modifiers.shift)) {
            Act::Meet(i)
        } else {
            Act::Second(i)
        }
    };
    let reach = if first.is_some() { CATCH } else { HOVER };
    let nearest = |p: egui::Pos2| {
        shown.iter().filter(|(_, q)| q.distance(p) <= reach).min_by(|a, b| a.1.distance(p).total_cmp(&b.1.distance(p))).map(|&(i, _)| i)
    };
    let hot = pointer.and_then(nearest);
    let shape = |k: &Conn| Cylinder::of(k, &m.model, c.step);
    // The rest as faint rings, to count steps along; under the pointer, its cylinder.
    for &(i, _) in &shown {
        if hot != Some(i) {
            let k = &c.conns[i];
            shape(k).rings(&painter, camera, rect, egui::Stroke::new(1.4, hue(k).gamma_multiply(0.55)), k.dashed());
        }
    }
    if let Some(i) = hot {
        let k = &c.conns[i];
        shape(k).draw(&painter, camera, rect, hue(k).gamma_multiply(0.2), egui::Stroke::new(2.0, hue(k)), k.dashed(), true);
    }
    // The first, solid, and a dashed line from it to the pointer.
    if let Some((_, f)) = first {
        let edge = egui::Stroke::new(1.4, egui::Color32::from_rgb(0x20, 0x25, 0x0f));
        shape(f).draw(&painter, camera, rect, PICKED.gamma_multiply(0.92), edge, f.dashed(), false);
        if let (Some(q), Some(p)) = (to_screen(f), pointer) {
            let to = hot.and_then(|i| to_screen(&c.conns[i])).unwrap_or(p);
            painter.extend(egui::Shape::dashed_line(&[q, to], egui::Stroke::new(2.0, PICKED), 6.0, 6.0));
        }
    }
    // Pressing a point picks it; letting go over another connects (a drag). A click away from
    // the points selects as anywhere (another part to move instead).
    if resp.drag_started_by(egui::PointerButton::Primary) || resp.clicked() {
        let origin = ui.input(|i| i.pointer.press_origin()).or(resp.interact_pointer_pos()).or(pointer);
        let at = origin.and_then(nearest);
        match (first, at) {
            (Some(_), Some(i)) => *act = Some(second(i)),
            (None, Some(i)) => *act = Some(Act::First(Some(i))),
            _ => {}
        }
        took = at.is_some();
    }
    if resp.drag_stopped_by(egui::PointerButton::Primary)
        && first.is_some()
        && let Some(i) = hot
    {
        *act = Some(second(i));
    }
    let what = name(c.movers[0]);
    let say = match first {
        None => format!(
            "Connect {what}: click one of its points (or drag from it to where it goes), or Tab through them · click another part to move that instead\n\
             Amber: studs (solid) and anti-studs (dashed) · blue: pins and axles (solid) and holes (dashed) · a cross: axle"
        ),
        Some((_, k)) if k.kind == Kind::Cyl && c.movers.len() == 2 => {
            "Pick a matching point on the other selected part to move both arms on their joints. Esc cancels.".into()
        }
        Some((_, k)) if k.kind == Kind::Cyl => {
            "Click a matching point to move the first part. Shift-click to move both arms on their joints. Esc cancels.".into()
        }
        Some(_) => format!(
            "Connect {what}: point at the part it goes on, and click one of its points that fits: it connects at once (Ctrl+Z puts it back) · Tab picks another of its points · Esc forgets the point"
        ),
    };
    corner(ui, rect, &say);
    took
}

/// Every point of one part (in its own frame), drawn as the tool draws them, the one under
/// `pointer` filled: the connector editor's view of what the app makes of the part.
pub fn draw_points(
    painter: &egui::Painter,
    camera: &OrbitCamera,
    rect: egui::Rect,
    points: &[Conn],
    step: f64,
    pointer: Option<egui::Pos2>,
) {
    let to_screen = |k: &Conn| gizmo::to_screen(camera, rect, k.line.point + k.line.dir * k.at);
    let hot = pointer.and_then(|p| {
        let near = points.iter().enumerate().filter_map(|(i, k)| Some((i, to_screen(k)?.distance(p)))).filter(|(_, d)| *d <= HOVER);
        near.min_by(|a, b| a.1.total_cmp(&b.1)).map(|(i, _)| i)
    });
    for (i, k) in points.iter().enumerate() {
        let shape = Cylinder::on(k, k.line, step);
        if hot == Some(i) {
            shape.draw(painter, camera, rect, hue(k).gamma_multiply(0.2), egui::Stroke::new(2.0, hue(k)), k.dashed(), true);
        } else {
            shape.rings(painter, camera, rect, egui::Stroke::new(1.4, hue(k).gamma_multiply(0.8)), k.dashed());
        }
    }
}

/// The points, a part with studs or anti-studs keeping only those: a brick goes onto bricks, a
/// Technic brick's holes left to the other tools.
pub fn one_family(conns: Vec<Conn>) -> Vec<Conn> {
    let studded: std::collections::HashSet<u32> = conns.iter().filter(|k| k.kind == Kind::Stud).map(|k| k.part).collect();
    conns.into_iter().filter(|k| k.kind == Kind::Stud || !studded.contains(&k.part)).collect()
}

/// Drawn dashed: what takes another (an anti-stud, a hole), a socket seen through its part.
trait Dashed {
    fn dashed(&self) -> bool;
}

impl Dashed for Conn {
    fn dashed(&self) -> bool {
        self.gender == Gender::Female
    }
}

/// A point's colour: amber for studs and anti-studs, blue for pins, axles and holes.
fn hue(k: &Conn) -> egui::Color32 {
    match k.kind {
        Kind::Stud => STUDS,
        Kind::Cyl => TECHNIC,
    }
}

/// A point's cylinder in the model as it stands: from `start` along `dir`, `length` long.
struct Cylinder {
    start: DVec3,
    dir: DVec3,
    length: f64,
    radius: f64,
    /// Its ends a cross (an axle, an axle hole) rather than round.
    cross: bool,
}

impl Cylinder {
    /// The grid step of a pin, axle or hole its point is the middle of (its whole length when it is
    /// under two steps); a stud or anti-stud its own height up from its base.
    fn of(k: &Conn, m: &kb_sim::model::Model, step: f64) -> Cylinder {
        Cylinder::on(k, k.world(m), step)
    }

    /// [`Cylinder::of`] with the point's axis where it is now.
    fn on(k: &Conn, w: kb_connect::Line3, step: f64) -> Cylinder {
        let at = w.point + w.dir * k.at;
        match k.kind {
            Kind::Stud => Cylinder { start: at, dir: w.dir, length: STUD_H, radius: STUD_R, cross: false },
            Kind::Cyl => {
                let length = kb_sim::connect::piece_length(k.length, step);
                let radius = if k.gender == Gender::Female { HOLE_R } else { PIN_R };
                Cylinder { start: at - w.dir * (length / 2.0), dir: w.dir, length, radius, cross: k.axle }
            }
        }
    }

    /// Its end at `t` along it, on screen (a circle, or a cross); `None` when part of it is behind
    /// the eye.
    fn circle(&self, camera: &OrbitCamera, rect: egui::Rect, t: f64) -> Option<Vec<egui::Pos2>> {
        let (u, v) = self.dir.any_orthonormal_pair();
        let c = self.start + self.dir * t;
        if self.cross {
            // A plus: arms the radius out, a third of it wide.
            let (r, w) = (self.radius, self.radius * 0.36);
            let corners = [(w, r), (w, w), (r, w), (r, -w), (w, -w), (w, -r), (-w, -r), (-w, -w), (-r, -w), (-r, w), (-w, w), (-w, r)];
            return corners.iter().map(|&(x, y)| gizmo::to_screen(camera, rect, c + u * x + v * y)).collect();
        }
        (0..24)
            .map(|n| {
                let a = n as f64 / 24.0 * std::f64::consts::TAU;
                gizmo::to_screen(camera, rect, c + (u * a.cos() + v * a.sin()) * self.radius)
            })
            .collect()
    }

    /// Just the rings at its ends: along an axle they mark the steps off, so the one lit fills
    /// the space between two.
    fn rings(&self, painter: &egui::Painter, camera: &OrbitCamera, rect: egui::Rect, stroke: egui::Stroke, dashed: bool) {
        for t in [0.0, self.length] {
            if let Some(pts) = self.circle(camera, rect, t) {
                outline(painter, pts, stroke, dashed);
            }
        }
    }

    /// Its ends and outline over `fill`, dashed or not; as a wireframe, lines along it too.
    #[allow(clippy::too_many_arguments)]
    fn draw(
        &self,
        painter: &egui::Painter,
        camera: &OrbitCamera,
        rect: egui::Rect,
        fill: egui::Color32,
        stroke: egui::Stroke,
        dashed: bool,
        wire: bool,
    ) {
        let (Some(a), Some(b)) = (self.circle(camera, rect, 0.0), self.circle(camera, rect, self.length)) else { return };
        let hull = convex_hull(a.iter().chain(&b).copied().collect());
        let line = |pts: Vec<egui::Pos2>| outline(painter, pts, stroke, dashed);
        painter.add(egui::Shape::convex_polygon(hull.clone(), if dashed { fill.gamma_multiply(0.4) } else { fill }, egui::Stroke::NONE));
        let thin = egui::Stroke::new(stroke.width * 0.6, stroke.color.gamma_multiply(0.8));
        // Along it: every eighth of a circle; a cross, from each arm's tips.
        let every = if self.cross { 1 } else { 3 };
        for i in (0..a.len()).step_by(every).filter(|&i| wire && (!self.cross || i % 3 != 1)) {
            let along = [a[i], b[i]];
            if dashed {
                painter.extend(egui::Shape::dashed_line(&along, thin, 4.0, 3.0));
            } else {
                painter.line_segment(along, thin);
            }
        }
        line(hull);
        line(a);
        line(b);
    }
}

/// A closed line through `pts`, dashed or not.
fn outline(painter: &egui::Painter, pts: Vec<egui::Pos2>, stroke: egui::Stroke, dashed: bool) {
    if dashed {
        let mut closed = pts.clone();
        closed.push(pts[0]);
        painter.extend(egui::Shape::dashed_line(&closed, stroke, 4.0, 3.0));
    } else {
        painter.add(egui::Shape::closed_line(pts, stroke));
    }
}

/// The convex hull of `pts`, round in order (Andrew's monotone chain).
fn convex_hull(mut pts: Vec<egui::Pos2>) -> Vec<egui::Pos2> {
    pts.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    pts.dedup();
    if pts.len() < 3 {
        return pts;
    }
    let cross = |o: egui::Pos2, a: egui::Pos2, b: egui::Pos2| (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
    let mut lower: Vec<egui::Pos2> = Vec::new();
    for &p in &pts {
        while lower.len() >= 2 && cross(lower[lower.len() - 2], lower[lower.len() - 1], p) <= 0.0 {
            lower.pop();
        }
        lower.push(p);
    }
    let mut upper: Vec<egui::Pos2> = Vec::new();
    for &p in pts.iter().rev() {
        while upper.len() >= 2 && cross(upper[upper.len() - 2], upper[upper.len() - 1], p) <= 0.0 {
            upper.pop();
        }
        upper.push(p);
    }
    lower.pop();
    upper.pop();
    lower.extend(upper);
    lower
}

/// A box at the bottom left of the view, above its key hints: `text`'s lines, wrapped to the view.
fn corner(ui: &egui::Ui, rect: egui::Rect, text: &str) {
    let painter = ui.painter_at(rect);
    let wrap = (rect.width() - 40.0).max(120.0);
    let galley = painter.layout(text.to_string(), egui::FontId::proportional(13.0), ui.visuals().strong_text_color(), wrap);
    let pos = egui::pos2(rect.left() + 10.0, rect.bottom() - 44.0 - galley.size().y);
    let bg = egui::Rect::from_min_size(pos - egui::vec2(6.0, 4.0), galley.size() + egui::vec2(12.0, 8.0));
    painter.rect_filled(bg, 4.0, crate::theme::P.overlay_bg);
    painter.galley(pos, galley, ui.visuals().strong_text_color());
}

/// What the preview shows: what moves, or how far apart they stay.
fn banner(ui: &egui::Ui, rect: egui::Rect, c: &Connecting, name: &dyn Fn(u32) -> String) {
    let (a, b) = (c.first.and_then(|i| c.conn(i)), c.second.and_then(|i| c.conn(i)));
    let (na, nb) = (a.map_or(String::new(), |k| name(k.part)), b.map_or(String::new(), |k| name(k.part)));
    let text = match c.shown() {
        Some(ch) if !ch.closed() => format!("Can't connect {na} to {nb}: {:.1} LDU apart at best · Esc puts it back", ch.gap),
        Some(ch) if c.both => {
            format!("Align {na} and {nb} · {} bodies move · {:.2} LDU gap · Esc cancels", ch.moved, ch.gap)
        }
        Some(ch) => {
            let moves = if ch.moved == 1 { "1 part moves".to_string() } else { format!("{} parts move", ch.moved) };
            format!("Connect {na} to {nb} ({moves}) · Esc puts it back")
        }
        None => String::new(),
    };
    corner(ui, rect, &text);
}

/// Carries out what the view asked. Returns a message for the status line.
pub fn apply(m: &mut ModelView, act: Act) -> Option<String> {
    let c = m.connect.as_mut()?;
    match act {
        Act::First(i) => {
            c.first = i;
            c.second = None;
            c.choices.clear();
            None
        }
        Act::Second(i) | Act::Meet(i) => {
            let (Some(a), Some(b)) = (c.first.and_then(|f| c.conns.get(f)).copied(), c.conns.get(i).copied()) else { return None };
            if !fits(&m.model, &a, &b) {
                return Some(
                    "Those don't fit: a pin goes in a pin hole, an axle in an axle hole or a round hole, a stud under a brick.".into(),
                );
            }
            // A clip's end facing the way it goes in: the part is not turned round for the far one.
            let (a, b) = kb_sim::connect::facing(&m.model, &a, &b, &c.conns);
            c.first = c.find(a.part, a.index, a.point).or(c.first);
            c.second = c.find(b.part, b.index, b.point).or(Some(i));
            c.roll = 0;
            c.both = matches!(act, Act::Meet(_));
            c.choices = if c.both {
                match kb_sim::connect::meet(&m.model, &a, &b) {
                    Ok(choice) => vec![choice],
                    Err(reason) => {
                        c.second = None;
                        return Some(reason.to_string());
                    }
                }
            } else {
                solve(&m.model, &a, &b, 0, &c.movers)
            };
            if c.choices.is_empty() {
                c.second = None;
                return Some("That part can't move to meet the other.".into());
            }
            None
        }
        Act::Roll(by) => {
            if c.both {
                return None;
            }
            let (Some(a), Some(b)) = (c.first.and_then(|f| c.conns.get(f)).copied(), c.second.and_then(|s| c.conns.get(s)).copied()) else {
                return None;
            };
            c.roll = (c.roll + by).rem_euclid(4);
            let ways = solve(&m.model, &a, &b, c.roll, &c.movers);
            if !ways.is_empty() {
                c.choices = ways;
            }
            None
        }
        Act::Cancel => {
            c.choices.clear();
            c.second = None;
            None
        }
        Act::Keep => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn point(part: u32, kind: Kind) -> Conn {
        let line = kb_connect::Line3 { point: DVec3::ZERO, dir: DVec3::Y };
        Conn {
            part,
            index: 0,
            point: 0,
            kind,
            gender: Gender::Female,
            axle: false,
            line,
            length: 20.0,
            at: 10.0,
            rot: glam::DMat3::IDENTITY,
        }
    }

    #[test]
    fn only_the_part_under_the_pointer_offers_its_points() {
        // Part 0 moves; parts 1 and 2 hold points that fit.
        let c = Connecting { movers: vec![0], ..Default::default() };
        let (a, b, d) = (point(0, Kind::Cyl), point(1, Kind::Cyl), point(2, Kind::Cyl));
        let yes = |_: &Conn, _: &Conn| true;
        assert!(c.offered(&a, None, yes) && !c.offered(&b, None, yes));
        // Nothing under the pointer yet: none; over part 2: only its; then over nothing: still its.
        assert!(!c.offered(&b, Some(&a), yes) && !c.offered(&d, Some(&a), yes));
        let mut c = c;
        c.set_under(Some(2));
        assert!(!c.offered(&b, Some(&a), yes) && c.offered(&d, Some(&a), yes));
        c.set_under(None);
        assert!(c.offered(&d, Some(&a), yes));
        // A submodel (parts 0 and 1 move): all its points until the pointer is on one of them.
        let mut s = Connecting { movers: vec![0, 1], ..Default::default() };
        s.set_under(Some(2));
        assert!(s.offered(&a, None, yes) && s.offered(&b, None, yes));
        s.set_under(Some(1));
        assert!(!s.offered(&a, None, yes) && s.offered(&b, None, yes));
        assert!(s.offered(&b, Some(&a), yes));
        assert!(!s.offered(&b, Some(&b), yes));
    }

    #[test]
    fn connectivity_built_again_gives_the_new_parts_points() {
        // A part dropped in: the connectivity is built again, with a part more.
        let mut c = Connecting::default();
        assert!(c.read_points(Some(1), 8.0, || vec![point(0, Kind::Stud)]));
        assert!(!c.read_points(Some(1), 8.0, || unreachable!("nothing changed")));
        assert!(c.read_points(Some(2), 8.0, || vec![point(0, Kind::Stud), point(1, Kind::Stud)]));
        assert_eq!(c.conns.len(), 2);
    }

    #[test]
    fn tab_steps_through_the_points_of_what_moves() {
        // Part 1 moves; its points are 1 and 3.
        let conns = vec![point(0, Kind::Cyl), point(1, Kind::Cyl), point(0, Kind::Cyl), point(1, Kind::Stud)];
        let mut c = Connecting { conns, movers: vec![1], ..Default::default() };
        assert_eq!((c.cycled(1), c.cycled(-1)), (Some(1), Some(3)));
        c.first = Some(1);
        assert_eq!((c.cycled(1), c.cycled(-1)), (Some(3), Some(3)));
        c.first = Some(3);
        assert_eq!(c.cycled(1), Some(1));
        c.movers.clear();
        assert_eq!(c.cycled(1), None);
    }

    #[test]
    fn a_part_with_studs_offers_only_those() {
        // A Technic brick (studs and a hole) and a beam (holes only).
        let all = vec![point(0, Kind::Stud), point(0, Kind::Cyl), point(1, Kind::Cyl), point(1, Kind::Cyl)];
        let kept: Vec<(u32, Kind)> = one_family(all).iter().map(|k| (k.part, k.kind)).collect();
        assert_eq!(kept, [(0, Kind::Stud), (1, Kind::Cyl), (1, Kind::Cyl)]);
    }
}
