//! G, as in Blender: the selection moves with the pointer until a click or Enter keeps it (Esc or
//! a right click puts it back). X, Y and Z lock it to that axis, Shift+X/Y/Z to the plane that
//! leaves it out; the same key again takes the part's own axes, a third time frees it. A guide line
//! through the part shows each locked axis in its colour (`guides`). A typed number is the exact
//! amount. It lands on the building grid (`kb_editor::grid`; `[` and `]` change the preset), Ctrl
//! moves it freely, Shift goes finer. While moving, C snaps to connections as a drag does.
//!
//! The Move and Rotate tools' handles run the same (`Mode::Turn` is a Rotate-tool ring); while a
//! ring turns it, P hands over to *Turn on pivot* (the joint's pivot, whole teeth).
//!
//! Model axes as the file has them: LDU, −Y up.

use super::ModelView;
use crate::drag::Projector;
use glam::{DAffine3, DMat3, DQuat, DVec2, DVec3};
use kb_editor::grid::Grid;
use kb_render::Renderer;

/// Shift: the pointer moves it this much slower.
const FINE: f64 = 0.1;
/// Pixels of sideways pointer travel per radian when turning about an axis seen edge on.
const EDGE_ON_PX: f64 = 120.0;
/// Turning about a connector from on it: the pointer goes this far (pixels) before it turns.
const LEAVE_PX: f64 = 20.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Move,
    Turn,
}

/// A G or a gizmo drag in progress.
#[derive(Debug, Clone)]
pub struct Transform {
    pub mode: Mode,
    /// The axis locked (0: X, 1: Y, 2: Z), the part's own (`local`) or the model's, and with
    /// Shift the other two (`plane`: moving in the plane across it).
    pub axis: Option<usize>,
    pub local: bool,
    pub plane: bool,
    /// The number typed (exact amount: LDU or degrees), as typed.
    pub typed: String,
    /// The grid it lands on (the app's, until `[` or `]` changes it).
    pub grid: Grid,
    /// Ctrl (off the grid) and Shift held now.
    pub free: bool,
    pub fine: bool,
    /// C: moving snaps to connections (as dragging a part does).
    pub connections: bool,
    /// Started by dragging a gizmo handle: letting go of the button keeps it.
    pub held: bool,
    /// What it has moved (LDU, model axes) or turned (degrees) so far.
    pub moved: DVec3,
    pub turned: f64,
    /// The pointer at the start and last frame, the pointer travel so far (with Shift slower),
    /// the point it turns about or moves from, and the anchor part's axes.
    start_px: DVec2,
    last_px: DVec2,
    travel: DVec2,
    centre: DVec3,
    frame: DMat3,
    start: DAffine3,
    /// Turning about a connector: its axis (through `centre`), with no axis key pressed.
    about: Option<DVec3>,
}

impl Transform {
    /// Where the pointer was last seen (to show a typed change before it moves again).
    pub fn last_px(&self) -> DVec2 {
        self.last_px
    }

    /// The grid, for the readout and the shortcut bar.
    pub fn step_name(&self) -> String {
        self.grid.label()
    }

    /// The locked axis as a direction (model space), if one is.
    fn axis_dir(&self) -> Option<DVec3> {
        let Some(k) = self.axis else { return self.about };
        let world = [DVec3::X, DVec3::Y, DVec3::Z][k];
        Some(if self.local { (self.frame * world).normalize() } else { world })
    }

    /// The guide lines to draw, as Blender does: the locked axis, or with Shift (moving) the two
    /// that span the plane; each as its axis (0 X, 1 Y, 2 Z: its colour) and model direction,
    /// through `centre`.
    pub fn guides(&self) -> Vec<(usize, DVec3)> {
        let Some(k) = self.axis else { return self.about.map(|a| vec![(3, a)]).unwrap_or_default() };
        let dir = |j: usize| {
            let world = [DVec3::X, DVec3::Y, DVec3::Z][j];
            if self.local { (self.frame * world).normalize() } else { world }
        };
        if self.plane && self.mode == Mode::Move {
            [(k + 1) % 3, (k + 2) % 3].into_iter().map(|j| (j, dir(j))).collect()
        } else {
            vec![(k, dir(k))]
        }
    }

    /// Where the guide lines run through: the middle of what moves, where it started.
    pub fn centre(&self) -> DVec3 {
        self.centre
    }

    /// Where a move along guide `dir` (from [`Self::guides`]) can land, as distances from the
    /// centre along it: `offset + m * step` for whole `m`, as [`Grid::land`] lands it (along a
    /// model axis the anchor's coordinate on a whole step, else whole steps from where it
    /// started). `None` while nothing lands on a grid: turning, Ctrl, a typed amount, a free grid,
    /// or the part's own plane.
    pub fn guide_steps(&self, dir: DVec3) -> Option<(f64, f64)> {
        if self.mode != Mode::Move || self.free || self.typed_value().is_some() || (self.plane && self.local) {
            return None;
        }
        let s = self.grid.steps();
        let (offset, step) = match (0..3).find(|&k| dir[k].abs() > 1.0 - 1e-9) {
            Some(k) => (-self.start.translation[k] * dir[k].signum(), if k == 1 { s.up } else { s.across }),
            None => (0.0, s.across),
        };
        (step > 0.0).then_some((offset, step))
    }

    /// The typed number, if it reads as one.
    fn typed_value(&self) -> Option<f64> {
        let t = self.typed.trim();
        if t.is_empty() || t == "-" {
            return None;
        }
        t.parse().ok()
    }

    /// What the axis lock reads as, for the readout ("X", "local Z", "not Y").
    pub fn axis_name(&self) -> String {
        let Some(k) = self.axis else { return if self.about.is_some() { "about the connection".into() } else { "free".into() } };
        let n = ["X", "Y", "Z"][k];
        match (self.plane, self.local) {
            (true, true) => format!("not local {n}"),
            (true, false) => format!("not {n}"),
            (false, true) => format!("local {n}"),
            (false, false) => n.into(),
        }
    }

    /// The readout: what it moved or turned, the lock and the step.
    pub fn readout(&self) -> String {
        let typed = if self.typed.is_empty() { String::new() } else { format!(" [{}]", self.typed) };
        match self.mode {
            Mode::Move => {
                let d = self.moved;
                let studs = |v: f64| v / 20.0;
                format!(
                    "Move {}{typed}: x {:+.2} y {:+.2} z {:+.2} LDU ({:.2} LDU, {:.2} studs){}",
                    self.axis_name(),
                    d.x,
                    d.y,
                    d.z,
                    d.length(),
                    studs(d.length()),
                    if self.connections { " · snapping to connections" } else { "" }
                )
            }
            Mode::Turn => format!("Rotate {}{typed}: {:+.1}°", self.axis_name(), self.turned),
        }
    }

    /// The axis key: the first press locks to the model axis, the second to the part's own, the
    /// third frees it. `shift`: lock out that axis instead (move in the plane across it).
    pub fn press_axis(&mut self, k: usize, shift: bool) {
        if k > 2 {
            // The connector's own ring: its axis.
            (self.axis, self.local, self.plane) = (None, false, false);
        } else if self.axis != Some(k) || self.plane != shift {
            (self.axis, self.local, self.plane) = (Some(k), false, shift);
        } else if !self.local {
            self.local = true;
        } else {
            self.axis = None;
            self.local = false;
            self.plane = false;
        }
    }

    /// A typed key: digits, the point, minus (flips the sign), Backspace.
    pub fn press_char(&mut self, c: char) {
        match c {
            '0'..='9' | '.' => self.typed.push(c),
            '-' => {
                if let Some(rest) = self.typed.strip_prefix('-') {
                    self.typed = rest.to_string();
                } else {
                    self.typed.insert(0, '-');
                }
            }
            '\u{8}' => {
                self.typed.pop();
            }
            _ => {}
        }
    }

    /// `[` / `]`: the previous or next grid preset.
    pub fn change_step(&mut self, by: i32) {
        self.grid.cycle(by);
    }

    /// The anchor's pose for the pointer at `px`: moved or turned as the lock, the typed number,
    /// the step and Shift say. Also updates the readout.
    fn pose(&mut self, proj: &Projector, px: DVec2) -> DAffine3 {
        let scale = if self.fine { FINE } else { 1.0 };
        self.travel += (px - self.last_px) * scale;
        self.last_px = px;
        let at = self.start_px + self.travel;
        match self.mode {
            Mode::Move => {
                let mut d = match (self.typed_value(), self.axis_dir()) {
                    (Some(v), Some(a)) if !self.plane => a * v,
                    (Some(v), _) => DVec3::X * v,
                    _ => self.dragged(proj, at),
                };
                // On the grid (a plane across a part's own axis has no grid to land on).
                if !self.free && self.typed_value().is_none() && !(self.plane && self.local) {
                    d = self.grid.land(self.start.translation, d, self.axis_dir().filter(|_| !self.plane));
                }
                self.moved = d;
                DAffine3::from_translation(d) * self.start
            }
            Mode::Turn => {
                // About the locked axis, or the line of sight (seen from the camera).
                let view = (proj.ray(proj.screen(self.centre).unwrap_or(at)).1).normalize_or_zero();
                let axis = self.axis_dir().unwrap_or(-view);
                // Started on the connector (R's pick): the turn counts from where the pointer
                // first leaves it, so going round it turns it.
                let near = |p: DVec2| proj.screen(self.centre).is_some_and(|c| (p - c).length() < LEAVE_PX);
                if self.about.is_some() && near(self.start_px) && !near(at) {
                    self.start_px = at;
                    self.travel = DVec2::ZERO;
                }
                let mut deg = match self.typed_value() {
                    Some(v) => v,
                    None if self.about.is_some() && near(self.start_px) => 0.0,
                    None => self.swept(proj, axis, at).to_degrees(),
                };
                if !self.free && self.typed_value().is_none() {
                    deg = self.grid.land_turn(deg);
                }
                self.turned = deg;
                let r = DQuat::from_axis_angle(axis, deg.to_radians());
                DAffine3::from_translation(self.centre) * DAffine3::from_quat(r) * DAffine3::from_translation(-self.centre) * self.start
            }
        }
    }

    /// The model-space move for the pointer at `at`: along the locked axis, in the plane across
    /// it, or in the plane facing the camera through the centre.
    fn dragged(&self, proj: &Projector, at: DVec2) -> DVec3 {
        let (o0, d0) = proj.ray(self.start_px);
        let (o1, d1) = proj.ray(at);
        let on_plane = |n: DVec3, o: DVec3, d: DVec3| {
            let den = d.dot(n);
            (den.abs() > 1e-6).then(|| o + d * ((self.centre - o).dot(n) / den))
        };
        match (self.axis_dir(), self.plane) {
            (Some(a), false) => {
                // The point of the axis line nearest each ray.
                let near = |o: DVec3, d: DVec3| {
                    let w = o - self.centre;
                    let (b, dd, e) = (a.dot(d), a.dot(w), d.dot(w));
                    let den = 1.0 - b * b;
                    if den.abs() < 1e-9 { 0.0 } else { (dd - b * e) / den }
                };
                a * (near(o1, d1) - near(o0, d0))
            }
            (Some(a), true) => match (on_plane(a, o0, d0), on_plane(a, o1, d1)) {
                (Some(p0), Some(p1)) => p1 - p0,
                _ => DVec3::ZERO,
            },
            (None, _) => match (on_plane(d0, o0, d0), on_plane(d0, o1, d1)) {
                (Some(p0), Some(p1)) => p1 - p0,
                _ => DVec3::ZERO,
            },
        }
    }

    /// The angle the pointer went round the centre on screen (from the start to `at`), as a turn
    /// about `axis`; seen edge on, its sideways travel.
    fn swept(&self, proj: &Projector, axis: DVec3, at: DVec2) -> f64 {
        let Some(cs) = proj.screen(self.centre) else { return 0.0 };
        let (u0, u1) = (self.start_px - cs, at - cs);
        // How the turn goes round on screen: its sense (a turn about an axis facing away runs the
        // other way) and whether it is seen edge on.
        let r = axis.any_orthonormal_vector() * 20.0;
        let h = 1e-3;
        let (Some(g0), Some(g1)) = (proj.screen(self.centre + r), proj.screen(self.centre + DQuat::from_axis_angle(axis, h) * r)) else {
            return 0.0;
        };
        let rate = (g0 - cs).perp_dot(g1 - cs).atan2((g0 - cs).dot(g1 - cs)) / h;
        if rate.abs() < 0.2 || u0.length() < 6.0 || u1.length() < 6.0 {
            return (at.x - self.start_px.x) / EDGE_ON_PX;
        }
        u0.perp_dot(u1).atan2(u0.dot(u1)) / rate.signum()
    }
}

impl ModelView {
    /// G or a gizmo handle: starts moving or turning the selection with the pointer at `px`, landing on `grid`.
    /// False when there is nothing to move (or it is all generated parts of one helper, which
    /// follow their wheels).
    #[allow(clippy::too_many_arguments)]
    pub fn start_transform(
        &mut self,
        renderer: &mut Renderer,
        lib: &std::sync::Arc<kb_ldraw::Library>,
        store: &std::sync::Arc<kb_partdata::PartDataStore>,
        mode: Mode,
        grid: &Grid,
        proj: &Projector,
        px: DVec2,
    ) -> bool {
        let Some(anchor) = self.selected.or_else(|| self.selection.iter().next().copied()) else { return false };
        self.pivot = None;
        if !self.start_place_move(renderer, lib, store, anchor, proj, px) {
            return false;
        }
        let Some(p) = &self.placing else { return false };
        // The middle of what moves.
        let insts: Vec<usize> = match &p.kind {
            super::place::PlaceKind::Move { insts, .. } => insts.clone(),
            super::place::PlaceKind::New { .. } => Vec::new(),
        };
        let centre = if insts.is_empty() {
            p.pose.translation
        } else {
            insts.iter().map(|&i| self.model.instance_world(i).translation).sum::<DVec3>() / insts.len() as f64
        };
        let start = p.pose;
        // A turn about the connector picked for this selection.
        let about = self.turn_about.as_ref().and_then(|a| a.now(self)).filter(|_| mode == Mode::Turn);
        self.transform = Some(Transform {
            mode,
            axis: None,
            local: false,
            plane: false,
            typed: String::new(),
            grid: grid.clone(),
            free: false,
            fine: false,
            connections: false,
            held: false,
            moved: DVec3::ZERO,
            turned: 0.0,
            start_px: px,
            last_px: px,
            travel: DVec2::ZERO,
            centre: about.map_or(centre, |(at, _)| at),
            frame: start.matrix3,
            start,
            about: about.map(|(_, axis)| axis),
        });
        true
    }

    /// The pointer during a G or a gizmo drag (and Ctrl, Shift held): the set follows it.
    pub fn transform_to(&mut self, renderer: &mut Renderer, proj: &Projector, px: DVec2, free: bool, fine: bool) {
        let Some(t) = &mut self.transform else { return };
        t.free = free;
        t.fine = fine;
        if t.mode == Mode::Move && t.connections && t.typed.is_empty() {
            // Snapping as a drag does (place_hover), the readout from where it landed.
            let start = t.start;
            self.place_hover(renderer, proj, px);
            if let (Some(t), Some(p)) = (&mut self.transform, &self.placing) {
                t.moved = p.pose.translation - start.translation;
                t.last_px = px;
            }
            return;
        }
        let pose = t.pose(proj, px);
        if let Some(p) = &mut self.placing {
            p.pose = pose;
        }
        self.draw_placing(renderer);
    }

    /// Enter or a click: keeps it (one undo entry). Esc or a right click: puts it back.
    pub fn end_transform(
        &mut self,
        renderer: &mut Renderer,
        lib: &std::sync::Arc<kb_ldraw::Library>,
        cache: &std::sync::Arc<kb_mesh::MeshCache>,
        store: &std::sync::Arc<kb_partdata::PartDataStore>,
        keep: bool,
    ) -> Result<(), String> {
        let Some(_) = self.transform.take() else { return Ok(()) };
        if keep {
            self.commit_place(renderer, lib, cache, store).map(|_| ())
        } else {
            self.cancel_place(renderer);
            Ok(())
        }
    }

    /// P while a Rotate-tool ring turns it: *Turn on pivot* takes over (the joint's pivot, whole teeth).
    pub fn transform_to_pivot(&mut self, renderer: &mut Renderer) -> Result<(), String> {
        if self.transform.as_ref().is_none_or(|t| t.mode != Mode::Turn) {
            return Ok(());
        }
        self.transform = None;
        self.cancel_place(renderer);
        self.start_pivot()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn t(mode: Mode) -> Transform {
        Transform {
            mode,
            axis: None,
            local: false,
            plane: false,
            typed: String::new(),
            grid: Grid::default(),
            free: false,
            fine: false,
            connections: false,
            held: false,
            moved: DVec3::ZERO,
            turned: 0.0,
            start_px: DVec2::new(400.0, 400.0),
            last_px: DVec2::new(400.0, 400.0),
            travel: DVec2::ZERO,
            centre: DVec3::ZERO,
            frame: DMat3::from_rotation_y(std::f64::consts::FRAC_PI_2),
            start: DAffine3::from_rotation_y(std::f64::consts::FRAC_PI_2),
            about: None,
        }
    }

    fn projector() -> Projector {
        let cam = kb_render::OrbitCamera { target: glam::Vec3::ZERO, yaw: 0.3, pitch: 0.4, distance: 500.0, ..Default::default() };
        Projector::new(cam.view_proj(1.0), 0.0, 0.0, 800.0, 800.0)
    }

    #[test]
    fn guide_steps_fall_where_the_move_lands() {
        let mut t = t(Mode::Move);
        t.start = DAffine3::from_translation(DVec3::new(3.0, -8.0, 0.0));
        t.axis = Some(0);
        let dir = DVec3::X;
        let (offset, step) = t.guide_steps(dir).unwrap();
        assert_eq!(step, 10.0);
        // A tick lands the anchor's X on a whole step: 3 + (offset + m * step) is a multiple of 10.
        assert!(((3.0 + offset) / step - ((3.0 + offset) / step).round()).abs() < 1e-9);
        // Each tick is a move the grid keeps as it is.
        let d = offset + 2.0 * step;
        assert!((t.grid.land(t.start.translation, DVec3::X * d, Some(DVec3::X)).x - d).abs() < 1e-9);
        // Ctrl (off the grid), a typed amount or turning: none.
        t.free = true;
        assert!(t.guide_steps(dir).is_none());
        t.free = false;
        t.typed = "5".into();
        assert!(t.guide_steps(dir).is_none());
        t.typed.clear();
        t.mode = Mode::Turn;
        assert!(t.guide_steps(dir).is_none());
    }

    #[test]
    fn a_turn_about_a_connector_starts_once_the_pointer_leaves_it() {
        let proj = projector();
        let mut t = t(Mode::Turn);
        t.centre = DVec3::new(10.0, 0.0, 0.0);
        t.start = DAffine3::from_translation(DVec3::new(30.0, 0.0, 0.0));
        t.about = Some(DVec3::Y);
        let c = proj.screen(t.centre).unwrap();
        (t.start_px, t.last_px) = (c, c);
        assert_eq!(t.axis_name(), "about the connection");
        assert_eq!(t.guides(), vec![(3, DVec3::Y)]);
        // Still on the connector: no turn.
        t.pose(&proj, c + DVec2::new(8.0, 0.0));
        assert_eq!(t.turned, 0.0);
        // Off it, then round it: a turn about its axis, through it.
        t.pose(&proj, c + DVec2::new(60.0, 0.0));
        assert_eq!(t.turned, 0.0);
        let x = t.pose(&proj, c + DVec2::new(0.0, 60.0));
        assert!(t.turned.abs() > 30.0, "turned {}", t.turned);
        // The point on the axis stays put, and so does the height (a turn about Y).
        let on_axis = x.transform_point3(t.start.inverse().transform_point3(t.centre + DVec3::Y * 5.0));
        assert!((on_axis - (t.centre + DVec3::Y * 5.0)).length() < 1e-6);
        assert!(x.translation.y.abs() < 1e-9);
        // An axis key turns about that axis instead; the connector's ring, about it again.
        t.press_axis(0, false);
        assert_eq!(t.axis_dir(), Some(DVec3::X));
        t.press_axis(3, false);
        assert_eq!(t.axis_dir(), Some(DVec3::Y));
    }

    #[test]
    fn axis_keys_lock_then_go_local_then_free() {
        let mut m = t(Mode::Move);
        m.press_axis(0, false);
        assert_eq!((m.axis, m.local), (Some(0), false));
        assert_eq!(m.axis_dir(), Some(DVec3::X));
        m.press_axis(0, false);
        assert!(m.local);
        // The part is turned a quarter about Y: its own X is the model's −Z.
        assert!((m.axis_dir().unwrap() - DVec3::NEG_Z).length() < 1e-9);
        m.press_axis(0, false);
        assert_eq!(m.axis, None);
        m.press_axis(1, true);
        assert_eq!((m.axis, m.plane), (Some(1), true));
        assert_eq!(m.axis_name(), "not Y");
    }

    #[test]
    fn guides_show_the_locked_axis_or_the_two_that_span_the_plane() {
        let mut m = t(Mode::Move);
        assert!(m.guides().is_empty());
        m.press_axis(0, false);
        assert_eq!(m.guides(), vec![(0, DVec3::X)]);
        // Again: the part's own X (a quarter about Y: the model's −Z), still red.
        m.press_axis(0, false);
        let g = m.guides();
        assert_eq!(g.len(), 1);
        assert_eq!(g[0].0, 0);
        assert!((g[0].1 - DVec3::NEG_Z).length() < 1e-9);
        // Shift+Z: the X and Y lines.
        m.press_axis(2, true);
        assert_eq!(m.guides(), vec![(0, DVec3::X), (1, DVec3::Y)]);
    }

    #[test]
    fn a_typed_number_is_the_exact_amount_and_minus_flips_it() {
        let proj = projector();
        let mut m = t(Mode::Move);
        m.press_axis(1, false);
        for c in "40".chars() {
            m.press_char(c);
        }
        m.press_char('-');
        let pose = m.pose(&proj, DVec2::new(600.0, 100.0));
        assert!((pose.translation - DVec3::new(0.0, -40.0, 0.0)).length() < 1e-9, "{:?}", pose.translation);
        assert!(m.readout().contains("y -40.00"), "{}", m.readout());
        let mut r = t(Mode::Turn);
        r.press_axis(1, false);
        for c in "90".chars() {
            r.press_char(c);
        }
        let pose = r.pose(&proj, DVec2::new(400.0, 400.0));
        // The start (a quarter about Y) turned another quarter: half a turn.
        assert!((pose.matrix3 - DMat3::from_rotation_y(std::f64::consts::PI)).abs().to_cols_array().iter().all(|v| *v < 1e-9));
        r.press_char('\u{8}');
        assert_eq!(r.typed, "9");
    }

    #[test]
    fn gizmo_moves_land_on_the_grid() {
        use kb_editor::grid::GridPreset;
        let proj = projector();
        // A handle on X, as a gizmo drag starts it, from x = 3 (off the grid).
        let mut m = t(Mode::Move);
        m.start.translation = DVec3::new(3.0, 0.0, 0.0);
        m.centre = m.start.translation;
        m.press_axis(0, false);
        m.held = true;
        let x0 = proj.screen(m.centre).unwrap();
        let x1 = proj.screen(m.centre + DVec3::new(34.0, 0.0, 0.0)).unwrap();
        m.start_px = x0;
        m.last_px = x0;
        // Technic (the default): the anchor lands on half studs, at 40.
        let pose = m.pose(&proj, x1);
        assert!((pose.translation - DVec3::new(40.0, 0.0, 0.0)).length() < 1e-6, "{:?}", pose.translation);
        // System: whole studs (and `]` from Technic is Fine, then System).
        m.change_step(1);
        m.change_step(1);
        assert_eq!(m.grid.preset, GridPreset::System);
        let pose = m.pose(&proj, x1);
        assert!((pose.translation - DVec3::new(40.0, 0.0, 0.0)).length() < 1e-6, "{:?}", pose.translation);
        let x2 = proj.screen(m.centre + DVec3::new(24.0, 0.0, 0.0)).unwrap();
        let pose = m.pose(&proj, x2);
        assert!((pose.translation - DVec3::new(20.0, 0.0, 0.0)).length() < 1e-6, "{:?}", pose.translation);
        // Ctrl held: as dragged.
        m.free = true;
        let pose = m.pose(&proj, x2);
        assert!((pose.translation - DVec3::new(27.0, 0.0, 0.0)).length() < 1e-6, "{:?}", pose.translation);
        assert!(m.step_name().starts_with("System"), "{}", m.step_name());
    }

    #[test]
    fn gizmo_turns_land_on_the_turn_step() {
        let proj = projector();
        let mut r = t(Mode::Turn);
        r.press_axis(1, false);
        // A drag that sweeps about 30°: Technic turns in 45° steps.
        let cs = proj.screen(DVec3::ZERO).unwrap();
        r.start_px = cs + DVec2::new(100.0, 0.0);
        r.last_px = r.start_px;
        let a = 50f64.to_radians();
        r.pose(&proj, cs + DVec2::new(100.0 * a.cos(), 100.0 * a.sin()));
        assert_eq!(r.turned.abs() % 45.0, 0.0, "{}", r.turned);
        r.free = true;
        r.last_px = r.start_px;
        r.travel = DVec2::ZERO;
        r.pose(&proj, cs + DVec2::new(100.0 * a.cos(), 100.0 * a.sin()));
        assert!(r.turned.abs() % 45.0 > 1e-6, "{}", r.turned);
    }
}
