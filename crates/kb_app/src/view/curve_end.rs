//! Dragging a flexible part's end (plan `flex-editing.md` F3, F5): the selected part's ends show
//! grips; a grip dragged snaps its end into a hole (or over a nozzle) near the cursor, which the
//! part's family fits ([`kb_editor::snap::end_targets`]), else leaves it free on the plane through
//! it facing the camera, pointing the way it did when picked up (the arrow keys turn and tip it,
//! a quarter turn each, as for a part being placed; in a hole, the side it leaves by follows that
//! way too). The rest of the part follows as it goes, drawn over its own shape. A
//! fixed-length part (a flexible axle) is not offered holes it can't reach, and a free end stops
//! where it can still reach. Letting go writes it, as one undo entry; Esc puts it back.
//!
//! *Edit hose* / *Edit tube* (the selected part's action, E) shows its guide points (the path
//! passes through them) as grips too: dragged, one snaps into a hole or clip near the cursor and
//! is held there along its axis (it follows that part), else it is free on the view's plane, the
//! path aimed through it. A double-click on its path adds a point there, one on a point's grip
//! takes it away; N adds one where the path passes nearest the pointer, which follows the pointer
//! until a click puts it down. Enter or Esc ends editing. The point last clicked, dragged or added
//! carries the Move tool's three arrows: dragging one moves it along that model axis only, on the
//! grid (Ctrl off it, Shift finer), free of any hole it was in. R gives it rings instead (G the
//! arrows again): dragging one turns the way the path runs through it about that axis, on the
//! grid's turn step. Delete takes it away. Its two Bézier handles show as a line through it with a
//! tip each side: dragging a tip sets the way the path runs through the point and how long that
//! side's handle is (how far the path keeps that way).

use super::ModelView;
use crate::drag::Projector;
use glam::{DAffine3, DQuat, DVec2, DVec3};
use kb_editor::curve::{Curve, CurveEnd, CurveHelper, Guide, Hole};
use kb_editor::grid::Grid;
use kb_editor::helpers;
use kb_editor::snap::{EndTarget, SnapWorld, end_targets, guide_targets};
use kb_ldraw::Library;
use kb_mesh::MeshKey;
use kb_render::{Renderer, SlotId};
use std::collections::BTreeSet;
use std::sync::Arc;

/// Snap targets further than this from the cursor are not offered (pixels).
const SNAP_PX: f64 = 40.0;
/// A double-click this near the selected part's path adds a point; this near a point's grip,
/// takes it away (pixels).
const ON_PATH_PX: f64 = 14.0;

/// A grip: one end of a selected flexible part.
#[derive(Debug, Clone, PartialEq)]
pub struct Grip {
    /// The helper's id (`c1`).
    pub id: String,
    pub end: usize,
    /// Where the end's point is (model space).
    pub at: DVec3,
    /// Whether it sits in a part.
    pub linked: bool,
    /// A shock absorber's end ([`crate::shock_ui`]); its `id` is the fitted shock's, empty for
    /// a placed one (the selected shock).
    pub shock: bool,
    /// A universal joint's free end (`end` 1) or its bend ring ([`crate::ujoint_ui::BEND_RING`]);
    /// its `id` is the fitted joint's, empty for a placed one.
    pub ujoint: bool,
    /// A guide point (its index in the curve's guides) instead of an end.
    pub guide: Option<usize>,
}

/// The twist ring's axis number (after a point's X, Y and Z arrows or rings).
pub const TWIST_AXIS: usize = 3;

/// Shift while a point is moved by an arrow: this much of the pointer's travel.
const FINE: f64 = 0.1;
/// A ring seen edge on turns by the pointer's sideways travel: a radian per this many pixels.
const EDGE_ON_PX: f64 = 120.0;

/// A point moved by one of its arrows (along model axis `axis` only, from where it was) or
/// turned by one of its rings (the way the path runs through it, about that axis).
#[derive(Debug, Clone)]
struct AxisLock {
    axis: usize,
    /// The axis it moves along or turns about (model space): a model axis, or for the twist
    /// ring the way the path runs through the point.
    about: DVec3,
    /// The twist ring (a cable's point): the way its flat side faced when taken (model space),
    /// and how far it is turned now (degrees).
    twist: Option<(DVec3, f64)>,
    turn: bool,
    from: DVec3,
    /// The way the path ran through it (model space): its own, or along the path.
    dir: DVec3,
    /// It had a way of its own (kept when it is moved).
    own_dir: bool,
    /// The pointer when the arrow was taken.
    press: DVec2,
    grid: Grid,
    /// Ctrl (off the grid) and Shift (finer) held now.
    free: bool,
    fine: bool,
    /// A Bézier handle's tip dragged instead (`Some(true)`: the one out, toward the next knot):
    /// it sets the way and that side's weight, on the plane through the point facing `normal`.
    handle: Option<bool>,
    normal: DVec3,
    /// The weights (in, out) as they are now, and each side's handle length per unit weight.
    w: (f64, f64),
    per_w: (f64, f64),
}

/// The point carrying the handles, as it is now.
struct Focused {
    grip: Grip,
    helper: CurveHelper,
    /// The way the path runs through it (model space), and whether that is its own.
    dir: DVec3,
    own: bool,
    /// Its handles' weights (in, out) and their lengths per unit weight (LDU).
    w: (f64, f64),
    per_w: (f64, f64),
    /// A cable's point: the way the path runs there and its flat side faces (model space).
    twist: Option<(DVec3, DVec3)>,
}

impl Focused {
    /// The handles' tips (in, out), model space.
    fn tips(&self) -> [DVec3; 2] {
        let at = self.grip.at;
        [at - self.dir * self.w.0 * self.per_w.0, at + self.dir * self.w.1 * self.per_w.1]
    }
}

impl AxisLock {
    /// Where the point goes for the pointer at `px`.
    fn at(&self, proj: &Projector, px: DVec2) -> DVec3 {
        let a = DVec3::AXES[self.axis];
        let mut t = along(self.from, a, proj.ray(px)) - along(self.from, a, proj.ray(self.press));
        if self.fine {
            t *= FINE;
        }
        let d = if self.free { a * t } else { self.grid.land(self.from, a * t, Some(a)) };
        self.from + d
    }

    /// How far it is turned (degrees) for the pointer at `px`: the angle the pointer went round
    /// the point in the ring's own plane, so the ring turns 1:1 with it (seen edge on, by its
    /// sideways travel).
    fn degrees(&self, proj: &Projector, px: DVec2) -> f64 {
        let a = self.about;
        // Where the pointer's ray meets the ring's plane, from the point.
        let hit = |q: DVec2| {
            let (o, d) = proj.ray(q);
            let den = d.dot(a);
            (den.abs() > 0.15).then(|| o + d * ((self.from - o).dot(a) / den) - self.from).filter(|v| v.length() > 1e-6)
        };
        let mut rad = match (hit(self.press), hit(px)) {
            (Some(v0), Some(v1)) => v0.cross(v1).dot(a).atan2(v0.dot(v1)),
            _ => (px.x - self.press.x) / EDGE_ON_PX,
        };
        if self.fine {
            rad *= FINE;
        }
        if self.free { rad.to_degrees() } else { self.grid.land_turn(rad.to_degrees()) }
    }

    /// Where it goes and the way the path runs through it, for the pointer at `px`.
    fn goal(&mut self, proj: &Projector, px: DVec2) -> Goal {
        if let Some(out) = self.handle {
            // The tip where the pointer's ray meets the plane through the point facing the camera.
            let (o, d) = proj.ray(px);
            let den = d.dot(self.normal);
            if den.abs() > 1e-6 {
                let v = o + d * ((self.from - o).dot(self.normal) / den) - self.from;
                let len = v.length();
                if len > 1e-3 {
                    self.dir = if out { v / len } else { -v / len };
                    if out {
                        self.w.1 = (len / self.per_w.1.max(1e-6)).clamp(0.05, 10.0);
                    } else {
                        self.w.0 = (len / self.per_w.0.max(1e-6)).clamp(0.05, 10.0);
                    }
                }
            }
            return Goal::Free { at: self.from, axis: self.dir };
        }
        if let Some((base, _)) = self.twist {
            self.twist = Some((base, self.degrees(proj, px)));
            return Goal::Free { at: self.from, axis: if self.own_dir { self.dir } else { DVec3::ZERO } };
        }
        if self.turn {
            let r = DQuat::from_axis_angle(DVec3::AXES[self.axis], self.degrees(proj, px).to_radians());
            Goal::Free { at: self.from, axis: (r * self.dir).normalize_or_zero() }
        } else {
            Goal::Free { at: self.at(proj, px), axis: if self.own_dir { self.dir } else { DVec3::ZERO } }
        }
    }
}

/// How far along the line through `from` with unit direction `a` its point nearest the ray is.
fn along(from: DVec3, a: DVec3, (o, d): (DVec3, DVec3)) -> f64 {
    let w = o - from;
    let (b, dd, e) = (a.dot(d), a.dot(w), d.dot(w));
    let den = 1.0 - b * b;
    if den.abs() < 1e-9 { 0.0 } else { (dd - b * e) / den }
}

/// Where the dragged end is going.
#[derive(Debug, Clone)]
enum Goal {
    /// Into a connector of instance `inst`; a cable's plug onto a socket also has the plug's top
    /// (`up`, model space).
    Part { inst: usize, target: EndTarget, up: Option<DVec3> },
    /// Free, at a point facing a way (model space).
    Free { at: DVec3, axis: DVec3 },
    /// A PF device's plug onto a socket of instance `inst` (model space: its wire exit, way out
    /// and top) through an extension wire: the socket is 9V (an adapter), or its own wire doesn't
    /// reach ([`crate::curve_ui::chain`]).
    Chain { inst: usize, point: DVec3, axis: DVec3, up: DVec3, nine_v: bool },
}

/// An end being dragged.
#[derive(Debug, Clone)]
pub struct EndDrag {
    grip: Grip,
    helper: CurveHelper,
    /// Every top-level part of the main file but the curve's own, to snap onto.
    world: SnapWorld,
    /// The curve's member instance, and the slot drawing it.
    slot: SlotId,
    /// The other end's point and the plane a free end moves on (through where it was, facing the
    /// camera when picked up).
    toward: DVec3,
    plane: (DVec3, DVec3),
    /// From the pointer to the end on screen when it was picked up: the end keeps it, so a part
    /// grabbed by its body does not jump its end to the pointer.
    offset: DVec2,
    /// The way out of the end (model space): kept from when it was picked up, turned by the arrow
    /// keys.
    axis: DVec3,
    /// The pointer when it last moved (a key turns the end where it is).
    last: DVec2,
    goal: Option<Goal>,
    /// Why the shape is not shown (it can't reach, say).
    pub problem: Option<String>,
    shown: bool,
    /// A new point (N): it follows the pointer with no button held, and a click puts it down.
    pub sticky: bool,
    /// Moved by an arrow: along one axis only.
    lock: Option<AxisLock>,
    /// The arrow keys turned the end: in a hole it leaves by the way it points, not the side it
    /// bends least from.
    turned: bool,
    /// A fixed-length part made another length to reach the hole (its part and length).
    resized: Option<(String, f64)>,
}

impl EndDrag {
    /// What the banner says.
    pub fn banner(&self) -> String {
        if let Some(l) = self.lock.as_ref().filter(|l| l.handle.is_some()) {
            let (side, w) = if l.handle == Some(true) { ("out", l.w.1) } else { ("in", l.w.0) };
            return match &self.problem {
                Some(p) => format!("Handle {side}: {p} · Esc: put it back"),
                None => format!("Handle {side} ×{w:.2} · the way the path runs through the point · let go to keep it · Esc: put it back"),
            };
        }
        if let Some((_, deg)) = self.lock.as_ref().and_then(|l| l.twist) {
            let what = format!("Cable twisted {deg:+.1}° at the point");
            return match &self.problem {
                Some(p) => format!("{what}: {p} · Esc: put it back"),
                None => format!(
                    "{what} · the flat side faces the new way there, the cable rolling evenly to it · Ctrl: off the grid · Shift: finer · let go to keep it · Esc: put it back"
                ),
            };
        }
        if let Some(l) = &self.lock {
            let axis = ["X", "Y", "Z"][l.axis];
            let grid = if l.free { "off the grid".to_string() } else { format!("grid {}", l.grid.label()) };
            let what = match (&self.goal, l.turn) {
                (Some(Goal::Free { axis: d, .. }), true) => {
                    // The signed angle from the way it ran to the way it runs, about the axis.
                    let a = DVec3::AXES[l.axis];
                    let deg = l.dir.cross(*d).dot(a).atan2(l.dir.dot(*d)).to_degrees();
                    format!("Point turned about {axis} {deg:+.1}°")
                }
                (Some(Goal::Free { at, .. }), false) => format!("Point along {axis} {:+.1} LDU", (*at - l.from)[l.axis]),
                _ => format!("Point along {axis}"),
            };
            return match &self.problem {
                Some(p) => format!("{what}: {p} · Esc: put it back"),
                None => format!("{what} · {grid} · Ctrl: off the grid · Shift: finer · let go to keep it · Esc: put it back"),
            };
        }
        if self.grip.guide.is_some() {
            let what = match &self.goal {
                Some(Goal::Part { .. }) => "Point held in the hole or clip",
                Some(Goal::Free { .. } | Goal::Chain { .. }) | None => "Free point",
            };
            let (keep, back) =
                if self.sticky { ("click to put it down", "Esc: no point") } else { ("let go to keep it", "Esc: put it back") };
            return match &self.problem {
                Some(p) => format!("{what}: {p} · {back}"),
                None => format!("{what} · {keep} · {back}"),
            };
        }
        let what = match &self.goal {
            Some(Goal::Chain { nine_v: true, .. }) => {
                "Onto the 9V socket through an adapter (a PF extension wire, its 9V end on the socket)"
            }
            Some(Goal::Chain { .. }) => "Too far for the device's own wire: an extension wire goes between",
            Some(Goal::Part { up: Some(_), .. }) => "Plugged onto the socket",
            Some(Goal::Part { target, .. }) if target.keyed => "Into a keyed hole",
            Some(Goal::Part { .. }) if self.helper.family.transmits => "Its round tip into the hole",
            Some(Goal::Part { .. }) => "Into the hole",
            Some(Goal::Free { .. }) | None => "Free end",
        };
        // A flexible axle made another length to reach.
        let what = match (&self.resized, &self.goal) {
            (Some((part, l)), Some(Goal::Part { .. })) => format!("{what}, as a {:.0}-stud axle ({part}) to reach", l / 20.0),
            _ => what.to_string(),
        };
        match &self.problem {
            Some(p) => format!("{what}: {p} · Esc: put it back"),
            None => format!("{what} · arrows: turn the end · let go to keep it · Esc: put it back"),
        }
    }
}

/// A flexible axle offered to snap onto while parts are placed: its path (model space) and its
/// connectors' targets in the snap world, one a slide step long each way along it.
#[derive(Debug, Clone)]
pub struct AxleRun {
    pub path: kb_editor::curve::CurvePath,
    pub targets: std::ops::Range<u32>,
}

/// How long each of a flexible axle's snap connectors is (LDU): a slide step.
const AXLE_STEP: f64 = 10.0;

/// The pose `pose` of a moving set snapped by its connector `port` (anchor frame) onto a flexible
/// axle's connector, set true to the bent path: the connector's middle on the path where it is
/// nearest, its axis along the path there, turned no more than that takes.
pub fn onto_axle(path: &kb_editor::curve::CurvePath, port: &kb_editor::snap::Port, pose: DAffine3) -> DAffine3 {
    let m = pose.transform_point3(port.middle());
    let a = (pose.matrix3 * port.axis).normalize_or_zero();
    let f = kb_sim::flex_riders::rider_frame(path, kb_sim::flex_riders::nearest_s(path, m));
    let t = f.matrix3.x_axis;
    let a = if a.dot(t) < 0.0 { -a } else { a };
    let turn = DQuat::from_rotation_arc(a, t);
    DAffine3::from_translation(f.translation) * DAffine3::from_quat(turn) * DAffine3::from_translation(-m) * pose
}

impl ModelView {
    /// Adds the main file's flexible axles to `world` as connectors along their bent paths (a
    /// cross axle between round tips), so a gear snaps onto one anywhere along it. Not those that
    /// move with the set (`except`: its instances, or the parts an axle's ends sit in).
    pub(super) fn add_axle_ports(&self, world: &mut SnapWorld, except: &BTreeSet<usize>) -> Vec<AxleRun> {
        use kb_editor::snap::{Port, PortKind};
        use kb_partdata::{SecKind, Section};
        let doc = self.model.editor.doc();
        let scene = &self.model.loaded.scene;
        let moving: BTreeSet<kb_editor::At> = except.iter().filter_map(|&i| scene.instances.get(i)).map(|i| i.origin).collect();
        let mut out = Vec::new();
        for (_, h) in self.curve_blocks() {
            if !h.family.transmits {
                continue;
            }
            let Some(member) = self.member_instance(&h.curve.file).filter(|m| !except.contains(m)) else { continue };
            if h.curve.anchors().iter().filter_map(|id| helpers::find_id(doc, 0, 0, id)).any(|at| moving.contains(&at)) {
                continue;
            }
            let Ok(poses) = helpers::anchor_poses(doc, 0, 0, &h) else { continue };
            let Ok(path) = h.curve.layout(&h.family, &poses) else { continue };
            let tip = kb_sim::flex_riders::tip_length(&h.family);
            let first = world.len() as u32;
            let n = (path.length / AXLE_STEP).ceil() as usize;
            for k in 0..n {
                let (s0, s1) = (k as f64 * AXLE_STEP, ((k + 1) as f64 * AXLE_STEP).min(path.length));
                if s1 - s0 < 1.0 {
                    continue;
                }
                let mid = 0.5 * (s0 + s1);
                let f = kb_sim::flex_riders::rider_frame(&path, mid);
                let kind = if mid < tip || mid > path.length - tip { SecKind::Round } else { SecKind::Axle };
                let port = Port {
                    origin: f.translation - f.matrix3.x_axis * (0.5 * (s1 - s0)),
                    axis: f.matrix3.x_axis,
                    kind: PortKind::Male { sections: vec![Section { kind, radius: h.family.radius, length: s1 - s0 }] },
                    group: None,
                };
                world.add_port(member as u32, port, f.matrix3);
            }
            out.push(AxleRun { path, targets: first..world.len() as u32 });
        }
        out
    }

    /// The flexible parts of the main file as helper blocks with their curves.
    fn curve_blocks(&self) -> Vec<(helpers::Block, CurveHelper)> {
        let Some(cat) = self.model.flex.as_deref() else { return Vec::new() };
        let doc = self.model.editor.doc();
        helpers::blocks(doc, 0, 0)
            .into_iter()
            .filter(|b| b.word.eq_ignore_ascii_case(kb_editor::curve::WORD) && b.intact(doc))
            .filter_map(|b| {
                let h = CurveHelper::new(Curve::parse(&b.intent(doc))?, cat)?.with_meshes(self.model.piece_meshes.clone());
                Some((b, h))
            })
            .collect()
    }

    /// Where the cables' plugs sit now (model space), but end `end` of cable `id`: those sockets
    /// are taken.
    fn plugs_in_use(&self, id: &str, end: usize) -> Vec<DVec3> {
        let doc = self.model.editor.doc();
        let mut out = Vec::new();
        for (b, h) in self.curve_blocks() {
            if !matches!(h.family.fit, kb_partdata::flex::EndFit::Plug(_)) {
                continue;
            }
            let Ok(poses) = helpers::anchor_poses(doc, 0, 0, &h) else { continue };
            let mut it = poses.iter();
            for (k, e) in h.curve.ends.iter().enumerate() {
                let x = if e.on.is_some() { it.next().copied().unwrap_or(DAffine3::IDENTITY) } else { DAffine3::IDENTITY };
                if b.id.as_deref() == Some(id) && k == end {
                    continue;
                }
                out.push(x.transform_point3(e.at));
            }
        }
        out
    }

    /// The top-level instance drawing a curve's member.
    fn member_instance(&self, file: &str) -> Option<usize> {
        let scene = &self.model.loaded.scene;
        scene.instances.iter().position(|i| {
            i.parent.is_none()
                && match i.mesh {
                    MeshKey::Doc { doc, file: f } => {
                        scene.docs[doc as usize].files[f as usize].name.as_ref().is_some_and(|n| n.to_string().eq_ignore_ascii_case(file))
                    }
                    _ => false,
                }
        })
    }

    /// The selected flexible part (its member selected; the first if several), by its helper
    /// id, in Build with nothing else going on.
    pub fn selected_curve(&self) -> Option<(String, CurveHelper)> {
        if !self.build || self.placing.is_some() || self.transform.is_some() || self.curve.is_some() || self.end_dragging() {
            return None;
        }
        self.curve_blocks().into_iter().find_map(|(b, h)| {
            let k = self.member_instance(&h.curve.file)?;
            self.selection.contains(&k).then(|| (b.id.clone().unwrap_or_default().to_string(), h))
        })
    }

    /// Selects flexible part `id` (its member), as after an edit that drew it anew.
    pub fn select_curve(&mut self, renderer: &mut Renderer, id: &str) {
        let Some((_, h)) = self.curve_blocks().into_iter().find(|(b, _)| b.id.as_deref() == Some(id)) else { return };
        if let Some(k) = self.member_instance(&h.curve.file) {
            self.set_selection(renderer, BTreeSet::from([k]), Some(k));
        }
    }

    /// The ends of the selected flexible parts (in Build, with nothing else going on).
    pub fn curve_grips(&self) -> Vec<Grip> {
        if !self.build || self.placing.is_some() || self.transform.is_some() || self.curve.is_some() || self.end_dragging() {
            return Vec::new();
        }
        let doc = self.model.editor.doc();
        let mut out = Vec::new();
        for (b, h) in self.curve_blocks() {
            let Some(k) = self.member_instance(&h.curve.file) else { continue };
            let edited = b.id.is_some() && b.id.as_deref() == self.point_edit.as_deref();
            if !self.selection.contains(&k) && !edited {
                continue;
            }
            let Ok(poses) = helpers::anchor_poses(doc, 0, 0, &h) else { continue };
            let mut it = poses.iter();
            // A cable's ends with a plug drag to another socket; a lead's end at its device stays.
            let plugs = matches!(h.family.fit, kb_partdata::flex::EndFit::Plug(_));
            let has_plug = |end: usize| if end == 0 { !h.family.start.is_empty() } else { !h.family.end.is_empty() };
            for (end, e) in h.curve.ends.iter().enumerate().filter(|(end, _)| !plugs || has_plug(*end)) {
                let x = if e.on.is_some() { it.next().copied().unwrap_or(DAffine3::IDENTITY) } else { DAffine3::IDENTITY };
                let Some(id) = b.id.clone() else { continue };
                out.push(Grip {
                    id: id.to_string(),
                    end,
                    at: x.transform_point3(e.at),
                    linked: e.on.is_some(),
                    shock: false,
                    ujoint: false,
                    guide: None,
                });
            }
            let Some(id) = b.id.clone() else { continue };
            if !edited {
                continue;
            }
            for (i, (g, x)) in h.curve.guides.iter().zip(guide_poses(&h, &poses)).enumerate() {
                if let Guide::Point { on, at, .. } = g {
                    out.push(Grip {
                        id: id.to_string(),
                        end: 0,
                        at: x.transform_point3(*at),
                        linked: on.is_some(),
                        shock: false,
                        ujoint: false,
                        guide: Some(i),
                    });
                }
            }
        }
        out
    }

    /// Every grip to drag: the selected flexible parts' ends and the selected shock's.
    pub fn grips(&self) -> Vec<Grip> {
        let mut out = self.curve_grips();
        out.extend(crate::shock_ui::grips(self));
        out.extend(crate::ujoint_ui::grips(self));
        out
    }

    /// Whether an end (a flexible part's or a shock's) is being dragged.
    pub fn end_dragging(&self) -> bool {
        self.curve_end.is_some() || self.shock_end.is_some() || self.ujoint_end.is_some()
    }

    /// What the banner says while an end is dragged.
    pub fn end_banner(&self) -> Option<String> {
        self.curve_end
            .as_ref()
            .map(EndDrag::banner)
            .or_else(|| self.shock_end.as_ref().map(crate::shock_ui::ShockDrag::banner))
            .or_else(|| self.ujoint_end.as_ref().map(crate::ujoint_ui::UDrag::banner))
    }

    /// The holes to ring while a shock's or a universal joint's end is dragged.
    pub fn end_rings(&self) -> Vec<(DVec3, crate::shock_ui::Ring)> {
        let shock = self.shock_end.as_ref().map(crate::shock_ui::ShockDrag::targets);
        shock.or_else(|| self.ujoint_end.as_ref().map(crate::ujoint_ui::UDrag::targets)).unwrap_or_default()
    }

    /// A flexible part pressed at `px` (instance `inst`, its member): the end on the half of its
    /// path nearer the press, to drag. The part is selected (its grips show). `None` when `inst`
    /// is no flexible part.
    pub fn curve_end_at(&mut self, inst: usize, proj: &Projector, px: DVec2) -> Option<Grip> {
        let (b, h) = self.curve_blocks().into_iter().find(|(_, h)| self.member_instance(&h.curve.file) == Some(inst))?;
        let poses = helpers::anchor_poses(self.model.editor.doc(), 0, 0, &h).ok()?;
        // The path sample nearest the press on screen, and how far along it is.
        let path = h.curve.layout(&h.family, &poses).ok();
        let end = match &path {
            Some(path) => {
                let pts = path.points();
                let nearest = pts
                    .iter()
                    .enumerate()
                    .filter_map(|(k, p)| Some((k, proj.screen(*p)?.distance(px))))
                    .min_by(|a, b| a.1.total_cmp(&b.1))
                    .map_or(0, |(k, _)| k);
                usize::from(nearest * 2 >= pts.len())
            }
            None => 0,
        };
        self.selection = BTreeSet::from([inst]);
        let mut it = poses.iter();
        let grips: Vec<Grip> = h
            .curve
            .ends
            .iter()
            .enumerate()
            .map(|(k, e)| {
                let x = if e.on.is_some() { it.next().copied().unwrap_or(DAffine3::IDENTITY) } else { DAffine3::IDENTITY };
                Grip {
                    id: b.id.clone().unwrap_or_default().to_string(),
                    end: k,
                    at: x.transform_point3(e.at),
                    linked: e.on.is_some(),
                    shock: false,
                    ujoint: false,
                    guide: None,
                }
            })
            .collect();
        grips.into_iter().nth(end)
    }

    /// Starts dragging grip `g`'s end, picked up with the pointer at `press`.
    #[allow(clippy::too_many_arguments)]
    pub fn start_end_drag(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &kb_partdata::PartDataStore,
        g: &Grip,
        proj: &Projector,
        press: DVec2,
    ) -> bool {
        if g.shock {
            return crate::shock_ui::start_drag(self, renderer, lib, cache, g, proj, press);
        }
        if g.ujoint {
            return crate::ujoint_ui::start_drag(self, g, proj, press);
        }
        self.model.ensure_piece_meshes(lib);
        let Some((_, helper)) = self.curve_blocks().into_iter().find(|(b, _)| b.id.as_deref() == Some(g.id.as_str())) else { return false };
        self.start_drag_of(lib, store, helper, g, proj, press, false)
    }

    /// Starts dragging grip `g` of `helper` (as the file has it, or with a new point in it).
    #[allow(clippy::too_many_arguments)]
    fn start_drag_of(
        &mut self,
        lib: &Arc<Library>,
        store: &kb_partdata::PartDataStore,
        helper: CurveHelper,
        g: &Grip,
        proj: &Projector,
        press: DVec2,
        sticky: bool,
    ) -> bool {
        let Some(member) = self.member_instance(&helper.curve.file) else { return false };
        // Parts placed in the main file itself can hold an end (an id is written on them).
        let except: BTreeSet<usize> = (0..self.model.loaded.scene.instances.len())
            .filter(|&i| {
                let inst = &self.model.loaded.scene.instances[i];
                i == member || inst.parent.is_some() || (inst.origin.0, inst.origin.1) != (0, 0)
            })
            .collect();
        let world = self.snap_world(lib, store, &except);
        let ends = self.curve_ends_now(&helper);
        let (toward, axis) = match g.guide {
            // A guide point: aimed from the knot before it to the one after.
            Some(i) => {
                let (before, after) = self.knots_around(&helper, i);
                (after, (after - before).normalize_or_zero())
            }
            None => (ends.get(1 - g.end).map_or(g.at, |e| e.0), ends.get(g.end).map_or(DVec3::NEG_Y, |e| e.1)),
        };
        self.curve_end = Some(EndDrag {
            grip: g.clone(),
            helper,
            world,
            slot: self.slot_of(member),
            toward,
            // The free plane faces the camera.
            plane: (g.at, proj.ray(press).1.normalize_or_zero()),
            offset: proj.screen(g.at).map_or(DVec2::ZERO, |s| s - press),
            axis,
            last: press,
            goal: None,
            problem: None,
            shown: false,
            sticky,
            lock: None,
            turned: false,
            resized: None,
        });
        if g.guide.is_some() {
            self.point_focus = g.guide;
        }
        true
    }

    /// Where the point carrying the Move arrows is (model space), while points are edited and
    /// nothing is held.
    pub fn point_arrows_at(&self) -> Option<DVec3> {
        let k = self.point_focus?;
        self.edited_curve()?;
        self.curve_grips().into_iter().find(|g| g.guide == Some(k)).map(|g| g.at)
    }

    /// The pointer at `press` took arrow (or ring) `axis` of the point carrying them: it moves
    /// along (or turns about) that axis only, on `grid`.
    pub fn start_point_axis(
        &mut self,
        lib: &Arc<Library>,
        store: &kb_partdata::PartDataStore,
        axis: usize,
        grid: &Grid,
        proj: &Projector,
        press: DVec2,
    ) -> bool {
        self.start_point_lock(lib, store, axis, None, grid, proj, press)
    }

    /// The pointer at `press` took handle tip `out` (the one toward the next knot) of the point
    /// carrying the handles.
    pub fn start_point_handle(
        &mut self,
        lib: &Arc<Library>,
        store: &kb_partdata::PartDataStore,
        out: bool,
        proj: &Projector,
        press: DVec2,
    ) -> bool {
        self.start_point_lock(lib, store, 0, Some(out), &Grid::default(), proj, press)
    }

    /// A cable's point carrying the handles: where its twist ring is, and the way the path runs
    /// through it (the ring's axis), model space.
    pub fn point_twist_ring(&self) -> Option<(DVec3, DVec3)> {
        self.point_arrows_at()?;
        let f = self.focused()?;
        Some((f.grip.at, f.twist?.0))
    }

    /// The tips of the handles of the point carrying them (in, out), model space.
    pub fn point_handle_tips(&self) -> Option<[DVec3; 2]> {
        self.point_arrows_at()?;
        Some(self.focused()?.tips())
    }

    /// The point carrying the handles, as the file has it.
    fn focused(&self) -> Option<Focused> {
        let k = self.point_focus?;
        let (id, helper) = self.edited_curve()?;
        let grip = self.curve_grips().into_iter().find(|g| g.guide == Some(k) && g.id == id)?;
        let Guide::Point { dir, w_in, w_out, .. } = helper.curve.guides.get(k)? else { return None };
        // The way the path runs through it: its own (in its part's frame when it is in one), else
        // from the knot before it to the one after.
        let poses = helpers::anchor_poses(self.model.editor.doc(), 0, 0, &helper).ok()?;
        let own = dir.zip(guide_poses(&helper, &poses).get(k).copied()).map(|(d, x)| (x.matrix3 * d).normalize_or_zero());
        let (mut before, mut after) = self.knots_around(&helper, k);
        // Next to an end, the knot is where its straight run ends.
        let ends = self.curve_ends_now(&helper);
        let run = helper.family.straight_end - helper.family.seat;
        if k == 0
            && let Some(e) = ends.first()
        {
            before = e.0 + e.1 * run;
        }
        if k + 1 == helper.curve.guides.len()
            && let Some(e) = ends.get(1)
        {
            after = e.0 + e.1 * run;
        }
        let dir = own.unwrap_or_else(|| (after - before).normalize_or_zero());
        // A handle is its weight times the path's handle scale times its span's chord.
        let path = helper.curve.layout(&helper.family, &poses).ok();
        let scale = path.as_ref().map_or(0.4, |p| p.handle);
        let per_w = (scale * grip.at.distance(before), scale * grip.at.distance(after));
        let (w, own) = ((*w_in, *w_out), own.is_some());
        let twist = path.filter(|_| helper.family.twist).map(|p| {
            let f = p.frame(p.nearest(grip.at));
            (f.matrix3.x_axis, f.matrix3.y_axis)
        });
        Some(Focused { grip, helper, dir, own, w, per_w, twist })
    }

    /// Starts moving (arrow `axis`), turning (ring `axis`, with `point_turn`) or reshaping
    /// (handle tip `handle`) the point carrying the handles.
    #[allow(clippy::too_many_arguments)]
    fn start_point_lock(
        &mut self,
        lib: &Arc<Library>,
        store: &kb_partdata::PartDataStore,
        axis: usize,
        handle: Option<bool>,
        grid: &Grid,
        proj: &Projector,
        press: DVec2,
    ) -> bool {
        self.model.ensure_piece_meshes(lib);
        let Some(f) = self.focused() else { return false };
        let normal = proj.ray(press).1.normalize_or_zero();
        if !self.start_drag_of(lib, store, f.helper, &f.grip, proj, press, false) {
            return false;
        }
        // Axis 3: a cable point's twist ring, about the way the path runs there.
        let twist = (axis == TWIST_AXIS && handle.is_none()).then_some(f.twist).flatten();
        if axis == TWIST_AXIS && twist.is_none() {
            return false;
        }
        if let Some(d) = &mut self.curve_end {
            d.lock = Some(AxisLock {
                axis,
                about: twist.map_or(DVec3::AXES[axis.min(2)], |t| t.0),
                twist: twist.map(|t| (t.1, 0.0)),
                turn: self.point_turn && handle.is_none(),
                from: f.grip.at,
                dir: f.dir,
                own_dir: f.own,
                press,
                grid: grid.clone(),
                free: false,
                fine: false,
                handle,
                normal,
                w: f.w,
                per_w: f.per_w,
            });
        }
        true
    }

    /// Delete while a point carries the handles: it is taken away (one undo step). `None` when
    /// no point does.
    pub fn delete_focused_point(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
    ) -> Option<Result<String, String>> {
        let k = self.point_focus?;
        self.point_arrows_at()?;
        let (id, h) = self.edited_curve()?;
        let mut curve = h.curve.clone();
        curve.guides.remove(k);
        self.point_focus = None;
        Some(self.write_points(renderer, lib, cache, store, &id, &h, curve, "Remove point", "Point taken away."))
    }

    /// Ctrl and Shift held now, for a point moved by an arrow.
    pub fn set_point_keys(&mut self, free: bool, fine: bool) {
        if let Some(l) = self.curve_end.as_mut().and_then(|d| d.lock.as_mut()) {
            (l.free, l.fine) = (free, fine);
        }
    }

    /// Whether a new point follows the pointer (N), put down by a click.
    pub fn point_sticky(&self) -> bool {
        self.curve_end.as_ref().is_some_and(|d| d.sticky)
    }

    /// The flexible part whose points are being edited, as the file has it.
    fn edited_curve(&self) -> Option<(String, CurveHelper)> {
        let id = self.point_edit.as_deref()?;
        if !self.build || self.placing.is_some() || self.transform.is_some() || self.curve.is_some() || self.end_dragging() {
            return None;
        }
        self.curve_blocks().into_iter().find(|(b, _)| b.id.as_deref() == Some(id)).map(|(_, h)| (id.to_string(), h))
    }

    /// *Edit hose* / *Edit tube* on the selected flexible part: its points show and can be added
    /// (`Some` its id), or editing ends (`None`).
    pub fn set_point_edit(&mut self, on: bool) -> Option<String> {
        self.point_edit = if on { self.selected_curve().map(|(id, _)| id) } else { None };
        self.point_focus = None;
        self.point_edit.clone()
    }

    /// Each frame: a flexible part selected on its own opens its points for editing (its ends and
    /// points are what move it, never the whole part), and selecting anything else closes them.
    /// Only when the selection changed, so Enter or Esc closing them sticks.
    pub fn points_follow_selection(&mut self) {
        if self.selection == self.points_seen {
            return;
        }
        self.points_seen = self.selection.clone();
        if let Some(id) = &self.point_edit {
            let member = self
                .curve_blocks()
                .into_iter()
                .find(|(b, _)| b.id.as_deref() == Some(id.as_str()))
                .and_then(|(_, h)| self.member_instance(&h.curve.file));
            if member.is_none_or(|k| !self.selection.contains(&k)) {
                self.set_point_edit(false);
            }
        }
        if self.point_edit.is_none() && self.selection.len() == 1 && self.selected_curve().is_some() {
            self.set_point_edit(true);
        }
    }

    /// The selected flexible part's word for its edit action (`tube`, `hose`, `flexible axle`).
    pub fn selected_curve_word(&self) -> Option<&'static str> {
        self.selected_curve().map(|(_, h)| kind_word(&h))
    }

    /// What the banner says while points are being edited (and nothing is held).
    pub fn point_edit_banner(&self) -> Option<String> {
        let id = self.point_edit.as_deref().filter(|_| !self.end_dragging())?;
        let h = self.curve_blocks().into_iter().find(|(b, _)| b.id.as_deref() == Some(id)).map(|(_, h)| h);
        let what = h.as_ref().map_or("hose", kind_word);
        let twist = if h.is_some_and(|h| h.family.twist) { ", its orange ring twists the cable there" } else { "" };
        Some(format!(
            "Editing the {what}'s points · double-click it, or N with the pointer over it, to add one · drag a point into a hole or clip · the clicked point's arrows move it, R gives rings to turn it (G arrows), its square tips shape the bend{twist} · Delete or double-click a point to take it away · Enter or Esc: done"
        ))
    }

    /// N while editing points: a new point on the part where its path passes nearest `px`,
    /// following the pointer; a click puts it down (into a hole or clip near it, or free), Esc
    /// leaves the part as it was. False when no part's points are being edited.
    pub fn start_new_point(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        store: &kb_partdata::PartDataStore,
        proj: &Projector,
        px: DVec2,
    ) -> bool {
        self.model.ensure_piece_meshes(lib);
        let Some((id, h)) = self.edited_curve() else { return false };
        let Ok(poses) = helpers::anchor_poses(self.model.editor.doc(), 0, 0, &h) else { return false };
        let Ok(path) = h.curve.layout(&h.family, &poses) else { return false };
        let pts = path.points();
        let Some((k, _)) =
            pts.iter().enumerate().filter_map(|(k, p)| Some((k, proj.screen(*p)?.distance(px)))).min_by(|a, b| a.1.total_cmp(&b.1))
        else {
            return false;
        };
        let k = k.clamp(1, pts.len().saturating_sub(2).max(1));
        let at = insert_index(&h.curve, &poses, pts, k);
        let mut helper = h;
        helper.curve.guides.insert(at, Guide::Point { on: None, at: pts[k], dir: None, w_in: 1.0, w_out: 1.0, up: None });
        let g = Grip { id, end: 0, at: pts[k], linked: false, shock: false, ujoint: false, guide: Some(at) };
        let press = proj.screen(pts[k]).unwrap_or(px);
        if !self.start_drag_of(lib, store, helper, &g, proj, press, true) {
            return false;
        }
        // It sits under the pointer from now on.
        if let Some(d) = &mut self.curve_end {
            d.offset = DVec2::ZERO;
        }
        self.end_drag_to(renderer, lib, proj, px);
        true
    }

    /// Both ends of a curve as it is now: each one's point and way out (model space).
    fn curve_ends_now(&self, h: &CurveHelper) -> Vec<(DVec3, DVec3)> {
        let Ok(poses) = helpers::anchor_poses(self.model.editor.doc(), 0, 0, h) else { return Vec::new() };
        let mut it = poses.iter();
        h.curve
            .ends
            .iter()
            .map(|e| {
                let x = if e.on.is_some() { it.next().copied().unwrap_or(DAffine3::IDENTITY) } else { DAffine3::IDENTITY };
                (x.transform_point3(e.at), (x.matrix3 * e.axis).normalize_or_zero())
            })
            .collect()
    }

    /// The knots either side of guide `i` (model space): the ends' points and the other guides'.
    fn knots_around(&self, h: &CurveHelper, i: usize) -> (DVec3, DVec3) {
        let ends = self.curve_ends_now(h);
        let doc = self.model.editor.doc();
        let poses = helpers::anchor_poses(doc, 0, 0, h).unwrap_or_default();
        let gx = guide_poses(h, &poses);
        let at = |k: usize| match &h.curve.guides[k] {
            Guide::Point { at, .. } | Guide::Circle { at, .. } => gx.get(k).copied().unwrap_or(DAffine3::IDENTITY).transform_point3(*at),
        };
        let a = ends.first().map_or(DVec3::ZERO, |e| e.0);
        let b = ends.get(1).map_or(DVec3::ZERO, |e| e.0);
        let before = if i == 0 { a } else { at(i - 1) };
        let after = if i + 1 >= h.curve.guides.len() { b } else { at(i + 1) };
        (before, after)
    }

    /// The curve with the dragged end at `goal`, and its anchors' poses.
    fn moved_curve(&self, d: &EndDrag, goal: &Goal) -> Option<(Curve, Vec<DAffine3>)> {
        if let Some(i) = d.grip.guide {
            return self.moved_guide(d, i, goal);
        }
        let mut c = d.helper.curve.clone();
        if let (Some((part, l)), Goal::Part { .. }) = (&d.resized, goal) {
            c.part = part.as_str().into();
            c.size = kb_editor::curve::Size::Length(*l);
        }
        let old = &c.ends[d.grip.end];
        c.ends[d.grip.end] = match goal {
            Goal::Part { inst, target, up } => {
                let x = self.model.loaded.scene.instances[*inst].xform;
                let inv = x.inverse();
                // A placeholder id until it is written: the pose comes from `inst` below.
                CurveEnd {
                    on: Some("?".into()),
                    at: inv.transform_point3(target.point),
                    axis: (inv.matrix3 * target.axis).normalize_or_zero(),
                    hole: if target.keyed { Hole::Axle } else { Hole::Round },
                    w: old.w,
                    up: up.map(|u| (inv.matrix3 * u).normalize_or_zero()),
                }
            }
            Goal::Free { at, axis } => CurveEnd { on: None, at: *at, axis: *axis, hole: Hole::Round, w: old.w, up: None },
            Goal::Chain { .. } => return None,
        };
        // The anchors' poses, the dragged end's from where it goes.
        let doc = self.model.editor.doc();
        let mut poses = Vec::new();
        for (k, e) in c.ends.iter().enumerate() {
            if e.on.is_none() {
                continue;
            }
            if k == d.grip.end {
                let Goal::Part { inst, .. } = goal else { return None };
                poses.push(self.model.loaded.scene.instances[*inst].xform);
            } else {
                let at = helpers::find_id(doc, 0, 0, e.on.as_ref()?)?;
                poses.push(kb_editor::lines::transform(doc, at).ok()?);
            }
        }
        for g in &c.guides {
            if let Some(id) = g.on() {
                let at = helpers::find_id(doc, 0, 0, id)?;
                poses.push(kb_editor::lines::transform(doc, at).ok()?);
            }
        }
        Some((c, poses))
    }

    /// The curve with guide point `i` at `goal`, and its anchors' poses.
    fn moved_guide(&self, d: &EndDrag, i: usize, goal: &Goal) -> Option<(Curve, Vec<DAffine3>)> {
        let mut c = d.helper.curve.clone();
        let Guide::Point { w_in, w_out, up, on, .. } = c.guides.get(i)?.clone() else { return None };
        // Its up in the file frame, as it was (the twist ring sets it anew).
        let poses_now = helpers::anchor_poses(self.model.editor.doc(), 0, 0, &d.helper).ok()?;
        let was = guide_poses(&d.helper, &poses_now).get(i).copied().unwrap_or(DAffine3::IDENTITY);
        let up = match d.lock.as_ref().and_then(|l| l.twist) {
            Some((base, deg)) => Some(DQuat::from_axis_angle(d.lock.as_ref()?.about, deg.to_radians()) * base),
            None => up.map(|u| if on.is_some() { (was.matrix3 * u).normalize_or_zero() } else { u }),
        };
        c.guides[i] = match goal {
            Goal::Part { inst, target, .. } => {
                let inv = self.model.loaded.scene.instances[*inst].xform.inverse();
                Guide::Point {
                    on: Some("?".into()),
                    at: inv.transform_point3(target.point),
                    dir: Some((inv.matrix3 * target.axis).normalize_or_zero()),
                    w_in,
                    w_out,
                    up: up.map(|u| (inv.matrix3 * u).normalize_or_zero()),
                }
            }
            // Moved or turned by its handles: the way it runs (if it has one) is kept; a handle
            // tip sets that side's weight too.
            Goal::Free { at, axis } => {
                let dir = (d.lock.is_some() && *axis != DVec3::ZERO).then_some(*axis);
                let (w_in, w_out) = d.lock.as_ref().filter(|l| l.handle.is_some()).map_or((w_in, w_out), |l| l.w);
                Guide::Point { on: None, at: *at, dir, w_in, w_out, up }
            }
            Goal::Chain { .. } => return None,
        };
        let doc = self.model.editor.doc();
        let mut poses = Vec::new();
        for e in &c.ends {
            if let Some(id) = &e.on {
                poses.push(kb_editor::lines::transform(doc, helpers::find_id(doc, 0, 0, id)?).ok()?);
            }
        }
        for (k, g) in c.guides.iter().enumerate() {
            let Some(id) = g.on() else { continue };
            if k == i {
                let Goal::Part { inst, .. } = goal else { return None };
                poses.push(self.model.loaded.scene.instances[*inst].xform);
            } else {
                poses.push(kb_editor::lines::transform(doc, helpers::find_id(doc, 0, 0, id)?).ok()?);
            }
        }
        Some((c, poses))
    }

    /// Whether the curve reaches with its end at `goal` (cut parts always do, up to the stock).
    fn reaches(&self, d: &EndDrag, goal: &Goal) -> bool {
        let fam = &d.helper.family;
        if let Goal::Chain { .. } = goal {
            return self.chain_for(d, goal).is_some();
        }
        let Some((c, poses)) = self.moved_curve(d, goal) else { return false };
        // A fixed length (a flexible axle, a wire sold in one length) reaches no further.
        match c.size {
            kb_editor::curve::Size::Length(l) => c.reaches(fam, &poses, l),
            _ => c.layout(fam, &poses).is_ok(),
        }
    }

    /// The device's wire being dragged (`d`, a PF lead's plug) and an extension wire to the
    /// socket of a [`Goal::Chain`]; None when it isn't one or no extension wire reaches.
    fn chain_for(&self, d: &EndDrag, goal: &Goal) -> Option<crate::curve_ui::Chain> {
        let Goal::Chain { inst, point, axis, up, nine_v } = goal else { return None };
        let cat = self.model.flex.as_deref()?;
        let ext = cat.get(kb_editor::curve::CurveKind::Cable(kb_partdata::schema::PlugSystem::Pf).family())?.path.as_ref()?;
        let c = &d.helper.curve;
        let dev = &c.ends[0];
        let doc = self.model.editor.doc();
        let dev_x = kb_editor::lines::transform(doc, helpers::find_id(doc, 0, 0, dev.on.as_ref()?)?).ok()?;
        let sock_x = self.model.loaded.scene.instances[*inst].xform;
        let inv = sock_x.inverse();
        let sock = CurveEnd {
            on: None,
            at: inv.transform_point3(*point),
            axis: (inv.matrix3 * *axis).normalize_or_zero(),
            hole: Hole::Round,
            w: 1.0,
            up: Some((inv.matrix3 * *up).normalize_or_zero()),
        };
        let lead = match c.size {
            kb_editor::curve::Size::Length(l) => l,
            kb_editor::curve::Size::Handle(_) => 0.0,
        };
        crate::curve_ui::chain(ext, &d.helper.family, (dev, dev_x, lead), (&sock, sock_x, *nine_v))
    }

    /// The hole (or nozzle, or stud) the dragged end goes into near `px`, nearest first, if it
    /// reaches one. In a hole it leaves by the side it bends least from (unless the arrow keys
    /// turned it), a flexible axle's round tip in a round hole and its cross in a keyed one; a
    /// fixed-length part (a flexible axle) that can't reach the nearest takes the nearest length
    /// that does ([`EndDrag::resized`]).
    fn end_snap(&self, d: &mut EndDrag, proj: &Projector, px: DVec2, fit: kb_partdata::flex::EndFit) -> Option<Goal> {
        use kb_editor::curve::Size;
        let hole = matches!(fit, kb_partdata::flex::EndFit::Hole { .. });
        let fam = d.helper.family.clone();
        let axle = fam.transmits && hole;
        // How far past the hole's middle a round tip goes: its middle there.
        let tip_in = fam.seat - fam.start.first().map_or(0.0, |p| p.s) * 0.5;
        // The lengths to try: its own first, then the others nearest first (a fixed-length part
        // sold in several).
        let own = match d.helper.curve.size {
            Size::Length(l) => Some(l),
            Size::Handle(_) => None,
        };
        let mut lengths: Vec<Option<(String, f64)>> = vec![None];
        if let (Some(l), true) = (own, fam.transmits) {
            let mut others: Vec<(String, f64)> =
                fam.parts.iter().filter(|p| (p.length - l).abs() > 1e-6).map(|p| (p.part.to_string(), p.length)).collect();
            others.sort_by(|a, b| (a.1 - l).abs().total_cmp(&(b.1 - l).abs()));
            lengths.extend(others.into_iter().map(Some));
        }
        let targets = end_targets(&d.world, proj, px, SNAP_PX, fit, d.toward);
        for (k, t) in targets.into_iter().enumerate() {
            let sides: Vec<DVec3> = if !hole {
                vec![t.axis]
            } else if d.turned {
                vec![if t.axis.dot(d.axis) < 0.0 { -t.axis } else { t.axis }]
            } else {
                vec![t.axis, -t.axis]
            };
            for len in &lengths {
                // Other lengths only for the nearest few holes (each try lays the path out).
                if len.is_some() && k >= 3 {
                    break;
                }
                d.resized = len.clone();
                let best = sides
                    .iter()
                    .filter_map(|&axis| {
                        let point = if axle && !t.keyed { t.point + axis * tip_in } else { t.point };
                        let g = Goal::Part { inst: t.part as usize, target: EndTarget { axis, point, ..t.clone() }, up: None };
                        let (c, poses) = self.moved_curve(d, &g)?;
                        let bend = match c.size {
                            Size::Length(l) if !c.reaches(&fam, &poses, l) => return None,
                            _ => bend_of(&c.layout(&fam, &poses).ok()?),
                        };
                        Some((bend, g))
                    })
                    .min_by(|a, b| a.0.total_cmp(&b.0));
                if let Some((_, g)) = best {
                    return Some(g);
                }
            }
        }
        d.resized = None;
        None
    }

    /// The pointer at `px`: the end snaps to a fitting connector near it, or follows it free.
    pub fn end_drag_to(&mut self, renderer: &mut Renderer, lib: &Library, proj: &Projector, px: DVec2) {
        if self.shock_end.is_some() {
            return crate::shock_ui::drag_to(self, renderer, proj, px);
        }
        if self.ujoint_end.is_some() {
            return crate::ujoint_ui::drag_to(self, renderer, proj, px);
        }
        let Some(mut d) = self.curve_end.take() else { return };
        d.last = px;
        if let Some(l) = &mut d.lock {
            // Along or about its axis only, or reshaped by a handle, free of any hole.
            let goal = l.goal(proj, px);
            d.problem = None;
            if !self.reaches(&d, &goal) {
                d.problem = Some("it can't reach there".into());
            }
            d.goal = Some(goal);
            self.show_moved(&mut d, renderer, lib);
            self.curve_end = Some(d);
            return;
        }
        let px = px + d.offset;
        // The end's own fitting (a PF extension wire's 9V end goes on 9V sockets).
        let fit = d.helper.family.fit_at(d.grip.end);
        let way = d.axis;
        // A cable's plug: onto a free socket its end fits near the pointer. A PF device's plug
        // also onto a 9V socket, or a PF one its wire doesn't reach: an extension wire goes
        // between.
        if d.grip.guide.is_none()
            && let kb_partdata::flex::EndFit::Plug(system) = fit
        {
            let body = match d.helper.family.fit {
                kb_partdata::flex::EndFit::Plug(b) => b,
                _ => system,
            };
            let pf_lead = d.helper.curve.family == kb_editor::curve::CurveKind::Lead(kb_partdata::schema::PlugSystem::Pf).family();
            let used = self.plugs_in_use(&d.grip.id, d.grip.end);
            let mut found: Vec<_> = crate::curve_ui::sockets(self, system, body).into_iter().map(|s| (s, false)).collect();
            if pf_lead {
                found.extend(crate::curve_ui::sockets(self, kb_partdata::schema::PlugSystem::NineV, body).into_iter().map(|s| (s, true)));
            }
            // Not onto its own plugs' tops: they move with it.
            let own = self.member_instance(&d.helper.curve.file);
            let mut near: Vec<(f64, Goal)> = found
                .into_iter()
                .filter(|((inst, at, ..), _)| Some(*inst) != own && used.iter().all(|u| u.distance(*at) > 0.5))
                .filter_map(|((inst, point, axis, up), nine_v)| {
                    let dist = proj.screen(point)?.distance(px);
                    let target = EndTarget { part: inst as u32, target: 0, point, axis, keyed: false, px: dist };
                    let goal =
                        if nine_v { Goal::Chain { inst, point, axis, up, nine_v } } else { Goal::Part { inst, target, up: Some(up) } };
                    (dist <= SNAP_PX).then_some((dist, goal))
                })
                .collect();
            near.sort_by(|a, b| a.0.total_cmp(&b.0));
            // A PF socket the device's own wire can't reach: through an extension wire.
            let near: Vec<Goal> = near
                .into_iter()
                .map(|(_, g)| match g {
                    Goal::Part { inst, target, up: Some(up) }
                        if pf_lead && !self.reaches(&d, &Goal::Part { inst, target: target.clone(), up: Some(up) }) =>
                    {
                        Goal::Chain { inst, point: target.point, axis: target.axis, up, nine_v: false }
                    }
                    g => g,
                })
                .collect();
            if let Some(g) = near.into_iter().find(|g| self.reaches(&d, g)) {
                d.goal = Some(g);
                d.problem = None;
                self.show_moved(&mut d, renderer, lib);
                self.curve_end = Some(d);
                return;
            }
        }
        let snapped = match d.grip.guide {
            Some(i) => {
                let (before, after) = self.knots_around(&d.helper, i);
                guide_targets(&d.world, proj, px, SNAP_PX, before, after)
                    .into_iter()
                    .map(|t| Goal::Part { inst: t.part as usize, target: t, up: None })
                    .find(|g| self.reaches(&d, g))
            }
            None => self.end_snap(&mut d, proj, px, fit),
        };
        if !matches!(snapped, Some(Goal::Part { .. })) {
            d.resized = None;
        }
        let goal = snapped.or_else(|| {
            // Free: where the cursor's ray meets the plane, the end facing the way it did.
            let (o, dir) = proj.ray(px);
            let (p0, n) = d.plane;
            let den = dir.dot(n);
            if den.abs() < 1e-6 {
                return None;
            }
            let want = o + dir * ((p0 - o).dot(n) / den);
            let free = |at: DVec3| Goal::Free { at, axis: way };
            if self.reaches(&d, &free(want)) {
                return Some(free(want));
            }
            // As far towards the cursor as it reaches (from where it was).
            let (mut lo, mut hi) = (0.0, 1.0);
            if !self.reaches(&d, &free(p0)) {
                return None;
            }
            for _ in 0..24 {
                let mid = 0.5 * (lo + hi);
                if self.reaches(&d, &free(p0.lerp(want, mid))) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            Some(free(p0.lerp(want, lo)))
        });
        d.goal = goal;
        d.problem = None;
        self.show_moved(&mut d, renderer, lib);
        self.curve_end = Some(d);
    }

    /// Draws the part with the end or point at its goal, or says why it can't.
    fn show_moved(&self, d: &mut EndDrag, renderer: &mut Renderer, lib: &Library) {
        // Through an extension wire: the device's wire as it will lie, its plug on the wire's.
        if let Some(g @ Goal::Chain { .. }) = &d.goal {
            let Some(chain) = self.chain_for(d, g) else {
                d.problem = Some("no extension wire reaches".into());
                return;
            };
            let doc = self.model.editor.doc();
            let dev_x = d.helper.curve.ends[0]
                .on
                .as_ref()
                .and_then(|id| helpers::find_id(doc, 0, 0, id))
                .and_then(|at| kb_editor::lines::transform(doc, at).ok());
            let Some(dev_x) = dev_x else { return };
            if let Ok(path) = chain.lead.layout(&d.helper.family, &[dev_x, DAffine3::IDENTITY])
                && let Some(mesh) = crate::curve_sim::bake_shape(lib, &chain.lead, &d.helper.family, d.helper.meshes.as_ref(), &path)
            {
                renderer.set_dynamic(d.slot, &mesh);
                d.shown = true;
            }
            return;
        }
        match d.goal.as_ref().and_then(|g| self.moved_curve(d, g)) {
            Some((c, poses)) => match c.layout(&d.helper.family, &poses) {
                Ok(path) => {
                    if let Some(mesh) = crate::curve_sim::bake_shape(lib, &c, &d.helper.family, d.helper.meshes.as_ref(), &path) {
                        renderer.set_dynamic(d.slot, &mesh);
                        d.shown = true;
                    }
                }
                Err(e) => d.problem = Some(e),
            },
            None => d.problem = Some("it can't reach from here".into()),
        }
    }

    /// The arrow keys while an end is held: `roll` quarter turns about the vertical, `tip` about
    /// the horizontal model axis most across the view.
    pub fn end_turn(&mut self, renderer: &mut Renderer, lib: &Library, proj: &Projector, roll: i32, tip: i32) {
        let Some(d) = &mut self.curve_end else { return };
        let quarter = std::f64::consts::FRAC_PI_2;
        let view = proj.ray(d.last).1;
        let across = if view.x.abs() > view.z.abs() { DVec3::Z } else { DVec3::X };
        let turn =
            DQuat::from_axis_angle(across, quarter * f64::from(tip)) * DQuat::from_axis_angle(DVec3::NEG_Y, quarter * f64::from(roll));
        d.axis = (turn * d.axis).normalize_or_zero();
        d.turned = true;
        let last = d.last;
        self.end_drag_to(renderer, lib, proj, last);
    }

    /// Lets go (`keep`) or puts the end back.
    pub fn finish_end_drag(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        keep: bool,
    ) -> Result<Option<String>, String> {
        if self.shock_end.is_some() {
            return crate::shock_ui::finish_drag(self, renderer, lib, cache, store, keep);
        }
        if self.ujoint_end.is_some() {
            return crate::ujoint_ui::finish_drag(self, renderer, lib, cache, store, keep);
        }
        let Some(d) = self.curve_end.take() else { return Ok(None) };
        let (Some(goal), true, None) = (d.goal.clone(), keep, &d.problem) else {
            renderer.end_dynamic(d.slot);
            return Ok(None);
        };
        if let Goal::Chain { inst, .. } = &goal {
            return self.finish_chain(renderer, lib, cache, store, d.clone(), &goal, *inst);
        }
        let Some((curve, poses)) = self.moved_curve(&d, &goal) else {
            renderer.end_dynamic(d.slot);
            return Ok(None);
        };
        // An end let go where it was: nothing to write.
        if d.grip.guide.is_none() {
            let (old, new) = (&d.helper.curve.ends[d.grip.end], &curve.ends[d.grip.end]);
            let doc = self.model.editor.doc();
            let same_part = match &goal {
                Goal::Part { inst, .. } => {
                    old.on.as_ref().and_then(|id| helpers::find_id(doc, 0, 0, id)) == Some(self.model.loaded.scene.instances[*inst].origin)
                }
                Goal::Free { .. } | Goal::Chain { .. } => old.on.is_none(),
            };
            if same_part && new.at.distance(old.at) < 1e-6 && new.axis.dot(old.axis) > 1.0 - 1e-9 {
                renderer.end_dynamic(d.slot);
                return Ok(None);
            }
        }
        // Rounded where it would bend tighter than it can; the arrows stay on the point moved.
        // (Its handles may be lengthened: it is found by where it is.)
        let place = |g: &Guide| match g {
            Guide::Point { on, at, .. } => Some((on.clone(), *at)),
            Guide::Circle { .. } => None,
        };
        let moved = d.grip.guide.and_then(|i| curve.guides.get(i)).and_then(place);
        let (mut curve, added) = rounded(curve, &d.helper.family, &poses);
        if let Some(m) = moved {
            self.point_focus = curve.guides.iter().position(|g| place(g).as_ref() == Some(&m)).or(self.point_focus);
        }
        let note = (added > 0).then(|| {
            format!("Added {added} point{} to keep the {} from bending too tight.", if added == 1 { "" } else { "s" }, kind_word(&d.helper))
        });
        let origin = match &goal {
            Goal::Part { inst, .. } => Some(self.model.loaded.scene.instances[*inst].origin),
            Goal::Free { .. } | Goal::Chain { .. } => None,
        };
        let (family, meshes) = (d.helper.family.clone(), d.helper.meshes.clone());
        let (id, end, guide) = (d.grip.id.clone(), d.grip.end, d.grip.guide);
        let label = match (guide, family.transmits) {
            (Some(_), _) if d.sticky => "Add point",
            (Some(_), _) if d.lock.as_ref().is_some_and(|l| l.twist.is_some()) => "Twist cable",
            (Some(_), _) if d.lock.as_ref().is_some_and(|l| l.turn) => "Turn point",
            (Some(_), _) if d.lock.as_ref().is_some_and(|l| l.handle.is_some()) => "Shape point",
            (Some(_), _) => "Move point",
            (None, true) => "Move flexible axle end",
            (None, false) if matches!(family.fit, kb_partdata::flex::EndFit::Plug(_)) => "Move cable end",
            (None, false) => "Move hose end",
        };
        let edited = self.edit(renderer, lib, cache, store, label, |tx| {
            if let Some(at) = origin {
                let (part, _) = helpers::ensure_id(tx, at)?;
                match guide {
                    Some(i) => {
                        if let Some(Guide::Point { on, .. }) = curve.guides.get_mut(i) {
                            *on = Some(part);
                        }
                    }
                    None => curve.ends[end].on = Some(part),
                }
            }
            let b = helpers::find_block(tx.doc(), 0, &id).ok_or_else(|| kb_editor::EditError::Helper("it is gone".into()))?;
            helpers::replace(tx, &b, &CurveHelper { curve, family, meshes, kept: None }).map(|_| ())
        });
        // The shape shown stays until its new bake is in.
        match edited {
            Ok(_) if d.shown => renderer.hold_dynamic(d.slot),
            _ => renderer.end_dynamic(d.slot),
        }
        // It stays selected, its points still open.
        if edited.is_ok() {
            self.select_curve(renderer, &id);
        }
        edited.map(|_| note)
    }

    /// A PF device's plug let go on a [`Goal::Chain`] socket: an extension wire goes in and the
    /// device's wire is laid to it, its plug on the wire's, as one undo entry.
    #[allow(clippy::too_many_arguments)]
    fn finish_chain(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        d: EndDrag,
        goal: &Goal,
        inst: usize,
    ) -> Result<Option<String>, String> {
        let Some(chain) = self.chain_for(&d, goal) else {
            renderer.end_dynamic(d.slot);
            return Err("no extension wire reaches".into());
        };
        let cat = self.model.flex.clone().ok_or("no path families")?;
        let ext = cat
            .get(kb_editor::curve::CurveKind::Cable(kb_partdata::schema::PlugSystem::Pf).family())
            .and_then(|f| f.path.clone())
            .ok_or("no PF extension wire in the part data")?;
        let dev = d.helper.curve.ends[0].on.clone().ok_or("the wire is on no device")?;
        let (lead_fam, meshes, id) = (d.helper.family.clone(), d.helper.meshes.clone(), d.grip.id.clone());
        let at = self.model.loaded.scene.instances[inst].origin;
        let mut ext_id = String::new();
        let edited = self.edit(renderer, lib, cache, store, "Add adapter", |tx| {
            let (sock, _) = helpers::ensure_id(tx, at)?;
            ext_id = crate::curve_ui::write_chain(tx, &chain, (&ext, &lead_fam), (&sock, &dev), Some(&id), &meshes)?;
            Ok(())
        });
        match edited {
            Ok(_) if d.shown => renderer.hold_dynamic(d.slot),
            _ => renderer.end_dynamic(d.slot),
        }
        edited?;
        self.select_curve(renderer, &ext_id);
        Ok(Some(format!("{}.", crate::curve_ui::chain_words(&chain))))
    }
}

impl ModelView {
    /// A double-click at `px` on the selected flexible part: on a guide point's grip it takes the
    /// point away; on the path it adds one there, aimed along the path. Returns what it did, as
    /// one undo entry each; `None` when `px` is on neither (the double-click does what it would).
    #[allow(clippy::too_many_arguments)]
    pub fn curve_point_at(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        proj: &Projector,
        px: DVec2,
    ) -> Option<Result<String, String>> {
        let (id, h) = self.edited_curve()?;
        let poses = helpers::anchor_poses(self.model.editor.doc(), 0, 0, &h).ok()?;
        let gx = guide_poses(&h, &poses);
        let world: Vec<DVec3> = h
            .curve
            .guides
            .iter()
            .zip(&gx)
            .map(|(g, x)| match g {
                Guide::Point { at, .. } | Guide::Circle { at, .. } => x.transform_point3(*at),
            })
            .collect();
        let mut curve = h.curve.clone();
        let on_grip = world
            .iter()
            .enumerate()
            .filter(|(k, _)| matches!(curve.guides[*k], Guide::Point { .. }))
            .filter_map(|(k, p)| Some((k, proj.screen(*p)?.distance(px))))
            .filter(|(_, d)| *d <= ON_PATH_PX)
            .min_by(|a, b| a.1.total_cmp(&b.1));
        let (label, note) = match on_grip {
            Some((k, _)) => {
                curve.guides.remove(k);
                self.point_focus = None;
                ("Remove point", "Point taken away.")
            }
            None => {
                let path = h.curve.layout(&h.family, &poses).ok()?;
                let pts = path.points();
                let (k, d) = pts
                    .iter()
                    .enumerate()
                    .filter_map(|(k, p)| Some((k, proj.screen(*p)?.distance(px))))
                    .min_by(|a, b| a.1.total_cmp(&b.1))?;
                if d > ON_PATH_PX || k == 0 || k + 1 >= pts.len() {
                    return None;
                }
                let at = insert_index(&h.curve, &poses, pts, k);
                curve.guides.insert(at, Guide::Point { on: None, at: pts[k], dir: None, w_in: 1.0, w_out: 1.0, up: None });
                self.point_focus = Some(at);
                (
                    "Add point",
                    "Point added: drag it into a hole or clip, or by its arrows; drag its square tips to shape the bend; Delete takes it away.",
                )
            }
        };
        Some(self.write_points(renderer, lib, cache, store, &id, &h, curve, label, note))
    }

    /// Writes flexible part `id` (`h` as the file has it) with its points as `curve` has them, as
    /// one undo step `label`, rounded where it would bend too tight. Returns the note to show.
    #[allow(clippy::too_many_arguments)]
    fn write_points(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        id: &str,
        h: &CurveHelper,
        curve: Curve,
        label: &str,
        note: &str,
    ) -> Result<String, String> {
        let (family, meshes) = (h.family.clone(), h.meshes.clone());
        let Some(now) = poses_for(self, &curve) else { return Err("a part it is on is gone".into()) };
        curve.layout(&family, &now)?;
        // Rounded where it would bend tighter than it can.
        let (curve, added) = rounded(curve, &family, &now);
        let note = if added > 0 { format!("{note} Added {added} more to keep it from bending too tight.") } else { note.to_string() };
        let edited = self.edit(renderer, lib, cache, store, label, |tx| {
            let b = helpers::find_block(tx.doc(), 0, id).ok_or_else(|| kb_editor::EditError::Helper("it is gone".into()))?;
            helpers::replace(tx, &b, &CurveHelper { curve, family, meshes, kept: None }).map(|_| ())
        });
        self.select_curve(renderer, id);
        edited.map(|_| note)
    }
}

impl ModelView {
    /// The point at share `f` (0 to 1) along the selected flexible part's path (scripts).
    pub fn curve_path_point(&self, f: f64) -> Option<DVec3> {
        let (_, h) = self.selected_curve()?;
        let poses = helpers::anchor_poses(self.model.editor.doc(), 0, 0, &h).ok()?;
        let path = h.curve.layout(&h.family, &poses).ok()?;
        let pts = path.points();
        pts.get(((pts.len() - 1) as f64 * f.clamp(0.0, 1.0)).round() as usize).copied()
    }
}

/// Where a new guide point at path sample `k` goes among `c`'s guides: before the first one
/// further along the path (`pts`, at anchor poses `poses`).
fn insert_index(c: &Curve, poses: &[DAffine3], pts: &[DVec3], k: usize) -> usize {
    let along = |p: DVec3| pts.iter().enumerate().min_by(|a, b| a.1.distance(p).total_cmp(&b.1.distance(p))).map_or(0, |(i, _)| i);
    c.guides
        .iter()
        .zip(curve_guide_poses(c, poses))
        .map(|(g, x)| match g {
            Guide::Point { at, .. } | Guide::Circle { at, .. } => x.transform_point3(*at),
        })
        .position(|w| along(w) > k)
        .unwrap_or(c.guides.len())
}

/// Most points added to keep a part from bending tighter than it can.
const AUTO_POINTS: usize = 4;
/// How far a knot's handles are lengthened at a time, and at most, to round a bend.
const ROUND_WEIGHT: f64 = 1.5;
const MAX_WEIGHT: f64 = 6.0;

/// The knots either side of path sample `k` (0: end A; 1 + i: guide i; 1 + guides: end B).
fn knots_either_side(c: &Curve, poses: &[DAffine3], pts: &[DVec3], k: usize) -> (usize, usize) {
    let i = insert_index(c, poses, pts, k);
    (i, i + 1)
}

/// `c` with knot `n`'s handle on side `out` (towards the path's end B) lengthened by `f`.
fn weighed(c: &Curve, n: usize, out: bool, f: f64) -> Option<Curve> {
    let mut c = c.clone();
    let last = c.guides.len() + 1;
    let w: &mut f64 = match n {
        0 => &mut c.ends[0].w,
        n if n == last => &mut c.ends[1].w,
        n => match c.guides.get_mut(n - 1)? {
            Guide::Point { w_in, w_out, .. } => {
                if out {
                    w_out
                } else {
                    w_in
                }
            }
            Guide::Circle { .. } => return None,
        },
    };
    if *w * f > MAX_WEIGHT {
        return None;
    }
    *w *= f;
    Some(c)
}

/// `curve` (its anchors at `poses`) kept from bending tighter than its family's least bend
/// radius: at the tightest place the handles of the knots either side are lengthened (a rounder
/// turn), and where that is not enough a free point is added there, pushed out of the bend by
/// what it lacks; each change kept only if the bend gets rounder, at most [`AUTO_POINTS`] points.
/// Cut parts only (a fixed length is met by its own shape). Returns how many points were added.
/// How much a path bends, all along it (radians): the angles between its samples' directions.
fn bend_of(path: &kb_editor::curve::CurvePath) -> f64 {
    let pts = path.points();
    let dirs: Vec<DVec3> = pts.windows(2).map(|w| (w[1] - w[0]).normalize_or_zero()).filter(|d| *d != DVec3::ZERO).collect();
    dirs.windows(2).map(|w| w[0].dot(w[1]).clamp(-1.0, 1.0).acos()).sum()
}

fn rounded(mut curve: Curve, fam: &kb_partdata::flex::PathFamily, poses: &[DAffine3]) -> (Curve, usize) {
    if !matches!(curve.size, kb_editor::curve::Size::Handle(_)) || fam.min_bend <= 0.0 {
        return (curve, 0);
    }
    let step = (fam.min_bend * 0.5).max(4.0);
    let Ok(mut path) = curve.layout(fam, poses) else { return (curve, 0) };
    let tight = |p: &kb_editor::curve::CurvePath| p.tightest(step).map_or(f64::INFINITY, |t| t.2);
    let mut added = 0;
    for _ in 0..32 {
        let Some((p, out, r)) = path.tightest(step) else { break };
        if r >= fam.min_bend {
            break;
        }
        let pts = path.points();
        let k = pts.iter().enumerate().min_by(|a, b| a.1.distance(p).total_cmp(&b.1.distance(p))).map_or(0, |(i, _)| i);
        // Longer handles either side first; else a point pushed out of the bend.
        let (a, b) = knots_either_side(&curve, poses, pts, k);
        let longer = [weighed(&curve, a, true, ROUND_WEIGHT), weighed(&curve, b, false, ROUND_WEIGHT)]
            .into_iter()
            .flatten()
            .chain(weighed(&curve, a, true, ROUND_WEIGHT).and_then(|c| weighed(&c, b, false, ROUND_WEIGHT)))
            .filter_map(|c| Some((c.layout(fam, poses).ok()?, c)))
            .max_by(|x, y| tight(&x.0).total_cmp(&tight(&y.0)))
            .filter(|(np, _)| tight(np) > r + 0.5);
        if let Some((np, c)) = longer {
            (curve, path) = (c, np);
            continue;
        }
        if added >= AUTO_POINTS {
            break;
        }
        let mut next = curve.clone();
        let at = insert_index(&curve, poses, pts, k);
        next.guides.insert(at, Guide::Point { on: None, at: p + out * (fam.min_bend - r), dir: None, w_in: 1.0, w_out: 1.0, up: None });
        let Ok(np) = next.layout(fam, poses) else { break };
        if tight(&np) <= r {
            break;
        }
        (curve, path) = (next, np);
        added += 1;
    }
    (curve, added)
}

/// What a flexible part is called (`tube`, `hose`, `flexible axle`).
pub fn kind_word(h: &CurveHelper) -> &'static str {
    if h.curve.family.starts_with("pneumatic") {
        "tube"
    } else if matches!(h.family.fit, kb_partdata::flex::EndFit::Plug(_)) {
        "cable"
    } else if h.family.transmits {
        "flexible axle"
    } else {
        "hose"
    }
}

/// The poses of `c`'s anchors as the model stands (ends, then guides, each with `on=`).
fn poses_for(m: &ModelView, c: &Curve) -> Option<Vec<DAffine3>> {
    let doc = m.model.editor.doc();
    c.anchors().iter().map(|id| kb_editor::lines::transform(doc, helpers::find_id(doc, 0, 0, id)?).ok()).collect()
}

/// Each guide's pose (identity for a free one), from the curve's anchor poses.
fn guide_poses(h: &CurveHelper, anchors: &[DAffine3]) -> Vec<DAffine3> {
    curve_guide_poses(&h.curve, anchors)
}

/// Each of `c`'s guides' pose (identity for a free one), from its anchor poses.
fn curve_guide_poses(c: &Curve, anchors: &[DAffine3]) -> Vec<DAffine3> {
    let mut it = anchors.iter().skip(c.ends.iter().filter(|e| e.on.is_some()).count());
    c.guides.iter().map(|g| if g.on().is_some() { it.next().copied().unwrap_or(DAffine3::IDENTITY) } else { DAffine3::IDENTITY }).collect()
}

/// A flexible part with an end or guide point on parts being moved (Build: dragged, G, R, the
/// handles): drawn bent to where they are as they move, over its own shape, until they land.
#[derive(Debug, Clone)]
pub struct Following {
    /// The helper's id (`c1`).
    id: String,
    helper: CurveHelper,
    /// Its member's instance and the slot drawing it.
    member: usize,
    slot: SlotId,
    /// Each anchor's instance (in [`Curve::anchors`] order).
    anchors: Vec<usize>,
    shown: bool,
}

impl ModelView {
    /// The flexible parts with an anchor among `insts` (a move starting), to follow it.
    pub(super) fn start_following(&mut self, lib: &Arc<Library>, insts: &[usize]) {
        self.following = Vec::new();
        self.following_lib = Some(lib.clone());
        self.model.ensure_piece_meshes(lib);
        let doc = self.model.editor.doc();
        // The top-level instance a part id's line draws.
        let inst_of = |id: &str| {
            let at = helpers::find_id(doc, 0, 0, id)?;
            self.model.loaded.scene.instances.iter().position(|i| i.parent.is_none() && i.origin == at)
        };
        let mut out = Vec::new();
        for (b, h) in self.curve_blocks() {
            let Some(anchors) = h.curve.anchors().iter().map(|id| inst_of(id)).collect::<Option<Vec<usize>>>() else { continue };
            if !anchors.iter().any(|a| insts.contains(a)) {
                continue;
            }
            let Some(member) = self.member_instance(&h.curve.file) else { continue };
            let id = b.id.clone().unwrap_or_default().to_string();
            out.push(Following { id, helper: h, member, slot: self.slot_of(member), anchors, shown: false });
        }
        self.following = out;
    }

    /// Draws the followers for the moving parts' poses now (`moved`: instance and model pose).
    pub(super) fn draw_following(&mut self, renderer: &mut Renderer, moved: &[(usize, DAffine3)]) {
        let Some(lib) = self.following_lib.clone() else { return };
        let now = |i: usize| moved.iter().find(|m| m.0 == i).map_or(self.model.loaded.scene.instances[i].xform, |m| m.1);
        let mut following = std::mem::take(&mut self.following);
        for f in &mut following {
            // The anchors in the member's frame as it is drawn now (it may move with them).
            let inv = now(f.member).inverse();
            let poses: Vec<DAffine3> = f.anchors.iter().map(|&a| inv * now(a)).collect();
            let Ok(path) = f.helper.curve.layout(&f.helper.family, &poses) else { continue };
            if let Some(mesh) = crate::curve_sim::bake_shape(&lib, &f.helper.curve, &f.helper.family, f.helper.meshes.as_ref(), &path) {
                renderer.set_dynamic(f.slot, &mesh);
                f.shown = true;
            }
        }
        self.following = following;
    }

    /// The followers that can't reach the moved parts' poses (`moved`): each with its ends and
    /// guide points on those parts let go, free where they are now, so the move leaves it as it
    /// is (by its helper id).
    pub(super) fn let_go_unreachable(&self, moved: &[(usize, DAffine3)]) -> Vec<(String, CurveHelper)> {
        let now = |i: usize| moved.iter().find(|m| m.0 == i).map_or(self.model.loaded.scene.instances[i].xform, |m| m.1);
        let mut out = Vec::new();
        for f in &self.following {
            let (c, fam) = (&f.helper.curve, &f.helper.family);
            // The member does not move with them: the shape stays in the file frame.
            let poses: Vec<DAffine3> = f.anchors.iter().map(|&a| now(a)).collect();
            if moved.iter().any(|m| m.0 == f.member) || c.layout(fam, &poses).is_ok() {
                continue;
            }
            let rest = |a: usize| self.model.loaded.scene.instances[a].xform;
            let is_moved = |a: usize| moved.iter().any(|m| m.0 == a);
            let mut curve = c.clone();
            let mut k = 0;
            for e in &mut curve.ends {
                if e.on.is_none() {
                    continue;
                }
                let a = f.anchors[k];
                k += 1;
                if is_moved(a) {
                    let x = rest(a);
                    *e = CurveEnd { on: None, at: x.transform_point3(e.at), axis: (x.matrix3 * e.axis).normalize_or_zero(), ..e.clone() };
                }
            }
            for g in &mut curve.guides {
                if g.on().is_none() {
                    continue;
                }
                let a = f.anchors[k];
                k += 1;
                if !is_moved(a) {
                    continue;
                }
                let x = rest(a);
                *g = match g.clone() {
                    kb_editor::curve::Guide::Point { at, dir, w_in, w_out, up, .. } => kb_editor::curve::Guide::Point {
                        on: None,
                        at: x.transform_point3(at),
                        dir: dir.map(|d| (x.matrix3 * d).normalize_or_zero()),
                        w_in,
                        w_out,
                        up: up.map(|u| (x.matrix3 * u).normalize_or_zero()),
                    },
                    kb_editor::curve::Guide::Circle { at, axis, r, wind, .. } => kb_editor::curve::Guide::Circle {
                        on: None,
                        at: x.transform_point3(at),
                        axis: (x.matrix3 * axis).normalize_or_zero(),
                        r,
                        wind,
                    },
                };
            }
            out.push((f.id.clone(), CurveHelper { curve, family: fam.clone(), meshes: f.helper.meshes.clone(), kept: None }));
        }
        out
    }

    /// The move is over: the followers' own shapes come back. `kept`: the move is being written,
    /// and the shapes shown stay until the edit's new bake is in (no flash of the old shape).
    pub(super) fn end_following(&mut self, renderer: &mut Renderer, kept: bool) {
        for f in std::mem::take(&mut self.following) {
            match (f.shown, kept) {
                (true, true) => renderer.hold_dynamic(f.slot),
                (true, false) => renderer.end_dynamic(f.slot),
                _ => {}
            }
        }
        self.following_lib = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kb_editor::grid::GridPreset;

    /// A view looking at the origin from front left and above.
    fn proj() -> Projector {
        let cam = kb_render::OrbitCamera::default();
        Projector::new(cam.view_proj(1.5), 0.0, 0.0, 1200.0, 800.0)
    }

    #[test]
    fn an_arrow_moves_the_point_along_its_axis_on_the_grid() {
        let p = proj();
        let from = DVec3::new(10.0, -20.0, 5.0);
        let grid = Grid { preset: GridPreset::Custom, across: 10.0, up: 8.0, turn: String::new() };
        let mut l = AxisLock {
            axis: 0,
            about: DVec3::X,
            twist: None,
            turn: false,
            from,
            dir: DVec3::X,
            own_dir: false,
            press: p.screen(from).unwrap(),
            grid,
            free: true,
            fine: false,
            handle: None,
            normal: DVec3::Z,
            w: (1.0, 1.0),
            per_w: (10.0, 10.0),
        };
        // The pointer where X + 23 is: free, the point follows it; on the grid, it lands on 30.
        let to = p.screen(from + DVec3::X * 23.0).unwrap();
        assert!((l.at(&p, to) - DVec3::new(33.0, -20.0, 5.0)).length() < 1e-6);
        l.free = false;
        assert!((l.at(&p, to) - DVec3::new(30.0, -20.0, 5.0)).length() < 1e-6);
        // Off the axis the pointer still only moves it along X; Shift a tenth as far.
        let aside = to + DVec2::new(0.0, 60.0);
        let at = l.at(&p, aside);
        assert_eq!((at.y, at.z), (from.y, from.z));
        (l.free, l.fine) = (true, true);
        assert!((l.at(&p, to) - DVec3::new(12.3, -20.0, 5.0)).length() < 1e-6);
        // Up (Y) uses the grid's up step.
        let l = AxisLock { axis: 1, about: DVec3::Y, free: false, fine: false, ..l };
        let to = p.screen(from + DVec3::Y * 13.0).unwrap();
        assert!((l.at(&p, to) - DVec3::new(10.0, -8.0, 5.0)).length() < 1e-6);
    }

    #[test]
    fn a_ring_turns_the_way_the_path_runs_through_the_point() {
        let p = proj();
        let from = DVec3::new(0.0, -20.0, 0.0);
        let grid = Grid { preset: GridPreset::Custom, across: 10.0, up: 8.0, turn: "15".into() };
        let press = p.screen(from + DVec3::X * 30.0).unwrap();
        // About Y, from +X: the pointer a quarter round the ring (to where +Z is, seen from above).
        let l = AxisLock {
            axis: 1,
            about: DVec3::Y,
            twist: None,
            turn: true,
            from,
            dir: DVec3::X,
            own_dir: false,
            press,
            grid,
            free: true,
            fine: false,
            handle: None,
            normal: DVec3::Z,
            w: (1.0, 1.0),
            per_w: (10.0, 10.0),
        };
        let to = p.screen(from + DQuat::from_axis_angle(DVec3::Y, 0.9) * (DVec3::X * 30.0)).unwrap();
        assert!((l.degrees(&p, to) - 0.9f64.to_degrees()).abs() < 1e-6);
        let Goal::Free { at, axis } = l.clone().goal(&p, to) else { panic!() };
        assert_eq!(at, from);
        assert!((axis - DQuat::from_axis_angle(DVec3::Y, 0.9) * DVec3::X).length() < 1e-2);
        // On the grid: whole 15° steps.
        let l = AxisLock { free: false, ..l };
        assert_eq!(l.degrees(&p, to), 45.0);
    }
}

#[cfg(test)]
mod handle_tests {
    use super::*;

    #[test]
    fn a_handle_tip_sets_the_way_and_its_sides_weight() {
        let cam = kb_render::OrbitCamera::default();
        let p = Projector::new(cam.view_proj(1.5), 0.0, 0.0, 1200.0, 800.0);
        let from = DVec3::new(0.0, -20.0, 0.0);
        let normal = (from - cam.eye().as_dvec3()).normalize();
        let tip = from + normal.any_orthonormal_vector() * 24.0;
        let mut l = AxisLock {
            axis: 0,
            about: DVec3::X,
            twist: None,
            turn: false,
            from,
            dir: DVec3::X,
            own_dir: false,
            press: DVec2::ZERO,
            grid: Grid::default(),
            free: false,
            fine: false,
            handle: Some(true),
            normal,
            w: (1.0, 1.0),
            per_w: (10.0, 12.0),
        };
        // The out tip where the pointer is: the way points at it, its weight 24 / 12.
        let Goal::Free { at, axis } = l.goal(&p, p.screen(tip).unwrap()) else { panic!() };
        assert_eq!(at, from);
        assert!((axis - (tip - from).normalize()).length() < 1e-6);
        assert!((l.w.1 - 2.0).abs() < 1e-6 && l.w.0 == 1.0);
        // The in tip: the way points away from it.
        l.handle = Some(false);
        let Goal::Free { axis, .. } = l.goal(&p, p.screen(tip).unwrap()) else { panic!() };
        assert!((axis + (tip - from).normalize()).length() < 1e-6);
        assert!((l.w.0 - 2.4).abs() < 1e-6);
    }
}

/// *Relax* held on the hose, tube or cable whose points are being edited (plan
/// `flex-editing.md`, "Relax"): it settles as a real one would ([`kb_sim::flex_follow::Relaxing`]),
/// drawn over its own shape as it goes; let go, the shape it reached is written as its points, one
/// undo entry.
#[derive(Debug, Clone)]
pub struct Relax {
    id: String,
    helper: CurveHelper,
    run: kb_sim::flex_follow::Relaxing,
    slot: SlotId,
    shown: bool,
}

/// A relaxed shape is kept as points that lay it out within this of it (LDU).
const RELAX_TOLERANCE: f64 = 2.0;

impl ModelView {
    /// Whether the part whose points are being edited can relax: a hose, tube or cable (not a
    /// flexible axle, nor one wound round a circle).
    pub fn can_relax(&self) -> bool {
        self.relaxing.is_some()
            || self.edited_curve().is_some_and(|(_, h)| {
                kb_editor::curve::settles(&h.family) && !h.curve.guides.iter().any(|g| matches!(g, Guide::Circle { .. }))
            })
    }

    /// Each frame in Build: while Relax is `held` (or a scripted run holds it), the part whose
    /// points are being edited settles on; let go, the shape it reached is written as its points.
    /// Returns what letting go did.
    pub fn relax_frame(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        held: bool,
    ) -> Option<Result<String, String>> {
        let held = held || self.relax_frames > 0;
        self.relax_frames = self.relax_frames.saturating_sub(1);
        // A grip taken: the drag draws the part now.
        if self.end_dragging() {
            self.relaxing = None;
            return None;
        }
        if held && self.relaxing.is_none() && self.can_relax() {
            let (id, h) = self.edited_curve()?;
            self.model.ensure_piece_meshes(lib);
            self.model.interference_world();
            let poses = poses_for(self, &h.curve)?;
            let member = self.member_instance(&h.curve.file)?;
            let part = self.model.conn.as_ref().and_then(|c| c.part_of.get(member).copied().flatten());
            match kb_sim::flex_follow::Relaxing::new(&h, &poses, self.ground_y, part) {
                Ok(run) => self.relaxing = Some(Relax { id, helper: h, run, slot: self.slot_of(member), shown: false }),
                Err(e) => return Some(Err(format!("It can't relax: {e}."))),
            }
        }
        if held {
            let r = self.relaxing.as_mut()?;
            let path = r.run.step(&self.model, kb_sim::flex_follow::RELAX_STEPS);
            if let Some(mesh) = crate::curve_sim::bake_shape(lib, &r.helper.curve, &r.helper.family, r.helper.meshes.as_ref(), &path) {
                renderer.set_dynamic(r.slot, &mesh);
                r.shown = true;
            }
            return None;
        }
        let r = self.relaxing.take()?;
        let written = (|| {
            let poses = poses_for(self, &r.helper.curve).ok_or_else(|| "a part it is on is gone".to_string())?;
            let curve = r.helper.curve.through_shape(&r.helper.family, &poses, r.run.points(), RELAX_TOLERANCE)?;
            let word = kind_word(&r.helper);
            let n = curve.guides.iter().filter(|g| matches!(g, Guide::Point { on: None, .. })).count();
            let note = format!(
                "Relaxed: the {word} keeps this shape, through {n} point{}. Hold Relax again to let it settle more; Ctrl+Z puts it back.",
                if n == 1 { "" } else { "s" }
            );
            self.write_points(renderer, lib, cache, store, &r.id, &r.helper, curve, &format!("Relax {word}"), &note)
        })();
        // The shape shown stays until its new bake is in.
        match &written {
            Ok(_) if r.shown => renderer.hold_dynamic(r.slot),
            _ => renderer.end_dynamic(r.slot),
        }
        Some(written)
    }
}
