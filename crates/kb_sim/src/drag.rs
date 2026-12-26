//! Drive mode: dragging a moving part turns (or slides) it at the speed of the drag, and its
//! gear train follows. The dragged body gets the only driver while the drag lasts; the drivers
//! it replaced come back on release.
//!
//! The part moves by the pointer's motion along the path of the point grabbed, never by how far
//! the pointer is from it: a still pointer holds it still wherever it is, and a drag far from the
//! part turns it no faster than the hand. [`Pace`] scales that (Shift finer, Ctrl faster) or
//! snaps it to steps (Alt).
//!
//! A part that only swings (a rocker) stops at the end of its swing, where a linkage pin lines up
//! with its bar: pushing on against it does nothing. Dragging it back from there carries the train
//! on through that dead point the way it was going (the crank keeps turning its way), until the
//! other end of the swing, where it stops again; so following the swing back and forth turns the
//! crank round, and the direction of the drag always decides. A shock pushed fully in stops a push
//! further in the same way; pulled out to its full length it drags what it is fitted to.
//!
//! A gearbox lever (it slides a driving ring, or a sliding gear in and out of mesh) is the exception: the motors keep running while it
//! is dragged, so the gearbox can be shifted under drive, and it has no crank to carry on with (at
//! its stop it just stops).

use glam::{DMat4, DVec2, DVec3};
use kb_math::det::Det;
use kb_mech::{BodyId, Driver, IslandState, Mechanism};

/// Most a drag moves its body in one frame (rad, or LDU along a slide).
const MAX_TURN: f64 = 1.0;
const MAX_SLIDE: f64 = 40.0;
/// Below this |ray · axis| the axle is seen edge-on and the drag rolls its near rim.
const EDGE_ON: f64 = 0.35;
/// Smallest grabbed-body turn per crank turn used to scale the drag: near a dead point the
/// grabbed body hardly moves however fast the crank turns.
const MIN_RATIO: f64 = 0.05;
/// A shock this near its shortest length (LDU) is fully in.
const FULLY_IN: f64 = 0.05;
/// Bodies tried as the crank at a dead point.
const MAX_CRANKS: usize = 48;

/// How the drag maps pointer motion to joint motion: a speed factor, and optionally steps the
/// joint snaps to (rad for a turn, LDU for a slide), counted from where the drag began.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pace {
    pub scale: f64,
    pub turn_step: Option<f64>,
    pub slide_step: Option<f64>,
}

impl Default for Pace {
    fn default() -> Self {
        Pace { scale: 1.0, turn_step: None, slide_step: None }
    }
}

impl Pace {
    /// From the held modifiers: Shift ¼ speed, Ctrl 4×, both 1/16. Alt snaps: 15° (Shift 5°, Ctrl
    /// 45°), and 1 stud along a slide (Shift ½, Ctrl 2).
    pub fn from_modifiers(shift: bool, ctrl: bool, alt: bool) -> Self {
        if alt {
            let (deg, ldu) = match (shift, ctrl) {
                (true, false) => (5.0, 10.0),
                (false, true) => (45.0, 40.0),
                _ => (15.0, 20.0),
            };
            return Pace { scale: 1.0, turn_step: Some(f64::to_radians(deg)), slide_step: Some(ldu) };
        }
        let scale = match (shift, ctrl) {
            (true, true) => 1.0 / 16.0,
            (true, false) => 0.25,
            (false, true) => 4.0,
            (false, false) => 1.0,
        };
        Pace { scale, ..Default::default() }
    }
}

/// Model space to viewport pixels (window coordinates) for one camera.
#[derive(Debug)]
pub struct Projector {
    vp: DMat4,
    inv: DMat4,
    /// Viewport origin and size in pixels.
    origin: DVec2,
    size: DVec2,
}

/// Placing snaps through the same projection the drags use.
impl kb_editor::snap::View for Projector {
    fn screen(&self, p: DVec3) -> Option<DVec2> {
        Projector::screen(self, p)
    }
    fn ray(&self, px: DVec2) -> (DVec3, DVec3) {
        Projector::ray(self, px)
    }
}

impl Projector {
    pub fn new(view_proj: glam::Mat4, x: f32, y: f32, w: f32, h: f32) -> Self {
        let vp = view_proj.as_dmat4();
        Self { vp, inv: vp.inverse(), origin: DVec2::new(x.into(), y.into()), size: DVec2::new(w.into(), h.into()).max(DVec2::ONE) }
    }

    pub fn screen(&self, p: DVec3) -> Option<DVec2> {
        let clip = self.vp * p.extend(1.0);
        if clip.w <= 1e-9 {
            return None;
        }
        let ndc = clip.truncate() / clip.w;
        Some(self.origin + DVec2::new(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5) * self.size)
    }

    /// The model point drawn at a pixel at a depth-buffer value (reverse-Z: 1 at the near plane).
    pub fn unproject(&self, px: DVec2, depth: f64) -> DVec3 {
        let t = (px - self.origin) / self.size;
        self.inv.project_point3(DVec3::new(t.x * 2.0 - 1.0, 1.0 - t.y * 2.0, depth))
    }

    /// The camera ray through a pixel: (origin on the near plane, unit direction).
    pub fn ray(&self, px: DVec2) -> (DVec3, DVec3) {
        let t = (px - self.origin) / self.size;
        let ndc = DVec2::new(t.x * 2.0 - 1.0, 1.0 - t.y * 2.0);
        // Reverse-Z: depth 1 is the near plane, 0.5 twice as far.
        let near = self.inv.project_point3(ndc.extend(1.0));
        let far = self.inv.project_point3(ndc.extend(0.5));
        (near, (far - near).normalize())
    }
}

#[derive(Debug, Clone, Copy)]
enum Grip {
    /// A point fixed to the body (in its rest frame) is pulled toward the pointer: a crank.
    Aim(DVec3),
    /// Pointer motion pushes the near rim of an edge-on axle (offset from the axis, in the
    /// parent's rest frame); the grip does not turn with the body, so the drag can roll forever.
    Roll(DVec3),
}

#[derive(Debug, Clone)]
pub struct DriveDrag {
    pub body: BodyId,
    grip: Grip,
    last_pointer: DVec2,
    /// Joint motion the pointer has asked for since the grab (scaled), and how much of it was
    /// given (steps snap the first, the difference is given next).
    wanted: f64,
    given: f64,
    /// The drivers the drag replaced.
    saved: Vec<Driver>,
    /// The drivers that keep running during the drag (a gearbox lever's motors), besides the
    /// grabbed body's own.
    keep: Vec<Driver>,
    /// Back from a dead point: the body driven instead, the way it keeps turning (the sign of its
    /// speed), and the way the drag goes while it does.
    crank: Option<(BodyId, f64, f64)>,
    /// The way of the drag that is blocked, and whether by the end of the swing (a dead point
    /// to carry the crank through when the drag turns back) or by a shock fully in.
    end: Option<(f64, bool)>,
    /// The way of the drag that pushes the grabbed body's shocks in.
    pushes_in: Option<f64>,
    /// Joint speeds of the last frame the grabbed body moved, and the sign of that move.
    last: (Vec<f64>, f64),
    /// What the grabbed body turns against: the frame, when it turns on a part that only spins
    /// on the same axis (a pin free in its hole), so the hand turns the part itself and nothing
    /// (a spring) can turn it back through the pin; else its own joint.
    reference: Option<(BodyId, DVec3)>,
    /// Turns of the grabbed body per turn the pointer asks for: a linear actuator's input is
    /// geared up so a turn of the pointer moves the piston a quarter of its stroke (it takes 20
    /// turns or so end to end); 1 for anything else.
    gear: f64,
}

impl DriveDrag {
    /// Grabs `body` where the pointer's ray passes near `centre` (a point of the grabbed part)
    /// and makes it the only driver. `radius` is the part's size, for rolling an edge-on axle.
    /// `None` when the body cannot move.
    pub fn grab(mech: &mut Mechanism, body: BodyId, centre: DVec3, radius: f64, proj: &Projector, pointer: DVec2) -> Option<Self> {
        let b = &mech.bodies[body as usize];
        b.coord?;
        let parent = mech.poses[b.parent? as usize];
        let pose = mech.poses[body as usize];
        let (o, d) = proj.ray(pointer);
        let (grip, at) = match b.axis {
            Some(a) => {
                let c = pose.transform_point3(a.point);
                let ax = pose.transform_vector3(a.dir).normalize();
                if d.dot(ax).abs() > EDGE_ON {
                    // Where the ray crosses the plane across the axis through the part.
                    let mid = c + ax * (centre - c).dot(ax);
                    let p = o + d * ((mid - o).dot(ax) / d.dot(ax));
                    (Grip::Aim(pose.inverse().transform_point3(p)), p)
                } else {
                    // The point of the ray nearest the axis, brought out to the rim facing the camera.
                    let w = o - c;
                    let k = d.dot(ax);
                    let t = (k * ax.dot(w) - d.dot(w)) / (1.0 - k * k);
                    let toward = -(d - ax * k).normalize_or_zero();
                    let p = o + d * t + toward * radius.max(4.0);
                    (Grip::Roll(parent.inverse().transform_vector3(p - c)), p)
                }
            }
            None => {
                let p = o + d * (centre - o).dot(d);
                (Grip::Aim(pose.inverse().transform_point3(p)), p)
            }
        };
        proj.screen(at)?;
        let saved = std::mem::take(&mut mech.drivers);
        let lever = (0..mech.shifts.len()).any(|ri| mech.shift_lever(ri) == Some(body)) || mech.slides_gears(body);
        let keep: Vec<Driver> = if lever { saved.iter().filter(|d| d.body != body).copied().collect() } else { Vec::new() };
        let reference = on_a_spinning_pin(mech, body).then(|| (mech.ground, b_axis(mech, body)));
        mech.drivers.clone_from(&keep);
        mech.drivers.push(Driver { body, speed: 0.0, reference });
        mech.rebuild_islands();
        Some(Self {
            body,
            grip,
            last_pointer: pointer,
            wanted: 0.0,
            given: 0.0,
            saved,
            keep,
            crank: None,
            end: None,
            pushes_in: None,
            last: (Vec::new(), 0.0),
            reference,
            gear: screw_gear(mech, body),
        })
    }

    /// Moves the body by the pointer's motion since the last frame (over `dt` seconds: its driver
    /// runs at that speed), paced by `pace`, and steps the mechanism. Returns the body's speed
    /// (rad/s, or LDU/s along a slide).
    pub fn drag(&mut self, mech: &mut Mechanism, proj: &Projector, pointer: DVec2, dt: f64, pace: Pace) -> f64 {
        let dt = dt.max(1e-4);
        let push = std::mem::replace(&mut self.last_pointer, pointer);
        let p = match self.grip {
            Grip::Aim(local) => mech.poses[self.body as usize].transform_point3(local),
            Grip::Roll(r) => {
                let b = &mech.bodies[self.body as usize];
                let (Some(a), Some(parent)) = (b.axis, b.parent) else { return 0.0 };
                let c = mech.poses[self.body as usize].transform_point3(a.point);
                c + mech.poses[parent as usize].transform_vector3(r)
            }
        };
        let moved = match self.grip {
            Grip::Aim(_) => self.sweep(mech, proj, p, push, pointer),
            Grip::Roll(_) => None,
        };
        self.wanted += moved.unwrap_or_else(|| self.joint_step(mech, proj, p, pointer - push)) * pace.scale * self.gear;
        let b = &mech.bodies[self.body as usize];
        let step = if b.axis.is_some() { pace.turn_step } else { pace.slide_step };
        let target = step.filter(|s| *s > 0.0).map_or(self.wanted, |s| (self.wanted / s).round() * s);
        let max = if b.axis.is_some() { MAX_TURN * self.gear } else { MAX_SLIDE };
        let dq = (target - self.given).clamp(-max, max);
        self.given += dq;
        self.turn(mech, dq, dt)
    }

    /// Moves the grabbed body's joint by `dq` over `dt` seconds and steps the mechanism: not past
    /// the end of its swing (or a shock fully in), and back from there on through the dead point.
    /// Returns the grabbed body's speed.
    pub fn turn(&mut self, mech: &mut Mechanism, dq: f64, dt: f64) -> f64 {
        let dt = dt.max(1e-4);
        let Some(g) = mech.bodies[self.body as usize].coord else { return 0.0 };
        let moving = |m: &Mechanism| m.islands[m.island_of[g]].state == IslandState::Moving;
        let way = dq.signum();
        // Held still, or pushed on against an end (or a shock fully in): it stays where it is.
        let fully_in = self.crank.is_none() && self.pushes_in == Some(way) && self.fully_in(mech, g);
        if dq == 0.0 || self.end.is_some_and(|(w, _)| w == way) || fully_in {
            if fully_in && self.end.is_none() {
                self.end = Some((way, false));
            }
            self.hold(mech, dt);
            return 0.0;
        }
        // Back from the end of the swing: the crank carries on the way it went into it.
        if self.end.take().is_some_and(|(_, swing)| swing)
            && self.crank.is_none()
            && !self.is_lever(mech)
            && let Some(c) = find_crank(mech, self.body, &self.saved)
        {
            let k = mech.bodies[c as usize].coord.unwrap_or(0);
            let went = self.last.0.get(k).copied().unwrap_or(0.0);
            if went != 0.0 {
                self.crank = Some((c, went.signum(), way));
            }
        }
        if let Some((c, dir, drag_way)) = self.crank {
            if way != drag_way {
                // The drag turned back: the grabbed body leads again.
                self.crank = None;
            } else {
                // How far the grabbed body turns per crank turn here, the crank going its way.
                drive(mech, &self.keep, c, 1.0);
                mech.solve_velocities();
                let r = mech.qd[g] * dir;
                if r * way < 0.0 && r.abs() > MIN_RATIO {
                    // Past the other end of the swing the crank would take it back against the
                    // drag: it stops there.
                    self.crank = None;
                    self.end = Some((way, true));
                    self.hold(mech, dt);
                    return 0.0;
                }
                let dc = (dir * dq.abs() / r.abs().max(MIN_RATIO)).clamp(-MAX_TURN, MAX_TURN);
                drive(mech, &self.keep, c, dc / dt);
                mech.step(dt);
                if !moving(mech) {
                    // The crank is stuck too (an end stop).
                    self.crank = None;
                    self.end = Some((way, true));
                    return 0.0;
                }
                self.last = (mech.qd.clone(), way);
                return mech.qd[g];
            }
        }
        let before = self.lengths(mech, g);
        drive_against(mech, &self.keep, self.body, dq / dt, self.reference);
        mech.step(dt);
        if !moving(mech) {
            // The end of the swing (or a stop): no further this way.
            self.end = Some((way, true));
            return 0.0;
        }
        // Which way of the drag pushes its shocks in.
        let after = self.lengths(mech, g);
        let change: f64 = after.iter().zip(&before).map(|(a, b)| a - b).sum();
        if change.abs() > 1e-6 {
            self.pushes_in = Some(if change < 0.0 { way } else { -way });
        }
        self.last = (mech.qd.clone(), way);
        mech.qd[g]
    }

    /// The way of the drag that is blocked now (an end of the swing, or a shock fully in).
    pub fn blocked(&self) -> Option<f64> {
        self.end.map(|(w, _)| w)
    }

    /// Holds the grabbed body still for a step (springs it holds still settle).
    fn hold(&self, mech: &mut Mechanism, dt: f64) {
        drive_against(mech, &self.keep, self.body, 0.0, self.reference);
        mech.step(dt);
    }

    /// The lengths of the springs in the grabbed body's island.
    fn lengths(&self, mech: &Mechanism, g: usize) -> Vec<f64> {
        let ii = mech.island_of[g];
        let in_island = |b: BodyId| {
            let mut x = Some(b);
            while let Some(y) = x {
                let body = &mech.bodies[y as usize];
                if [body.coord, body.slide_coord].into_iter().flatten().any(|k| mech.island_of[k] == ii) {
                    return true;
                }
                x = body.parent;
            }
            false
        };
        (0..mech.springs.len())
            .filter(|&si| mech.springs[si].points().any(|(b, _)| in_island(b)))
            .map(|si| mech.spring_length(si))
            .collect()
    }

    /// A shock in the grabbed body's island is fully in.
    fn fully_in(&self, mech: &Mechanism, g: usize) -> bool {
        let ii = mech.island_of[g];
        mech.springs.iter().enumerate().any(|(si, s)| {
            let len = mech.spring_length(si);
            let ours = [s.a, s.b].iter().any(|&b| {
                let body = &mech.bodies[b as usize];
                [body.coord, body.slide_coord].into_iter().flatten().any(|k| mech.island_of[k] == ii)
            });
            ours && s.min > 0.0 && len <= s.min + FULLY_IN
        })
    }

    /// A turning body seen face-on: the angle the pointer swept round the axis on screen (from
    /// `from` to `to`), as joint motion. It turns as fast as the pointer goes round, however far
    /// from the axis the pointer is. `None` near the axis, for slides, and edge-on.
    fn sweep(&self, mech: &Mechanism, proj: &Projector, p: DVec3, from: DVec2, to: DVec2) -> Option<f64> {
        let b = &mech.bodies[self.body as usize];
        let a = b.axis?;
        let pose = mech.poses[self.body as usize];
        let ax = pose.transform_vector3(a.dir).normalize_or_zero();
        let c = pose.transform_point3(a.point);
        let c = c + ax * (p - c).dot(ax);
        let cs = proj.screen(c)?;
        let (u0, u1) = (from - cs, to - cs);
        if u0.length() < 6.0 || u1.length() < 6.0 {
            return None;
        }
        let swept = u0.perp_dot(u1).datan2(u0.dot(u1));
        // How fast the grip goes round on screen per unit of the joint (its sense and, seen at a
        // slant, its speed there).
        let h = 1e-3;
        let p1 = c + glam::DQuat::from_axis_angle(ax, h) * (p - c);
        let (g0, g1) = (proj.screen(p)? - cs, proj.screen(p1)? - cs);
        let rate = g0.perp_dot(g1).datan2(g0.dot(g1)) / h;
        (rate.abs() > 0.2).then_some(swept / rate)
    }

    /// Joint motion that best moves the point `p` (on the body) by `want` pixels on screen.
    fn joint_step(&self, mech: &Mechanism, proj: &Projector, p: DVec3, want: DVec2) -> f64 {
        let b = &mech.bodies[self.body as usize];
        let pose = mech.poses[self.body as usize];
        let (v, max) = match (b.axis, b.slide, b.parent) {
            (Some(a), ..) => (pose.transform_vector3(a.dir).normalize().cross(p - pose.transform_point3(a.point)), MAX_TURN),
            (None, Some(s), Some(parent)) => (mech.poses[parent as usize].transform_vector3(s), MAX_SLIDE),
            _ => return 0.0,
        };
        // Pixels the point moves per unit of the joint.
        let h = 0.01 / v.length().max(1e-9);
        let (Some(s0), Some(s1)) = (proj.screen(p), proj.screen(p + v * h)) else { return 0.0 };
        let s = (s1 - s0) / h;
        let s2 = s.length_squared();
        if s2 < 1.0 {
            return 0.0;
        }
        (want.dot(s) / s2).clamp(-max, max)
    }

    /// Whether the grabbed body slides a driving ring or a sliding gear.
    fn is_lever(&self, mech: &Mechanism) -> bool {
        (0..mech.shifts.len()).any(|ri| mech.shift_lever(ri) == Some(self.body)) || mech.slides_gears(self.body)
    }

    /// Puts back the drivers the drag replaced. (The train stays where the drag left it, except
    /// that a gearbox lever clicks into its nearest detent.)
    pub fn release(self, mech: &mut Mechanism) {
        mech.settle_shifts(self.body);
        mech.drivers = self.saved;
        mech.rebuild_islands();
    }
}

/// Makes `body` the only driver besides `keep`, at `speed`. Every candidate is in the dragged
/// body's island, which is already driven, and `keep` stays as it was, so the islands need no
/// rebuild.
fn drive(mech: &mut Mechanism, keep: &[Driver], body: BodyId, speed: f64) {
    drive_against(mech, keep, body, speed, None);
}

/// The same, turning against `reference` (body, axis) instead of its own joint.
fn drive_against(mech: &mut Mechanism, keep: &[Driver], body: BodyId, speed: f64, reference: Option<(BodyId, DVec3)>) {
    mech.drivers = keep.to_vec();
    mech.drivers.push(Driver { body, speed, reference });
}

/// How much a drag gears up turning `body`: a linear actuator's input so that a turn moves its
/// piston a quarter of its stroke ([`DriveDrag::gear`]).
pub fn screw_gear(mech: &Mechanism, body: BodyId) -> f64 {
    mech.screws.iter().find(|s| s.input == body).map_or(1.0, |s| ((s.travel.1 - s.travel.0) / (4.0 * s.lead.abs())).max(1.0))
}

/// A handle's sleeve is at most this wide across (LDU of radius): a pin joiner or a bush, not a
/// wheel.
const SLEEVE_RADIUS: f64 = 11.0;

/// The body a hand on `body` moves: `body` itself, or, when it is a handle (a plain round sleeve,
/// such as a pin joiner, that only spins on a pin of a part that itself moves, with nothing on it),
/// the part it sits on. Spinning such a sleeve shows nothing and moves nothing; pushed sideways it
/// carries its crank round. `parts` are the graph's parts.
pub fn handle_arm(mech: &Mechanism, parts: &[kb_connect::PartInst], body: BodyId) -> BodyId {
    let Some(b) = mech.bodies.get(body as usize) else { return body };
    let (Some(k), Some(axis), Some(parent), [part]) = (b.coord, b.axis, b.parent, b.parts.as_slice()) else { return body };
    // The part it sits on moves: it, or something it hangs from, has a joint of its own.
    let mut up = Some(parent);
    let mut carried = false;
    while let Some(p) = up.filter(|&p| p != mech.ground) {
        let pb = &mech.bodies[p as usize];
        carried |= pb.coord.is_some() || pb.slide_coord.is_some();
        up = pb.parent;
    }
    // Nothing turns with it: no part hangs from it, no gear, spring, motor or loop.
    let alone = b.slide_coord.is_none()
        && mech.islands[mech.island_of[k]].coords.len() == 1
        && !mech.bodies.iter().any(|o| o.parent == Some(body))
        && !mech.couplings.iter().any(|c| c.a == body || c.b == body)
        && !mech.springs.iter().any(|s| s.points().any(|(o, _)| o == body))
        && !mech.motors.iter().any(|m| m.output == body || m.housing == body);
    // Round about the line it turns on, and no wider than a pin joiner.
    let sleeve = parts.get(*part as usize).and_then(kb_connect::round_part).is_some_and(|(line, radius, _)| {
        radius <= SLEEVE_RADIUS && line.dir.dot(axis.dir).abs() > 0.999 && (line.point - axis.point).reject_from(axis.dir).length() < 0.5
    });
    if carried && alone && sleeve { parent } else { body }
}

/// `body`'s turning axis (rest coordinates).
fn b_axis(mech: &Mechanism, body: BodyId) -> DVec3 {
    mech.bodies[body as usize].axis.map_or(DVec3::Z, |a| a.dir)
}

/// Whether `body` turns on a part that turns on the same axis in a part that stands still (a
/// beam on a pin free in a frame hole): its own joint alone does not say where it is.
fn on_a_spinning_pin(mech: &Mechanism, body: BodyId) -> bool {
    let b = &mech.bodies[body as usize];
    let (Some(axis), Some(p)) = (b.axis, b.parent) else { return false };
    let pb = &mech.bodies[p as usize];
    let (Some(paxis), Some(_)) = (pb.axis, pb.coord) else { return false };
    let grounded = pb.parent == Some(mech.ground);
    let coaxial = axis.dir.dot(paxis.dir).abs() > 0.999 && (axis.point - paxis.point).reject_from(paxis.dir).length() < 0.5;
    grounded && coaxial
}

/// A body of `grabbed`'s train that can turn both ways from here: the drivers the drag replaced
/// and motors first, then geared bodies, then the rest.
fn find_crank(mech: &Mechanism, grabbed: BodyId, saved: &[Driver]) -> Option<BodyId> {
    let island = mech.island_of[mech.bodies[grabbed as usize].coord?];
    let isl = &mech.islands[island];
    let geared = isl.couplings.iter().flat_map(|&ci| [mech.couplings[ci].a, mech.couplings[ci].b]);
    let all = isl.coords.iter().map(|&k| mech.coord_body[k]);
    let mut seen = Vec::new();
    saved
        .iter()
        .map(|d| d.body)
        .chain(mech.motors.iter().map(|m| m.output))
        .chain(geared)
        .chain(all)
        .filter(|&b| {
            let body = &mech.bodies[b as usize];
            let ok = b != grabbed && body.axis.is_some() && body.coord.is_some_and(|k| mech.island_of[k] == island) && !seen.contains(&b);
            seen.push(b);
            ok
        })
        .take(MAX_CRANKS)
        .find(|&b| turns_on(mech, b))
}

/// `body` can be driven a little way both ways from the current pose.
fn turns_on(mech: &Mechanism, body: BodyId) -> bool {
    let Some(k) = mech.bodies[body as usize].coord else { return false };
    [1.0, -1.0].into_iter().all(|speed| {
        let mut m = mech.clone();
        drive(&mut m, &[], body, speed);
        (0..4).all(|_| {
            m.step(0.02);
            m.islands[m.island_of[k]].state == IslandState::Moving
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DAffine3;
    use kb_connect::PartInst;
    use kb_math::camera::OrbitCamera;
    use kb_partdata::{Conn, ConnKind, FeatureR, GearKind, Gender, ResolvedPart, SecKind, Section};
    use std::f64::consts::FRAC_PI_2;
    use std::sync::Arc;

    fn cyl(x: f64, gender: Gender, kind: SecKind, len: f64) -> Conn {
        Conn {
            id: "c".into(),
            spins: false,
            group: None,
            origin: DVec3::new(x, 0.0, -30.0),
            axis: DVec3::Z,
            kind: ConnKind::Cyl {
                gender,
                sections: vec![Section { kind, radius: 6.0, length: len }],
                caps: (false, false),
                friction: false,
            },
        }
    }

    fn part(conns: Vec<Conn>, features: Vec<FeatureR>) -> PartInst {
        PartInst {
            xform: DAffine3::IDENTITY,
            data: Arc::new(ResolvedPart { conns, features, dropped: 0, takes_studs: None, link: None, under: Default::default() }),
            bounds: None,
        }
    }

    /// A 24-tooth gear on a shaft in a frame hole at x.
    fn geared_shaft(x: f64) -> PartInst {
        let gear = FeatureR::Gear {
            id: "g".into(),
            teeth: 24,
            kind: GearKind::Spur,
            center: DVec3::new(x, 0.0, 0.0),
            axis: DVec3::Z,
            pitch_radius: 30.0,
            face_width: 9.5,
            ref_dir: DVec3::X,
            tooth_phase_deg: 0.0,
        };
        part(vec![cyl(x, Gender::Male, SecKind::Axle, 40.0)], vec![gear])
    }

    /// Two meshing gears along X and the bodies of the two shafts.
    fn pair() -> (Mechanism, BodyId, BodyId) {
        let parts = [
            part(vec![cyl(0.0, Gender::Female, SecKind::Round, 20.0), cyl(60.0, Gender::Female, SecKind::Round, 20.0)], vec![]),
            geared_shaft(0.0),
            geared_shaft(60.0),
        ];
        let g = kb_connect::build(&parts);
        let m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
        let body = |p: u32| m.bodies.iter().position(|b| b.parts.contains(&p)).unwrap() as BodyId;
        let (a, b) = (body(1), body(2));
        (m, a, b)
    }

    fn projector(yaw: f32) -> Projector {
        let cam = OrbitCamera { target: glam::Vec3::ZERO, yaw, pitch: 0.0, distance: 400.0, ..Default::default() };
        Projector::new(cam.view_proj(1.0), 0.0, 0.0, 800.0, 800.0)
    }

    fn angle(m: &Mechanism, b: BodyId) -> f64 {
        m.q[m.bodies[b as usize].coord.unwrap()]
    }

    /// A bar with pins and holes along Z at (x, y, z).
    fn bar(pins: &[(f64, f64, f64)], holes: &[(f64, f64, f64)]) -> PartInst {
        let at = |&(x, y, z): &(f64, f64, f64), gender| Conn {
            id: "c".into(),
            spins: false,
            group: None,
            origin: DVec3::new(x, y, z),
            axis: DVec3::Z,
            kind: ConnKind::Cyl {
                gender,
                sections: vec![Section { kind: SecKind::Round, radius: 6.0, length: 20.0 }],
                caps: (false, false),
                friction: false,
            },
        };
        part(pins.iter().map(|p| at(p, Gender::Male)).chain(holes.iter().map(|h| at(h, Gender::Female))).collect(), vec![])
    }

    /// Crank-rocker 4-bar: ground pivots (0,0) and (60,0), crank 20, coupler 60, rocker 40. The
    /// rocker swings; at each end of its swing crank and coupler line up. (crank, rocker bodies)
    fn four_bar() -> (Mechanism, BodyId, BodyId) {
        let b0 = DVec3::new(0.0, 20.0, 0.0);
        // Coupler/rocker joint for crank angle 90°: 60 from b0 and 40 from (60, 0).
        let (d, r0, r1) = (DVec3::new(60.0, 0.0, 0.0), 60.0, 40.0);
        let dist = b0.distance(d);
        let a = (r0 * r0 - r1 * r1 + dist * dist) / (2.0 * dist);
        let m = b0 + (d - b0) * (a / dist);
        let c0 = m + DVec3::new(-(d - b0).y, (d - b0).x, 0.0) / dist * (r0 * r0 - a * a).sqrt();
        let parts = [
            bar(&[], &[(0.0, 0.0, -30.0), (60.0, 0.0, -30.0)]),
            bar(&[(0.0, 0.0, -30.0)], &[(b0.x, b0.y, -10.0)]),
            bar(&[(b0.x, b0.y, -10.0)], &[(c0.x, c0.y, 10.0)]),
            bar(&[(60.0, 0.0, -30.0), (c0.x, c0.y, 10.0)], &[]),
        ];
        let g = kb_connect::build(&parts);
        let m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
        assert_eq!(m.closures.len(), 1, "one loop");
        let body = |p: u32| m.bodies.iter().position(|b| b.parts.contains(&p)).unwrap() as BodyId;
        let (c, r) = (body(1), body(3));
        (m, c, r)
    }

    #[test]
    fn a_hand_on_a_cranks_handle_moves_the_crank() {
        // A frame hole at the origin, a crank on a pin in it with a pin 40 out, and on that pin a
        // sleeve (round, radius `r`) that only spins.
        let sleeve = |r: f64| PartInst {
            bounds: Some((DVec3::new(40.0 - r, -r, -10.0), DVec3::new(40.0 + r, r, 10.0))),
            ..bar(&[], &[(40.0, 0.0, -10.0)])
        };
        let model = |r: f64| {
            let parts = vec![bar(&[], &[(0.0, 0.0, -30.0)]), bar(&[(0.0, 0.0, -30.0), (40.0, 0.0, -10.0)], &[]), sleeve(r)];
            let g = kb_connect::build(&parts);
            let m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
            let body = |p: u32| m.bodies.iter().position(|b| b.parts.contains(&p)).unwrap() as BodyId;
            let (crank, handle) = (body(1), body(2));
            assert_ne!(crank, handle, "the sleeve spins on its pin");
            (m, parts, crank, handle)
        };
        let (m, parts, crank, handle) = model(10.0);
        assert_eq!(handle_arm(&m, &parts, handle), crank);
        // The crank itself, and a wheel on the same pin, are driven as they are.
        assert_eq!(handle_arm(&m, &parts, crank), crank);
        let (m, parts, _, wheel) = model(30.0);
        assert_eq!(handle_arm(&m, &parts, wheel), wheel);
        // A sleeve on a pin of the frame spins by itself: nothing carries it.
        let parts = vec![bar(&[(40.0, 0.0, -10.0)], &[]), sleeve(10.0)];
        let g = kb_connect::build(&parts);
        let m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
        let lone = m.bodies.iter().position(|b| b.parts.contains(&1)).unwrap() as BodyId;
        assert_eq!(handle_arm(&m, &parts, lone), lone);
    }

    #[test]
    fn pushing_a_rocker_on_at_the_end_of_its_swing_does_nothing() {
        let (mut m, crank, rocker) = four_bar();
        let proj = projector(0.0);
        let at = proj.screen(DVec3::new(60.0, 20.0, 0.0)).unwrap();
        let mut d = DriveDrag::grab(&mut m, rocker, DVec3::new(60.0, 20.0, 0.0), 20.0, &proj, at).unwrap();
        let (kc, kr) = (m.bodies[crank as usize].coord.unwrap(), m.bodies[rocker as usize].coord.unwrap());
        for _ in 0..3000 {
            d.turn(&mut m, 0.01, 1.0 / 60.0);
        }
        assert!(d.end.is_some(), "stopped at the end of its swing");
        assert!(d.crank.is_none());
        let (rocker_at, crank_at) = (m.q[kr], m.q[kc]);
        for _ in 0..100 {
            assert_eq!(d.turn(&mut m, 0.01, 1.0 / 60.0), 0.0);
        }
        assert_eq!((m.q[kr], m.q[kc]), (rocker_at, crank_at), "pushing on moves nothing");
        assert!(m.q[kc].abs() < std::f64::consts::PI, "the crank did not go round: {:.2}", m.q[kc]);
    }

    #[test]
    fn following_a_rockers_swing_back_and_forth_turns_the_crank_round() {
        // The drag turns back at each end of the swing: the crank carries on its way through each
        // dead point, so it goes round and round in one direction.
        let (mut m, crank, rocker) = four_bar();
        let proj = projector(0.0);
        let at = proj.screen(DVec3::new(60.0, 20.0, 0.0)).unwrap();
        let mut d = DriveDrag::grab(&mut m, rocker, DVec3::new(60.0, 20.0, 0.0), 20.0, &proj, at).unwrap();
        let (kc, kr) = (m.bodies[crank as usize].coord.unwrap(), m.bodies[rocker as usize].coord.unwrap());
        let (mut lo, mut hi) = (0.0f64, 0.0f64);
        let mut way = 1.0;
        let mut turns = 0;
        let mut prev = m.q[kc];
        let mut back = 0;
        let mut stuck_before = false;
        for frame in 0..6000 {
            if d.end.is_some_and(|(w, _)| w == way) {
                way = -way;
                turns += 1;
            }
            d.turn(&mut m, 0.01 * way, 1.0 / 60.0);
            // Stuck only on the frame that meets an end.
            let stuck = m.islands[m.island_of[kr]].state == IslandState::Bound;
            assert!(!(stuck && stuck_before), "frame {frame}");
            stuck_before = stuck;
            (lo, hi) = (lo.min(m.q[kr]), hi.max(m.q[kr]));
            // Once it has gone through a dead point, the crank never turns back.
            if turns > 0 && (m.q[kc] - prev) * m.q[kc].signum() < -1e-9 {
                back += 1;
            }
            prev = m.q[kc];
        }
        assert!(turns >= 4, "{turns} ends");
        assert!(m.q[kc].abs() > 2.0 * std::f64::consts::TAU, "crank turned {:.2} rad", m.q[kc]);
        assert!(back < 5, "the crank turned back {back} times");
        // The rocker swung to both ends and back, never further than a rocker can.
        assert!(hi - lo > 0.5 && hi - lo < std::f64::consts::PI, "rocker swung {lo:.3}..{hi:.3}");
        d.release(&mut m);
        assert!(m.drivers.is_empty());
    }

    #[test]
    fn rays_go_back_through_their_pixel() {
        let proj = projector(0.7);
        let px = DVec2::new(250.0, 610.0);
        let (o, d) = proj.ray(px);
        assert!((proj.screen(o + d * 300.0).unwrap() - px).length() < 1e-3);
    }

    #[test]
    fn cranking_a_gear_a_quarter_turn_turns_its_mate_back() {
        // Looking down the axles: grab the first gear's rim and walk the pointer a quarter round.
        let (mut m, a, b) = pair();
        let proj = projector(0.0);
        let centre = proj.screen(DVec3::ZERO).unwrap();
        let rim = proj.screen(DVec3::new(25.0, 0.0, 0.0)).unwrap() - centre;
        let mut d = DriveDrag::grab(&mut m, a, DVec3::ZERO, 30.0, &proj, centre + rim).unwrap();
        // Screen-space a quarter turn, in many small moves (each well under MAX_TURN).
        for i in 1..=60 {
            let t = FRAC_PI_2 * f64::from(i) / 60.0;
            let p = centre + DVec2::new(rim.x * t.dcos(), -rim.x * t.dsin());
            d.drag(&mut m, &proj, p, 1.0 / 60.0, Pace::default());
        }
        for _ in 0..10 {
            d.drag(&mut m, &proj, centre + DVec2::new(0.0, -rim.x), 1.0 / 60.0, Pace::default());
        }
        let (qa, qb) = (angle(&m, a), angle(&m, b));
        assert!((qa.abs() - FRAC_PI_2).abs() < 0.02, "driven gear turned {qa}");
        assert!((qa + qb).abs() < 1e-6, "mate turned {qb}, driven {qa}");
        // Letting go hands the train back to its old drivers (none): it stops.
        d.release(&mut m);
        assert!(m.drivers.is_empty());
        assert!(m.qd.iter().all(|&v| v == 0.0));
    }

    #[test]
    fn a_turn_of_the_pointer_on_an_actuators_input_moves_its_piston_a_quarter_stroke() {
        // A shaft in the frame (the input) and a rod sliding along Z beside it, tied by a screw of
        // 3 LDU a turn over 60 LDU of travel: geared up five times.
        let rod = part(vec![cyl(40.0, Gender::Male, SecKind::Axle, 40.0)], vec![]);
        let parts = [part(vec![cyl(0.0, Gender::Female, SecKind::Round, 20.0)], vec![]), geared_shaft(0.0), rod];
        let line = kb_connect::Line3 { point: DVec3::new(40.0, 0.0, 0.0), dir: DVec3::Z };
        let ov = kb_connect::Overrides {
            joints: vec![kb_connect::JointOverride { a: 0, b: 2, kind: kb_connect::ForcedJoint::Slide(Some(line)) }],
            ..Default::default()
        };
        let (g, _) = kb_connect::build_with(&parts, &[], &ov);
        let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
        let body = |p: u32| m.bodies.iter().position(|b| b.parts.contains(&p)).unwrap() as BodyId;
        let (input, rod) = (body(1), body(2));
        m.add_screw(kb_mech::screw::ScrewCoupling { body: m.ground, input, rod, line, lead: 3.0, travel: (-30.0, 30.0) });
        assert_eq!(screw_gear(&m, input), 5.0);
        // The pointer once round the input, seen along its axis.
        let proj = projector(0.0);
        let c = proj.screen(DVec3::ZERO).unwrap();
        let at = |k: f64| c + DVec2::new(k.cos(), k.sin()) * 60.0;
        let mut d = DriveDrag::grab(&mut m, input, DVec3::ZERO, 10.0, &proj, at(0.0)).unwrap();
        for i in 1..=120 {
            d.drag(&mut m, &proj, at(std::f64::consts::TAU * f64::from(i) / 120.0), 1.0 / 60.0, Pace::default());
        }
        assert!((m.screw_out(0).abs() - 15.0).abs() < 0.5, "{}", m.screw_out(0));
    }

    #[test]
    fn a_still_pointer_holds_the_train_still() {
        let (mut m, a, _) = pair();
        let proj = projector(0.0);
        let at = proj.screen(DVec3::new(25.0, 0.0, 0.0)).unwrap();
        let mut d = DriveDrag::grab(&mut m, a, DVec3::ZERO, 30.0, &proj, at).unwrap();
        for _ in 0..30 {
            assert!(d.drag(&mut m, &proj, at, 1.0 / 60.0, Pace::default()).abs() < 1e-9);
        }
        assert!(angle(&m, a).abs() < 1e-9);
    }

    #[test]
    fn an_edge_on_gear_rolls_with_the_drag_and_its_speed_follows_the_drag_speed() {
        // Looking along X at the axles' side: dragging down over the gear rolls it, steadily.
        let (mut m, a, b) = pair();
        m.set_driver(b, 1.0);
        let proj = projector(FRAC_PI_2 as f32);
        let start = proj.screen(DVec3::ZERO).unwrap();
        let mut d = DriveDrag::grab(&mut m, a, DVec3::ZERO, 30.0, &proj, start).unwrap();
        assert_eq!(m.drivers.len(), 1, "the drag is the only driver");
        let mut speeds = Vec::new();
        for i in 1..=40 {
            speeds.push(d.drag(&mut m, &proj, start + DVec2::new(0.0, 3.0 * f64::from(i)), 1.0 / 60.0, Pace::default()));
        }
        let qa = angle(&m, a);
        assert!(qa.abs() > 1.0, "rolled {qa}");
        let first = speeds[0];
        assert!(speeds.iter().all(|s| (s - first).abs() < 0.05 * first.abs()), "{speeds:?}");
        // Twice the drag speed, twice the turning speed.
        let fast = d.drag(&mut m, &proj, start + DVec2::new(0.0, 126.0), 1.0 / 60.0, Pace::default());
        assert!((fast / first - 2.0).abs() < 0.1, "{fast} vs {first}");
        d.release(&mut m);
        assert_eq!(m.drivers, vec![Driver { body: b, speed: 1.0, reference: None }]);
    }

    #[test]
    fn a_drag_far_from_the_part_turns_it_no_faster_than_the_pointer_and_a_still_pointer_holds() {
        // Grab the rim, then carry the pointer far out and hold it there: the gear turns only
        // while the pointer moves, not on and on toward a point it can never reach.
        let (mut m, a, _) = pair();
        let proj = projector(0.0);
        let centre = proj.screen(DVec3::ZERO).unwrap();
        let rim = proj.screen(DVec3::new(25.0, 0.0, 0.0)).unwrap();
        let mut d = DriveDrag::grab(&mut m, a, DVec3::ZERO, 30.0, &proj, rim).unwrap();
        let far = centre + (rim - centre) * 6.0 + DVec2::new(0.0, -300.0);
        for i in 1..=30 {
            let p = rim.lerp(far, f64::from(i) / 30.0);
            d.drag(&mut m, &proj, p, 1.0 / 60.0, Pace::default());
        }
        let after = angle(&m, a);
        for _ in 0..60 {
            d.drag(&mut m, &proj, far, 1.0 / 60.0, Pace::default());
        }
        assert!((angle(&m, a) - after).abs() < 1e-9, "held still: {} then {}", after, angle(&m, a));
        assert!(after.abs() < std::f64::consts::PI, "turned {after}: about as far as the pointer went round");
        // Going half a radian round out there turns the gear half a radian, as near the rim.
        let r = far - centre;
        for i in 1..=30 {
            let t = 0.5 * f64::from(i) / 30.0;
            let p = centre + DVec2::new(r.x * t.dcos() + r.y * t.dsin(), -r.x * t.dsin() + r.y * t.dcos());
            d.drag(&mut m, &proj, p, 1.0 / 60.0, Pace::default());
        }
        assert!(((angle(&m, a) - after).abs() - 0.5).abs() < 0.01, "turned {} for 0.5 round", angle(&m, a) - after);
    }

    #[test]
    fn shift_turns_a_quarter_as_far_and_alt_snaps_to_steps() {
        let walk = |pace: Pace| {
            let (mut m, a, _) = pair();
            let proj = projector(0.0);
            let centre = proj.screen(DVec3::ZERO).unwrap();
            let rim = proj.screen(DVec3::new(25.0, 0.0, 0.0)).unwrap() - centre;
            let mut d = DriveDrag::grab(&mut m, a, DVec3::ZERO, 30.0, &proj, centre + rim).unwrap();
            let mut seen = Vec::new();
            for i in 1..=60 {
                let t = 1.2 * f64::from(i) / 60.0;
                d.drag(&mut m, &proj, centre + DVec2::new(rim.x * t.dcos(), -rim.x * t.dsin()), 1.0 / 60.0, pace);
                seen.push(angle(&m, a));
            }
            seen
        };
        let plain = *walk(Pace::default()).last().unwrap();
        let fine = *walk(Pace::from_modifiers(true, false, false)).last().unwrap();
        assert!((plain.abs() - 1.2).abs() < 0.05, "follows the pointer: {plain}");
        assert!((fine / plain - 0.25).abs() < 0.01, "Shift: a quarter: {fine} vs {plain}");
        let fast = *walk(Pace::from_modifiers(false, true, false)).last().unwrap();
        assert!((fast / plain - 4.0).abs() < 0.05, "Ctrl: four times: {fast} vs {plain}");
        let step = 15f64.to_radians();
        for q in walk(Pace::from_modifiers(false, false, true)) {
            assert!(((q / step).round() * step - q).abs() < 1e-6, "Alt: on a 15° step: {}", q.to_degrees());
        }
    }
}
