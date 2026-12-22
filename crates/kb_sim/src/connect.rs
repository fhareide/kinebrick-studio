//! Connect (Build): a point on a pin, hole, axle, stud or anti-stud of the part being moved is
//! brought onto a point on another part's, and whatever has to move to make that happen moves.
//!
//! - Points: one at a connector's middle, or along an axle, a bar or a deep hole one per grid step
//!   ([`connectors_of`]); a stud's base, and each anti-stud under a brick or plate.
//! - The moving side, joined to nothing that reaches the frame (a loose group), moves whole: the
//!   point onto the point, the axes lined up (a pin either way round in its hole, a stud upright
//!   under its anti-stud), turned about them square to the other part and then by quarter turns
//!   asked for ([`Choice`] `roll`). The rest of what is moved with it (a submodel) comes along.
//! - A moving side the mechanism holds (a beam on a crank, an arm on a pin) moves by its joints,
//!   the rest of its linkage following, as little as it can ([`Mechanism::close_gap_holding`]).
//!
//! The joint itself comes from the geometry once the parts are where they meet.

use crate::linkage::moved_bodies;
use crate::model::Model;
use glam::{DAffine3, DMat3, DQuat, DVec3};
use kb_connect::Line3;
use kb_editor::snap::PortKind;
use kb_mech::{BodyId, Mechanism};
use kb_partdata::{Gender, SecKind, Section};

/// A connection that leaves more than this gap (LDU) did not close.
pub const CLOSED: f64 = 0.5;
/// A body moved less than this (LDU, and radians in its matrix) by a solve stays put.
const NOISE: f64 = 1e-3;
/// Cylinders this short (LDU) are left out (stud-like rings).
const SHORT: f64 = 4.5;
/// Points along a connector are never closer than this (LDU, half a bush).
pub const MIN_STEP: f64 = 5.0;

/// What a point is on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// A pin, axle, bar or hole.
    Cyl,
    /// A stud (male) or an anti-stud (female): they go together upright.
    Stud,
}

/// A point to connect by, on a pin, hole, axle, stud or anti-stud of a part.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Conn {
    /// The graph part, which of its connectors (as [`kb_editor::snap::ports`] lists them) and
    /// which point along it.
    pub part: u32,
    pub index: usize,
    pub point: usize,
    pub kind: Kind,
    pub gender: Gender,
    /// It has an axle section (a cross axle, or an axle hole).
    pub axle: bool,
    /// Its axis from where it starts (model space, at rest), and its length.
    pub line: Line3,
    pub length: f64,
    /// How far along the axis the point is.
    pub at: f64,
    /// The part's turn (model space, at rest), to square the moved part to.
    pub rot: DMat3,
}

impl Conn {
    /// Its axis where the mechanism has its body now.
    pub fn world(&self, m: &Model) -> Line3 {
        let pose = m.body_of_part(self.part).and_then(|b| m.mech.as_ref().map(|x| x.poses[b as usize])).unwrap_or(DAffine3::IDENTITY);
        Line3 { point: pose.transform_point3(self.line.point), dir: (pose.matrix3 * self.line.dir).normalize_or_zero() }
    }

    /// The point where the mechanism has its body now.
    pub fn middle(&self, m: &Model) -> DVec3 {
        let w = self.world(m);
        w.point + w.dir * self.at
    }
}

/// The grid step points along a connector are spaced by: the building grid's step across, but
/// never under [`MIN_STEP`] (a free grid takes that).
pub fn step_of(across: f64) -> f64 {
    if across < MIN_STEP { MIN_STEP } else { across }
}

/// How many grid steps a connector `length` long is cut into: its whole length a step at a time,
/// or (under two steps) one piece.
fn steps_in(length: f64, step: f64) -> usize {
    ((length / step + 1e-6).floor() as usize).max(1)
}

/// How long each piece of a connector `length` long is: a grid step, or its whole length when it
/// is under two.
pub fn piece_length(length: f64, step: f64) -> f64 {
    if steps_in(length, step) >= 2 { step } else { length }
}

/// Where along a connector `length` long its points are: the middle of each grid step, the steps
/// end to end over it (centred, when it is not a whole number of them), or its middle when it is
/// under two steps. A point goes onto a point, so a step goes onto a step: an axle's end step onto
/// a hole's front one is flush with the hole.
pub fn points_along(length: f64, step: f64) -> Vec<f64> {
    let n = steps_in(length, step);
    if n < 2 {
        return vec![length * 0.5];
    }
    let start = (length - n as f64 * step) / 2.0;
    (0..n).map(|k| start + (k as f64 + 0.5) * step).collect()
}

/// Every point of the model's parts, `step` apart along long connectors.
pub fn connectors(m: &Model, step: f64) -> Vec<Conn> {
    m.conn.as_ref().map_or_else(Vec::new, |c| connectors_of(&c.parts, step))
}

/// Every point of `parts`' pins, holes, axles, studs and anti-studs, `step` apart along long
/// connectors.
pub fn connectors_of(parts: &[kb_connect::PartInst], step: f64) -> Vec<Conn> {
    let mut out = Vec::new();
    for (p, inst) in parts.iter().enumerate() {
        let rot = inst.xform.matrix3;
        let ports = kb_editor::snap::ports(&inst.data, inst.bounds);
        for (index, port) in ports.iter().enumerate() {
            // A stud's socket that is also a short hole in the data (an antenna's base) is one
            // point, the anti-stud's.
            if matches!(&port.kind, PortKind::Female { sections, .. } if stud_socket(sections))
                && ports.iter().any(|p| p.kind == PortKind::AntiStud && p.origin.distance(port.origin) < 0.5)
            {
                continue;
            }
            let (kind, gender, axle, length) = match &port.kind {
                PortKind::Male { sections } | PortKind::Female { sections, .. } => {
                    let gender = if matches!(port.kind, PortKind::Male { .. }) { Gender::Male } else { Gender::Female };
                    (Kind::Cyl, gender, sections.iter().any(|s| s.kind == SecKind::Axle), port.length())
                }
                PortKind::Stud => (Kind::Stud, Gender::Male, false, 0.0),
                PortKind::AntiStud => (Kind::Stud, Gender::Female, false, 0.0),
            };
            let line = Line3 { point: inst.xform.transform_point3(port.origin), dir: (rot * port.axis).normalize_or_zero() };
            if kind == Kind::Cyl && length <= SHORT {
                // A short clip a stud's width (an old piston block's, on its rod's side knobs)
                // takes a stud from either side: an anti-stud at each end, facing in.
                if stud_clip(&inst.data, port) {
                    let far = Line3 { point: line.point + line.dir * length, dir: -line.dir };
                    // Two clips on one axis (a piston block's, either side of its rod's knobs)
                    // take their studs from between them: only each one's inner end.
                    let other = ports.iter().enumerate().find_map(|(j, q)| {
                        let coaxial = q.axis.cross(port.axis).length() < 1e-3 && (q.origin - port.origin).cross(port.axis).length() < 0.5;
                        (j != index && coaxial && q.origin.distance(port.origin) > 0.5 && stud_clip(&inst.data, q))
                            .then(|| inst.xform.transform_point3(q.origin + q.axis * q.length() * 0.5))
                    });
                    let inner =
                        |l: &Line3| other.is_none_or(|o| l.point.distance(o) <= line.point.distance(o).min(far.point.distance(o)) + 1e-6);
                    for (point, line) in [line, far].into_iter().enumerate().filter(|(_, l)| inner(l)) {
                        out.push(Conn {
                            part: p as u32,
                            index,
                            point,
                            kind: Kind::Stud,
                            gender: Gender::Female,
                            axle: false,
                            line,
                            length: 0.0,
                            at: 0.0,
                            rot,
                        });
                    }
                }
                continue;
            }
            let along = if kind == Kind::Stud { vec![0.0] } else { points_along(length, step) };
            for (point, at) in along.into_iter().enumerate() {
                out.push(Conn { part: p as u32, index, point, kind, gender, axle, line, length, at, rot });
            }
        }
    }
    out
}

/// A port that is one of the part's clips (LDCad's `SNAP_CLP`) a stud fits: round, a stud's width.
fn stud_clip(data: &kb_partdata::ResolvedPart, port: &kb_editor::snap::Port) -> bool {
    matches!(&port.kind, PortKind::Female { sections, .. } if matches!(sections.as_slice(), [s] if s.kind == SecKind::Round && (s.radius - 6.0).abs() < 0.5))
        && data.conns.iter().any(|c| {
            matches!(c.kind, kb_partdata::ConnKind::Cyl { gender: Gender::Female, friction: true, .. })
                && c.origin.distance(port.origin) < 1e-6
                && c.axis.normalize_or_zero().dot(port.axis) > 0.999
        })
}

/// A round hole a stud's width and no deeper than a plate.
fn stud_socket(sections: &[Section]) -> bool {
    matches!(sections, [s] if s.kind == SecKind::Round && (s.radius - 6.0).abs() < 0.5 && s.length <= 8.0)
}

/// Whether `a` can go on `b`: a pin in a pin hole, an axle in an axle hole or a round hole, a
/// stud in an anti-stud, on another part (of its body too: a brick moves off the one it is on).
pub fn fits(m: &Model, a: &Conn, b: &Conn) -> bool {
    fits_on(m.body_of_part(a.part), m.body_of_part(b.part), a, b)
}

/// [`fits`], given the connectors' bodies.
fn fits_on(ba: Option<BodyId>, bb: Option<BodyId>, a: &Conn, b: &Conn) -> bool {
    if a.gender == b.gender || a.kind != b.kind || a.part == b.part || ba.is_none() || bb.is_none() {
        return false;
    }
    let (male, female) = if a.gender == Gender::Male { (a, b) } else { (b, a) };
    // A round pin doesn't go in an axle hole.
    male.axle || !female.axle
}

/// The points to connect `a` onto `b` by: of the clip ends on the same axis as `a`'s (the other
/// end of a clip that takes a stud from either side, or the clip across a piston block), or as
/// `b`'s, the one facing the way the other point goes: the part keeps its facing (a piston
/// block clicked on its far clip goes on by its near one instead of turning round).
pub fn facing(m: &Model, a: &Conn, b: &Conn, conns: &[Conn]) -> (Conn, Conn) {
    let ends = |x: &Conn| -> Vec<Conn> {
        let mut v = vec![*x];
        if x.kind == Kind::Stud && x.gender == Gender::Female {
            v.extend(conns.iter().filter(|k| {
                k.part == x.part
                    && k.kind == x.kind
                    && k.gender == x.gender
                    && (k.index, k.point) != (x.index, x.point)
                    && k.line.dir.cross(x.line.dir).length() < 1e-3
                    && (k.line.point - x.line.point).cross(x.line.dir).length() < 0.5
            }));
        }
        v
    };
    let (ea, eb) = (ends(a), ends(b));
    let mut best = (*a, *b);
    let mut most = a.world(m).dir.dot(b.world(m).dir);
    for x in &ea {
        for y in &eb {
            let d = x.world(m).dir.dot(y.world(m).dir);
            if d > most + 1e-6 {
                (best, most) = ((*x, *y), d);
            }
        }
    }
    best
}

/// One way to connect them: the mechanism with the parts moved, and the gap left (LDU).
#[derive(Debug, Clone)]
pub struct Choice {
    pub trial: Mechanism,
    pub gap: f64,
    /// How many bodies move (or parts, moving within their body).
    pub moved: usize,
    /// Graph parts moving on their own, within the body they are on (a brick off the brick it is
    /// on, onto another of the same body), and where each is now: replacing its body's pose.
    pub parts: Vec<(u32, DAffine3)>,
}

impl Choice {
    pub fn closed(&self) -> bool {
        self.gap < CLOSED
    }
}

/// The root of `b`'s tree.
fn root(mech: &Mechanism, mut b: BodyId) -> BodyId {
    while let Some(p) = mech.bodies[b as usize].parent {
        b = p;
    }
    b
}

/// The root `b` moves with when it is loose (joined to nothing that reaches the frame), else
/// `None`.
fn loose_root(mech: &Mechanism, b: BodyId) -> Option<BodyId> {
    let r = root(mech, b);
    (r != mech.ground && !mech.bodies[r as usize].grounded).then_some(r)
}

/// The bodies `from` and those built onto them (below them in the joint tree), but none that
/// `keep` hangs from or is.
fn carried(mech: &Mechanism, from: &[BodyId], keep: BodyId) -> Vec<BodyId> {
    let mut held = vec![keep];
    let mut b = keep;
    while let Some(p) = mech.bodies[b as usize].parent {
        held.push(p);
        b = p;
    }
    (0..mech.bodies.len() as BodyId)
        .filter(|&body| {
            let mut c = Some(body);
            while let Some(x) = c {
                if from.contains(&x) {
                    return !held.contains(&body);
                }
                c = mech.bodies[x as usize].parent;
            }
            false
        })
        .collect()
}

/// A point as placed: its axis, how far along it the point is, and its part's turn.
#[derive(Debug, Clone, Copy)]
pub struct Placed {
    pub line: Line3,
    pub at: f64,
    pub rot: DMat3,
}

impl Placed {
    fn point(&self) -> DVec3 {
        self.line.point + self.line.dir * self.at
    }
}

/// The way `x`'s axis goes on `y`'s: the same way for studs (upright), else the nearer way.
fn way_onto(x: &Placed, y: &Placed, stud: bool) -> DVec3 {
    if !stud && x.line.dir.dot(y.line.dir) < 0.0 { -y.line.dir } else { y.line.dir }
}

/// The rigid move putting point `x` on point `y`: the axes lined up, turned about them square to
/// `y`'s part (the least turn that does), then `roll` quarter turns more.
pub fn mate(x: &Placed, y: &Placed, stud: bool, roll: i32) -> DAffine3 {
    let axis = way_onto(x, y, stud);
    let r0 = DQuat::from_rotation_arc(x.line.dir, axis);
    // Square: the moved part's axis most across the connector onto the nearest of the other
    // part's axes across it.
    let across = |v: DVec3| v.reject_from_normalized(axis);
    let m = DMat3::from_quat(r0) * x.rot;
    let mine = [m.x_axis, m.y_axis, m.z_axis].into_iter().map(across).max_by(|a, b| a.length().total_cmp(&b.length()));
    let theirs: Vec<DVec3> = [y.rot.x_axis, y.rot.y_axis, y.rot.z_axis]
        .into_iter()
        .map(across)
        .filter(|v| v.length() > 0.5)
        .flat_map(|v| [v.normalize(), -v.normalize()])
        .collect();
    let square = match mine.filter(|v| v.length() > 1e-6).map(DVec3::normalize) {
        Some(u) => theirs.iter().map(|v| u.cross(*v).dot(axis).atan2(u.dot(*v))).min_by(|a, b| a.abs().total_cmp(&b.abs())).unwrap_or(0.0),
        None => 0.0,
    };
    let turn = square + f64::from(roll) * std::f64::consts::FRAC_PI_2;
    let r = DQuat::from_axis_angle(axis, turn) * r0;
    DAffine3::from_translation(y.point()) * DAffine3::from_quat(r) * DAffine3::from_translation(-x.point())
}

/// Moves loose root `r` (with its whole group) by `t`.
fn move_root(mech: &mut Mechanism, r: BodyId, t: DAffine3) {
    mech.root_poses[r as usize] = t * mech.root_poses[r as usize];
    mech.update_poses();
}

/// How far point `x` is from sitting on point `y` (LDU): apart, or turned away from its axis (at
/// a stud's length).
fn apart(x: &Placed, y: &Placed, stud: bool) -> f64 {
    let off = x.point().distance(y.point());
    let turn = x.line.dir.angle_between(way_onto(x, y, stud)).abs() * 20.0;
    off.max(turn)
}

/// The way to bring point `a` (of the part being moved) onto `b`, turned `roll` quarter turns
/// past square, with `with` (graph parts: a submodel's) moved along. Empty when they don't fit.
pub fn solve(m: &Model, a: &Conn, b: &Conn, roll: i32, with: &[u32]) -> Vec<Choice> {
    match (&m.mech, &m.conn) {
        (Some(mech), Some(c)) => solve_in(mech, &c.graph.cluster_of, a, b, roll, with),
        _ => Vec::new(),
    }
}

/// Close a pin/hole pair through the joints on both sides. Never pull a part
/// off its supports to make an unreachable pair look connected.
pub fn meet(m: &Model, a: &Conn, b: &Conn) -> Result<Choice, &'static str> {
    let mech = m.mech.as_deref().ok_or("Wait for the mechanism to finish loading.")?;
    let c = m.conn.as_ref().ok_or("Wait for the connections to finish loading.")?;
    let (Some(ba), Some(bb)) = (m.body_of_part(a.part), m.body_of_part(b.part)) else {
        return Err("Pick two parts with connectors.");
    };
    if ba == bb || a.kind != Kind::Cyl || !fits(m, a, b) {
        return Err("Pick a pin or axle and a matching hole on different bodies.");
    }
    // A manually added pivot can hide a physical gap. Release only that
    // pair in the trial graph, keeping every other bearing and the frame.
    let joins = |x, y| (x == ba && y == bb) || (x == bb && y == ba);
    let g = &c.graph;
    let mut trial = if g.relations.iter().any(|&(x, y, _)| joins(x, y)) {
        let mut removed = false;
        for j in &g.joints {
            if !joins(g.cluster_of[j.a as usize], g.cluster_of[j.b as usize]) {
                continue;
            }
            let selected = (j.a == a.part && j.b == b.part) || (j.b == a.part && j.a == b.part);
            if !selected
                || !matches!(j.source, kb_connect::JointSource::Forced { inferred: None })
                || !matches!(j.kind, kb_connect::JointKind::Revolute { .. })
            {
                return Err("These bodies already share a joint. Pick two free ends.");
            }
            removed = true;
        }
        if !removed || mech.poses.iter().any(|p| !p.abs_diff_eq(DAffine3::IDENTITY, NOISE)) {
            return Err("Reset the mechanism before aligning a manually joined pair.");
        }
        let mut graph = g.clone();
        graph.relations.retain(|&(x, y, _)| !joins(x, y));
        graph.joints.retain(|j| !joins(g.cluster_of[j.a as usize], g.cluster_of[j.b as usize]));
        let mut open = Mechanism::build(&graph, &c.parts, Some(mech.ground));
        crate::overrides::apply(&m.loaded.scene, c, &mut open);
        open
    } else {
        mech.clone()
    };
    if root(&trial, ba) != root(&trial, bb) {
        return Err("Both arms need supports on the same frame. Use ordinary Connect for loose parts.");
    }
    trial.drivers.clear();
    let gap = meet_axes(&mut trial, ba, bb, a, b);
    // The trial has a temporary closure and possibly a different joint tree.
    // Only its poses belong in the preview and the undoable Connect edit.
    let mut preview = mech.clone();
    for (i, pose) in trial.poses.into_iter().enumerate() {
        let was = preview.poses[i];
        // Numerical drift on a distant hinge can produce a large translation
        // at the world origin. Check the actual parts before writing edits.
        if i != ba as usize
            && i != bb as usize
            && was.matrix3.abs_diff_eq(pose.matrix3, 1e-6)
            && mech.bodies[i].parts.iter().all(|&p| {
                let pt = c.parts[p as usize].xform.translation;
                was.transform_point3(pt).distance(pose.transform_point3(pt)) < 0.005
            })
        {
            continue;
        }
        preview.poses[i] = pose;
    }
    let moved = moved_bodies(mech, &preview).len();
    if moved == 0 && gap < CLOSED {
        return Err("Those connectors already line up.");
    }
    Ok(Choice { trial: preview, gap, moved, parts: Vec::new() })
}

fn meet_axes(t: &mut Mechanism, ba: BodyId, bb: BodyId, a: &Conn, b: &Conn) -> f64 {
    let (pin, hole, p, h) = if a.gender == Gender::Male { (a, b, ba, bb) } else { (b, a, bb, ba) };
    let mut x = pin.line;
    let mut y = hole.line;
    y.point += y.dir * hole.at;
    // Long axles have many pick points. Keep the insertion depth when the
    // hole already spans the axle, even when their grid marks are offset.
    let relative = t.poses[p as usize].inverse() * t.poses[h as usize];
    let depth = (relative.transform_point3(y.point) - x.point).dot(x.dir);
    x.point += x.dir * if (0.0..=pin.length).contains(&depth) { depth } else { pin.at };
    if x.dir.dot(relative.matrix3 * y.dir) < 0.0 {
        x.dir = -x.dir;
    }
    t.close_gap(p, h, x, y)
}

/// [`solve`] in `mech`, whose body of each graph part is `cluster_of`.
pub fn solve_in(mech: &Mechanism, cluster_of: &[BodyId], a: &Conn, b: &Conn, roll: i32, with: &[u32]) -> Vec<Choice> {
    let (Some(&ba), Some(&bb)) = (cluster_of.get(a.part as usize), cluster_of.get(b.part as usize)) else { return Vec::new() };
    if !fits_on(Some(ba), Some(bb), a, b) {
        return Vec::new();
    }
    let stud = a.kind == Kind::Stud;
    let placed_by = |x: DAffine3, c: &Conn| Placed {
        line: Line3 { point: x.transform_point3(c.line.point), dir: (x.matrix3 * c.line.dir).normalize_or_zero() },
        at: c.at,
        rot: x.matrix3 * c.rot,
    };
    let placed = |mech: &Mechanism, c: &Conn, body: BodyId| placed_by(mech.poses[body as usize], c);
    // On the same body (bricks held by their studs): the part comes off it and moves on its own,
    // with what moves with it on that body.
    if ba == bb {
        let tr = mate(&placed(mech, a, ba), &placed(mech, b, bb), stud, roll);
        let pose = tr * mech.poses[ba as usize];
        let mut parts = vec![(a.part, pose)];
        for &p in with {
            if p != a.part && p != b.part && cluster_of.get(p as usize) == Some(&ba) {
                parts.push((p, pose));
            }
        }
        let gap = apart(&placed_by(pose, a), &placed(mech, b, bb), stud);
        return vec![Choice { trial: mech.clone(), gap, moved: parts.len(), parts }];
    }
    let mut t = mech.clone();
    t.drivers.clear();
    t.rebuild_islands();
    let (la, lb) = (loose_root(&t, ba), loose_root(&t, bb));
    // A part that is itself a root (the frame's, or one welded to it) moves whole too when the
    // other is on something else: it was clicked to move it.
    let whole = la.or_else(|| (t.bodies[ba as usize].parent.is_none() && root(&t, bb) != ba).then_some(ba));
    match whole.filter(|&r| Some(r) != lb) {
        // Loose: it moves whole, and the rest of what is moved with it too.
        Some(r) => {
            let tr = mate(&placed(&t, a, ba), &placed(&t, b, bb), stud, roll);
            let mut roots = vec![r];
            for &p in with {
                if let Some(rw) = cluster_of.get(p as usize).and_then(|&bw| loose_root(&t, bw))
                    && Some(rw) != lb
                    && !roots.contains(&rw)
                {
                    roots.push(rw);
                }
            }
            for r in roots {
                move_root(&mut t, r, tr);
            }
        }
        // Held: by its joints, the other side kept where it is.
        None => {
            let (x, y) = (placed(&t, a, ba), placed(&t, b, bb));
            let (px, py) = (t.poses[ba as usize], t.poses[bb as usize]);
            let dir = way_onto(&x, &y, stud);
            let line = Line3 { point: py.inverse().transform_point3(y.point()), dir: py.matrix3.inverse() * dir };
            let to = Line3 { point: px.inverse().transform_point3(x.point()), dir: px.matrix3.inverse() * x.line.dir };
            t.close_gap_holding(bb, ba, line, to, &[bb]);
            // Its joints can't take it there (it is connected elsewhere, or along the same hole):
            // it comes off them and moves whole, with what is built onto it.
            if apart(&placed(&t, a, ba), &placed(&t, b, bb), stud) >= CLOSED {
                t = mech.clone();
                t.drivers.clear();
                let tr = mate(&placed(&t, a, ba), &placed(&t, b, bb), stud, roll);
                let mut from: Vec<BodyId> = vec![ba];
                from.extend(with.iter().filter_map(|&p| cluster_of.get(p as usize).copied()));
                for body in carried(&t, &from, bb) {
                    t.poses[body as usize] = tr * t.poses[body as usize];
                }
            }
        }
    }
    // What moved only by the solver's rounding stays where it was (it would write noise).
    for (now, was) in t.poses.iter_mut().zip(&mech.poses) {
        if now.abs_diff_eq(*was, NOISE) {
            *now = *was;
        }
    }
    let gap = apart(&placed(&t, a, ba), &placed(&t, b, bb), stud);
    let moved = moved_bodies(mech, &t).len();
    if moved == 0 && gap >= CLOSED {
        return Vec::new();
    }
    vec![Choice { trial: t, gap, moved, parts: Vec::new() }]
}

#[cfg(test)]
mod tests {
    use super::*;
    use kb_connect::PartInst;
    use kb_partdata::{ConnKind, ResolvedPart, Section};
    use std::sync::Arc;

    fn placed(p: DVec3, d: DVec3, at: f64, rot: DMat3) -> Placed {
        Placed { line: Line3 { point: p, dir: d }, at, rot }
    }

    #[test]
    fn a_point_goes_onto_the_point_its_axis_on_the_other() {
        // A 40 LDU axle along X, its point 10 from its start, onto the middle of a hole along Z.
        let axle = placed(DVec3::new(100.0, 0.0, 0.0), DVec3::X, 10.0, DMat3::IDENTITY);
        let hole = placed(DVec3::ZERO, DVec3::Z, 10.0, DMat3::IDENTITY);
        let t = mate(&axle, &hole, false, 0);
        assert!(t.transform_point3(DVec3::new(110.0, 0.0, 0.0)).abs_diff_eq(DVec3::new(0.0, 0.0, 10.0), 1e-9));
        assert!(t.transform_vector3(DVec3::X).abs_diff_eq(DVec3::Z, 1e-9));
        let x = Placed { line: Line3 { point: t.transform_point3(axle.line.point), dir: t.transform_vector3(DVec3::X) }, ..axle };
        assert!(apart(&x, &hole, false) < 1e-9);
    }

    #[test]
    fn a_brick_goes_square_onto_a_stud_and_quarter_turns_on_it() {
        // A brick turned 30° about the vertical: its anti-stud onto a stud of an unturned plate
        // (both axes up), it lands square to the plate; one quarter turn more turns it 90°.
        let skew = DMat3::from_rotation_y(std::f64::consts::FRAC_PI_6);
        let anti = placed(DVec3::new(50.0, 0.0, 50.0), DVec3::NEG_Y, 0.0, skew);
        let stud = placed(DVec3::new(10.0, -8.0, 10.0), DVec3::NEG_Y, 0.0, DMat3::IDENTITY);
        for (roll, want) in [(0, DMat3::IDENTITY), (1, DMat3::from_rotation_y(-std::f64::consts::FRAC_PI_2))] {
            let t = mate(&anti, &stud, true, roll);
            let r = t.matrix3 * skew;
            assert!(r.abs_diff_eq(want, 1e-9) || r.abs_diff_eq(want.transpose(), 1e-9), "roll {roll}: {r}");
            assert!(t.transform_point3(anti.line.point).abs_diff_eq(stud.line.point, 1e-9));
        }
        // Upright: a stud never goes in upside down.
        let flipped = placed(DVec3::ZERO, DVec3::Y, 0.0, DMat3::IDENTITY);
        assert!(mate(&flipped, &stud, true, 0).transform_vector3(DVec3::Y).abs_diff_eq(DVec3::NEG_Y, 1e-9));
    }

    #[test]
    fn connectors_have_a_point_in_each_grid_step_end_to_end_and_short_ones_their_middle() {
        assert_eq!(points_along(80.0, 10.0), [5.0, 15.0, 25.0, 35.0, 45.0, 55.0, 65.0, 75.0]);
        assert_eq!(points_along(40.0, 5.0), [2.5, 7.5, 12.5, 17.5, 22.5, 27.5, 32.5, 37.5]);
        // A 1-wide hole or a pin's half: two steps on Technic; not a whole number: centred.
        assert_eq!(points_along(20.0, 10.0), [5.0, 15.0]);
        assert_eq!(points_along(25.0, 10.0), [7.5, 17.5]);
        assert_eq!((piece_length(20.0, 10.0), piece_length(12.0, 10.0)), (10.0, 12.0));
        // A pin's half, a 1-wide hole, a short axle: their middle.
        // Under two steps: its middle.
        assert_eq!(points_along(12.0, 10.0), [6.0]);
        assert_eq!(points_along(20.0, 20.0), [10.0]);
        // The grid's step, never under half a bush.
        assert_eq!(step_of(1.0), MIN_STEP);
        assert_eq!(step_of(0.0), MIN_STEP);
        assert_eq!(step_of(10.0), 10.0);
    }

    /// A part with pins and holes (20 LDU, round) along Z from (x, y, z).
    /// A part with stud clips (a stud's width, 4 LDU long) along Z, starting at each `z`.
    fn clips(zs: &[f64]) -> PartInst {
        let conns = zs
            .iter()
            .map(|&z| kb_partdata::Conn {
                id: "c".into(),
                spins: false,
                group: None,
                origin: DVec3::new(0.0, 0.0, z),
                axis: DVec3::Z,
                kind: ConnKind::Cyl {
                    gender: Gender::Female,
                    sections: vec![Section { kind: SecKind::Round, radius: 6.0, length: 4.0 }],
                    caps: (false, false),
                    friction: true,
                },
            })
            .collect();
        PartInst {
            xform: DAffine3::IDENTITY,
            data: Arc::new(ResolvedPart { conns, features: vec![], dropped: 0, takes_studs: None, link: None, under: Default::default() }),
            bounds: None,
        }
    }

    #[test]
    fn a_clip_takes_a_stud_from_either_end_and_two_facing_clips_from_between_them() {
        let ends = |p: PartInst| -> Vec<(DVec3, DVec3)> {
            connectors_of(&[p], 10.0).iter().filter(|c| c.kind == Kind::Stud).map(|c| (c.line.point, c.line.dir)).collect()
        };
        let one = ends(clips(&[10.0]));
        assert_eq!(one.len(), 2, "{one:?}");
        // A piston block's: z -14..-10 and 10..14, the studs of what sits between going outwards.
        let mut two = ends(clips(&[-14.0, 10.0]));
        two.sort_by(|a, b| a.0.z.total_cmp(&b.0.z));
        assert_eq!(two.len(), 2, "{two:?}");
        assert!(two[0].0.abs_diff_eq(DVec3::new(0.0, 0.0, -10.0), 1e-9) && two[0].1.abs_diff_eq(DVec3::NEG_Z, 1e-9), "{two:?}");
        assert!(two[1].0.abs_diff_eq(DVec3::new(0.0, 0.0, 10.0), 1e-9) && two[1].1.abs_diff_eq(DVec3::Z, 1e-9), "{two:?}");
    }

    fn bar(pins: &[(f64, f64, f64)], holes: &[(f64, f64, f64)]) -> PartInst {
        let at = |&(x, y, z): &(f64, f64, f64), gender| kb_partdata::Conn {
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
        let conns = pins.iter().map(|p| at(p, Gender::Male)).chain(holes.iter().map(|h| at(h, Gender::Female))).collect();
        PartInst {
            xform: DAffine3::IDENTITY,
            data: Arc::new(ResolvedPart { conns, features: vec![], dropped: 0, takes_studs: None, link: None, under: Default::default() }),
            bounds: None,
        }
    }

    /// The mechanism of `parts` (part 0 the frame), its bodies, and part `p`'s connector `i`.
    fn setup(parts: &[PartInst]) -> (Mechanism, Vec<BodyId>, impl Fn(u32, usize) -> Conn) {
        let g = kb_connect::build(parts);
        let m = Mechanism::build(&g, parts, Some(g.cluster_of[0]));
        let conns = connectors_of(parts, 10.0);
        let conn = move |p: u32, i: usize| *conns.iter().find(|c| c.part == p && c.index == i).unwrap();
        (m, g.cluster_of.clone(), conn)
    }

    #[test]
    fn a_stud_goes_into_a_short_clip_from_either_side() {
        // The frame: a clip 4 long along X from the origin (an old piston block's). A loose rod
        // off to the side with a side knob (a stud along X from (100, 50, 40)).
        let clip = kb_partdata::Conn {
            id: "clip".into(),
            spins: false,
            group: None,
            origin: DVec3::ZERO,
            axis: DVec3::X,
            kind: ConnKind::Cyl {
                gender: Gender::Female,
                sections: vec![Section { kind: SecKind::Round, radius: 6.0, length: 4.0 }],
                caps: (false, false),
                friction: true,
            },
        };
        let knob = kb_partdata::Conn {
            id: "knob".into(),
            spins: false,
            group: None,
            origin: DVec3::new(100.0, 50.0, 40.0),
            axis: DVec3::X,
            kind: ConnKind::Stud { height: 4.0 },
        };
        let with = |conns| PartInst {
            xform: DAffine3::IDENTITY,
            data: Arc::new(ResolvedPart {
                conns,
                features: vec![],
                dropped: 0,
                takes_studs: Some(false),
                link: None,
                under: Default::default(),
            }),
            bounds: None,
        };
        let parts = [with(vec![clip]), with(vec![knob])];
        let conns = connectors_of(&parts, 10.0);
        let ends: Vec<Conn> = conns.iter().filter(|c| c.part == 0).copied().collect();
        assert_eq!(ends.len(), 2, "{conns:?}");
        assert!(ends.iter().all(|c| c.kind == Kind::Stud && c.gender == Gender::Female));
        let g = kb_connect::build(&parts);
        let m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
        let stud = *conns.iter().find(|c| c.part == 1).unwrap();
        // From each end the knob's base lands there and fills the clip.
        for end in &ends {
            let ch = solve_in(&m, &g.cluster_of, &stud, end, 0, &[]);
            assert!(!ch.is_empty() && ch[0].closed(), "{ch:?}");
            let pose = ch[0].trial.poses[g.cluster_of[1] as usize];
            let (base, tip) = (pose.transform_point3(DVec3::new(100.0, 50.0, 40.0)), pose.transform_point3(DVec3::new(104.0, 50.0, 40.0)));
            assert!(base.abs_diff_eq(end.line.point, 1e-6), "{base} {end:?}");
            let mid = (base + tip) * 0.5;
            assert!(mid.abs_diff_eq(DVec3::new(2.0, 0.0, 0.0), 1e-6), "{mid}");
        }
    }

    #[test]
    fn a_loose_beam_moves_whole_onto_the_frame_and_what_moves_with_it_comes_along() {
        // A frame with a hole at the origin; a beam with a pin, joined to nothing, off to the side,
        // and another loose beam moved with it (as a submodel's parts are).
        let parts = [bar(&[], &[(0.0, 0.0, -10.0)]), bar(&[(100.0, 50.0, 40.0)], &[(140.0, 50.0, 40.0)]), bar(&[], &[(300.0, 50.0, 40.0)])];
        let (m, cl, conn) = setup(&parts);
        let (pin, hole) = (conn(1, 0), conn(0, 0));
        let ch = solve_in(&m, &cl, &pin, &hole, 0, &[2]);
        assert_eq!(ch.len(), 1);
        assert!(ch[0].closed(), "{}", ch[0].gap);
        // The pin's point is at the hole's, and the beam's other hole came along, 40 from it.
        let pose = ch[0].trial.poses[cl[1] as usize];
        let p = pose.transform_point3(pin.line.point + pin.line.dir * pin.at);
        let h = hole.line.point + hole.line.dir * hole.at;
        assert!(p.abs_diff_eq(h, 1e-9), "{p} {h}");
        let other = pose.transform_point3(DVec3::new(140.0, 50.0, 40.0));
        assert!(((other - h).truncate().length() - 40.0).abs() < 1e-9, "{other}");
        // The part moved with it moved the same way.
        assert!(ch[0].trial.poses[cl[2] as usize].abs_diff_eq(pose, 1e-9));
    }

    #[test]
    fn an_end_step_onto_a_holes_front_step_is_flush_with_it() {
        // A hole 20 deep from (0, 0, -10) along Z; a loose pin 20 long from (100, 50, 40), the
        // same way. Its first step onto the hole's first: its start at the hole's start.
        let parts = [bar(&[], &[(0.0, 0.0, -10.0)]), bar(&[(100.0, 50.0, 40.0)], &[])];
        let (m, cl, conn) = setup(&parts);
        let ch = solve_in(&m, &cl, &conn(1, 0), &conn(0, 0), 0, &[]);
        assert!(ch[0].closed(), "{}", ch[0].gap);
        let start = ch[0].trial.poses[cl[1] as usize].transform_point3(DVec3::new(100.0, 50.0, 40.0));
        assert!(start.abs_diff_eq(DVec3::new(0.0, 0.0, -10.0), 1e-9), "{start}");
    }

    #[test]
    fn meeting_preserves_both_pivots_in_either_pick_order() {
        let parts =
            [bar(&[(0., 0., 0.), (60., 0., 0.)], &[]), bar(&[(32., 24., 0.)], &[(0., 0., 0.)]), bar(&[], &[(60., 0., 0.), (28., 24., 0.)])];
        let (m, cl, conn) = setup(&parts);
        let (a, b) = (conn(1, 0), conn(2, 1));
        for (u, v) in [(a, b), (b, a)] {
            let mut t = m.clone();
            let gap = meet_axes(&mut t, cl[u.part as usize], cl[v.part as usize], &u, &v);
            assert!(gap < CLOSED, "{gap}");
            for (part, x) in [(1, 0.), (2, 60.)] {
                let pose = t.poses[cl[part] as usize];
                assert!(!pose.abs_diff_eq(DAffine3::IDENTITY, 1e-4));
                let at = DVec3::new(x, 0., 0.);
                assert!(pose.transform_point3(at).abs_diff_eq(at, 1e-6));
            }
        }
    }

    #[test]
    fn two_pinned_arms_out_of_reach_do_not_detach() {
        let parts =
            [bar(&[(0., 0., 0.), (100., 0., 0.)], &[]), bar(&[(40., 0., 0.)], &[(0., 0., 0.)]), bar(&[], &[(100., 0., 0.), (60., 0., 0.)])];
        let (mut m, cl, conn) = setup(&parts);
        let gap = meet_axes(&mut m, cl[1], cl[2], &conn(1, 0), &conn(2, 1));
        assert!(gap >= 19.99);
        for (part, x) in [(1, 0.), (2, 100.)] {
            let pivot = DVec3::new(x, 0., 0.);
            assert!(m.poses[cl[part] as usize].transform_point3(pivot).abs_diff_eq(pivot, 1e-6));
        }
    }

    #[test]
    fn an_arm_on_the_frame_swings_its_hole_onto_another_pin() {
        // A frame with pins at (0, 0) and (0, 40); an arm on the first with a free hole 40 out
        // along X. Connecting that hole to the second pin turns the arm a quarter round.
        let parts = [bar(&[(0.0, 0.0, -30.0), (0.0, 40.0, -30.0)], &[]), bar(&[], &[(0.0, 0.0, -30.0), (40.0, 0.0, -30.0)])];
        let (m, cl, conn) = setup(&parts);
        let (hole, pin) = (conn(1, 1), conn(0, 1));
        let ch = solve_in(&m, &cl, &hole, &pin, 0, &[]);
        assert_eq!(ch.len(), 1);
        assert!(ch[0].closed(), "{}", ch[0].gap);
        let at = ch[0].trial.poses[cl[1] as usize].transform_point3(DVec3::new(40.0, 0.0, -30.0));
        assert!(at.abs_diff_eq(DVec3::new(0.0, 40.0, -30.0), 1e-3), "{at}");
    }

    #[test]
    fn a_part_on_the_same_body_moves_on_its_own() {
        // A frame with a pin at the origin, and a beam welded to it (its hole on that pin, and a
        // second pin of the frame through its other hole) - one body. Its hole onto a third pin
        // of the frame, 100 away: the beam alone moves, the frame stays.
        let parts =
            [bar(&[(0.0, 0.0, -10.0), (40.0, 0.0, -10.0), (100.0, 0.0, -10.0)], &[]), bar(&[], &[(0.0, 0.0, -10.0), (40.0, 0.0, -10.0)])];
        let (m, cl, conn) = setup(&parts);
        assert_eq!(cl[0], cl[1], "welded: one body");
        let (hole, pin) = (conn(1, 0), conn(0, 2));
        let ch = solve_in(&m, &cl, &hole, &pin, 0, &[1]);
        assert_eq!(ch.len(), 1);
        assert!(ch[0].closed(), "{}", ch[0].gap);
        assert_eq!(ch[0].parts.len(), 1);
        let (part, pose) = ch[0].parts[0];
        assert_eq!(part, 1);
        let at = pose.transform_point3(hole.line.point + hole.line.dir * hole.at);
        assert!(at.abs_diff_eq(pin.line.point + pin.line.dir * pin.at, 1e-9), "{at}");
        assert!(ch[0].trial.poses.iter().zip(&m.poses).all(|(a, b)| a.abs_diff_eq(*b, 1e-12)));
    }

    #[test]
    fn a_connected_part_its_joints_cant_take_there_comes_off_and_moves_whole() {
        // The same arm on the frame's pin at (0, 0); its free hole onto a pin 200 away, out of
        // its reach: it comes off its pin and goes there whole, its other hole 40 from it.
        let parts = [bar(&[(0.0, 0.0, -30.0), (200.0, 0.0, -30.0)], &[]), bar(&[], &[(0.0, 0.0, -30.0), (40.0, 0.0, -30.0)])];
        let (m, cl, conn) = setup(&parts);
        let (hole, pin) = (conn(1, 1), conn(0, 1));
        let ch = solve_in(&m, &cl, &hole, &pin, 0, &[]);
        assert_eq!(ch.len(), 1);
        assert!(ch[0].closed(), "{}", ch[0].gap);
        let pose = ch[0].trial.poses[cl[1] as usize];
        let h = pose.transform_point3(hole.line.point + hole.line.dir * hole.at);
        let p = pin.line.point + pin.line.dir * pin.at;
        assert!(h.abs_diff_eq(p, 1e-6), "{h} {p}");
        let other = pose.transform_point3(DVec3::new(0.0, 0.0, -30.0));
        assert!(((other - p).truncate().length() - 40.0).abs() < 1e-6, "{other}");
        // The frame stayed.
        assert!(ch[0].trial.poses[cl[0] as usize].abs_diff_eq(m.poses[cl[0] as usize], 1e-9));
    }
}
