//! *Fit U-joint*: a placed complete universal joint with one end on an axle becomes a `UJOINT`
//! helper ([`kb_editor::ujoint`]), its free end bent about the cross.
//!
//! - **The action** (K, as for a shock) takes the axle through the cross most in line with the
//!   free end now (within its 45° bend) for that end. With none, the joint is fitted with its free
//!   end free, to bend by hand.
//! - **The end grip:** a selected joint shows a grip on its free end. Dragged, the end snaps to
//!   the axles it can reach through the cross (they show while it is held); letting go on one puts
//!   it there, as one undo entry, and Esc puts it back.
//! - **The bend ring:** round the cross, while the free end is on no axle. Dragged, the free end
//!   swings about the cross after the pointer, up to its 45°, the end on its axle staying put.
//!
//! The Palette offers only the complete joints: placing one and fitting it is how to build one.
//! In Simulate the cross rides with one end and the two ends turn together as a Cardan joint.

use crate::drag::Projector;
use crate::shock_ui::Ring;
use crate::view::{Grip, ModelView};
use glam::{DAffine3, DMat3, DMat4, DVec2, DVec3};
use kb_editor::helpers;
use kb_editor::ujoint::{EndA, EndB, Follows, MAX_BEND, ON_AXLE, UJoint, UPiece};
use kb_ldraw::{ColorCode, Library, Line, Meta};
use kb_partdata::{ConnKind, FeatureR, Gender, SecKind};
use kb_render::Renderer;
use std::collections::BTreeSet;
use std::sync::Arc;

/// An axle may end this short of the end's hole and still hold it (LDU).
const AXLE_SLOP: f64 = 2.0;
/// Axles further than this from the pointer are not snapped to (pixels).
const SNAP_PX: f64 = 40.0;
/// Axles through the cross this far past the bend are ringed faint while the end is dragged.
const NEAR_MISS: f64 = 0.35;
/// The grip number of the bend ring (end B's grip is 1).
pub const BEND_RING: usize = 2;

#[derive(Debug, Clone, PartialEq)]
enum What {
    /// The complete part's line.
    Placed(kb_editor::At),
    /// The helper's id.
    Fitted(String),
}

/// An axle an end is on: its part, a point on it level with the end's hole, and its direction
/// away from the cross.
#[derive(Debug, Clone, Copy)]
struct Axle {
    part: u32,
    point: DVec3,
    dir: DVec3,
}

/// The joint a grip or the action works on.
#[derive(Debug, Clone)]
struct Selected {
    what: What,
    /// Its geometry: for a placed one, taken from its pieces as placed (in the model, `frame`
    /// the identity, no pieces); for a fitted one, as its helper says.
    u: UJoint,
    frame: DAffine3,
    /// How it is bent now.
    bend: [f64; 2],
    /// From the cross to the middle of end B's hole (LDU).
    reach: f64,
    /// Its graph parts, and its instances with what each goes with.
    parts: BTreeSet<u32>,
    insts: Vec<(usize, Follows)>,
    /// The axles its ends are on.
    on: [Option<Axle>; 2],
}

impl Selected {
    fn centre(&self) -> DVec3 {
        self.frame.transform_point3(self.u.center)
    }

    /// End B's direction (model) at a bend.
    fn shaft_b(&self, bend: [f64; 2]) -> DVec3 {
        (self.frame.matrix3 * self.u.shaft_b_at(bend)).normalize_or_zero()
    }

    /// End B's straight direction (model).
    fn straight(&self) -> DVec3 {
        (self.frame.matrix3 * self.u.shaft_b).normalize_or_zero()
    }

    /// End B's hole now.
    fn tip(&self) -> DVec3 {
        self.centre() + self.shaft_b(self.bend) * self.reach
    }

    /// The bend pointing end B along `d` (model).
    fn bend_to(&self, d: DVec3) -> Result<[f64; 2], String> {
        self.u.bend_to((self.frame.matrix3.inverse() * d).normalize_or_zero())
    }

    /// Each instance's transform with the joint bent `bend` (from where it is drawn now).
    fn posed(&self, scene: &kb_mesh::Scene, bend: [f64; 2]) -> Vec<(usize, DAffine3)> {
        let (now, then) = (self.u.moves(self.bend), self.u.moves(bend));
        let g = |f: Follows| match f {
            Follows::A => 0,
            Follows::Cross => 1,
            Follows::B => 2,
        };
        let inv = self.frame.inverse();
        self.insts.iter().map(|&(k, f)| (k, self.frame * then[g(f)] * now[g(f)].inverse() * inv * scene.instances[k].xform)).collect()
    }
}

/// A U-joint end's `UJoint` feature (model): centre, shaft, fork pin.
fn end_feature(c: &kb_sim::conn_view::ConnView, q: u32) -> Option<(DVec3, DVec3, DVec3)> {
    let p = &c.parts[q as usize];
    p.data.features.iter().find_map(|f| match f {
        FeatureR::UJoint { center, axis, yoke, .. } => Some((
            p.xform.transform_point3(*center),
            (p.xform.matrix3 * *axis).normalize_or_zero(),
            (p.xform.matrix3 * *yoke).normalize_or_zero(),
        )),
        _ => None,
    })
}

/// The axle in end `shaft`'s hole of graph part `end` (one of `parts`), through `centre`.
fn seated(c: &kb_sim::conn_view::ConnView, parts: &BTreeSet<u32>, end: u32, centre: DVec3, shaft: DVec3) -> Option<Axle> {
    c.graph.contacts.iter().find_map(|k| {
        let other = if k.female == end {
            k.male
        } else if k.male == end {
            k.female
        } else {
            return None;
        };
        let dir = k.axle.dir.normalize_or_zero();
        if parts.contains(&other) || dir.dot(shaft).abs() < 0.99 {
            return None;
        }
        let off = (centre - k.axle.point).reject_from_normalized(dir);
        (off.length() < ON_AXLE).then(|| Axle {
            part: other,
            point: k.axle.point + off,
            dir: if dir.dot(shaft) < 0.0 { -dir } else { dir },
        })
    })
}

/// From the cross to the middle of graph part `q`'s axle hole along `shaft`.
fn reach_of(c: &kb_sim::conn_view::ConnView, q: u32, centre: DVec3, shaft: DVec3) -> f64 {
    let p = &c.parts[q as usize];
    p.data
        .conns
        .iter()
        .filter(|conn| matches!(conn.kind, ConnKind::Cyl { gender: Gender::Female, .. }))
        .filter_map(|conn| {
            let (o, w) = (p.xform.transform_point3(conn.origin), (p.xform.matrix3 * conn.axis).normalize_or_zero());
            (w.dot(shaft).abs() > 0.99).then(|| (o + w * conn.length() * 0.5 - centre).dot(shaft))
        })
        .filter(|t| *t > 1.0)
        .max_by(f64::total_cmp)
        .unwrap_or(20.0)
}

/// The one selected placed complete universal joint (all its pieces), with an end on an axle
/// first when one is.
fn placed(m: &ModelView) -> Option<Selected> {
    let c = m.model.conn.as_ref()?;
    let scene = &m.model.loaded.scene;
    let first = *m.selection.iter().next()?;
    let origin = scene.instances[first].origin;
    if (origin.0, origin.1) != (0, 0) || scene.instances[first].assembly.is_none() {
        return None;
    }
    let mine: BTreeSet<usize> =
        scene.instances.iter().enumerate().filter(|(_, i)| i.origin == origin && i.parent.is_none()).map(|(k, _)| k).collect();
    if mine != m.selection {
        return None;
    }
    let part = |k: usize| c.part_of.get(k).copied().flatten();
    let ends: Vec<(usize, u32, (DVec3, DVec3, DVec3))> =
        mine.iter().filter_map(|&k| part(k).and_then(|q| Some((k, q, end_feature(c, q)?)))).collect();
    let [e0, e1] = &ends[..] else { return None };
    let parts: BTreeSet<u32> = mine.iter().filter_map(|&k| part(k)).collect();
    let centre = (e0.2.0 + e1.2.0) * 0.5;
    let on0 = seated(c, &parts, e0.1, centre, e0.2.1);
    let on1 = seated(c, &parts, e1.1, centre, e1.2.1);
    // End A: one on an axle.
    let (a, b, on) = if on0.is_none() && on1.is_some() { (e1, e0, [on1, on0]) } else { (e0, e1, [on0, on1]) };
    let (shaft_a, pin_a) = (a.2.1, a.2.2);
    let u = UJoint {
        part: "".into(),
        colour: scene.instances[first].color.0,
        center: centre,
        shaft_a,
        pin_a,
        shaft_b: -shaft_a,
        pin_b: shaft_a.cross(pin_a).normalize_or_zero(),
        pieces: Vec::new(),
        end_a: EndA { id: "".into(), at: DVec3::ZERO, turn: DMat3::IDENTITY },
        end_b: None,
        bend: [0.0, 0.0],
    };
    let bend = u.bend_to(b.2.1).unwrap_or([0.0, 0.0]);
    let insts = mine
        .iter()
        .map(|&k| {
            let f = if k == a.0 {
                Follows::A
            } else if k == b.0 {
                Follows::B
            } else {
                Follows::Cross
            };
            (k, f)
        })
        .collect();
    Some(Selected {
        what: What::Placed(origin),
        reach: reach_of(c, b.1, centre, b.2.1),
        u,
        frame: DAffine3::IDENTITY,
        bend,
        parts,
        insts,
        on,
    })
}

/// The fitted joint one of whose pieces is selected.
fn fitted(m: &ModelView) -> Option<Selected> {
    let c = m.model.conn.as_ref()?;
    let doc = m.model.editor.doc();
    let scene = &m.model.loaded.scene;
    helpers::blocks(doc, 0, 0).into_iter().filter(|b| b.word.eq_ignore_ascii_case(kb_editor::ujoint::WORD)).find_map(|b| {
        let lines = b.part_lines(doc);
        let insts: Vec<usize> =
            lines.iter().map(|at| scene.instances.iter().position(|i| i.parent.is_none() && i.origin == *at)).collect::<Option<_>>()?;
        if !insts.iter().any(|i| m.selection.contains(i)) {
            return None;
        }
        let u = UJoint::parse(&b.intent(doc))?;
        let poses = helpers::anchor_poses(doc, 0, 0, &u).ok()?;
        let frame = u.frame(poses.first()?);
        let bend = u.bend_at(&poses).unwrap_or(u.bend);
        let ids = crate::overrides::ids(scene);
        let graph = |id: &str| {
            let at = *ids.get(id)?;
            let k = scene.instances.iter().position(|i| i.parent.is_none() && i.origin == at)?;
            c.part_of.get(k).copied().flatten()
        };
        let centre = frame.transform_point3(u.center);
        let on_a = graph(&u.end_a.id).map(|part| Axle { part, point: centre, dir: (frame.matrix3 * u.shaft_a).normalize_or_zero() });
        let on_b = u.end_b.as_ref().and_then(|e| {
            let pose = poses.get(1)?;
            let (o, w) = (pose.transform_point3(e.at), (pose.matrix3 * e.axis).normalize_or_zero());
            let point = o + (centre - o).project_onto_normalized(w);
            Some(Axle { part: graph(&e.id)?, point, dir: w })
        });
        let follows: Vec<(usize, Follows)> = insts.iter().zip(&u.pieces).map(|(&k, p)| (k, p.follows)).collect();
        let b_part = follows.iter().find(|(_, f)| *f == Follows::B).and_then(|&(k, _)| c.part_of.get(k).copied().flatten());
        let shaft_b = (frame.matrix3 * u.shaft_b_at(bend)).normalize_or_zero();
        let reach = b_part.map_or(20.0, |q| reach_of(c, q, centre, shaft_b));
        Some(Selected {
            what: What::Fitted(b.id.clone()?.to_string()),
            parts: insts.iter().filter_map(|&k| c.part_of.get(k).copied().flatten()).collect(),
            insts: follows,
            reach,
            u,
            frame,
            bend,
            on: [on_a, on_b],
        })
    })
}

fn selected(m: &ModelView) -> Option<Selected> {
    fitted(m).or_else(|| placed(m))
}

/// True when the action shows: one placed complete universal joint is selected.
pub fn can_fit(m: &ModelView) -> bool {
    m.build && placed(m).is_some()
}

/// Whether an axle takes end B, and how far past its bend it is if not (radians).
#[derive(Debug, Clone, Copy, PartialEq)]
enum Reach {
    In,
    Out(f64),
}

#[derive(Debug, Clone, Copy)]
struct Candidate {
    axle: Axle,
    /// Where end B's hole would be on it.
    hole: DVec3,
    reach: Reach,
}

/// Every axle through the cross that end B's hole could go on, within its bend or near.
fn reachable(m: &ModelView, s: &Selected) -> Vec<Candidate> {
    let Some(c) = &m.model.conn else { return Vec::new() };
    let centre = s.centre();
    let straight = s.straight();
    let mut out = Vec::new();
    for (q, p) in c.parts.iter().enumerate() {
        let q = q as u32;
        if s.parts.contains(&q) || s.on[0].is_some_and(|a| a.part == q) {
            continue;
        }
        for conn in &p.data.conns {
            if !matches!(conn.kind, ConnKind::Cyl { gender: Gender::Male, .. }) {
                continue;
            }
            let (o, w, len) = (p.xform.transform_point3(conn.origin), (p.xform.matrix3 * conn.axis).normalize_or_zero(), conn.length());
            if (centre - o).reject_from_normalized(w).length() > ON_AXLE {
                continue;
            }
            // Out from the cross towards the axle.
            let mid = (o + w * len * 0.5 - centre).dot(w);
            let dir = if mid < 0.0 { -w } else { w };
            let hole = centre + dir * s.reach;
            let t = (hole - o).dot(w);
            if t < -AXLE_SLOP || t > len + AXLE_SLOP || !conn.section_at(t.clamp(0.0, len)).is_some_and(|sec| sec.kind == SecKind::Axle) {
                continue;
            }
            let past = dir.angle_between(straight) - MAX_BEND;
            let reach = if s.bend_to(dir).is_ok() { Reach::In } else { Reach::Out(past) };
            if past > NEAR_MISS {
                continue;
            }
            out.push(Candidate { axle: Axle { part: q, point: hole, dir }, hole, reach });
        }
    }
    out
}

fn fmt_deg(r: f64) -> String {
    format!("{:.0}°", r.to_degrees())
}

/// Fits the selected joint: its free end onto the axle through the cross most in line with it,
/// or left free. Returns what it did, for the message.
pub fn fit(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
) -> Result<String, String> {
    let s = placed(m).ok_or("select one universal joint")?;
    if s.on[0].is_none() {
        return Err("put one of its ends on an axle first".into());
    }
    let now = s.shaft_b(s.bend);
    let best = match s.on[1] {
        Some(b) => Some(b),
        None => {
            let mut c: Vec<Candidate> = reachable(m, &s).into_iter().filter(|c| c.reach == Reach::In).collect();
            c.sort_by(|x, y| x.axle.dir.angle_between(now).total_cmp(&y.axle.dir.angle_between(now)));
            c.first().map(|c| c.axle)
        }
    };
    let id = write(m, r, lib, cache, store, &s, End::from(best, now))?;
    Ok(match best {
        Some(b) => format!(
            "Fitted universal joint {id}: its ends on two axles, bent {}. Drag its free end's grip onto another axle.",
            fmt_deg(b.dir.angle_between(s.straight()))
        ),
        None => format!(
            "Fitted universal joint {id}: its free end is on no axle. Bend it with the ring at its cross, or drag its end onto an axle."
        ),
    })
}

/// Where end B goes: onto an axle, or free, pointing along a direction (model).
enum End {
    On(Axle),
    Free(DVec3),
}

impl End {
    fn from(axle: Option<Axle>, d: DVec3) -> End {
        axle.map_or(End::Free(d), End::On)
    }
}

/// Writes joint `s` with end B as `end`: a placed one becomes a `UJOINT` helper, a fitted one is
/// rewritten. It stays selected. Returns its id.
fn write(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    s: &Selected,
    end: End,
) -> Result<String, String> {
    let c = m.model.conn.as_ref().ok_or("no connections yet")?;
    let on_a = s.on[0].ok_or("its end is on no axle")?;
    let scene = &m.model.loaded.scene;
    let line = |p: u32| scene.instances[c.inst_of[p as usize] as usize].origin;
    let xa = c.parts[on_a.part as usize].xform;
    let la = line(on_a.part);
    let lb = match &end {
        End::On(b) => Some((line(b.part), c.parts[b.part as usize].xform)),
        End::Free(_) => None,
    };
    // The joint in its own frame, and that frame in the model.
    let (mut u, frame) = match &s.what {
        What::Fitted(_) => (s.u.clone(), s.frame),
        What::Placed(at) => {
            let Some(Line::Ref { color, xform, file }) = m.model.editor.doc().entry(*at).map(|e| e.line.clone()) else {
                return Err("its line is gone".into());
            };
            (from_library(lib, store, file.stem(), color.0, &xform, (s.frame.matrix3 * s.u.shaft_a).normalize())?, xform)
        }
    };
    let local = frame.inverse();
    u.bend = match &end {
        End::On(b) => u.bend_onto(local.transform_point3(b.point), local.matrix3 * b.dir)?,
        End::Free(d) => u.bend_to((local.matrix3 * *d).normalize_or_zero())?,
    };
    let own = xa.inverse() * frame;
    u.end_a = EndA { id: "".into(), at: own.translation, turn: own.matrix3 };
    let b_local = match (&end, lb) {
        (End::On(b), Some((_, xb))) => {
            let inv = xb.inverse();
            Some((inv.transform_point3(b.point), (inv.matrix3 * b.dir).normalize()))
        }
        _ => None,
    };
    let mut id = String::new();
    let what = s.what.clone();
    m.edit(r, lib, cache, store, if matches!(what, What::Placed(_)) { "Fit universal joint" } else { "Bend universal joint" }, |tx| {
        // Bottom up, so the lines above keep their places.
        let mut ids = [String::new(), String::new()];
        let mut order: Vec<(kb_editor::At, usize)> = vec![(la, 1)];
        if let Some((at, _)) = lb {
            order.push((at, 2));
        }
        if let What::Placed(at) = &what {
            order.push((*at, 0));
        }
        order.sort_by_key(|(at, _)| std::cmp::Reverse(*at));
        order.dedup_by_key(|(at, _)| *at);
        for (at, k) in order {
            if k == 0 {
                let named = at.2 > 0
                    && matches!(tx.doc().entry((at.0, at.1, at.2 - 1)).map(|e| &e.line), Some(Line::Meta(Meta::Kinebrick(t))) if t.split_whitespace().next().is_some_and(|w| w.eq_ignore_ascii_case("ID")));
                let n = if named { 2 } else { 1 };
                tx.remove((at.0, at.1, at.2 + 1 - n), n)?;
            } else {
                ids[k - 1] = helpers::ensure_id(tx, at)?.0.to_string();
            }
        }
        u.end_a.id = ids[0].as_str().into();
        u.end_b = b_local.map(|(at, axis)| EndB { id: ids[1].as_str().into(), at, axis });
        match &what {
            What::Placed(_) => {
                id = helpers::free_id(tx.doc(), 0, "u").to_string();
                let end = tx.doc().end_of(0, 0).unwrap_or(0);
                helpers::insert(tx, (0, 0), end, &id, &u).map(|_| ())
            }
            What::Fitted(h) => {
                id = h.clone();
                let b = helpers::find_block(tx.doc(), 0, h).ok_or_else(|| kb_editor::EditError::Helper("it is gone".into()))?;
                helpers::replace(tx, &b, &u).map(|_| ())
            }
        }
    })?;
    select(m, r, &id);
    Ok(id)
}

/// A complete joint `name` from the library, in its own frame; end A the end whose shaft points
/// along `shaft_a` (model) with the part placed at `xform`.
fn from_library(
    lib: &Library,
    store: &kb_partdata::PartDataStore,
    name: &str,
    colour: u32,
    xform: &DAffine3,
    shaft_a: DVec3,
) -> Result<UJoint, String> {
    let pieces = crate::valve_ui::pieces(lib, &kb_ldraw::PartName::new(&format!("{name}.dat")), ColorCode(16), DAffine3::IDENTITY);
    let mut ends = Vec::new();
    let mut out = Vec::new();
    for (k, (colour, x, piece)) in pieces.iter().enumerate() {
        let data = store.resolve(lib, piece);
        if let Some((centre, axis, yoke)) = data.features.iter().find_map(|f| match f {
            FeatureR::UJoint { center, axis, yoke, .. } => Some((*center, *axis, *yoke)),
            _ => None,
        }) {
            ends.push((k, x.transform_point3(centre), (x.matrix3 * axis).normalize(), (x.matrix3 * yoke).normalize()));
        }
        out.push(UPiece { part: piece.stem().into(), colour: colour.0, at: x.translation, turn: x.matrix3, follows: Follows::Cross });
    }
    let [e0, e1] = &ends[..] else { return Err(format!("{name} is not a universal joint with two ends")) };
    let (a, b) = if (xform.matrix3 * e0.2).dot(shaft_a) >= (xform.matrix3 * e1.2).dot(shaft_a) { (e0, e1) } else { (e1, e0) };
    out[a.0].follows = Follows::A;
    out[b.0].follows = Follows::B;
    Ok(UJoint {
        part: name.into(),
        colour,
        center: (a.1 + b.1) * 0.5,
        shaft_a: a.2,
        pin_a: a.3,
        shaft_b: b.2,
        pin_b: b.3,
        pieces: out,
        end_a: EndA { id: "".into(), at: DVec3::ZERO, turn: DMat3::IDENTITY },
        end_b: None,
        bend: [0.0, 0.0],
    })
}

/// Selects fitted joint `id` (its first piece), so its grips show.
fn select(m: &mut ModelView, r: &mut Renderer, id: &str) {
    let doc = m.model.editor.doc();
    let Some(b) = helpers::find_block(doc, 0, id) else { return };
    let Some(at) = b.part_lines(doc).first().copied() else { return };
    if let Some(k) = m.model.loaded.scene.instances.iter().position(|i| i.parent.is_none() && i.origin == at) {
        m.set_selection(r, BTreeSet::from([k]), Some(k));
    }
}

/// The grips of the selected joint with an end on an axle: its free end, and the bend ring at
/// its cross while that end is on no axle.
pub fn grips(m: &ModelView) -> Vec<Grip> {
    if !m.build || m.placing.is_some() || m.transform.is_some() || m.curve.is_some() || m.curve_end.is_some() || m.end_dragging() {
        return Vec::new();
    }
    let Some(s) = selected(m) else { return Vec::new() };
    if s.on[0].is_none() {
        return Vec::new();
    }
    let id = match &s.what {
        What::Fitted(id) => id.clone(),
        What::Placed(_) => String::new(),
    };
    let grip = |end: usize, at: DVec3, linked: bool| Grip { id: id.clone(), end, at, linked, shock: false, ujoint: true, guide: None };
    let mut out = vec![grip(1, s.tip(), s.on[1].is_some())];
    if s.on[1].is_none() {
        out.push(grip(BEND_RING, s.centre(), false));
    }
    out
}

/// What a drag does.
#[derive(Debug, Clone)]
enum Mode {
    /// End B onto an axle: the axles it reaches, and those near it can't (each with why).
    Onto { targets: Vec<Candidate>, others: Vec<(Candidate, String)>, near: Option<usize>, goal: Option<usize> },
    /// The bend ring: end B's hole where it was picked up.
    Bend { tip: DVec3, to: Option<DVec3> },
}

/// A joint's free end being dragged onto an axle, or bent by its ring.
#[derive(Debug, Clone)]
pub struct UDrag {
    sel: Selected,
    mode: Mode,
    /// From the pointer to the grip on screen when it was picked up.
    offset: DVec2,
    /// Instances posed away from the file.
    posed: bool,
}

impl UDrag {
    /// What the banner says.
    pub fn banner(&self) -> String {
        let straight = self.sel.straight();
        match &self.mode {
            Mode::Onto { targets, goal: Some(k), .. } => {
                format!(
                    "Onto the axle: bent {} · let go to put it there · Esc: put it back",
                    fmt_deg(targets[*k].axle.dir.angle_between(straight))
                )
            }
            Mode::Onto { others, near: Some(k), .. } => format!("{} · Esc: put it back", others[*k].1),
            Mode::Onto { targets, .. } if targets.is_empty() => {
                format!("No axle through its cross within its bend ({}) · Esc: put it back", fmt_deg(MAX_BEND))
            }
            Mode::Onto { targets, .. } => {
                format!("Drag onto an axle: {} through its cross within its bend · Esc: put it back", targets.len())
            }
            Mode::Bend { to, .. } => {
                let by = to.map_or(0.0, |d| d.angle_between(straight));
                format!("Bent {} (at most {}) · let go to keep it · Esc: put it back", fmt_deg(by), fmt_deg(MAX_BEND))
            }
        }
    }

    /// Where the pointer goes to put the end on ringed axle `k` (`--ui-actions endsnap:K`).
    pub fn target_px(&self, k: usize, proj: &Projector) -> Option<DVec2> {
        let Mode::Onto { targets, others, .. } = &self.mode else { return None };
        let p = targets.iter().chain(others.iter().map(|o| &o.0)).nth(k)?;
        Some(proj.screen(p.hole)? - self.offset)
    }

    /// The axles to ring (model), each with how to draw it.
    pub fn targets(&self) -> Vec<(DVec3, Ring)> {
        let Mode::Onto { targets, others, near, goal } = &self.mode else { return Vec::new() };
        let on = targets.iter().enumerate().map(|(k, c)| (c.hole, if *goal == Some(k) { Ring::Snapped } else { Ring::Reaches }));
        let off = others.iter().enumerate().map(|(k, (c, _))| (c.hole, if *near == Some(k) { Ring::Pointed } else { Ring::Out }));
        on.chain(off).collect()
    }

    /// The bend ring's centre while it is dragged.
    pub fn ring(&self) -> Option<DVec3> {
        matches!(self.mode, Mode::Bend { .. }).then(|| self.sel.centre())
    }
}

/// Starts dragging U-joint grip `g`, picked up with the pointer at `press`.
pub fn start_drag(m: &mut ModelView, g: &Grip, proj: &Projector, press: DVec2) -> bool {
    let Some(sel) = selected(m) else { return false };
    if sel.on[0].is_none() {
        return false;
    }
    let offset = proj.screen(g.at).map_or(DVec2::ZERO, |s| s - press);
    let mode = if g.end == BEND_RING {
        // The ring moves the free end's hole after the pointer.
        let tip = sel.tip();
        let offset = proj.screen(tip).map_or(DVec2::ZERO, |s| s - press);
        m.ujoint_end = Some(UDrag { mode: Mode::Bend { tip, to: None }, sel, offset, posed: false });
        return true;
    } else {
        let all = reachable(m, &sel);
        let targets = all.iter().filter(|c| c.reach == Reach::In).copied().collect();
        let others = all
            .iter()
            .filter_map(|c| match c.reach {
                Reach::In => None,
                Reach::Out(by) => {
                    Some((*c, format!("That axle is {} past what the joint bends ({})", fmt_deg(by.max(0.0)), fmt_deg(MAX_BEND))))
                }
            })
            .collect();
        Mode::Onto { targets, others, near: None, goal: None }
    };
    m.ujoint_end = Some(UDrag { sel, mode, offset, posed: false });
    true
}

/// The pointer at `px`: the end snaps to the axle nearest it on screen, or (the ring) swings
/// after it.
pub fn drag_to(m: &mut ModelView, r: &mut Renderer, proj: &Projector, px: DVec2) {
    let Some(mut d) = m.ujoint_end.take() else { return };
    let px = px + d.offset;
    let bend = match &mut d.mode {
        Mode::Onto { targets, others, near, goal } => {
            let nearest = |pins: &mut dyn Iterator<Item = &Candidate>| {
                pins.enumerate()
                    .filter_map(|(k, c)| Some((k, proj.screen(c.hole)?.distance(px))))
                    .filter(|(_, dist)| *dist <= SNAP_PX)
                    .min_by(|a, b| a.1.total_cmp(&b.1))
            };
            let on = nearest(&mut targets.iter());
            let off = nearest(&mut others.iter().map(|o| &o.0));
            (*goal, *near) = match (on, off) {
                (Some(a), Some(b)) if b.1 < a.1 => (None, Some(b.0)),
                (Some(a), _) => (Some(a.0), None),
                (None, b) => (None, b.map(|b| b.0)),
            };
            goal.and_then(|k| d.sel.bend_to(targets[k].axle.dir).ok())
        }
        Mode::Bend { tip, to } => {
            // The hole on the plane through where it was, square to the view, under the pointer.
            let (o, ray) = proj.ray(px);
            let along = ray.dot(ray);
            let t = (*tip - o).dot(ray) / along;
            let centre = d.sel.centre();
            let straight = d.sel.straight();
            let mut dir = (o + ray * t - centre).normalize_or_zero();
            // Up to its bend, and in whole degrees.
            let by = dir.angle_between(straight);
            let axis = straight.cross(dir).normalize_or_zero();
            if axis != DVec3::ZERO {
                let by = by.min(MAX_BEND).to_degrees().round().to_radians();
                dir = DMat3::from_axis_angle(axis, by) * straight;
            } else {
                dir = straight;
            }
            *to = Some(dir);
            d.sel.bend_to(dir).ok()
        }
    };
    match bend {
        Some(b) => {
            for (k, x) in d.sel.posed(&m.model.loaded.scene, b) {
                r.set_instance_model(k, DMat4::from(x).as_mat4());
            }
            d.posed = true;
        }
        None => put_back(m, r, &mut d),
    }
    m.ujoint_end = Some(d);
}

fn put_back(m: &ModelView, r: &mut Renderer, d: &mut UDrag) {
    if std::mem::take(&mut d.posed) {
        for &(k, _) in &d.sel.insts {
            r.set_instance_model(k, DMat4::from(m.model.loaded.scene.instances[k].xform).as_mat4());
        }
    }
}

/// Lets go (`keep`: puts the end where it is) or puts it back.
pub fn finish_drag(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    keep: bool,
) -> Result<Option<String>, String> {
    let Some(mut d) = m.ujoint_end.take() else { return Ok(None) };
    put_back(m, r, &mut d);
    if !keep {
        return Ok(None);
    }
    let straight = d.sel.straight();
    let (end, by) = match &d.mode {
        Mode::Onto { targets, goal: Some(k), .. } => (End::On(targets[*k].axle), targets[*k].axle.dir.angle_between(straight)),
        Mode::Bend { to: Some(dir), .. } => (End::Free(*dir), dir.angle_between(straight)),
        _ => return Ok(None),
    };
    let on = matches!(end, End::On(_));
    let id = write(m, r, lib, cache, store, &d.sel, end)?;
    Ok(Some(if on {
        format!("Universal joint {id}: its free end on the axle, bent {}.", fmt_deg(by))
    } else {
        format!("Universal joint {id}: bent {}.", fmt_deg(by))
    }))
}
