//! *Fit shock* (plan `build-helpers.md` B2): a placed shock absorber with one end on a pin reaches
//! for a pin for its other end and becomes a `SPRING` helper, its pieces posed at the length
//! between the pins.
//!
//! - **The action** (K) takes the pin within the stroke that is most in line with where the shock
//!   points now (within 45°). With none in reach the shock stays as it is and the message says by
//!   how much the nearest one is out.
//! - **The end grips:** a selected shock shows a grip on each end whose other end is on a pin (a
//!   fitted one on both). Dragged, the end snaps to the pins it can reach within its stroke (they
//!   show while it is held); letting go on one fits it there, as one undo entry, and Esc puts it
//!   back. This is how to choose the pin when the one in line is not the one wanted.
//!
//! An end takes a pin (or an axle) across the shock, or, along it, studs into what is above (the
//! System shock brick 2605c01, whose end is put on by placing it, not dragged). A shock whose
//! holes are beside its rod (9L, 11L Soft, 18L) slides along the rod. In Simulate its rod slides in its cylinder within the stroke
//! ([`crate::overrides::shock_joints`]) and its spring pulls it back to rest wherever nothing else
//! holds it.

use crate::drag::Projector;
use crate::view::{Grip, ModelView};
use glam::{DAffine3, DMat4, DVec2, DVec3};
use kb_editor::helpers;
use kb_editor::shock::{Follows, Piece, Shock, ShockEnd};
use kb_ldraw::{Library, Line, Meta};
use kb_partdata::{ConnKind, FeatureR, Gender, SecKind};
use kb_render::Renderer;
use std::collections::BTreeSet;
use std::sync::Arc;

/// A contact's pin is on a shock's end when its axis passes this near the hole's middle (LDU).
const ON_END: f64 = 2.0;
/// The other end reaches pins this far off where the shock points now (radians).
const REACH_ANGLE: f64 = std::f64::consts::FRAC_PI_4;
/// A pin may end this short of the hole's middle and still hold it (LDU).
const PIN_SLOP: f64 = 2.0;
/// Pins further than this from the pointer are not snapped to (pixels).
const SNAP_PX: f64 = 40.0;
/// Pins out of the stroke by up to this much are ringed faint while an end is dragged (LDU).
const NEAR_MISS: f64 = 60.0;

/// The shock a grip or the action works on: a placed complete shock, or a fitted helper.
#[derive(Debug, Clone)]
struct Selected {
    /// The placed shock's line, or the helper's id.
    what: What,
    colour: u32,
    /// Its own frame (at rest) in the model now.
    frame: DAffine3,
    /// How far end B is out from rest as it is drawn now.
    slid: f64,
    /// The graph parts drawing it (never its own ends' pins).
    parts: BTreeSet<u32>,
    /// Its instances, each with the piece it draws (`None`: the complete part).
    insts: Vec<(usize, Option<usize>)>,
    shock: Shock,
    /// The pins its ends are on now.
    on: [Option<Pin>; 2],
    /// Whether each end's hole is an axle hole (it takes axles, not pins).
    keyed: [bool; 2],
}

#[derive(Debug, Clone, PartialEq)]
enum What {
    Placed(kb_editor::At),
    Fitted(String),
}

/// A pin end: the part with the pin, a point on its axis level with the hole, and the axis.
#[derive(Debug, Clone, Copy)]
struct Pin {
    part: u32,
    point: DVec3,
    axis: DVec3,
}

impl Selected {
    /// End `e`'s hole now (world), and its pin axis.
    fn end(&self, e: usize) -> (DVec3, DVec3) {
        let s = &self.shock;
        let (p, pin) = if e == 0 { (s.a, s.pin) } else { (s.b + s.slide * self.slid, s.pin_b) };
        (self.frame.transform_point3(p), (self.frame.matrix3 * pin).normalize_or_zero())
    }
}

/// The telescope data of graph part `part` (placed as `name` in colour `colour`), as a shock and
/// how far end B is out in that part.
fn telescope(m: &ModelView, part: u32, name: &str, colour: u32) -> Option<(Shock, f64)> {
    let c = m.model.conn.as_ref()?;
    c.parts[part as usize].data.features.iter().find_map(|f| shock_of(f, name, colour))
}

/// A `Telescope` feature as a shock with no ends yet (the part `name`, in colour `colour`), and
/// how far end B is out in that part.
pub(crate) fn shock_of(f: &FeatureR, name: &str, colour: u32) -> Option<(Shock, f64)> {
    match f {
        FeatureR::Telescope { a, b, pin, pin_b, slide, slid, springs, min, max, rest, pieces, screw, .. } => Some((
            Shock {
                part: name.into(),
                colour,
                a: *a,
                b: *b,
                pin: *pin,
                pin_b: *pin_b,
                slide: *slide,
                min: *min,
                max: *max,
                rest: *rest,
                pieces: pieces
                    .iter()
                    .map(|p| Piece {
                        part: p.part.clone(),
                        colour: p.colour,
                        at: p.at.into(),
                        turn: p.turn.map_or(glam::DMat3::IDENTITY, |t| glam::DMat3::from_cols_array(&t).transpose()),
                        follows: match p.follows {
                            kb_partdata::Follows::A => Follows::A,
                            kb_partdata::Follows::B => Follows::B,
                            kb_partdata::Follows::Stretch { length } => Follows::Stretch(length),
                        },
                    })
                    .collect(),
                spring: *springs,
                screw: screw.as_ref().map(|s| (s.piece.clone(), s.lead)),
                ends: Vec::new(),
            },
            *slid,
        )),
        _ => None,
    }
}

/// The one selected placed shock absorber.
fn placed(m: &ModelView) -> Option<Selected> {
    let c = m.model.conn.as_ref()?;
    let &[i] = &m.selection.iter().copied().collect::<Vec<_>>()[..] else { return None };
    let inst = &m.model.loaded.scene.instances[i];
    if inst.parent.is_some() || inst.assembly.is_some() || (inst.origin.0, inst.origin.1) != (0, 0) {
        return None;
    }
    let kb_mesh::MeshKey::Library(name) = &inst.mesh else { return None };
    let part = c.part_of.get(i).copied().flatten()?;
    let (shock, slid) = telescope(m, part, name.stem(), inst.color.0)?;
    let mut s = Selected {
        what: What::Placed(inst.origin),
        colour: inst.color.0,
        frame: inst.xform,
        slid,
        parts: BTreeSet::from([part]),
        insts: vec![(i, None)],
        shock,
        on: [None, None],
        keyed: [false, false],
    };
    s.on = [seated(m, &s, 0), seated(m, &s, 1)];
    s.keyed = [keyed(m, &s, 0), keyed(m, &s, 1)];
    Some(s)
}

/// The fitted shock one of whose pieces is selected.
fn fitted(m: &ModelView) -> Option<Selected> {
    let c = m.model.conn.as_ref()?;
    let doc = m.model.editor.doc();
    let scene = &m.model.loaded.scene;
    helpers::blocks(doc, 0, 0).into_iter().filter(|b| b.word.eq_ignore_ascii_case(kb_editor::shock::WORD)).find_map(|b| {
        let lines = b.part_lines(doc);
        let insts: Vec<usize> =
            lines.iter().map(|at| scene.instances.iter().position(|i| i.parent.is_none() && i.origin == *at)).collect::<Option<_>>()?;
        if !insts.iter().any(|i| m.selection.contains(i)) {
            return None;
        }
        let shock = Shock::parse(&b.intent(doc))?;
        let poses = helpers::anchor_poses(doc, 0, 0, &shock).ok()?;
        let fit = shock.fit(&poses).ok()?;
        let ids = crate::overrides::ids(scene);
        let pin = |e: usize| {
            let end = &shock.ends[e];
            let at = *ids.get(end.id.as_str())?;
            let k = scene.instances.iter().position(|i| i.parent.is_none() && i.origin == at)?;
            let part = c.part_of.get(k).copied().flatten()?;
            Some(Pin { part, point: poses[e].transform_point3(end.at), axis: (poses[e].matrix3 * end.axis).normalize_or_zero() })
        };
        let on = [pin(0), pin(1)];
        let mut s = Selected {
            what: What::Fitted(b.id.clone()?.to_string()),
            colour: shock.colour,
            frame: fit.frame,
            slid: fit.slide,
            parts: insts.iter().filter_map(|&k| c.part_of.get(k).copied().flatten()).collect(),
            insts: insts.iter().enumerate().map(|(n, &k)| (k, Some(n))).collect(),
            shock,
            on,
            keyed: [false, false],
        };
        s.keyed = [keyed(m, &s, 0), keyed(m, &s, 1)];
        Some(s)
    })
}

/// Whether the shock's hole at end `e` is an axle hole.
fn keyed(m: &ModelView, s: &Selected, e: usize) -> bool {
    let Some(c) = &m.model.conn else { return false };
    let (end, pin) = s.end(e);
    s.parts.iter().any(|&q| {
        let p = &c.parts[q as usize];
        p.data.conns.iter().any(|conn| {
            let (o, w) = (p.xform.transform_point3(conn.origin), (p.xform.matrix3 * conn.axis).normalize_or_zero());
            let t = (end - o).dot(w);
            matches!(conn.kind, ConnKind::Cyl { gender: Gender::Female, .. })
                && w.dot(pin).abs() > 0.99
                && (end - o).reject_from_normalized(w).length() < ON_END
                && conn.section_at(t).is_some_and(|sec| sec.kind == SecKind::Axle)
        })
    })
}

/// True when the action shows: one placed shock absorber is selected.
pub fn can_fit(m: &ModelView) -> bool {
    m.build && placed(m).is_some()
}

/// The pin in the shock's hole at end `e`, if one is in it.
fn seated(m: &ModelView, s: &Selected, e: usize) -> Option<Pin> {
    let c = m.model.conn.as_ref()?;
    let (end, pin) = s.end(e);
    c.graph.contacts.iter().find_map(|k| {
        let other = if s.parts.contains(&k.female) {
            k.male
        } else if s.parts.contains(&k.male) {
            k.female
        } else {
            return None;
        };
        if s.parts.contains(&other) || k.axle.dir.dot(pin).abs() < 0.99 {
            return None;
        }
        let dir = k.axle.dir.normalize();
        let off = (end - k.axle.point).reject_from_normalized(dir);
        // Along the pin the shock holds it with.
        let axis = if dir.dot(pin) < 0.0 { -dir } else { dir };
        (off.length() < ON_END).then(|| Pin { part: other, point: end - off, axis })
    })
}

/// The shock with its ends on pins `pa` and `pb` (world), the roll kept from where it is now.
fn trial(s: &Selected, pa: &Pin, pb: &Pin) -> Shock {
    let roll = (s.frame.matrix3 * s.shock.roll_ref()).normalize_or_zero();
    Shock {
        ends: vec![
            ShockEnd { id: "a".into(), at: pa.point, axis: pa.axis, roll: Some(roll), along: None },
            ShockEnd { id: "b".into(), at: pb.point, axis: pb.axis, roll: None, along: None },
        ],
        ..s.shock.clone()
    }
}

/// Whether a pin takes the shock's end.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Reach {
    /// Within its stroke.
    In,
    /// This far out of its stroke (negative: too close).
    Out(f64),
    /// A round pin, and the end's hole is an axle hole.
    NeedsAxle,
}

/// A pin the shock's end could go on, the length between its pins there, and whether it does.
#[derive(Debug, Clone, Copy)]
struct Candidate {
    pin: Pin,
    length: f64,
    reach: Reach,
}

/// Every pin across the shock's end `free` with its other end on `fixed`: within the stroke or
/// not.
fn reachable(m: &ModelView, s: &Selected, free: usize, fixed: &Pin) -> Vec<Candidate> {
    let Some(c) = &m.model.conn else { return Vec::new() };
    let own_pin = s.end(free).1;
    // An end along the shock takes studs into something (2605c01's brick): it is put on first,
    // not dragged.
    if !across(&s.shock, if free == 0 { s.shock.pin } else { s.shock.pin_b }) {
        return Vec::new();
    }
    let mut out = Vec::new();
    for (q, p) in c.parts.iter().enumerate() {
        let q = q as u32;
        if s.parts.contains(&q) {
            continue;
        }
        for conn in &p.data.conns {
            if !matches!(conn.kind, ConnKind::Cyl { gender: Gender::Male, .. }) {
                continue;
            }
            let (o, w, len) = (p.xform.transform_point3(conn.origin), (p.xform.matrix3 * conn.axis).normalize_or_zero(), conn.length());
            // Level with the other end's hole (pins side by side), or where it crosses the other
            // end's line (an end along the shock, on studs).
            let t = if w.dot(fixed.axis).abs() > 0.999 {
                (fixed.point - o).dot(w)
            } else {
                let (d, e) = (fixed.axis, o - fixed.point);
                let b = w.dot(d);
                (b * e.dot(d) - e.dot(w)) / (1.0 - b * b)
            };
            if t < -PIN_SLOP || t > len + PIN_SLOP {
                continue;
            }
            // An axle hole takes an axle there, not a pin.
            let needs_axle = s.keyed[free] && !conn.section_at(t.clamp(0.0, len)).is_some_and(|sec| sec.kind == SecKind::Axle);
            let point = o + w * t;
            if point.distance(fixed.point) < 1.0 {
                continue;
            }
            let axis = if w.dot(own_pin) < 0.0 { -w } else { w };
            let pin = Pin { part: q, point, axis };
            let (pa, pb) = if free == 1 { (*fixed, pin) } else { (pin, *fixed) };
            let t = trial(s, &pa, &pb);
            let length = pa.point.distance(pb.point);
            let reach = match t.fit(&[DAffine3::IDENTITY, DAffine3::IDENTITY]) {
                Ok(fit) => t.out_of_stroke(fit.length).map_or(Reach::In, Reach::Out),
                // Closer than its holes can come (beside the rod): out of its stroke too.
                Err(e) if e.contains("too close") => Reach::Out(length - s.shock.min),
                Err(_) => continue,
            };
            let reach = if needs_axle && reach == Reach::In { Reach::NeedsAxle } else { reach };
            out.push(Candidate { pin, length, reach });
        }
    }
    out
}

/// Fits the selected shock between the pin its seated end is on and the best pin for the other
/// end. Returns what it did, for the message.
pub fn fit(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
) -> Result<String, String> {
    let s = placed(m).ok_or("select one shock absorber")?;
    // The end on a pin stays; the other reaches. Both on pins: it is fitted where it is.
    let (pa, pb) = match s.on {
        [Some(x), Some(y)] => (x, y),
        [Some(x), None] => (x, reach(m, &s, 1, &x)?),
        [None, Some(y)] => (reach(m, &s, 0, &y)?, y),
        [None, None] => return Err("put one of its ends on a pin first".into()),
    };
    let (length, id) = write(m, r, lib, cache, store, &s, pa, pb)?;
    Ok(format!(
        "Fitted shock {id}: {} LDU between its pins (stroke {}–{}). Drag an end's grip to put it on another pin.",
        fmt(length),
        fmt(s.shock.min),
        fmt(s.shock.max)
    ))
}

/// Writes shock `s` between pins `pa` and `pb`: a placed one becomes a `SPRING` helper, a fitted
/// one takes its new ends. It stays selected. Returns the length between the pins and its id.
#[allow(clippy::too_many_arguments)]
fn write(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    s: &Selected,
    pa: Pin,
    pb: Pin,
) -> Result<(f64, String), String> {
    let t = trial(s, &pa, &pb);
    let fit = t.fit(&[DAffine3::IDENTITY, DAffine3::IDENTITY])?;
    let c = m.model.conn.as_ref().ok_or("no connections yet")?;
    let line = |p: u32| m.model.loaded.scene.instances[c.inst_of[p as usize] as usize].origin;
    let (la, lb) = (line(pa.part), line(pb.part));
    let xa = c.parts[pa.part as usize].xform;
    let xb = c.parts[pb.part as usize].xform;
    let local = |x: DAffine3, p: Pin| (x.inverse().transform_point3(p.point), (x.matrix3.inverse() * p.axis).normalize());
    let ((at_a, ax_a), (at_b, ax_b)) = (local(xa, pa), local(xb, pb));
    // A shock held by no pin across it keeps its roll, in end A's pin part's frame.
    let roll = (!across(&s.shock, s.shock.pin) && !across(&s.shock, s.shock.pin_b))
        .then(|| (xa.matrix3.inverse() * (fit.frame.matrix3 * s.shock.roll_ref())).normalize());
    let mut id = String::new();
    let what = s.what.clone();
    let colour = s.colour;
    let base = s.shock.clone();
    m.edit(r, lib, cache, store, if matches!(what, What::Placed(_)) { "Fit shock" } else { "Move shock end" }, |tx| {
        // Lines go bottom up, so the ones above keep their places: the pins get ids, the shock
        // goes (a placed one) or is rewritten (a fitted one, after its pins: it is below them or
        // keeps its place above them).
        let mut ids = [String::new(), String::new()];
        match &what {
            What::Placed(shock_at) => {
                let mut order = vec![(*shock_at, 0), (la, 1), (lb, 2)];
                order.sort_by_key(|(at, _)| std::cmp::Reverse(*at));
                order.dedup_by_key(|(at, _)| *at);
                for (at, what) in order {
                    if what == 0 {
                        // The shock's own line, and the id naming it.
                        let named = at.2 > 0
                            && matches!(tx.doc().entry((at.0, at.1, at.2 - 1)).map(|e| &e.line), Some(Line::Meta(Meta::Kinebrick(t))) if t.split_whitespace().next().is_some_and(|w| w.eq_ignore_ascii_case("ID")));
                        let n = if named { 2 } else { 1 };
                        tx.remove((at.0, at.1, at.2 + 1 - n), n)?;
                    } else {
                        ids[what - 1] = helpers::ensure_id(tx, at)?.0.to_string();
                    }
                }
                id = helpers::free_id(tx.doc(), 0, "s").to_string();
            }
            What::Fitted(h) => {
                let mut order = vec![(la, 0), (lb, 1)];
                order.sort_by_key(|(at, _)| std::cmp::Reverse(*at));
                for (at, k) in order {
                    ids[k] = helpers::ensure_id(tx, at)?.0.to_string();
                }
                id = h.clone();
            }
        }
        let shock = Shock {
            colour,
            ends: vec![
                ShockEnd { id: ids[0].as_str().into(), at: at_a, axis: ax_a, roll, along: None },
                ShockEnd { id: ids[1].as_str().into(), at: at_b, axis: ax_b, roll: None, along: None },
            ],
            ..base
        };
        match &what {
            What::Placed(_) => {
                let end = tx.doc().end_of(0, 0).unwrap_or(0);
                helpers::insert(tx, (0, 0), end, &id, &shock).map(|_| ())
            }
            What::Fitted(_) => {
                let b = helpers::find_block(tx.doc(), 0, &id).ok_or_else(|| kb_editor::EditError::Helper("it is gone".into()))?;
                helpers::replace(tx, &b, &shock).map(|_| ())
            }
        }
    })?;
    select(m, r, &id);
    Ok((fit.length, id))
}

fn across(s: &Shock, p: DVec3) -> bool {
    p.reject_from_normalized((s.b - s.a).normalize_or(s.slide)).length() > 0.5
}

/// Selects fitted shock `id` (its first piece), so its grips show.
fn select(m: &mut ModelView, r: &mut Renderer, id: &str) {
    let doc = m.model.editor.doc();
    let Some(b) = helpers::find_block(doc, 0, id) else { return };
    let Some(at) = b.part_lines(doc).first().copied() else { return };
    if let Some(k) = m.model.loaded.scene.instances.iter().position(|i| i.parent.is_none() && i.origin == at) {
        m.set_selection(r, BTreeSet::from([k]), Some(k));
    }
}

fn fmt(v: f64) -> String {
    let r = (v * 10.0).round() / 10.0;
    if r.fract() == 0.0 { format!("{r:.0}") } else { format!("{r:.1}") }
}

/// The pin for end `free`: within the stroke from `fixed` and most in line with the end now.
/// Out of reach, by how much the nearest in line is out.
fn reach(m: &ModelView, s: &Selected, free: usize, fixed: &Pin) -> Result<Pin, String> {
    let now = (s.end(free).0 - fixed.point).normalize_or_zero();
    let angle = |p: &Pin| (p.point - fixed.point).normalize_or_zero().angle_between(now);
    let mut candidates: Vec<Candidate> =
        reachable(m, s, free, fixed).into_iter().filter(|c| c.reach != Reach::NeedsAxle && angle(&c.pin) < REACH_ANGLE).collect();
    candidates.sort_by(|x, y| angle(&x.pin).total_cmp(&angle(&y.pin)));
    if let Some(c) = candidates.iter().find(|c| c.reach == Reach::In) {
        return Ok(c.pin);
    }
    match candidates.first().map(|c| c.reach) {
        Some(Reach::Out(by)) => {
            let how = if by < 0.0 { "too close" } else { "too far" };
            Err(format!(
                "the nearest pin in line is {} LDU {how} for its stroke ({}–{} LDU)",
                fmt(by.abs()),
                fmt(s.shock.min),
                fmt(s.shock.max)
            ))
        }
        _ => Err("no pin for its other end in line with it".into()),
    }
}

/// The grips of the selected shock (in Build, with nothing else going on): each end whose other
/// end is on a pin.
pub fn grips(m: &ModelView) -> Vec<Grip> {
    if !m.build || m.placing.is_some() || m.transform.is_some() || m.curve.is_some() || m.curve_end.is_some() || m.end_dragging() {
        return Vec::new();
    }
    let Some(s) = fitted(m).or_else(|| placed(m)) else { return Vec::new() };
    let id = match &s.what {
        What::Fitted(id) => id.clone(),
        What::Placed(_) => String::new(),
    };
    (0..2)
        .filter(|&e| s.on[1 - e].is_some())
        .map(|e| Grip { id: id.clone(), end: e, at: s.end(e).0, linked: s.on[e].is_some(), shock: true, ujoint: false, guide: None })
        .collect()
}

/// A shock end being dragged onto a pin.
#[derive(Debug, Clone)]
pub struct ShockDrag {
    sel: Selected,
    /// The end held, and the pin the other stays on.
    free: usize,
    fixed: Pin,
    /// The pins it reaches within its stroke, and the length to each.
    targets: Vec<(Pin, f64)>,
    /// The pins near its stroke it can't take, each with why (shown faint, the tip on the one
    /// under the pointer).
    others: Vec<(Pin, String)>,
    near: Option<usize>,
    /// From the pointer to the end on screen when it was picked up.
    offset: DVec2,
    goal: Option<usize>,
    /// Instances posed away from the file.
    posed: bool,
    /// A placed shock is one instance: while it is drawn fitted, it is hidden and its pieces
    /// are drawn as extra instances from this index ([`ModelView::show_extra`]).
    extra: Option<usize>,
}

impl ShockDrag {
    /// What the banner says.
    pub fn banner(&self) -> String {
        let s = &self.sel.shock;
        match self.goal {
            Some(k) => format!(
                "Onto the pin: {} LDU (stroke {}–{}) · let go to fit it · Esc: put it back",
                fmt(self.targets[k].1),
                fmt(s.min),
                fmt(s.max)
            ),
            None if self.near.is_some() => format!("{} · Esc: put it back", self.others[self.near.unwrap_or(0)].1),
            None if self.targets.is_empty() => {
                format!("No pin within its stroke ({}–{} LDU) from its other end · Esc: put it back", fmt(s.min), fmt(s.max))
            }
            None => {
                format!("Drag onto a pin: {} within its stroke ({}–{} LDU) · Esc: put it back", self.targets.len(), fmt(s.min), fmt(s.max))
            }
        }
    }

    /// Where the pointer goes to put the end on ringed pin `k` (`--ui-actions endsnap:K`): the
    /// reachable ones first, then the faint ones.
    pub fn target_px(&self, k: usize, proj: &Projector) -> Option<DVec2> {
        let p = self.targets.iter().map(|t| t.0).chain(self.others.iter().map(|o| o.0)).nth(k)?;
        Some(proj.screen(p.point)? - self.offset)
    }

    /// The pins to ring (world), each with how to draw it.
    pub fn targets(&self) -> Vec<(DVec3, Ring)> {
        let on =
            self.targets.iter().enumerate().map(|(k, (p, _))| (p.point, if self.goal == Some(k) { Ring::Snapped } else { Ring::Reaches }));
        let off = self.others.iter().enumerate().map(|(k, (p, _))| (p.point, if self.near == Some(k) { Ring::Pointed } else { Ring::Out }));
        on.chain(off).collect()
    }
}

/// How a pin's ring is drawn while a shock's end is dragged.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Ring {
    /// The one the end is on.
    Snapped,
    /// Within its stroke.
    Reaches,
    /// Out of reach (faint), and the one under the pointer (its tip in the banner).
    Out,
    Pointed,
}

/// Starts dragging shock grip `g`, picked up with the pointer at `press`.
pub fn start_drag(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    g: &Grip,
    proj: &Projector,
    press: DVec2,
) -> bool {
    let Some(sel) = fitted(m).or_else(|| placed(m)) else { return false };
    let Some(fixed) = sel.on[1 - g.end] else { return false };
    let all = reachable(m, &sel, g.end, &fixed);
    let targets = all.iter().filter(|c| c.reach == Reach::In).map(|c| (c.pin, c.length)).collect();
    let (min, max) = (fmt(sel.shock.min), fmt(sel.shock.max));
    let others = all
        .iter()
        .filter_map(|c| {
            let why = match c.reach {
                Reach::In => return None,
                // Pins far from the stroke are no near miss.
                Reach::Out(by) if by.abs() > NEAR_MISS => return None,
                Reach::Out(by) => {
                    let how = if by < 0.0 { "too close" } else { "too far" };
                    format!("That pin is {} LDU from the other end: {} {how} for its stroke ({min}–{max})", fmt(c.length), fmt(by.abs()))
                }
                Reach::NeedsAxle => "That is a round pin: this end's hole is an axle hole, so it takes an axle".to_string(),
            };
            Some((c.pin, why))
        })
        .collect();
    let offset = proj.screen(g.at).map_or(DVec2::ZERO, |s| s - press);
    // A placed shock's pieces, to draw it at the length it takes (its own line is one part).
    let extra = matches!(sel.what, What::Placed(_)).then(|| {
        let s = &sel.shock;
        let parts: Vec<_> = s
            .pieces
            .iter()
            .map(|p| {
                (kb_ldraw::PartName::new(&format!("{}.dat", p.part)), kb_ldraw::ColorCode(if p.colour == 16 { s.colour } else { p.colour }))
            })
            .collect();
        m.show_extra(r, lib, cache, &parts)
    });
    m.shock_end = Some(ShockDrag { sel, free: g.end, fixed, targets, others, near: None, offset, goal: None, posed: false, extra });
    true
}

/// The pointer at `px`: the end snaps to the reachable pin nearest it on screen; the shock is
/// drawn fitted there.
pub fn drag_to(m: &mut ModelView, r: &mut Renderer, proj: &Projector, px: DVec2) {
    let Some(mut d) = m.shock_end.take() else { return };
    let px = px + d.offset;
    // The ringed pin nearest the pointer: one it reaches takes the end; one it can't, the
    // banner says why (and the end stays put rather than jump to a reachable neighbour).
    let nearest = |pins: &mut dyn Iterator<Item = &Pin>| {
        pins.enumerate()
            .filter_map(|(k, p)| Some((k, proj.screen(p.point)?.distance(px))))
            .filter(|(_, dist)| *dist <= SNAP_PX)
            .min_by(|a, b| a.1.total_cmp(&b.1))
    };
    let on = nearest(&mut d.targets.iter().map(|t| &t.0));
    let off = nearest(&mut d.others.iter().map(|o| &o.0));
    (d.goal, d.near) = match (on, off) {
        (Some(a), Some(b)) if b.1 < a.1 => (None, Some(b.0)),
        (Some(a), _) => (Some(a.0), None),
        (None, b) => (None, b.map(|b| b.0)),
    };
    let fit = d.goal.and_then(|k| {
        let p = d.targets[k].0;
        let (pa, pb) = if d.free == 1 { (d.fixed, p) } else { (p, d.fixed) };
        let t = trial(&d.sel, &pa, &pb);
        Some((t.fit(&[DAffine3::IDENTITY, DAffine3::IDENTITY]).ok()?, t))
    });
    match fit {
        Some((fit, t)) => {
            let posed = t.posed(&fit);
            match d.extra {
                // A placed shock: hidden, its pieces drawn instead.
                Some(base) => {
                    for &(inst, _) in &d.sel.insts {
                        r.set_instance_model(inst, glam::Mat4::ZERO);
                    }
                    for (k, p) in posed.iter().enumerate() {
                        r.set_instance_model(base + k, DMat4::from(p.1).as_mat4());
                    }
                }
                None => {
                    for &(inst, piece) in &d.sel.insts {
                        let x = piece.and_then(|k| posed.get(k)).map_or(fit.frame, |p| p.1);
                        r.set_instance_model(inst, DMat4::from(x).as_mat4());
                    }
                }
            }
            d.posed = true;
        }
        None => put_back(m, r, &mut d),
    }
    m.shock_end = Some(d);
}

fn put_back(m: &ModelView, r: &mut Renderer, d: &mut ShockDrag) {
    if std::mem::take(&mut d.posed) {
        for &(inst, _) in &d.sel.insts {
            r.set_instance_model(inst, DMat4::from(m.model.loaded.scene.instances[inst].xform).as_mat4());
        }
        if let Some(base) = d.extra {
            for k in 0..d.sel.shock.pieces.len() {
                r.set_instance_model(base + k, glam::Mat4::ZERO);
            }
        }
    }
}

/// Lets go (`keep`: fits it on the pin it is on) or puts the end back.
pub fn finish_drag(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    keep: bool,
) -> Result<Option<String>, String> {
    let Some(mut d) = m.shock_end.take() else { return Ok(None) };
    put_back(m, r, &mut d);
    if d.extra.is_some() {
        m.hide_extra(r);
    }
    let (Some(k), true) = (d.goal, keep) else { return Ok(None) };
    let p = d.targets[k].0;
    let (pa, pb) = if d.free == 1 { (d.fixed, p) } else { (p, d.fixed) };
    let (length, id) = write(m, r, lib, cache, store, &d.sel, pa, pb)?;
    Ok(Some(format!("Fitted shock {id}: {} LDU between its pins (stroke {}–{}).", fmt(length), fmt(d.sel.shock.min), fmt(d.sel.shock.max))))
}
