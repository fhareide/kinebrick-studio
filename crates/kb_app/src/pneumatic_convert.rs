//! *Convert pneumatics*: a model built in another program (LDCad) whose pneumatics are drawn, not
//! made to run, becomes one whose air the app simulates. The app suggests it (the Mechanics
//! pane's Checks tab, and a note on opening) and does it as one undo step:
//!
//! - **Hoses:** each LDCad pneumatic hose (a path member capped with tube ends) whose two ends sit
//!   on nipples becomes one of our tubes on those nipples, through the hose's own points. LDCad's
//!   drawing of it goes.
//! - **Cylinders and pumps** a hose is on become fitted ones (`SPRING` helpers) between the pins
//!   their ends are on: one placed whole, or one built of its loose pieces (body, cap, rod) as
//!   older models draw it. A hand pump whose knob is on no pin is fitted on its base's pin alone,
//!   its knob free to be pushed.
//! - **Valves** drawn in one position become their box and their lever (*Split valve*).
//!
//! The parts may be in different submodels (a valve on a panel, a cylinder on an arm): each new
//! tube or fitted cylinder goes into the innermost file that places all the parts it is on, and
//! names them through the submodels ([`kb_editor::helpers::find_path`]). A submodel used more
//! than once: its first copy is converted.

use crate::view::ModelView;
use glam::{DAffine3, DMat3, DVec3};
use kb_editor::curve::{CUT_HANDLE, Curve, CurveEnd, CurveHelper, Guide, Hole, Size};
use kb_editor::helpers;
use kb_editor::ldcad_path::{self, LdcadPath};
use kb_editor::shock::{Follows, Shock, ShockEnd};
use kb_editor::{At, EditDoc, LineId};
use kb_ldraw::{ColorCode, Library, Line, Meta, PartName};
use kb_mesh::Scene;
use kb_partdata::{AirKind, FeatureR, PartDataStore};
use kb_render::Renderer;
use std::collections::{BTreeSet, HashMap};
use std::sync::Arc;

/// A hose's end within this of a nipple's tip is on it (LDU), as the air build takes it.
const ON_PORT: f64 = 10.0;
/// A pin is in a cylinder's hole when its axis passes this near the hole's middle (LDU).
const ON_PIN: f64 = 2.0;
/// A loose piece sits where its cylinder puts it within this (LDU).
const PIECE_SLOP: f64 = 1.0;

/// What the app can convert: how many of each, and what it can't, with why.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Offer {
    pub hoses: usize,
    pub cylinders: usize,
    pub pumps: usize,
    pub valves: usize,
    /// Pneumatic things left as they are, each with the reason.
    pub left: Vec<String>,
}

impl Offer {
    /// The parts it would make run, for the suggestion's text ("7 hoses, 2 cylinders, …").
    pub fn what(&self) -> String {
        let n = |k: usize, one: &str, many: &str| match k {
            0 => None,
            1 => Some(format!("1 {one}")),
            k => Some(format!("{k} {many}")),
        };
        let parts: Vec<String> = [
            n(self.hoses, "hose", "hoses"),
            n(self.cylinders, "cylinder", "cylinders"),
            n(self.pumps, "pump", "pumps"),
            n(self.valves, "valve", "valves"),
        ]
        .into_iter()
        .flatten()
        .collect();
        match parts.as_slice() {
            [] => String::new(),
            [one] => one.clone(),
            [rest @ .., last] => format!("{} and {last}", rest.join(", ")),
        }
    }
}

/// Where a part a hose ends on is.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Owner {
    /// A scene instance that stays (a T-piece, a tank, a split valve's box, a fitted cylinder's
    /// body piece).
    Inst(usize),
    /// Held valve `k` (its box once split).
    Valve(usize),
    /// Telescope `k` (its body piece once fitted).
    Tele(usize),
}

/// A nipple a hose can end on: whose, and its tip and way out in the owner's frame.
#[derive(Debug, Clone, Copy)]
struct Port {
    owner: Owner,
    at: DVec3,
    dir: DVec3,
    /// Its tip in the model.
    world: DVec3,
}

/// A valve drawn in one position.
#[derive(Debug, Clone)]
struct HeldValve {
    inst: usize,
    line: At,
    /// What it splits into, in its file's frame: the box first.
    parts: Vec<(ColorCode, DAffine3, PartName)>,
}

/// A pneumatic cylinder or pump not yet fitted: placed whole, or as its loose pieces.
#[derive(Debug, Clone)]
struct Tele {
    kind: AirKind,
    /// The shock it becomes, without its ends.
    shock: Shock,
    /// Its own frame in the model, and how far end B is out.
    frame: DAffine3,
    slid: f64,
    /// The lines drawing it now (the whole part, or each piece), and their instances.
    lines: Vec<At>,
    insts: Vec<usize>,
    /// Its ports, in its own frame.
    ports: Vec<(DVec3, DVec3)>,
}

/// A pin a telescope's end is on: its instance, and a point on its axis level with the hole and
/// the axis, in that part's frame.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Pin {
    pub inst: usize,
    pub at: DVec3,
    pub axis: DVec3,
}

/// A telescope fitted: its pins (one for a free knob), the way its free end points (end A's
/// pin's frame), its roll, and the placements its helper goes in.
#[derive(Debug, Clone)]
pub(crate) struct Fit {
    pub pins: Vec<Pin>,
    pub along: Option<DVec3>,
    pub roll: Option<DVec3>,
    pub chain: Vec<u32>,
}

/// An LDCad hose to convert.
#[derive(Debug, Clone)]
struct Hose {
    line: At,
    member: String,
    colour: u32,
    family: &'static str,
    ends: [Port; 2],
    /// Its inner points (model space): where, and the way it runs.
    points: Vec<(DVec3, DVec3)>,
}

/// Everything a conversion does, found from the model as it is.
#[derive(Debug, Clone, Default)]
struct Plan {
    hoses: Vec<Hose>,
    valves: Vec<HeldValve>,
    teles: Vec<(Tele, Fit)>,
    left: Vec<String>,
}

/// The placements instance `i` is in, outermost first.
pub(crate) fn chain_of(scene: &Scene, mut at: Option<u32>) -> Vec<u32> {
    let mut c = Vec::new();
    while let Some(k) = at {
        c.push(k);
        at = scene.placements.get(k as usize).and_then(|p| p.parent);
    }
    c.reverse();
    c
}

pub(crate) fn common(a: &[u32], b: &[u32]) -> Vec<u32> {
    a.iter().zip(b).take_while(|(x, y)| x == y).map(|(x, _)| *x).collect()
}

/// The file the innermost placement of `chain` places (the model itself for none), and where
/// that copy is in the model.
pub(crate) fn file_of(scene: &Scene, chain: &[u32]) -> ((u32, u32), DAffine3) {
    match chain.last().and_then(|&k| scene.placements.get(k as usize)) {
        Some(p) => (p.file, p.xform),
        None => ((0, 0), DAffine3::IDENTITY),
    }
}

/// The tube family an LDCad hose cap makes, through `~Moved to` aliases (165 is the bulged end
/// 71533k01).
fn tube_family(lib: &Library, cap: &str) -> Option<&'static str> {
    let mut name = PartName::new(cap);
    for _ in 0..4 {
        match name.stem().to_ascii_lowercase().as_str() {
            "71533k01" => return Some(kb_sim::air::TUBE_FAMILY),
            "71533k02" => return Some("pneumatic_tube"),
            _ => name = lib.entry(&name)?.moved_to.clone()?,
        }
    }
    None
}

/// A member's lines, if it is an LDCad path.
fn member_path(doc: &EditDoc, (d, f): (u32, u32)) -> Option<LdcadPath> {
    let n = doc.file_len(d, f)?;
    let head: Vec<String> = (0..n.min(12)).filter_map(|l| doc.text((d, f, l))).collect();
    if !head.iter().any(|l| l.contains("!LDCAD CONTENT") && l.contains("type=path")) {
        return None;
    }
    let lines: Vec<String> = (0..n).filter_map(|l| doc.text((d, f, l))).take_while(|l| !l.contains("!LDCAD GENERATED")).collect();
    ldcad_path::parse(&lines)
}

/// The line's own transform and colour (in its file's frame).
pub(crate) fn line_ref(doc: &EditDoc, at: At) -> Option<(ColorCode, DAffine3, PartName)> {
    match &doc.entry(at)?.line {
        Line::Ref { color, xform, file } => Some((*color, *xform, file.clone())),
        _ => None,
    }
}

/// The pneumatic telescope parts in the store: each complete part (with its `Telescope` and its
/// cylinder's or pump's `Air`), resolved.
fn telescope_parts(lib: &Library, store: &PartDataStore) -> Vec<(String, FeatureR, FeatureR)> {
    let mut out = Vec::new();
    for (name, data) in store.files() {
        let tele = data.features.iter().any(|f| matches!(f, kb_partdata::schema::Feature::Telescope(_)));
        let air = data
            .features
            .iter()
            .any(|f| matches!(f, kb_partdata::schema::Feature::Air(a) if matches!(a.kind, AirKind::Cylinder | AirKind::Pump)));
        if !(tele && air) {
            continue;
        }
        let r = store.resolve(lib, name);
        let t = r.features.iter().find(|f| matches!(f, FeatureR::Telescope { .. })).cloned();
        let a = r.features.iter().find(|f| matches!(f, FeatureR::Air { .. })).cloned();
        if let (Some(t), Some(a)) = (t, a) {
            out.push((name.stem().to_string(), t, a));
        }
    }
    out.sort_by(|a, b| a.0.cmp(&b.0));
    out
}

/// A part file's own type-1 references (lower case stems): what a piece like 2796c01 is drawn
/// from, so a model with the bare 2796 still counts.
fn drawn_from(lib: &Library, part: &str) -> Vec<String> {
    let Ok(doc) = lib.load(&PartName::new(&format!("{part}.dat"))) else { return Vec::new() };
    doc.files
        .first()
        .map(|f| {
            f.lines
                .iter()
                .filter_map(|e| match &e.line {
                    Line::Ref { file, .. } => Some(file.stem().to_ascii_lowercase()),
                    _ => None,
                })
                .collect()
        })
        .unwrap_or_default()
}

/// The name the store has `stem`'s data under, through `~Moved to` aliases (2797c02 is
/// 2797c01-f2): the air build finds a fitted pump's ports by it.
pub(crate) fn stored_name(lib: &Library, store: &PartDataStore, stem: &str) -> String {
    let mut name = PartName::new(&format!("{stem}.dat"));
    for _ in 0..4 {
        if store.get(&name).is_some() {
            return name.stem().to_string();
        }
        match lib.entry(&name).and_then(|e| e.moved_to.clone()) {
            Some(n) => name = n,
            None => break,
        }
    }
    stem.to_string()
}

fn air_ports(f: &FeatureR) -> Option<(AirKind, Vec<(DVec3, DVec3)>)> {
    let FeatureR::Air { kind, ports, .. } = f else { return None };
    Some((*kind, ports.iter().map(|(_, at, d)| (*at, *d)).collect()))
}

pub(crate) fn piece_local(p: &kb_editor::shock::Piece) -> DAffine3 {
    DAffine3::from_mat3_translation(p.turn, p.at)
}

/// `m` with each column made unit length (its scale taken out).
fn unscaled(m: DMat3) -> DMat3 {
    DMat3::from_cols(m.x_axis.normalize_or_zero(), m.y_axis.normalize_or_zero(), m.z_axis.normalize_or_zero())
}

fn same_turn(a: DMat3, b: DMat3) -> bool {
    (a - b).to_cols_array().iter().all(|v| v.abs() < 1e-2)
}

/// The pneumatic telescopes not yet fitted: parts placed whole, and loose pieces where a
/// telescope puts them. Each instance once (a submodel's first copy).
fn find_teles(m: &ModelView, lib: &Library, store: &PartDataStore) -> Vec<Tele> {
    let Some(c) = &m.model.conn else { return Vec::new() };
    let scene = &m.model.loaded.scene;
    let doc = m.model.editor.doc();
    let kinds = telescope_parts(lib, store);
    let mut seen: BTreeSet<At> = BTreeSet::new();
    let mut used: BTreeSet<usize> = BTreeSet::new();
    let mut out = Vec::new();
    let name_of = |i: usize| match &scene.instances[i].mesh {
        kb_mesh::MeshKey::Library(n) => Some(n.stem().to_ascii_lowercase()),
        _ => None,
    };
    for (i, inst) in scene.instances.iter().enumerate() {
        if inst.assembly.is_some() || !seen.insert(inst.origin) || helpers::block_at(doc, inst.origin).is_some() {
            continue;
        }
        let Some(p) = c.part_of.get(i).copied().flatten() else { continue };
        let Some(stem) = name_of(i) else { continue };
        // Placed whole: its own data has both.
        let feats = &c.parts[p as usize].data.features;
        let air = feats.iter().find_map(air_ports).filter(|(k, _)| matches!(k, AirKind::Cylinder | AirKind::Pump));
        let tele = feats.iter().find_map(|f| crate::shock_ui::shock_of(f, &stored_name(lib, store, &stem), inst.color.0));
        if let (Some((kind, ports)), Some((shock, slid))) = (air, tele) {
            used.insert(i);
            out.push(Tele { kind, shock, frame: inst.xform, slid, lines: vec![inst.origin], insts: vec![i], ports });
            continue;
        }
        // Its body piece: the rest of its pieces where the telescope puts them, in the same copy.
        for (whole, t, a) in &kinds {
            let Some((shock, _)) = crate::shock_ui::shock_of(t, whole, inst.color.0) else { continue };
            let Some((kind, ports)) = air_ports(a) else { continue };
            let Some(l) = loose_pieces(scene, lib, &shock, i, &used) else { continue };
            used.extend(l.insts.iter().copied());
            let lines = l.insts.iter().map(|&k| scene.instances[k].origin).collect();
            out.push(Tele { kind, shock, frame: l.frame, slid: l.slid, lines, insts: l.insts, ports });
            break;
        }
    }
    out
}

/// A telescope's loose pieces found in the model.
#[derive(Debug, Clone)]
pub(crate) struct Loose {
    /// Its own frame in the model, and how far end B is out.
    pub frame: DAffine3,
    pub slid: f64,
    /// The pieces' instances (the body's first), each with the piece of the telescope it is.
    pub insts: Vec<usize>,
    pub pieces: Vec<usize>,
}

/// Telescope `shock`'s pieces where it puts them, instance `i` its body piece (end A's), in the
/// same copy and none of them in `used`. A spring that isn't drawn may be missing, no other piece.
pub(crate) fn loose_pieces(scene: &Scene, lib: &Library, shock: &Shock, i: usize, used: &BTreeSet<usize>) -> Option<Loose> {
    let name_of = |i: usize| match &scene.instances[i].mesh {
        kb_mesh::MeshKey::Library(n) => Some(n.stem().to_ascii_lowercase()),
        _ => None,
    };
    let inst = &scene.instances[i];
    let n_body = shock.pieces.iter().position(|q| q.follows == Follows::A)?;
    let body = &shock.pieces[n_body];
    if !name_of(i).is_some_and(|stem| body.part.eq_ignore_ascii_case(&stem)) {
        return None;
    }
    let frame = inst.xform * piece_local(body).inverse();
    let u = (frame.matrix3 * shock.slide).normalize_or_zero();
    let (lo, hi) = (shock.slide_at(shock.min)?, shock.slide_at(shock.max)?);
    let mut insts = vec![i];
    let mut pieces = vec![n_body];
    let mut slid = None;
    for (n, q) in shock.pieces.iter().enumerate().filter(|(n, _)| *n != n_body) {
        let names: Vec<String> = std::iter::once(q.part.to_ascii_lowercase()).chain(drawn_from(lib, &q.part)).collect();
        let want = frame * piece_local(q);
        let found = scene.instances.iter().enumerate().find(|(k, o)| {
            !insts.contains(k)
                && !used.contains(k)
                && o.parent == inst.parent
                && name_of(*k).is_some_and(|n| names.contains(&n))
                && match q.follows {
                    // A spring drawn squeezed or stretched is scaled along its length.
                    Follows::Stretch(_) => same_turn(unscaled(o.xform.matrix3), want.matrix3),
                    _ => same_turn(o.xform.matrix3, want.matrix3),
                }
                && match q.follows {
                    Follows::A => o.xform.translation.distance(want.translation) < PIECE_SLOP,
                    Follows::B => {
                        let off = o.xform.translation - want.translation;
                        let s = off.dot(u);
                        off.reject_from_normalized(u).length() < PIECE_SLOP && s > lo - PIECE_SLOP && s < hi + PIECE_SLOP
                    }
                    Follows::Stretch(_) => off_line(o.xform.translation, want.translation, u) < PIECE_SLOP,
                }
        });
        match (found, q.follows) {
            (Some((k, o)), f) => {
                if f == Follows::B {
                    slid = Some((o.xform.translation - want.translation).dot(u));
                }
                insts.push(k);
                pieces.push(n);
            }
            // A spring that isn't drawn is made anyway.
            (None, Follows::Stretch(_)) => {}
            (None, _) => return None,
        }
    }
    Some(Loose { frame, slid: slid?, insts, pieces })
}

fn off_line(p: DVec3, o: DVec3, u: DVec3) -> f64 {
    (p - o).reject_from_normalized(u).length()
}

/// The pin in a telescope's hole at `end` (model space, its pin across along `axis`), from the
/// contacts of its pieces `parts`.
fn seated(m: &ModelView, parts: &[u32], end: DVec3, axis: DVec3) -> Option<Pin> {
    let c = m.model.conn.as_ref()?;
    c.graph.contacts.iter().find_map(|k| {
        let other = if parts.contains(&k.female) {
            k.male
        } else if parts.contains(&k.male) {
            k.female
        } else {
            return None;
        };
        if parts.contains(&other) || k.axle.dir.dot(axis).abs() < 0.99 {
            return None;
        }
        let dir = k.axle.dir.normalize();
        let off = (end - k.axle.point).reject_from_normalized(dir);
        if off.length() >= ON_PIN {
            return None;
        }
        let w = if dir.dot(axis) < 0.0 { -dir } else { dir };
        let inst = c.inst_of[other as usize] as usize;
        let x = m.model.loaded.scene.instances[inst].xform;
        Some(Pin { inst, at: x.inverse().transform_point3(end - off), axis: (x.matrix3.inverse() * w).normalize() })
    })
}

/// How telescope `t` fits: its ends' pins (a pump's or cylinder's end B may be free), and where
/// its helper goes.
fn fit(m: &ModelView, t: &Tele) -> Result<Fit, String> {
    fit_on_pins(m, &t.shock, t.frame, t.slid, &t.insts)
}

/// How telescope `s` (its frame, end B out by `slid`, drawn by instances `insts`) fits on the
/// pins its ends are on (end B's may be free).
pub(crate) fn fit_on_pins(m: &ModelView, s: &Shock, frame: DAffine3, slid: f64, insts: &[usize]) -> Result<Fit, String> {
    let c = m.model.conn.as_ref().ok_or("no connections yet")?;
    let scene = &m.model.loaded.scene;
    let parts: Vec<u32> = insts.iter().filter_map(|&i| c.part_of.get(i).copied().flatten()).collect();
    let a = frame.transform_point3(s.a);
    let b = frame.transform_point3(s.b + s.slide * slid);
    let pa = seated(m, &parts, a, (frame.matrix3 * s.pin).normalize()).ok_or("its body's end is on no pin")?;
    let pb = seated(m, &parts, b, (frame.matrix3 * s.pin_b).normalize());
    let xa = scene.instances[pa.inst].xform;
    let across = |p: DVec3| p.reject_from_normalized((s.b - s.a).normalize_or(s.slide)).length() > 0.5;
    let roll = (!across(s.pin) && !across(s.pin_b)).then(|| (xa.matrix3.inverse() * (frame.matrix3 * s.roll_ref())).normalize());
    let mut chain = chain_of(scene, scene.instances[pa.inst].parent);
    let (pins, along) = match pb {
        Some(pb) => {
            if let Some(by) = s.out_of_stroke(a.distance(b)) {
                return Err(format!("its pins are {:.1} LDU out of its stroke", by.abs()));
            }
            chain = common(&chain, &chain_of(scene, scene.instances[pb.inst].parent));
            (vec![pa, pb], None)
        }
        // Its knob (or rod) free: it rests as long as it is drawn, pointing as it does.
        None => (vec![pa], Some((xa.matrix3.inverse() * (b - a)).normalize())),
    };
    Ok(Fit { pins, along, roll, chain })
}

/// The held valves in the model (each line once), with what they split into.
fn held_valves(m: &ModelView, lib: &Library) -> Vec<HeldValve> {
    let Some(c) = &m.model.conn else { return Vec::new() };
    let scene = &m.model.loaded.scene;
    let doc = m.model.editor.doc();
    let mut seen = BTreeSet::new();
    let mut out = Vec::new();
    for a in c.air.parts.iter().filter(|a| a.kind == AirKind::Valve && a.state.is_some() && a.lever.is_none()) {
        let inst = c.inst_of[a.part as usize] as usize;
        let i = &scene.instances[inst];
        if i.assembly.is_some() || !seen.insert(i.origin) {
            continue;
        }
        let Some((colour, xform, name)) = line_ref(doc, i.origin) else { continue };
        let parts = crate::valve_ui::pieces(lib, &name, colour, xform);
        if parts.len() >= 2 {
            out.push(HeldValve { inst, line: i.origin, parts });
        }
    }
    out
}

/// What converting would do in the model as it is.
fn plan(m: &ModelView, lib: &Library, store: &PartDataStore) -> Plan {
    let Some(c) = &m.model.conn else { return Plan::default() };
    let scene = &m.model.loaded.scene;
    let doc = m.model.editor.doc();
    let mut plan = Plan::default();
    // LDCad hoses: their members, each placement once.
    let mut hoses: Vec<(At, String, u32, &'static str, LdcadPath, DAffine3)> = Vec::new();
    let mut seen = BTreeSet::new();
    for p in &scene.placements {
        if !seen.insert(p.origin) {
            continue;
        }
        let Some(path) = member_path(doc, p.file) else { continue };
        let fams: Vec<&'static str> = path.caps.iter().filter_map(|cap| tube_family(lib, &cap.part)).collect();
        let Some(&family) = fams.first() else { continue };
        let Some((colour, _, file)) = line_ref(doc, p.origin) else { continue };
        if fams.len() != path.caps.len() {
            plan.left.push(format!("{}: a cap is not a tube end", file.as_str()));
            continue;
        }
        hoses.push((p.origin, file.to_string(), colour.0, family, path, p.xform));
    }
    if hoses.is_empty() {
        return plan;
    }
    // Nipples a hose can end on: the air parts the app knows (valves drawn held become their
    // box), and the cylinders and pumps not yet fitted.
    let valves = held_valves(m, lib);
    let teles = find_teles(m, lib, store);
    let mut ports: Vec<Port> = Vec::new();
    for a in &c.air.parts {
        let inst = c.inst_of[a.part as usize] as usize;
        let owner = match valves.iter().position(|v| v.inst == inst) {
            Some(k) => Owner::Valve(k),
            None => Owner::Inst(inst),
        };
        let x = scene.instances[inst].xform;
        for (_, world, dir) in &a.ports {
            ports.push(Port {
                owner,
                at: x.inverse().transform_point3(*world),
                dir: (x.matrix3.inverse() * *dir).normalize(),
                world: *world,
            });
        }
    }
    for (k, t) in teles.iter().enumerate() {
        for &(at, dir) in &t.ports {
            ports.push(Port { owner: Owner::Tele(k), at, dir, world: t.frame.transform_point3(at) });
        }
    }
    let nearest = |p: DVec3| {
        ports.iter().map(|q| (q.world.distance(p), *q)).filter(|(d, _)| *d <= ON_PORT).min_by(|a, b| a.0.total_cmp(&b.0)).map(|(_, q)| q)
    };
    for (line, member, colour, family, path, x) in hoses {
        let caps: Vec<DVec3> = [true, false]
            .iter()
            .filter_map(|&start| path.caps.iter().find(|c| c.start == start).map(|c| (x * c.pose).translation))
            .collect();
        let ends: Option<Vec<Port>> = caps.iter().map(|&p| nearest(p)).collect();
        let Some(ends) = ends.and_then(|e| <[Port; 2]>::try_from(e).ok()) else {
            plan.left.push(format!("{member}: an end is on no nipple"));
            continue;
        };
        let points = path
            .points
            .iter()
            .map(|p| (x.transform_point3(p.at), (x.matrix3 * p.dir).normalize_or_zero()))
            .filter(|(p, _)| caps.iter().all(|c| c.distance(*p) > 2.0))
            .collect();
        plan.hoses.push(Hose { line, member, colour, family, ends, points });
    }
    // The valves and telescopes the hoses are on.
    let on = |o: Owner| plan.hoses.iter().any(|h| h.ends.iter().any(|e| e.owner == o));
    let keep_valves: Vec<usize> = (0..valves.len()).filter(|&k| on(Owner::Valve(k))).collect();
    let keep_teles: Vec<usize> = (0..teles.len()).filter(|&k| on(Owner::Tele(k))).collect();
    // Telescopes that won't fit leave their hoses' ends with nothing to sit on: those hoses
    // stay.
    let mut fits: HashMap<usize, Fit> = HashMap::new();
    for &k in &keep_teles {
        match fit(m, &teles[k]) {
            Ok(f) => {
                fits.insert(k, f);
            }
            Err(e) => plan.left.push(format!("{} cylinder: {e}", teles[k].shock.part)),
        }
    }
    plan.hoses.retain(|h| h.ends.iter().all(|e| !matches!(e.owner, Owner::Tele(k) if !fits.contains_key(&k))));
    // Renumber the owners to the kept valves and telescopes.
    let tele_ix: Vec<usize> = keep_teles.iter().copied().filter(|k| fits.contains_key(k)).collect();
    for h in &mut plan.hoses {
        for e in &mut h.ends {
            e.owner = match e.owner {
                Owner::Valve(k) => Owner::Valve(keep_valves.iter().position(|&x| x == k).unwrap_or(0)),
                Owner::Tele(k) => Owner::Tele(tele_ix.iter().position(|&x| x == k).unwrap_or(0)),
                o => o,
            };
        }
    }
    plan.valves = keep_valves.iter().map(|&k| valves[k].clone()).collect();
    plan.teles = tele_ix.iter().map(|&k| (teles[k].clone(), fits.remove(&k).expect("fitted"))).collect();
    plan
}

/// What the app could convert in the open model (nothing: `None`).
pub fn offer(m: &ModelView, lib: &Library, store: &PartDataStore) -> Option<Offer> {
    let p = plan(m, lib, store);
    if p.hoses.is_empty() {
        return None;
    }
    let count = |k: AirKind| p.teles.iter().filter(|(t, _)| t.kind == k).count();
    Some(Offer {
        hoses: p.hoses.len(),
        cylinders: count(AirKind::Cylinder),
        pumps: count(AirKind::Pump),
        valves: p.valves.len(),
        left: p.left,
    })
}

/// Works out the offer again (after the connections are built) and, the first time a model
/// offers one, the note to show.
pub fn refresh(m: &mut ModelView, lib: &Library, store: &PartDataStore) -> Option<String> {
    let first = m.pneumatics.is_none();
    m.pneumatics = Some(offer(m, lib, store));
    match (first, m.pneumatics.as_ref().and_then(|o| o.as_ref())) {
        (true, Some(o)) => Some(format!("This model's pneumatics can run here ({}): Mechanics › Checks › Convert pneumatics.", o.what())),
        _ => None,
    }
}

/// The id line above line `at`, if it has one.
pub(crate) fn id_above(doc: &EditDoc, (d, f, l): At) -> Option<String> {
    let e = doc.entry((d, f, l.checked_sub(1)?))?;
    let Line::Meta(Meta::Kinebrick(t)) = &e.line else { return None };
    let mut w = t.split_whitespace();
    w.next().filter(|x| x.eq_ignore_ascii_case("ID"))?;
    w.next().map(str::to_string)
}

/// Removes the part line at `at`, and its id line above it if it has one (else the id would name
/// the next part).
pub(crate) fn remove_part(tx: &mut kb_editor::Tx, at: At) -> Result<(), kb_editor::EditError> {
    match id_above(tx.doc(), at) {
        Some(_) => tx.remove((at.0, at.1, at.2 - 1), 2),
        None => tx.remove(at, 1),
    }
}

/// The id the part at line `at` answers to: a fitted cylinder's piece's `<helper>.<n>`, else its
/// own (given one if it has none).
pub(crate) fn id_for(tx: &mut kb_editor::Tx, at: At) -> Result<String, kb_editor::EditError> {
    if let Some(b) = helpers::block_at(tx.doc(), at)
        && let Some(id) = &b.id
        && let Some(n) = b.part_lines(tx.doc()).iter().position(|x| *x == at)
    {
        return Ok(format!("{id}.{n}"));
    }
    Ok(helpers::ensure_id(tx, at)?.0.to_string())
}

/// The override lines that name parts by id (connections, and a timeline's tracks).
const NAMING: [&str; 13] =
    ["JOINT", "MESH", "RATIO", "GROUND", "COLLIDE", "CAM", "CONTACT", "LIMIT", "CLUTCH", "TRACK", "WEIGHT", "NOCONTACTS", "PLAY"];

/// The ids an override line names (`a=`, `b=`, `part=`, `on=`; `p3:1` is `p3`), when it is one.
fn named_ids(line: &Line) -> Vec<&str> {
    let Line::Meta(Meta::Kinebrick(t)) = line else { return Vec::new() };
    let mut w = t.split_whitespace();
    if !w.next().is_some_and(|c| NAMING.iter().any(|n| c.eq_ignore_ascii_case(n))) {
        return Vec::new();
    }
    w.filter_map(|kv| kv.split_once('='))
        .filter(|(k, _)| matches!(*k, "a" | "b" | "part" | "on"))
        .filter_map(|(_, v)| v.split(':').next())
        .collect()
}

/// Every id the document's override lines name, with the part line it names now.
pub(crate) fn override_targets(doc: &EditDoc) -> HashMap<String, LineId> {
    let files = doc.docs().first().map_or(0, |d| d.files.len() as u32);
    let mut out = HashMap::new();
    for f in 0..files {
        for l in 0..doc.file_len(0, f).unwrap_or(0) {
            let Some(e) = doc.entry((0, f, l)) else { continue };
            for id in named_ids(&e.line) {
                if out.contains_key(id) {
                    continue;
                }
                if let Some(at) = helpers::find_path(doc, 0, 0, id).and_then(|p| p.last().copied())
                    && let Some(lid) = doc.line_id(at)
                {
                    out.insert(id.to_string(), lid);
                }
            }
        }
    }
    out
}

/// Removes the override lines naming a part the conversion took away: an id in `before` whose
/// line is gone (a hose segment, a cylinder's loose piece), unless it is in `kept` (a valve's id,
/// on its box now). By line, not by name: a freed id given to another part names a new one.
pub(crate) fn drop_overrides(
    tx: &mut kb_editor::Tx,
    before: &HashMap<String, LineId>,
    kept: &BTreeSet<String>,
) -> Result<usize, kb_editor::EditError> {
    let gone = |doc: &EditDoc, id: &str| before.get(id).is_some_and(|&l| doc.find(l).is_none()) && !kept.contains(id);
    let files = tx.doc().docs()[0].files.len() as u32;
    let mut n = 0;
    for f in 0..files {
        for l in (0..tx.doc().file_len(0, f).unwrap_or(0)).rev() {
            let Some(e) = tx.doc().entry((0, f, l)) else { continue };
            if named_ids(&e.line).iter().any(|id| gone(tx.doc(), id)) {
                tx.remove((0, f, l), 1)?;
                n += 1;
            }
        }
    }
    Ok(n)
}

/// Converts what [`offer`] found, as one undo step. Says what it did.
pub fn convert(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<PartDataStore>,
) -> Result<String, String> {
    let plan = plan(m, lib, store);
    if plan.hoses.is_empty() {
        return Err("no LDCad pneumatic hose here has both ends on a nipple".into());
    }
    let cat = m.model.flex.clone().ok_or("no path families")?;
    m.model.ensure_piece_meshes(lib);
    let meshes = m.model.piece_meshes.clone();
    let scene = m.model.loaded.scene.clone();
    let doc = m.model.editor.doc();
    let lid = |at: At| doc.line_id(at).ok_or_else(|| format!("line {at:?} is gone"));
    // Every line it works on, by its id (lines move as others go and come).
    let valve_lines: Vec<LineId> = plan.valves.iter().map(|v| lid(v.line)).collect::<Result<_, _>>()?;
    let tele_lines: Vec<Vec<LineId>> =
        plan.teles.iter().map(|(t, _)| t.lines.iter().map(|&a| lid(a)).collect()).collect::<Result<_, _>>()?;
    let pin_lines: Vec<Vec<LineId>> =
        plan.teles.iter().map(|(_, f)| f.pins.iter().map(|p| lid(scene.instances[p.inst].origin)).collect()).collect::<Result<_, _>>()?;
    let hose_lines: Vec<LineId> = plan.hoses.iter().map(|h| lid(h.line)).collect::<Result<_, _>>()?;
    let inst_lines: HashMap<usize, LineId> = plan
        .hoses
        .iter()
        .flat_map(|h| h.ends.iter())
        .filter_map(|e| match e.owner {
            Owner::Inst(i) => Some((i, lid(scene.instances[i].origin))),
            _ => None,
        })
        .map(|(i, l)| l.map(|l| (i, l)))
        .collect::<Result<_, _>>()?;
    // Each hose's file: the innermost one placing every part it is on.
    let owner_chain = |o: Owner| match o {
        Owner::Inst(i) => chain_of(&scene, scene.instances[i].parent),
        Owner::Valve(k) => chain_of(&scene, scene.instances[plan.valves[k].inst].parent),
        Owner::Tele(k) => plan.teles[k].1.chain.clone(),
    };
    // A valve's id stays on its box.
    let kept: BTreeSet<String> = plan.valves.iter().filter_map(|v| id_above(doc, v.line)).collect();
    let (mut tubes, mut cylinders, mut pumps) = (0usize, 0usize, 0usize);
    m.edit(r, lib, cache, store, "Convert pneumatics", |tx| {
        // What the override lines name, to drop those whose parts go.
        let before = override_targets(tx.doc());
        let find =
            |tx: &kb_editor::Tx, l: LineId| tx.doc().find(l).ok_or_else(|| kb_editor::EditError::Helper("a line went missing".into()));
        // Valves: their box and lever (the box keeps the valve's id).
        let mut boxes = Vec::new();
        for (v, &l) in plan.valves.iter().zip(&valve_lines) {
            let at = find(tx, l)?;
            let lever = helpers::free_id(tx.doc(), 0, "l").to_string();
            let mut lines = Vec::new();
            for (k, (colour, xform, file)) in v.parts.iter().enumerate() {
                if k > 0 {
                    lines.push(format!("0 !KINEBRICK ID {lever}{}", if k > 1 { format!("_{k}") } else { String::new() }));
                }
                lines.push(kb_ldraw::format_line(&Line::Ref { color: *colour, xform: *xform, file: file.clone() }));
            }
            tx.remove(at, 1)?;
            tx.insert(at, lines)?;
            boxes.push(tx.doc().line_id(at).ok_or_else(|| kb_editor::EditError::Helper("the valve's box".into()))?);
        }
        // Cylinders and pumps: fitted on their pins, their old lines gone.
        let mut shock_ids = Vec::new();
        for (((t, f), lines), pins) in plan.teles.iter().zip(&tele_lines).zip(&pin_lines) {
            let mut ends = Vec::new();
            for (k, (p, &l)) in f.pins.iter().zip(pins).enumerate() {
                let at = find(tx, l)?;
                let id = helpers::ensure_id(tx, at)?.0;
                ends.push(ShockEnd { id, at: p.at, axis: p.axis, roll: if k == 0 { f.roll } else { None }, along: f.along });
            }
            // Its old lines, with their ids.
            for &l in lines {
                remove_part(tx, find(tx, l)?)?;
            }
            let (file, _) = file_of(&scene, &f.chain);
            let id = helpers::free_id(tx.doc(), 0, "s").to_string();
            let colour = t.shock.colour;
            let shock = Shock { ends, colour, ..t.shock.clone() };
            let end = tx.doc().end_of(file.0, file.1).unwrap_or(0);
            helpers::insert(tx, file, end, &id, &shock)?;
            match t.kind {
                AirKind::Pump => pumps += 1,
                _ => cylinders += 1,
            }
            shock_ids.push(id);
        }
        // Hoses: our tubes on the same nipples, through the same points.
        for (h, &l) in plan.hoses.iter().zip(&hose_lines) {
            let Some(fam) = cat.get(h.family).and_then(|f| f.path.clone()) else { continue };
            let chain = common(&owner_chain(h.ends[0].owner), &owner_chain(h.ends[1].owner));
            let (file, copy) = file_of(&scene, &chain);
            let mut ends = Vec::new();
            for e in &h.ends {
                let (on, at, dir) = match e.owner {
                    Owner::Inst(i) => (id_for(tx, find(tx, inst_lines[&i])?)?, e.at, e.dir),
                    Owner::Valve(k) => (helpers::ensure_id(tx, find(tx, boxes[k])?)?.0.to_string(), e.at, e.dir),
                    Owner::Tele(k) => {
                        // On its body piece, in that piece's frame.
                        let (t, _) = &plan.teles[k];
                        let n = t.shock.pieces.iter().position(|q| q.follows == Follows::A).unwrap_or(0);
                        let local = piece_local(&t.shock.pieces[n]).inverse();
                        (format!("{}.{n}", shock_ids[k]), local.transform_point3(e.at), (local.matrix3 * e.dir).normalize())
                    }
                };
                ends.push(CurveEnd { on: Some(on.into()), at, axis: dir, hole: Hole::Round, w: 1.0, up: None });
            }
            let Ok(ends) = <[CurveEnd; 2]>::try_from(ends) else { continue };
            let to_file = copy.inverse();
            let guides = h
                .points
                .iter()
                .map(|(p, d)| Guide::Point {
                    on: None,
                    at: to_file.transform_point3(*p),
                    dir: Some((to_file.matrix3 * *d).normalize_or_zero()),
                    w_in: 1.0,
                    w_out: 1.0,
                    up: None,
                })
                .collect();
            remove_part(tx, find(tx, l)?)?;
            let id = helpers::free_id(tx.doc(), 0, "c").to_string();
            let curve = Curve {
                family: h.family.into(),
                part: "".into(),
                colour: h.colour,
                size: Size::Handle(CUT_HANDLE),
                file: format!("kb-{id}.dat").into(),
                ends,
                guides,
            };
            let end = tx.doc().end_of(file.0, file.1).unwrap_or(0);
            helpers::insert(tx, file, end, &id, &CurveHelper { curve, family: fam, meshes: meshes.clone(), kept: None })?;
            tubes += 1;
        }
        let members: Vec<_> = plan.hoses.iter().map(|h| h.member.as_str().into()).collect();
        helpers::remove_unused_files(tx, 0, &members)?;
        drop_overrides(tx, &before, &kept).map(|_| ())
    })?;
    let mut what = vec![format!("{tubes} tube{}", if tubes == 1 { "" } else { "s" })];
    if cylinders > 0 {
        what.push(format!("{cylinders} cylinder{}", if cylinders == 1 { "" } else { "s" }));
    }
    if pumps > 0 {
        what.push(format!("{pumps} pump{}", if pumps == 1 { "" } else { "s" }));
    }
    if !plan.valves.is_empty() {
        what.push(format!("{} valve{}", plan.valves.len(), if plan.valves.len() == 1 { "" } else { "s" }));
    }
    let left = if plan.left.is_empty() { String::new() } else { format!(" Left as they are: {}.", plan.left.join("; ")) };
    Ok(format!(
        "Converted the pneumatics: {}. In Simulate, push a pump in (drag its knob, or give it a timeline track) and turn a valve's lever.{left}",
        what.join(", ")
    ))
}

/// The suggestion, as a note in the Checks tab with its button; true when it was clicked.
pub fn checks_note(ui: &mut egui::Ui, m: &ModelView) -> bool {
    let Some(Some(o)) = &m.pneumatics else { return false };
    crate::kit::gap(ui);
    let text = format!(
        "This model's pneumatics are drawn, not made to run: {} the app can simulate. Convert makes them tubes, fitted cylinders and pumps, and valves with levers (one Undo puts it back).",
        o.what()
    );
    // The text the pane's width, the button under it (beside it, a long note wraps to a column).
    crate::kit::note(ui, crate::kit::Tone::Plain, &text, None);
    ui.add_space(crate::theme::space::S);
    ui.add(crate::kit::Btn::primary("Convert pneumatics"))
        .on_hover_text("Converts the LDCad hoses, cylinders, pumps and valves so the air simulates")
        .clicked()
}

/// Whether there is a suggestion to show (for the Checks tab's count).
pub fn offered(m: &ModelView) -> bool {
    matches!(&m.pneumatics, Some(Some(_)))
}
