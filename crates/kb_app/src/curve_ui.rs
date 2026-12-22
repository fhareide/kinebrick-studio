//! *Flexible axle* and *Hose* (plan `build-helpers.md` B5): two selected parts with a free hole
//! each get a part bent between the holes, written as a `CURVE` helper.
//!
//! The nearest pair of free holes is used, each left on the side facing the other (a hole with an
//! axle in one end, an axle joiner say, by its free end). A flexible
//! axle is the shortest library length that reaches; a hose is cut to a natural bend (its shape
//! gives its length) and named after the shortest hose it can be cut from. A *Cable* (plan
//! `play-controls.md` §3) goes from a free socket of each part: a plug seated on each, the way
//! round that faces the other, and the wire cut to length between them, twisting as it must. It goes in at once, as
//! one undo entry (a plain model becomes MPD content for its shape), and a session stays open: `U`
//! and `I` take the next shorter or longer axle (a hose: a tighter or rounder bend) within the
//! same undo entry, Enter keeps it, Esc takes it off. In Simulate a flexible axle keyed in both holes turns them together
//! ([`crate::overrides::curve_couplings`]).

use crate::view::ModelView;
use glam::{DAffine3, DVec3};
use kb_editor::curve::{CUT_HANDLE, Curve, CurveEnd, CurveHelper, CurveKind, Hole, Size};
use kb_editor::helpers;
use kb_ldraw::Library;
use kb_partdata::flex::PathFamily;
use kb_partdata::schema::{AirKind, PlugSystem};
use kb_partdata::{ConnKind, FeatureR, Gender, SecKind};
use kb_render::Renderer;
use std::sync::Arc;

/// A hose's handles grow or shrink by this with `U` and `I`.
const HOSE_STEP: f64 = 1.25;
/// A hole with something in it is free at an end when this much of it is left (LDU).
const MIN_FREE: f64 = 10.0;

/// The part being placed.
#[derive(Debug, Clone)]
pub struct Session {
    /// Its helper id (`c1`).
    pub id: String,
    key: u64,
    pub kind: CurveKind,
    /// The part and its length.
    pub part: String,
    pub length: f64,
    /// How much longer the path is than the straight line between the holes.
    pub bow: Option<f64>,
    pub problem: Option<String>,
    /// What else went in with it (an adapter).
    pub note: Option<String>,
}

/// A free hole of a selected part, in its own frame.
#[derive(Debug, Clone)]
struct FreeHole {
    at: kb_editor::At,
    centre: DVec3,
    axis: DVec3,
    /// Part of the hole is taken: the way out of its free end (along `axis`, or against it).
    side: Option<f64>,
    hole: Hole,
    radius: f64,
    xform: DAffine3,
    /// A plug's top, across its way out (a cable's end), in the part's frame.
    up: Option<DVec3>,
    /// Where a device's own wire leaves it (a lead's first end), not a socket.
    fixed: bool,
    /// A socket: the plug system it takes (a PF extension wire's 9V end goes on a 9V one).
    sits: Option<PlugSystem>,
    /// A device's own wire: how long it is (LDU; 0 when not known: cut to its path).
    lead: f64,
}

/// The path family a curve kind is made from (B5 knows flexible axles and Flex-System hoses).
fn family(m: &ModelView, kind: CurveKind) -> Option<PathFamily> {
    m.model.flex.as_deref()?.get(kind.family())?.path.clone().filter(|p| !p.parts.is_empty() || p.max_cut.is_some())
}

/// A plug seated this near a socket's seat's height (LDU) takes it.
const PLUG_ON: f64 = 2.0;
/// A plug is 2 × 2: one seated this near a socket across (LDU, either way) covers it (a 9V
/// battery box's seats overlap, 20 apart).
const PLUG_SPAN: f64 = 39.0;

/// Where a plug's wire leaves it and which way, in its own frame (its +Y the wire's flat): the PF
/// plug's ribbon, the 9V plug's twin wire (both along +X), the Powered Up plug's ribbon (along −Z,
/// the plug going in along +Z).
pub(crate) fn wire_exit(sys: PlugSystem) -> (DVec3, DVec3) {
    sys.wire_exit()
}

/// The Cable action's wire: a device's own wire to a free socket of its system on the other part
/// (PF, then Powered Up), else an extension wire between free sockets both parts have (PF, then
/// 9V). Any other kind is itself.
fn resolve(m: &ModelView, kind: CurveKind) -> CurveKind {
    match kind {
        CurveKind::Cable(_) => [
            CurveKind::Lead(PlugSystem::Pf),
            CurveKind::Lead(PlugSystem::Pf2),
            CurveKind::Cable(PlugSystem::Pf),
            CurveKind::Cable(PlugSystem::NineV),
        ]
        .into_iter()
        .find(|&k| pick_holes(m, k).is_some())
        .unwrap_or(kind),
        k => k,
    }
}

/// For a cable (`kind`), on each of the two selected top-level parts: the free sockets of its plug
/// system, each way a plug fits it as a cable's end (where its wire leaves the plug, which way,
/// and the plug's top); for a lead, also where a device's own wire of that system leaves it. None
/// unless exactly two parts are selected. A socket with a plug on it is not free, nor a device
/// whose wire is laid already.
fn selected_sockets(m: &ModelView, kind: CurveKind) -> Option<[Vec<FreeHole>; 2]> {
    let (system, lead) = match kind {
        CurveKind::Cable(s) => (s, false),
        CurveKind::Lead(s) => (s, true),
        _ => return None,
    };
    if m.selection.len() != 2 {
        return None;
    }
    // A PF wire's plug body also sits on 9V sockets: an extension wire's 9V end, or (for a lead)
    // the adapter that goes between.
    let nine_v = system == PlugSystem::Pf;
    let out: Vec<Vec<FreeHole>> = m
        .selection
        .iter()
        .map(|&i| {
            let mut v = part_ends(m, i, system, system, lead, true)?;
            if nine_v {
                v.extend(part_ends(m, i, PlugSystem::NineV, system, false, true)?);
            }
            Some(v)
        })
        .collect::<Option<_>>()?;
    let [a, b]: [Vec<FreeHole>; 2] = out.try_into().ok()?;
    Some([a, b])
}

/// Top-level part `i`'s cable ends: each way a plug of body `body` fits each of its sockets of
/// system `system`, and with `lead` where its own wire of system `body` leaves it (`fixed`).
/// `free`: leave out a socket with a plug on it and a device whose wire is laid. None for a part
/// that is not top-level or has no data.
fn part_ends(m: &ModelView, i: usize, system: PlugSystem, body: PlugSystem, lead: bool, free: bool) -> Option<Vec<FreeHole>> {
    let c = m.model.conn.as_ref()?;
    let scene = &m.model.loaded.scene;
    let inst = &scene.instances[i];
    if inst.parent.is_some() || inst.assembly.is_some() || (inst.origin.0, inst.origin.1) != (0, 0) {
        return None;
    }
    // Where plugs are: parts, and the plugs drawn in cables (model space).
    let plugs: Vec<(usize, DVec3)> = scene
        .instances
        .iter()
        .enumerate()
        .map(|(k, o)| (k, o.xform.translation))
        .chain((0..scene.instances.len()).flat_map(|k| member_plugs(m, k).into_iter().map(move |(_, x)| (k, x.translation))))
        .collect();
    let taken_at = |seat: DAffine3| {
        let to_seat = seat.inverse();
        plugs.iter().any(|&(k, at)| {
            let d = to_seat.transform_point3(at);
            k != i && d.y.abs() < PLUG_ON && d.x.abs() < PLUG_SPAN && d.z.abs() < PLUG_SPAN
        })
    };
    // A cable: the tops of its plugs, where another plug stacks.
    let tops = cable_tops(m, i, system);
    if !tops.is_empty() || c.part_of.get(i).copied().flatten().is_none() {
        let inv = inst.xform.inverse();
        let (exit, way) = wire_exit(body);
        return Some(
            tops.into_iter()
                .filter(|seats| !(free && seats.first().is_some_and(|&s| taken_at(s))))
                .flatten()
                .map(|seat| {
                    let pose = inv * seat;
                    FreeHole {
                        at: inst.origin,
                        centre: pose.transform_point3(exit),
                        axis: pose.matrix3 * way,
                        side: Some(1.0),
                        hole: Hole::Round,
                        radius: 0.0,
                        xform: inst.xform,
                        up: Some(pose.matrix3.y_axis),
                        fixed: false,
                        sits: Some(system),
                        lead: 0.0,
                    }
                })
                .collect(),
        );
    }
    let p = c.part_of.get(i).copied().flatten()?;
    let mut ends = Vec::new();
    for f in &c.parts[p as usize].data.features {
        let kb_partdata::FeatureR::Electric { sockets, blocked, .. } = f else { continue };
        for (s, (sys, poses)) in sockets.iter().enumerate() {
            if *sys != system {
                continue;
            }
            let Some(seat) = poses.first() else { continue };
            let taken = taken_at(inst.xform * *seat);
            if free && taken {
                continue;
            }
            let (exit, way) = wire_exit(body);
            // Not a way the part is in the wire's way.
            let blocked = blocked.get(s).cloned().unwrap_or_default();
            ends.extend(poses.iter().enumerate().filter(|(k, _)| !blocked.contains(k)).map(|(_, pose)| FreeHole {
                at: inst.origin,
                centre: pose.transform_point3(exit),
                axis: pose.matrix3 * way,
                side: Some(1.0),
                hole: Hole::Round,
                radius: 0.0,
                xform: inst.xform,
                up: Some(pose.matrix3.y_axis),
                fixed: false,
                sits: Some(system),
                lead: 0.0,
            }));
        }
    }
    // A device's own wire, where it leaves the device; laid already when a part sits there
    // (its first piece).
    for f in &c.parts[p as usize].data.features {
        let kb_partdata::FeatureR::Electric { cable: Some((sys, at, dir, up, len)), .. } = f else { continue };
        if !lead || *sys != body {
            continue;
        }
        let world = inst.xform.transform_point3(*at);
        if free && scene.instances.iter().enumerate().any(|(k, o)| k != i && o.xform.translation.distance(world) < PLUG_ON) {
            continue;
        }
        ends.push(FreeHole {
            at: inst.origin,
            centre: *at,
            axis: *dir,
            side: Some(1.0),
            hole: Hole::Round,
            radius: 0.0,
            xform: inst.xform,
            up: Some(*up),
            fixed: true,
            sits: None,
            lead: *len,
        });
    }
    Some(ends)
}

/// A plug part with a socket on its top, where another plug stacks: the PF plugs (the PF
/// extension wire's 9V end has PF studs on top too) and the 9V plug's top. The socket's system
/// and how many ways a plug fits it: a PF plug stacks one way only, its wire leaving the same
/// way as the one under it; a 9V plug any of four.
fn plug_top(stem: &str) -> Option<(PlugSystem, u32)> {
    match stem.to_ascii_lowercase().as_str() {
        "58124c01" | "58124c02" => Some((PlugSystem::Pf, 1)),
        "6625c01" => Some((PlugSystem::NineV, 4)),
        _ => None,
    }
}

/// A plug's top is this far above it (LDU): the seat of a plug stacked on it.
const PLUG_TOP: f64 = 16.0;

/// The plug parts a cable's member draws, when top-level instance `i` is one (a `kb-` file): each
/// one's name stem and pose (model space). Empty for any other instance.
pub(crate) fn member_plugs(m: &ModelView, i: usize) -> Vec<(String, DAffine3)> {
    let scene = &m.model.loaded.scene;
    let inst = &scene.instances[i];
    let kb_mesh::MeshKey::Doc { doc, file } = inst.mesh else { return Vec::new() };
    let Some((_, f)) = scene.doc_file(doc, file) else { return Vec::new() };
    if inst.parent.is_some() || !f.name.as_ref().is_some_and(|n| n.as_str().to_ascii_lowercase().starts_with(helpers::FILE_PREFIX)) {
        return Vec::new();
    }
    f.lines
        .iter()
        .filter_map(|e| match &e.line {
            kb_ldraw::Line::Ref { xform, file, .. } if crate::view::cable_drop::is_plug(file.stem()) => {
                Some((file.stem().to_string(), inst.xform * *xform))
            }
            _ => None,
        })
        .collect()
}

/// The seats on the tops of the plugs in cable member `i` that take a plug of `system`: each
/// plug's seats, one for each way a plug fits (model space).
fn cable_tops(m: &ModelView, i: usize, system: PlugSystem) -> Vec<Vec<DAffine3>> {
    member_plugs(m, i)
        .into_iter()
        .filter_map(|(stem, x)| {
            let (sys, turns) = plug_top(&stem)?;
            (sys == system).then(|| {
                (0..turns)
                    .map(|k| {
                        let turn = glam::DMat3::from_rotation_y(std::f64::consts::TAU * f64::from(k) / f64::from(turns));
                        x * DAffine3::from_translation(DVec3::new(0.0, -PLUG_TOP, 0.0)) * DAffine3::from_mat3(turn)
                    })
                    .collect()
            })
        })
        .collect()
}

/// The sockets of `system` on top-level parts with no plug part on them, for a cable's end (its
/// plug of body `body`) being moved: each one's instance, its wire exit, the way out and the
/// plug's top (model space).
pub(crate) fn sockets(m: &ModelView, system: PlugSystem, body: PlugSystem) -> Vec<(usize, DVec3, DVec3, DVec3)> {
    (0..m.model.loaded.scene.instances.len())
        .flat_map(|i| {
            part_ends(m, i, system, body, false, true).unwrap_or_default().into_iter().map(move |h| {
                let up = h.up.unwrap_or(DVec3::Y);
                (
                    i,
                    h.xform.transform_point3(h.centre),
                    (h.xform.matrix3 * h.axis).normalize_or_zero(),
                    (h.xform.matrix3 * up).normalize_or_zero(),
                )
            })
        })
        .collect()
}

/// A cable end at model point `at`, leaving along `axis` with its plug's top `up` (model space),
/// on the socket of a top-level part there (or with `lead`, a device's wire exit): that part's
/// line and the end in its frame. A plug seated within half an LDU, its wire the same way. The
/// plug's body is `body`, the socket `system` (a PF plug with a 9V bottom on a 9V socket).
pub(crate) fn socket_at(
    m: &ModelView,
    system: PlugSystem,
    body: PlugSystem,
    lead: bool,
    at: DVec3,
    axis: DVec3,
) -> Option<(kb_editor::At, CurveEnd)> {
    let scene = &m.model.loaded.scene;
    (0..scene.instances.len()).find_map(|i| {
        let h = part_ends(m, i, system, body, lead, false)?.into_iter().find(|h| {
            h.xform.transform_point3(h.centre).distance(at) < 0.5 && (h.xform.matrix3 * h.axis).normalize_or_zero().dot(axis) > 0.99
        })?;
        Some((h.at, CurveEnd { on: None, at: h.centre, axis: h.axis, hole: Hole::Round, w: 1.0, up: h.up }))
    })
}

/// A nipple whose tip has a tube's end this near has that tube on it (LDU).
const TUBE_ON: f64 = 8.0;

/// The nipples of the two selected parts that have any (male round, radius 3 to 4.5 LDU: a tube
/// goes over them), each at its tip facing out (none unless exactly two such parts are selected;
/// a fitted cylinder selects its pieces, of which its body has the nipples). Nipples with a tube
/// on them are left out.
fn selected_nipples(m: &ModelView) -> Option<[Vec<FreeHole>; 2]> {
    let c = m.model.conn.as_ref()?;
    let scene = &m.model.loaded.scene;
    // The pieces one helper made (a fitted cylinder's) count as one part.
    let mut out: Vec<(Option<kb_editor::At>, Side)> = Vec::new();
    for &i in &m.selection {
        let inst = &scene.instances[i];
        if inst.parent.is_some() || inst.assembly.is_some() || (inst.origin.0, inst.origin.1) != (0, 0) {
            return None;
        }
        let block = helpers::block_at(m.model.editor.doc(), inst.origin).map(|b| (b.file.0, b.file.1, b.begin));
        // A piece with no data (a cylinder's spring) has no nipples.
        let Some(p) = c.part_of.get(i).copied().flatten() else { continue };
        let data = &c.parts[p as usize].data;
        let mid = data.conns.iter().map(|k| k.origin).sum::<DVec3>() / data.conns.len().max(1) as f64;
        // What each nipple is to the air: the part's kind and the port's id (a valve's `in`).
        let ports: Vec<Port> = data
            .features
            .iter()
            .filter_map(|f| match f {
                FeatureR::Air { kind, ports, .. } => Some(ports.iter().map(|(id, at, _)| (*kind, id.to_string(), *at)).collect::<Vec<_>>()),
                _ => None,
            })
            .flatten()
            .collect();
        let nipples = data
            .conns
            .iter()
            .filter_map(|conn| {
                let ConnKind::Cyl { gender: Gender::Male, sections, .. } = &conn.kind else { return None };
                let r = sections.iter().map(|s| s.radius).fold(f64::MAX, f64::min);
                if !(3.0..=4.5).contains(&r) || sections.iter().any(|s| s.kind == SecKind::Axle) {
                    return None;
                }
                // Its tip: the end farther from the part's middle.
                let (a, b) = (conn.origin, conn.origin + conn.axis * conn.length());
                let (tip, out) = if b.distance(mid) >= a.distance(mid) { (b, conn.axis) } else { (a, -conn.axis) };
                // One with a tube on it already is not free.
                let world = inst.xform.transform_point3(tip);
                if c.air.tubes.iter().flat_map(|t| t.ends.iter()).any(|e| e.1.distance(world) < TUBE_ON) {
                    return None;
                }
                let port = ports
                    .iter()
                    .filter(|p| p.2.distance(tip) < PORT_AT)
                    .min_by(|a, b| a.2.distance(tip).total_cmp(&b.2.distance(tip)))
                    .cloned();
                Some((
                    FreeHole {
                        at: inst.origin,
                        centre: tip,
                        axis: out,
                        side: Some(1.0),
                        hole: Hole::Round,
                        radius: r,
                        xform: inst.xform,
                        up: None,
                        fixed: false,
                        sits: None,
                        lead: 0.0,
                    },
                    port,
                ))
            })
            .collect::<Vec<_>>();
        if nipples.is_empty() {
            continue;
        }
        match out.iter_mut().find(|(b, _)| b.is_some() && *b == block) {
            Some((_, v)) => v.extend(nipples),
            None => out.push((block, nipples)),
        }
    }
    let [(_, a), (_, b)]: [(Option<kb_editor::At>, Side); 2] = out.try_into().ok()?;
    let (ka, kb) = (air_kind(&a), air_kind(&b));
    Some([valve_side(a, kb), valve_side(b, ka)])
}

/// A nipple's port: its part's air kind, the port's id and where it is (part frame).
type Port = (AirKind, String, DVec3);
/// One part's free nipples, each with its port.
type Side = Vec<(FreeHole, Option<Port>)>;
/// A nipple's tip is this near its port (LDU).
const PORT_AT: f64 = 4.0;

fn air_kind(side: &[(FreeHole, Option<Port>)]) -> Option<AirKind> {
    side.iter().find_map(|(_, p)| p.as_ref().map(|p| p.0))
}

/// A valve's nipples for a tube to a part of kind `other`: its outlets (`a`, `b`) for a cylinder,
/// its supply (`in`) for anything else (a pump, a tank, a T-piece), when one of those is free.
fn valve_side(side: Vec<(FreeHole, Option<Port>)>, other: Option<AirKind>) -> Vec<FreeHole> {
    let is_valve = air_kind(&side) == Some(AirKind::Valve);
    let wanted = |p: &Option<Port>| {
        let id = p.as_ref().map_or("", |p| p.1.as_str());
        if other == Some(AirKind::Cylinder) { id == "a" || id == "b" } else { id == "in" }
    };
    if is_valve && other.is_some() && side.iter().any(|(_, p)| wanted(p)) {
        side.into_iter().filter(|(_, p)| wanted(p)).map(|(h, _)| h).collect()
    } else {
        side.into_iter().map(|(h, _)| h).collect()
    }
}

/// The free holes of each of the two selected top-level parts (none unless exactly two are).
fn selected_holes(m: &ModelView) -> Option<[Vec<FreeHole>; 2]> {
    let c = m.model.conn.as_ref()?;
    if m.selection.len() != 2 {
        return None;
    }
    let scene = &m.model.loaded.scene;
    let mut out: Vec<Vec<FreeHole>> = Vec::new();
    for &i in &m.selection {
        let inst = &scene.instances[i];
        if inst.parent.is_some() || inst.assembly.is_some() || (inst.origin.0, inst.origin.1) != (0, 0) {
            return None;
        }
        let p = c.part_of.get(i).copied().flatten()?;
        let local = inst.xform.inverse();
        let holes = c.parts[p as usize]
            .data
            .conns
            .iter()
            .enumerate()
            .filter_map(|(ci, conn)| {
                let ConnKind::Cyl { gender: Gender::Female, sections, .. } = &conn.kind else { return None };
                if sections.is_empty() {
                    return None;
                }
                // What is in the hole already, as a stretch along it (0 at its start).
                let len = conn.length();
                let along = |w: DVec3| (local.transform_point3(w) - conn.origin).dot(conn.axis);
                let taken: Vec<(f64, f64)> = c
                    .graph
                    .contacts
                    .iter()
                    .filter(|k| k.female == p && k.female_ci == Some(ci as u32))
                    .map(|k| {
                        let (t0, t1) = (along(k.point + k.dir * k.male_range.0), along(k.point + k.dir * k.male_range.1));
                        (t0.min(t1).max(0.0), t0.max(t1).min(len))
                    })
                    .collect();
                // The free stretch at an end: all of it, or what the parts in it leave at one end.
                let (from, to, side) = if taken.is_empty() {
                    (0.0, len, None)
                } else {
                    let first = taken.iter().map(|t| t.0).fold(len, f64::min);
                    let last = taken.iter().map(|t| t.1).fold(0.0, f64::max);
                    if len - last >= first { (last, len, Some(1.0)) } else { (0.0, first, Some(-1.0)) }
                };
                if to - from < MIN_FREE {
                    return None;
                }
                let hole = if sections.iter().any(|s| s.kind == SecKind::Axle) { Hole::Axle } else { Hole::Round };
                let radius = sections.iter().map(|s| s.radius).fold(f64::MAX, f64::min);
                let centre = conn.origin + conn.axis * ((from + to) / 2.0);
                Some(FreeHole {
                    at: inst.origin,
                    centre,
                    axis: conn.axis,
                    side,
                    hole,
                    radius,
                    xform: inst.xform,
                    up: None,
                    fixed: false,
                    sits: None,
                    lead: 0.0,
                })
            })
            .collect();
        out.push(holes);
    }
    let [a, b]: [Vec<FreeHole>; 2] = out.try_into().ok()?;
    Some([a, b])
}

/// The nearest pair of holes that take `kind`, each axis turned to face the other hole.
fn pick_holes(m: &ModelView, kind: CurveKind) -> Option<(FreeHole, FreeHole)> {
    let [a, b] = match kind {
        CurveKind::Tube => selected_nipples(m)?,
        CurveKind::Cable(_) | CurveKind::Lead(_) => selected_sockets(m, kind)?,
        CurveKind::Axle | CurveKind::Hose => selected_holes(m)?,
    };
    // An axle needs a hole it fits through; a hose (3 mm) also goes in clips and bar holders.
    let fits = |h: &&FreeHole| match kind {
        CurveKind::Axle => h.radius >= 4.5,
        CurveKind::Hose => h.radius >= 3.5,
        CurveKind::Tube | CurveKind::Cable(_) | CurveKind::Lead(_) => true,
    };
    // A lead runs from a device's own wire to a socket (a 9V one through an adapter); an
    // extension wire between two sockets, each end on one it fits (a PF wire's 9V end on a 9V
    // socket, its PF end on a PF one).
    let start = family(m, kind).and_then(|f| match f.start_fit {
        Some(kb_partdata::flex::EndFit::Plug(s)) => Some(s),
        _ => None,
    });
    let pairs = |x: &(&FreeHole, &FreeHole)| match kind {
        CurveKind::Lead(_) => x.0.fixed != x.1.fixed,
        CurveKind::Cable(sys) => {
            let on = |h: &FreeHole, s: PlugSystem| !h.fixed && h.sits == Some(s);
            match start.filter(|&s| s != sys) {
                Some(s0) => (on(x.0, s0) && on(x.1, sys)) || (on(x.1, s0) && on(x.0, sys)),
                None => on(x.0, sys) && on(x.1, sys),
            }
        }
        _ => !x.0.fixed && !x.1.fixed,
    };
    // A device's plug goes straight on a socket of its own system before through an adapter.
    let adapter = |x: (&FreeHole, &FreeHole)| {
        let lead_sys = match kind {
            CurveKind::Lead(s) => Some(s),
            _ => None,
        };
        if [x.0, x.1].iter().any(|h| h.sits.is_some() && h.sits != lead_sys && lead_sys.is_some()) { 1000.0 } else { 0.0 }
    };
    let world = |h: &FreeHole| h.xform.transform_point3(h.centre);
    // The nearest pair; a plug that fits either way round is turned so its wire leaves toward
    // the other end (that way is the nearer as well, but say so: it decides a tie).
    let way = |h: &FreeHole, to: DVec3| (h.xform.matrix3 * h.axis).normalize_or_zero().dot((to - world(h)).normalize_or_zero());
    let cost = |x: (&FreeHole, &FreeHole)| {
        let d = world(x.0).distance(world(x.1));
        if matches!(kind, CurveKind::Cable(_) | CurveKind::Lead(_)) {
            d - 10.0 * (way(x.0, world(x.1)) + way(x.1, world(x.0))) + adapter(x)
        } else {
            d
        }
    };
    let (ha, hb) = a
        .iter()
        .filter(fits)
        .flat_map(|ha| b.iter().filter(fits).map(move |hb| (ha, hb)))
        .filter(pairs)
        .min_by(|x, y| cost(*x).total_cmp(&cost(*y)))?;
    let face = |h: &FreeHole, to: DVec3| {
        let w = (h.xform.matrix3 * h.axis).normalize_or_zero();
        let toward = (to - world(h)).normalize_or_zero();
        // Across the gap (side by side holes), the curve goes up (−Y) first.
        let dot = w.dot(toward);
        let sign = if let Some(s) = h.side {
            s
        } else if dot.abs() > 0.2 {
            dot.signum()
        } else if w.dot(-DVec3::Y) < 0.0 {
            -1.0
        } else {
            1.0
        };
        FreeHole { axis: h.axis * sign, ..h.clone() }
    };
    Some((face(ha, world(hb)), face(hb, world(ha))))
}

/// True when the action shows: two parts with free holes that take it.
pub fn can_add(m: &ModelView, kind: CurveKind) -> bool {
    let kind = resolve(m, kind);
    // It runs between two parts: with more selected it would be noise in the menus.
    m.selection.len() == 2
        && m.build
        && m.curve.is_none()
        && m.band.is_none()
        && m.chain.is_none()
        && family(m, kind).is_some()
        && pick_holes(m, kind).is_some()
}

fn ends(a: &FreeHole, b: &FreeHole, ids: [&str; 2]) -> [CurveEnd; 2] {
    [(a, ids[0]), (b, ids[1])].map(|(h, id)| CurveEnd { on: Some(id.into()), at: h.centre, axis: h.axis, hole: h.hole, w: 1.0, up: h.up })
}

/// The curve: an axle of `size`'s length (its part by length), a cable of a stock length (its
/// name), a hose cut to its shape.
fn make(fam: &PathFamily, kind: CurveKind, size: Size, ends: [CurveEnd; 2], file: &str) -> Curve {
    let part = match size {
        Size::Length(l) => fam
            .parts
            .iter()
            .find(|a| (a.length - l).abs() < 1e-6)
            .map(|a| a.part.as_str())
            .or_else(|| fam.stock.iter().find(|s| (s.length - l).abs() < 1e-6).map(|s| s.name.as_str()))
            .unwrap_or_default(),
        Size::Handle(_) => "",
    };
    Curve { family: kind.family().into(), part: part.into(), colour: 0, size, file: file.into(), ends, guides: Vec::new() }
}

/// How to start: the shortest axle (or wire sold) that reaches, a device's own wire its length,
/// or a hose's natural bend. A wire no length of which reaches: why.
fn first_size(fam: &PathFamily, kind: CurveKind, ends: &[CurveEnd; 2], poses: &[DAffine3], lead: f64) -> Result<Size, String> {
    let fits = |l: f64| make(fam, kind, Size::Length(l), ends.clone(), "x").layout(fam, poses).is_ok();
    let gap = || poses[0].transform_point3(ends[0].at).distance(poses[1].transform_point3(ends[1].at));
    match kind {
        CurveKind::Axle => {
            let l = fam.parts.iter().map(|a| a.length).find(|&l| fits(l)).or(fam.parts.last().map(|a| a.length)).unwrap_or(0.0);
            Ok(Size::Length(l))
        }
        CurveKind::Cable(sys) if !fam.stock.is_empty() => match fam.stock.iter().find(|s| fits(s.length)) {
            Some(s) => Ok(Size::Length(s.length)),
            None => Err(too_far(gap(), &format!("the longest {} ({})", wire_noun(sys), stock_words(fam.stock.last().expect("stock"))))),
        },
        CurveKind::Lead(_) if lead > 0.0 => {
            if fits(lead) {
                Ok(Size::Length(lead))
            } else {
                Err(too_far(gap(), &format!("the device's own wire ({lead:.0} LDU)")))
            }
        }
        CurveKind::Hose | CurveKind::Tube | CurveKind::Cable(_) | CurveKind::Lead(_) => Ok(Size::Handle(CUT_HANDLE)),
    }
}

/// Why a wire can't go between ends `gap` LDU apart.
fn too_far(gap: f64, what: &str) -> String {
    format!("too far apart: the plugs are {gap:.0} LDU ({:.0} cm) apart and {what} doesn't reach", gap * 0.04)
}

fn wire_noun(sys: PlugSystem) -> &'static str {
    match sys {
        PlugSystem::NineV => "9V wire",
        _ => "extension wire",
    }
}

/// A stock length in words: `8886, 500 LDU (20 cm)`.
pub(crate) fn stock_words(s: &kb_partdata::flex::Stock) -> String {
    format!("{}, {:.0} LDU ({:.0} cm)", s.name, s.length, s.length * 0.04)
}

/// Its undo label.
fn label(kind: CurveKind) -> &'static str {
    match kind {
        CurveKind::Axle => "Add flexible axle",
        CurveKind::Hose => "Add hose",
        CurveKind::Tube => "Add tube",
        CurveKind::Cable(_) | CurveKind::Lead(_) => "Add cable",
    }
}

/// The wire a cable this long (LDU) is: for PF, the extension wire it is (or is cut from), 8886
/// (20 cm) or 8871 (50 cm).
fn wire(system: PlugSystem, length: f64) -> &'static str {
    match system {
        PlugSystem::NineV => "a 9V wire",
        _ if length <= 500.0 => "an 8886 (20 cm)",
        _ => "an 8871 (50 cm)",
    }
}

/// A plug's pose (body `body`) whose wire leaves it at `at` along `axis`, its top facing `up`
/// (all in one frame).
pub(crate) fn plug_pose(body: PlugSystem, at: DVec3, axis: DVec3, up: DVec3) -> DAffine3 {
    let (exit, way) = wire_exit(body);
    // The plug's frame: its way out along `axis`, its Y as near `up` as it goes.
    let x = axis.normalize_or_zero();
    let y = up.reject_from_normalized(x).normalize_or(x.any_orthonormal_vector());
    let rot = match body {
        // The Powered Up plug's wire leaves along its −Z.
        PlugSystem::Pf2 => glam::DMat3::from_cols(-x.cross(y), y, -x),
        _ => glam::DMat3::from_cols(x, y, x.cross(y)),
    };
    debug_assert!((rot * way - x).length() < 1e-9);
    DAffine3::from_mat3_translation(rot, at - rot * exit)
}

/// The PF plug seated on a PF plug's top at `under`: of the two ways it fits, the one whose wire
/// leaves toward `toward`. Its wire's exit, way out and top.
fn stacked_on(under: DAffine3, toward: DVec3) -> (DVec3, DVec3, DVec3) {
    let seat = under * DAffine3::from_translation(DVec3::new(0.0, -16.0, 0.0));
    let turned = seat * DAffine3::from_rotation_y(std::f64::consts::PI);
    let (exit, way) = wire_exit(PlugSystem::Pf);
    let out = |p: DAffine3| (p.transform_point3(exit), (p.matrix3 * way).normalize_or_zero(), p.matrix3.y_axis.normalize_or_zero());
    let score = |p: DAffine3| (p.matrix3 * way).dot(toward - p.transform_point3(exit));
    if score(seat) >= score(turned) { out(seat) } else { out(turned) }
}

/// A device's wire end (its device's frame) to put a PF socket's (or a 9V one's) plug on.
#[derive(Debug, Clone)]
pub(crate) struct Chain {
    /// The extension wire: its 9V end first. Ends on the socket's part say `on=S`.
    pub ext: Curve,
    /// The device's wire: its device end `on=D`, its plug on the extension's end, `on=X.0`.
    pub lead: Curve,
    pub stock: kb_partdata::flex::Stock,
    /// Its 9V end is on a 9V socket.
    pub adapter: bool,
}

/// Placeholders [`Chain`]'s ends sit on.
pub(crate) const CHAIN_SOCKET: &str = "S";
pub(crate) const CHAIN_DEVICE: &str = "D";
pub(crate) const CHAIN_WIRE: &str = "X.0";

/// A PF device's own wire (end `dev` in its frame `dev_x`, `lead` LDU long) to socket `sock`
/// (model space: its point, way out and top, the socket's part pose `sock_x`, its end in that
/// frame) through an extension wire: on a 9V socket the wire's 9V end, the device's plug on its
/// PF end (an adapter); on a PF one the wire's PF end, the device's plug on its 9V end. The
/// shortest wire that reaches, the two plugs meeting where each wire's share of the gap puts
/// them. None when the longest doesn't reach.
pub(crate) fn chain(
    ext: &PathFamily,
    lead_fam: &PathFamily,
    (dev, dev_x, lead): (&CurveEnd, DAffine3, f64),
    (sock, sock_x, nine_v): (&CurveEnd, DAffine3, bool),
) -> Option<Chain> {
    let d = dev_x.transform_point3(dev.at);
    let s = sock_x.transform_point3(sock.at);
    ext.stock.iter().find_map(|st| {
        let reach = if lead > 0.0 { lead } else { st.length };
        let j = s + (d - s) * (st.length / (st.length + reach));
        // The free plug lies flat, its wire toward the socket.
        let flat = (s - j) * DVec3::new(1.0, 0.0, 1.0);
        let axis = if flat.length() > 1e-6 { flat.normalize() } else { (s - j).normalize_or(DVec3::X) };
        let free = plug_pose(PlugSystem::Pf, j, axis, DVec3::Y);
        let free_end = CurveEnd { on: None, at: j, axis, hole: Hole::Round, w: 1.0, up: Some(DVec3::Y) };
        let on_socket = CurveEnd { on: Some(CHAIN_SOCKET.into()), ..sock.clone() };
        let ends = if nine_v { [on_socket, free_end] } else { [free_end, on_socket] };
        let ext_curve = make(ext, CurveKind::Cable(PlugSystem::Pf), Size::Length(st.length), ends, "x");
        let (at, way, up) = stacked_on(free, d);
        let plug = CurveEnd { on: Some(CHAIN_WIRE.into()), at, axis: way, hole: Hole::Round, w: 1.0, up: Some(up) };
        let size = if lead > 0.0 { Size::Length(lead) } else { Size::Handle(CUT_HANDLE) };
        let lead_curve =
            make(lead_fam, CurveKind::Lead(PlugSystem::Pf), size, [CurveEnd { on: Some(CHAIN_DEVICE.into()), ..dev.clone() }, plug], "x");
        let ok = ext_curve.layout(ext, &[sock_x]).is_ok() && lead_curve.layout(lead_fam, &[dev_x, DAffine3::IDENTITY]).is_ok();
        ok.then(|| Chain { ext: ext_curve, lead: lead_curve, stock: st.clone(), adapter: nine_v })
    })
}

/// Why no chain: how far apart and how far the wires go.
pub(crate) fn chain_too_far(ext: &PathFamily, gap: f64, lead: f64) -> String {
    let longest = ext.stock.last().map_or_else(String::new, |s| format!(" with the longest extension wire ({})", stock_words(s)));
    too_far(gap, &format!("the device's own wire ({lead:.0} LDU){longest}"))
}

/// Writes `chain` into the main file with its placeholders filled: the extension (a new helper)
/// and the device's wire (`lead_id`'s block replaced, or a new helper). Returns the extension's
/// id.
pub(crate) fn write_chain(
    tx: &mut kb_editor::Tx,
    chain: &Chain,
    (ext, lead_fam): (&PathFamily, &PathFamily),
    (socket, device): (&str, &str),
    lead_id: Option<&str>,
    meshes: &Option<kb_editor::curve::PieceMeshes>,
) -> Result<String, kb_editor::EditError> {
    let fill = |c: &Curve, map: &[(&str, &str)]| {
        let mut c = c.clone();
        for e in &mut c.ends {
            if let Some(on) = &e.on
                && let Some((_, to)) = map.iter().find(|(from, _)| on == from)
            {
                e.on = Some((*to).into());
            }
        }
        c
    };
    let x = helpers::free_id(tx.doc(), 0, "c").to_string();
    let ext_curve = Curve { file: format!("kb-{x}.dat").into(), ..fill(&chain.ext, &[(CHAIN_SOCKET, socket)]) };
    let end = tx.doc().end_of(0, 0).unwrap_or(0);
    helpers::insert(tx, (0, 0), end, &x, &CurveHelper { curve: ext_curve, family: ext.clone(), meshes: meshes.clone(), kept: None })?;
    let piece = format!("{x}.0");
    let lead = fill(&chain.lead, &[(CHAIN_DEVICE, device), (CHAIN_WIRE, &piece)]);
    match lead_id.and_then(|id| helpers::find_block(tx.doc(), 0, id).map(|b| (id, b))) {
        Some((id, b)) => {
            let curve = Curve { file: format!("kb-{id}.dat").into(), colour: lead_colour(tx.doc(), &b), ..lead };
            helpers::replace(tx, &b, &CurveHelper { curve, family: lead_fam.clone(), meshes: meshes.clone(), kept: None })?;
        }
        None => {
            let y = helpers::free_id(tx.doc(), 0, "c").to_string();
            let curve = Curve { file: format!("kb-{y}.dat").into(), ..lead };
            let end = tx.doc().end_of(0, 0).unwrap_or(0);
            helpers::insert(tx, (0, 0), end, &y, &CurveHelper { curve, family: lead_fam.clone(), meshes: meshes.clone(), kept: None })?;
        }
    }
    Ok(x)
}

/// A wire's colour as its block has it.
fn lead_colour(doc: &kb_editor::EditDoc, b: &helpers::Block) -> u32 {
    Curve::parse(&b.intent(doc)).map_or(0, |c| c.colour)
}

fn next_key() -> u64 {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1 << 42);
    NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

/// Bends a flexible axle or a hose between the two selected parts and opens a session on it.
pub fn add(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    kind: CurveKind,
) -> Result<(), String> {
    let kind = resolve(m, kind);
    let fam = family(m, kind).ok_or("none in the part data")?;
    m.model.ensure_piece_meshes(lib);
    let meshes = m.model.piece_meshes.clone();
    let (mut a, mut b) = pick_holes(m, kind).ok_or("select two parts, each with a free hole")?;
    // ID lines go in from the bottom up, so the part above keeps its line.
    let swapped = a.at < b.at;
    if swapped {
        std::mem::swap(&mut a, &mut b);
    }
    // A lead starts at its device (its family has no plug there); a PF extension wire at its 9V
    // end.
    let start_sys = match fam.start_fit {
        Some(kb_partdata::flex::EndFit::Plug(s)) => Some(s),
        _ => None,
    };
    let device_last = a.fixed || (start_sys.is_some() && a.sits == start_sys && b.sits != start_sys);
    let (first, second) = if device_last { (&a, &b) } else { (&b, &a) };
    let poses = [first.xform, second.xform];
    let lead = first.lead;
    // A PF device's own wire to a 9V socket, or too short for a PF one: an extension wire goes
    // between.
    if let CurveKind::Lead(PlugSystem::Pf) = kind {
        let fits = first_size(&fam, kind, &ends(first, second, ["q", "q"]), &poses, lead).is_ok();
        if second.sits == Some(PlugSystem::NineV) || !fits {
            return add_chain(m, r, lib, cache, store, first.clone(), second.clone());
        }
    }
    let size = first_size(&fam, kind, &ends(first, second, ["q", "q"]), &poses, lead)?;
    let key = next_key();
    let name = m.model.loaded.path.file_name().map_or_else(|| "model.ldr".to_string(), |f| f.to_string_lossy().into_owned());
    let mut id = String::new();
    let label = label(kind);
    m.edit_merged(r, lib, cache, store, label, key, |tx| {
        // A tube end on a fitted cylinder's piece (made by its helper: it can't carry an id of
        // its own) sits on it as `<helper id>.<n>`, its nth generated part, so it follows it.
        // A helper with no id leaves the end free, where the nipple is; the air finds it there.
        let piece = |tx: &kb_editor::Tx, at: kb_editor::At| -> Option<Option<String>> {
            let b = helpers::block_at(tx.doc(), at)?;
            Some(b.id.as_ref().and_then(|h| b.part_lines(tx.doc()).iter().position(|&l| l == at).map(|k| format!("{h}.{k}"))))
        };
        let tube = kind == CurveKind::Tube;
        let (pa, pb) = (if tube { piece(tx, a.at) } else { None }, if tube { piece(tx, b.at) } else { None });
        let ia = match &pa {
            Some(p) => p.clone().unwrap_or_default(),
            None => helpers::ensure_id(tx, a.at)?.0.to_string(),
        };
        let ib = match &pb {
            Some(p) => p.clone().unwrap_or_default(),
            None => helpers::ensure_id(tx, b.at)?.0.to_string(),
        };
        let (fa, fb) = (ia.is_empty(), ib.is_empty());
        // The shape is an embedded member: a plain model becomes MPD content (same name).
        tx.make_mpd(0, &name)?;
        id = helpers::free_id(tx.doc(), 0, "c").to_string();
        // The upper part first, as the selection had them.
        let mut ends = ends(&b, &a, [&ib, &ia]);
        for (k, h, free) in [(0, &b, fb), (1, &a, fa)] {
            if free {
                let e = &mut ends[k];
                (e.on, e.at, e.axis) = (None, h.xform.transform_point3(h.centre), (h.xform.matrix3 * h.axis).normalize_or_zero());
                e.up = h.up.map(|u| h.xform.matrix3 * u);
            }
        }
        if device_last {
            ends.swap(0, 1);
        }
        let curve = make(&fam, kind, size, ends, &format!("kb-{id}.dat"));
        let end = tx.doc().end_of(0, 0).unwrap_or(0);
        helpers::insert(tx, (0, 0), end, &id, &CurveHelper { curve, family: fam.clone(), meshes: meshes.clone(), kept: None }).map(|_| ())
    })?;
    m.curve = Some(Session { id, key, kind, part: String::new(), length: 0.0, bow: None, problem: None, note: None });
    refresh(m);
    crate::chain_ui::outline(m, r);
    Ok(())
}

/// What an extension wire between a device's plug and a socket is called.
pub(crate) fn chain_words(c: &Chain) -> String {
    if c.adapter {
        format!("An {} goes between as an adapter: its 9V end on the 9V socket, the device's plug on its PF end", c.stock.name)
    } else {
        format!(
            "The device's wire doesn't reach: an {} extends it, its PF end on the socket, the device's plug on its 9V end",
            c.stock.name
        )
    }
}

/// The Cable action from a PF device (`dev`) to a socket it can't reach alone or whose system is
/// 9V: its own wire and an extension wire ([`chain`]), as one undo entry. The session is on the
/// extension wire (`U` / `I` change it).
fn add_chain(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    dev: FreeHole,
    sock: FreeHole,
) -> Result<(), String> {
    let ext = family(m, CurveKind::Cable(PlugSystem::Pf)).ok_or("no PF extension wire in the part data")?;
    let lead_fam = family(m, CurveKind::Lead(PlugSystem::Pf)).ok_or("no PF device wire in the part data")?;
    let end = |h: &FreeHole| CurveEnd { on: None, at: h.centre, axis: h.axis, hole: Hole::Round, w: 1.0, up: h.up };
    let nine_v = sock.sits == Some(PlugSystem::NineV);
    let found = chain(&ext, &lead_fam, (&end(&dev), dev.xform, dev.lead), (&end(&sock), sock.xform, nine_v));
    let Some(found) = found else {
        let gap = dev.xform.transform_point3(dev.centre).distance(sock.xform.transform_point3(sock.centre));
        return Err(chain_too_far(&ext, gap, dev.lead));
    };
    m.model.ensure_piece_meshes(lib);
    let meshes = m.model.piece_meshes.clone();
    let key = next_key();
    let name = m.model.loaded.path.file_name().map_or_else(|| "model.ldr".to_string(), |f| f.to_string_lossy().into_owned());
    let mut id = String::new();
    m.edit_merged(r, lib, cache, store, "Add cable", key, |tx| {
        // ID lines go in from the bottom up, so the part above keeps its line.
        let (lower, upper) = if dev.at > sock.at { (&dev, &sock) } else { (&sock, &dev) };
        let lo = helpers::ensure_id(tx, lower.at)?.0.to_string();
        let up = helpers::ensure_id(tx, upper.at)?.0.to_string();
        let (dev_id, sock_id) = if dev.at > sock.at { (lo, up) } else { (up, lo) };
        tx.make_mpd(0, &name)?;
        id = write_chain(tx, &found, (&ext, &lead_fam), (&sock_id, &dev_id), None, &meshes)?;
        Ok(())
    })?;
    m.curve = Some(Session {
        id,
        key,
        kind: CurveKind::Cable(PlugSystem::Pf),
        part: String::new(),
        length: 0.0,
        bow: None,
        problem: None,
        note: Some(chain_words(&found)),
    });
    refresh(m);
    crate::chain_ui::outline(m, r);
    Ok(())
}

/// The session's curve as it is in the file, and its block.
fn current(m: &ModelView) -> Option<(helpers::Block, Curve)> {
    let s = m.curve.as_ref()?;
    let b = helpers::find_block(m.model.editor.doc(), 0, &s.id)?;
    let curve = Curve::parse(&b.intent(m.model.editor.doc()))?;
    Some((b, curve))
}

/// The session curve's generated parts (for the outline).
pub fn part_lines(m: &ModelView) -> Vec<kb_editor::At> {
    current(m).map(|(b, _)| b.part_lines(m.model.editor.doc())).unwrap_or_default()
}

fn refresh(m: &mut ModelView) {
    let Some((b, curve)) = current(m) else { return };
    let Some(h) = m.model.flex.as_deref().and_then(|cat| CurveHelper::new(curve, cat)) else { return };
    let h = h.with_meshes(m.model.piece_meshes.clone());
    let doc = m.model.editor.doc();
    let poses = helpers::anchor_poses(doc, b.file.0, b.file.1, &h).map_err(|e| e.to_string());
    let layout = poses.as_ref().map_err(Clone::clone).and_then(|p| h.curve.layout(&h.family, p));
    // Both ends sit in parts: the straight line between their points.
    let gap = poses
        .as_ref()
        .ok()
        .filter(|p| p.len() >= 2)
        .map(|p| p[0].transform_point3(h.curve.ends[0].at).distance(p[1].transform_point3(h.curve.ends[1].at)));
    if let Some(s) = &mut m.curve {
        (s.part, s.length) = match (&layout, h.curve.size) {
            (_, Size::Length(l)) => (h.curve.part.to_string(), l),
            (Ok(path), Size::Handle(_)) => (Curve::stock(&h.family, path.length).map(|p| p.part.clone()).unwrap_or_default(), path.length),
            (Err(_), Size::Handle(_)) => (String::new(), s.length),
        };
        (s.bow, s.problem) = match layout {
            Ok(path) => (gap.map(|g| path.length - g), None),
            Err(e) => (None, Some(e)),
        };
    }
}

/// `U` / `I`: the next shorter (`-1`) or longer (`+1`) axle, or a hose bent tighter or rounder,
/// in the same undo entry.
pub fn resize(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    by: i32,
) -> Result<(), String> {
    let (Some((_, curve)), Some(s)) = (current(m), m.curve.clone()) else { return resize_selected(m, r, lib, cache, store, by) };
    let Some(fam) = family(m, s.kind) else { return Ok(()) };
    let size = match curve.size {
        Size::Length(now) => {
            let lengths: Vec<f64> = fam.parts.iter().map(|a| a.length).chain(fam.stock.iter().map(|s| s.length)).collect();
            if lengths.is_empty() {
                return Err("it is its device's own length".into());
            }
            let at = lengths.iter().position(|l| (l - now).abs() < 1e-6).unwrap_or(0) as i32;
            Size::Length(lengths[(at + by).clamp(0, lengths.len() as i32 - 1) as usize])
        }
        Size::Handle(k) => Size::Handle(k * HOSE_STEP.powi(by)),
    };
    if size == curve.size {
        return Ok(());
    }
    let next = Curve { guides: curve.guides.clone(), colour: curve.colour, ..make(&fam, s.kind, size, curve.ends.clone(), &curve.file) };
    m.model.ensure_piece_meshes(lib);
    let next = CurveHelper { curve: next, family: fam, meshes: m.model.piece_meshes.clone(), kept: None };
    m.edit_merged(r, lib, cache, store, label(s.kind), s.key, |tx| {
        let b = helpers::find_block(tx.doc(), 0, &s.id).ok_or_else(|| kb_editor::EditError::Helper("it is gone".into()))?;
        helpers::replace(tx, &b, &next).map(|_| ())
    })?;
    refresh(m);
    crate::chain_ui::outline(m, r);
    Ok(())
}

/// `U` / `I` on a selected flexible part (no session open): the next shorter or longer part that
/// reaches (a cut one: bent tighter or rounder), as its own undo entry.
fn resize_selected(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    by: i32,
) -> Result<(), String> {
    let Some((id, h)) = m.selected_curve() else { return Ok(()) };
    let poses = helpers::anchor_poses(m.model.editor.doc(), 0, 0, &h).map_err(|e| e.to_string())?;
    let fam = &h.family;
    let fits = |c: &Curve| c.layout(fam, &poses).is_ok();
    let next = match h.curve.size {
        Size::Length(now) => {
            // The next library length (or wire sold) that way that still reaches.
            let mut lengths: Vec<(f64, &str)> = fam
                .parts
                .iter()
                .map(|p| (p.length, p.part.as_str()))
                .chain(fam.stock.iter().map(|s| (s.length, s.name.as_str())))
                .collect();
            if lengths.is_empty() {
                return Err("it is its device's own length".into());
            }
            if by < 0 {
                lengths.reverse();
            }
            lengths
                .into_iter()
                .filter(|p| if by < 0 { p.0 < now - 1e-6 } else { p.0 > now + 1e-6 })
                .map(|p| Curve { size: Size::Length(p.0), part: p.1.into(), ..h.curve.clone() })
                .find(fits)
        }
        Size::Handle(k) => Some(Curve { size: Size::Handle(k * HOSE_STEP.powi(by)), ..h.curve.clone() }).filter(fits),
    };
    let Some(curve) = next else {
        return Err(if by < 0 { "no shorter one reaches".into() } else { "it is as long as it gets".into() });
    };
    let label = if fam.transmits || !fam.stock.is_empty() { "Change length" } else { "Change hose bend" };
    let next = CurveHelper { curve, family: h.family.clone(), meshes: h.meshes.clone(), kept: None };
    m.edit(r, lib, cache, store, label, |tx| {
        let b = helpers::find_block(tx.doc(), 0, &id).ok_or_else(|| kb_editor::EditError::Helper("it is gone".into()))?;
        helpers::replace(tx, &b, &next).map(|_| ())
    })?;
    // Still selected, so U / I go on working.
    m.select_curve(r, &id);
    Ok(())
}

/// Enter: it stays.
pub fn keep(m: &mut ModelView, r: &mut Renderer) {
    m.curve = None;
    m.model.editor.seal();
    crate::chain_ui::outline(m, r);
}

/// Esc: it (and what it added: ids, the MPD start) goes again.
pub fn cancel(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
) {
    m.curve = None;
    m.undo(r, lib, cache, store);
    crate::chain_ui::outline(m, r);
}

/// The banner's text.
pub fn banner(s: &Session) -> String {
    let mm = s.length * 0.4;
    let what = match (s.kind, &s.problem, s.bow) {
        (CurveKind::Axle, Some(p), _) => format!("Flexible axle {} ({:.0} LDU): {p}", s.part, s.length),
        (CurveKind::Hose, Some(p), _) => format!("Hose {:.0} LDU: {p}", s.length),
        (CurveKind::Tube, Some(p), _) => format!("Tube {:.0} LDU: {p}", s.length),
        (CurveKind::Cable(_) | CurveKind::Lead(_), Some(p), _) => format!("Cable {:.0} LDU: {p}", s.length),
        (CurveKind::Axle, None, bow) => {
            let bow = bow.map_or_else(String::new, |b| format!(", {b:.0} LDU over the straight line"));
            format!("Flexible axle {} ({:.0} LDU, {} studs){bow}", s.part, s.length, s.length / 20.0)
        }
        (CurveKind::Hose, None, _) => format!("Hose cut to {:.0} LDU ({mm:.0} mm) from {}", s.length, s.part),
        (CurveKind::Tube, None, _) => format!("Tube cut to {:.0} LDU ({mm:.0} mm) from {}", s.length, s.part),
        // A wire sold in that length (its name) or, read from an older model, cut to it.
        (CurveKind::Cable(_), None, _) if !s.part.is_empty() => format!("Cable {}: {:.0} LDU ({mm:.0} mm) of wire", s.part, s.length),
        (CurveKind::Cable(sys), None, _) => format!("Cable {:.0} LDU ({mm:.0} mm) of wire: {}", s.length, wire(sys, s.length)),
        (CurveKind::Lead(_), None, _) => format!("The device's own wire, {:.0} LDU ({mm:.0} mm) to its plug", s.length),
    };
    let what = match &s.note {
        Some(n) => format!("{n}. {what}"),
        None => what,
    };
    let keys = match s.kind {
        CurveKind::Axle => "U / I: shorter / longer axle",
        CurveKind::Cable(_) if !s.part.is_empty() => "U / I: shorter / longer wire",
        _ => "U / I: tighter / rounder bend",
    };
    format!("{what} · {keys} · Enter or click: keep · Esc: take it off")
}
