//! Why a part does what it does: the settings that apply to it and where each comes from (a part
//! line in a submodel is set for every copy of it), what drives it, what holds it and what pushes
//! it now, and what it rests on (and whether that stops it). The Selection pane's **What affects
//! this part** and **Why did it stop or fall?**, the settings overlay and the warnings before a
//! change that reaches every copy of a submodel are built on these.

use crate::conn_view::ConnView;
use crate::interference::{LowMesh, WorldInput};
use crate::loader::LoadedScene;
use glam::{DAffine3, DVec3};
use kb_connect::{ForcedJoint, JointKind, Overrides};
use kb_mech::{BodyId, IslandState, Mechanism};
use kb_mesh::Scene;

/// Where a part's settings come from: the file its line is in, and the graph parts of every copy
/// of that line (one per placement of its submodel). A setting on one copy is saved on the line,
/// so reading the model back applies it to them all.
#[derive(Debug, Clone, PartialEq)]
pub struct Reach {
    /// The file the part's line is in (`cart.ldr`; the model's own name for the main model).
    pub file: String,
    /// Whether that is the main model (one copy).
    pub main: bool,
    /// The graph parts of every copy of the line, this one among them.
    pub parts: Vec<u32>,
}

impl Reach {
    pub fn copies(&self) -> usize {
        self.parts.len().max(1)
    }

    /// "set in cart.ldr, applies to all 3 copies" (or "set in the model" for one copy).
    pub fn phrase(&self) -> String {
        match self.copies() {
            1 if self.main => "set in the model".to_string(),
            1 => format!("set in {}", self.file),
            2 => format!("set in {}, applies to both copies", self.file),
            n => format!("set in {}, applies to all {n} copies", self.file),
        }
    }
}

/// The file the line of graph part `p` is in, and the graph parts of every copy of that line.
pub fn reach(scene: &Scene, conn: &ConnView, p: u32) -> Reach {
    let Some(&inst) = conn.inst_of.get(p as usize) else {
        return Reach { file: String::new(), main: true, parts: vec![p] };
    };
    let me = &scene.instances[inst as usize];
    let origin = me.origin;
    let main = me.parent.is_none();
    let file = scene
        .doc_file(origin.0, origin.1)
        .and_then(|(_, f)| f.name.as_ref().map(|n| n.to_string()))
        .unwrap_or_else(|| "the model".to_string());
    // One graph part per placement (the pieces of a split assembly share theirs).
    let mut seen = Vec::new();
    let mut parts = Vec::new();
    for (i, inst) in scene.instances.iter().enumerate().filter(|(_, x)| x.origin == origin) {
        if seen.contains(&inst.parent) {
            continue;
        }
        if let Some(q) = conn.part_of.get(i).copied().flatten() {
            seen.push(inst.parent);
            parts.push(q);
        }
    }
    if !parts.contains(&p) {
        parts.push(p);
    }
    parts.sort_unstable();
    Reach { file, main, parts }
}

/// What a change to `parts` reaches: those parts and every copy of each, the files their lines are
/// in, and the most copies any of them has.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Spread {
    pub parts: Vec<u32>,
    pub files: Vec<String>,
    pub copies: usize,
}

impl Spread {
    /// " (all 3 copies of cart.ldr)" when the change reaches more than the parts asked for, else "".
    pub fn suffix(&self) -> String {
        match self.copies {
            0 | 1 => String::new(),
            2 => format!(" (both copies of {})", self.files.join(", ")),
            n => format!(" (all {n} copies of {})", self.files.join(", ")),
        }
    }

    /// A sentence for a note or a tooltip, or `None` when the change stays with the parts asked for.
    pub fn warning(&self, asked: usize) -> Option<String> {
        if self.copies <= 1 {
            return None;
        }
        let files = self.files.join(", ");
        Some(format!(
            "These parts are in {files}, which the model places {} times: a setting is saved on the part's line, so it applies to every copy ({} parts in all, not {asked}).",
            self.copies,
            self.parts.len()
        ))
    }
}

pub fn spread(scene: &Scene, conn: &ConnView, parts: &[u32]) -> Spread {
    let mut out = Spread::default();
    for &p in parts {
        let r = reach(scene, conn, p);
        out.copies = out.copies.max(r.copies());
        if r.copies() > 1 && !out.files.contains(&r.file) {
            out.files.push(r.file.clone());
        }
        out.parts.extend(r.parts);
    }
    out.parts.sort_unstable();
    out.parts.dedup();
    out
}

/// What kind of setting.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// Left out of the live contacts (`NOCONTACTS`).
    ContactsOff,
    /// A pair that passes through each other (`CONTACT … off`).
    PassesThrough,
    /// A pair named as stopping each other (`CONTACT`).
    Stop,
    /// Its body is the frame (`GROUND`).
    Grounded,
    /// It stops against everything it would pass into (`COLLIDE`).
    Collide,
    /// Its weight set (`WEIGHT always|never`).
    Weight,
    /// A joint limit (`LIMIT`).
    Limit,
    /// A cam or a track cam (`CAM`).
    Cam,
    /// A cam switched off (`CAM … off`).
    CamOff,
    /// A joint set by hand (`JOINT`).
    Joint,
    /// A gear mesh set by hand (`MESH`).
    Mesh,
    /// Turns together with another part (`RATIO`).
    Ratio,
    /// A slip clutch locked (`CLUTCH`).
    Clutch,
    /// Play set for a loop joint (`PLAY`).
    Play,
    /// Rests on what is under it (`REST`).
    Rest,
    /// On a hub's port (`PROGRAM`).
    HubPort,
}

impl Kind {
    /// The word on the model's line.
    pub fn word(self) -> &'static str {
        match self {
            Kind::ContactsOff => "NOCONTACTS",
            Kind::PassesThrough | Kind::Stop => "CONTACT",
            Kind::Grounded => "GROUND",
            Kind::Collide => "COLLIDE",
            Kind::Weight => "WEIGHT",
            Kind::Limit => "LIMIT",
            Kind::Cam | Kind::CamOff => "CAM",
            Kind::Joint => "JOINT",
            Kind::Mesh => "MESH",
            Kind::Ratio => "RATIO",
            Kind::Clutch => "CLUTCH",
            Kind::Play => "PLAY",
            Kind::Rest => "REST",
            Kind::HubPort => "PROGRAM",
        }
    }
}

/// One setting that applies to a part.
#[derive(Debug, Clone)]
pub struct Setting {
    pub kind: Kind,
    /// What it does, in a few words ("Contacts off for 4 of its 5 parts").
    pub text: String,
    /// The part of the body it names (the first, when several).
    pub part: u32,
    /// The other part it names, if it names a pair.
    pub other: Option<u32>,
    /// Where it comes from.
    pub reach: Reach,
    /// The overrides without it (on every copy), or `None` when it isn't undone here (a hub's
    /// port is set in its `PROGRAM` line).
    pub undo: Option<Overrides>,
    /// Every part it is set on, in every copy.
    pub select: Vec<u32>,
}

/// Takes a pair setting out of the overrides, given every copy of each side.
type DropPair<'a> = dyn Fn(&mut Overrides, &[u32], &[u32]) + 'a;
/// Every copy of each side of a pair.
type CopyPair = (Vec<u32>, Vec<u32>);

/// The settings that apply to body `b` (its parts' and the pairs they are in).
pub fn settings(scene: &Scene, conn: &ConnView, mech: &Mechanism, b: BodyId, name: &dyn Fn(u32) -> String) -> Vec<Setting> {
    let ov = &conn.overrides;
    let Some(body) = mech.bodies.get(b as usize) else { return Vec::new() };
    let parts = &body.parts;
    let mine = |p: u32| parts.contains(&p);
    let every = |ps: &[u32]| spread(scene, conn, ps).parts;
    let mut out = Vec::new();
    // One row per setting: the same setting on two parts of the body (two axles passing through
    // the same named part) is one row, undone together.
    let mut push = |kind, text: String, part: u32, other: Option<u32>, undo: Option<Overrides>, names: &[u32]| {
        let sp = spread(scene, conn, names);
        let mut r = reach(scene, conn, part);
        if sp.files.len() > 1 {
            r.file = sp.files.join(", ");
        }
        out.push(Setting { kind, text, part, other, reach: r, undo, select: sp.parts });
    };
    // A list of parts: one setting for the body, undone on every copy.
    let list = |l: &[u32]| -> Vec<u32> { parts.iter().copied().filter(|p| l.contains(p)).collect() };
    let off = list(&ov.no_contacts);
    if let Some(&first) = off.first() {
        let all = every(&off);
        let mut undo = ov.clone();
        undo.no_contacts.retain(|q| !all.contains(q));
        let text = if off.len() == parts.len() {
            if ov.contacts_live {
                "Contacts off: it passes through everything but the stops named for it".to_string()
            } else {
                "Contacts off (the model's live contacts are off, so it does nothing now)".to_string()
            }
        } else {
            format!("Contacts off for {} of its {} parts", off.len(), parts.len())
        };
        push(Kind::ContactsOff, text, first, None, Some(undo), &off);
    }
    let ground = list(&ov.ground);
    if let Some(&first) = ground.first() {
        let all = every(&ground);
        let mut undo = ov.clone();
        undo.ground.retain(|q| !all.contains(q));
        push(Kind::Grounded, "Fixed to the frame".into(), first, None, Some(undo), &ground);
    }
    let collide = list(&ov.collide);
    if let Some(&first) = collide.first() {
        let all = every(&collide);
        let mut undo = ov.clone();
        undo.collide.retain(|q| !all.contains(q));
        push(Kind::Collide, "Stops against every part it would pass into".into(), first, None, Some(undo), &collide);
    }
    let rest = list(&ov.rest);
    if let Some(&first) = rest.first() {
        let all = every(&rest);
        let mut undo = ov.clone();
        undo.rest.retain(|q| !all.contains(q));
        push(Kind::Rest, "Rests on what is under it".into(), first, None, Some(undo), &rest);
    }
    if let Some(&(p, on)) = ov.weights.iter().rev().find(|(q, _)| mine(*q)) {
        let all = every(&list(&ov.weights.iter().map(|w| w.0).collect::<Vec<_>>()));
        let mut undo = ov.clone();
        undo.weights.retain(|(q, _)| !all.contains(q));
        let text = if on { "Weight: always (it falls as soon as the model plays)" } else { "Weight: never (it stays where it is put)" };
        push(Kind::Weight, text.into(), p, None, Some(undo), &[p]);
    }
    let clutch = list(&ov.clutches_locked);
    if let Some(&first) = clutch.first() {
        let all = every(&clutch);
        let mut undo = ov.clone();
        undo.clutches_locked.retain(|q| !all.contains(q));
        push(Kind::Clutch, "Slip clutch locked: it never slips".into(), first, None, Some(undo), &clutch);
    }
    // Pairs: the side on this body first. Undone on every copy of the pair.
    let pair_of = |a: u32, b: u32| {
        if mine(a) {
            Some((a, b))
        } else if mine(b) {
            Some((b, a))
        } else {
            None
        }
    };
    let same = |x: (u32, u32), all_a: &[u32], all_b: &[u32]| {
        (all_a.contains(&x.0) && all_b.contains(&x.1)) || (all_a.contains(&x.1) && all_b.contains(&x.0))
    };
    let mut pairs = |kind: Kind, l: &[(u32, u32)], text: &dyn Fn(u32) -> String, drop: &DropPair<'_>| {
        let mut done: Vec<(u32, u32)> = Vec::new();
        let mut rows: Vec<(Kind, String, Vec<u32>)> = Vec::new();
        // Per row: the other part, and each pair's copies (this side, the other) to drop.
        let mut pending: Vec<(u32, Vec<CopyPair>)> = Vec::new();
        for &(a, b) in l {
            let Some((me, other)) = pair_of(a, b) else { continue };
            if done.contains(&(me, other)) {
                continue;
            }
            done.push((me, other));
            let (all_a, all_b) = (every(&[me]), every(&[other]));
            let t = text(other);
            if let Some(i) = rows.iter().position(|(k, x, _)| *k == kind && *x == t) {
                // The same again on another part: one row, undone together.
                let (_, _, names) = &mut rows[i];
                names.push(me);
                pending[i].1.push((all_a, all_b));
                continue;
            }
            rows.push((kind, t, vec![me]));
            pending.push((other, vec![(all_a, all_b)]));
        }
        for ((kind, t, names), (other, drops)) in rows.drain(..).zip(pending.drain(..)) {
            let mut undo = ov.clone();
            for (a, b) in &drops {
                drop(&mut undo, a, b);
            }
            push(kind, t, names[0], Some(other), Some(undo), &names);
        }
    };
    pairs(Kind::PassesThrough, &ov.contacts_off, &|o| format!("Passes through {}", name(o)), &|u, a, b| {
        u.contacts_off.retain(|&x| !same(x, a, b))
    });
    pairs(Kind::Stop, &ov.contacts, &|o| format!("Stops against {}", name(o)), &|u, a, b| u.contacts.retain(|&x| !same(x, a, b)));
    let track: Vec<(u32, u32)> = ov.track_cams.clone();
    let chain: Vec<(u32, u32)> = ov.chain_cams.clone();
    pairs(
        Kind::Cam,
        &ov.cams,
        &|o| {
            if track.iter().any(|&(x, y)| x == o || y == o) {
                format!("Track cam with {}", name(o))
            } else if chain.iter().any(|&(x, y)| x == o || y == o) {
                format!("Chain cam with {}", name(o))
            } else {
                format!("Cam with {}", name(o))
            }
        },
        &|u, a, b| {
            u.cams.retain(|&x| !same(x, a, b));
            u.track_cams.retain(|&x| !same(x, a, b));
            u.chain_cams.retain(|&x| !same(x, a, b));
        },
    );
    pairs(Kind::CamOff, &ov.cams_off, &|o| format!("Cam with {} switched off", name(o)), &|u, a, b| u.cams_off.retain(|&x| !same(x, a, b)));
    let limits: Vec<(u32, u32)> = ov.limits.iter().map(|l| (l.a, l.b)).collect();
    let limit_text = |o: u32| {
        let l = ov.limits.iter().find(|l| (mine(l.a) && l.b == o) || (mine(l.b) && l.a == o));
        match l {
            Some(l) if l.slide == Some(true) => format!("Limit {:+.0} to {:+.0} LDU against {}", l.min, l.max, name(o)),
            Some(l) => format!("Limit {:+.0}° to {:+.0}° against {}", l.min, l.max, name(o)),
            None => format!("Limit against {}", name(o)),
        }
    };
    pairs(Kind::Limit, &limits, &limit_text, &|u, a, b| u.limits.retain(|l| !same((l.a, l.b), a, b)));
    let joints: Vec<(u32, u32)> = ov.joints.iter().map(|j| (j.a, j.b)).collect();
    let joint_text = |o: u32| {
        let k = ov.joints.iter().find(|j| (mine(j.a) && j.b == o) || (mine(j.b) && j.a == o)).map(|j| j.kind);
        let kind = match k {
            Some(ForcedJoint::Rigid) => "rigid",
            Some(ForcedJoint::Turn(_)) => "turns",
            Some(ForcedJoint::Slide(_)) => "slides",
            Some(ForcedJoint::TurnSlide(_)) => "turns and slides",
            Some(ForcedJoint::Slot(_)) => "a pin in a slot",
            Some(ForcedJoint::None) => "not connected",
            None => "set",
        };
        format!("Joint to {} set by hand: {kind}", name(o))
    };
    pairs(Kind::Joint, &joints, &joint_text, &|u, a, b| u.joints.retain(|j| !same((j.a, j.b), a, b)));
    let meshes: Vec<(u32, u32)> = ov.meshes.iter().map(|m| (m.a.0, m.b.0)).collect();
    pairs(
        Kind::Mesh,
        &meshes,
        &|o| {
            let on = ov.meshes.iter().find(|m| m.a.0 == o || m.b.0 == o).is_none_or(|m| m.on);
            format!("Gear mesh with {} set {}", name(o), if on { "on" } else { "off" })
        },
        &|u, a, b| u.meshes.retain(|m| !same((m.a.0, m.b.0), a, b)),
    );
    let ratios: Vec<(u32, u32)> = ov.ratios.iter().map(|r| (r.a, r.b)).collect();
    pairs(Kind::Ratio, &ratios, &|o| format!("Turns with {} at a set ratio", name(o)), &|u, a, b| {
        u.ratios.retain(|r| !same((r.a, r.b), a, b))
    });
    let plays: Vec<(u32, u32)> = ov.plays.iter().map(|p| (p.0, p.1)).collect();
    pairs(Kind::Play, &plays, &|o| format!("Play set for its loop joint with {}", name(o)), &|u, a, b| {
        u.plays.retain(|p| !same((p.0, p.1), a, b))
    });
    // Hub ports: a motor on a port drives its output; the hub reads a sensor on one.
    for (hub, letter, part, file) in hub_ports(scene, conn) {
        let output = mech.motors.iter().find(|m| m.part == part).map(|m| m.output);
        if mine(part) || output == Some(b) {
            let what = if mine(part) { name(part) } else { format!("its motor {}", name(part)) };
            out.push(Setting {
                kind: Kind::HubPort,
                text: format!("On hub {hub}'s port {letter} ({what}), run by {file}"),
                part,
                other: None,
                reach: reach(scene, conn, part),
                undo: None,
                select: vec![part],
            });
        }
    }
    out
}

/// Every hub port in use: (hub id, port letter, graph part on it (each copy), program file).
pub fn hub_ports(scene: &Scene, conn: &ConnView) -> Vec<(String, char, u32, String)> {
    let lines = crate::hubs::lines(scene);
    if lines.is_empty() {
        return Vec::new();
    }
    let ids = crate::overrides::ids(scene);
    let refs = crate::overrides::PartRefs { scene, part_of: &conn.part_of, parts: &conn.parts };
    let mut out = Vec::new();
    for l in &lines {
        for (i, id) in l.ports.iter().enumerate() {
            let Some(id) = id else { continue };
            for p in refs.copies(&ids, id).unwrap_or_default() {
                out.push((l.hub.clone(), (b'A' + i as u8) as char, p, l.file.clone()));
            }
        }
    }
    out
}

/// The bodies the hubs' motors move: each motor's output and what its gears and links turn.
pub fn hub_bodies(scene: &Scene, conn: &ConnView, mech: &Mechanism) -> Vec<bool> {
    let mut out = vec![false; mech.bodies.len()];
    let ports = hub_ports(scene, conn);
    for m in mech.motors.iter().filter(|m| ports.iter().any(|p| p.2 == m.part)) {
        let Some(k) = mech.bodies.get(m.output as usize).and_then(|b| b.coord) else { continue };
        let isl = mech.island_of[k];
        for (b, body) in mech.bodies.iter().enumerate() {
            if body.coord.is_some_and(|c| mech.island_of[c] == isl) || b as u32 == m.output {
                out[b] = true;
            }
        }
        // A motor driving a vehicle's wheels moves the vehicle (its frame and what it carries).
        if mech.vehicle_frame(m.housing) {
            for b in 0..mech.bodies.len() as BodyId {
                if under(mech, b, m.housing) {
                    out[b as usize] = true;
                }
            }
        }
    }
    out
}

/// Whether body `x` hangs (at any depth) from `top`, or is it.
fn under(mech: &Mechanism, mut x: BodyId, top: BodyId) -> bool {
    loop {
        if x == top {
            return true;
        }
        match mech.bodies[x as usize].parent {
            Some(p) => x = p,
            None => return false,
        }
    }
}

/// How body `b` is joined: to what (graph part) and how.
pub fn joints(conn: &ConnView, mech: &Mechanism, b: BodyId, name: &dyn Fn(u32) -> String) -> Vec<String> {
    let mine = |p: u32| conn.graph.cluster_of.get(p as usize) == Some(&b);
    let mut out = Vec::new();
    for j in &conn.graph.joints {
        let (me, other) = if mine(j.a) && !mine(j.b) {
            (j.a, j.b)
        } else if mine(j.b) && !mine(j.a) {
            (j.b, j.a)
        } else {
            continue;
        };
        let kind = match j.kind {
            JointKind::Rigid => "fixed to",
            JointKind::Revolute { slides: true, .. } => "turns and slides on",
            JointKind::Revolute { friction: true, .. } => "turns stiffly (friction) on",
            JointKind::Revolute { .. } => "turns on",
            JointKind::Prismatic { .. } => "slides on",
        };
        let forced = if matches!(j.source, kb_connect::JointSource::Forced { .. }) { " (set by hand)" } else { "" };
        let line = format!("{} {kind} {}{forced}", name(me), name(other));
        if !out.contains(&line) {
            out.push(line);
        }
    }
    if out.is_empty() && b == mech.ground {
        out.push("Part of the frame".into());
    }
    out
}

/// What makes body `b` move, in a few words each.
#[derive(Debug, Clone, PartialEq)]
pub enum Drive {
    /// A motor turns it (graph part of the motor), on a hub's port (hub, port, program file).
    Motor { motor: u32, hub: Option<(String, char, String)> },
    /// Its track on the Timeline.
    Timeline { on: bool },
    /// Driven at a speed (the Drive mode, a script).
    Speed(f64),
    /// Through gears or links from a driven part (graph part of the driven body); `via`, for
    /// links: the next part on the way (graph part), a rod moving a rocker.
    Chain { from: u32, gears: bool, via: Option<u32> },
    /// It rides on a moving part (graph part of what carries it).
    Carried { by: u32 },
    /// A cam turns it (graph part of the cam).
    Cam { cam: u32 },
    /// A spring or band pulls it.
    Spring,
    /// Its weight.
    Gravity,
    /// A vehicle on the floor: it rolls where its wheels take it.
    Vehicle,
}

pub fn drives(scene: &Scene, conn: &ConnView, mech: &Mechanism, timeline: &crate::timeline::Timeline, b: BodyId) -> Vec<Drive> {
    let mut out = Vec::new();
    let Some(body) = mech.bodies.get(b as usize) else { return out };
    let first = |x: BodyId| mech.bodies.get(x as usize).and_then(|y| y.parts.first().copied());
    let ports = hub_ports(scene, conn);
    let motor_of = |x: BodyId| mech.motors.iter().find(|m| m.output == x);
    let own = |x: BodyId, out: &mut Vec<Drive>| {
        if let Some(m) = motor_of(x) {
            let hub = ports.iter().find(|p| p.2 == m.part).map(|p| (p.0.clone(), p.1, p.3.clone()));
            out.push(Drive::Motor { motor: m.part, hub });
            return true;
        }
        if let Some(t) = timeline.track_of(mech, x) {
            out.push(Drive::Timeline { on: timeline.tracks[t].on });
            return true;
        }
        if let Some(d) = mech.drivers.iter().find(|d| d.body == x) {
            out.push(Drive::Speed(d.speed));
            return true;
        }
        false
    };
    if b == mech.ground {
        if mech.floor.is_some() {
            out.push(Drive::Vehicle);
        }
        return out;
    }
    if !own(b, &mut out)
        && let Some(k) = body.coord
    {
        let isl = &mech.islands[mech.island_of[k]];
        if isl.driven {
            // The driven body in its island.
            let from = (0..mech.bodies.len() as BodyId).find(|&x| {
                x != b
                    && mech.bodies[x as usize].coord.is_some_and(|c| mech.island_of[c] == mech.island_of[k])
                    && (motor_of(x).is_some() || mech.drivers.iter().any(|d| d.body == x) || timeline.track_of(mech, x).is_some())
            });
            if let Some(p) = from.and_then(first) {
                // Gears when it is one of the train; else the links round it, the next one named.
                let geared = mech.couplings.iter().any(|c| c.a == b || c.b == b);
                let via = if geared {
                    None
                } else {
                    let near = neighbours(mech, b);
                    let pick = near.iter().copied().find(|&x| Some(x) == from).or_else(|| near.first().copied());
                    pick.filter(|&x| Some(x) != from).and_then(first)
                };
                out.push(Drive::Chain { from: p, gears: geared, via });
            }
        }
    }
    if let Some(c) = mech.cams.iter().find(|c| under(mech, b, c.follower)) {
        out.push(Drive::Cam { cam: c.parts.0 });
    }
    if mech.springs.iter().any(|s| s.a == b || s.b == b) {
        out.push(Drive::Spring);
    }
    // What it rides on, when that moves. A part on a loop that turns on the frame itself is
    // joined to its tree parent the other way round the loop: that does not carry it.
    let on_frame = body.parent != Some(mech.ground) && frame_line(mech, b).is_some();
    if let Some(p) = body.parent.filter(|&p| (p != mech.ground || mech.floor.is_some()) && !on_frame) {
        let moves = p != mech.ground || mech.floor.is_some();
        if moves && let Some(q) = first(p) {
            out.push(Drive::Carried { by: q });
        }
    }
    if mech.spring_physics.as_ref().is_some_and(|s| s.gravity != DVec3::ZERO) && mech.weighs(b) {
        out.push(Drive::Gravity);
    }
    out
}

impl Drive {
    pub fn text(&self, name: &dyn Fn(u32) -> String) -> String {
        match self {
            Drive::Motor { motor, hub: Some((h, port, file)) } => format!("Motor {} on hub {h}'s port {port}, run by {file}", name(*motor)),
            Drive::Motor { motor, hub: None } => format!("Motor {}", name(*motor)),
            Drive::Timeline { on: true } => "Its track on the Timeline".into(),
            Drive::Timeline { on: false } => "Its track on the Timeline (off)".into(),
            Drive::Speed(v) => format!("Driven at {:+.1} rpm", v * 60.0 / std::f64::consts::TAU),
            Drive::Chain { from, gears: true, .. } => format!("A gear chain from {}", name(*from)),
            Drive::Chain { from, gears: false, via: Some(v) } => {
                format!("Moved through {} from {}, which is driven", name(*v), name(*from))
            }
            Drive::Chain { from, gears: false, via: None } => format!("Linked to {}, which is driven", name(*from)),
            Drive::Carried { by } => format!("Carried by {}", name(*by)),
            Drive::Cam { cam } => format!("The cam {}", name(*cam)),
            Drive::Spring => "A spring or band".into(),
            Drive::Gravity => "Gravity (its weight)".into(),
            Drive::Vehicle => "Rolls on the floor on its wheels".into(),
        }
    }
}

/// The line body `b` turns about on the frame: its own joint when the frame is its tree parent,
/// else a loop joint to the frame (a crank on a linkage loop, whose tree parent is the rod).
pub fn frame_line(mech: &Mechanism, b: BodyId) -> Option<kb_connect::Line3> {
    let body = mech.bodies.get(b as usize)?;
    if b == mech.ground {
        return None;
    }
    if body.parent == Some(mech.ground) && body.coord.is_some() {
        return body.axis;
    }
    mech.closures
        .iter()
        .find(|c| {
            ((c.a == b && c.b == mech.ground) || (c.b == b && c.a == mech.ground))
                && matches!(c.kind, kb_mech::ClosureKind::Revolute | kb_mech::ClosureKind::Cylindrical)
        })
        .map(|c| c.line)
}

/// The moving bodies joined to `b` (its tree parent and children, and loop joints), not the
/// frame.
fn neighbours(mech: &Mechanism, b: BodyId) -> Vec<BodyId> {
    let mut out = Vec::new();
    let mut add = |x: BodyId| {
        if x != b && x != mech.ground && !out.contains(&x) {
            out.push(x);
        }
    };
    if let Some(p) = mech.bodies[b as usize].parent {
        add(p);
    }
    for (x, body) in mech.bodies.iter().enumerate() {
        if body.parent == Some(b) {
            add(x as BodyId);
        }
    }
    for c in &mech.closures {
        if c.a == b {
            add(c.b);
        } else if c.b == b {
            add(c.a);
        }
    }
    out
}

/// What Auto decides for body `b`'s weight now, with gravity on and no `WEIGHT` line for it: the
/// verdict in a few words, and the reason as a sentence ([`Mechanism::weighs`]).
pub fn auto_weight(mech: &Mechanism, b: BodyId) -> (&'static str, String) {
    // What it hangs from, set to Always: it is taken along (a Never on the way stops that).
    let mut up = mech.bodies.get(b as usize).and_then(|x| x.parent);
    while let Some(p) = up {
        match mech.weight.get(p as usize).copied().flatten() {
            Some(true) => {
                return (
                    "Auto: has weight",
                    format!("It hangs from body #{p}, which is set to Always, so it is pulled down from the start."),
                );
            }
            Some(false) => break,
            None => up = mech.bodies[p as usize].parent,
        }
    }
    if mech.weighs(b) && !mech.weighted_body(b) {
        return (
            "Auto: carried by its drive",
            "What drives it (a motor, a track on the timeline, a gear train or a screw) sets where it is, so its weight does not move it."
                .into(),
        );
    }
    if mech.on_cam(b) {
        return ("Auto: rests on its cam", "A cam under it holds it up, so it is pulled down onto the cam from the start.".into());
    }
    if mech.weighs(b) {
        return ("Auto: has weight now", "Something has moved it since the model started, so it is pulled down.".into());
    }
    if !mech.weighted_body(b) {
        return (
            "Auto: held by its drive",
            "What drives it (a motor, a track on the timeline, a gear train or a screw) sets where it is. Its weight would not move it."
                .into(),
        );
    }
    (
        "Auto: no weight yet",
        "Nothing has moved it yet, so it stays where it is built. It is pulled down once something moves it: a motor, air, your drag, or what it hangs from."
            .into(),
    )
}

/// Something holding body `b` now.
#[derive(Debug, Clone, PartialEq)]
pub struct Hold {
    pub text: String,
    /// The parts that touch (of `b`, of the other), for a contact.
    pub parts: Option<(u32, u32)>,
    /// Where, and the direction it pushes `b` (model space), for an arrow.
    pub at: Option<(DVec3, DVec3)>,
}

/// Something pushing body `b` now: where (model space), which way and what.
#[derive(Debug, Clone, PartialEq)]
pub struct Push {
    pub text: String,
    pub at: DVec3,
    pub dir: DVec3,
    /// A motor, gravity, a spring, a contact (colour in the view).
    pub kind: PushKind,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PushKind {
    Motor,
    Gravity,
    Spring,
    Contact,
}

/// What holds body `b` and what pushes it at the mechanism's pose now, with what moves with it
/// (`b` and what hangs from it).
pub fn why(mech: &Mechanism, b: BodyId, name: &dyn Fn(u32) -> String) -> (Vec<Hold>, Vec<Push>) {
    let mut holds = Vec::new();
    let mut pushes = Vec::new();
    if b as usize >= mech.bodies.len() {
        return (holds, pushes);
    }
    let centre = |x: BodyId| -> DVec3 {
        let com = mech.spring_physics.as_ref().and_then(|p| p.masses.get(x as usize)).filter(|m| m.mass_kg > 0.0).map(|m| m.com);
        mech.poses[x as usize].transform_point3(com.unwrap_or(mech.bodies[x as usize].center))
    };
    let mut seen: Vec<(u32, u32)> = Vec::new();
    for si in 0..mech.stops.len() {
        let s = mech.stops[si];
        let (mine, other, sign) = if s.a == b {
            (s.parts.0, s.parts.1, -1.0)
        } else if s.b == b {
            (s.parts.1, s.parts.0, 1.0)
        } else {
            continue;
        };
        if seen.contains(&(mine, other)) {
            continue;
        }
        seen.push((mine, other));
        let (point, normal) = mech.stop_frame(si);
        // The stop keeps `a` from moving along `normal` into `b`: it pushes `a` back along −normal.
        let dir = normal * sign;
        let named = !mech.live_stop(si);
        holds.push(Hold {
            text: format!("{} touches {}{}", name(mine), name(other), if named { " (a named stop)" } else { " (contact)" }),
            parts: Some((mine, other)),
            at: Some((point, dir)),
        });
        pushes.push(Push { text: format!("Contact with {}", name(other)), at: point, dir, kind: PushKind::Contact });
    }
    // Limits reached on its own joints.
    let mut coords = Vec::new();
    let mut x = Some(b);
    while let Some(y) = x {
        if let Some(k) = mech.bodies[y as usize].coord {
            coords.push(k);
        }
        x = mech.bodies[y as usize].parent;
        if coords.len() > 1 {
            break;
        }
    }
    for l in &mech.limits {
        let kb_mech::LimitOn::Coord(k) = l.on else { continue };
        if !coords.contains(&k) || l.is_play() {
            continue;
        }
        let q = mech.q[k];
        let tol = if mech.bodies[mech.coord_body[k] as usize].axis.is_some() { 0.5_f64.to_radians() } else { 0.25 };
        let at = if q <= l.lo + tol {
            "its low end"
        } else if q >= l.hi - tol {
            "its high end"
        } else {
            continue;
        };
        let what = match l.source.0 {
            kb_mech::LimitSource::Override => "the limit set in the model".to_string(),
            kb_mech::LimitSource::Data => "the part's own stroke".to_string(),
            kb_mech::LimitSource::Engagement => "the axle's end in its hole".to_string(),
            kb_mech::LimitSource::Blocked => "the next part on its axle".to_string(),
            kb_mech::LimitSource::Collision(Some(p)) => format!("{} in its way", name(p)),
            kb_mech::LimitSource::Collision(None) => "a part in its way".to_string(),
            kb_mech::LimitSource::Teeth(p) => format!("the teeth of {}", name(p)),
            _ => "a stop".to_string(),
        };
        holds.push(Hold { text: format!("At {at} of its range: {what}"), parts: None, at: None });
    }
    for c in mech.cams.iter().filter(|c| under(mech, b, c.follower)) {
        holds.push(Hold { text: format!("Rides on the cam {}'s surface", name(c.parts.0)), parts: Some((c.parts.1, c.parts.0)), at: None });
    }
    if let Some(k) = mech.bodies[b as usize].coord {
        let state = mech.islands[mech.island_of[k]].state;
        let text = match state {
            IslandState::Jammed => Some("Jammed: what drives it can't move it"),
            IslandState::Locked => Some("Locked: its linkage can't move"),
            IslandState::Bound => Some("Bound: its loop doesn't close as it moves"),
            IslandState::AtLimit if holds.is_empty() => Some("At a limit"),
            _ => None,
        };
        if let Some(t) = text {
            holds.push(Hold { text: t.into(), parts: None, at: None });
        }
    }
    // Pushes: its motor, its weight, its springs.
    let at = centre(b);
    if let Some(m) = mech.motors.iter().find(|m| m.output == b)
        && mech.drivers.iter().any(|d| d.body == b && d.speed.abs() > 1e-9)
    {
        let axis = (mech.poses[b as usize].matrix3 * m.axis).normalize_or_zero();
        pushes.push(Push { text: format!("Motor {}", name(m.part)), at, dir: axis, kind: PushKind::Motor });
    } else if let Some(d) = mech.drivers.iter().find(|d| d.body == b && d.speed.abs() > 1e-9) {
        let axis = mech.bodies[b as usize].axis.map_or(DVec3::ZERO, |a| (mech.poses[b as usize].matrix3 * a.dir).normalize_or_zero());
        pushes.push(Push { text: "Driven".into(), at, dir: axis * d.speed.signum(), kind: PushKind::Motor });
    }
    // Its weight, where it moves it: a part its drive holds is set where it is by that drive.
    if let Some(p) = &mech.spring_physics
        && p.gravity != DVec3::ZERO
        && mech.weighs(b)
        && mech.weighted_body(b)
    {
        pushes.push(Push { text: "Weight".into(), at, dir: p.gravity.normalize_or_zero(), kind: PushKind::Gravity });
    }
    for s in mech.springs.iter().filter(|s| s.a == b || s.b == b) {
        let pa = mech.poses[s.a as usize].transform_point3(s.pa);
        let pb = mech.poses[s.b as usize].transform_point3(s.pb);
        let (from, to) = if s.a == b { (pa, pb) } else { (pb, pa) };
        let len = from.distance(to);
        if len > s.rest + 0.5 {
            pushes.push(Push { text: "Spring pulls".into(), at: from, dir: (to - from).normalize_or_zero(), kind: PushKind::Spring });
        } else if len < s.rest - 0.5 {
            pushes.push(Push { text: "Spring pushes".into(), at: from, dir: (from - to).normalize_or_zero(), kind: PushKind::Spring });
        }
    }
    (holds, pushes)
}

/// A part body `b` touches from above where it is built (it rests on it), and whether they stop
/// each other.
#[derive(Debug, Clone, PartialEq)]
pub struct Support {
    /// Of `b`.
    pub part: u32,
    /// What it rests on.
    pub on: u32,
    /// Why they don't stop each other (`None`: they do).
    pub off: Option<Off>,
}

/// Why two parts that touch don't stop each other.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Off {
    /// The model has no live contacts.
    NoContacts,
    /// This part (graph part) is left out of the contacts (`NOCONTACTS`).
    PartOff(u32),
    /// The pair is set to pass through each other.
    Pair,
}

impl Off {
    pub fn text(&self, name: &dyn Fn(u32) -> String) -> String {
        match self {
            Off::NoContacts => "the model's live contacts are off".into(),
            Off::PartOff(p) => format!("contacts are off for {}", name(*p)),
            Off::Pair => "the pair is set to pass through each other".into(),
        }
    }
}

/// Whether parts `a` and `b` stop each other with the model's contact settings.
pub fn contact_off(ov: &Overrides, a: u32, b: u32) -> Option<Off> {
    let same = |&(x, y): &(u32, u32)| (x, y) == (a, b) || (y, x) == (a, b);
    if ov.contacts.iter().any(same) {
        return None;
    }
    if !ov.contacts_live {
        return Some(Off::NoContacts);
    }
    if ov.contacts_off.iter().any(same) {
        return Some(Off::Pair);
    }
    for p in [a, b] {
        if ov.no_contacts.contains(&p) {
            return Some(Off::PartOff(p));
        }
    }
    None
}

/// How close (LDU) two parts count as touching.
const TOUCHING: f64 = 1.5;

/// What the parts of body `b` (and what hangs from it) rest on where they are posed by `poses`
/// (`None`: where built), other than what moves with them: the parts under them they touch, and
/// whether each pair stops. Builds a small collision world of only those parts. Empty while the
/// Low LOD meshes are not all in.
pub fn supports(
    low: &[Option<std::sync::Arc<LowMesh>>],
    loaded: &LoadedScene,
    conn: &ConnView,
    mech: &Mechanism,
    b: BodyId,
    poses: Option<&[DAffine3]>,
) -> Vec<Support> {
    let Some(p) = &mech.spring_physics else { return Vec::new() };
    let down = if p.gravity == DVec3::ZERO { DVec3::Y } else { p.gravity.normalize() };
    if low.iter().any(Option::is_none) || b as usize >= mech.bodies.len() {
        return Vec::new();
    }
    let rest: Vec<DAffine3>;
    let poses = match poses {
        Some(p) => p,
        None => {
            rest = vec![DAffine3::IDENTITY; mech.bodies.len()];
            &rest
        }
    };
    let moving: Vec<BodyId> = (0..mech.bodies.len() as BodyId).filter(|&x| under(mech, x, b)).collect();
    let mine: Vec<u32> = moving.iter().flat_map(|&x| mech.bodies[x as usize].parts.iter().copied()).collect();
    if mine.is_empty() {
        return Vec::new();
    }
    // Candidates: parts whose boxes (where posed) come within reach of them.
    let boxed = |q: u32| -> Option<(DVec3, DVec3)> {
        let part = conn.parts.get(q as usize)?;
        let (lo, hi) = part.bounds?;
        let body = conn.graph.cluster_of[q as usize];
        let xf = poses.get(body as usize).copied().unwrap_or(DAffine3::IDENTITY) * part.xform;
        let mut a = DVec3::splat(f64::INFINITY);
        let mut z = DVec3::splat(f64::NEG_INFINITY);
        for i in 0..8 {
            let c = DVec3::new(
                if i & 1 == 0 { lo.x } else { hi.x },
                if i & 2 == 0 { lo.y } else { hi.y },
                if i & 4 == 0 { lo.z } else { hi.z },
            );
            let w = xf.transform_point3(c);
            a = a.min(w);
            z = z.max(w);
        }
        Some((a, z))
    };
    let reach = TOUCHING + 2.0;
    let near_boxes: Vec<(DVec3, DVec3)> = mine.iter().filter_map(|&q| boxed(q)).collect();
    let joined = |x: u32, y: u32| conn.graph.joints.iter().any(|j| (j.a, j.b) == (x, y) || (j.a, j.b) == (y, x));
    let others: Vec<u32> = (0..conn.parts.len() as u32)
        .filter(|&q| !moving.contains(&conn.graph.cluster_of[q as usize]))
        .filter(|&q| {
            boxed(q).is_some_and(|(lo, hi)| {
                near_boxes.iter().any(|(a, z)| {
                    lo.x <= z.x + reach
                        && hi.x >= a.x - reach
                        && lo.y <= z.y + reach
                        && hi.y >= a.y - reach
                        && lo.z <= z.z + reach
                        && hi.z >= a.z - reach
                })
            })
        })
        .collect();
    if others.is_empty() {
        return Vec::new();
    }
    let keep: Vec<u32> = mine.iter().chain(&others).copied().collect();
    let ix = WorldInput::gather(low, loaded, conn).only(&keep).build();
    let parts_of = &ix.item_part;
    let items = |q: u32| -> Vec<u32> { (0..parts_of.len() as u32).filter(|&i| parts_of[i as usize] == q).collect() };
    let mut out: Vec<Support> = Vec::new();
    for &a in &mine {
        for ia in items(a) {
            for &o in &others {
                if joined(a, o) || out.iter().any(|s| s.part == a && s.on == o) {
                    continue;
                }
                for io in items(o) {
                    let Some(t) = ix.world.touch(ia, io, poses, TOUCHING) else { continue };
                    if t.dist > TOUCHING {
                        continue;
                    }
                    // Under it: the way from `a` into `o` is down (or the parts already overlap).
                    if t.normal.dot(down) > 0.3 || t.dist < -0.5 {
                        out.push(Support { part: a, on: o, off: contact_off(&conn.overrides, a, o) });
                        break;
                    }
                }
            }
        }
    }
    out
}

/// The problem list's "Falls when played", told apart by what the falling parts rest on where
/// they are built: dropped when they rest on a part they stop against (contacts hold them up),
/// and made a warning, "Nothing holds it up", when what they rest on doesn't stop them (their
/// contacts are off, set on a part of a submodel for every copy of it). Left as it is while the
/// Low LOD meshes are still coming.
pub fn refine_falls(
    problems: &mut Vec<crate::problems::Problem>,
    low: &[Option<std::sync::Arc<LowMesh>>],
    loaded: &LoadedScene,
    conn: &ConnView,
    mech: &Mechanism,
    name: &dyn Fn(u32) -> String,
) {
    if low.iter().any(Option::is_none) {
        return;
    }
    let mut i = 0;
    while i < problems.len() {
        if problems[i].title != FALLS {
            i += 1;
            continue;
        }
        let bodies: Vec<BodyId> = problems[i].culprits.iter().map(|&p| conn.graph.cluster_of[p as usize]).collect();
        let Some(&top) = bodies.iter().find(|&&x| bodies.iter().all(|&y| under(mech, y, x))) else {
            i += 1;
            continue;
        };
        let s = supports(low, loaded, conn, mech, top, None);
        if s.iter().any(|s| s.off.is_none()) {
            problems.remove(i);
            continue;
        }
        if let Some(first) = s.first()
            && let Some(off) = first.off
        {
            let p = &mut problems[i];
            let reach = match off {
                Off::PartOff(q) => format!(" ({})", reach(&loaded.scene, conn, q).phrase()),
                _ => String::new(),
            };
            p.severity = crate::problems::Severity::Warning;
            p.title = format!("{UNHELD}: {}", name(first.part));
            p.detail = format!(
                "{} rests on {} where it is built, but they don't stop each other: {}{reach}. It falls through as soon as the model plays. Select it and open What affects this part to see the setting and undo it.",
                name(first.part),
                name(first.on),
                off.text(name)
            );
            p.context.extend(s.iter().map(|s| s.on));
        }
        i += 1;
    }
    // The same part in each copy of a submodel: one row for them all.
    let mut k = 0;
    while k < problems.len() {
        if !problems[k].title.starts_with(UNHELD) {
            k += 1;
            continue;
        }
        let mut j = k + 1;
        while j < problems.len() {
            if problems[j].title == problems[k].title && problems[j].detail == problems[k].detail {
                let other = problems.remove(j);
                problems[k].culprits.extend(other.culprits);
                problems[k].context.extend(other.context);
            } else {
                j += 1;
            }
        }
        k += 1;
    }
}

/// The title [`crate::problems::find`] gives a part that swings down as soon as it plays.
pub const FALLS: &str = "Falls when played";
/// The title of a part that rests on a part it doesn't stop against.
pub const UNHELD: &str = "Nothing holds it up";

/// What the settings overlay tints a part for, the first that applies.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Tag {
    /// Left out of the live contacts (`NOCONTACTS`).
    ContactsOff,
    /// In a pair that passes through each other (`CONTACT … off`).
    PassesThrough,
    /// Its body is fixed as the frame (`GROUND`).
    Grounded,
    /// Its body always has weight (`WEIGHT … always`).
    WeightAlways,
    /// Its body never has weight (`WEIGHT … never`).
    WeightNever,
    /// Its body is pulled down now, by Auto: something has moved it.
    Weighs,
    /// Moved by a hub's motor (`PROGRAM`).
    Hub,
}

impl Tag {
    pub const ALL: [Tag; 7] =
        [Tag::ContactsOff, Tag::PassesThrough, Tag::Grounded, Tag::WeightAlways, Tag::WeightNever, Tag::Weighs, Tag::Hub];

    pub fn label(self) -> &'static str {
        match self {
            Tag::ContactsOff => "Contacts off",
            Tag::PassesThrough => "Passes through a part",
            Tag::Grounded => "Fixed to the frame",
            Tag::WeightAlways => "Weight: always",
            Tag::WeightNever => "Weight: never",
            Tag::Weighs => "Has weight now (Auto)",
            Tag::Hub => "Driven by a hub",
        }
    }

    pub fn tip(self) -> &'static str {
        match self {
            Tag::ContactsOff => "NOCONTACTS: passes through everything but the stops named for it",
            Tag::PassesThrough => "CONTACT … off: it and a named part pass through each other",
            Tag::Grounded => "GROUND: its body is the frame and stands still",
            Tag::WeightAlways => "WEIGHT always: its body is pulled down from the start",
            Tag::WeightNever => "WEIGHT never: its body stays where it is put",
            Tag::Weighs => "No setting: something has moved its body, so it is pulled down now",
            Tag::Hub => "PROGRAM: a hub's motor moves it",
        }
    }

    pub fn rgb(self) -> [u8; 3] {
        match self {
            Tag::ContactsOff => [225, 60, 200],
            Tag::PassesThrough => [245, 145, 35],
            Tag::Grounded => [70, 125, 235],
            Tag::WeightAlways => [235, 200, 40],
            Tag::WeightNever => [130, 95, 215],
            Tag::Weighs => [40, 190, 200],
            Tag::Hub => [60, 190, 95],
        }
    }
}

/// Per graph part, the setting the overlay tints it for.
pub fn tags(scene: &Scene, conn: &ConnView, mech: Option<&Mechanism>) -> Vec<Option<Tag>> {
    let ov = &conn.overrides;
    let hub = mech.map(|m| hub_bodies(scene, conn, m)).unwrap_or_default();
    // With gravity on: a body's weight as the model sets it, else whether Auto pulls it down now.
    let weight = |b: BodyId| -> Option<Tag> {
        ov.gravity?;
        let set = ov.weights.iter().rev().find(|&&(q, _)| conn.graph.cluster_of.get(q as usize) == Some(&b)).map(|&(_, on)| on);
        match set {
            Some(true) => Some(Tag::WeightAlways),
            Some(false) => Some(Tag::WeightNever),
            None => mech.filter(|m| b != m.ground && (b as usize) < m.bodies.len() && m.weighs(b)).map(|_| Tag::Weighs),
        }
    };
    (0..conn.parts.len() as u32)
        .map(|p| {
            if ov.contacts_live && ov.no_contacts.contains(&p) {
                Some(Tag::ContactsOff)
            } else if ov.contacts_off.iter().any(|&(a, b)| a == p || b == p) {
                Some(Tag::PassesThrough)
            } else if ov.ground.contains(&p) {
                Some(Tag::Grounded)
            } else if let Some(t) = weight(conn.graph.cluster_of[p as usize]) {
                Some(t)
            } else if hub.get(conn.graph.cluster_of[p as usize] as usize).copied().unwrap_or(false) {
                Some(Tag::Hub)
            } else {
                None
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::loader::{build_connectivity, load_scene};
    use kb_ldraw::{Library, LibraryConfig, LibraryRoot, RootKind, RootSource};
    use kb_mesh::MeshCache;
    use kb_partdata::PartDataStore;
    use std::path::Path;

    /// A library with one brick; part data from the app's own `data/`.
    fn library(dir: &Path) -> (Library, PartDataStore) {
        std::fs::create_dir_all(dir.join("parts")).unwrap();
        std::fs::write(dir.join("parts/3001.dat"), "0 Brick\r\n0 !LDRAW_ORG Part\r\n3 16 0 0 0 1 0 0 0 0 1\r\n").unwrap();
        let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Dir(dir.into()), kind: RootKind::Official }] };
        let lib = Library::open(cfg, None).unwrap();
        (lib, PartDataStore::load(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")))
    }

    /// A cart (two bricks, ids `b1` and `b2`) placed three times, and a brick of the model's own
    /// (`m1`); `lines` are the model's `0 !KINEBRICK` lines.
    fn three_carts(lines: &str) -> (crate::loader::LoadedScene, ConnView) {
        let dir = tempfile::tempdir().unwrap();
        let (lib, store) = library(&dir.path().join("lib"));
        let text = format!(
            "0 FILE main.ldr\r\n0 Main\r\n{lines}\
             1 16 0 0 0 1 0 0 0 1 0 0 0 1 cart.ldr\r\n\
             1 16 200 0 0 1 0 0 0 1 0 0 0 1 cart.ldr\r\n\
             1 16 400 0 0 1 0 0 0 1 0 0 0 1 cart.ldr\r\n\
             0 !KINEBRICK ID m1\r\n1 16 0 100 0 1 0 0 0 1 0 0 0 1 3001.dat\r\n\
             0 NOFILE\r\n\
             0 FILE cart.ldr\r\n0 Cart\r\n\
             0 !KINEBRICK ID b1\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\r\n\
             0 !KINEBRICK ID b2\r\n1 16 0 -24 0 1 0 0 0 1 0 0 0 1 3001.dat\r\n\
             0 NOFILE\r\n"
        );
        let path = dir.path().join("m.mpd");
        std::fs::write(&path, text).unwrap();
        let l = load_scene(&lib, &store, &path).unwrap();
        let conn = build_connectivity(&lib, &MeshCache::new(None), &store, &l.scene);
        (l, conn)
    }

    /// The graph part of the first copy of the line with id `id`.
    fn part(l: &crate::loader::LoadedScene, c: &ConnView, id: &str) -> u32 {
        let origin = *crate::overrides::ids(&l.scene).get(id).unwrap();
        let i = l.scene.instances.iter().position(|x| x.origin == origin).unwrap();
        c.part_of[i].unwrap()
    }

    #[test]
    fn a_part_in_a_submodel_placed_three_times_reaches_all_three_copies() {
        let (l, c) = three_carts("");
        let b1 = part(&l, &c, "b1");
        let r = reach(&l.scene, &c, b1);
        assert_eq!(r.file, "cart.ldr");
        assert!(!r.main);
        assert_eq!(r.copies(), 3);
        assert!(r.parts.contains(&b1));
        assert_eq!(r.phrase(), "set in cart.ldr, applies to all 3 copies");
        // The model's own part: one copy.
        let m1 = part(&l, &c, "m1");
        assert_eq!(reach(&l.scene, &c, m1).copies(), 1);
        assert_eq!(reach(&l.scene, &c, m1).phrase(), "set in the model");
        // A change to both cart parts reaches six, and says so; one to the model's part doesn't.
        let b2 = part(&l, &c, "b2");
        let s = spread(&l.scene, &c, &[b1, b2]);
        assert_eq!(s.parts.len(), 6);
        assert_eq!(s.copies, 3);
        assert_eq!(s.suffix(), " (all 3 copies of cart.ldr)");
        assert!(s.warning(2).is_some_and(|w| w.contains("3 times") && w.contains("6 parts")));
        assert_eq!(spread(&l.scene, &c, &[m1]).warning(1), None);
    }

    #[test]
    fn contacts_off_on_a_cart_part_lists_where_it_is_set_and_undoes_every_copy() {
        let (l, c) = three_carts("0 !KINEBRICK GRAVITY on\r\n0 !KINEBRICK CONTACTS on\r\n0 !KINEBRICK NOCONTACTS part=b1\r\n");
        // Read for every copy.
        assert_eq!(c.overrides.no_contacts.len(), 3);
        let mech = Mechanism::build(&c.graph, &c.parts, None);
        let b1 = part(&l, &c, "b1");
        let body = c.graph.cluster_of[b1 as usize];
        let list = settings(&l.scene, &c, &mech, body, &|p| format!("#{p}"));
        let off = list.iter().find(|s| s.kind == Kind::ContactsOff).expect("contacts off is listed");
        assert_eq!(off.reach.copies(), 3);
        assert_eq!(off.reach.file, "cart.ldr");
        assert_eq!(off.select.len(), 3);
        let undo = off.undo.as_ref().unwrap();
        assert!(undo.no_contacts.is_empty(), "undo takes it off every copy: {:?}", undo.no_contacts);
        // The overlay tints all three.
        let t = tags(&l.scene, &c, Some(&mech));
        assert_eq!(t.iter().filter(|x| **x == Some(Tag::ContactsOff)).count(), 3);
    }

    #[test]
    fn a_pair_set_to_pass_through_says_why_touching_parts_dont_stop() {
        let (l, c) = three_carts("0 !KINEBRICK CONTACTS on\r\n0 !KINEBRICK CONTACT a=b1 b=b2 off\r\n");
        let (b1, b2, m1) = (part(&l, &c, "b1"), part(&l, &c, "b2"), part(&l, &c, "m1"));
        let ov = &c.overrides;
        assert_eq!(contact_off(ov, b1, b2), Some(Off::Pair));
        assert_eq!(contact_off(ov, b1, m1), None);
        let mut no_live = ov.clone();
        no_live.contacts_live = false;
        assert_eq!(contact_off(&no_live, b1, m1), Some(Off::NoContacts));
        let mut left_out = ov.clone();
        left_out.no_contacts.push(m1);
        assert_eq!(contact_off(&left_out, b1, m1), Some(Off::PartOff(m1)));
        // A stop the model names holds whatever else is off.
        left_out.contacts.push((b1, m1));
        assert_eq!(contact_off(&left_out, b1, m1), None);
    }
}
