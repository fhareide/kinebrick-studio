//! What the simulation runs on, as one table (plan `sim-engine.md`, SE4c): every joint, gear
//! mesh, cam, stop, limit, spring and motor it has, each with an id that stays the same while its
//! parts stay where they are, where it came from and how sure it is. The report writes the table,
//! so a change in what is inferred shows as a diff; the Physics tab reads each row's source from
//! it.

use crate::conn_view::ConnView;
use kb_connect::{JointKind, JointSource, MeshKind};
use kb_mech::{LimitOn, LimitSource, Mechanism};
use kb_mesh::Scene;
use serde::Serialize;
use std::collections::{BTreeMap, HashMap};

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    Joint,
    Gear,
    Chain,
    Ratio,
    Friction,
    Clutch,
    Rack,
    Cam,
    Stop,
    Limit,
    Spring,
    String,
    Actuator,
    Motor,
    NearMiss,
}

impl Kind {
    pub fn label(self) -> &'static str {
        match self {
            Self::Joint => "joint",
            Self::Gear => "gear",
            Self::Chain => "chain",
            Self::Ratio => "ratio",
            Self::Friction => "friction",
            Self::Clutch => "clutch",
            Self::Rack => "rack",
            Self::Cam => "cam",
            Self::Stop => "stop",
            Self::Limit => "limit",
            Self::Spring => "spring",
            Self::String => "string",
            Self::Actuator => "actuator",
            Self::Motor => "motor",
            Self::NearMiss => "near miss",
        }
    }
}

/// Where an item comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Source {
    /// Worked out from the parts and where they stand.
    Found,
    /// A `0 !KINEBRICK` line the user made (Edit connections, a limit, a named stop).
    ByHand,
    /// A helper in the model (a band, a spring, a string, a flexible axle).
    Helper,
    /// Found, and switched off by the user.
    Off,
    /// A near miss closed for the simulation ([`ConnView::auto_connected`]).
    Connected,
}

impl Source {
    pub fn label(self) -> &'static str {
        match self {
            Self::Found => "found",
            Self::ByHand => "set by hand",
            Self::Helper => "from a helper",
            Self::Off => "switched off",
            Self::Connected => "connected for the simulation",
        }
    }
}

/// How sure an item is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Sure {
    /// The parts fit exactly, or the user said so.
    Exact,
    /// Taken within a tolerance: a near miss, gear teeth a little out of phase, wheels that rub.
    Close,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Item {
    /// Its kind and its parts by number and place in the file ("gear:3647@120,-40,60|3648b@…"):
    /// the same for as long as the parts stay where they are.
    pub id: String,
    pub kind: Kind,
    pub source: Source,
    pub sure: Sure,
    /// What it is, for reading ("turns", "1 : 3 bevel").
    pub what: String,
    /// The graph parts it is between (to light up; not written).
    #[serde(skip)]
    pub parts: Vec<u32>,
}

/// The table, sorted by kind and id.
pub fn items(mech: &Mechanism, conn: &ConnView, scene: &Scene, name: &dyn Fn(u32) -> String) -> Vec<Item> {
    let g = &conn.graph;
    // A part as its number and where the file puts it.
    let tag = |p: u32| {
        let number = name(p).split_whitespace().next().unwrap_or("?").to_string();
        let at =
            conn.inst_of.get(p as usize).and_then(|&i| scene.instances.get(i as usize)).map_or(glam::DVec3::ZERO, |i| i.xform.translation);
        format!("{number}@{:.0},{:.0},{:.0}", at.x, at.y, at.z)
    };
    let mut out: Vec<Item> = Vec::new();
    let mut add = |kind: Kind, source: Source, sure: Sure, parts: &[u32], ordered: bool, what: String| {
        let mut tags: Vec<String> = parts.iter().map(|&p| tag(p)).collect();
        if !ordered {
            tags.sort();
        }
        out.push(Item { id: format!("{}:{}", kind.label(), tags.join("|")), kind, source, sure, what, parts: parts.to_vec() });
    };
    let ratio = |r: f64| if r.abs() >= 1.0 { format!("{:.3} : 1", r.abs()) } else { format!("1 : {:.3}", 1.0 / r.abs()) };

    // Joints between bodies: one per pair of bodies, named by the first parts that make it.
    let mut pairs: BTreeMap<(u32, u32), (u32, u32, bool)> = BTreeMap::new();
    for j in g.joints.iter().filter(|j| j.kind != JointKind::Rigid) {
        let (a, b) = (g.cluster_of[j.a as usize], g.cluster_of[j.b as usize]);
        if a == b {
            continue;
        }
        let e = pairs.entry((a.min(b), a.max(b))).or_insert((j.a, j.b, false));
        e.2 |= matches!(j.source, JointSource::Forced { .. });
    }
    for &(a, b, kind) in &g.relations {
        let Some(&(pa, pb, forced)) = pairs.get(&(a.min(b), a.max(b))) else { continue };
        let what = match kind {
            JointKind::Revolute { slides: true, .. } => "turns and slides",
            JointKind::Revolute { .. } => "turns",
            JointKind::Prismatic { .. } => "slides",
            JointKind::Rigid => "rigid",
        };
        add(Kind::Joint, if forced { Source::ByHand } else { Source::Found }, Sure::Exact, &[pa, pb], false, what.into());
    }
    for &(a, b, _) in &g.removed {
        add(Kind::Joint, Source::Off, Sure::Exact, &[a, b], false, "disconnected".into());
    }
    // Ball joints: the ones that carry a body, and the ones that close a loop.
    for j in &mech.ball_joints {
        add(Kind::Joint, Source::Found, Sure::Close, &[j.parts.0, j.parts.1], false, "ball joint".into());
    }
    for b in &g.balls {
        let (ca, cb) = (g.cluster_of[b.male as usize], g.cluster_of[b.female as usize]);
        let closes = mech
            .closures
            .iter()
            .any(|c| c.kind == kb_mech::ClosureKind::Ball && ((c.a, c.b) == (ca, cb)) && c.line.point.distance(b.center) < 1e-6);
        if closes {
            add(Kind::Joint, Source::Found, Sure::Close, &[b.male, b.female], false, "ball joint (closes a loop)".into());
        }
    }

    // Gear meshes and the other couplings.
    for m in &g.meshes {
        let (kind, what) = match m.kind {
            MeshKind::Spur => (Kind::Gear, "spur"),
            MeshKind::Bevel => (Kind::Gear, "bevel"),
            MeshKind::Worm => (Kind::Gear, "worm"),
            MeshKind::UJoint => (Kind::Gear, "universal joint"),
            MeshKind::Knob => (Kind::Gear, "knob wheels"),
            MeshKind::Cv => (Kind::Gear, "constant-velocity joint"),
            MeshKind::Chain(_) => (Kind::Chain, "chain"),
            MeshKind::Ratio => (Kind::Ratio, "fixed ratio"),
            MeshKind::Friction => (Kind::Friction, "rim on rim"),
            MeshKind::Clutch => (Kind::Clutch, "slip clutch"),
        };
        let by_hand = conn.overrides.ratios.iter().any(|r| (r.a, r.b) == (m.a.0, m.b.0) || (r.a, r.b) == (m.b.0, m.a.0));
        let source = match m.kind {
            // A ratio the user did not write comes from a band, a belt or a flexible axle.
            MeshKind::Ratio if !by_hand => Source::Helper,
            MeshKind::Clutch | MeshKind::Chain(_) | MeshKind::Cv => Source::Found,
            _ if m.forced => Source::ByHand,
            _ => Source::Found,
        };
        let close = m.kind == MeshKind::Friction || m.phase_error.is_some_and(|e| e > 0.02);
        add(kind, source, if close { Sure::Close } else { Sure::Exact }, &[m.a.0, m.b.0], true, format!("{what}, {}", ratio(m.ratio)));
    }
    for o in conn.overrides.meshes.iter().filter(|o| !o.on) {
        add(Kind::Gear, Source::Off, Sure::Exact, &[o.a.0, o.b.0], false, "mesh".into());
    }
    for &p in &conn.overrides.clutches_locked {
        add(Kind::Clutch, Source::Off, Sure::Exact, &[p], false, "locked: never slips".into());
    }
    for r in &g.racks {
        let rack = r.racks.first().map_or(r.gear.0, |x| x.0);
        add(Kind::Rack, Source::Found, Sure::Exact, &[r.gear.0, rack], true, format!("{:.0} LDU of teeth", r.length));
    }

    // Cams (measured from the saved pairs), and those switched off.
    for k in mech.cams.iter().filter(|k| !k.far && (k.step == 0.0 || k.side > 0.0)) {
        let what = if k.step != 0.0 {
            format!("indexing, {:.0}° a turn", k.step.abs().to_degrees())
        } else if k.chain.is_some() {
            "shoves, on a chain".to_string()
        } else {
            "lifts".to_string()
        };
        add(Kind::Cam, Source::Found, Sure::Close, &[k.parts.0, k.parts.1], true, what);
    }
    for &(a, b) in &conn.overrides.cams_off {
        add(Kind::Cam, Source::Off, Sure::Exact, &[a, b], true, "cam".into());
    }

    // Stops the model names, and live contacts switched off.
    for &(a, b) in &conn.overrides.contacts {
        add(Kind::Stop, Source::ByHand, Sure::Exact, &[a, b], false, "stop each other".into());
    }
    for &(a, b) in &conn.overrides.contacts_off {
        add(Kind::Stop, Source::Off, Sure::Exact, &[a, b], false, "pass through each other".into());
    }

    // Limits: by what sets each end.
    let body_part = |b: u32| mech.bodies.get(b as usize).and_then(|x| x.parts.first().copied());
    for l in &mech.limits {
        let Some(p) = body_part(l.body) else { continue };
        let end = |s: LimitSource| match s {
            LimitSource::Engagement => "leaves its hole",
            LimitSource::Blocked => "meets the next part",
            LimitSource::Data => "part data",
            LimitSource::Override => "set by hand",
            LimitSource::Clutch => "ring home",
            LimitSource::Collision(_) => "runs into a part",
            LimitSource::Socket => "socket rim",
            LimitSource::SlotEnd => "slot end",
            _ => "held",
        };
        let on = match l.on {
            LimitOn::Coord(k) if mech.bodies[l.body as usize].coord == Some(k) => "turn",
            LimitOn::Coord(_) | LimitOn::Closure(_) => "slide",
            LimitOn::Coaxial(..) => "turn (two joints)",
            LimitOn::Cone(..) => "swing (ball joint)",
            _ => "string",
        };
        let by_hand = l.source.0 == LimitSource::Override || l.source.1 == LimitSource::Override;
        let what = format!("{on} {:.2}..{:.2} ({} / {})", l.lo, l.hi, end(l.source.0), end(l.source.1));
        add(Kind::Limit, if by_hand { Source::ByHand } else { Source::Found }, Sure::Exact, &[p], false, what);
    }

    // Springs, strings and actuators: helpers and part data.
    for s in &mech.springs {
        let parts: Vec<u32> = if s.anchors.is_empty() { [s.a, s.b].into_iter().filter_map(body_part).collect() } else { s.anchors.clone() };
        let (source, what) = if s.anchors.is_empty() { (Source::Found, "spring") } else { (Source::Helper, "band") };
        add(Kind::Spring, source, Sure::Exact, &parts, false, what.into());
    }
    for r in &mech.ropes {
        add(Kind::String, Source::Helper, Sure::Exact, &r.anchors, true, "string".into());
    }
    for s in &mech.screws {
        let parts: Vec<u32> = [s.input, s.rod].into_iter().filter_map(body_part).collect();
        add(Kind::Actuator, Source::Found, Sure::Exact, &parts, true, "screw".into());
    }

    // Motors, with what each turns.
    for m in &mech.motors {
        let output = body_part(m.output).map_or_else(String::new, name);
        add(Kind::Motor, Source::Found, Sure::Exact, &[m.part], false, format!("{} turns {output}", m.model));
    }
    for m in &mech.unconnected_motors {
        add(Kind::Motor, Source::Found, Sure::Exact, &[m.part], false, format!("{} turns nothing", m.model));
    }

    // Near misses closed for the simulation.
    // (Named by the first part that moves and the first it lands on; all of them light up.)
    let mut moved: Vec<Vec<u32>> = Vec::new();
    for p in conn.auto_connected.iter().filter(|p| !p.stop) {
        let part = |i: usize| conn.part_of.get(i).copied().flatten();
        let named: Vec<u32> = p.insts().next().into_iter().chain(p.onto.first().copied()).filter_map(part).collect();
        add(Kind::NearMiss, Source::Connected, Sure::Close, &named, true, p.title.clone());
        moved.push(p.insts().chain(p.onto.iter().copied()).filter_map(part).collect());
    }
    let first = out.len() - moved.len();
    for (item, parts) in out[first..].iter_mut().zip(moved) {
        item.parts = parts;
    }

    out.sort_by(|a, b| (a.kind, &a.id).cmp(&(b.kind, &b.id)));
    // Two of a kind between the same parts (two contacts, two limits of one body) are numbered.
    let mut seen: HashMap<String, usize> = HashMap::new();
    for item in &mut out {
        let n = seen.entry(item.id.clone()).or_insert(0);
        *n += 1;
        if *n > 1 {
            item.id = format!("{}#{n}", item.id);
        }
    }
    out
}

/// How many items of each kind and source ("gear, found" → 12), for a summary.
pub fn counts(items: &[Item]) -> BTreeMap<String, usize> {
    let mut out = BTreeMap::new();
    for i in items {
        *out.entry(format!("{}, {}", i.kind.label(), i.source.label())).or_insert(0) += 1;
    }
    out
}

/// A fingerprint of the table (FNV-1a over ids, sources and what they are): changes when anything
/// inferred does, and is the same on every platform.
pub fn fingerprint(items: &[Item]) -> String {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    let mut eat = |s: &str| {
        for b in s.bytes().chain([0]) {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
    };
    for i in items {
        eat(&i.id);
        eat(i.source.label());
        eat(&i.what);
    }
    format!("{h:016x}")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn item(id: &str, kind: Kind, source: Source) -> Item {
        Item { id: id.into(), kind, source, sure: Sure::Exact, what: "x".into(), parts: Vec::new() }
    }

    #[test]
    fn counts_and_fingerprint_follow_the_table() {
        let a = vec![
            item("gear:a|b", Kind::Gear, Source::Found),
            item("gear:c|d", Kind::Gear, Source::Found),
            item("gear:e|f", Kind::Gear, Source::Off),
        ];
        let c = counts(&a);
        assert_eq!((c["gear, found"], c["gear, switched off"]), (2, 1));
        let mut b = a.clone();
        assert_eq!(fingerprint(&a), fingerprint(&b));
        b[2].source = Source::Found;
        assert_ne!(fingerprint(&a), fingerprint(&b), "switching one back on shows");
        b = a.clone();
        b.pop();
        assert_ne!(fingerprint(&a), fingerprint(&b), "so does one going missing");
    }

    #[test]
    fn an_item_is_written_without_its_part_indices() {
        let json = serde_json::to_string(&Item { parts: vec![3, 4], ..item("joint:a|b", Kind::Joint, Source::ByHand) }).unwrap();
        assert_eq!(json, r#"{"id":"joint:a|b","kind":"joint","source":"by_hand","sure":"exact","what":"x"}"#);
    }
}
