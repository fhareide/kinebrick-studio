//! Links between bodies (plan `body-joints`, step B1): every moving link of the model grouped by
//! the two bodies it joins, for the Connections list and the view's markers. Rigid links make
//! the bodies and are not listed. A pin or bare axle the mechanism keeps still
//! (`Mechanism::still_pins`) is part of the body it moves with, so a beam on a pin in the frame
//! reads *beam ↔ frame*, through the pin. So is a body held by one other body only, at two places
//! or more on one line, turning there and nothing else: a friction pin through two beams of the
//! frame. Read-only: a change is still made on one of the part links underneath
//! ([`BodyLink::first`]).

use crate::links::{self, Badge, Link};
use kb_connect::JointKind;
use kb_sim::conn_view::ConnView;
use std::collections::HashMap;

/// The body each graph cluster is shown as: its own, or for a pin, the body it moves with.
pub struct Bodies {
    /// Shown body of each cluster.
    of: Vec<u32>,
    /// Clusters folded into another (pins).
    folded: Vec<bool>,
    /// The frame's shown body.
    pub frame: Option<u32>,
    /// Every moving link of the model (`links::model_links`), each with the part it is seen from.
    links: Vec<(u32, Link)>,
}

impl Bodies {
    pub fn new(c: &ConnView, mech: Option<&kb_mech::Mechanism>) -> Self {
        let n = c.graph.clusters.len();
        // The pins the mechanism keeps still, and any other body shaped like a pin: a joint set by
        // hand on a pin (a beam made to slide on it) leaves it moving, but it is still a pin.
        let mut still: Vec<u32> = mech.map_or_else(Vec::new, |m| m.still_pins.clone());
        let mut line: Vec<Option<kb_connect::Line3>> = vec![None; n];
        for j in &c.graph.joints {
            if let JointKind::Revolute { axis, .. } | JointKind::Prismatic { axis } = j.kind {
                for p in [j.a, j.b] {
                    line[c.graph.cluster_of[p as usize] as usize].get_or_insert(axis);
                }
            }
        }
        still.extend((0..n as u32).filter(|&b| line[b as usize].is_some_and(|l| pin_shaped(c, b, l))));
        let parent = |b: u32| mech.and_then(|m| m.bodies.get(b as usize)).and_then(|x| x.parent);
        let mut bodies = Self::fold(n, &still, parent);
        bodies.frame = mech.map(|m| m.ground).or(c.graph.ground).map(|g| bodies.body(g));
        bodies.links = links::model_links(c, mech);
        // Pins held at both ends by one body. A body with a gear or other feature is a shaft, not a
        // pin, even in a neutral gearbox where nothing meshes with it yet.
        let shown = group(&bodies.links, |p| bodies.of_part(c, p), bodies.frame);
        let bare = |x: u32| {
            (0..n)
                .filter(|&cl| bodies.of[cl] == x)
                .all(|cl| c.graph.clusters[cl].parts.iter().all(|&p| c.parts[p as usize].data.features.is_empty()))
        };
        let folds: Vec<(u32, u32)> = pin_folds(&shown, bodies.frame).into_iter().filter(|&(x, _)| bare(x)).collect();
        for (x, y) in folds {
            for cl in 0..n {
                if bodies.of[cl] == x {
                    bodies.of[cl] = y;
                    bodies.folded[cl] = true;
                }
            }
        }
        bodies
    }

    /// Clusters `0..n`, those in `still` folded into their parent (through still parents too).
    fn fold(n: usize, still: &[u32], parent: impl Fn(u32) -> Option<u32>) -> Self {
        let mut is_still = vec![false; n];
        for &b in still {
            if let Some(s) = is_still.get_mut(b as usize) {
                *s = true;
            }
        }
        let of = (0..n as u32)
            .map(|b| {
                let mut x = b;
                // Bounded: a parent chain is a tree, but a bad one must not hang the pane.
                for _ in 0..n {
                    match parent(x).filter(|_| is_still[x as usize]) {
                        Some(p) if (p as usize) < n => x = p,
                        _ => break,
                    }
                }
                x
            })
            .collect();
        Self { of, folded: is_still, frame: None, links: Vec::new() }
    }

    /// The shown body of cluster `cluster`.
    pub fn body(&self, cluster: u32) -> u32 {
        self.of.get(cluster as usize).copied().unwrap_or(cluster)
    }

    /// The shown body of graph part `p`.
    pub fn of_part(&self, c: &ConnView, p: u32) -> u32 {
        self.body(c.graph.cluster_of[p as usize])
    }

    /// True when graph part `p` is in a still pin (shown as part of another body).
    pub fn in_pin(&self, c: &ConnView, p: u32) -> bool {
        self.folded.get(c.graph.cluster_of[p as usize] as usize).copied().unwrap_or(false)
    }
}

/// The Connections view's body colours, per instance: the frame grey, every other body its own
/// hue (a lone beam too), a pin the colour of the body it moves with. Hues step by the golden
/// ratio, so bodies next in number differ most.
pub fn colours(c: &ConnView, mech: Option<&kb_mech::Mechanism>, n_instances: usize) -> Vec<Option<(u32, u32)>> {
    let bodies = Bodies::new(c, mech);
    let pack = |rgb: [u8; 3]| u32::from_le_bytes([rgb[0], rgb[1], rgb[2], 255]);
    let mut out = vec![None; n_instances];
    for (p, &inst) in c.inst_of.iter().enumerate() {
        let body = bodies.of_part(c, p as u32);
        let rgb = if Some(body) == bodies.frame {
            [150, 150, 150]
        } else {
            kb_sim::conn_view::hsv((0.07 + body as f32 * 0.618_034).fract(), 0.7, 0.95)
        };
        if let Some(slot) = out.get_mut(inst as usize) {
            *slot = Some((pack(rgb), pack([20, 20, 20])));
        }
    }
    out
}

/// How far (LDU) a pin's parts reach from its line (`kb_mech`'s rule for still pins).
const PIN_REACH: f64 = 14.0;

/// True when cluster `b` is shaped like a pin or bare axle: every part without features (no gear,
/// no motor), all of it within [`PIN_REACH`] of `line`, one its joints turn or slide about.
fn pin_shaped(c: &ConnView, b: u32, line: kb_connect::Line3) -> bool {
    let Some(cluster) = c.graph.clusters.get(b as usize) else { return false };
    !cluster.parts.is_empty()
        && cluster.parts.iter().all(|&p| {
            let part = &c.parts[p as usize];
            let Some((lo, hi)) = part.bounds else { return false };
            part.data.features.is_empty()
                && (0..8).all(|k| {
                    let corner = glam::DVec3::new(
                        if k & 1 == 0 { lo.x } else { hi.x },
                        if k & 2 == 0 { lo.y } else { hi.y },
                        if k & 4 == 0 { lo.z } else { hi.z },
                    );
                    (part.xform.transform_point3(corner) - line.point).reject_from(line.dir).length() <= PIN_REACH
                })
        })
}

/// The links between two bodies.
#[derive(Debug, Clone, PartialEq)]
pub struct BodyLink {
    /// The two shown bodies; `b` is the frame when one of them is.
    pub a: u32,
    pub b: u32,
    /// The part links it is made of, each with the part it is seen from: moving links first
    /// (turns and slides, then gears, chains, ratios and cams), links taken away last.
    pub links: Vec<(u32, Link)>,
}

impl BodyLink {
    /// The link a click opens: the first one.
    pub fn first(&self) -> (u32, &Link) {
        let (from, l) = &self.links[0];
        (*from, l)
    }

    /// What its marker and row show: the first link's kind.
    pub fn badge(&self) -> Badge {
        self.links[0].1.badge
    }

    /// Every kind in it, each once, in order. A turn that slides beside one that doesn't is a
    /// turn: the one that doesn't slide holds the body's slide.
    pub fn badges(&self) -> Vec<Badge> {
        let mut out: Vec<Badge> = Vec::new();
        for (_, l) in &self.links {
            if !out.contains(&l.badge) {
                out.push(l.badge);
            }
        }
        if out.contains(&Badge::Turn) {
            out.retain(|&b| b != Badge::TurnSlide);
        }
        out
    }

    /// Any of its links set or changed by hand.
    pub fn edited(&self) -> bool {
        self.links.iter().any(|(_, l)| l.edited)
    }

    /// True when it joins body `body`.
    pub fn has(&self, body: u32) -> bool {
        self.a == body || self.b == body
    }
}

/// The order links are listed in, within a body pair and between pairs.
fn rank(b: Badge) -> u8 {
    match b {
        Badge::Turn | Badge::TurnSlide | Badge::Slide => 0,
        Badge::Gear | Badge::Chain => 1,
        Badge::Ratio => 2,
        Badge::Cam => 3,
        Badge::Rigid => 4,
        Badge::Removed => 5,
    }
}

/// Every pair of bodies the model's moving links join (and those a link was taken away between),
/// moving pairs first. Links inside one body (a pin folded into the frame, a lock) are left out.
pub fn body_links(c: &ConnView, bodies: &Bodies) -> Vec<BodyLink> {
    group(&bodies.links, |p| bodies.of_part(c, p), bodies.frame)
}

/// The bodies to show as part of another (each, the one it goes into): a body linked to one
/// other body only, by two links or more that each turn about one line (a pin through two beams
/// of it). Never the frame, nor a body whose other body is linked to it alone (the two would
/// vanish into each other).
fn pin_folds(shown: &[BodyLink], frame: Option<u32>) -> Vec<(u32, u32)> {
    let mut partners: HashMap<u32, Vec<usize>> = HashMap::new();
    for (i, bl) in shown.iter().enumerate() {
        partners.entry(bl.a).or_default().push(i);
        partners.entry(bl.b).or_default().push(i);
    }
    let mut out: Vec<(u32, u32)> = Vec::new();
    for (&x, idx) in &partners {
        let [i] = idx[..] else { continue };
        let bl = &shown[i];
        let y = if bl.a == x { bl.b } else { bl.a };
        let turns = bl.links.iter().all(|(_, l)| matches!(l.badge, Badge::Turn | Badge::TurnSlide));
        let axes: Vec<kb_connect::Line3> = bl.links.iter().filter_map(|(_, l)| l.axis).collect();
        let one_line = axes.len() == bl.links.len() && axes.iter().all(|l| l.same_as(&axes[0], 0.5));
        let y_has_others = Some(y) == frame || partners.get(&y).is_some_and(|v| v.len() > 1);
        if Some(x) != frame && bl.links.len() >= 2 && turns && one_line && y_has_others {
            out.push((x, y));
        }
    }
    // Into a body that isn't folded itself.
    let into: Vec<u32> = out.iter().map(|f| f.0).collect();
    out.retain(|f| !into.contains(&f.1));
    out.sort_unstable();
    out
}

/// Groups part links `all` by the bodies `body_of` puts their parts in.
fn group(all: &[(u32, Link)], body_of: impl Fn(u32) -> u32, frame: Option<u32>) -> Vec<BodyLink> {
    let mut at: HashMap<(u32, u32), usize> = HashMap::new();
    let mut out: Vec<BodyLink> = Vec::new();
    for (from, l) in all.iter().cloned() {
        let Some(&q) = l.partners.first() else { continue };
        let (x, y) = (body_of(from), body_of(q));
        if x == y || l.badge == Badge::Rigid {
            continue;
        }
        // The frame second; else the lower body first, so a pair reads the same each time.
        let (a, b) = if Some(x) == frame || (Some(y) != frame && y < x) { (y, x) } else { (x, y) };
        let k = *at.entry((a, b)).or_insert_with(|| {
            out.push(BodyLink { a, b, links: Vec::new() });
            out.len() - 1
        });
        out[k].links.push((from, l));
    }
    for bl in &mut out {
        bl.links.sort_by_key(|(_, l)| rank(l.badge));
    }
    out.sort_by_key(|bl| (rank(bl.badge()), bl.a, bl.b));
    out
}

/// The part each body is named by (a part the overrides name as the frame, else the one with the
/// most rigid links, Show body's root, else its first) and how many parts it has.
pub fn names(c: &ConnView, bodies: &Bodies) -> HashMap<u32, (u32, usize)> {
    let mut rigid: HashMap<u32, usize> = HashMap::new();
    for j in c.graph.joints.iter().filter(|j| matches!(j.kind, JointKind::Rigid)) {
        *rigid.entry(j.a).or_default() += 1;
        *rigid.entry(j.b).or_default() += 1;
    }
    let mut out: HashMap<u32, (u32, (bool, usize), usize)> = HashMap::new();
    for (p, &cl) in c.graph.cluster_of.iter().enumerate() {
        let p = p as u32;
        let e = out.entry(bodies.body(cl)).or_insert((p, (false, 0), 0));
        e.2 += 1;
        if bodies.folded.get(cl as usize).copied().unwrap_or(false) {
            continue;
        }
        let score = (c.graph.frame_parts.contains(&p), rigid.get(&p).copied().unwrap_or(0));
        if score > e.1 {
            (e.0, e.1) = (p, score);
        }
    }
    out.into_iter().map(|(b, (p, _, n))| (b, (p, n))).collect()
}

/// A body in words: *Frame*, else the part it is named by, with how many others are in it, and its
/// number (as Show body numbers it), which tells two copies of one assembly apart.
pub fn body_name(bodies: &Bodies, names: &HashMap<u32, (u32, usize)>, body: u32, name: &dyn Fn(u32) -> String) -> String {
    if Some(body) == bodies.frame {
        return "Frame".to_string();
    }
    match names.get(&body) {
        Some(&(p, n)) if n > 1 => format!("{} + {} #{body}", name(p), n - 1),
        Some(&(p, _)) => format!("{} #{body}", name(p)),
        None => format!("Body #{body}"),
    }
}

/// What is between the two bodies, in words: *Turns on Pin 3673*, *Gears mesh and Turns*.
pub fn kinds(c: &ConnView, bodies: &Bodies, bl: &BodyLink, name: &dyn Fn(u32) -> String) -> String {
    let words: Vec<&str> = bl.badges().into_iter().map(links::badge_label).collect();
    let mut text = words.join(" and ");
    // The pin it turns on, when the joint is made through a pin folded into one of the bodies.
    let pin = bl
        .links
        .iter()
        .filter(|(_, l)| matches!(l.badge, Badge::Turn | Badge::TurnSlide))
        .find_map(|(from, l)| [*from, l.partners[0]].into_iter().find(|&p| bodies.in_pin(c, p)));
    if let Some(p) = pin {
        text.push_str(&format!(" on {}", name(p)));
    }
    text
}

// --- Changing what is between two bodies (plan body-joints, step B2). A choice made on a body
// pair becomes overrides on the part pairs underneath, so the file keeps its part lines.

/// The joints of a body link (on, or taken away), each as its two parts and its line.
pub fn joint_pairs(bl: &BodyLink) -> Vec<(u32, u32, Option<kb_connect::Line3>)> {
    bl.links
        .iter()
        .filter_map(|(from, l)| match l.target {
            links::Target::Joint(q) => Some((*from, q, l.axis)),
            _ => None,
        })
        .collect()
}

/// The gear meshes of a body link (on, or turned off), as their (part, feature) pairs.
pub fn mesh_pairs(bl: &BodyLink) -> Vec<((u32, u32), (u32, u32))> {
    bl.links
        .iter()
        .filter_map(|(_, l)| match l.target {
            links::Target::Mesh(a, b) => Some((a, b)),
            _ => None,
        })
        .collect()
}

/// The kind its joints have now: the first joint's (`None` when it has no joint).
pub fn joint_kind(bl: &BodyLink) -> Option<crate::joint_ui::Kind> {
    use crate::joint_ui::Kind;
    bl.links.iter().find(|(_, l)| matches!(l.target, links::Target::Joint(_))).map(|(_, l)| match l.badge {
        Badge::Slide => Kind::Slide,
        Badge::TurnSlide => Kind::TurnSlide,
        Badge::Removed => Kind::None,
        Badge::Rigid => Kind::Rigid,
        _ => Kind::Turn,
    })
}

/// Every joint of `bl` set to `kind` (two pins: both turn, or both are cut). A pair whose found
/// kind (`found`) is `kind` loses its override instead: back to found. As the part editor writes
/// it, the line is left to what was found when that has one, else it is the link's own, else
/// `line` gives one (the first line both parts share).
pub fn with_kind(
    ov: &kb_connect::Overrides,
    bl: &BodyLink,
    kind: crate::joint_ui::Kind,
    found: &dyn Fn(u32, u32) -> crate::joint_ui::Kind,
    line: &dyn Fn(u32, u32) -> Option<kb_connect::Line3>,
) -> kb_connect::Overrides {
    let mut out = ov.clone();
    for (p, q, axis) in joint_pairs(bl) {
        let was = found(p, q);
        let own = (kind.has_axis() && !was.has_axis()).then(|| axis.or_else(|| line(p, q))).flatten();
        let set = (was != kind).then(|| kind.forced(own));
        out = kb_sim::connect_to::with_joint(&out, p, q, set);
    }
    out
}

/// Every gear mesh of `bl` on or off. On drops the override that turned it off (back to found);
/// off adds one.
pub fn with_meshes(ov: &kb_connect::Overrides, bl: &BodyLink, on: bool) -> kb_connect::Overrides {
    let mut out = ov.clone();
    for (a, b) in mesh_pairs(bl) {
        out.meshes.retain(|o| !((o.a, o.b) == (a, b) || (o.a, o.b) == (b, a)));
        if !on {
            out.meshes.push(kb_connect::MeshOverride { a, b, on: false });
        }
    }
    out
}

/// `bl` back to what the app found: no override left on its joints, meshes or cams.
pub fn reset(ov: &kb_connect::Overrides, bl: &BodyLink) -> kb_connect::Overrides {
    let mut out = ov.clone();
    let same = |x: (u32, u32), y: (u32, u32)| x == y || x == (y.1, y.0);
    let joints = joint_pairs(bl);
    out.joints.retain(|j| !joints.iter().any(|&(p, q, _)| same((j.a, j.b), (p, q))));
    let meshes = mesh_pairs(bl);
    out.meshes.retain(|o| !meshes.iter().any(|&(a, b)| (o.a, o.b) == (a, b) || (o.a, o.b) == (b, a)));
    for (_, l) in &bl.links {
        if let links::Target::Cam(a, b) = l.target {
            out.cams_off.retain(|&x| x != (a, b));
        }
    }
    out
}

/// What the app found for joint `p`–`q`, whatever an override made of it (`None`: no joint).
pub fn found_kind(c: &ConnView, p: u32, q: u32) -> Option<JointKind> {
    let pair = |a: u32, b: u32| (a, b) == (p, q) || (a, b) == (q, p);
    match c.graph.joints.iter().find(|j| pair(j.a, j.b)) {
        Some(j) => match j.source {
            kb_connect::JointSource::Forced { inferred } => inferred,
            kb_connect::JointSource::Inferred => Some(j.kind),
        },
        None => c.graph.removed.iter().find(|r| pair(r.0, r.1)).and_then(|r| r.2),
    }
}

/// The part pairs where bodies `a` and `b` meet: those with a contact between them, else the two
/// parts nearest each other.
/// A pin in a slot between bodies `a` and `b` ([`kb_connect::ForcedJoint::Slot`]): the pin (or
/// axle: a slim part with male round or axle connectors and no studs or pin holes) of either body nearest the other body that does not already sit in it, the part of the
/// other body it is nearest, and the pin's line. Returns (slotted part, pin part, line).
pub fn slot_pin(c: &ConnView, bodies: &Bodies, a: u32, b: u32) -> Option<(u32, u32, kb_connect::Line3)> {
    use kb_partdata::{ConnKind, Gender};
    let side = |p: u32| bodies.of_part(c, p);
    let members = |body: u32| -> Vec<u32> { (0..c.graph.cluster_of.len() as u32).filter(|&p| side(p) == body).collect() };
    // Each part's box in model space.
    let boxes = |ps: &[u32]| -> Vec<(u32, glam::DVec3, glam::DVec3)> {
        ps.iter()
            .filter_map(|&p| {
                let part = &c.parts[p as usize];
                let (lo, hi) = part.bounds?;
                let (mut a, mut b) = (glam::DVec3::INFINITY, glam::DVec3::NEG_INFINITY);
                for k in 0..8 {
                    let corner = glam::DVec3::new(
                        if k & 1 == 0 { lo.x } else { hi.x },
                        if k & 2 == 0 { lo.y } else { hi.y },
                        if k & 4 == 0 { lo.z } else { hi.z },
                    );
                    let w = part.xform.transform_point3(corner);
                    (a, b) = (a.min(w), b.max(w));
                }
                Some((p, a, b))
            })
            .collect()
    };
    let mut best: Option<(f64, u32, u32, kb_connect::Line3)> = None;
    for (pins, other) in [(a, b), (b, a)] {
        let theirs = members(other);
        let their_boxes = boxes(&theirs);
        for p in members(pins) {
            // Already in a part of the other body: that is a joint, not a pin to rest on.
            let held =
                c.graph.contacts.iter().any(|k| (k.male == p && theirs.contains(&k.female)) || (k.female == p && theirs.contains(&k.male)));
            if held {
                continue;
            }
            let part = &c.parts[p as usize];
            // A pin or an axle: male round or axle connectors, and no studs or holes a pin fits
            // (a brick's make it no pin), no gear or other feature but its round outside, and slim: within a pin's reach of
            // its axis, as the mechanism tells a still pin.
            let pin_like = !part.data.conns.is_empty()
                && part.data.features.iter().all(|f| matches!(f, kb_partdata::FeatureR::Roller { .. }))
                && part.data.conns.iter().any(|k| matches!(&k.kind, ConnKind::Cyl { gender: Gender::Male, .. }))
                && part.data.conns.iter().all(|k| match &k.kind {
                    ConnKind::Cyl { gender: Gender::Male, .. } => true,
                    // A pin's hollow middle, not a hole a pin fits.
                    ConnKind::Cyl { gender: Gender::Female, sections, .. } => sections.iter().all(|s| s.radius < 5.5),
                    _ => false,
                });
            if !pin_like {
                continue;
            }
            for k in &part.data.conns {
                let ConnKind::Cyl { gender: Gender::Male, sections, .. } = &k.kind else { continue };
                let slim = part.bounds.is_some_and(|(lo, hi)| {
                    (0..8).all(|i| {
                        let corner = glam::DVec3::new(
                            if i & 1 == 0 { lo.x } else { hi.x },
                            if i & 2 == 0 { lo.y } else { hi.y },
                            if i & 4 == 0 { lo.z } else { hi.z },
                        );
                        (corner - k.origin).reject_from(k.axis).length() <= PIN_REACH
                    })
                });
                if !slim {
                    continue;
                }
                let len: f64 = sections.iter().map(|s| s.length).sum();
                let dir = (part.xform.matrix3 * k.axis).normalize_or_zero();
                let start = part.xform.transform_point3(k.origin);
                let mid = start + dir * (len * 0.5);
                for &(q, lo, hi) in &their_boxes {
                    let d = mid.distance(mid.clamp(lo, hi));
                    if best.is_none_or(|b| d < b.0) {
                        best = Some((d, q, p, kb_connect::Line3 { point: start, dir }));
                    }
                }
            }
        }
    }
    best.map(|(_, q, p, l)| (q, p, l))
}

pub fn interface(c: &ConnView, bodies: &Bodies, a: u32, b: u32) -> Vec<(u32, u32)> {
    let side = |p: u32| bodies.of_part(c, p);
    let mut out: Vec<(u32, u32)> = Vec::new();
    for k in &c.graph.contacts {
        let (x, y) = (k.male, k.female);
        let pair = match (side(x), side(y)) {
            (sx, sy) if sx == a && sy == b => (x, y),
            (sx, sy) if sx == b && sy == a => (y, x),
            _ => continue,
        };
        if !out.contains(&pair) {
            out.push(pair);
        }
    }
    if out.is_empty() {
        let members = |body: u32| -> Vec<u32> { (0..c.graph.cluster_of.len() as u32).filter(|&p| side(p) == body).take(300).collect() };
        let (pa, pb) = (members(a), members(b));
        let near = pa.iter().flat_map(|&p| pb.iter().map(move |&q| (p, q))).min_by(|x, y| {
            let d = |(p, q): (u32, u32)| links::centre(c, p).distance_squared(links::centre(c, q));
            d(*x).total_cmp(&d(*y))
        });
        out.extend(near);
    }
    out
}

/// The line a rack of body `a` or `b` runs along (model space, through the rack's middle), the
/// first found: what a slide between them should follow when one of them carries a rack, as a saw
/// blade's frame does on its gear. The part editor's candidate lines (holes, studs) run across it.
pub fn rack_line(c: &ConnView, bodies: &Bodies, a: u32, b: u32) -> Option<kb_connect::Line3> {
    // A rack meshing with a gear first: its row's pitch line.
    let on = |p: u32| [a, b].contains(&bodies.of_part(c, p));
    if let Some(r) = c.graph.racks.iter().find(|r| on(r.racks[0].0)) {
        return Some(r.line);
    }
    (0..c.parts.len() as u32).filter(|&p| on(p)).find_map(|p| {
        let part = &c.parts[p as usize];
        part.data.features.iter().find_map(|f| match f {
            kb_partdata::FeatureR::Rack { center, dir, .. } => {
                let dir = (part.xform.matrix3 * *dir).normalize_or_zero();
                (dir != glam::DVec3::ZERO).then(|| kb_connect::Line3 { point: part.xform.transform_point3(*center), dir })
            }
            _ => None,
        })
    })
}

/// The link the app suggests between bodies `a` and `b`, with no link between them yet: the best
/// [`kb_sim::connect_to::propose`] over the part pairs where they meet (a shared connector line
/// first, then gears in mesh range, then parts touching). The part pair it is made on, the
/// proposal and why.
pub fn suggest(c: &ConnView, bodies: &Bodies, a: u32, b: u32) -> Option<(u32, u32, kb_sim::connect_to::Proposal, String)> {
    interface(c, bodies, a, b)
        .into_iter()
        .filter_map(|(p, q)| kb_sim::connect_to::propose(c, p, q).map(|(prop, basis, why)| (basis, p, q, prop, why)))
        .min_by_key(|x| x.0)
        .map(|(_, p, q, prop, why)| (p, q, prop, why))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::links::Target;
    use glam::DVec3;

    fn link(badge: Badge, partner: u32) -> Link {
        Link { target: Target::Joint(partner), badge, partners: vec![partner], at: DVec3::ZERO, axis: None, edited: false }
    }

    #[test]
    fn a_still_pin_is_part_of_the_body_it_moves_with() {
        // 0 the frame, 1 a pin in it, 2 a still part on that pin, 3 a beam on the pin.
        let parent = |b: u32| match b {
            1 => Some(0),
            2 => Some(1),
            3 => Some(1),
            _ => None,
        };
        let bodies = Bodies::fold(4, &[1, 2], parent);
        assert_eq!((0..4).map(|b| bodies.body(b)).collect::<Vec<_>>(), vec![0, 0, 0, 3], "the beam keeps its own body");
    }

    #[test]
    fn links_between_two_bodies_are_one_pair_and_links_inside_one_go() {
        // Parts 0 and 1 are the frame (body 0); 2 a pin folded into it; 3 and 4 a beam (body 3).
        let body = |p: u32| match p {
            0..=2 => 0,
            _ => 3,
        };
        let all = vec![
            (2, link(Badge::Turn, 0)),    // the pin in the frame: inside one body
            (2, link(Badge::Turn, 3)),    // the beam on the pin
            (1, link(Badge::Removed, 4)), // a link taken away
            (4, link(Badge::Gear, 0)),    // a mesh between them
            (3, link(Badge::Rigid, 4)),   // rigid: never listed
        ];
        let g = group(&all, body, Some(0));
        assert_eq!(g.len(), 1, "{g:?}");
        assert_eq!((g[0].a, g[0].b), (3, 0), "the frame second");
        assert_eq!(g[0].badges(), vec![Badge::Turn, Badge::Gear, Badge::Removed], "moving first, taken away last");
        assert_eq!(g[0].first().0, 2, "a click opens the turn");
    }

    fn turn(partner: u32, line: kb_connect::Line3) -> Link {
        Link { axis: Some(line), ..link(Badge::Turn, partner) }
    }

    #[test]
    fn a_pin_held_at_both_ends_by_one_body_is_part_of_it() {
        let z = kb_connect::Line3 { point: DVec3::ZERO, dir: DVec3::Z };
        let x = kb_connect::Line3 { point: DVec3::ZERO, dir: DVec3::X };
        // Body 5 a pin through two beams (1, 2) of the frame (0); body 6 a beam turning on it and on
        // the frame (a real joint); body 7 a part held at two places on two lines (a lock, not a pin).
        let body = |p: u32| match p {
            0..=2 => 0,
            p => p,
        };
        let all = vec![(5, turn(1, z)), (5, turn(2, z)), (6, turn(0, z)), (7, turn(1, z)), (7, turn(2, x))];
        let g = group(&all, body, Some(0));
        assert_eq!(pin_folds(&g, Some(0)), vec![(5, 0)]);
        // A part held once is a wheel on its axle, not a pin.
        assert!(pin_folds(&group(&[(6, turn(0, z))], body, Some(0)), Some(0)).is_empty());
    }

    /// A beam on two pins of the frame (pairs 5–1 and 5–2, each about its line) that also meshes.
    fn hinge_and_gear() -> BodyLink {
        let z = kb_connect::Line3 { point: DVec3::ZERO, dir: DVec3::Z };
        let mesh = Link { target: Target::Mesh((5, 0), (1, 0)), ..link(Badge::Gear, 1) };
        BodyLink { a: 5, b: 0, links: vec![(5, turn(1, z)), (5, turn(2, z)), (5, mesh)] }
    }

    #[test]
    fn a_kind_chosen_for_two_bodies_goes_on_every_joint_between_them() {
        use crate::joint_ui::Kind;
        use kb_connect::{ForcedJoint, JointOverride, Overrides};
        let bl = hinge_and_gear();
        assert_eq!(joint_kind(&bl), Some(Kind::Turn));
        let z = kb_connect::Line3 { point: DVec3::ZERO, dir: DVec3::Z };
        let other = JointOverride { a: 8, b: 9, kind: ForcedJoint::Rigid };
        let ov = Overrides { joints: vec![other], ..Default::default() };
        let found = |_: u32, _: u32| Kind::Turn;
        let none = |_: u32, _: u32| None;
        let slid = with_kind(&ov, &bl, Kind::Slide, &found, &none);
        assert_eq!(
            slid.joints,
            vec![
                other,
                JointOverride { a: 5, b: 1, kind: ForcedJoint::Slide(None) },
                JointOverride { a: 5, b: 2, kind: ForcedJoint::Slide(None) }
            ],
            "about the found line; other overrides kept"
        );
        let loose = |_: u32, _: u32| Kind::None;
        assert_eq!(
            with_kind(&ov, &bl, Kind::Turn, &loose, &none).joints[1].kind,
            ForcedJoint::Turn(Some(z)),
            "nothing found: the link's own line"
        );
        assert_eq!(with_kind(&slid, &bl, Kind::Turn, &found, &none).joints, vec![other], "the found kind again: back to found");
        let cut = with_kind(&slid, &bl, Kind::None, &found, &none);
        assert!(cut.joints[1..].iter().all(|j| j.kind == ForcedJoint::None), "{:?}", cut.joints);
        assert_eq!(cut.joints.len(), 3, "one override per pair, replaced");

        let off = with_meshes(&cut, &bl, false);
        assert_eq!(off.meshes, vec![kb_connect::MeshOverride { a: (5, 0), b: (1, 0), on: false }]);
        assert!(with_meshes(&off, &bl, true).meshes.is_empty(), "back on: back to found");

        let back = reset(&off, &bl);
        assert_eq!(back.joints, vec![other], "only this pair's overrides go");
        assert!(back.meshes.is_empty());
    }

    #[test]
    fn pairs_are_listed_moving_first_and_the_same_way_round() {
        let body = |p: u32| p;
        let all = vec![(5, link(Badge::Removed, 1)), (4, link(Badge::Gear, 2)), (3, link(Badge::Turn, 1))];
        let g = group(&all, body, None);
        let pairs: Vec<(u32, u32, Badge)> = g.iter().map(|bl| (bl.a, bl.b, bl.badge())).collect();
        assert_eq!(pairs, vec![(1, 3, Badge::Turn), (2, 4, Badge::Gear), (1, 5, Badge::Removed)]);
    }
}
