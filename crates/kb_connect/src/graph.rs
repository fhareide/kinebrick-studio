//! Joints per part pair, rigid clusters, and the graph queries (S04 §4–§5, §9).

use crate::BuildStats;
use crate::gears::GearMesh;
use crate::matching::{Contact, ContactKind};
use crate::overrides::{JointOverride, OverrideRef};
use glam::DVec3;
use std::collections::{BTreeMap, HashMap};

/// An infinite line (point + unit direction).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Line3 {
    pub point: DVec3,
    pub dir: DVec3,
}

impl Line3 {
    /// Same line within 1° and `dist` LDU.
    pub fn same_as(&self, o: &Line3, dist: f64) -> bool {
        self.dir.dot(o.dir).abs() > 0.999_847_7 && (o.point - self.point).reject_from(self.dir).length() < dist
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum JointKind {
    Rigid,
    /// Rotation about a line. `friction`: friction pins/axles resist rotation. `slides`: every
    /// contact is an axle in a round hole, so the pair could also slide along the line.
    Revolute {
        axis: Line3,
        friction: bool,
        slides: bool,
    },
    /// Translation along `axis.dir` only: a part guided by two or more parallel axles turning in
    /// its round holes (`axis` is one of the guides).
    Prismatic {
        axis: Line3,
    },
}

/// The one male connector a joint's contacts hold: (part, connector index, its own axis).
type Axle = (u32, u32, Line3);

/// One motion a contact (or a chain of them) allows between two parts or clusters.
#[derive(Debug, Clone, Copy)]
enum Allowed {
    /// Rotation about a line; `slides`: also translation along it. `axle`: the one male
    /// connector (part, connector index) every contact behind it holds, with that connector's own
    /// axis. `holes`: the female connectors' line, which `line` may have replaced by the axle's.
    Turn { line: Line3, holes: Line3, axle: Option<Axle>, slides: bool, friction: bool },
    /// Translation only, along `axis.dir`.
    Slide { axis: Line3 },
}

/// The relative freedom left by several allowed motions between the same two bodies.
fn combine(all: &[Allowed]) -> JointKind {
    let turns: Vec<(Line3, Option<Axle>, bool, bool, Line3)> = all
        .iter()
        .filter_map(|a| match *a {
            Allowed::Turn { line, holes, axle, slides, friction } => Some((line, axle, slides, friction, holes)),
            Allowed::Slide { .. } => None,
        })
        .collect();
    let has_slide = all.iter().any(|a| matches!(a, Allowed::Slide { .. }));
    let lines: Vec<Line3> = turns.iter().map(|t| t.0).collect();
    let revolute = |axis: Line3| JointKind::Revolute { axis, friction: turns.iter().any(|t| t.3), slides: turns.iter().all(|t| t.2) };
    // The one male connector every contact holds, if there is one.
    let one_axle = match turns.first() {
        Some((_, Some((part, conn, axle)), ..)) if turns.iter().all(|t| t.1.is_some_and(|(p, c, _)| (p, c) == (*part, *conn))) => {
            Some(*axle)
        }
        _ => None,
    };
    if !has_slide && !lines.is_empty() && colinear(&lines) {
        // An axle in round holes turns about its own axis even when the holes agree: its other
        // bearings, on other bodies, may be placed a little apart from these, and only the axle's
        // line is one they all share. Pins keep the holes' line (see below).
        return match one_axle {
            Some(axle) if turns.iter().all(|t| t.2) => revolute(axle),
            _ => revolute(lines[0]),
        };
    }
    // Two axles (an axle joiner between them) each turn about their own line; when those lines are
    // a little apart but their holes share one, the pair turns about the holes' line.
    let holes: Vec<Line3> = turns.iter().map(|t| t.4).collect();
    if !has_slide && !holes.is_empty() && colinear(&holes) {
        return revolute(holes[0]);
    }
    // One straight axle in bearings placed a little tilted or apart (each holds it within the
    // contact tolerance): it turns about its own axis, though the holes' lines disagree. Only
    // then: elsewhere the holes' lines stay the axis, since in a linkage the holes are usually
    // the consistent set and the pins the ones placed a little off.
    if !has_slide && let Some(axle) = one_axle {
        return revolute(axle);
    }
    // Parallel guides that all let the part slide leave a straight slide along them.
    let guide = match all[0] {
        Allowed::Turn { line, .. } | Allowed::Slide { axis: line } => line,
    };
    let parallel = |l: &Line3| l.dir.dot(guide.dir).abs() > 0.999_847_7;
    let slide_ok = all.iter().all(|a| match a {
        Allowed::Turn { line, slides, .. } => *slides && parallel(line),
        Allowed::Slide { axis } => parallel(axis),
    });
    if slide_ok { JointKind::Prismatic { axis: guide } } else { JointKind::Rigid }
}

/// The relative motion left between two parts by all their contacts.
#[derive(Debug, Clone, PartialEq)]
pub struct Joint {
    pub a: u32,
    pub b: u32,
    pub kind: JointKind,
    /// Indices into [`ConnectivityGraph::contacts`].
    pub contacts: Vec<u32>,
    pub source: JointSource,
}

/// Where a joint's kind comes from.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum JointSource {
    /// Inferred from the contacts (or a rider's carrier).
    Inferred,
    /// Forced by an override; `inferred` is what was found without it (`None`: no joint).
    Forced { inferred: Option<JointKind> },
}

pub type ClusterId = u32;

/// Parts that move as one rigid body.
#[derive(Debug, Clone, PartialEq)]
pub struct Cluster {
    pub parts: Vec<u32>,
}

#[derive(Debug, Clone, Default)]
pub struct ConnectivityGraph {
    pub contacts: Vec<Contact>,
    pub joints: Vec<Joint>,
    pub clusters: Vec<Cluster>,
    /// Cluster of each part (parts without connections get a cluster of their own).
    pub cluster_of: Vec<ClusterId>,
    pub meshes: Vec<GearMesh>,
    /// Spur gears on racks (found at rest; the gear may roll off the teeth as it moves).
    pub racks: Vec<crate::RackMesh>,
    /// Rollers held between two faces of another body (scotch yokes).
    pub channels: Vec<crate::Channel>,
    /// Chain and tread loops (and open runs) made of placed links.
    pub conveyors: Vec<crate::Conveyor>,
    /// Bodies held between faces of another body on two opposite sides.
    pub guides: Vec<crate::Guide>,
    /// Balls seated in sockets (spherical joints: they hold, and turn any way; see
    /// `crate::balls`). Not in `contacts` or `joints`: a constant-velocity one drives through a
    /// [`crate::MeshKind::Cv`] mesh.
    pub balls: Vec<crate::BallJoint>,
    pub stats: BuildStats,
    /// The joint between each pair of clusters that touch (never rigid), from their direct joints.
    pub relations: Vec<(ClusterId, ClusterId, JointKind)>,
    /// Merges made by "rigid through intermediates": (a part of each side, the axes that disagree).
    pub implied: Vec<(u32, u32, Vec<Line3>)>,
    /// Pairs an override disconnected: (a, b, the joint that was inferred, if any).
    pub removed: Vec<(u32, u32, Option<JointKind>)>,
    /// The frame, when overrides name it (the ground parts' clusters, merged).
    pub ground: Option<ClusterId>,
    /// The parts overrides name as the frame.
    pub frame_parts: Vec<u32>,
    /// Overrides that could not be applied, with why.
    pub override_problems: Vec<crate::OverrideProblem>,
    /// The floor the model stands on, when its overrides say so (`FLOOR`) and it has wheels.
    pub floor: Option<crate::FloorSpec>,
    /// The loose groups the overrides say rest on the model (`REST`), with the model's discs.
    pub rest: Option<crate::RestSpec>,
    /// The parts the overrides name as pushed by a cam (`CAM a=… b=…`: each `b`): one that
    /// slides on its guides does so freely, for the cam to push.
    pub cam_followers: Vec<u32>,
}

fn find(p: &mut [u32], mut x: u32) -> u32 {
    while p[x as usize] != x {
        p[x as usize] = p[p[x as usize] as usize];
        x = p[x as usize];
    }
    x
}

fn union(p: &mut [u32], a: u32, b: u32) -> bool {
    let (ra, rb) = (find(p, a), find(p, b));
    if ra == rb {
        return false;
    }
    p[ra.max(rb) as usize] = ra.min(rb);
    true
}

/// True if all lines are the same line.
fn colinear(lines: &[Line3]) -> bool {
    lines.windows(2).all(|w| w[0].same_as(&w[1], 0.5)) && lines.iter().all(|l| l.same_as(&lines[0], 0.5))
}

/// How far apart (LDU, along the axle) a part fixed on an axle may end from the face of a round
/// hole it holds.
const CLAMP_TOL: f64 = 1.0;

/// An axle in a round hole that also holds parts fixed on it flush against both faces of the hole
/// (a bush each side of a connector) turns in the hole but cannot slide: the hole pushes the axle
/// along. One side only stays free: it only stops one way.
fn clamp_holes(contacts: &mut [Contact]) {
    let clamped: Vec<usize> = (0..contacts.len())
        .filter(|&i| {
            let c = &contacts[i];
            if c.kind == ContactKind::Locked || !c.slides {
                return false;
            }
            let (f0, f1) = c.female_range;
            // Each fixed part's ends along this hole's line, from its point.
            let ends =
                contacts.iter().filter(|k| k.male == c.male && k.female != c.female && k.kind == ContactKind::Locked).filter_map(|k| {
                    let along = k.dir.dot(c.dir);
                    let off = k.point - c.point;
                    if along.abs() < 0.999 || off.reject_from(c.dir).length() > 1.0 {
                        return None;
                    }
                    let s = off.dot(c.dir);
                    let (r0, r1) = if along > 0.0 { k.female_range } else { (-k.female_range.1, -k.female_range.0) };
                    Some((s + r0, s + r1))
                });
            let (mut below, mut above) = (false, false);
            for (lo, hi) in ends {
                below |= (hi - f0).abs() <= CLAMP_TOL;
                above |= (lo - f1).abs() <= CLAMP_TOL;
            }
            below && above
        })
        .collect();
    for i in clamped {
        contacts[i].slides = false;
    }
}

/// Joints, clusters and relations from the contacts. `forced` replaces (or adds, or removes) the
/// joint of a part pair before anything is clustered; `ground` parts are merged into one frame.
/// `bearings`: part pairs that turn about a line with no contact between them (a ring held only
/// by the gears inside it, see `gears::ring_bearings`).
pub(crate) fn assemble(
    part_count: usize,
    contacts: Vec<Contact>,
    riders: &[(u32, u32)],
    bearings: &[(u32, u32, Line3)],
    forced: &[JointOverride],
    ground: &[u32],
) -> ConnectivityGraph {
    let mut contacts = contacts;
    clamp_holes(&mut contacts);
    // Joints: all contacts between a pair of parts decide its relative freedom.
    let mut by_pair: HashMap<(u32, u32), Vec<u32>> = HashMap::new();
    for (i, c) in contacts.iter().enumerate() {
        let key = (c.male.min(c.female), c.male.max(c.female));
        by_pair.entry(key).or_default().push(i as u32);
    }
    let mut pairs: Vec<_> = by_pair.into_iter().collect();
    pairs.sort_by_key(|(k, _)| *k);
    let mut joints = Vec::with_capacity(pairs.len());
    for ((a, b), ids) in pairs {
        let cs: Vec<&Contact> = ids.iter().map(|&i| &contacts[i as usize]).collect();
        let kind = if cs.iter().any(|c| c.kind == ContactKind::Locked) {
            JointKind::Rigid
        } else {
            // Two non-coaxial rotation axes between the same parts lock them together, unless
            // they are parallel axles the part can slide along.
            let allowed: Vec<Allowed> = cs
                .iter()
                .map(|c| match c.kind {
                    ContactKind::Slide => Allowed::Slide { axis: Line3 { point: c.point, dir: c.dir } },
                    _ => Allowed::Turn {
                        line: Line3 { point: c.point, dir: c.dir },
                        holes: Line3 { point: c.point, dir: c.dir },
                        axle: Some((c.male, c.male_ci, c.axle)),
                        slides: c.slides,
                        friction: c.friction,
                    },
                })
                .collect();
            combine(&allowed)
        };
        joints.push(Joint { a, b, kind, contacts: ids, source: JointSource::Inferred });
    }

    // Pieces of split assemblies that touch nothing ride with their carrier piece.
    let mut touched = vec![false; part_count];
    for c in &contacts {
        touched[c.male as usize] = true;
        touched[c.female as usize] = true;
    }
    for &(piece, carrier) in riders {
        if !touched[piece as usize] && piece != carrier {
            touched[piece as usize] = true; // one carrier per piece
            joints.push(Joint {
                a: piece.min(carrier),
                b: piece.max(carrier),
                kind: JointKind::Rigid,
                contacts: Vec::new(),
                source: JointSource::Inferred,
            });
        }
    }

    for &(a, b, axis) in bearings {
        let (a, b) = (a.min(b), a.max(b));
        if a != b && !joints.iter().any(|j| (j.a, j.b) == (a, b)) {
            let kind = JointKind::Revolute { axis, friction: false, slides: false };
            joints.push(Joint { a, b, kind, contacts: Vec::new(), source: JointSource::Inferred });
        }
    }

    // Overrides replace the pair's joint (keeping its contacts, for the inspector).
    let mut removed = Vec::new();
    let mut problems = Vec::new();
    for (oi, o) in forced.iter().enumerate() {
        let (a, b) = (o.a.min(o.b), o.a.max(o.b));
        if a == b || b as usize >= part_count {
            problems.push((OverrideRef::Joint(oi), "not two parts of the model".to_string()));
            continue;
        }
        let at = joints.iter().position(|j| (j.a, j.b) == (a, b));
        let inferred = at.map(|i| joints[i].kind);
        match o.kind.joint_kind(inferred) {
            Ok(Some(kind)) => {
                let contacts = at.map(|i| joints.remove(i).contacts).unwrap_or_default();
                joints.push(Joint { a, b, kind, contacts, source: JointSource::Forced { inferred } });
            }
            Ok(None) => {
                if let Some(i) = at {
                    joints.remove(i);
                }
                removed.push((a, b, inferred));
            }
            Err(e) => problems.push((OverrideRef::Joint(oi), e.to_string())),
        }
    }

    // Rigid clusters, then "rigid through intermediates": a beam held to a frame by two pins
    // (each pin turning in both) cannot move, although no single joint is rigid.
    let mut uf: Vec<u32> = (0..part_count as u32).collect();
    let mut implied = Vec::new();
    for j in &joints {
        if j.kind == JointKind::Rigid {
            union(&mut uf, j.a, j.b);
        }
    }
    // The frame named by overrides is one body.
    let ground: Vec<u32> = ground.iter().copied().filter(|&p| (p as usize) < part_count).collect();
    for w in ground.windows(2) {
        union(&mut uf, w[0], w[1]);
    }
    // Pairs forced to move: rigidity implied through intermediates does not merge them.
    let forced_free: Vec<(u32, u32)> = joints
        .iter()
        .filter(|j| matches!(j.source, JointSource::Forced { .. }) && j.kind != JointKind::Rigid)
        .map(|j| (j.a, j.b))
        .collect();
    // Ordered maps below: `combine` reads its list in order and "the same line" is not transitive,
    // so the order the implied axes arrive in decides whether two bodies lock.
    let direct = |uf: &mut Vec<u32>| {
        let mut out: BTreeMap<(u32, u32), Vec<Allowed>> = BTreeMap::new();
        for j in &joints {
            let allowed = match j.kind {
                JointKind::Rigid => continue,
                JointKind::Revolute { axis, slides, friction } => {
                    // The one axle all of the joint's contacts hold, if there is one (a forced
                    // joint turns about its own axis).
                    let male = |i: &u32| (contacts[*i as usize].male, contacts[*i as usize].male_ci);
                    let axle = j.contacts.first().filter(|f| j.contacts.iter().all(|i| male(i) == male(f))).map(|&f| {
                        let c = &contacts[f as usize];
                        (c.male, c.male_ci, c.axle)
                    });
                    let forced = matches!(j.source, JointSource::Forced { .. });
                    let axle = if forced { None } else { axle };
                    let holes = match j.contacts.first() {
                        Some(&f) if !forced => Line3 { point: contacts[f as usize].point, dir: contacts[f as usize].dir },
                        _ => axis,
                    };
                    Allowed::Turn { line: axis, holes, axle, slides, friction }
                }
                JointKind::Prismatic { axis } => Allowed::Slide { axis },
            };
            let (ca, cb) = (find(uf, j.a), find(uf, j.b));
            if ca != cb {
                out.entry((ca.min(cb), ca.max(cb))).or_default().push(allowed);
            }
        }
        out
    };
    loop {
        let mut relations = direct(&mut uf);
        // Implied axes through an intermediate cluster that turns about one line in both.
        let mut around: BTreeMap<u32, Vec<(u32, Line3, bool)>> = BTreeMap::new();
        for (&(a, b), all) in &relations {
            for al in all {
                if let Allowed::Turn { line, slides, .. } = *al {
                    around.entry(a).or_default().push((b, line, slides));
                    around.entry(b).or_default().push((a, line, slides));
                }
            }
        }
        for links in around.values() {
            if links.len() > 16 {
                continue; // a frame with many pins is not a passive intermediate
            }
            for i in 0..links.len() {
                for k in i + 1..links.len() {
                    let ((x, lx, sx), (y, ly, sy)) = (links[i], links[k]);
                    if x != y && lx.same_as(&ly, 0.5) {
                        let implied = Allowed::Turn { line: lx, holes: lx, axle: None, slides: sx || sy, friction: false };
                        relations.entry((x.min(y), x.max(y))).or_default().push(implied);
                    }
                }
            }
        }
        let mut changed = false;
        let keys: Vec<_> = relations.keys().copied().collect();
        for (x, y) in keys {
            let all = &relations[&(x, y)];
            let user_says_moves = forced_free.iter().any(|&(a, b)| {
                let (ra, rb) = (find(&mut uf, a), find(&mut uf, b));
                (ra, rb) == (x, y) || (rb, ra) == (x, y)
            });
            if !user_says_moves && combine(all) == JointKind::Rigid && union(&mut uf, x, y) {
                let lines = all
                    .iter()
                    .map(|a| match *a {
                        Allowed::Turn { line, .. } | Allowed::Slide { axis: line } => line,
                    })
                    .collect();
                implied.push((x, y, lines));
                changed = true;
            }
        }
        if !changed {
            break;
        }
    }
    let mut index: HashMap<u32, ClusterId> = HashMap::new();
    let mut clusters: Vec<Cluster> = Vec::new();
    let mut cluster_of = vec![0; part_count];
    for p in 0..part_count as u32 {
        let r = find(&mut uf, p);
        let id = *index.entry(r).or_insert_with(|| {
            clusters.push(Cluster { parts: Vec::new() });
            clusters.len() as ClusterId - 1
        });
        clusters[id as usize].parts.push(p);
        cluster_of[p as usize] = id;
    }
    let mut relations: Vec<(ClusterId, ClusterId, JointKind)> = direct(&mut uf)
        .into_iter()
        .filter_map(|((x, y), all)| {
            let kind = combine(&all);
            (kind != JointKind::Rigid).then(|| (cluster_of[x as usize], cluster_of[y as usize], kind))
        })
        .map(|(a, b, k)| (a.min(b), a.max(b), k))
        .collect();
    // A forced joint is the relation between its bodies, whatever else joins them.
    for j in joints.iter().filter(|j| matches!(j.source, JointSource::Forced { .. }) && j.kind != JointKind::Rigid) {
        let (x, y) = (cluster_of[j.a as usize], cluster_of[j.b as usize]);
        if x == y {
            continue;
        }
        let key = (x.min(y), x.max(y));
        relations.retain(|r| (r.0, r.1) != key);
        relations.push((key.0, key.1, j.kind));
    }
    relations.sort_by_key(|r| (r.0, r.1));
    let frame_parts = ground;
    let ground = frame_parts.first().map(|&p| cluster_of[p as usize]);
    ConnectivityGraph {
        contacts,
        joints,
        clusters,
        cluster_of,
        meshes: Vec::new(),
        racks: Vec::new(),
        channels: Vec::new(),
        conveyors: Vec::new(),
        guides: Vec::new(),
        balls: Vec::new(),
        stats: BuildStats::default(),
        relations,
        implied,
        removed,
        ground,
        frame_parts,
        override_problems: problems,
        floor: None,
        rest: None,
        cam_followers: Vec::new(),
    }
}

impl ConnectivityGraph {
    /// Joints that involve `part`.
    pub fn joints_of(&self, part: u32) -> impl Iterator<Item = &Joint> {
        self.joints.iter().filter(move |j| j.a == part || j.b == part)
    }

    /// The largest cluster (the default ground / frame).
    pub fn largest_cluster(&self) -> Option<ClusterId> {
        (0..self.clusters.len() as u32).max_by_key(|&c| self.clusters[c as usize].parts.len())
    }

    /// All parts reachable from `part` through joints (rigid only, or any).
    pub fn attached(&self, part: u32, rigid_only: bool) -> Vec<u32> {
        if rigid_only {
            return self.clusters[self.cluster_of[part as usize] as usize].parts.clone();
        }
        let mut seen = vec![false; self.cluster_of.len()];
        let mut stack = vec![part];
        let mut out = Vec::new();
        while let Some(p) = stack.pop() {
            if std::mem::replace(&mut seen[p as usize], true) {
                continue;
            }
            out.push(p);
            for j in self.joints_of(p) {
                stack.push(if j.a == p { j.b } else { j.a });
            }
        }
        out
    }
}
