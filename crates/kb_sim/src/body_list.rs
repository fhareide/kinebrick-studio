//! The model's bodies as a list, for the Parts pane's Bodies view: each rigid group of parts (a
//! cluster of the connection graph), in the order the links between them reach them. It starts at
//! the frame (else the largest body) and walks the joints, gears and racks depth first, so bodies
//! joined to each other sit together and a body sits under the one it was reached from. Groups
//! not linked to that one follow, largest first; parts joined to nothing come last.
//!
//! A body is what moves as one, whatever file its parts are in: a body can take parts from
//! several submodels, and a submodel can hold several bodies. The file's own tree is the other
//! view.

use kb_connect::{ClusterId, ConnectivityGraph, JointKind, MeshKind};
use std::collections::BTreeSet;

/// How two bodies are joined.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum LinkKind {
    Turns,
    Slides,
    TurnsAndSlides,
    Gear,
    Rack,
    Chain,
}

impl LinkKind {
    /// A joint's link (none for a rigid one: that makes one body).
    pub fn of(k: JointKind) -> Option<LinkKind> {
        match k {
            JointKind::Rigid => None,
            JointKind::Revolute { slides: true, .. } => Some(LinkKind::TurnsAndSlides),
            JointKind::Revolute { .. } => Some(LinkKind::Turns),
            JointKind::Prismatic { .. } => Some(LinkKind::Slides),
        }
    }

    /// The verb, as in "turns on Body 2".
    pub fn verb(self) -> &'static str {
        match self {
            LinkKind::Turns => "turns on",
            LinkKind::Slides => "slides on",
            LinkKind::TurnsAndSlides => "turns and slides on",
            LinkKind::Gear => "meshes with",
            LinkKind::Rack => "runs on a rack with",
            LinkKind::Chain => "is chained to",
        }
    }
}

/// One body of the list.
#[derive(Debug, Clone, PartialEq)]
pub struct Entry {
    pub cluster: ClusterId,
    /// Graph parts, in the graph's order.
    pub parts: Vec<u32>,
    /// How far down the walk it is: 0 for the first body of each group.
    pub depth: usize,
    /// The body it was reached from (its index in [`BodyList::bodies`]), and how they are joined.
    pub parent: Option<(usize, LinkKind)>,
    /// Its other links (index in [`BodyList::bodies`], kind), bodies before and after it.
    pub links: Vec<(usize, LinkKind)>,
    pub frame: bool,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct BodyList {
    /// In the order shown.
    pub bodies: Vec<Entry>,
    /// Parts joined to nothing (each a body of one part), in the graph's order.
    pub loose: Vec<u32>,
}

impl BodyList {
    /// The list of `g`'s bodies; `frame` is the frame's cluster, when there is one. `play(a, b)`:
    /// a turn-and-slide joint between `a` and `b` only turns (its slide is play, from the
    /// mechanism's limits), so it lists as turns.
    pub fn build(g: &ConnectivityGraph, frame: Option<ClusterId>, play: &dyn Fn(ClusterId, ClusterId) -> bool) -> BodyList {
        let n = g.clusters.len();
        // Each body's links, one per pair and kind.
        let mut adj: Vec<BTreeSet<(ClusterId, LinkKind)>> = vec![BTreeSet::new(); n];
        let mut add = |a: ClusterId, b: ClusterId, k: LinkKind| {
            if a != b && (a as usize) < n && (b as usize) < n {
                adj[a as usize].insert((b, k));
                adj[b as usize].insert((a, k));
            }
        };
        let cl = |p: u32| g.cluster_of.get(p as usize).copied();
        for &(a, b, k) in &g.relations {
            match LinkKind::of(k) {
                Some(LinkKind::TurnsAndSlides) if play(a, b) => add(a, b, LinkKind::Turns),
                Some(k) => add(a, b, k),
                None => {}
            }
        }
        for m in &g.meshes {
            let k = if matches!(m.kind, MeshKind::Chain(_)) { LinkKind::Chain } else { LinkKind::Gear };
            if let (Some(a), Some(b)) = (cl(m.a.0), cl(m.b.0)) {
                add(a, b, k);
            }
        }
        for r in &g.racks {
            for &(rack, _) in &r.racks {
                if let (Some(a), Some(b)) = (cl(r.gear.0), cl(rack)) {
                    add(a, b, LinkKind::Rack);
                }
            }
        }
        let size = |c: ClusterId| g.clusters[c as usize].parts.len();
        // A body's neighbours to visit: joints before gears, then the larger, then the first.
        let next = |c: ClusterId| -> Vec<(ClusterId, LinkKind)> {
            let mut v: Vec<_> = adj[c as usize].iter().copied().collect();
            v.sort_by_key(|&(o, k)| (k, std::cmp::Reverse(size(o)), o));
            v
        };
        let loose_one = |c: ClusterId| adj[c as usize].is_empty() && size(c) == 1 && Some(c) != frame;
        // Where each group starts: the frame, then the largest bodies left.
        let mut starts: Vec<ClusterId> = (0..n as ClusterId).filter(|&c| size(c) > 0 && !loose_one(c)).collect();
        starts.sort_by_key(|&c| (Some(c) != frame, std::cmp::Reverse(size(c)), c));

        let mut index: Vec<Option<usize>> = vec![None; n];
        let mut bodies: Vec<Entry> = Vec::new();
        for s in starts {
            if index[s as usize].is_some() {
                continue;
            }
            // Depth first, without recursion (a chain is hundreds of bodies long).
            let mut stack = vec![(s, None::<(usize, LinkKind)>, 0usize)];
            while let Some((c, parent, depth)) = stack.pop() {
                if index[c as usize].is_some() {
                    continue;
                }
                index[c as usize] = Some(bodies.len());
                bodies.push(Entry {
                    cluster: c,
                    parts: g.clusters[c as usize].parts.clone(),
                    depth,
                    parent,
                    links: Vec::new(),
                    frame: Some(c) == frame,
                });
                let at = bodies.len() - 1;
                for (o, k) in next(c).into_iter().rev() {
                    if index[o as usize].is_none() {
                        stack.push((o, Some((at, k)), depth + 1));
                    }
                }
            }
        }
        for i in 0..bodies.len() {
            let c = bodies[i].cluster;
            let parent = bodies[i].parent.map(|(p, _)| bodies[p].cluster);
            let mut links: Vec<(usize, LinkKind)> = next(c)
                .into_iter()
                .filter(|&(o, k)| Some(o) != parent || bodies[i].parent.is_some_and(|(_, pk)| pk != k))
                .filter_map(|(o, k)| Some((index[o as usize]?, k)))
                .collect();
            links.sort();
            bodies[i].links = links;
        }
        let loose = (0..n as ClusterId).filter(|&c| loose_one(c)).flat_map(|c| g.clusters[c as usize].parts.iter().copied()).collect();
        BodyList { bodies, loose }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{DAffine3, DVec3};
    use kb_connect::PartInst;
    use kb_partdata::{Conn, ConnKind, Gender, ResolvedPart, SecKind, Section};
    use std::sync::Arc;

    /// A part with pins and holes along Z at (x, y, z); `axle` makes them axles and axle holes.
    fn bar(pins: &[(f64, f64, f64)], holes: &[(f64, f64, f64)], axle: bool) -> PartInst {
        let kind = if axle { SecKind::Axle } else { SecKind::Round };
        let at = |&(x, y, z): &(f64, f64, f64), gender| Conn {
            id: "c".into(),
            spins: false,
            group: None,
            origin: DVec3::new(x, y, z),
            axis: DVec3::Z,
            kind: ConnKind::Cyl {
                gender,
                sections: vec![Section { kind, radius: 6.0, length: 20.0 }],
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

    /// A part with the connectors of both.
    fn both(a: PartInst, b: PartInst) -> PartInst {
        let mut a = a;
        Arc::make_mut(&mut a.data).conns.extend(b.data.conns.iter().cloned());
        a
    }

    /// Which entry holds part `p`.
    fn of(l: &BodyList, p: u32) -> usize {
        l.bodies.iter().position(|b| b.parts.contains(&p)).unwrap()
    }

    #[test]
    fn bodies_follow_the_joints_from_the_frame() {
        // 0, 1: the frame (an axle in an axle hole). 2: an arm turning on a frame pin. 3: a beam
        // hanging from the arm's pin. 4: a lever on another frame pin. 5: a part far off, alone.
        // 6, 7: a pair locked together, joined to nothing else.
        let parts = [
            both(bar(&[(0.0, 0.0, -30.0), (0.0, 200.0, -30.0)], &[], false), bar(&[], &[(-100.0, 0.0, -30.0)], true)),
            bar(&[(-100.0, 0.0, -30.0)], &[], true),
            bar(&[(40.0, 0.0, -10.0)], &[(0.0, 0.0, -30.0)], false),
            bar(&[], &[(40.0, 0.0, -10.0)], false),
            bar(&[], &[(0.0, 200.0, -30.0)], false),
            bar(&[], &[], false),
            bar(&[(900.0, 0.0, 0.0)], &[], true),
            bar(&[], &[(900.0, 0.0, 0.0)], true),
        ];
        let g = kb_connect::build(&parts);
        let frame = g.cluster_of[0];
        assert_eq!(g.cluster_of[1], frame, "the axle locks part 1 to the frame");
        let l = BodyList::build(&g, Some(frame), &|_, _| false);

        assert_eq!(of(&l, 0), 0, "the frame comes first");
        assert!(l.bodies[0].frame);
        assert_eq!(l.bodies[0].parts.len(), 2);
        // The arm, then what hangs from it, then the frame's other link.
        assert_eq!(of(&l, 2), 1);
        assert_eq!(of(&l, 3), 2);
        assert_eq!(of(&l, 4), 3);
        assert_eq!(l.bodies[1].parent, Some((0, LinkKind::Turns)));
        assert_eq!(l.bodies[2].parent, Some((1, LinkKind::Turns)));
        assert_eq!((l.bodies[1].depth, l.bodies[2].depth, l.bodies[3].depth), (1, 2, 1));
        assert_eq!(l.bodies[0].links, vec![(1, LinkKind::Turns), (3, LinkKind::Turns)], "the frame lists what turns on it");
        assert!(l.bodies[1].links.contains(&(2, LinkKind::Turns)), "the arm lists the beam");
        assert!(!l.bodies[1].links.contains(&(0, LinkKind::Turns)), "not its parent again");
        // The locked pair is a group of its own, after the frame's.
        let pair = of(&l, 6);
        assert_eq!(of(&l, 7), pair);
        assert_eq!((l.bodies[pair].depth, l.bodies[pair].parent), (0, None));
        assert_eq!(l.bodies.len(), 5);
        assert_eq!(l.loose, vec![5], "the lone part is joined to nothing");
    }

    #[test]
    fn without_a_frame_the_largest_body_comes_first() {
        let pin = |x: f64| bar(&[(x, 0.0, 0.0)], &[], true);
        let hole = |x: f64| bar(&[], &[(x, 0.0, 0.0)], true);
        // A body of three (one axle into two holes) and a body of two, apart.
        let parts = [pin(500.0), hole(500.0), pin(0.0), hole(0.0), hole(0.0)];
        let g = kb_connect::build(&parts);
        let l = BodyList::build(&g, None, &|_, _| false);
        let first = &l.bodies[0];
        assert!(!first.frame);
        assert!(first.parts.len() >= l.bodies.iter().map(|b| b.parts.len()).max().unwrap(), "{l:?}");
        assert!(l.bodies.iter().all(|b| b.depth == 0 && b.parent.is_none()));
        let all: usize = l.bodies.iter().map(|b| b.parts.len()).sum::<usize>() + l.loose.len();
        assert_eq!(all, parts.len(), "every part is listed once");
    }
}
