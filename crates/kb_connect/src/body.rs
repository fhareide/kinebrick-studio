//! Why parts are one body: every link that merged them, and a tree of those links from the body's
//! root part. A body has no root of its own (parts are merged in no order); the tree picks one so
//! that each part has one way to explain why it is there.

use crate::graph::{ConnectivityGraph, JointKind};
use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap, HashSet};

/// What holds two parts of a body together.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Hold {
    /// A rigid joint (an index into [`ConnectivityGraph::joints`]).
    Joint(u32),
    /// Locked with no rigid joint between them: joints on lines that disagree, such as two pins
    /// through two beams. These joints (indices, as above) each still turn or slide, and cutting
    /// any of them can free the pair.
    Locked { joints: Vec<u32> },
    /// Named as parts of the frame by overrides.
    Frame,
}

/// A link between two parts of one body. In [`BodyTree::links`], `a` is the side away from the root.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BodyLink {
    pub a: u32,
    pub b: u32,
    pub hold: Hold,
}

/// How the parts of one body hang together, from a root part.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BodyTree {
    /// The frame part the overrides name, else the part with the most links.
    pub root: u32,
    /// Each part but the root once, with the link towards the root. Rigid joints are used before
    /// locks, so a lock shows only where it is what holds the part.
    pub links: Vec<BodyLink>,
    /// Every link in the body, the ones the tree left out too.
    all: Vec<BodyLink>,
    /// Each part's links, as indices into `all`.
    near: HashMap<u32, Vec<usize>>,
}

impl BodyTree {
    /// The links from `part` to the root.
    pub fn path(&self, part: u32) -> Vec<&BodyLink> {
        let toward: HashMap<u32, &BodyLink> = self.links.iter().map(|l| (l.a, l)).collect();
        let mut out = Vec::new();
        let mut at = part;
        while let Some(&l) = toward.get(&at) {
            out.push(l);
            at = l.b;
        }
        out
    }

    /// True if the two parts of `link` stay in the body without it: something else holds them,
    /// so cutting it alone frees nothing. Not asked of a lock, which holds through its joints.
    pub fn held_elsewhere(&self, link: &BodyLink) -> bool {
        let same = |l: &BodyLink| (l.a, l.b) == (link.a, link.b) || (l.a, l.b) == (link.b, link.a);
        let mut seen = HashSet::from([link.a]);
        let mut stack = vec![link.a];
        while let Some(p) = stack.pop() {
            if p == link.b {
                return true;
            }
            for l in self.near.get(&p).into_iter().flatten().map(|&i| &self.all[i]).filter(|l| !same(l)) {
                let q = if l.a == p { l.b } else { l.a };
                if seen.insert(q) {
                    stack.push(q);
                }
            }
        }
        false
    }
}

impl ConnectivityGraph {
    /// The tree of `part`'s body.
    pub fn body_tree(&self, part: u32) -> BodyTree {
        let cluster = self.cluster_of[part as usize];
        let all = self.body_links(cluster);
        let mut near: HashMap<u32, Vec<usize>> = HashMap::new();
        for (i, l) in all.iter().enumerate() {
            near.entry(l.a).or_default().push(i);
            near.entry(l.b).or_default().push(i);
        }
        let members = &self.clusters[cluster as usize].parts;
        let root = self.frame_parts.iter().copied().find(|p| members.contains(p)).unwrap_or_else(|| {
            let count = |p: u32| near.get(&p).map_or(0, Vec::len);
            members.iter().copied().max_by_key(|&p| (count(p), Reverse(p))).unwrap_or(part)
        });

        // Cheapest kind of hold first, then fewest steps from the root.
        let rank = |h: &Hold| match h {
            Hold::Joint(_) => 0u8,
            Hold::Locked { .. } => 1,
            Hold::Frame => 2,
        };
        let mut links = Vec::with_capacity(members.len().saturating_sub(1));
        let mut queue = BinaryHeap::new();
        let push = |queue: &mut BinaryHeap<_>, p: u32, steps: u32| {
            for &i in near.get(&p).into_iter().flatten() {
                let l: &BodyLink = &all[i];
                let to = if l.a == p { l.b } else { l.a };
                queue.push(Reverse((rank(&l.hold), steps, i, p, to)));
            }
        };
        push(&mut queue, root, 1);
        let mut placed = HashSet::from([root]);
        while let Some(Reverse((_, steps, i, from, to))) = queue.pop() {
            if !placed.insert(to) {
                continue;
            }
            links.push(BodyLink { a: to, b: from, hold: all[i].hold.clone() });
            push(&mut queue, to, steps + 1);
        }
        BodyTree { root, links, all, near }
    }

    /// Every link that merged the parts of `cluster`: exactly the unions clustering made, so they
    /// reach every part. A moving joint between two of its parts is not one: it holds nothing.
    fn body_links(&self, cluster: u32) -> Vec<BodyLink> {
        let inside = |p: u32| self.cluster_of[p as usize] == cluster;
        let mut out = Vec::new();
        for (i, j) in self.joints.iter().enumerate() {
            if j.kind == JointKind::Rigid && inside(j.a) && inside(j.b) {
                out.push(BodyLink { a: j.a, b: j.b, hold: Hold::Joint(i as u32) });
            }
        }
        for (x, y, lines) in self.implied.iter().filter(|(x, ..)| inside(*x)) {
            let joints = self
                .joints
                .iter()
                .enumerate()
                .filter(|(_, j)| {
                    let line = match j.kind {
                        JointKind::Rigid => return false,
                        JointKind::Revolute { axis, .. } | JointKind::Prismatic { axis } => axis,
                    };
                    (inside(j.a) || inside(j.b)) && lines.iter().any(|l| l.same_as(&line, 0.5))
                })
                .map(|(i, _)| i as u32)
                .collect();
            out.push(BodyLink { a: *x, b: *y, hold: Hold::Locked { joints } });
        }
        let named: Vec<u32> = self.frame_parts.iter().copied().filter(|&p| inside(p)).collect();
        out.extend(named.windows(2).map(|w| BodyLink { a: w[0], b: w[1], hold: Hold::Frame }));
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{ForcedJoint, JointOverride, Overrides, PartInst, build_with};
    use glam::{DAffine3, DVec3};
    use kb_partdata::{Conn, ConnKind, Gender, ResolvedPart, SecKind, Section};
    use std::sync::Arc;

    fn part(conns: Vec<Conn>, at: DVec3) -> PartInst {
        PartInst {
            xform: DAffine3::from_translation(at),
            data: Arc::new(ResolvedPart { conns, features: vec![], dropped: 0, takes_studs: None, link: None, under: Default::default() }),
            bounds: None,
        }
    }

    fn hole(x: f64, gender: Gender, length: f64) -> Conn {
        Conn {
            id: "c".into(),
            spins: false,
            group: None,
            origin: DVec3::new(x, -10.0, 0.0),
            axis: DVec3::Y,
            kind: ConnKind::Cyl {
                gender,
                sections: vec![Section { kind: SecKind::Round, radius: 6.0, length }],
                caps: (false, false),
                friction: false,
            },
        }
    }

    fn beam(y: f64) -> PartInst {
        part((0..3).map(|i| hole(f64::from(i) * 20.0, Gender::Female, 20.0)).collect(), DVec3::new(0.0, y, 0.0))
    }

    fn pin(x: f64) -> PartInst {
        part(vec![hole(x, Gender::Male, 40.0)], DVec3::ZERO)
    }

    /// `n` parts apart from each other, with these pairs fixed rigid by hand.
    fn fixed(n: u32, pairs: &[(u32, u32)], ground: Vec<u32>) -> ConnectivityGraph {
        let parts: Vec<PartInst> = (0..n).map(|i| beam(f64::from(i) * 1000.0)).collect();
        let joints = pairs.iter().map(|&(a, b)| JointOverride { a, b, kind: ForcedJoint::Rigid }).collect();
        build_with(&parts, &[], &Overrides { joints, ground, ..Default::default() }).0
    }

    #[test]
    fn a_path_runs_through_the_parts_between() {
        let g = fixed(4, &[(0, 1), (1, 2), (1, 3)], vec![]);
        let t = g.body_tree(0);
        assert_eq!(t.root, 1, "the part with the most links");
        assert_eq!(t.links.len(), 3);
        let g2 = fixed(4, &[(0, 1), (1, 2), (2, 3)], vec![3]);
        let t = g2.body_tree(0);
        assert_eq!(t.root, 3, "the frame part the overrides name");
        let steps: Vec<(u32, u32)> = t.path(0).iter().map(|l| (l.a, l.b)).collect();
        assert_eq!(steps, vec![(0, 1), (1, 2), (2, 3)]);
        assert!(t.path(3).is_empty());
    }

    #[test]
    fn a_part_alone_is_its_own_root() {
        let g = fixed(2, &[], vec![]);
        let t = g.body_tree(1);
        assert_eq!((t.root, t.links.len()), (1, 0));
    }

    #[test]
    fn two_pins_show_as_a_lock_naming_the_pins() {
        let parts = [beam(0.0), beam(20.0), pin(0.0), pin(40.0)];
        let g = build_with(&parts, &[], &Overrides::default()).0;
        assert_eq!(g.cluster_of[0], g.cluster_of[1]);
        let t = g.body_tree(0);
        assert_eq!(t.links.len(), 1, "{t:?}");
        let Hold::Locked { joints } = &t.links[0].hold else { panic!("{t:?}") };
        let mut pins: Vec<u32> = joints.iter().map(|&j| g.joints[j as usize].a.max(g.joints[j as usize].b)).collect();
        pins.sort_unstable();
        pins.dedup();
        assert_eq!(pins, vec![2, 3]);
    }

    #[test]
    fn rigid_joints_come_before_a_named_frame() {
        let g = fixed(3, &[(0, 1), (1, 2)], vec![0, 2]);
        let t = g.body_tree(0);
        assert!(t.links.iter().all(|l| matches!(l.hold, Hold::Joint(_))), "{t:?}");
    }

    #[test]
    fn a_ring_of_links_holds_each_part_twice() {
        let g = fixed(3, &[(0, 1), (1, 2), (0, 2)], vec![]);
        let t = g.body_tree(0);
        assert!(t.links.iter().all(|l| t.held_elsewhere(l)));
        let g = fixed(3, &[(0, 1), (1, 2)], vec![]);
        let t = g.body_tree(0);
        assert!(!t.links.iter().any(|l| t.held_elsewhere(l)));
    }

    /// The tree explains the whole body, on every merge at once.
    #[test]
    fn every_part_reaches_the_root() {
        let g = fixed(6, &[(0, 1), (2, 3), (4, 5)], vec![1, 2, 5]);
        let t = g.body_tree(3);
        assert_eq!(t.links.len(), 5);
        for p in 0..6 {
            let path = t.path(p);
            assert_eq!(path.last().map_or(p, |l| l.b), t.root);
        }
    }
}
