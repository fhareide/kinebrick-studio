//! Contact stops (S05, *As built: contact stops*): parts a model names in `CONTACT` lines may not
//! pass into each other (a robot's base resting against the frame beside it).
//!
//! - **Detection** reuses the interference check's proxies ([`kb_collide::World`]), for the
//!   named parts only: after each step, the parts of the bodies that moved are checked. A pair
//!   counts when it overlaps deeper than before the step (touching, or an overlap that does not
//!   grow, is not passing in). Pairs that already overlap at rest are never reported.
//! - **Ahead of touching** (plan `sim-engine.md`, SE8): two parts measured by their convex
//!   hulls (beams, liftarms, axles, pins: [`kb_collide::World::hulled`]), one of them moving by
//!   its weight, that are closing fast enough to meet within two steps get their [`Stop`] while
//!   still apart, with the gap between them. The steps after close the gap, and none is
//!   refused or shortened ([`Mechanism::stops_ahead`]). Parts measured as meshes (gears, bent beams, bushes), and
//!   parts only a drive moves, are not looked ahead for; they come by the next two.
//! - **A hit** refuses the step for the islands involved (plan `sim-engine.md`, SE8): they go
//!   back to where they were before it, and a [`Stop`] is added there with the gap still
//!   between the parts. In the next step the nearest point of `a` may close on `b` along the
//!   contact normal by that gap, and no further, so the parts meet exactly. A push, never a
//!   pull: moving apart is free.
//! - **Where that stop does not explain the hit** (the nearest points were not closing fast
//!   enough to meet: a tooth coming round from the side), and where a pair that already has
//!   its stops sinks in, the step is shortened to just before the parts touch instead
//!   (bisection, as every hit used to be: six more poses, loop closures and overlap tests), and
//!   the stop holds them there. [`Mechanism::steps_refused`] and
//!   [`Mechanism::steps_shortened`] count the two.
//! - **In the velocity solve** a stop is a one-sided row, like a joint limit, a taut string and a
//!   cam under its follower: when the solved motion would push into it, the motion is changed as
//!   little as the masses allow so that it does not (`Mechanism::one_sided`).
//! - **Every contact holds** (plan `sim-engine.md`, D2a): a stop a drive pushes into stops its
//!   island there ([`crate::IslandState::AtLimit`], the stops in `at_stop`), named or live. With
//!   real motors the motor stalls against it. Nothing gives way.
//! - **Release:** a stop the solved motion moves away from is dropped. Touching again makes a new
//!   one.

use crate::solve::{Row, add};
use crate::{BodyId, Mechanism};
use glam::{DAffine3, DVec3};
use kb_collide::World;
use std::sync::Arc;

/// How far apart two parts may be when their contact is measured (LDU).
const REACH: f64 = 1.0;
/// Parts this close (LDU) have met: no gap is left to close, and a knock they came with is given.
const TOUCH: f64 = 0.05;
/// Parts at a stop farther apart than this (LDU) have come away from each other: the stop goes.
const LEFT: f64 = 2.0;
/// Parts this far apart (LDU) show which side is which by their gap.
const CLEAR_GAP: f64 = 0.05;
/// A gear tooth's flank against what sits in its gap (the pressure angle of LEGO's gears).
const PRESSURE: f64 = 20.0 * std::f64::consts::PI / 180.0;
/// Teeth moving along a part slower than this (LDU/s) leave its contact as measured.
const TOOTH_SLIP: f64 = 0.5;
/// An overlap at a stop is worked out at this share of its depth per second, at most `PUSH_MAX`
/// LDU/s.
const PUSH_RATE: f64 = 10.0;
const PUSH_MAX: f64 = 20.0;
/// Parts already held at a stop count as going deeper only past this depth (LDU): sliding along
/// each other, they sink a hair each step, which the stop's push works out.
const OVERLAP_HELD: f64 = 0.25;
/// How far apart (LDU) a live pair, back where its step started, may still be given its stop.
const CLOSEST: f64 = 8.0;
/// Steps looked ahead for parts about to meet: a pair closing fast enough to touch within so
/// many steps gets its stop with the gap between them.
const AHEAD: f64 = 2.0;
/// As far as that looks at most (LDU).
const AHEAD_MAX: f64 = 40.0;
/// Halvings of the step to find where a pair that has its stops sinks in (1/64 of a step).
const BISECT: usize = 6;
/// Parts count as passing into each other past this depth (LDU).
const OVERLAP: f64 = 0.01;
/// How far (LDU) two parts with stops may move against each other before their stops are
/// measured again: a hair, well under [`OVERLAP`].
const REMEASURE: f64 = 0.005;
/// Contact points kept per pair of touching parts.
pub(crate) const PER_PAIR: usize = 4;
/// A stop whose point moves away from it faster than this is released (LDU/s).
const RELEASE: f64 = 1e-6;
/// A live contact is released when its parts come apart faster than this (LDU/s).
/// Parts overlapping this little where they are built (LDU of their proxies) are resting on each
/// other, not built into each other: they still stop each other going deeper (a pose kept with an
/// arm leaning on an axle).
const SHALLOW_REST: f64 = 0.3;
const RELEASE_LIVE: f64 = 0.05;
/// Parts with weight that hit each other knock back at this share of the speed they met at
/// (plastic on plastic), when they met faster than [`BOUNCE_FROM`] (LDU/s): slower, they settle.
const RESTITUTION: f64 = 0.2;
/// Plastic rubbing on plastic (ABS on ABS): a contact sticks when the force it must carry lies
/// within this friction of its normal.
pub(crate) const RUB: f64 = 0.3;
const BOUNCE_FROM: f64 = 20.0;

/// The parts that stop each other ([`Mechanism::set_collider`]): collision proxies of the parts a
/// model names in `CONTACT` lines, and the pairs. Contact is opt-in: stops between every pair of
/// parts tripped over modelling gaps everywhere (an axle sliding into the next one where bushes
/// are not modelled, a pin through a gear's hole connectivity did not join), so the model says
/// which contacts matter.
#[derive(Debug, Clone)]
pub struct Collider {
    pub world: Arc<World>,
    /// Graph part of each world item.
    pub item_part: Arc<Vec<u32>>,
    /// Graph part pairs that stop each other.
    pub pairs: Vec<(u32, u32)>,
    /// Every pair of parts stops each other (live contacts, with real physics), less `skip`.
    pub all: bool,
    /// Graph part pairs that never stop each other, smaller part first: parts joined to each
    /// other (a pin in its hole), gears in mesh, pairs switched off.
    pub skip: Vec<(u32, u32)>,
    /// Graph parts left out of the live contacts (`NOCONTACTS`), sorted: they pass through
    /// everything but the parts of their own vehicle, so a bucket still rests on its own cart
    /// ([`Mechanism::own_vehicle`]). A part not on a vehicle passes through everything.
    pub own_only: Vec<u32>,
    /// The spur gears among the parts: graph part, centre and axis (model space, where built).
    /// A part resting on their teeth sits in a gap ([`Mechanism::tooth_normal`]).
    pub gears: Vec<(u32, DVec3, DVec3)>,
}

/// What [`Mechanism::may_stop`] asks of a pair's bodies, for one search: worked out once a pair
/// of bodies (thousands of pairs of parts share a few hundred).
pub(crate) struct BodyPairs {
    weighted: Vec<bool>,
    /// Bodies with no coordinate on their way to the frame ([`Mechanism::root_coords`]).
    rootless: Vec<bool>,
    memo: std::cell::RefCell<std::collections::HashMap<(BodyId, BodyId), BodyPair>>,
}

#[derive(Clone, Copy)]
struct BodyPair {
    own_vehicle: bool,
    cam: bool,
    same_linkage: bool,
}

impl BodyPairs {
    fn new(m: &Mechanism) -> Self {
        // As [`Mechanism::weighted_body`] and [`Mechanism::root_coords`] say, each body's path
        // walked once, the free root joints' coordinates looked up rather than searched for.
        let n = m.q.len();
        let mut floor = vec![false; n];
        for k in m.floors().flat_map(|f| f.root.iter()).chain(m.rest.groups.iter().flat_map(|g| g.coords.iter())) {
            if let Some(x) = floor.get_mut(*k) {
                *x = true;
            }
        }
        let (mut weighted, mut rootless) = (vec![false; m.bodies.len()], vec![true; m.bodies.len()]);
        for b0 in 0..m.bodies.len() {
            let mut body = b0;
            while let Some(p) = m.bodies[body].parent {
                let b = &m.bodies[body];
                for k in [b.coord, b.slide_coord].into_iter().flatten() {
                    if !floor.get(k).copied().unwrap_or(false) {
                        rootless[b0] = false;
                        weighted[b0] |= m.weighted_coord.get(k).copied().unwrap_or(false);
                    }
                }
                body = p as usize;
            }
        }
        Self { weighted, rootless, memo: Default::default() }
    }

    fn get(&self, m: &Mechanism, a: BodyId, b: BodyId) -> BodyPair {
        *self.memo.borrow_mut().entry((a, b)).or_insert_with(|| BodyPair {
            own_vehicle: m.own_vehicle(a, b),
            cam: m.cam_bodies(a, b),
            same_linkage: m.same_linkage(a, b),
        })
    }
}

impl Collider {
    /// Whether the model names parts `a` and `b` as stopping each other (`CONTACT`).
    pub fn named(&self, a: u32, b: u32) -> bool {
        self.pairs.iter().any(|&(x, y)| (x, y) == (a, b) || (x, y) == (b, a))
    }
}

/// A one-sided stop where body `a` touched body `b`: the point of `a` there may not move further
/// along `normal` relative to `b`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stop {
    pub a: BodyId,
    pub b: BodyId,
    /// The graph parts that touch (of `a`, of `b`).
    pub parts: (u32, u32),
    /// The collision items that touch.
    items: (u32, u32),
    /// The contact point, fixed in `a` (rest coordinates).
    pub point: DVec3,
    /// The direction from `a` into `b`, fixed in `b` (rest coordinates).
    pub normal: DVec3,
    /// Its row joined islands when it came (two moving bodies): coming or going, it changes them.
    joins: bool,
    /// How fast (LDU/s) the parts knock back apart on the first solve after they hit (parts with
    /// weight that met fast); 0 after that.
    pub bounce: f64,
    /// How fast (LDU/s) the parts are moved apart to work out an overlap a step left them in
    /// (measured again every step, [`Mechanism::stop_contacts`]).
    pub push: f64,
    /// A gear tooth's flank pushing (not measured: [`Mechanism::tooth_normal`]).
    pub flank: bool,
    /// How far apart the parts were when the stop was last measured (LDU; 0 touching): they may
    /// close by that much in a step.
    pub gap: f64,
    /// The knock the parts get when they meet (LDU/s apart): they were coming together fast
    /// when the stop was placed with a gap still between them.
    knock: f64,
    /// How far out the stop is measured again (LDU): as far as it was placed, then closer.
    look: f64,
}

/// How [`Mechanism::place_stop`] is asked for a stop.
#[derive(Debug, Clone, Copy)]
enum Placing {
    /// The step was taken back: the stop keeps the gap between the parts.
    Gap,
    /// The step was shortened to just before the parts touch: the stop holds them there.
    Held,
    /// The parts are about to meet, within so many LDU: the stop keeps the gap between them.
    Ahead(f64),
}

impl Stop {
    /// The speed the stop holds its parts at along its normal in a step of `dt` seconds: 0
    /// resting, apart at its knock and its push out of an overlap, or together as fast as closes
    /// its gap in that step.
    pub(crate) fn target(&self, dt: f64) -> f64 {
        self.gap / dt - (self.bounce + self.push)
    }

    /// The collision items that touch.
    pub(crate) fn items(&self) -> (u32, u32) {
        self.items
    }
}

impl Mechanism {
    /// Gives the solver the model's collision proxies, so moving parts stop against the parts
    /// they touch (`None`: parts pass through each other, as before). Drops every stop.
    pub fn set_collider(&mut self, collider: Option<Collider>) {
        self.collider = collider;
        self.stops.clear();
        self.overlaps.clear();
        self.wedged.clear();
        self.rough.clear();
        self.refused_pairs.clear();
        self.rebuild_islands();
    }

    /// Drops a stop that pushes a pair the opposite way to its other stops along the same line
    /// (one measured the wrong way round where a part sank in deep): the two together would hold
    /// the parts both ways, as a pawl in its wheel's gap locking the free direction too. The
    /// pair's stops vote; on a tie the newer stands.
    fn drop_reversed_stops(&mut self) {
        let world = |m: &Self, s: &Stop| (m.poses[s.b as usize].matrix3 * s.normal).normalize_or_zero();
        let mut drop = vec![false; self.stops.len()];
        for si in (0..self.stops.len()).rev() {
            let s = self.stops[si];
            if s.flank {
                continue;
            }
            let n = world(self, &s);
            let along = |ti: usize| {
                let t = &self.stops[ti];
                (ti != si && !drop[ti] && !t.flank && t.items == s.items).then(|| world(self, t)).filter(|m| m.dot(n).abs() > 0.5)
            };
            let vote: f64 = (0..self.stops.len()).filter_map(along).map(|m| m.dot(n).signum()).sum();
            let newer_against = (si + 1..self.stops.len()).filter_map(along).any(|m| m.dot(n) < 0.0);
            drop[si] = vote < 0.0 || (vote == 0.0 && newer_against);
        }
        if drop.iter().any(|&d| d) {
            let mut i = 0;
            self.stops.retain(|_| {
                i += 1;
                !drop[i - 1]
            });
        }
    }

    /// After stops came or went: the islands are rebuilt if one of them joins islands, else the
    /// stops are only re-indexed and the velocities solved again. Most stops are against the frame
    /// and join nothing, and a big model's rebuild is costly.
    fn stops_changed(&mut self, joining: bool) {
        self.drop_reversed_stops();
        if joining {
            self.rebuild_islands();
            return;
        }
        self.index_stops();
        self.solve_velocities();
    }

    /// Lists each stop under the island it holds ([`crate::IslandReport::stops`]).
    fn index_stops(&mut self) {
        for isl in &mut self.islands {
            isl.stops.clear();
        }
        for si in 0..self.stops.len() {
            if let Some(&(k, _)) = self.stop_row(si).coefs.first() {
                let ii = self.island_of[k];
                self.islands[ii].stops.push(si);
            }
        }
    }

    /// Stop `si`'s target speed along its normal ([`Stop::target`]).
    pub(crate) fn stop_target(&self, si: usize) -> f64 {
        self.stops[si].target(self.contact_dt)
    }

    /// Stop `si`'s contact point and normal now (model space).
    pub fn stop_frame(&self, si: usize) -> (DVec3, DVec3) {
        let s = &self.stops[si];
        (self.poses[s.a as usize].transform_point3(s.point), (self.poses[s.b as usize].matrix3 * s.normal).normalize_or_zero())
    }

    /// Stop `si`'s velocity row: how fast its point of `a` moves into `b` along the normal. At one
    /// world point the normal's own turning with `b` adds nothing.
    pub(crate) fn stop_row(&self, si: usize) -> Row {
        let n = self.stop_frame(si).1;
        self.stop_row_along(si, n)
    }

    /// How fast stop `si`'s point of `a` moves relative to `b` along `dir`.
    pub(crate) fn stop_row_along(&self, si: usize, dir: DVec3) -> Row {
        let s = &self.stops[si];
        let x = self.stop_frame(si).0;
        let mut coefs: Vec<(usize, f64)> = Vec::new();
        for (k, j) in self.point_jacobian(s.a, x) {
            add(&mut coefs, k, dir.dot(j));
        }
        for (k, j) in self.point_jacobian(s.b, x) {
            add(&mut coefs, k, -dir.dot(j));
        }
        coefs.retain(|(_, v)| v.abs() > 1e-12);
        Row { coefs, rhs: 0.0 }
    }

    /// Drops the stops the solved velocities move away from.
    pub(crate) fn release_stops(&mut self) {
        let rate = |m: &Self, si: usize| m.stop_row(si).coefs.iter().map(|&(k, c)| c * m.qd[k]).sum::<f64>();
        // A live contact under load solves to resting within the solver's noise: it goes only
        // when the parts clearly come apart.
        let keep: Vec<bool> = (0..self.stops.len())
            .map(|si| {
                let s = &self.stops[si];
                rate(self, si)
                    >= match (s.bounce > 0.0, self.live_stop(si)) {
                        (true, _) => -RELEASE,
                        (false, true) => -s.push - RELEASE_LIVE,
                        (false, false) => -s.push - RELEASE,
                    }
            })
            .collect();
        if keep.iter().all(|&k| k) {
            return;
        }
        // The islands change only where no stop that stays joins the same two bodies (a pair
        // touching at several points lets one go as it comes free).
        let joined_still = |a: BodyId, b: BodyId| self.stops.iter().zip(&keep).any(|(s, &k)| k && s.joins && s.a == a && s.b == b);
        let joining = self.stops.iter().zip(&keep).any(|(s, &k)| !k && s.joins && !joined_still(s.a, s.b));
        // Stops that held nothing back (none the last solve pushed on) leave the velocities as
        // they are: they need not be solved again.
        let holding = (0..self.stops.len()).any(|si| !keep[si] && self.islands.iter().any(|i| i.at_stop.contains(&si)));
        let mut i = 0;
        self.stops.retain(|_| {
            i += 1;
            keep[i - 1]
        });
        let left = self.stops.len();
        if !holding && !joining && {
            self.drop_reversed_stops();
            self.stops.len() == left
        } {
            let new_of: Vec<usize> = keep.iter().scan(0, |n, &k| Some(std::mem::replace(n, *n + usize::from(k)))).collect();
            for isl in &mut self.islands {
                for si in &mut isl.at_stop {
                    *si = new_of[*si];
                }
            }
            self.index_stops();
            return;
        }
        self.stops_changed(joining);
    }

    /// After a step of `dt` seconds: parts that moved into others. The islands involved go back
    /// to where they were before it, and a stop is added at each contact, with its gap. `before`
    /// and `poses_before` are the coordinates and poses before the step.
    pub(crate) fn stop_contacts(&mut self, before: &[f64], poses_before: &[DAffine3], dt: f64) {
        let _t = crate::timing::scope(crate::timing::Stage::Stops);
        self.contact_dt = dt;
        let last = std::mem::take(&mut self.refused_pairs);
        let mut placed = self.place_stops(before, poses_before, dt, &last);
        // Nothing ran in: pairs about to meet get their stops now, with the gap still between
        // them, so the next step closes it and none is refused.
        if self.refused_pairs.is_empty() {
            placed.extend(self.place_ahead(poses_before, dt));
        }
        // Where the step ended, the stops are measured again (a new one over its whole face).
        if let Some(c) = self.collider.clone() {
            let moved: Vec<bool> = self.poses.iter().zip(poses_before).map(|(p, b)| !p.abs_diff_eq(*b, 1e-12)).collect();
            if moved.contains(&true) || !placed.is_empty() {
                self.refresh_stops(&c, &moved, &placed);
            }
        }
    }

    /// [`Mechanism::stop_contacts`] before the stops are measured again. Returns the pairs of
    /// collision items that got a stop.
    fn place_stops(&mut self, before: &[f64], poses_before: &[DAffine3], dt: f64, last: &[(u32, u32)]) -> Vec<(u32, u32)> {
        let mut placed: Vec<(u32, u32)> = Vec::new();
        let Some(c) = self.collider.clone() else { return placed };
        let moved: Vec<bool> = self.poses.iter().zip(poses_before).map(|(p, b)| !p.abs_diff_eq(*b, 1e-12)).collect();
        if !moved.contains(&true) {
            return placed;
        }
        // A loose part (attached to nothing that reaches a frame) is no wall: it would be pushed
        // along or fall.
        let solid: Vec<bool> = self.bodies.iter().map(|b| b.grounded).collect();
        let bodies = BodyPairs::new(self);
        // Live contacts only, and nothing with weight: nothing to stop.
        if c.pairs.is_empty() && !bodies.weighted.contains(&true) {
            return placed;
        }
        // How far two parts overlap (0 apart or touching). Parts held at a stop stay a hair apart,
        // which the intersection test may count either way; parts that already overlap (a stop
        // that let a little through, a pair the model has crossed) only count if they go deeper.
        let depth = |poses: &[DAffine3], i: u32, j: u32| {
            // The intersection test is the cheaper query: apart, there is nothing to measure.
            if !c.world.intersecting(i, j, poses) {
                return 0.0;
            }
            // (Crossing triangles measure shallow, or nothing, whatever the depth: parts that
            // cross are in at least past `OVERLAP`, so a pair that was apart and now crosses has
            // gone in.)
            c.world.touch(i, j, poses, 0.0).map_or(0.0, |t| -t.dist).max(2.0 * OVERLAP)
        };
        let mut overlaps = std::collections::HashMap::new();
        let find = crate::timing::scope(crate::timing::Stage::StopsFind);
        // Only pairs that may get a stop are measured: the mesh test is the costly part.
        let mut hits: Vec<(u32, u32, f64)> = c
            .world
            .check_moving_shallow(&self.poses, &|b| moved[b as usize], &|b| solid[b as usize], SHALLOW_REST, &|i, j| {
                self.may_stop(&c, &bodies, i, j)
            })
            .into_iter()
            .filter_map(|(i, j)| {
                // The depth before this step is remembered from the last check (a pair it did not
                // find intersecting was apart, or had not moved and is measured now).
                let was = self.overlaps.get(&(i, j)).copied().unwrap_or_else(|| depth(poses_before, i, j));
                let now = depth(&self.poses, i, j);
                overlaps.insert((i, j), now);
                let held = self.stops.iter().any(|s| s.items == (i, j));
                (now > was + OVERLAP && (!held || now > OVERLAP_HELD)).then_some((i, j, was))
            })
            .collect();
        // Pairs gone back below keep the depth they had before.
        for &(i, j, was) in &hits {
            overlaps.insert((i, j), was);
        }
        self.overlaps = overlaps;
        drop(find);
        // A stop needs a coordinate it can hold: parts the chains move along their path, and
        // pairs neither of whose bodies has one, are left alone.
        if !hits.is_empty() {
            let mut flex = vec![false; self.bodies.len()];
            for &b in &self.flex_order {
                flex[b as usize] = true;
            }
            hits.retain(|&(i, j, _)| {
                let (a, b) = (c.world.body(i), c.world.body(j));
                !flex[a as usize] && !flex[b as usize] && !(self.root_coords(a).is_empty() && self.root_coords(b).is_empty())
            });
        }
        if hits.is_empty() {
            return placed;
        }
        let mut joining = false;
        // The islands that move the touching bodies step back together.
        let mut islands: Vec<usize> = Vec::new();
        for &(i, j, _) in &hits {
            for body in [c.world.body(i), c.world.body(j)] {
                islands.extend(self.root_coords(body).into_iter().map(|k| self.island_of[k]));
            }
        }
        islands.sort_unstable();
        islands.dedup();
        let coords: Vec<usize> = islands.iter().flat_map(|&ii| self.islands[ii].coords.iter().copied()).collect();
        let after = self.q.clone();
        let poses_after = self.poses.clone();
        let held = |m: &Self, i: u32, j: u32| m.stops.iter().any(|s| s.items == (i, j));
        // New contacts: the step is refused. The islands go back to where it started (the loops
        // are closed there already), and each pair gets a stop where its parts come closest
        // there, with the gap between them, which the next step closes.
        // A pair refused in the last step that runs in again has lost the stop it got: where
        // its parts were nearest was not where they met. From then on its steps are shortened.
        for &(i, j, _) in &hits {
            if last.contains(&(i, j)) && !held(self, i, j) && !self.rough.contains(&(i, j)) {
                self.rough.push((i, j));
            }
        }
        // Only what moves the pairs against each other goes back: what carries them both (a
        // cart's travel under a bucket and its handle) goes on, else a pair of one vehicle meeting
        // or sinking in would hold the whole vehicle back, step after step.
        let back: Vec<usize> = {
            let mut back: Vec<usize> = hits.iter().flat_map(|&(i, j, _)| self.pair_coords(c.world.body(i), c.world.body(j))).collect();
            back.retain(|k| coords.contains(k));
            back.sort_unstable();
            back.dedup();
            if back.is_empty() { coords.clone() } else { back }
        };
        // A pair that rides a track cam (a bucket the ramp tips, against its handle) cannot go back
        // alone: the cart goes on, and the cam would put the bucket back where it was taken from,
        // deeper into the handle. The step stands, and the stops push the parts apart.
        let rides = back.len() < coords.len() && back.iter().any(|&k| self.rides_a_track_cam(k));
        if rides {
            for &(i, j, was) in &hits {
                self.overlaps.insert((i, j), depth(&self.poses, i, j).max(was));
                if held(self, i, j) {
                    continue;
                }
                let first = self.stops.len();
                if self.place_stop(&c, (i, j), poses_before, Placing::Ahead(REACH)).is_some() {
                    joining |= self.stops[first..].iter().any(|s| s.joins);
                    placed.push((i, j));
                }
            }
            self.stops_changed(joining);
            return placed;
        }
        let mut refused = false;
        if !hits.iter().any(|&(i, j, _)| self.rough.contains(&(i, j))) && !hits.iter().all(|&(i, j, _)| held(self, i, j)) {
            for &k in &back {
                self.q[k] = before[k];
            }
            self.update_poses();
            let first = self.stops.len();
            let mut fits = true;
            for &(i, j, _) in &hits {
                if held(self, i, j) {
                    continue;
                }
                // The stop must be what the parts ran into: where they come closest, they were
                // closing fast enough to meet within the step. (A tooth coming round from the
                // side meets a pawl somewhere else than where the two are nearest.)
                match self.place_stop(&c, (i, j), &poses_after, Placing::Gap) {
                    Some(speed) if speed * dt >= self.stops.last().map_or(0.0, |s| s.gap) - TOUCH => {}
                    _ => fits = false,
                }
            }
            if fits {
                refused = true;
                self.steps_refused += 1;
                self.refused_pairs = hits.iter().map(|&(i, j, _)| (i, j)).collect();
                for &(i, j, was) in &hits {
                    if !held(self, i, j) {
                        continue;
                    }
                    let at = depth(&self.poses, i, j).max(was);
                    self.overlaps.insert((i, j), at);
                }
                for &s in &self.stops[first..] {
                    joining |= s.joins;
                    if !placed.contains(&s.items) {
                        placed.push(s.items);
                    }
                }
            } else {
                self.stops.truncate(first);
            }
        }
        if !refused {
            // A pair that already has its stops sank in (a tooth's tip coming round under a
            // pawl: the stops hold one face, and another came into play), or a new contact the
            // nearest points do not explain: the step is shortened to just before the parts
            // touch (bisection), where what is nearest is what touches.
            self.steps_shortened += 1;
            // (The rest where the step took it: a refused try above put it back.)
            let blend = |m: &mut Self, f: f64| {
                for &k in &coords {
                    let f = if back.contains(&k) { f } else { 1.0 };
                    m.q[k] = before[k] + f * (after[k] - before[k]);
                }
                m.update_poses();
            };
            let (mut lo, mut hi) = (0.0, 1.0);
            for _ in 0..BISECT {
                let mid = 0.5 * (lo + hi);
                blend(self, mid);
                if hits.iter().any(|&(i, j, was)| depth(&self.poses, i, j) > was + OVERLAP) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            blend(self, lo);
            // Cut right back at pairs it already held: their stops do not fit their shapes there.
            if lo <= 0.0 {
                for &(i, j, _) in &hits {
                    if held(self, i, j) && !self.wedged.contains(&(i, j)) {
                        self.wedged.push((i, j));
                    }
                }
            }
            // What the pairs measure where the step stopped is what the next step is compared
            // with: parts left crossing by a hair read deep (crossing triangles), and would
            // otherwise count as going deeper every step after.
            for &(i, j, was) in &hits {
                let at = depth(&self.poses, i, j).max(was);
                self.overlaps.insert((i, j), at);
            }
            // A blend of two closed linkage poses is a hair open: close the loops again.
            self.close_loops(before);
            for &(i, j, _) in &hits {
                let first = self.stops.len();
                if self.place_stop(&c, (i, j), &poses_after, Placing::Held).is_some() {
                    joining |= self.stops[first..].iter().any(|s| s.joins);
                }
            }
        }
        self.stops_changed(joining);
        placed
    }

    /// Whether items `i` and `j` may get a stop: a pair the collider stops, no cam and its
    /// follower, and for live contacts only where weight is involved (two driven parts pass as
    /// before) and between separate linkages. `weighted`: [`Mechanism::weighted_body`] per body.
    fn may_stop(&self, c: &Collider, bodies: &BodyPairs, i: u32, j: u32) -> bool {
        let (a, b) = (c.world.body(i), c.world.body(j));
        let (pa, pb) = (c.item_part[i as usize], c.item_part[j as usize]);
        let left_out = |p: u32| c.own_only.binary_search(&p).is_ok();
        let named = c.named(pa, pb);
        let weighted = bodies.weighted[a as usize] || bodies.weighted[b as usize];
        // The parts stop each other: named, or (live contacts) any pair not skipped; live
        // contacts count only where one side has weight. (The cheap tests first: what the pair's
        // bodies say is worked out once a pair of bodies.)
        (named || c.all && c.skip.binary_search(&(pa.min(pb), pa.max(pb))).is_err()) && (named || weighted) && {
            let k = bodies.get(self, a, b);
            (named || !(left_out(pa) || left_out(pb)) || k.own_vehicle) && !k.cam && (named || !k.same_linkage)
        }
    }

    /// Stops for pairs that are about to meet (plan `sim-engine.md`, SE8): two parts measured by
    /// their hulls ([`kb_collide::World::hulled`]) that the last step brought within
    /// [`AHEAD`] steps of touching, at the speed they close at, get their stop now with the
    /// gap between them. The next step closes the gap and no step is refused. (Meshes are not
    /// measured ahead: their nearest triangles give parts passing each other a slanted normal,
    /// and the distance costs a millisecond a pair.) Returns the pairs that got a stop.
    fn place_ahead(&mut self, poses_before: &[DAffine3], dt: f64) -> Vec<(u32, u32)> {
        let _t = crate::timing::scope(crate::timing::Stage::StopsAhead);
        let mut placed: Vec<(u32, u32)> = Vec::new();
        let Some(c) = self.collider.clone() else { return placed };
        let moved: Vec<bool> = self.poses.iter().zip(poses_before).map(|(p, b)| !p.abs_diff_eq(*b, 1e-12)).collect();
        if !moved.contains(&true) {
            return placed;
        }
        let bodies = BodyPairs::new(self);
        let weighted = &bodies.weighted;
        if c.pairs.is_empty() && !weighted.contains(&true) {
            return placed;
        }
        let solid: Vec<bool> = self.bodies.iter().map(|b| b.grounded).collect();
        // How far a part went this step says how far ahead to look.
        let travel = c.world.most_travel(&|b| moved[b as usize], poses_before, &self.poses);
        let reach = (AHEAD * travel).min(AHEAD_MAX);
        if reach <= TOUCH {
            return placed;
        }
        let mut flex = vec![false; self.bodies.len()];
        for &b in &self.flex_order {
            flex[b as usize] = true;
        }
        // (The cheap tests first: the hull test is asked only of the pairs they leave.)
        let mut stopped: Vec<(u32, u32)> = self.stops.iter().map(|s| s.items).collect();
        stopped.sort_unstable();
        // Where weight moves one of the two: a part a drive alone pushes into a named stop comes
        // by the hit, as before. (Asked of the bodies before the parts' boxes are compared.)
        let (a_ok, b_ok) = (&weighted, &bodies.rootless);
        let pair_of_bodies = |a: u32, b: u32| {
            let (a, b) = (a as usize, b as usize);
            (a_ok[a] || a_ok[b]) && !flex[a] && !flex[b] && !(b_ok[a] && b_ok[b])
        };
        let keep = |i: u32, j: u32| stopped.binary_search(&(i, j)).is_err() && self.may_stop(&c, &bodies, i, j);
        let pairs: Vec<(u32, u32)> =
            c.world.near_moving_where(&self.poses, &|b| moved[b as usize], &|b| solid[b as usize], reach, &pair_of_bodies, &keep);
        let mut joining = false;
        for (i, j) in pairs {
            let first = self.stops.len();
            // Closing fast enough to meet within the steps looked ahead: else they pass, or
            // are found again nearer.
            match self.place_stop(&c, (i, j), poses_before, Placing::Ahead(reach)) {
                Some(speed) if speed > 0.0 && speed * dt * AHEAD >= self.stops.last().map_or(0.0, |s| s.gap) - TOUCH => {
                    joining |= self.stops[first..].iter().any(|s| s.joins);
                    placed.push((i, j));
                }
                _ => self.stops.truncate(first),
            }
        }
        if !placed.is_empty() {
            self.stops_ahead += placed.len();
            self.stops_changed(joining);
        }
        placed
    }

    /// Adds a stop where items `pair` come closest as they stand. `how`: a step that ran them
    /// into each other was taken back ([`Placing::Gap`], [`Placing::Held`]: `other` is where it
    /// took them) or they are about to meet ([`Placing::Ahead`]: `other` is where they were
    /// before the last step); either way the motion between says which way is blocked. With a
    /// gap, the stop keeps the gap between the parts, to be closed in the next step; held, it
    /// holds them where they are (they stand just short of touching). Returns how fast the
    /// parts were closing there (LDU/s, at the speeds of that step), or `None` where no stop
    /// could be placed.
    fn place_stop(&mut self, c: &Collider, pair: (u32, u32), other: &[DAffine3], how: Placing) -> Option<f64> {
        let (i, j) = pair;
        let (a, b) = (c.world.body(i), c.world.body(j));
        let gapped = !matches!(how, Placing::Held);
        let poses_after = other;
        // A live pair farther apart (the overlap test jumps when triangles first cross) is
        // held where it comes closest.
        let live = !c.named(c.item_part[i as usize], c.item_part[j as usize]);
        let near = if let Placing::Ahead(reach) = how {
            c.world.touch(i, j, &self.poses, reach)
        } else if live {
            c.world.touch(i, j, &self.poses, REACH).or_else(|| c.world.touch(i, j, &self.poses, CLOSEST))
        } else {
            c.world.touch(i, j, &self.poses, REACH)
        };
        // No contact to place a stop at (the parts are still apart where they stand): the pair
        // is found again next step.
        let t = near?;
        let x = 0.5 * (t.point_a + t.point_b);
        // How the point of `a` moved relative to `b` over the whole step: the normal must
        // oppose it, else the motion itself says which way is blocked.
        let at = |poses: &[DAffine3], body: BodyId| poses[body as usize] * self.poses[body as usize].inverse();
        let d = (at(poses_after, a).transform_point3(x) - x) - (at(poses_after, b).transform_point3(x) - x);
        // (Looking ahead, `other` is where the parts came from: they go on the other way.)
        let d = if matches!(how, Placing::Ahead(_)) { -d } else { d };
        // Apart, the line between the nearest points is the normal: touching, the triangles that
        // cross give it, and two near-parallel edges give anything.
        let dir = d.normalize_or_zero();
        let measured = if t.dist > CLEAR_GAP { (t.point_b - t.point_a).normalize_or(t.normal) } else { t.normal };
        let n = if measured.dot(d) > 0.0 {
            measured
        } else if dir != DVec3::ZERO {
            dir
        } else {
            return None;
        };
        let flank = self.tooth_normal(c, i, j, x, n);
        // What is left between them they close in the next step. (All but touching is touching:
        // the measure has its noise.)
        let gap = if gapped && t.dist > TOUCH { t.dist } else { 0.0 };
        // One point holds a part from going on, not from pivoting about it: a pair touching
        // again adds a point.
        self.stops.push(Stop {
            a,
            b,
            parts: (c.item_part[i as usize], c.item_part[j as usize]),
            items: (i, j),
            point: self.poses[a as usize].inverse().transform_point3(x),
            normal: (self.poses[b as usize].matrix3.inverse() * n).normalize(),
            joins: false,
            bounce: 0.0,
            push: 0.0,
            flank: false,
            gap,
            knock: 0.0,
            look: gap + REACH,
        });
        let si = self.stops.len() - 1;
        // Parts with weight that met fast knock back a little, once they have met.
        let row = self.stop_row(si);
        let speed: f64 = row.coefs.iter().map(|&(k, c)| c * self.qd[k]).sum();
        let weighted = row.coefs.iter().any(|&(k, _)| self.has_weight(self.island_of[k]));
        if weighted && speed > BOUNCE_FROM {
            if gap > 0.0 {
                self.stops[si].knock = RESTITUTION * speed;
            } else {
                self.stops[si].bounce = RESTITUTION * speed;
            }
        }
        let mut islands: Vec<usize> = row.coefs.iter().map(|&(k, _)| self.island_of[k]).collect();
        islands.sort_unstable();
        islands.dedup();
        self.stops[si].joins = islands.len() > 1;
        // Against a gear's teeth, the flank pushes too. (Before the stop itself: the last stop
        // is the one just placed.)
        if let Some(f) = flank {
            let flank =
                Stop { normal: (self.poses[b as usize].matrix3.inverse() * f).normalize(), bounce: 0.0, flank: true, ..self.stops[si] };
            self.stops.insert(si, flank);
        }
        Some(speed)
    }

    /// A contact between a gear's teeth and a part that is no gear (plan `mechanism-coverage.md`,
    /// phase 4b): the part sits in a gap, so the push comes off a tooth's flank (at the pressure
    /// angle, the flank the teeth move against the part), not off the tip a round end seems to
    /// rest on (which still holds it out of the gap's floor). A pawl trailing its pin then locks;
    /// one the teeth run under is lifted over. `n` is the measured normal from item `i` into item
    /// `j` at `x`; `None` where no flank pushes (no gear, or teeth not moving along the part).
    fn tooth_normal(&self, c: &Collider, i: u32, j: u32, x: DVec3, n: DVec3) -> Option<DVec3> {
        let gear = |item: u32| c.gears.iter().find(|g| g.0 == c.item_part[item as usize]).copied();
        let (g, item, side) = match (gear(i), gear(j)) {
            (Some(g), None) => (g, i, 1.0),
            (None, Some(g)) => (g, j, -1.0),
            _ => return None,
        };
        let other = if item == i { j } else { i };
        let pose = self.poses[c.world.body(item) as usize];
        let (centre, axis) = (pose.transform_point3(g.1), (pose.matrix3 * g.2).normalize_or_zero());
        let r = x - centre;
        let radial = (r - axis * axis.dot(r)).normalize_or_zero();
        let along = axis.cross(radial);
        // Only where it rests on the rim, pressed outwards.
        if radial == DVec3::ZERO || side * n.dot(radial) < 0.5 {
            return None;
        }
        let speed =
            |body: u32| self.point_jacobian(body, x).iter().fold(DVec3::ZERO, |v, &(k, d)| v + d * self.qd.get(k).copied().unwrap_or(0.0));
        // The way the teeth run decides the flank; teeth standing still push with no flank (a
        // pawl lifted off them just lifts).
        let _ = other;
        let slip = speed(c.world.body(item)).dot(along);
        if slip.abs() < TOOTH_SLIP {
            return None;
        }
        let flank = (along * slip.signum() * PRESSURE.cos() + radial * PRESSURE.sin()).normalize();
        Some(flank * side)
    }

    /// Measures again where the parts at each stop touch, for every pair a step moved (plan
    /// `mechanism-coverage.md`, phase 4b): a stop holds one point against one plane, true only
    /// while the parts sit as they did when it came. A pin sliding along a pawl, a lever swinging
    /// on its catch: their stops follow where the parts touch now, and go when they are apart.
    /// So are the pairs `placed`, which just got their first stop: one point, measured here over
    /// the whole face.
    fn refresh_stops(&mut self, c: &Collider, moved: &[bool], placed: &[(u32, u32)]) {
        let _t = crate::timing::scope(crate::timing::Stage::StopsRefresh);
        // Where the second item of a pair stands in the first's frame.
        let rel = |m: &Self, (i, j): (u32, u32)| m.poses[c.world.body(i) as usize].inverse() * m.poses[c.world.body(j) as usize];
        // Two parts that have hardly moved against each other since their stops were measured
        // (pressed together, or carried along by one turning gear) touch where they did: their
        // stops (each held in its part's own frame) still stand, unless one is still to knock back.
        let together = |m: &Self, s: &Stop| {
            m.measured.get(&s.items).is_some_and(|was| c.world.travel_by(s.items.1, was, &rel(m, s.items)) < REMEASURE)
                && !m.stops.iter().any(|t| t.items == s.items && t.knock > 0.0)
        };
        let mut pairs: Vec<(u32, u32)> = self
            .stops
            .iter()
            .filter(|s| placed.contains(&s.items) || ((moved[s.a as usize] || moved[s.b as usize]) && !together(self, s)))
            .map(|s| s.items)
            .collect();
        pairs.sort_unstable();
        pairs.dedup();
        if pairs.is_empty() {
            return;
        }
        let mut joining = false;
        for (i, j) in pairs {
            let Some(old) = self.stops.iter().find(|s| s.items == (i, j)).copied() else { continue };
            let olds: Vec<DVec3> = self
                .stops
                .iter()
                .filter(|s| s.items == (i, j) && !s.flank)
                .map(|s| (self.poses[s.b as usize].matrix3 * s.normal).normalize_or_zero())
                .collect();
            let gone_joins = self.stops.iter().any(|s| s.items == (i, j) && s.joins);
            let knock = self.stops.iter().filter(|s| s.items == (i, j)).map(|s| s.knock).fold(0.0, f64::max);
            // A stop placed with a gap still to close is measured as far out as it was placed,
            // and then no farther than its nearest point has come: parts that come apart again
            // lose it at `LEFT`, like any other.
            let near = self.stops.iter().filter(|s| s.items == (i, j)).map(|s| s.gap).fold(f64::INFINITY, f64::min);
            let look = LEFT.max(old.look.min(near + 0.5 * REACH));
            self.stops.retain(|s| s.items != (i, j));
            self.measured.insert((i, j), rel(self, (i, j)));
            let touches = c.world.contacts(i, j, &self.poses, look, PER_PAIR);
            if touches.is_empty() {
                joining |= gone_joins;
                continue;
            }
            let (pa, pb) = (self.poses[old.a as usize], self.poses[old.b as usize]);
            // Parts that came fast and have met knock back now.
            let met = knock > 0.0 && touches.iter().any(|t| t.dist <= TOUCH);
            // Which side is which: apart, the gap between the parts says (`contacts` measures it);
            // touching, a triangle's own normal follows how the part was drawn, so the stop it
            // most nearly repeats says.
            for t in touches {
                let x = 0.5 * (t.point_a + t.point_b);
                let was =
                    olds.iter().copied().max_by(|p, q| p.dot(t.normal).abs().total_cmp(&q.dot(t.normal).abs())).unwrap_or(DVec3::ZERO);
                let n = if t.dist <= CLEAR_GAP && t.normal.dot(was) < 0.0 { -t.normal } else { t.normal };
                let flank = self.tooth_normal(c, i, j, x, n);
                for (n, is_flank) in std::iter::once((n, false)).chain(flank.map(|f| (f, true))) {
                    self.stops.push(Stop {
                        point: pa.inverse().transform_point3(x),
                        normal: (pb.matrix3.inverse() * n).normalize(),
                        bounce: if met && !is_flank { knock } else { 0.0 },
                        push: if is_flank { 0.0 } else { (-t.dist * PUSH_RATE).clamp(0.0, PUSH_MAX) },
                        flank: is_flank,
                        gap: if t.dist > TOUCH { t.dist } else { 0.0 },
                        knock: if met { 0.0 } else { knock },
                        look,
                        ..old
                    });
                }
            }
        }
        // (Pairs that came apart are forgotten.)
        let stops = &self.stops;
        self.measured.retain(|items, _| stops.iter().any(|s| s.items == *items));
        self.stops_changed(joining);
    }

    /// Whether body `b` moves by its weight (or a spring): a joint on its way to the frame is in
    /// an island with weight that nothing drives and no gears tie to a train (a lever, a pawl, a
    /// tipper, a pendulum). Live contacts count only where one side does: an idle gear train's
    /// parts brushing past each other are near-misses in the build, not stops.
    pub fn weighted_body(&self, b: BodyId) -> bool {
        self.root_coords(b).into_iter().any(|k| self.weighted_coord.get(k).copied().unwrap_or(false))
    }

    /// Whether bodies `a` and `b` move in one linkage: the nearest joints on their ways to the
    /// frame are tied together by joints, gears or loops (not by contact stops).
    fn same_linkage(&self, a: BodyId, b: BodyId) -> bool {
        let of = |b: BodyId| self.root_coords(b).first().and_then(|&k| self.linkage_of.get(k).copied());
        matches!((of(a), of(b)), (Some(x), Some(y)) if x == y)
    }

    /// Whether stop `si` is a live contact (not one the model names): the model does not name it.
    pub fn live_stop(&self, si: usize) -> bool {
        let s = &self.stops[si];
        self.collider.as_ref().is_some_and(|c| c.all && !c.named(s.parts.0, s.parts.1))
    }

    /// Whether bodies `a` and `b` are a cam and its follower (or ride on them): their contact is
    /// the cam's profile, not a stop.
    fn cam_bodies(&self, a: BodyId, b: BodyId) -> bool {
        let under = |mut x: BodyId, top: BodyId| loop {
            if x == top {
                return true;
            }
            match self.bodies[x as usize].parent {
                Some(p) => x = p,
                None => return false,
            }
        };
        // A track cam's part stays put on a body that may carry others (a tower's frame): its
        // own body only.
        let on_cam = |x: BodyId, c: &crate::cam::Cam| if c.travel.is_some() { x == c.cam } else { under(x, c.cam) };
        self.cams.iter().any(|c| (on_cam(a, c) && under(b, c.follower)) || (on_cam(b, c) && under(a, c.follower)))
    }

    /// The coordinates that move bodies `a` and `b` against each other: the joints on their ways
    /// up to the body both hang from, and whatever a loop, gear, rack, screw, swing gear, driving
    /// ring or drive ties to those (it moves with them). What carries both (a cart's travel under
    /// a bucket and its handle, the joints above them) moves them alike and is not among them.
    pub(crate) fn pair_coords(&self, a: BodyId, b: BodyId) -> Vec<usize> {
        let mut above_a = vec![a];
        let mut at = a;
        while let Some(p) = self.bodies[at as usize].parent {
            above_a.push(p);
            at = p;
        }
        let mut common = Some(b);
        while let Some(x) = common
            && !above_a.contains(&x)
        {
            common = self.bodies[x as usize].parent;
        }
        let mut out: Vec<usize> = Vec::new();
        for start in [a, b] {
            let mut at = start;
            while Some(at) != common {
                let body = &self.bodies[at as usize];
                out.extend([body.coord, body.slide_coord].into_iter().flatten());
                let Some(p) = body.parent else { break };
                at = p;
            }
        }
        // What is tied to them moves with them.
        let mut islands: Vec<usize> = out.iter().map(|&k| self.island_of[k]).collect();
        islands.sort_unstable();
        islands.dedup();
        let mut ties: Vec<Row> = Vec::new();
        for &ii in &islands {
            let isl = &self.islands[ii];
            ties.extend(isl.closures.iter().flat_map(|&ci| self.closure_rows(ci, false).0));
            ties.extend(self.coupling_rows(ii));
            ties.extend(self.rack_rows(ii, false));
            ties.extend(self.screw_rows(ii));
            ties.extend(self.driver_rows(ii, false));
            ties.extend(isl.swings.iter().flat_map(|&si| self.swing_rows(si, false)));
            ties.extend(isl.shifts.iter().flat_map(|&ri| self.shift_rows(ri)));
            ties.extend(isl.sliding.iter().flat_map(|&si| self.sliding_rows(si)));
        }
        loop {
            let found = out.len();
            for row in &ties {
                if row.coefs.iter().any(|(k, _)| out.contains(k)) {
                    for &(k, _) in &row.coefs {
                        if !out.contains(&k) {
                            out.push(k);
                        }
                    }
                }
            }
            if out.len() == found {
                break;
            }
        }
        out
    }

    /// The coordinates on `body`'s root path.
    fn root_coords(&self, mut body: BodyId) -> Vec<usize> {
        let mut out = Vec::new();
        while let Some(p) = self.bodies[body as usize].parent {
            let b = &self.bodies[body as usize];
            out.extend([b.coord, b.slide_coord].into_iter().flatten());
            body = p;
        }
        // (A floor's root joint is not one of the model's: its parts move against each other
        // as on a fixed frame.)
        out.retain(|&k| !self.floor_root(k));
        out
    }
}
