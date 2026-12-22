//! Driving rings (plan `docs/plans/driving-rings.md`).
//!
//! A driving ring turns with its axle (keyed on a ridged extension) and slides along it. Pushed
//! into a clutch gear's recess far enough, it locks that gear to the axle; in between, both gears
//! on either side turn freely (neutral). The ring is moved by a changeover catch whose tongue rides
//! in its groove (a fork channel, `kb_connect::channels::find_forks`), so turning the catch's
//! lever slides it. The lock is a 1:1 row between the axle and the gear, active only while engaged;
//! a limit on the ring's slide stops it when it is fully home in a recess.

use crate::{BodyId, Coupling, Limit, LimitOn, LimitSource, Mechanism, find_carrier};
use glam::DVec3;
use kb_connect::{ConnectivityGraph, Line3, PartInst};
use kb_partdata::FeatureR;

/// A clutch face counts for a ring only this far beyond the ring's end (LDU).
const REACH: f64 = 20.0;
/// A clutch face this far off the ring's axis is still on it (LDU): the ring sits a little loose
/// on its extension (0.44 LDU in Ball Factory V3), and gears on the axle a little apart.
const AXIS_SLOP: f64 = 1.5;
/// An engaged ring lets go only this much short of its engage depth (LDU), so it does not chatter.
const HYSTERESIS: f64 = 1.0;

/// Which gear a ring locks to its axle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShiftState {
    Neutral,
    /// Engaged with side 0 (towards −`dir`) or side 1 (towards +`dir`).
    Engaged(usize),
}

/// A clutch gear beside a ring.
#[derive(Debug, Clone)]
pub struct ClutchSide {
    pub gear: BodyId,
    /// Graph part of the gear.
    pub part: u32,
    /// From the ring's end to the clutch face at rest (LDU; negative if modelled inside it).
    pub gap: f64,
    pub engage: f64,
    pub depth: f64,
    /// The 1:1 row between the axle and the gear while engaged.
    pub coupling: Coupling,
}

#[derive(Debug, Clone)]
pub struct DrivingRing {
    /// Graph part of the ring.
    pub part: u32,
    pub ring: BodyId,
    /// The body the ring slides on (it turns with it).
    pub axle: BodyId,
    /// Groove centre and ring axis (rest coordinates).
    pub center: DVec3,
    pub dir: DVec3,
    /// Clutch gears by side: `[−dir, +dir]`.
    pub sides: [Option<ClutchSide>; 2],
    pub state: ShiftState,
}

impl DrivingRing {
    /// How far the ring has entered side `k`'s recess at slide offset `s` (LDU, negative while short
    /// of the face).
    pub fn insertion(&self, k: usize, s: f64) -> Option<f64> {
        let side = self.sides[k].as_ref()?;
        Some(if k == 1 { s } else { -s } - side.gap)
    }

    /// The state the ring is in at offset `s`, coming from `self.state`.
    fn state_at(&self, s: f64) -> ShiftState {
        let engaged = |k: usize, slack: f64| self.insertion(k, s).zip(self.sides[k].as_ref()).is_some_and(|(i, c)| i >= c.engage - slack);
        match self.state {
            ShiftState::Engaged(k) if engaged(k, HYSTERESIS) => self.state,
            _ => (0..2).find(|&k| engaged(k, 0.0)).map_or(ShiftState::Neutral, ShiftState::Engaged),
        }
    }
}

/// Finds every driving ring on a slide with a clutch gear beside it, and the stops at full
/// engagement (pushed onto `m.limits`).
pub(crate) fn detect(m: &mut Mechanism, graph: &ConnectivityGraph, parts: &[PartInst]) -> Vec<DrivingRing> {
    let clutches: Vec<(u32, DVec3, DVec3, f64, f64)> = parts
        .iter()
        .enumerate()
        .flat_map(|(pi, p)| {
            p.data.features.iter().filter_map(move |f| match f {
                FeatureR::Clutch { center, axis, engage, depth, .. } => {
                    Some((pi as u32, p.xform.transform_point3(*center), (p.xform.matrix3 * *axis).normalize(), *engage, *depth))
                }
                _ => None,
            })
        })
        .collect();
    let mut out = Vec::new();
    for (pi, p) in parts.iter().enumerate() {
        for f in &p.data.features {
            let FeatureR::DrivingRing { center, axis, half_length, .. } = f else { continue };
            let ring = graph.cluster_of[pi];
            let body = &m.bodies[ring as usize];
            let (Some(axle), Some(_)) = (body.parent, body.slide) else { continue };
            let (c, a) = (p.xform.transform_point3(*center), (p.xform.matrix3 * *axis).normalize());
            let line = Line3 { point: c, dir: a };
            let mut sides: [Option<ClutchSide>; 2] = [None, None];
            for &(part, fc, fa, engage, depth) in &clutches {
                let gear = graph.cluster_of[part as usize];
                // On the ring's axis, facing it, on a body of its own.
                if gear == ring || gear == axle || !line.same_as(&Line3 { point: fc, dir: fa }, AXIS_SLOP) || fa.dot(c - fc) <= 0.0 {
                    continue;
                }
                let t = (fc - c).dot(a);
                let k = usize::from(t > 0.0);
                let gap = t.abs() - half_length;
                if gap < -depth || gap > REACH || sides[k].as_ref().is_some_and(|s| s.gap <= gap) {
                    continue;
                }
                let (carrier, carrier_exact) = find_carrier(&m.bodies, &m.closures, axle, &line, gear, &line);
                let coupling = Coupling {
                    mesh: usize::MAX,
                    a: axle,
                    b: gear,
                    a_axis: a,
                    b_axis: a,
                    a_line: line,
                    b_line: line,
                    ratio: 1.0,
                    carrier,
                    carrier_exact,
                    worm: false,
                    clutch: false,
                };
                sides[k] = Some(ClutchSide { gear, part, gap, engage, depth, coupling });
            }
            if sides.iter().all(Option::is_none) {
                continue;
            }
            let mut r = DrivingRing { part: pi as u32, ring, axle, center: c, dir: a, sides, state: ShiftState::Neutral };
            r.state = r.state_at(0.0);
            // Stops: fully home in a recess. The ring's slide coordinate runs along its own slide
            // direction, which may point either way along the axis.
            if let (Some(k), Some(d)) = (m.bodies[ring as usize].coord, m.bodies[ring as usize].slide) {
                let sign = d.dot(a).signum();
                let hi = r.sides[1].as_ref().map_or(f64::INFINITY, |s| s.gap + s.depth);
                let lo = r.sides[0].as_ref().map_or(f64::NEG_INFINITY, |s| -(s.gap + s.depth));
                let (lo, hi) = if sign > 0.0 { (lo, hi) } else { (-hi, -lo) };
                m.limits.push(Limit { on: LimitOn::Coord(k), lo, hi, source: (LimitSource::Clutch, LimitSource::Clutch), body: ring });
            }
            out.push(r);
        }
    }
    out
}

impl Mechanism {
    /// The slide offset of ring `ri` along its axis from where it was modelled (LDU).
    pub fn shift_offset(&self, ri: usize) -> f64 {
        let r = &self.shifts[ri];
        let rel = self.poses[r.axle as usize].inverse() * self.poses[r.ring as usize];
        (rel.transform_point3(r.center) - r.center).dot(r.dir)
    }

    /// How fast ring `ri` slides along its axis relative to the axle (LDU/s).
    pub fn shift_rate(&self, ri: usize) -> f64 {
        let r = &self.shifts[ri];
        let x = self.poses[r.ring as usize].transform_point3(r.center);
        let dir = self.poses[r.axle as usize].matrix3 * r.dir;
        (self.point_velocity(r.ring, x) - self.point_velocity(r.axle, x)).dot(dir)
    }

    /// The body that moves ring `ri`: the changeover catch whose tongue rides in its groove (the
    /// other side of a fork channel), if it has a joint coordinate to turn.
    pub fn shift_lever(&self, ri: usize) -> Option<BodyId> {
        let ring = self.shifts[ri].ring;
        self.closures.iter().find_map(|c| match c.kind {
            crate::ClosureKind::Channel { .. } if c.a == ring && self.bodies[c.b as usize].coord.is_some() => Some(c.b),
            _ => None,
        })
    }

    /// Turns ring `ri`'s lever until the ring is in `want` (fully home for a side, centred for
    /// neutral), as a hand on the lever would. False if it has no lever or does not get there.
    pub fn shift_to(&mut self, ri: usize, want: ShiftState) -> bool {
        let Some(lever) = self.shift_lever(ri) else { return false };
        let goal = match want {
            ShiftState::Neutral => 0.0,
            ShiftState::Engaged(k) => match &self.shifts[ri].sides[k] {
                Some(s) => (s.gap + s.depth) * if k == 1 { 1.0 } else { -1.0 },
                None => return false,
            },
        };
        const DT: f64 = 1.0 / 240.0;
        // Which way to turn the lever: probe the ring's rate for a forward turn, and for a backward
        // one when forward runs into a stop.
        self.set_driver(lever, 1.0);
        let mut per_rad = self.shift_rate(ri);
        if per_rad.abs() < 1e-6 {
            self.set_driver(lever, -1.0);
            per_rad = -self.shift_rate(ri);
        }
        if per_rad.abs() < 1e-6 {
            self.remove_driver(lever);
            return false;
        }
        let mut last = f64::NAN;
        let mut stuck = 0;
        for _ in 0..4_000 {
            let at = self.shift_offset(ri);
            let left = goal - at;
            // Not moving any more: at the stop (fully home), or held by something else.
            stuck = if (at - last).abs() < 1e-5 { stuck + 1 } else { 0 };
            last = at;
            if left.abs() < 0.05 || stuck >= 5 {
                break;
            }
            // At most 1 rad/s, slower near the goal so it does not overshoot. Only the speed
            // changes: the islands stay as they are (a state change in `step` rebuilds them).
            let speed = (left / per_rad / DT).clamp(-1.0, 1.0);
            if let Some(d) = self.drivers.iter_mut().find(|d| d.body == lever) {
                d.speed = speed;
            }
            self.step(DT);
        }
        self.remove_driver(lever);
        self.shifts[ri].state == want
    }

    /// The detent nearest ring `ri`'s offset: fully home on a side, or centred.
    pub fn nearest_detent(&self, ri: usize) -> ShiftState {
        let s = self.shift_offset(ri);
        let r = &self.shifts[ri];
        let home = |k: usize| r.sides[k].as_ref().map(|c| (c.gap + c.depth) * if k == 1 { 1.0 } else { -1.0 });
        [(ShiftState::Neutral, Some(0.0)), (ShiftState::Engaged(0), home(0)), (ShiftState::Engaged(1), home(1))]
            .into_iter()
            .filter_map(|(st, at)| at.map(|a| (st, (a - s).abs())))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map_or(ShiftState::Neutral, |(st, _)| st)
    }

    /// After the hand lets go of `lever`: the rings it moves click into their nearest detent, so a
    /// ring never rests half engaged. True if any moved.
    pub fn settle_shifts(&mut self, lever: BodyId) -> bool {
        let mut moved = false;
        for ri in 0..self.shifts.len() {
            if self.shift_lever(ri) == Some(lever) {
                let want = self.nearest_detent(ri);
                moved |= self.shift_to(ri, want);
            }
        }
        moved
    }

    /// Puts each ring in the state its offset gives. True if any changed (rebuild the islands).
    pub(crate) fn update_shifts(&mut self) -> bool {
        let mut changed = false;
        for ri in 0..self.shifts.len() {
            let s = self.shift_offset(ri);
            let next = self.shifts[ri].state_at(s);
            if next != self.shifts[ri].state {
                self.shifts[ri].state = next;
                changed = true;
            }
        }
        changed
    }
}
