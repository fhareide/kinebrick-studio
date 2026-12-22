//! Joint limits (S05 §8): the travel of slides, from axle engagement and part data, plus user
//! overrides on any joint coordinate.
//!
//! A limit bounds a *value*: a joint coordinate, or the relative slide inside a slide or
//! cylindrical loop joint. Each value also has a velocity row (its rate as a linear function of
//! q̇), so the solver treats both the same way: a one-sided row in the velocity solve, a shortened
//! step when a value would overshoot, and clamping rows in the Newton projection.

use crate::{BodyId, ClosureKind, Mechanism};
use glam::DVec3;
use kb_connect::ConnectivityGraph;
use kb_partdata::FeatureR;
use std::collections::BTreeMap;

/// Contacts keep at least this much engagement (LDU); the same threshold S04 uses to find them.
const MIN_OVERLAP: f64 = 1.0;
/// How far a part may press into the next one on its line (LDU). Real parts have a little axial
/// play, and models drawn in Studio are often 1–2 LDU off: JK Brickworks' Robot Dreams has a 44809
/// on a crank of radius 20 between liftarms 40 apart, placed 1.24 LDU off centre.
pub(crate) const PLAY: f64 = 2.0;
/// The most a turn-and-slide joint may slide and still only turn: the play against the part on
/// each side and 1 LDU of gap in the model (LDU). An axle boxed in by parts on it either side of
/// its beam slides only this much, so it is a turn, with the slide left as play.
pub const PLAY_ONLY: f64 = 2.0 * PLAY + 1.0;
/// How far the limit scan looks along a slide (LDU).
const SCAN_RANGE: f64 = 2000.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LimitSource {
    /// The slide would pull an axle (or pin, or rod) out of a hole it runs in.
    Engagement,
    /// The slide would push a part into the next one on its line: an axle end into another axle
    /// in the same hole, or a bush, gear or beam on an axle into another part on that axle.
    Blocked,
    /// A `JointLimit` feature of a part (S03), e.g. a shock absorber's stroke.
    Data,
    /// A `0 !KINEBRICK LIMIT` line in the model (S13).
    Override,
    /// A driving ring fully home in a clutch gear's recess.
    Clutch,
    /// The part would run into another (graph part, if known): a `COLLIDE` part's travel.
    Collision(Option<u32>),
    /// A string: held to its length, a drum at the end of its string, a load at its pulley.
    String,
    /// A gear pressed into mesh with another (graph part of the other gear): the teeth stop it.
    Teeth(u32),
    /// A ball joint's socket: the ball's stem meets its rim.
    Socket,
    /// A pin at the end of the slot it rides in.
    SlotEnd,
}

/// What a limit bounds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LimitOn {
    /// A joint coordinate (rad for a revolute, LDU for a slide).
    Coord(usize),
    /// The slide of body `b` along a slide or cylindrical loop joint, relative to `a` (LDU); along
    /// a channel (a pin in a slot), across the pin.
    Closure(usize),
    /// Two joints on one line, together: an arm turning on a pin that turns in its hole (rad). The
    /// second coordinate counts with the sign (±1) its axis has against the first's.
    Coaxial(usize, usize, i8),
    /// String `ropes[i]`: how much longer its path is than it (LDU; at most 0).
    Rope(usize),
    /// Spring `springs[i]`'s length (LDU): a pump's piston stopped where the air is at its most.
    Spring(usize),
    /// Press mesh `presses[i]`: how far its gear centres are past their mesh distance (LDU; at
    /// least 0).
    Press(usize),
    /// A ball joint's tilt: the angle (rad) between the ball's stem and where it stood in the
    /// socket as built, from the joint's two tilt coordinates.
    Cone(usize, usize),
}

/// A bounded value: `lo ≤ value ≤ hi`, relative to the model's pose (where the value is 0).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limit {
    pub on: LimitOn,
    pub lo: f64,
    pub hi: f64,
    /// What sets each bound: (`lo`, `hi`).
    pub source: (LimitSource, LimitSource),
    /// The body that moves against the limit (for messages).
    pub body: BodyId,
}

impl Limit {
    /// Found, stopped by the next part on its line at both ends, and no longer than the play:
    /// see [`PLAY_ONLY`].
    pub fn is_play(&self) -> bool {
        self.source == (LimitSource::Blocked, LimitSource::Blocked) && self.hi - self.lo <= PLAY_ONLY
    }
}

/// One contact's engagement along a slide direction `d`, as the moving side shifts by `s`.
struct Engagement {
    /// The moving body has the male connector.
    moving_male: bool,
    /// ±1: the contact axis relative to `d`.
    sign: f64,
    male: (f64, f64),
    female: (f64, f64),
    /// Allowed engagement (LDU).
    min: f64,
    max: f64,
    /// The allowance comes from `JointLimit` data.
    data: bool,
}

/// Two parts on one line, one on each side of the slide: the moving one's extent along `d` and
/// the other's, which may overlap no more than they do in the model's pose.
struct Block {
    moving: (f64, f64),
    other: (f64, f64),
    max: f64,
}

impl Block {
    fn overlap(&self, s: f64) -> f64 {
        (self.moving.1 + s).min(self.other.1) - (self.moving.0 + s).max(self.other.0)
    }

    fn ok(&self, s: f64) -> bool {
        self.overlap(s) <= self.max + 1e-9
    }
}

impl Engagement {
    fn overlap(&self, s: f64) -> f64 {
        let shift = s * self.sign;
        let ((m0, m1), (f0, f1)) = if self.moving_male {
            ((self.male.0 + shift, self.male.1 + shift), self.female)
        } else {
            (self.male, (self.female.0 + shift, self.female.1 + shift))
        };
        m1.min(f1) - m0.max(f0)
    }

    fn ok(&self, s: f64) -> bool {
        let o = self.overlap(s);
        o >= self.min - 1e-9 && o <= self.max + 1e-9
    }
}

/// The travel `[lo, hi]` of body `moving` sliding along `d` relative to body `fixed`, and what
/// sets each end:
/// - every cylinder contact between them that runs along `d` keeps at least [`MIN_OVERLAP`] of
///   engagement, and stays within any `JointLimit` of its connectors;
/// - parts on one line (two holes on one axle, two axles in one hole), one of `moving` and one of
///   a body `held` along `d` with `fixed`, overlap no more than in the model: an axle stops at
///   the end of the next axle, a bush or gear at the beam it sits against (S04 §4.1).
///
/// `None` without such contacts.
pub(crate) fn slide_travel(
    graph: &ConnectivityGraph,
    parts: &[kb_connect::PartInst],
    moving: BodyId,
    fixed: BodyId,
    d: DVec3,
    held: &dyn Fn(BodyId) -> bool,
) -> Option<(f64, f64, (LimitSource, LimitSource))> {
    let mut checks = Vec::new();
    // Connectors on lines along `d`, keyed by the part and connector they share with the others
    // on that line (a male shared by its holes, a female by its axles): (body, extent along d).
    type Line = BTreeMap<(u32, u32), Vec<(BodyId, (f64, f64))>>;
    let (mut on_male, mut on_female) = (Line::new(), Line::new());
    for c in &graph.contacts {
        let along = c.dir.dot(d);
        if c.overlap <= 0.0 || along.abs() < 0.9998 {
            continue;
        }
        let extent = |r: (f64, f64)| {
            let (a, b) = (c.point.dot(d) + along * r.0, c.point.dot(d) + along * r.1);
            (a.min(b), a.max(b))
        };
        let (bm, bf) = (graph.cluster_of[c.male as usize], graph.cluster_of[c.female as usize]);
        on_male.entry((c.male, c.male_ci)).or_default().push((bf, extent(c.female_range)));
        if let Some(fci) = c.female_ci {
            on_female.entry((c.female, fci)).or_default().push((bm, extent(c.male_range)));
        }
    }
    let mut blocks = Vec::new();
    for line in on_male.values().chain(on_female.values()) {
        for &(_, m) in line.iter().filter(|x| x.0 == moving) {
            for &(_, o) in line.iter().filter(|x| x.0 != moving && held(x.0)) {
                let b = Block { moving: m, other: o, max: 0.0 };
                blocks.push(Block { max: b.overlap(0.0).max(0.0) + PLAY, ..b });
            }
        }
    }
    for c in &graph.contacts {
        let (cm, cf) = (graph.cluster_of[c.male as usize], graph.cluster_of[c.female as usize]);
        let moving_male = cm == moving && cf == fixed;
        if !(moving_male || (cf == moving && cm == fixed)) || c.overlap <= 0.0 {
            continue;
        }
        let along = c.dir.dot(d);
        if along.abs() < 0.9998 {
            continue;
        }
        let (mut min, mut max, mut from_data) = (MIN_OVERLAP, f64::INFINITY, false);
        for (part, ci) in [(c.male, Some(c.male_ci)), (c.female, c.female_ci)] {
            let Some(ci) = ci else { continue };
            let data = &parts[part as usize].data;
            for f in &data.features {
                if let FeatureR::JointLimit { conn, insert, .. } = f
                    && data.conns.get(ci as usize).is_some_and(|k| k.id == *conn)
                {
                    min = min.max(insert.0);
                    max = max.min(insert.1);
                    from_data = true;
                }
            }
        }
        checks.push(Engagement {
            moving_male,
            sign: along.signum(),
            male: c.male_range,
            female: c.female_range,
            min,
            max,
            data: from_data,
        });
    }
    let ok = |s: f64| checks.iter().all(|e| e.ok(s)) && blocks.iter().all(|b| b.ok(s));
    // What stops the slide just past `s`.
    let source = |s: f64| {
        if blocks.iter().any(|b| !b.ok(s)) {
            LimitSource::Blocked
        } else if checks.iter().any(|e| !e.ok(s) && e.data) {
            LimitSource::Data
        } else {
            LimitSource::Engagement
        }
    };
    if checks.is_empty() || !ok(0.0) {
        return None; // nothing to bound, or the model already breaks its own limits
    }
    // The allowed set is an interval around 0 (each engagement is concave in s): scan outward
    // for its edges, then bisect.
    let edge = |dir: f64| {
        let step = 0.5;
        let mut s = 0.0;
        while s < SCAN_RANGE {
            if !ok(dir * (s + step)) {
                let (mut good, mut bad) = (s, s + step);
                for _ in 0..40 {
                    let mid = 0.5 * (good + bad);
                    if ok(dir * mid) {
                        good = mid;
                    } else {
                        bad = mid;
                    }
                }
                return (dir * good, source(dir * bad));
            }
            s += step;
        }
        (dir * f64::INFINITY, LimitSource::Engagement)
    };
    let ((lo, lo_source), (hi, hi_source)) = (edge(-1.0), edge(1.0));
    Some((lo, hi, (lo_source, hi_source)))
}

impl Mechanism {
    /// Finds the travel limits of every slide: slide coordinates (prismatic and cylindrical tree
    /// joints) and slide or cylindrical loop joints.
    pub(crate) fn find_slide_limits(&mut self, graph: &ConnectivityGraph, parts: &[kb_connect::PartInst]) {
        // Bodies that cannot move along a line `d` relative to `fixed`: `fixed` itself, and the
        // bodies turning in it about a parallel axis without sliding (an axle in a beam's hole).
        let bodies = &self.bodies;
        let held_along = |fixed: BodyId, d: DVec3| {
            move |o: BodyId| {
                let x = &bodies[o as usize];
                o == fixed
                    || (x.parent == Some(fixed)
                        && x.slide.is_none()
                        && x.slide_coord.is_none()
                        && x.axis.is_some_and(|l| l.dir.dot(d).abs() > 0.9998))
            }
        };
        let mut found = Vec::new();
        for (b, body) in self.bodies.iter().enumerate() {
            let Some(p) = body.parent else { continue };
            let (k, d) = match (body.slide, body.coord, body.slide_coord, body.axis) {
                (Some(d), Some(k), _, None) => (k, d),
                (_, _, Some(k), Some(axis)) => (k, axis.dir),
                _ => continue,
            };
            if let Some((lo, hi, source)) = slide_travel(graph, parts, b as BodyId, p, d, &held_along(p, d)) {
                found.push(Limit { on: LimitOn::Coord(k), lo, hi, source, body: b as BodyId });
            }
        }
        for (ci, c) in self.closures.iter().enumerate() {
            if matches!(c.kind, ClosureKind::Slide | ClosureKind::Cylindrical)
                && let Some((lo, hi, source)) = slide_travel(graph, parts, c.b, c.a, c.line.dir, &held_along(c.a, c.line.dir))
            {
                found.push(Limit { on: LimitOn::Closure(ci), lo, hi, source, body: c.b });
            }
        }
        // A pin stops at its slot's ends.
        for ch in &graph.channels {
            let Some((lo, hi)) = ch.ends else { continue };
            let (a, b) = (graph.cluster_of[ch.sides.0 as usize], graph.cluster_of[ch.roller as usize]);
            let ci = self
                .closures
                .iter()
                .position(|c| (c.a, c.b) == (a, b) && matches!(c.kind, ClosureKind::Channel { .. }) && c.line == ch.axis);
            if let Some(ci) = ci {
                found.push(Limit { on: LimitOn::Closure(ci), lo, hi, source: (LimitSource::SlotEnd, LimitSource::SlotEnd), body: b });
            }
        }
        found.extend(self.cone_limits(crate::BALL_CONE));
        self.limits = found;
    }

    /// A cone limit for every ball joint in the tree: its socket tilts at most `cone` (rad) from
    /// where it is built.
    fn cone_limits(&self, cone: f64) -> Vec<Limit> {
        self.ball_joints
            .iter()
            .filter_map(|j| {
                let (k1, k2) = (self.bodies[j.tilt.0 as usize].coord?, self.bodies[j.tilt.1 as usize].coord?);
                Some(Limit {
                    on: LimitOn::Cone(k1, k2),
                    lo: -1.0,
                    hi: cone,
                    source: (LimitSource::Socket, LimitSource::Socket),
                    body: j.child,
                })
            })
            .collect()
    }

    /// Sets how far every ball joint's socket tilts from where it is built (rad).
    pub fn set_ball_cone(&mut self, cone: f64) {
        self.limits.retain(|l| !matches!(l.on, LimitOn::Cone(..)));
        let cones = self.cone_limits(cone);
        self.limits.extend(cones);
        self.rebuild_islands();
    }

    /// Whether limit `l` is the slide of a turn-and-slide joint (an axle in a round hole) that has
    /// only play ([`Limit::is_play`]): the joint only turns, so lists name it a turn and leave
    /// the limit out. The solver keeps the limit, so the part can't drift along.
    pub fn limit_is_play(&self, l: &Limit) -> bool {
        l.is_play()
            && match l.on {
                LimitOn::Coord(k) => self.bodies.get(l.body as usize).is_some_and(|b| b.slide_coord == Some(k)),
                LimitOn::Closure(ci) => self.closures.get(ci).is_some_and(|c| c.kind == ClosureKind::Cylindrical),
                _ => false,
            }
    }

    /// Whether bodies `a` and `b` (connectivity clusters) are joined by a turn-and-slide joint
    /// whose slide is only play ([`Mechanism::limit_is_play`]).
    pub fn slide_is_play(&self, a: BodyId, b: BodyId) -> bool {
        let pair = |x: BodyId, y: BodyId| (x, y) == (a, b) || (y, x) == (a, b);
        self.limits.iter().filter(|l| self.limit_is_play(l)).any(|l| match l.on {
            LimitOn::Coord(_) => self.bodies[l.body as usize].parent.is_some_and(|p| pair(l.body, p)),
            LimitOn::Closure(ci) => pair(self.closures[ci].a, self.closures[ci].b),
            _ => false,
        })
    }

    /// Sets a limit on a joint coordinate (replacing any limit on it). `None` removes it.
    pub fn set_coord_limit(&mut self, coord: usize, limit: Option<(f64, f64)>, source: LimitSource) {
        self.set_coord_limit_from(coord, limit, (source, source));
    }

    /// Sets a limit on two coaxial joints' turn together ([`LimitOn::Coaxial`]), replacing any on
    /// them; `None` removes it.
    pub fn set_coaxial_limit(&mut self, k1: usize, k2: usize, sign: i8, limit: Option<(f64, f64)>, source: LimitSource) {
        self.limits.retain(|l| !matches!(l.on, LimitOn::Coaxial(a, b, _) if (a, b) == (k1, k2) || (a, b) == (k2, k1)));
        if let Some((lo, hi)) = limit {
            let body = self.coord_body[k2];
            self.limits.push(Limit { on: LimitOn::Coaxial(k1, k2, sign), lo, hi, source: (source, source), body });
        }
        self.rebuild_islands();
    }

    /// Like [`Mechanism::set_coord_limit`], with what sets each end.
    pub fn set_coord_limit_from(&mut self, coord: usize, limit: Option<(f64, f64)>, source: (LimitSource, LimitSource)) {
        self.limits.retain(|l| l.on != LimitOn::Coord(coord));
        if let Some((lo, hi)) = limit {
            let body = self.coord_body[coord];
            self.limits.push(Limit { on: LimitOn::Coord(coord), lo, hi, source, body });
        }
        self.rebuild_islands();
    }
}
