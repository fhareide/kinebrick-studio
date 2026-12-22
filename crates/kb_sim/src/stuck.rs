//! Driven parts that don't follow their speed while playing, and the contacts holding them back:
//! what the Play notice suggests fixes for (letting two parts pass through each other, a part
//! with no weight or no contacts, contacts off).

use crate::timeline::{Target, Timeline};
use kb_mech::{BodyId, Mechanism};
use std::f64::consts::TAU;

/// How long (s of the run) a driven part must lag before it counts as stuck.
const AFTER: f64 = 0.4;
/// A part moving slower than this share of its speed doesn't follow it.
const SHARE: f64 = 0.1;
/// The most stops named as holding one part (the ones nearest it first).
const MOST: usize = 3;

/// Watches the driven parts as the run goes on ([`Watch::update`] after each step).
#[derive(Debug, Clone, Default)]
pub struct Watch {
    /// Driven bodies lagging behind their speed, and for how long (s).
    slow: Vec<(BodyId, f64)>,
    last_t: f64,
}

/// A driven part that has lagged behind its speed for a while.
#[derive(Debug, Clone, PartialEq)]
pub struct Stuck {
    pub body: BodyId,
    /// The touching part pairs (graph parts) that may hold it, nearest it first: stops on the
    /// part itself, then on what it carries, then the rest of what moves with it.
    pub holds: Vec<(u32, u32)>,
}

impl Watch {
    /// After a step: which driven parts lag behind their speed on `timeline`. A jump in time (a
    /// reset, a scrub) starts over.
    pub fn update(&mut self, mech: &Mechanism, timeline: &Timeline) {
        let dt = mech.t - self.last_t;
        self.last_t = mech.t;
        if !(0.0..=0.5).contains(&dt) {
            self.slow.clear();
            return;
        }
        if dt == 0.0 {
            return;
        }
        let at = timeline.position(mech.t);
        let mut now = Vec::new();
        for tr in timeline.tracks.iter().filter(|t| t.on && !t.paused) {
            let v = timeline.speed_of(tr, at);
            let (body, want) = match tr.target {
                Target::Part { body, .. } => {
                    let Some(b) = mech.bodies.get(body as usize) else { continue };
                    (body, if b.axis.is_some() { v * TAU / 60.0 } else { v })
                }
                Target::Motor(i) if !timeline.wired.contains_key(&i) => {
                    let Some(m) = mech.motors.get(i) else { continue };
                    // Only a motor turning its output against the frame reads as the output's own
                    // speed.
                    if m.housing != mech.ground {
                        continue;
                    }
                    (m.output, m.rpm * TAU / 60.0 * v)
                }
                _ => continue,
            };
            if want.abs() < 1e-6 {
                continue;
            }
            let Some(got) = mech.relative_speed(body) else { continue };
            // Turning the wrong way counts as lagging too.
            if got * want.signum() < SHARE * want.abs() {
                let was = self.slow.iter().find(|s| s.0 == body).map_or(0.0, |s| s.1);
                now.push((body, was + dt));
            }
        }
        self.slow = now;
    }

    /// Forgets what lagged (the run stopped).
    pub fn clear(&mut self) {
        self.slow.clear();
    }

    /// The driven parts stuck now, with the touching parts that may hold them. Only parts held by
    /// a contact count: what jams on a limit or a binding linkage is reported elsewhere.
    pub fn stuck(&self, mech: &Mechanism) -> Vec<Stuck> {
        let live: Vec<usize> = (0..mech.stops.len()).filter(|&si| mech.live_stop(si)).collect();
        if live.is_empty() {
            return Vec::new();
        }
        let mut out = Vec::new();
        for &(body, t) in &self.slow {
            if t < AFTER {
                continue;
            }
            // Rank each stop by how near the driven part it is: on it (0), on what it carries (1),
            // on what moves with it (2).
            let carried = |x: BodyId| {
                let mut b = Some(x);
                while let Some(y) = b {
                    if y == body {
                        return true;
                    }
                    b = mech.bodies[y as usize].parent;
                }
                false
            };
            let island = mech.bodies[body as usize].coord.and_then(|c| mech.island_of.get(c)).copied();
            let with =
                |x: BodyId| mech.bodies[x as usize].coord.and_then(|c| mech.island_of.get(c)).copied().is_some_and(|i| Some(i) == island);
            let rank = |x: BodyId| {
                if x == body {
                    Some(0)
                } else if carried(x) {
                    Some(1)
                } else if with(x) {
                    Some(2)
                } else {
                    None
                }
            };
            let mut near: Vec<(u8, (u32, u32))> = live
                .iter()
                .filter_map(|&si| {
                    let s = &mech.stops[si];
                    let r = match (rank(s.a), rank(s.b)) {
                        (Some(a), Some(b)) => a.min(b),
                        (Some(a), None) | (None, Some(a)) => a,
                        (None, None) => return None,
                    };
                    Some((r, s.parts))
                })
                .collect();
            near.sort_by_key(|&(r, (a, b))| (r, a.min(b), a.max(b)));
            let mut holds: Vec<(u32, u32)> = Vec::new();
            for (_, (a, b)) in near {
                if !holds.iter().any(|&(x, y)| (x, y) == (a, b) || (y, x) == (a, b)) {
                    holds.push((a, b));
                }
            }
            holds.truncate(MOST);
            if !holds.is_empty() {
                out.push(Stuck { body, holds });
            }
        }
        out
    }
}
