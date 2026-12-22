//! Running a ball setup on a [`BallWorld`]: sources drop balls (steady or in batches), sinks count
//! them out (and in loop mode hand them back to the source), and the meters keep score:
//! delivered per sink, escaped, jammed (S08 §6).

use crate::setup::{BallSetup, Zone};
use crate::{BallWorld, LDU, StepReport};
use rapier3d_f64::prelude::RigidBodyHandle;
use std::collections::{HashMap, HashSet};

/// Below this speed (m/s) a ball is still (S08 §6: 1 mm/s).
const STILL_SPEED: f64 = 0.001;
/// A kept ball (in a sink or on the floor) this slow (m/s) for [`SETTLE_AFTER`] s is frozen.
const SETTLE_SPEED: f64 = 0.01;
const SETTLE_AFTER: f64 = 0.25;
/// Damping (per second) of a kept ball once it is in a sink or on the floor, so it settles soon.
const SETTLE_DAMPING: f64 = 6.0;
/// Thickness (LDU) of a kept sink's walls and floor.
pub const SINK_WALL: f64 = 4.0;
/// Still this long outside a bin, a ball is jammed (s).
const JAM_AFTER: f64 = 5.0;
/// The window for balls per minute (s).
const RATE_WINDOW: f64 = 60.0;

/// What happened so far.
#[derive(Debug, Clone, Default)]
pub struct Meters {
    pub spawned: usize,
    /// Per sink: the times (s) balls arrived.
    pub delivered: Vec<Vec<f64>>,
    /// Time and place (model LDU) of each escape: out of the world, or onto the table outside a
    /// bin (spilled).
    pub escaped: Vec<(f64, [f64; 3])>,
    /// Time and place of each ball that got stuck (once per ball).
    pub jammed: Vec<(f64, [f64; 3])>,
    /// Balls stuck right now.
    pub jammed_now: usize,
}

impl Meters {
    pub fn delivered_total(&self) -> usize {
        self.delivered.iter().map(Vec::len).sum()
    }

    /// Balls per minute into all sinks over the last 60 s (or since the first delivery, while
    /// there is less than a minute of it).
    pub fn per_minute(&self, now: f64) -> f64 {
        let from = (now - RATE_WINDOW).max(0.0);
        let first = self.delivered.iter().flatten().copied().fold(f64::MAX, f64::min);
        if first > now {
            return 0.0;
        }
        let n = self.delivered.iter().flatten().filter(|&&t| t > from).count();
        let span = (now - from.max(first)).max(1.0);
        n as f64 * 60.0 / span
    }
}

/// Feeds a setup into a world, step by step.
#[derive(Debug)]
pub struct Feeder {
    pub setup: BallSetup,
    /// Balls reaching a sink go back to the first source.
    pub looped: bool,
    /// Balls reaching a sink stay in it, counted once ([`Feeder::is_delivered`]), instead of
    /// being taken out (a level shows them in the goal). The sinks get walls and a floor, open at
    /// the top, and a ball that has settled in one is frozen. Not with `looped`.
    pub keep_delivered: bool,
    pub meters: Meters,
    /// Per source: balls still to drop (`None`: no limit), balls owed now, the next drop time.
    stock: Vec<Option<usize>>,
    owed: Vec<usize>,
    next: Vec<f64>,
    /// Per source: drops so far (spreads the drop points).
    drops: Vec<u64>,
    still: HashMap<RigidBodyHandle, f64>,
    flagged: HashSet<RigidBodyHandle>,
    /// With `keep_delivered`: the balls that reached a sink, how long each has been settling,
    /// those frozen, and whether the sinks have their walls yet.
    arrived: HashSet<RigidBodyHandle>,
    /// With [`BallPhysics::keep_on_floor`](crate::BallPhysics::keep_on_floor): the balls that fell
    /// onto the floor and stay there (counted as escaped once).
    floored: HashSet<RigidBodyHandle>,
    settling: HashMap<RigidBodyHandle, f64>,
    frozen: HashSet<RigidBodyHandle>,
    walled: bool,
}

impl Feeder {
    pub fn new(setup: BallSetup, looped: bool) -> Self {
        let n = setup.sources.len();
        Self {
            stock: setup.sources.iter().map(|s| s.count).collect(),
            owed: vec![0; n],
            next: vec![0.0; n],
            drops: vec![0; n],
            meters: Meters { delivered: vec![Vec::new(); setup.sinks.len()], ..Default::default() },
            setup,
            looped,
            keep_delivered: false,
            still: HashMap::new(),
            flagged: HashSet::new(),
            arrived: HashSet::new(),
            floored: HashSet::new(),
            settling: HashMap::new(),
            frozen: HashSet::new(),
            walled: false,
        }
    }

    /// Whether ball `h` is delivered and frozen (no longer simulated).
    pub fn is_frozen(&self, h: RigidBodyHandle) -> bool {
        self.frozen.contains(&h)
    }

    /// Balls reaching a sink stay in it: a level, or the builder's
    /// [`keep_in_sink`](crate::BallPhysics::keep_in_sink); never in loop mode.
    fn keeps(&self, world: &BallWorld) -> bool {
        (self.keep_delivered || world.physics().keep_in_sink) && !self.looped
    }

    /// Kept balls at rest are frozen: always in a level, else as the builder's
    /// [`freeze_at_rest`](crate::BallPhysics::freeze_at_rest) says.
    fn freezes(&self, world: &BallWorld) -> bool {
        self.keep_delivered || world.physics().freeze_at_rest
    }

    /// Whether ball `h` fell onto the floor and stays there
    /// ([`keep_on_floor`](crate::BallPhysics::keep_on_floor)).
    pub fn is_on_floor(&self, h: RigidBodyHandle) -> bool {
        self.floored.contains(&h)
    }

    /// Balls kept in the sinks, kept on the floor, and frozen (of either).
    pub fn kept(&self) -> (usize, usize, usize) {
        (self.arrived.len(), self.floored.len(), self.frozen.len())
    }

    /// Whether ball `h` reached a sink and was kept ([`Feeder::keep_delivered`]).
    pub fn is_delivered(&self, h: RigidBodyHandle) -> bool {
        self.arrived.contains(&h)
    }

    /// Call after each [`BallWorld::step`] with its report.
    pub fn after_step(&mut self, world: &mut BallWorld, report: &StepReport) {
        let now = world.time;
        let (keeps, freezes, floors) = (self.keeps(world), self.freezes(world), world.physics().keep_on_floor);
        if keeps && !self.walled {
            for z in &self.setup.sinks {
                world.add_box(z, SINK_WALL);
            }
            self.walled = true;
        }
        for (e, h) in report.escaped.iter().zip(&report.escaped_handles) {
            // A delivered ball that falls out later was still delivered; one on the floor was
            // counted when it landed.
            let counted = self.arrived.remove(h) | self.floored.remove(h);
            self.settling.remove(h);
            self.frozen.remove(h);
            if !counted {
                self.meters.escaped.push((now, *e));
            }
        }
        // Sinks and jams.
        let r = world.radius / LDU;
        // A ball this low is on the table.
        let table = world.table_y().map(|y| y - r - 2.0);
        let mut gone = Vec::new();
        let mut spilled = Vec::new();
        let mut jammed_now = 0;
        let mut settled = Vec::new();
        for (b, p) in world.balls.iter().zip(world.ball_positions()) {
            if self.arrived.contains(&b.handle) || self.floored.contains(&b.handle) {
                if freezes && !self.frozen.contains(&b.handle) {
                    let t = self.settling.entry(b.handle).or_insert(0.0);
                    *t = if world.world.bodies[b.handle].linvel().length() < SETTLE_SPEED { *t + crate::DT } else { 0.0 };
                    if *t >= SETTLE_AFTER {
                        settled.push(b.handle);
                    }
                }
                continue;
            }
            if let Some(k) = self.setup.sinks.iter().position(|z| z.contains(p)) {
                gone.push((b.handle, k));
                continue;
            }
            let rest = self.setup.bins.iter().chain(&self.setup.sinks).any(|z| grown(z, r).contains(p));
            if !rest && table.is_some_and(|y| p[1] >= y) {
                spilled.push((b.handle, p));
                continue;
            }
            let t = self.still.entry(b.handle).or_insert(0.0);
            if !rest && world.world.bodies[b.handle].linvel().length() < STILL_SPEED {
                *t += crate::DT;
            } else {
                *t = 0.0;
            }
            if *t >= JAM_AFTER {
                jammed_now += 1;
                if self.flagged.insert(b.handle) {
                    self.meters.jammed.push((now, p));
                }
            }
        }
        self.meters.jammed_now = jammed_now;
        for h in settled {
            world.freeze_ball(h);
            self.settling.remove(&h);
            self.frozen.insert(h);
        }
        for (h, k) in gone {
            if keeps {
                self.arrived.insert(h);
                world.damp_ball(h, SETTLE_DAMPING);
            } else {
                world.remove_ball(h);
            }
            self.still.remove(&h);
            self.meters.delivered[k].push(now);
            if self.looped
                && let Some(Some(s)) = self.stock.first_mut()
            {
                *s += 1;
            }
        }
        for (h, p) in spilled {
            if floors {
                self.floored.insert(h);
                world.damp_ball(h, SETTLE_DAMPING);
            } else {
                world.remove_ball(h);
            }
            self.still.remove(&h);
            self.meters.escaped.push((now, p));
        }
        for h in &report.escaped_handles {
            self.still.remove(h);
        }
        // Sources: what is due now, then drop what fits.
        for i in 0..self.setup.sources.len() {
            let src = &self.setup.sources[i];
            let rate = src.rate.max(1e-6);
            let per = src.batch.unwrap_or(1).max(1);
            while now >= self.next[i] {
                let n = match self.stock[i] {
                    Some(s) => per.min(s),
                    None => per,
                };
                if let Some(s) = &mut self.stock[i] {
                    *s -= n;
                }
                if src.batch.is_some() && self.owed[i] == 0 {
                    // A new batch stacks from the bottom layer again.
                    self.drops[i] = 0;
                }
                self.owed[i] += n;
                self.next[i] += per as f64 / rate;
                if n == 0 {
                    // Nothing left: look again in a step (loop mode may hand balls back).
                    self.next[i] = now + crate::DT;
                    break;
                }
            }
            let mut tries = 0;
            let max_tries = self.owed[i] + 8;
            while self.owed[i] > 0 && tries < max_tries {
                tries += 1;
                let at = drop_point(src, self.drops[i], src.batch.is_some(), r);
                self.drops[i] += 1;
                if world.ball_positions().any(|p| dist2(p, at) < (2.0 * r + 1.0).powi(2)) {
                    continue;
                }
                world.drop_ball(at);
                self.owed[i] -= 1;
                self.meters.spawned += 1;
            }
        }
    }

    /// Balls waiting to be dropped (the drop area was full).
    pub fn owed(&self) -> usize {
        self.owed.iter().sum()
    }
}

fn dist2(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|k| (a[k] - b[k]).powi(2)).sum()
}

fn grown(z: &Zone, by: f64) -> Zone {
    Zone { lo: z.lo.map(|x| x - by), hi: z.hi.map(|x| x + by) }
}

/// The `k`-th drop point of a source. Batches stack balls on a grid in layers going up; a steady
/// feed spreads them over the area (a low-discrepancy sequence).
fn drop_point(src: &crate::setup::Source, k: u64, batch: bool, r: f64) -> [f64; 3] {
    let s = src.spread.max(0.0);
    if batch {
        let pitch = 2.0 * r + 2.0;
        let side = ((2.0 * s / pitch).floor() as u64 + 1).max(1);
        let layer_n = side * side;
        let (layer, i) = (k / layer_n % 64, k % layer_n);
        let (gx, gz) = (i % side, i / side);
        let off = |g: u64| if side == 1 { 0.0 } else { -s + g as f64 * (2.0 * s / (side - 1) as f64) };
        // A little off the grid (less than half the 2 LDU gap): balls stacked exactly on top of
        // each other would balance there, which real ones never do.
        let nudge = |a: f64| (((k as f64 + 1.0) * a).fract() * 2.0 - 1.0) * 0.9;
        [src.at[0] + off(gx) + nudge(0.618_033_988_75), src.at[1] - layer as f64 * pitch, src.at[2] + off(gz) + nudge(0.754_877_666_25)]
    } else {
        let f = |a: f64| ((k as f64 + 1.0) * a).fract() * 2.0 - 1.0;
        [src.at[0] + f(0.618_033_988_75) * s, src.at[1], src.at[2] + f(0.754_877_666_25) * s]
    }
}
