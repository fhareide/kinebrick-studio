//! A ball run in the app (P7a B3). First a worker prepares it: bin detection, and the setup saved
//! for the model (its `!KINEBRICK` lines or the sidecar). Without a saved setup the user picks where
//! to pour. Then a worker owns a copy of the mechanism and the ball world and steps both in real
//! time, or as fast as it can when that is too slow. The UI takes the latest frame: the
//! mechanism's pose, the balls and the meters.

use crate::balls;
use glam::DAffine3;
use kb_mech::Mechanism;
use kb_physics::{BallSetup, BallWorld, Bin, BodyMesh, DT, Feeder, Meters, Sidecar};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, Sender, TryRecvError, channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// What a run starts from.
#[derive(Debug, Clone)]
pub struct RunInput {
    pub mech: Mechanism,
    /// Each body's triangles at rest (model LDU).
    pub meshes: Vec<BodyMesh>,
    pub radius: f64,
    pub mass_g: f64,
    /// The setup in the model's own lines, if any.
    pub model_setup: Option<BallSetup>,
    pub path: PathBuf,
    /// *Real motors*: the balls load them (plan p6-dynamics §2.6).
    pub real: Option<crate::real_motors::RealMotors>,
    /// The model is a level: balls that reach a sink stay there (not in loop mode).
    pub level: bool,
    /// The builder's ball settings (sub-steps, materials, speed limit).
    pub physics: kb_physics::BallPhysics,
    /// A hash of the model's files as they are now (edits too): with the meshes and the run's own
    /// settings it keys the run's cache on disk ([`BallRun::start_cached`]). 0 when unknown.
    pub model_key: u64,
}

/// A run made ready (on a worker): the input, bin detection, and the setup saved for the model
/// (its own lines, else the sidecar's entry), if any.
#[derive(Debug, Clone)]
pub struct Prepared {
    pub input: RunInput,
    pub det: balls::Detection,
    pub saved: Option<BallSetup>,
    pub std: kb_physics::GbcStandard,
    /// The model's lowest point (the table) and right edge (model LDU).
    pub bottom: f64,
    pub hi_x: f64,
}

impl Prepared {
    /// Starts preparing on a worker thread.
    pub fn start(mut input: RunInput) -> Receiver<Result<Prepared, String>> {
        let (tx, rx) = channel();
        std::thread::spawn(move || {
            let run = || -> Result<Prepared, String> {
                if input.mech.drivers.is_empty() {
                    input.mech.run_motors();
                }
                let std = balls::standard();
                let det = balls::detect(&input.meshes, &balls::moving_bodies(&input.mech), &std, input.radius);
                let sidecar = match balls::sidecar_path() {
                    Some(p) => Sidecar::load(&p)?.find(&input.path),
                    None => None,
                };
                let saved = input.model_setup.clone().or(sidecar);
                let all = input.meshes.iter().flat_map(|m| &m.vertices);
                let bottom = all.clone().fold(f64::MIN, |a, p| a.max(p[1]));
                let hi_x = all.fold(f64::MIN, |a, p| a.max(p[0]));
                Ok(Prepared { input, det, saved, std, bottom, hi_x })
            };
            let _ = tx.send(run());
        });
        rx
    }

    /// The setup for balls poured where a ray (model LDU) meets the frame, or `None` if it misses.
    pub fn setup_at_ray(&self, origin: [f64; 3], dir: [f64; 3]) -> Option<BallSetup> {
        let at = self.det.map.raycast(origin, dir, self.bottom)?;
        Some(kb_physics::setup_at(&self.det.bins, at, &self.std, self.hi_x, self.bottom, self.input.radius))
    }
}

/// One published state of the run.
#[derive(Debug, Clone)]
pub struct Frame {
    /// Simulated time (s).
    pub t: f64,
    pub mech_t: f64,
    pub q: Vec<f64>,
    pub poses: Vec<DAffine3>,
    /// Each ball's rotation (row-major) and position, model LDU.
    pub balls: Vec<([[f64; 3]; 3], [f64; 3])>,
    /// Per ball: it reached a sink and stays there (a level's run).
    pub delivered: Vec<bool>,
    /// The run keeps delivered balls (a level, not in loop mode).
    pub level: bool,
    pub meters: Meters,
    /// Balls kept in the sinks, kept on the floor, and frozen of those
    /// ([`kb_physics::BallPhysics::keep_in_sink`] and the others).
    pub kept: (usize, usize, usize),
    /// Balls waiting to drop (the drop area was full).
    pub owed: usize,
    /// Cost of one step (ms) and simulated seconds per real second, over the last second.
    pub ms_per_step: f64,
    pub speed: f64,
    /// With *Real motors*: each motor's telemetry, and each supply's name, voltage and current.
    pub motors: Vec<crate::real_motors::MotorTelemetry>,
    pub supplies: Vec<(String, f64, f64)>,
}

/// The setup the run uses, and every bin found.
#[derive(Debug, Clone)]
pub struct Setup {
    pub setup: BallSetup,
    pub bins: Vec<Bin>,
}

#[derive(Debug, Default)]
struct Shared {
    frame: Option<Frame>,
    setup: Option<Setup>,
    error: Option<String>,
}

#[derive(Debug, Clone)]
enum Ctl {
    Pause(bool),
    /// The motors' speed and direction ([`Mechanism::set_motor_scale`]).
    MotorScale(f64),
    /// With *Real motors*: one motor's command.
    Motor(usize, kb_electric::Command),
    /// The timeline that sets the drivers' speeds as the run goes.
    Timeline(Box<crate::timeline::Timeline>),
}

/// A running ball simulation. Dropping it stops the worker.
#[derive(Debug)]
pub struct BallRun {
    shared: Arc<Mutex<Shared>>,
    ctl: Sender<Ctl>,
    pub paused: bool,
    pub setup: Option<Setup>,
    pub frame: Option<Frame>,
    pub error: Option<String>,
    /// A cached run: computed ahead, played back from the cache.
    player: Option<Player>,
}

impl BallRun {
    /// Runs `setup` (in loop mode, and poured as `feed` says, if asked) on a prepared model.
    pub fn start(prep: Prepared, mut setup: BallSetup, looped: bool, feed: Option<Feed>, count: Option<usize>) -> Self {
        arrange(&mut setup, &prep.std, looped, feed);
        if let Some(n) = count {
            only(&mut setup, n);
        }
        let shared =
            Arc::new(Mutex::new(Shared { setup: Some(Setup { setup: setup.clone(), bins: prep.det.bins.clone() }), ..Default::default() }));
        let (tx, rx) = channel();
        let s = shared.clone();
        std::thread::spawn(move || {
            if let Err(e) = work(prep, setup, looped, &s, &rx) {
                s.lock().expect("ball run poisoned").error = Some(e);
            }
        });
        Self { shared, ctl: tx, paused: false, setup: None, frame: None, error: None, player: None }
    }

    /// Computes the run ahead of the play head on a worker, as fast as it goes, and plays it back
    /// in real time from the cache while it computes: up to `opts.ahead` seconds past the play
    /// head, so playing on keeps it computing. With `opts.dir` the frames are kept on disk, keyed
    /// to the model's state ([`crate::ball_cache`]): the same run again (after a restart too)
    /// plays at once from the file while the worker catches up to its end. `timeline` drives the
    /// mechanism from the start; a new timeline or motor speed starts the cache again.
    pub fn start_cached(
        prep: Prepared,
        mut setup: BallSetup,
        looped: bool,
        feed: Option<Feed>,
        count: Option<usize>,
        opts: CacheOpts,
        timeline: Option<crate::timeline::Timeline>,
    ) -> Self {
        arrange(&mut setup, &prep.std, looped, feed);
        if let Some(n) = count {
            only(&mut setup, n);
        }
        let shared =
            Arc::new(Mutex::new(Shared { setup: Some(Setup { setup: setup.clone(), bins: prep.det.bins.clone() }), ..Default::default() }));
        let cache = Arc::new(Mutex::new(Cache::default()));
        let head = Arc::new(AtomicU64::new(0f64.to_bits()));
        let (tx, rx) = channel();
        let (s, c, h) = (shared.clone(), cache.clone(), head.clone());
        let ahead = opts.ahead;
        std::thread::spawn(move || {
            let run = CacheRun { prep, setup, looped, timeline: timeline.map(Box::new), opts };
            if let Err(e) = cache_work(run, &c, &h, &rx) {
                s.lock().expect("ball run poisoned").error = Some(e);
            }
        });
        let player =
            Player { cache, head_out: head, ahead, head: 0.0, last: None, shown: None, generation: 0, state: CacheState::default() };
        Self { shared, ctl: tx, paused: false, setup: None, frame: None, error: None, player: Some(player) }
    }

    /// A cached run's progress and play head; `None` for a live run.
    pub fn cache_state(&self) -> Option<CacheState> {
        self.player.as_ref().map(|p| CacheState { head: p.head, ahead: p.ahead, ..p.state })
    }

    /// Moves a cached run's play head to `t` (s), within what is cached.
    pub fn seek(&mut self, t: f64) {
        if let Some(p) = &mut self.player {
            p.head = t.clamp(0.0, p.state.cached);
            p.state.waiting = false;
            p.head_out.store(p.head.to_bits(), Ordering::Relaxed);
        }
    }

    /// A cached run's frame at the play head, moved on by the clock. True if it is a new one.
    fn play(&mut self) -> bool {
        let Some(p) = &mut self.player else { return false };
        let now = Instant::now();
        if !self.paused
            && !p.state.waiting
            && let Some(last) = p.last
        {
            p.head += now.duration_since(last).as_secs_f64();
        }
        p.last = Some(now);
        let c = p.cache.lock().expect("ball cache poisoned");
        if c.generation != p.generation {
            // Started again (a new timeline or motor speed): the frames are another run's.
            (p.generation, p.shown) = (c.generation, None);
        }
        let end = c.frames.len().saturating_sub(1) as f64 / CACHE_FPS;
        p.state.cached = end;
        p.state.from_disk = c.loaded.saturating_sub(1) as f64 / CACHE_FPS;
        p.state.simulated = c.simulated.saturating_sub(1) as f64 / CACHE_FPS;
        p.state.saved = c.saved;
        p.state.done = c.done;
        p.state.restarted = c.generation > 1;
        let Some(newest) = c.frames.last() else {
            p.head_out.store(p.head.to_bits(), Ordering::Relaxed);
            return false;
        };
        (p.state.speed, p.state.ms_per_step) = (newest.speed, newest.ms_per_step);
        if p.state.waiting && (c.done || end >= p.head + BUFFER) {
            p.state.waiting = false;
        }
        if p.head > end {
            // At the end of what is cached: wait there for a second more (it computes on).
            p.head = end;
            p.state.waiting = !c.done;
        }
        p.head_out.store(p.head.to_bits(), Ordering::Relaxed);
        let i = ((p.head * CACHE_FPS).round() as usize).min(c.frames.len() - 1);
        if p.shown == Some(i) {
            return false;
        }
        p.shown = Some(i);
        let mut f = c.frames[i].clone();
        // Played back in real time, whatever it cost to compute.
        f.speed = 1.0;
        self.frame = Some(f);
        true
    }

    /// Takes what the worker published since the last call. True if there is a new frame.
    pub fn poll(&mut self) -> bool {
        if self.player.is_some() {
            {
                let mut s = self.shared.lock().expect("ball run poisoned");
                if self.setup.is_none() {
                    self.setup.clone_from(&s.setup);
                }
                if let Some(e) = s.error.take() {
                    self.error = Some(e);
                }
            }
            return self.play();
        }
        let mut s = self.shared.lock().expect("ball run poisoned");
        if self.setup.is_none() {
            self.setup.clone_from(&s.setup);
        }
        if let Some(e) = s.error.take() {
            self.error = Some(e);
        }
        match s.frame.take() {
            Some(f) => {
                self.frame = Some(f);
                true
            }
            None => false,
        }
    }

    pub fn set_paused(&mut self, paused: bool) {
        self.paused = paused;
        // A cached run computes on; only its play head stops.
        if self.player.is_none() {
            let _ = self.ctl.send(Ctl::Pause(paused));
        }
    }

    /// Changes the motors' speed and direction in the run.
    pub fn set_motor_scale(&self, scale: f64) {
        let _ = self.ctl.send(Ctl::MotorScale(scale));
    }

    /// Changes one motor's command in the run (*Real motors*).
    pub fn set_motor(&self, i: usize, c: kb_electric::Command) {
        let _ = self.ctl.send(Ctl::Motor(i, c));
    }

    /// Drives the run's mechanism from `timeline` (the drivers' speeds at each step).
    pub fn set_timeline(&self, timeline: crate::timeline::Timeline) {
        let _ = self.ctl.send(Ctl::Timeline(Box::new(timeline)));
    }

    /// The world is still being built.
    pub fn starting(&self) -> bool {
        self.frame.is_none() && self.error.is_none()
    }

    /// The run plays from a cache ([`BallRun::start_cached`]).
    pub fn is_cached(&self) -> bool {
        self.player.is_some()
    }
}

/// How balls are poured into every input: `balls` at once, every `every` seconds. One every
/// second is the GBC standard's steady feed, 30 every 30 s its largest batch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Feed {
    pub balls: usize,
    pub every: f64,
}

impl Feed {
    /// One ball a second, the GBC standard.
    pub const STEADY: Feed = Feed { balls: 1, every: 1.0 };
    /// 30 balls every 30 s, the standard's largest batch.
    pub const BATCH: Feed = Feed { balls: 30, every: 30.0 };
    /// The balls at once a feed may drop.
    pub const BALLS: std::ops::RangeInclusive<usize> = 1..=100;
    /// The seconds between drops a feed may take.
    pub const EVERY: std::ops::RangeInclusive<f64> = 0.1..=600.0;

    /// Balls a second, on average.
    pub fn rate(self) -> f64 {
        self.balls as f64 / self.every
    }

    /// A source's pour as a feed: its batch (one at a time without one) every so often.
    pub fn of(src: &kb_physics::Source) -> Feed {
        let balls = src.batch.unwrap_or(1).max(1);
        Feed { balls, every: balls as f64 / src.rate.max(1e-6) }
    }

    /// Pours `src` this way (a single ball at a time is a steady feed, spread over the drop area;
    /// more are a batch, piled).
    pub fn apply(self, src: &mut kb_physics::Source) {
        let balls = self.balls.clamp(*Self::BALLS.start(), *Self::BALLS.end());
        let every = self.every.clamp(*Self::EVERY.start(), *Self::EVERY.end());
        src.batch = (balls > 1).then_some(balls);
        src.rate = balls as f64 / every;
    }
}

impl std::fmt::Display for Feed {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let every = (self.every * 10.0).round() / 10.0;
        let s = if self.balls == 1 { "ball" } else { "balls" };
        if every == 1.0 { write!(f, "{} {s} every second", self.balls) } else { write!(f, "{} {s} every {every} s", self.balls) }
    }
}

/// Loop mode and the feed, in the sources' terms.
fn arrange(setup: &mut BallSetup, std: &kb_physics::GbcStandard, looped: bool, feed: Option<Feed>) {
    for src in &mut setup.sources {
        if let Some(f) = feed {
            f.apply(src);
        }
        if looped && src.count.is_none() {
            src.count = Some(std.batch_max);
        }
    }
}

/// `n` balls in all, shared between the inputs in turn (inputs left with none are dropped), and
/// no batch bigger than that.
fn only(setup: &mut BallSetup, n: usize) {
    let inputs = setup.sources.len().max(1);
    for (i, src) in setup.sources.iter_mut().enumerate() {
        let share = n / inputs + usize::from(i < n % inputs);
        src.count = Some(src.count.map_or(share, |c| c.min(share)));
        src.batch = src.batch.map(|b| b.min(share.max(1)));
    }
    setup.sources.retain(|s| s.count != Some(0));
}

/// What a recorded run does ([`record`]).
#[derive(Debug, Clone)]
pub struct Recording {
    pub looped: bool,
    pub feed: Option<Feed>,
    /// Balls in all (`None`: as the setup pours).
    pub count: Option<usize>,
    /// Plays this from the rest pose; without it the mechanism carries on as it stands.
    pub timeline: Option<crate::timeline::Timeline>,
    /// Seconds run before the first frame.
    pub lead: f64,
    pub frames: usize,
    pub fps: f64,
}

/// A picture's worth of a recorded run.
#[derive(Debug, Clone)]
pub struct Moment {
    pub poses: Vec<DAffine3>,
    pub balls: Vec<([[f64; 3]; 3], [f64; 3])>,
    /// Which ball each of `balls` is, numbered as they were dropped: a ball taken out changes the
    /// others' places in the list, not their numbers.
    pub ids: Vec<usize>,
    pub delivered: Vec<bool>,
    pub level: bool,
}

/// The run as [`BallRun`] plays it, on no clock: exactly one frame's time between `send`s, however
/// long the steps take, so a video is the same every time. Stops when `send` refuses.
pub fn record(prep: Prepared, mut setup: BallSetup, r: Recording, cancel: &AtomicBool, mut send: impl FnMut(Moment) -> bool) {
    arrange(&mut setup, &prep.std, r.looped, r.feed);
    if let Some(n) = r.count {
        only(&mut setup, n);
    }
    let RunInput { mut mech, meshes, radius, mass_g, mut real, level, physics, .. } = prep.input;
    if r.timeline.is_some() {
        mech.reset();
    }
    let mut loads: Vec<kb_physics::BodyLoad> = Vec::new();
    let mut world = BallWorld::with_physics(&meshes, mech.ground as usize, radius, mass_g, physics);
    world.add_table(prep.bottom);
    let mut feeder = Feeder::new(setup, r.looped);
    feeder.keep_delivered = level;
    let mut numbers = std::collections::HashMap::new();
    for f in 0..r.frames {
        let target = r.lead + f as f64 / r.fps;
        while world.time < target {
            if let Some(tl) = &r.timeline {
                let t = mech.t;
                tl.apply(&mut mech, real.as_mut(), t);
            }
            // The balls push on parts with weight (the free ones; Real motors take the loads on
            // their trains as well).
            mech.ext_forces = balls::forces(&loads);
            match &mut real {
                Some(m) => m.step(&mut mech, &loads, DT),
                None => mech.step(DT),
            }
            let report = world.step(&balls::poses(&mech));
            feeder.after_step(&mut world, &report);
            loads = report.loads;
            // Numbered in every step, so in the order they were dropped.
            for b in &world.balls {
                let next = numbers.len();
                numbers.entry(b.handle).or_insert(next);
            }
            if cancel.load(Ordering::Relaxed) {
                return;
            }
        }
        for b in &world.balls {
            let next = numbers.len();
            numbers.entry(b.handle).or_insert(next);
        }
        let moment = Moment {
            ids: world.balls.iter().map(|b| numbers[&b.handle]).collect(),
            poses: mech.poses.clone(),
            balls: world.ball_poses().collect(),
            delivered: world.balls.iter().map(|b| feeder.is_delivered(b.handle)).collect(),
            level: level && !r.looped,
        };
        if cancel.load(Ordering::Relaxed) || !send(moment) {
            return;
        }
    }
}

/// Where balls leave the module (X, Z, model LDU): a trial run with no sink, noting where balls
/// fall past a standard bin's rim with nothing under them. Balls spill here and there on the way,
/// so of the places two balls or more fall in, the one farthest from the input is taken: the
/// module hands its balls on. `None` without such a place after two minutes of the run or of
/// computing (or 30 falls), or with `cancel` set.
pub fn find_outfeed(
    prep: Prepared,
    mut setup: BallSetup,
    timeline: Option<crate::timeline::Timeline>,
    cancel: &AtomicBool,
) -> Option<[f64; 2]> {
    /// Falls this near (LDU) are in one place.
    const NEAR: f64 = 60.0;
    /// How far round an input's inside a fall is still the input's own: its wall and more.
    const BESIDE: f64 = 100.0;
    arrange(&mut setup, &prep.std, false, None);
    let from = setup.sources.first().map_or([0.0, 0.0], |s| [s.at[0], s.at[2]]);
    setup.sinks.clear();
    setup.bin = None;
    let rim = prep.bottom - prep.std.bin_height_bricks * 24.0;
    let bins = setup.bins.clone();
    let map = prep.det.map.clone();
    // Nothing under it down to the table (but a bin's floor's worth).
    let table = -(prep.bottom - 20.0);
    let open = |x: f64, z: f64| {
        let (ix, iz) = ((x - map.x0) / kb_physics::bins::CELL, (z - map.z0) / kb_physics::bins::CELL);
        if ix < 0.0 || iz < 0.0 || ix >= map.nx as f64 || iz >= map.nz as f64 {
            return true;
        }
        let top = map.at(ix as usize, iz as usize);
        top.is_nan() || top <= table
    };
    let mut sim = Sim::new(prep, setup, false);
    sim.timeline = timeline.map(Box::new);
    let mut before = std::collections::HashMap::new();
    let mut falls: Vec<[f64; 2]> = Vec::new();
    let started = Instant::now();
    while sim.world.time < 120.0 && started.elapsed() < Duration::from_secs(120) && falls.len() < 30 && !cancel.load(Ordering::Relaxed) {
        sim.step();
        for (ball, (_, at)) in sim.world.balls.iter().zip(sim.world.ball_poses()) {
            let was = before.insert(ball.handle, at[1]);
            // (A ball bouncing off the input's rim is spilt there, not handed on.)
            let by_input = bins
                .iter()
                .any(|b| at[0] >= b.lo[0] - BESIDE && at[0] <= b.hi[0] + BESIDE && at[2] >= b.lo[2] - BESIDE && at[2] <= b.hi[2] + BESIDE);
            // (Model +Y is down: falling past the rim, Y grows over it.)
            if was.is_some_and(|y| y < rim) && at[1] >= rim && !by_input && open(at[0], at[2]) {
                falls.push([at[0], at[2]]);
            }
        }
    }
    if cancel.load(Ordering::Relaxed) {
        return None;
    }
    let away = |p: &[f64; 2]| (p[0] - from[0]).hypot(p[1] - from[1]);
    // Of each fall shared with another: the middle of those near it.
    falls
        .iter()
        .filter_map(|a| {
            let near: Vec<&[f64; 2]> = falls.iter().filter(|b| (a[0] - b[0]).hypot(a[1] - b[1]) < NEAR).collect();
            let middle = |k: usize| {
                let mut v: Vec<f64> = near.iter().map(|f| f[k]).collect();
                v.sort_by(f64::total_cmp);
                v[v.len() / 2]
            };
            (near.len() >= 2).then(|| [middle(0), middle(1)])
        })
        .max_by(|a, b| away(a).total_cmp(&away(b)))
}

/// The mechanism and the ball world stepping together, as a run (live or cached) has them.
struct Sim {
    mech: Mechanism,
    real: Option<crate::real_motors::RealMotors>,
    world: BallWorld,
    feeder: Feeder,
    /// The balls' pushes of the last step, for the motors' next.
    loads: Vec<kb_physics::BodyLoad>,
    timeline: Option<Box<crate::timeline::Timeline>>,
    level: bool,
    looped: bool,
}

impl Sim {
    fn new(prep: Prepared, setup: BallSetup, looped: bool) -> Self {
        let RunInput { mech, meshes, radius, mass_g, real, level, physics, .. } = prep.input;
        let mut world = BallWorld::with_physics(&meshes, mech.ground as usize, radius, mass_g, physics);
        world.add_table(prep.bottom);
        let mut feeder = Feeder::new(setup, looped);
        feeder.keep_delivered = level;
        Self { mech, real, world, feeder, loads: Vec::new(), timeline: None, level, looped }
    }

    /// A control from the UI (pausing is the caller's).
    fn control(&mut self, c: Ctl) {
        match c {
            Ctl::Pause(_) => {}
            Ctl::MotorScale(s) => self.mech.set_motor_scale(s),
            Ctl::Motor(i, c) => {
                if let Some(r) = &mut self.real {
                    r.electrics.set(i, c);
                }
            }
            Ctl::Timeline(t) => self.timeline = Some(t),
        }
    }

    fn step(&mut self) {
        let mech = &mut self.mech;
        if let Some(tl) = &self.timeline {
            let t = mech.t;
            tl.apply(mech, self.real.as_mut(), t);
        }
        // The balls push on parts with weight (the free ones; Real motors take the loads on their
        // trains as well).
        mech.ext_forces = balls::forces(&self.loads);
        match &mut self.real {
            Some(r) => r.step(mech, &self.loads, DT),
            None => mech.step(DT),
        }
        let report = self.world.step(&balls::poses(mech));
        self.feeder.after_step(&mut self.world, &report);
        self.loads = report.loads;
    }

    fn frame(&self, ms_per_step: f64, speed: f64) -> Frame {
        let (mech, world, feeder, real) = (&self.mech, &self.world, &self.feeder, &self.real);
        Frame {
            t: world.time,
            mech_t: mech.t,
            q: mech.q.clone(),
            poses: mech.poses.clone(),
            balls: world.ball_poses().collect(),
            delivered: world.balls.iter().map(|b| feeder.is_delivered(b.handle)).collect(),
            level: self.level && !self.looped,
            meters: feeder.meters.clone(),
            kept: feeder.kept(),
            owed: feeder.owed(),
            ms_per_step,
            speed,
            motors: real.as_ref().map(|r| (0..r.electrics.ports.len()).filter_map(|i| r.motor(i)).collect()).unwrap_or_default(),
            supplies: real
                .as_ref()
                .map(|r| r.electrics.supplies.iter().map(|s| (s.unit.name.clone(), s.volts, s.amps)).collect())
                .unwrap_or_default(),
        }
    }
}

fn work(prep: Prepared, setup: BallSetup, looped: bool, shared: &Mutex<Shared>, ctl: &Receiver<Ctl>) -> Result<(), String> {
    let mut sim = Sim::new(prep, setup, looped);

    // Real time where possible: the simulation follows the clock from (clock, sim_base); when it
    // falls behind, the clock is re-based so it runs slow instead of catching up in a burst.
    let mut paused = false;
    let mut clock = Instant::now();
    let mut sim_base = 0.0;
    let mut window: std::collections::VecDeque<(Instant, f64, usize, f64)> = Default::default();
    let mut step_ms_total = 0.0;
    let mut steps_total = 0usize;
    loop {
        loop {
            match ctl.try_recv() {
                Ok(Ctl::Pause(p)) => {
                    paused = p;
                    clock = Instant::now();
                    sim_base = sim.world.time;
                }
                Ok(c) => sim.control(c),
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => return Ok(()),
            }
        }
        if paused {
            std::thread::sleep(Duration::from_millis(20));
            continue;
        }
        let target = sim_base + clock.elapsed().as_secs_f64();
        let work_start = Instant::now();
        let mut steps = 0;
        while sim.world.time < target && work_start.elapsed() < Duration::from_millis(33) {
            sim.step();
            steps += 1;
        }
        if steps > 0 {
            step_ms_total += work_start.elapsed().as_secs_f64() * 1e3;
            steps_total += steps;
        }
        let time = sim.world.time;
        if time < target - 0.1 {
            clock = Instant::now();
            sim_base = time;
        }
        let now = Instant::now();
        window.push_back((now, time, steps_total, step_ms_total));
        while window.front().is_some_and(|w| now.duration_since(w.0) > Duration::from_secs(1)) {
            window.pop_front();
        }
        let (speed, ms_per_step) = match window.front() {
            Some(&(t0, s0, n0, ms0)) if now > t0 => {
                ((time - s0) / now.duration_since(t0).as_secs_f64(), (step_ms_total - ms0) / (steps_total - n0).max(1) as f64)
            }
            _ => (1.0, 0.0),
        };
        shared.lock().expect("ball run poisoned").frame = Some(sim.frame(ms_per_step, speed));
        if steps == 0 {
            std::thread::sleep(Duration::from_millis(4));
        }
    }
}

/// Frames a second a cached run keeps.
pub const CACHE_FPS: f64 = 60.0;

/// The longest a cached run goes (s): what it holds in memory stays bounded.
pub const CACHE_MAX: f64 = 300.0;

/// How a cached run computes and keeps its frames.
#[derive(Debug, Clone, Default)]
pub struct CacheOpts {
    /// How far past the play head it computes (s).
    pub ahead: f64,
    /// Where it keeps its frames between runs; `None` keeps them in memory only.
    pub dir: Option<PathBuf>,
}

/// A run computed ahead: its frames so far.
#[derive(Debug, Default)]
struct Cache {
    frames: Vec<Frame>,
    /// Frames read from the disk at the start (the simulation catches up with them).
    loaded: usize,
    /// Frames the simulation has reached.
    simulated: usize,
    /// Counts the starts: a new timeline or motor speed starts the run again.
    generation: u64,
    /// The frames go to a file as well.
    saved: bool,
    /// [`CACHE_MAX`] reached.
    done: bool,
}

/// What a cached run computes: the prepared model and setup, and what the UI changed since.
struct CacheRun {
    prep: Prepared,
    setup: BallSetup,
    looped: bool,
    timeline: Option<Box<crate::timeline::Timeline>>,
    opts: CacheOpts,
}

impl CacheRun {
    /// What the run's key takes from the model and never changes during it: the model's files,
    /// the meshes, the balls and the table.
    fn base_key(&self) -> u64 {
        use std::fmt::Write as _;
        let mut k = crate::ball_cache::Key::default();
        let input = &self.prep.input;
        let _ = write!(
            k,
            "{} {:x} {} {} {} {}",
            env!("CARGO_PKG_VERSION"),
            input.model_key,
            input.radius,
            input.mass_g,
            input.level,
            self.prep.bottom
        );
        for m in &input.meshes {
            k.f64s(m.vertices.iter().flatten().copied());
            k.bytes(bytemuck::cast_slice(&m.indices));
        }
        k.0
    }

    /// The run's key: everything it depends on ([`crate::ball_cache`]). The camera keys don't
    /// change the run, so they are left out.
    fn key(&self, base: u64) -> u64 {
        use std::fmt::Write as _;
        let mut k = crate::ball_cache::Key(base);
        let mech = &self.prep.input.mech;
        k.f64s(mech.q.iter().copied().chain([mech.t, mech.motor_scale]));
        let tl = self.timeline.as_deref().map(|t| crate::timeline::Timeline { camera: Default::default(), ..t.clone() });
        let _ = write!(k, "{:?}|{:?}|{:?}|{}|{:?}", mech.drivers, self.setup, self.prep.input.physics, self.looped, tl);
        k.0
    }
}

/// Computes the run as fast as it goes, one frame every 1/[`CACHE_FPS`] s on no clock (the same
/// run every time), until it is [`CacheOpts::ahead`] past the play head. Frames saved for the run
/// are played from at once; the simulation catches up with them (checking it comes out the same,
/// and replacing them from where it doesn't) and goes on from their end. Stops when the run is
/// dropped.
fn cache_work(mut run: CacheRun, cache: &Mutex<Cache>, head: &AtomicU64, ctl: &Receiver<Ctl>) -> Result<(), String> {
    let last_frame = (CACHE_MAX * CACHE_FPS).round() as usize;
    let base = run.base_key();
    'start: loop {
        let mut sim = Sim::new(run.prep.clone(), run.setup.clone(), run.looped);
        sim.timeline = run.timeline.clone();
        let key = run.key(base);
        // Real motors are steered as the run goes: what they did isn't the model's to replay.
        let dir = run.opts.dir.clone().filter(|_| run.prep.input.real.is_none());
        let (loaded, ends) = dir.as_deref().map(|d| crate::ball_cache::load(d, key)).unwrap_or_default();
        let mut loaded_n = loaded.len();
        {
            let mut c = cache.lock().expect("ball cache poisoned");
            c.frames = loaded;
            c.loaded = loaded_n;
            c.simulated = 0;
            c.generation += 1;
            c.saved = dir.is_some();
            c.done = false;
        }
        if let Some(d) = &dir {
            crate::ball_cache::prune(d, key);
        }
        let mut writer: Option<crate::ball_cache::Writer> = None;
        let started = Instant::now();
        let mut steps = 0usize;
        let mut f = 0usize;
        loop {
            // The UI's changes: a new timeline or motor speed is another run.
            let mut changed = false;
            loop {
                match ctl.try_recv() {
                    Ok(Ctl::Timeline(t)) => {
                        changed = true;
                        run.timeline = Some(t);
                    }
                    Ok(Ctl::MotorScale(s)) => {
                        changed = true;
                        run.prep.input.mech.set_motor_scale(s);
                    }
                    Ok(c) => sim.control(c),
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => return Ok(()),
                }
            }
            if changed && run.key(base) != key {
                continue 'start;
            }
            sim.timeline = run.timeline.clone();
            let t = f as f64 / CACHE_FPS;
            let at_head = f64::from_bits(head.load(Ordering::Relaxed));
            if f > last_frame || (f >= loaded_n && t > at_head + run.opts.ahead) {
                cache.lock().expect("ball cache poisoned").done = f > last_frame;
                std::thread::sleep(Duration::from_millis(15));
                continue;
            }
            while sim.world.time < t - DT * 0.5 {
                sim.step();
                steps += 1;
            }
            let ms = started.elapsed().as_secs_f64() * 1e3 / steps.max(1) as f64;
            let speed = sim.world.time / started.elapsed().as_secs_f64().max(1e-6);
            let mut c = cache.lock().expect("ball cache poisoned");
            c.simulated = f + 1;
            if f < loaded_n {
                // Catching up with the saved frames: they stand while the balls are where they say.
                let same = {
                    let saved = &c.frames[f].balls;
                    saved.len() == sim.world.balls.len() && sim.world.ball_poses().zip(saved).all(|(a, b)| same_ball(&a, b))
                };
                f += 1;
                if same {
                    continue;
                }
                // Not the same run any more (another computer, a new version): from here on it's
                // computed again.
                f -= 1;
                c.frames.truncate(f);
                (c.loaded, loaded_n) = (f, f);
                if let Some(d) = &dir {
                    let len = if f == 0 { 0 } else { ends[f - 1] };
                    writer = crate::ball_cache::Writer::open(d, key, &c.frames, len).ok();
                }
            }
            let frame = sim.frame(ms, speed);
            if writer.is_none()
                && let Some(d) = &dir
            {
                let len = if f == 0 { 0 } else { ends[f - 1] };
                writer = crate::ball_cache::Writer::open(d, key, &c.frames, len).ok();
                c.saved = writer.is_some();
            }
            if let Some(w) = &mut writer
                && w.push(&frame).is_err()
            {
                // The disk is full or gone: the run goes on in memory.
                writer = None;
                c.saved = false;
                run.opts.dir = None;
            }
            c.frames.push(frame);
            f += 1;
        }
    }
}

/// A ball as the simulation has it and as a file kept it (in single precision).
fn same_ball(a: &([[f64; 3]; 3], [f64; 3]), b: &([[f64; 3]; 3], [f64; 3])) -> bool {
    let near = |x: f64, y: f64| (x as f32) == (y as f32);
    a.1.iter().zip(&b.1).all(|(x, y)| near(*x, *y)) && a.0.iter().flatten().zip(b.0.iter().flatten()).all(|(x, y)| near(*x, *y))
}

/// Plays a cached run back in real time: the play head moves with the clock (unless paused) and
/// waits at the end of what is cached until a second more is.
#[derive(Debug)]
struct Player {
    cache: Arc<Mutex<Cache>>,
    /// The play head, for the worker (it computes [`Player::ahead`] past it).
    head_out: Arc<AtomicU64>,
    ahead: f64,
    head: f64,
    last: Option<Instant>,
    shown: Option<usize>,
    generation: u64,
    /// What [`BallRun::cache_state`] reports, as of the last poll.
    state: CacheState,
}

/// What a cached run computes ahead of the play head before it plays on, once the head has
/// caught up (s): a second played smoothly rather than a frame at a time.
const BUFFER: f64 = 1.0;

/// Where a cached run stands.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct CacheState {
    /// Seconds cached (played back from 0 to here).
    pub cached: f64,
    /// Seconds of it read from the disk at the start.
    pub from_disk: f64,
    /// Seconds the simulation has reached: behind `cached` while it catches up with the disk's.
    pub simulated: f64,
    /// How far past the play head it computes.
    pub ahead: f64,
    /// [`CACHE_MAX`] reached.
    pub done: bool,
    /// The frames are kept on disk.
    pub saved: bool,
    /// The run started again (a new timeline or motor speed).
    pub restarted: bool,
    /// The play head (s).
    pub head: f64,
    /// How fast it computes (simulated seconds a real second) and one step's cost (ms).
    pub speed: f64,
    pub ms_per_step: f64,
    /// The play head is waiting for more to be computed.
    pub waiting: bool,
}

#[cfg(test)]
mod tests {
    use kb_physics::{BallSetup, Source};

    #[test]
    fn a_ball_count_is_shared_between_the_inputs() {
        let src = |count| Source { at: [0.0; 3], spread: 0.0, rate: 1.0, count, batch: Some(30) };
        let mut s = BallSetup { sources: vec![src(None), src(Some(2)), src(None)], ..Default::default() };
        super::only(&mut s, 5);
        let counts: Vec<_> = s.sources.iter().map(|s| (s.count, s.batch)).collect();
        assert_eq!(counts, [(Some(2), Some(2)), (Some(2), Some(2)), (Some(1), Some(1))]);
        // One ball: the first input alone.
        let mut s = BallSetup { sources: vec![src(None), src(None)], ..Default::default() };
        super::only(&mut s, 1);
        assert_eq!(s.sources.iter().map(|s| s.count).collect::<Vec<_>>(), [Some(1)]);
    }

    /// A floor 400 LDU across on a foot, as the frame, ready to run.
    fn floor() -> super::Prepared {
        let graph = kb_connect::build(&[]);
        let mech = kb_mech::Mechanism::build(&graph, &[], None);
        let mut meshes = vec![kb_physics::BodyMesh::default(); mech.bodies.len().max(1)];
        let s = 200.0;
        meshes[mech.ground as usize] = kb_physics::BodyMesh {
            // A foot under it: the table is 60 LDU below the floor.
            vertices: vec![
                [-s, 0.0, -s],
                [s, 0.0, -s],
                [s, 0.0, s],
                [-s, 0.0, s],
                [-10.0, 60.0, -10.0],
                [10.0, 60.0, -10.0],
                [10.0, 60.0, 10.0],
            ],
            indices: vec![[0, 1, 2], [0, 2, 3], [4, 5, 6]],
        };
        let input = super::RunInput {
            mech,
            meshes,
            radius: 17.74,
            mass_g: 1.5,
            model_setup: None,
            path: "floor.ldr".into(),
            real: None,
            level: false,
            physics: Default::default(),
            model_key: 0,
        };
        super::Prepared::start(input).recv().unwrap().unwrap()
    }

    fn one_ball() -> BallSetup {
        BallSetup {
            sources: vec![Source { at: [0.0, -200.0, 0.0], spread: 0.0, rate: 1.0, count: Some(1), batch: None }],
            ..Default::default()
        }
    }

    /// Polls until `ok` holds of the cache.
    fn until(run: &mut super::BallRun, ok: impl Fn(&super::CacheState) -> bool) {
        let started = std::time::Instant::now();
        loop {
            run.poll();
            let c = run.cache_state().unwrap();
            if ok(&c) {
                return;
            }
            assert!(run.error.is_none(), "{:?}", run.error);
            assert!(started.elapsed().as_secs() < 60, "the cache takes too long: {c:?}");
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
    }

    #[test]
    fn a_cached_run_computes_ahead_and_plays_back_from_any_time() {
        let opts = super::CacheOpts { ahead: 1.0, dir: None };
        let mut run = super::BallRun::start_cached(floor(), one_ball(), false, None, None, opts, None);
        run.set_paused(true);
        // A second past the play head, then it waits.
        until(&mut run, |c| c.cached >= 1.0);
        std::thread::sleep(std::time::Duration::from_millis(200));
        run.poll();
        let c = run.cache_state().unwrap();
        assert!(c.cached < 1.1, "no further than a second ahead: {c:?}");
        // Scrubbing back: the frame at the play head, the ball higher up than when it landed.
        run.seek(1.0);
        run.poll();
        let late = run.frame.clone().unwrap();
        run.seek(0.25);
        assert!(run.poll(), "a new frame after a seek");
        let early = run.frame.clone().unwrap();
        assert!((early.t - 0.25).abs() < 0.01 && (late.t - 1.0).abs() < 0.01, "{} {}", early.t, late.t);
        assert_eq!(early.balls.len(), 1, "{:?}", early.meters);
        assert!(early.balls[0].1[1] < late.balls[0].1[1], "falling: {:?} then {:?}", early.balls[0].1, late.balls[0].1);
        // Paused, the play head stays.
        assert!(!run.poll());
        assert!((run.cache_state().unwrap().head - 0.25).abs() < 1e-9);
        // The play head further on: it computes on past it.
        run.seek(1.0);
        until(&mut run, |c| c.cached >= 1.9);
    }

    #[test]
    fn a_cached_run_is_kept_on_disk_and_goes_on_from_there() {
        let dir = tempfile::tempdir().unwrap();
        let opts = || super::CacheOpts { ahead: 0.5, dir: Some(dir.path().to_path_buf()) };
        let prep = floor();
        let first = {
            let mut run = super::BallRun::start_cached(prep.clone(), one_ball(), false, None, None, opts(), None);
            run.set_paused(true);
            until(&mut run, |c| c.cached >= 0.5);
            assert!(run.cache_state().unwrap().saved);
            run.seek(0.5);
            run.poll();
            run.frame.clone().unwrap()
        };
        std::thread::sleep(std::time::Duration::from_millis(100));
        let files = std::fs::read_dir(dir.path()).unwrap().count();
        assert_eq!(files, 1, "one file for the run");
        // The same run again: the saved frames play at once, the simulation catches up and goes on.
        let mut run = super::BallRun::start_cached(prep.clone(), one_ball(), false, None, None, opts(), None);
        run.set_paused(true);
        until(&mut run, |c| c.from_disk >= 0.5);
        let from_disk = run.cache_state().unwrap().from_disk;
        run.seek(0.5);
        run.poll();
        let again = run.frame.clone().unwrap();
        assert!((again.t - first.t).abs() < 1e-9);
        assert_eq!(again.balls.len(), first.balls.len());
        let (a, b) = (again.balls[0].1, first.balls[0].1);
        assert!(a.iter().zip(&b).all(|(x, y)| (x - y).abs() < 1e-3), "{a:?} {b:?}");
        run.seek(0.5);
        run.seek(from_disk);
        until(&mut run, |c| c.simulated >= from_disk && c.cached >= from_disk + 0.2);
        assert_eq!(run.cache_state().unwrap().from_disk, from_disk, "the saved frames stood");
        drop(run);
        // Another setup is another run, in its own file.
        let mut two = one_ball();
        two.sources[0].at[0] = 40.0;
        let mut run = super::BallRun::start_cached(prep, two, false, None, None, opts(), None);
        run.set_paused(true);
        until(&mut run, |c| c.cached >= 0.2);
        assert_eq!(run.cache_state().unwrap().from_disk, 0.0);
        drop(run);
        std::thread::sleep(std::time::Duration::from_millis(100));
        assert_eq!(std::fs::read_dir(dir.path()).unwrap().count(), 2);
    }

    #[test]
    fn a_feed_pours_so_many_balls_every_so_many_seconds() {
        use super::Feed;
        let mut src = kb_physics::Source { at: [0.0; 3], spread: 0.0, rate: 1.0, count: None, batch: None };
        assert_eq!(Feed::of(&src), Feed::STEADY);
        Feed::BATCH.apply(&mut src);
        assert_eq!((src.batch, src.rate), (Some(30), 1.0));
        assert_eq!(Feed::of(&src), Feed::BATCH);
        Feed { balls: 3, every: 2.0 }.apply(&mut src);
        assert_eq!((src.batch, src.rate), (Some(3), 1.5));
        // One at a time is a steady feed, spread rather than piled.
        Feed { balls: 1, every: 4.0 }.apply(&mut src);
        assert_eq!((src.batch, src.rate), (None, 0.25));
        assert_eq!(Feed::BATCH.to_string(), "30 balls every 30 s");
        assert_eq!(Feed::STEADY.to_string(), "1 ball every second");
        // Out of range is brought into it.
        Feed { balls: 0, every: 0.0 }.apply(&mut src);
        assert_eq!((src.batch, src.rate), (None, 10.0));
    }
}
