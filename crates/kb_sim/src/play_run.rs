//! Plain play on a worker (plan `sim-engine.md`, SE2c; shaped like [`crate::ball_run`]'s).
//!
//! While the model plays, the worker owns the mechanism (and the Real motors' state and the
//! stuck-parts watch). It steps it at [`crate::model::STEP`] as fast as it goes, up to [`AHEAD`]
//! past the play head, and keeps the coordinates every [`FRAME_DT`] ([`PlayRun::frame_at`]): the
//! window plays those back at real speed, so a model that takes longer to compute than it runs
//! still plays evenly, waiting now and then for more to be computed rather than running in slow
//! motion. It also hands the UI a whole copy of its newest state whenever the UI has taken the
//! last one; every reader of the UI's mechanism goes on working on that copy, posed at the play
//! head. The timeline goes to the worker when it changes (what was computed past the play head
//! with the old one is computed again); anything else that changes the mechanism stops the worker
//! ([`crate::tracked`] says how that is noticed).

use crate::real_motors::RealMotors;
use crate::stuck::Watch;
use crate::timeline::Timeline;
use kb_mech::Mechanism;
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// How far past the play head the worker computes (model seconds).
pub const AHEAD: f64 = 10.0;
/// Model seconds between the frames kept for playing back.
pub const FRAME_DT: f64 = 1.0 / 60.0;
/// Model seconds between the whole copies kept, which a pause steps on from to the play head.
const SNAP_EVERY: f64 = 0.1;
/// How much is kept behind the play head (model seconds).
const BEHIND: f64 = 1.0;
/// The most a rushed run ([`crate::model::Model::rush`]) moves on in one window frame (model
/// seconds): less than [`BEHIND`], so the frames it passes over can still be read.
pub const RUSH_JUMP: f64 = 0.5;

/// What the worker steps.
#[derive(Debug, Clone)]
pub struct State {
    pub mech: Mechanism,
    pub real: Option<RealMotors>,
    pub stuck: Watch,
    /// The model's programmable hubs (shared: they run on whichever thread steps).
    pub hubs: Option<crate::hubs::Hubs>,
}

/// A copy of the run for the UI.
#[derive(Debug, Clone)]
pub struct Frame {
    pub state: State,
    /// Simulated seconds per second spent computing, and the cost of a step (ms), over the last
    /// second or so of computing.
    pub speed: f64,
    pub ms_per_step: f64,
    /// Played once through to the timeline's end: the worker steps no further.
    pub ended: bool,
}

/// What has been computed ahead: frames for playing back and whole copies to stop at.
#[derive(Debug, Default)]
struct Ahead {
    /// Model time and coordinates, every [`FRAME_DT`].
    frames: VecDeque<(f64, Vec<f64>)>,
    /// Whole copies, every [`SNAP_EVERY`].
    snaps: VecDeque<State>,
    /// The timeline's end is computed.
    ended: bool,
}

/// What the play head can show: the frames computed, from `first` to `last` (model seconds).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Computed {
    pub first: f64,
    pub last: f64,
    /// The timeline's end is among them: nothing more comes.
    pub ended: bool,
}

#[derive(Debug)]
pub struct PlayRun {
    frame: Arc<Mutex<Option<Frame>>>,
    ahead: Arc<Mutex<Ahead>>,
    head: Arc<AtomicU64>,
    stop: Arc<AtomicBool>,
    timelines: Sender<Timeline>,
    /// The timeline the worker has.
    timeline: Timeline,
    /// It runs with Real motors.
    pub real: bool,
    handle: Option<std::thread::JoinHandle<State>>,
}

impl PlayRun {
    /// Starts playing `state` from where it is. `None` where no thread can be had: the caller
    /// steps it itself.
    pub fn start(state: State, timeline: Timeline) -> Option<Self> {
        let frame = Arc::new(Mutex::new(None));
        let ahead = Arc::new(Mutex::new(Ahead::default()));
        let head = Arc::new(AtomicU64::new(state.mech.t.to_bits()));
        let stop = Arc::new(AtomicBool::new(false));
        let (tx, rx) = channel();
        let (f, a, h, s, tl) = (frame.clone(), ahead.clone(), head.clone(), stop.clone(), timeline.clone());
        let real = state.real.is_some();
        let handle = std::thread::Builder::new().name("play".into()).spawn(move || work(state, tl, &f, &a, &h, &s, &rx)).ok()?;
        Some(Self { frame, ahead, head, stop, timelines: tx, timeline, real, handle: Some(handle) })
    }

    /// The newest copy, if there is one since the last call.
    pub fn poll(&mut self) -> Option<Frame> {
        self.frame.lock().expect("play run poisoned").take()
    }

    /// The run follows `timeline` from its next step on.
    pub fn set_timeline(&mut self, timeline: &Timeline) {
        if self.timeline != *timeline {
            self.timeline = timeline.clone();
            let _ = self.timelines.send(timeline.clone());
        }
    }

    /// Where the window plays (model seconds): the worker computes [`AHEAD`] past it.
    pub fn set_head(&self, t: f64) {
        self.head.store(t.to_bits(), Ordering::Relaxed);
    }

    /// What has been computed, if anything.
    pub fn computed(&self) -> Option<Computed> {
        let a = self.ahead.lock().expect("play run poisoned");
        Some(Computed { first: a.frames.front()?.0, last: a.frames.back()?.0, ended: a.ended })
    }

    /// The frame at or just before `t`: its model time and coordinates.
    pub fn frame_at(&self, t: f64) -> Option<(f64, Vec<f64>)> {
        let a = self.ahead.lock().expect("play run poisoned");
        let i = a.frames.partition_point(|f| f.0 <= t + 1e-9).checked_sub(1)?;
        Some(a.frames[i].clone())
    }

    /// The frames after `from` and before `to` that are still kept.
    pub fn frames_between(&self, from: f64, to: f64) -> Vec<(f64, Vec<f64>)> {
        let a = self.ahead.lock().expect("play run poisoned");
        a.frames.iter().filter(|f| f.0 > from + 1e-9 && f.0 < to - 1e-9).cloned().collect()
    }

    /// Stops the worker and gives its state back at `at` (model seconds, a frame's time): stepped
    /// on from the copy kept before it, so it is the state shown there. Without a copy from
    /// before `at`, as the worker left it.
    pub fn stop(mut self, at: Option<f64>) -> Option<State> {
        self.stop.store(true, Ordering::Relaxed);
        let left = self.handle.take().and_then(|h| h.join().ok())?;
        let Some(at) = at else { return Some(left) };
        let snap = {
            let a = self.ahead.lock().expect("play run poisoned");
            a.snaps.iter().rev().find(|s| s.mech.t <= at + 1e-9).cloned()
        };
        let Some(mut s) = snap.filter(|_| left.mech.t > at + 1e-9) else { return Some(left) };
        while s.mech.t < at - 1e-9 {
            step(&mut s.mech, s.real.as_mut(), &mut s.stuck, &self.timeline, true, s.hubs.as_ref());
        }
        Some(s)
    }
}

impl Drop for PlayRun {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

/// One step of a run, with or without a worker: the timeline's speeds now (unless a drag in
/// drive mode drives the part itself) and the hubs' programs, the step, and the stuck-parts watch.
pub fn step(
    mech: &mut Mechanism,
    mut real: Option<&mut RealMotors>,
    stuck: &mut Watch,
    timeline: &Timeline,
    drive: bool,
    hubs: Option<&crate::hubs::Hubs>,
) {
    let dt = crate::model::STEP;
    if drive {
        let t = mech.t;
        let owned = hubs.map(crate::hubs::Hubs::motors).unwrap_or_default();
        timeline.apply_except(mech, real.as_deref_mut(), t, &owned);
        if let Some(h) = hubs {
            h.before_step(mech, real.as_deref_mut(), dt);
        }
    }
    match real {
        Some(r) => r.step(mech, &[], dt),
        None => mech.step(dt),
    }
    if drive && let Some(h) = hubs {
        h.after_step(mech, dt);
    }
    stuck.update(mech, timeline);
}

/// Where the worker's time goes, for agents (the `live_profile` tool): off until [`set`] turns it
/// on, then the worker measures its steps by stage ([`kb_mech::timing`]) and keeps a [`Sample`] a
/// second, the latest [`KEEP`]. One switch for the process: a window has one play worker.
///
/// [`set`]: profile::set
/// [`Sample`]: profile::Sample
/// [`KEEP`]: profile::KEEP
pub mod profile {
    use serde::Serialize;
    use std::collections::VecDeque;
    use std::sync::Mutex;
    use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

    /// How many samples are kept (one a second).
    pub const KEEP: usize = 60;

    static ON: AtomicBool = AtomicBool::new(false);
    static SAMPLES: Mutex<VecDeque<Sample>> = Mutex::new(VecDeque::new());
    /// Workers started since the app began: a sample names the one it came from.
    pub(super) static RUNS: AtomicUsize = AtomicUsize::new(0);

    /// One stage's share of a second ([`kb_mech::timing::StageTime`]).
    #[derive(Debug, Clone, PartialEq, Serialize)]
    pub struct StageSample {
        pub stage: &'static str,
        /// Time in its scopes less the scopes inside them (ms).
        pub own_ms: f64,
        /// Time in its scopes, everything inside included (ms).
        pub whole_ms: f64,
        pub calls: u64,
    }

    /// A stage over several samples: `share` is its own time's share of the time spent stepping.
    #[derive(Debug, Clone, PartialEq, Serialize)]
    pub struct StageTotal {
        pub stage: &'static str,
        pub own_ms: f64,
        pub whole_ms: f64,
        pub calls: u64,
        pub share: f64,
    }

    /// Island velocity solves of up to `up_to` coordinates (`None`: larger than the last size).
    #[derive(Debug, Clone, PartialEq, Serialize)]
    pub struct IslandSample {
        pub up_to: Option<usize>,
        pub solves: u64,
        pub ms: f64,
    }

    /// About a second of the worker's computing.
    #[derive(Debug, Clone, PartialEq, Serialize)]
    pub struct Sample {
        /// The worker it came from (a change made in the window starts another).
        pub run: usize,
        /// Model time at its end (s).
        pub model_t: f64,
        /// Wall time it covers (s).
        pub wall_s: f64,
        /// Model seconds computed in it.
        pub model_s: f64,
        /// Model seconds computed per wall second (1 keeps up with real time).
        pub model_s_per_wall_s: f64,
        /// The share of the wall time spent stepping: the rest the worker waited, far enough
        /// ahead of the play head.
        pub busy: f64,
        /// Model seconds per second spent stepping: how fast it computes when it computes.
        pub model_s_per_busy_s: f64,
        pub steps: usize,
        pub ms_per_step: f64,
        /// How far past the play head it had computed at its end (model s).
        pub ahead_s: f64,
        /// The timeline's end was computed: nothing more comes.
        pub ended: bool,
        /// The largest island solved (coordinates).
        pub largest_island: usize,
        /// Stages that ran, by own time, the most first.
        pub stages: Vec<StageSample>,
        /// Island solves by size.
        pub islands: Vec<IslandSample>,
    }

    /// Several samples added up.
    #[derive(Debug, Clone, Default, PartialEq, Serialize)]
    pub struct Summary {
        pub samples: usize,
        pub wall_s: f64,
        pub model_s: f64,
        pub model_s_per_wall_s: f64,
        pub busy: f64,
        pub model_s_per_busy_s: f64,
        pub steps: usize,
        pub ms_per_step: f64,
        /// The latest sample's.
        pub ahead_s: f64,
        pub largest_island: usize,
        /// Stages by own time, the most first.
        pub stages: Vec<StageTotal>,
        pub islands: Vec<IslandSample>,
    }

    /// Turns profiling on (from no samples) or off (the samples stay to be read).
    pub fn set(on: bool) {
        if on && !ON.load(Ordering::Relaxed) {
            SAMPLES.lock().expect("profile poisoned").clear();
        }
        ON.store(on, Ordering::Relaxed);
    }

    pub fn is_on() -> bool {
        ON.load(Ordering::Relaxed)
    }

    /// The latest `n` samples, the oldest first.
    pub fn latest(n: usize) -> Vec<Sample> {
        let s = SAMPLES.lock().expect("profile poisoned");
        s.iter().skip(s.len().saturating_sub(n)).cloned().collect()
    }

    pub(super) fn push(s: Sample) {
        let mut q = SAMPLES.lock().expect("profile poisoned");
        if q.len() >= KEEP {
            q.pop_front();
        }
        q.push_back(s);
    }

    /// A second's sample from its totals: `step_ms` is the time spent stepping, `ahead_s` how far
    /// past the play head it ended and `ended` whether the timeline's end was computed.
    pub(super) fn sample(
        run: usize,
        model_t: f64,
        wall_s: f64,
        model_s: f64,
        (steps, step_ms): (usize, f64),
        (ahead_s, ended): (f64, bool),
        t: &kb_mech::timing::Timings,
    ) -> Sample {
        use kb_mech::timing::{SIZES, Stage};
        let mut stages: Vec<StageSample> = Stage::ALL
            .iter()
            .map(|&(s, stage)| {
                let st = t.stage(s);
                StageSample { stage, own_ms: st.own_ms, whole_ms: st.whole_ms, calls: st.calls }
            })
            .filter(|s| s.calls > 0)
            .collect();
        stages.sort_by(|a, b| b.own_ms.total_cmp(&a.own_ms));
        let islands = t
            .islands
            .iter()
            .enumerate()
            .filter(|(_, (n, _))| *n > 0)
            .map(|(i, &(solves, ms))| IslandSample { up_to: SIZES.get(i).copied(), solves, ms })
            .collect();
        Sample {
            run,
            model_t,
            wall_s,
            model_s,
            model_s_per_wall_s: model_s / wall_s.max(1e-9),
            busy: (step_ms / 1e3 / wall_s.max(1e-9)).min(1.0),
            model_s_per_busy_s: if step_ms > 0.0 { model_s / (step_ms / 1e3) } else { 0.0 },
            steps,
            ms_per_step: step_ms / steps.max(1) as f64,
            ahead_s,
            ended,
            largest_island: t.largest_island,
            stages,
            islands,
        }
    }

    /// `samples` added up.
    pub fn summary(samples: &[Sample]) -> Summary {
        let Some(last) = samples.last() else { return Summary::default() };
        let wall_s: f64 = samples.iter().map(|s| s.wall_s).sum();
        let model_s: f64 = samples.iter().map(|s| s.model_s).sum();
        let steps: usize = samples.iter().map(|s| s.steps).sum();
        let step_ms: f64 = samples.iter().map(|s| s.ms_per_step * s.steps as f64).sum();
        let mut stages: Vec<StageSample> = Vec::new();
        let mut islands: Vec<IslandSample> = Vec::new();
        for s in samples {
            for st in &s.stages {
                match stages.iter_mut().find(|x| x.stage == st.stage) {
                    Some(x) => (x.own_ms, x.whole_ms, x.calls) = (x.own_ms + st.own_ms, x.whole_ms + st.whole_ms, x.calls + st.calls),
                    None => stages.push(st.clone()),
                }
            }
            for i in &s.islands {
                match islands.iter_mut().find(|x| x.up_to == i.up_to) {
                    Some(x) => (x.solves, x.ms) = (x.solves + i.solves, x.ms + i.ms),
                    None => islands.push(i.clone()),
                }
            }
        }
        stages.sort_by(|a, b| b.own_ms.total_cmp(&a.own_ms));
        islands.sort_by_key(|i| i.up_to.unwrap_or(usize::MAX));
        Summary {
            samples: samples.len(),
            wall_s,
            model_s,
            model_s_per_wall_s: model_s / wall_s.max(1e-9),
            busy: (step_ms / 1e3 / wall_s.max(1e-9)).min(1.0),
            model_s_per_busy_s: if step_ms > 0.0 { model_s / (step_ms / 1e3) } else { 0.0 },
            steps,
            ms_per_step: step_ms / steps.max(1) as f64,
            ahead_s: last.ahead_s,
            largest_island: samples.iter().map(|s| s.largest_island).max().unwrap_or(0),
            stages: stages
                .into_iter()
                .map(|s| StageTotal {
                    share: if step_ms > 0.0 { s.own_ms / step_ms } else { 0.0 },
                    stage: s.stage,
                    own_ms: s.own_ms,
                    whole_ms: s.whole_ms,
                    calls: s.calls,
                })
                .collect(),
            islands,
        }
    }
}

/// The worker's place in time: the next frame and copy are kept when the model reaches them.
struct Marks {
    frame: f64,
    snap: f64,
}

impl Marks {
    /// Keeps a frame (and a copy) once `state` has reached the next one.
    fn keep(&mut self, state: &State, ahead: &Mutex<Ahead>) {
        let t = state.mech.t;
        // (A hair under counts: steps of 1/240 s add up to a hair under each 1/60 s.)
        let frame = t >= self.frame - 1e-9;
        let snap = t >= self.snap - 1e-9;
        if !frame && !snap {
            return;
        }
        let copy = snap.then(|| state.clone());
        let mut a = ahead.lock().expect("play run poisoned");
        if frame {
            a.frames.push_back((t, state.mech.q.clone()));
            while self.frame <= t + 1e-9 {
                self.frame += FRAME_DT;
            }
        }
        if let Some(c) = copy {
            a.snaps.push_back(c);
            while self.snap <= t + 1e-9 {
                self.snap += SNAP_EVERY;
            }
        }
    }
}

fn work(
    mut state: State,
    mut timeline: Timeline,
    shared: &Mutex<Option<Frame>>,
    ahead: &Mutex<Ahead>,
    head: &AtomicU64,
    stop: &AtomicBool,
    timelines: &Receiver<Timeline>,
) -> State {
    // Computing speed over the last second or so of computing: (model time, steps, ms) at points.
    let mut window: VecDeque<(f64, usize, f64)> = VecDeque::new();
    let (mut step_ms_total, mut steps_total) = (0.0, 0usize);
    let mut ended = false;
    let mut published = false;
    let mut marks = Marks { frame: state.mech.t, snap: state.mech.t };
    marks.keep(&state, ahead);
    // `KB_WORKER_LOG`, and profiling for agents ([`profile`]): once a second, what playing costs
    // on this thread.
    let log = std::env::var_os("KB_WORKER_LOG").is_some();
    let run = profile::RUNS.fetch_add(1, Ordering::Relaxed) + 1;
    let mut measuring = false;
    let (mut log_at, mut log_sim, mut log_steps, mut log_step_ms) = (Instant::now(), state.mech.t, 0usize, 0.0);
    while !stop.load(Ordering::Relaxed) {
        let profiling = profile::is_on();
        if (log || profiling) != measuring {
            measuring = !measuring;
            if measuring {
                kb_mech::timing::enable();
                (log_at, log_sim, log_steps, log_step_ms) = (Instant::now(), state.mech.t, steps_total, step_ms_total);
            } else {
                kb_mech::timing::disable();
            }
        }
        if measuring && log_at.elapsed() >= Duration::from_secs(1) {
            let real = log_at.elapsed().as_secs_f64();
            let at = f64::from_bits(head.load(Ordering::Relaxed));
            let (steps, step_ms) = (steps_total - log_steps, step_ms_total - log_step_ms);
            let t = kb_mech::timing::take();
            if log {
                eprintln!(
                    "play worker: computed {:.2} model s in {real:.2} s, {steps} steps ({:.2} ms each), {:.1} s past the play head",
                    state.mech.t - log_sim,
                    step_ms / steps.max(1) as f64,
                    state.mech.t - at,
                );
                let stages: Vec<String> = kb_mech::timing::Stage::ALL
                    .iter()
                    .map(|&(s, name)| (name, t.stage(s)))
                    .filter(|(_, st)| st.own_ms >= 1.0)
                    .map(|(name, st)| format!("{name} {:.0} ms/{}", st.own_ms, st.calls))
                    .collect();
                if !stages.is_empty() {
                    eprintln!("  own time: {} · largest island {}", stages.join(", "), t.largest_island);
                }
            }
            if profiling {
                let ahead_s = state.mech.t - at;
                profile::push(profile::sample(run, state.mech.t, real, state.mech.t - log_sim, (steps, step_ms), (ahead_s, ended), &t));
            }
            (log_at, log_sim, log_steps, log_step_ms) = (Instant::now(), state.mech.t, steps_total, step_ms_total);
        }
        let mut new_timeline = None;
        while let Ok(t) = timelines.try_recv() {
            new_timeline = Some(t);
        }
        let at = f64::from_bits(head.load(Ordering::Relaxed));
        if let Some(t) = new_timeline {
            // What was computed past the play head followed the old timeline: from the copy
            // before the head it is computed again.
            timeline = t;
            ended = false;
            let mut a = ahead.lock().expect("play run poisoned");
            if let Some(i) = a.snaps.iter().rposition(|s| s.mech.t <= at + 1e-9) {
                a.snaps.truncate(i + 1);
                state = a.snaps[i].clone();
                let from = state.mech.t;
                a.frames.retain(|f| f.0 <= from + 1e-9);
                a.ended = false;
                marks = Marks { frame: a.frames.back().map_or(from, |f| f.0 + FRAME_DT), snap: from + SNAP_EVERY };
                published = false;
                // (What is measured counts from there.)
                log_sim = log_sim.min(from);
            }
        }
        // What is far enough behind the play head goes (a copy before the head stays, to stop at).
        {
            let mut a = ahead.lock().expect("play run poisoned");
            while a.frames.len() > 1 && a.frames.front().is_some_and(|f| f.0 < at - BEHIND) {
                a.frames.pop_front();
            }
            while a.snaps.len() > 1 && a.snaps.get(1).is_some_and(|s| s.mech.t <= at - BEHIND) {
                a.snaps.pop_front();
            }
        }
        let target = at + AHEAD;
        let work_start = Instant::now();
        let mut steps = 0;
        while !ended && state.mech.t < target && work_start.elapsed() < Duration::from_millis(33) && !stop.load(Ordering::Relaxed) {
            step(&mut state.mech, state.real.as_mut(), &mut state.stuck, &timeline, true, state.hubs.as_ref());
            steps += 1;
            ended = timeline.stops() && state.mech.t >= timeline.length;
            marks.keep(&state, ahead);
        }
        if ended {
            ahead.lock().expect("play run poisoned").ended = true;
        }
        if steps > 0 {
            step_ms_total += work_start.elapsed().as_secs_f64() * 1e3;
            steps_total += steps;
            published = false;
            window.push_back((state.mech.t, steps_total, step_ms_total));
            while window.len() > 2 && window.front().is_some_and(|w| step_ms_total - w.2 > 1000.0) {
                window.pop_front();
            }
        }
        // A copy when there is something new and the UI has taken the last one.
        if !published && shared.lock().expect("play run poisoned").is_none() {
            let (speed, ms_per_step) = match window.front() {
                Some(&(s0, n0, ms0)) if steps_total > n0 && step_ms_total > ms0 => {
                    ((state.mech.t - s0) / ((step_ms_total - ms0) / 1e3), (step_ms_total - ms0) / (steps_total - n0) as f64)
                }
                _ => (1.0, 0.0),
            };
            let frame = Frame { state: state.clone(), speed, ms_per_step, ended };
            *shared.lock().expect("play run poisoned") = Some(frame);
            published = true;
        }
        if steps == 0 {
            std::thread::sleep(Duration::from_millis(2));
        }
    }
    state
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(steps: usize, step_ms: f64, stages: &[(&'static str, f64, u64)]) -> profile::Sample {
        profile::Sample {
            run: 1,
            model_t: 0.0,
            wall_s: 1.0,
            model_s: steps as f64 * crate::model::STEP,
            model_s_per_wall_s: 0.0,
            busy: 0.0,
            model_s_per_busy_s: 0.0,
            steps,
            ms_per_step: step_ms / steps as f64,
            ahead_s: steps as f64,
            ended: false,
            largest_island: steps,
            stages: stages.iter().map(|&(stage, own_ms, calls)| profile::StageSample { stage, own_ms, whole_ms: own_ms, calls }).collect(),
            islands: vec![profile::IslandSample { up_to: Some(8), solves: 2, ms: 1.0 }],
        }
    }

    /// Samples add up: stages by own time, their share of the stepping time, the latest lead.
    #[test]
    fn samples_add_up_to_a_summary() {
        let a = sample(100, 400.0, &[("velocity", 300.0, 100), ("poses", 50.0, 100)]);
        let b = sample(140, 600.0, &[("poses", 100.0, 140), ("stops", 380.0, 140)]);
        let s = profile::summary(&[a, b]);
        assert_eq!((s.samples, s.steps, s.largest_island), (2, 240, 140));
        assert!((s.wall_s - 2.0).abs() < 1e-12 && (s.ms_per_step - 1000.0 / 240.0).abs() < 1e-9);
        assert!((s.busy - 0.5).abs() < 1e-12 && (s.model_s_per_wall_s - 240.0 * crate::model::STEP / 2.0).abs() < 1e-12);
        assert_eq!(s.ahead_s, 140.0);
        let names: Vec<_> = s.stages.iter().map(|t| (t.stage, t.calls)).collect();
        assert_eq!(names, [("stops", 140), ("velocity", 100), ("poses", 240)]);
        assert!((s.stages[2].share - 0.15).abs() < 1e-12);
        assert_eq!((s.islands.len(), s.islands[0].solves), (1, 4));
        assert_eq!(profile::summary(&[]), profile::Summary::default());
    }

    /// Profiling on, the worker keeps a sample a second of what its steps cost; off, no more.
    #[test]
    fn the_worker_is_profiled_while_profiling_is_on() {
        let mech = Mechanism::build(&kb_connect::ConnectivityGraph::default(), &[], None);
        let timeline = Timeline::for_mechanism(&mech);
        let state = State { mech, real: None, stuck: Watch::default(), hubs: None };
        profile::set(true);
        let run = PlayRun::start(state, timeline).expect("a thread");
        let began = Instant::now();
        while profile::latest(1).is_empty() && began.elapsed() < Duration::from_secs(10) {
            std::thread::sleep(Duration::from_millis(20));
        }
        profile::set(false);
        drop(run.stop(None));
        let s = profile::latest(profile::KEEP);
        assert_eq!(s.len(), 1, "{s:?}");
        let s = &s[0];
        assert!(s.steps > 0 && s.model_s > 0.0 && s.wall_s >= 1.0, "{s:?}");
        assert!(s.ahead_s > 0.0 && s.ahead_s <= AHEAD + 0.1, "{s:?}");
        assert!(s.stages.iter().any(|t| t.stage == "step" && t.calls as usize == s.steps), "{s:?}");
    }
}
