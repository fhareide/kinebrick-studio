//! Where a step's time goes (plan `docs/plans/sim-engine.md`, SE1).
//!
//! Scopes are kept per thread and cost nothing until [`enable`] is called on it (the headless
//! report does; the app does not). A [`scope`] measures from where it is made to where it is
//! dropped. Scopes nest: each [`Stage`] gets its **own** time (what its scopes took less the
//! scopes inside them) and its **whole** time, so the own times of all stages add up to the time
//! spent under the outermost scopes.

use std::cell::RefCell;
use std::time::Instant;

/// What a scope measures.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Stage {
    /// One `Mechanism::step`.
    Step,
    /// One step of the motor dynamics (Real motors), with the kinematic step inside it.
    Dynamics,
    /// The velocity solve of the islands (`solve_islands`).
    Velocity,
    /// The velocity solves the motor dynamics make per lead motor (`solve_islands` on some).
    Sensitivity,
    /// Contacts and strings in the velocity solve (`one_sided`).
    Contacts,
    /// Loop closure (`close_loops`).
    Loops,
    /// Finding and placing contact stops from the collision shapes (`stop_contacts`).
    Stops,
    /// Forward kinematics (`update_poses`).
    Poses,
    /// `rebuild_islands`.
    Rebuild,
    /// Dense decompositions (SVD, eigen, rank), wherever they are made.
    Decompose,
    /// Building constraint rows and the dense matrices from them (gears, loops, drivers, the
    /// bodies' motion for the least-motion choice).
    Assemble,
    /// Choosing the speeds of joints nothing constrains (`hang_free_parts`).
    Hang,
    /// In `stop_contacts`: finding the pairs a step ran into each other.
    StopsFind,
    /// In `stop_contacts`: pairs about to meet (`place_ahead`).
    StopsAhead,
    /// In `stop_contacts`: measuring the stops again where the step ended (`refresh_stops`).
    StopsRefresh,
}

const STAGES: usize = 15;

impl Stage {
    /// Every stage with its name in reports.
    pub const ALL: [(Stage, &'static str); STAGES] = [
        (Stage::Step, "step"),
        (Stage::Dynamics, "dynamics"),
        (Stage::Velocity, "velocity"),
        (Stage::Sensitivity, "sensitivity"),
        (Stage::Contacts, "contacts"),
        (Stage::Loops, "loops"),
        (Stage::Stops, "stops"),
        (Stage::Poses, "poses"),
        (Stage::Rebuild, "rebuild"),
        (Stage::Decompose, "decompose"),
        (Stage::Assemble, "assemble"),
        (Stage::Hang, "hang"),
        (Stage::StopsFind, "stops: find"),
        (Stage::StopsAhead, "stops: ahead"),
        (Stage::StopsRefresh, "stops: refresh"),
    ];
}

/// Island sizes (coordinates) the velocity solves are counted by: up to 8, 32, 128, 512, more.
pub const SIZES: [usize; 4] = [8, 32, 128, 512];

/// One stage's totals.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct StageTime {
    /// Scopes entered.
    pub calls: u64,
    /// Time in its scopes less the scopes inside them (ms).
    pub own_ms: f64,
    /// Time in its scopes, everything inside included (ms).
    pub whole_ms: f64,
}

/// The totals since [`enable`] or the last [`take`].
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Timings {
    stages: [StageTime; STAGES],
    /// Island velocity solves by size ([`SIZES`], then larger): how many, and their time (ms).
    pub islands: [(u64, f64); SIZES.len() + 1],
    /// The largest island solved (coordinates).
    pub largest_island: usize,
}

impl Timings {
    pub fn stage(&self, s: Stage) -> StageTime {
        self.stages[s as usize]
    }
}

#[derive(Default)]
struct Local {
    on: bool,
    totals: Timings,
    /// Open scopes: stage, start, time of the scopes inside it so far (ns).
    open: Vec<(Stage, Instant, u128)>,
}

thread_local! {
    static LOCAL: RefCell<Local> = RefCell::new(Local::default());
}

/// Starts measuring on this thread, from zero.
pub fn enable() {
    LOCAL.with(|l| {
        let mut l = l.borrow_mut();
        l.on = true;
        l.totals = Timings::default();
        l.open.clear();
    });
}

/// Stops measuring on this thread.
pub fn disable() {
    LOCAL.with(|l| l.borrow_mut().on = false);
}

/// This thread's totals so far, which start again from zero. Scopes still open are not in them.
pub fn take() -> Timings {
    LOCAL.with(|l| std::mem::take(&mut l.borrow_mut().totals))
}

/// A running measurement ([`scope`]).
#[derive(Debug)]
#[must_use = "a scope measures until it is dropped"]
pub struct Scope(bool);

/// Measures `stage` until the returned value is dropped.
pub fn scope(stage: Stage) -> Scope {
    LOCAL.with(|l| {
        let mut l = l.borrow_mut();
        if l.on {
            l.open.push((stage, Instant::now(), 0));
        }
        Scope(l.on)
    })
}

impl Drop for Scope {
    fn drop(&mut self) {
        if !self.0 {
            return;
        }
        LOCAL.with(|l| {
            let mut l = l.borrow_mut();
            // (Measuring was switched off or restarted inside the scope: nothing to close.)
            let Some((stage, start, inside)) = l.open.pop() else { return };
            let whole = start.elapsed().as_nanos();
            if let Some(parent) = l.open.last_mut() {
                parent.2 += whole;
            }
            let t = &mut l.totals.stages[stage as usize];
            t.calls += 1;
            t.own_ms += whole.saturating_sub(inside) as f64 / 1e6;
            t.whole_ms += whole as f64 / 1e6;
        });
    }
}

/// A running measurement of one island's velocity solve ([`island`]).
#[derive(Debug)]
#[must_use = "it measures until it is dropped"]
pub struct IslandScope(Option<(Instant, usize)>);

/// Measures the velocity solve of an island of `coords` coordinates until dropped.
pub fn island(coords: usize) -> IslandScope {
    IslandScope(LOCAL.with(|l| l.borrow().on).then(|| (Instant::now(), coords)))
}

impl Drop for IslandScope {
    fn drop(&mut self) {
        let Some((start, coords)) = self.0 else { return };
        LOCAL.with(|l| {
            let mut l = l.borrow_mut();
            let slot = SIZES.iter().position(|&s| coords <= s).unwrap_or(SIZES.len());
            let e = &mut l.totals.islands[slot];
            e.0 += 1;
            e.1 += start.elapsed().as_secs_f64() * 1e3;
            l.totals.largest_island = l.totals.largest_island.max(coords);
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nothing_is_measured_until_enabled() {
        disable();
        take();
        drop(scope(Stage::Step));
        drop(island(3));
        assert_eq!(take(), Timings::default());
    }

    #[test]
    fn a_stage_s_own_time_leaves_out_the_scopes_inside_it() {
        enable();
        {
            let _step = scope(Stage::Step);
            std::thread::sleep(std::time::Duration::from_millis(5));
            {
                let _v = scope(Stage::Velocity);
                let _i = island(40);
                std::thread::sleep(std::time::Duration::from_millis(20));
            }
        }
        let t = take();
        disable();
        let (step, vel) = (t.stage(Stage::Step), t.stage(Stage::Velocity));
        assert_eq!((step.calls, vel.calls), (1, 1));
        assert!(vel.own_ms >= 20.0 && vel.whole_ms >= 20.0);
        assert!(step.whole_ms >= 25.0);
        // The step's own time is what the velocity scope did not take.
        assert!((step.own_ms - (step.whole_ms - vel.whole_ms)).abs() < 1e-6);
        assert!(step.own_ms >= 5.0 && step.own_ms < step.whole_ms - 19.0);
        assert_eq!(t.islands[2].0, 1);
        assert_eq!(t.largest_island, 40);
        assert_eq!(take(), Timings::default());
    }
}
