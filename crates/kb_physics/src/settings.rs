//! The builder's ball settings: how finely the balls are stepped and what they are made of. The
//! defaults are the values the ball world was tuned with (S08 §1, §2, §5).

use serde::{Deserialize, Serialize};

/// How the ball world runs. Saved with the app's settings; every ball run (Simulate balls, Fast
/// videos, an agent's `drop_balls`) starts with them.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct BallPhysics {
    /// Ball steps per simulation step (1/240 s): more catch fast balls and thin parts.
    pub sub_steps: u32,
    /// Solver passes per (sub-)step: more settle piles and pinches.
    pub solver_iterations: u32,
    /// How near (mm) a ball and a part may come before contact is worked out.
    pub contact_margin_mm: f64,
    /// Friction between balls and parts.
    pub friction: f64,
    /// Bounciness: 0 stops dead, 1 bounces back as high.
    pub restitution: f64,
    /// Air drag on a ball (per second).
    pub damping: f64,
    /// The fastest a ball may go (m/s).
    pub max_speed: f64,
    /// Balls that reach a sink stay in it, piling up, instead of being taken out (not in loop
    /// mode). Off: a sink takes them out, as before.
    pub keep_in_sink: bool,
    /// Balls that fall off the module stay on the floor (the table under it) instead of being
    /// taken out.
    pub keep_on_floor: bool,
    /// A kept ball (in the sink or on the floor) that has come to rest is frozen: it stays put as
    /// a fixed ball others rest on, and costs nothing more to simulate.
    pub freeze_at_rest: bool,
}

impl Default for BallPhysics {
    fn default() -> Self {
        Self {
            sub_steps: 1,
            solver_iterations: 4,
            contact_margin_mm: 2.0,
            friction: 0.35,
            restitution: 0.4,
            damping: 0.01,
            max_speed: 3.0,
            keep_in_sink: false,
            keep_on_floor: false,
            freeze_at_rest: false,
        }
    }
}

/// Each setting's range.
pub const SUB_STEPS: std::ops::RangeInclusive<u32> = 1..=8;
pub const SOLVER_ITERATIONS: std::ops::RangeInclusive<u32> = 1..=16;
pub const CONTACT_MARGIN_MM: std::ops::RangeInclusive<f64> = 1.0..=40.0;
pub const FRICTION: std::ops::RangeInclusive<f64> = 0.0..=1.5;
pub const RESTITUTION: std::ops::RangeInclusive<f64> = 0.0..=0.95;
pub const DAMPING: std::ops::RangeInclusive<f64> = 0.0..=2.0;
pub const MAX_SPEED: std::ops::RangeInclusive<f64> = 0.5..=10.0;

impl BallPhysics {
    /// Within the ranges (a hand-edited settings file can't make the balls blow up).
    pub fn clamped(self) -> Self {
        let f = |x: f64, r: std::ops::RangeInclusive<f64>, d: f64| if x.is_finite() { x.clamp(*r.start(), *r.end()) } else { d };
        let d = Self::default();
        Self {
            sub_steps: self.sub_steps.clamp(*SUB_STEPS.start(), *SUB_STEPS.end()),
            solver_iterations: self.solver_iterations.clamp(*SOLVER_ITERATIONS.start(), *SOLVER_ITERATIONS.end()),
            contact_margin_mm: f(self.contact_margin_mm, CONTACT_MARGIN_MM, d.contact_margin_mm),
            friction: f(self.friction, FRICTION, d.friction),
            restitution: f(self.restitution, RESTITUTION, d.restitution),
            damping: f(self.damping, DAMPING, d.damping),
            max_speed: f(self.max_speed, MAX_SPEED, d.max_speed),
            ..self
        }
    }

    /// The settings that differ from the defaults, as `name value` (for notes and answers).
    pub fn changed(&self) -> Vec<String> {
        let d = Self::default();
        let mut out = Vec::new();
        let mut put = |on: bool, s: String| {
            if on {
                out.push(s);
            }
        };
        put(self.sub_steps != d.sub_steps, format!("sub_steps {}", self.sub_steps));
        put(self.solver_iterations != d.solver_iterations, format!("solver_iterations {}", self.solver_iterations));
        put(self.contact_margin_mm != d.contact_margin_mm, format!("contact_margin_mm {}", self.contact_margin_mm));
        put(self.friction != d.friction, format!("friction {}", self.friction));
        put(self.restitution != d.restitution, format!("restitution {}", self.restitution));
        put(self.damping != d.damping, format!("damping {}", self.damping));
        put(self.max_speed != d.max_speed, format!("max_speed {}", self.max_speed));
        put(self.keep_in_sink, "keep_in_sink".to_string());
        put(self.keep_on_floor, "keep_on_floor".to_string());
        put(self.freeze_at_rest, "freeze_at_rest".to_string());
        out
    }
}
