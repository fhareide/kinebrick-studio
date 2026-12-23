//! The Kinebrick engine's simulation layer: everything between the LDraw document and a running
//! mechanism that has no UI in it. Studio (`kb_app`) draws and edits through it; other front ends
//! (a game, a CLI) can too. See `docs/plans/engine-split.md`.

pub mod agent;
pub mod agent_edit;
pub mod air;
pub mod ball_cache;
pub mod ball_check;
pub mod ball_run;
pub mod balls;
pub mod body_list;
pub mod camera_path;
pub mod cams;
pub mod chain_cams;
pub mod chain_riders;
pub mod clutch;
pub mod conn_view;
pub mod connect;
pub mod connect_to;
pub mod controls;
pub mod crash;
pub mod drag;
pub mod drive_history;
pub mod explain;
pub mod export;
pub mod flex_axles;
pub mod flex_follow;
pub mod flex_riders;
pub mod handles;
pub mod hubs;
pub mod inferred;
pub mod interference;
pub mod level;
pub mod limits_view;
pub mod linkage;
pub mod loader;
pub mod mjcf;
pub mod model;
pub mod model_lines;
pub mod motion;
pub mod overrides;
pub mod paths;
pub mod pivot;
pub mod placement;
pub mod play_run;
pub mod problems;
pub mod range;
pub mod real_motors;
pub mod report;
pub mod rotors;
pub mod track_cams;
pub use kb_editor::rod;
pub mod sink_bin;
pub mod slide_along;
pub mod stall;
pub mod stuck;
pub mod timeline;
pub mod tracked;

pub use paths::{cache_dir, library_dir, load_store, open_chosen, open_library, open_library_in};

/// What the headless runs (`report::run`, `balls::ball_test`) take from the command line.
#[derive(Debug, Clone, Default)]
pub struct RunArgs {
    pub model: Option<std::path::PathBuf>,
    /// Seconds to simulate.
    pub sim_time: f64,
    /// Run with *Real motors* (motor dynamics and electrics) and record their telemetry.
    pub dynamics: bool,
    /// Add the static torque readout to the record.
    pub torque: bool,
    /// The power unit (`data/power.ron`) for *Real motors*, over the model's `POWER` line.
    pub power: Option<String>,
    /// What to drive for a posed export: `motors`, `auto` (the busiest gear train) or a scene
    /// instance's body; `None` leaves it at rest.
    pub drive: Option<String>,
    /// Driver speed (rpm) for `drive`.
    pub rpm: f64,
    /// Add the parts that cut into each other where they are built to the record.
    pub overlaps: bool,
    /// Balls run through a posed or animated export.
    pub balls: Option<BallArgs>,
}

/// A headless picture's ball run.
#[derive(Debug, Clone, Copy, Default)]
pub struct BallArgs {
    pub looped: bool,
    pub feed: Option<ball_run::Feed>,
    /// Balls in all (`None`: as the setup pours).
    pub count: Option<usize>,
    /// Seconds the balls have run when the first picture is taken.
    pub lead: f64,
    pub physics: kb_physics::BallPhysics,
}
