//! Kinebrick Studio desktop app (P1: viewer).
//!
//! ```text
//! kinebrick-studio [model.ldr|.mpd] [--library <dir|complete.zip>]
//!              [--bench [--frames N]]                       orbit for N frames after loading, print timings, exit
//!              [--no-aa]                                    window: draw without anti-aliasing (to compare)
//!              [--screenshot out.png [--size WxH] [--yaw R] [--pitch R]]   headless render, no window
//!              [--screenshot out.png --rendered PASSES[,FRAMES] [--world NAME|FILE.hdr] [--key K] [--sky S]]   the Rendered look, headless
//!              [--rendered-view [--rendered-edges]]          window: start in the Rendered view (with its edge lines)
//!              [--edge-width <points>]                     window: part edges this wide in both views (not saved)
//!              [--export-gltf out.glb [--drive motors --sim-time S] [--anim S [--fps F]]]   posed/animated model for offline rendering
//!              [--export-gltf out.glb --play-balls steady|loop|batch|batch,loop [--anim S] [--sim-time S]]   with the balls of a run
//!                                                            that has gone on for --sim-time (default 0 s, a still 8 s);
//!                                                            --screenshot and --render take --play-balls too
//!              [--render out.png|out.mp4 [--fast]]           the Render window's picture or video, headless, with the
//!                                                            saved render settings; `--fast` draws it with the app's
//!                                                            own renderer, not Cycles
//!              [--screenshot out.png --drive motors [--reverse] [--drive-anyway] --sim-time S]   simulate first (`--reverse`: motors backwards; `--drive-anyway`: binding linkages move on a best fit)
//!              [--placement-check] [--snap-all out.ldr]     list snap proposals; accept all and save a copy
//!              [--diff other.ldr]                            list what changed from the model to `other`
//!              [--diff-view other.ldr [--diff-focus N[:before]]]   window: open `other`, compared with the model
//!              [--diff-max-move LDU]                         diff: pair parts at most this far apart (default: settings)
//!              [--open-settings]                             window: open the Settings dialog at start
//!              [--settings-page PAGE] [--settings-search TEXT]   window: open Settings on a page (General, Appearance,
//!                                                            Keys, Building, Parts library, Part data, Compare, Agents,
//!                                                            Developer; a first word will do), searching for TEXT
//!              [--play-balls steady|loop|batch|batch,loop[,colliders][,cache][,keep][,helpers][,pick|,adjust]]   window: start a ball run
//!                                                            once loaded (pours into the detected input unless a setup
//!                                                            is saved; `pick` stops at "where do the balls go in?",
//!                                                            `adjust` at the box editor; `cache` computes 30 s
//!                                                            ahead and plays it back; `keep` keeps balls in the sink
//!                                                            and on the floor, frozen at rest, and `helpers` draws
//!                                                            the input and sink boxes, for this run only)
//!                                                            (with --ui-screenshot: capture at --sim-time, default 8 s)
//!              [--ball-test list|bins|run[:batch][:loop]|x,y,z;…]   headless ball runs (P7a)
//!              [--edit-script edits.ron [--screenshot out.png]]   run edit commands headless, save the
//!                                                            script's `save` file, render the result
//!              [--mcp]                                       MCP server for AI agents over stdio, read-only (see mcp.rs)
//!              [--allow-agents]                              window: let agents in for this run (see live.rs)
//!              [--new] [--simulate] [--maximized]            window: start a new model (also without a model); open it in
//!                                                            Simulate; open the window maximised
//!                                                            (models open in Build; --build is accepted)
//!              [--record-clip id | --record-clips all|id,…]  window: record help clips (data/help/clips.ron) as GIFs
//!              [--check-tutorials]                           read the tutorial recipes (data/tutorials/), list problems
//!              [--tutorial id]                               window: start a tutorial's guided tour (Help › Tutorials)
//!              [--update-from version]                       window: check for updates at start as if this were that version
//!              [--dev]                                       window: offer the Tutorial editor outside a source checkout
//!              [--record-steps out.ron]                      window: write what is done (and --ui-actions) as a
//!                                                            tutorial recipe; step:N starts a step
//!              [--record-tutorial id|all|id,… [--out DIR]]   window: record tutorials as MP4 (default 1920x1080
//!                                                            with --size; into DIR/<id>/, default target/tutorials);
//!                                                            also a recipe file.ron or a folder of them;
//!                                                            --no-captions leaves out captions and cards,
//!                                                            --no-cursor the cursor, clicks and keys
//!              [--recover <autosave folder>]                 window: open a recovery copy (as Recover does)
//!              [--ui-actions a,b,…]                          window: run Build actions once the model is ready;
//!                                                            the real keyboard and mouse are ignored
//!                                                            (KB_SCRIPT_INPUT=1 lets them through)
//!                                                            (select:N, attached, attached-all, link:x;y,
//!                                                            unlink:x;y, hanging:x;y, press:Shift+L (a key, at
//!                                                            the pointer:x;y), all, none, delete,
//!                                                            duplicate, copy, paste, undo, redo, build, simulate,
//!                                                            replace, replace:3649.dat (Replace part with the
//!                                                            palette's chosen part / with that part),
//!                                                            palette:Gears/Spur, search:text, add:3648b.dat, colour:4,
//!                                                            pick:2780.dat, hover:x;y, click, tab, roll, tip, esc,
//!                                                            hoverat:x;y;z (hover over that model point; grabat:,
//!                                                            dragat: grab and drag there),
//!                                                            import-bin:set.pbg (an LDCad parts bin, no dialog),
//!                                                            resolve-bin, resolve-apply (its missing parts window),
//!                                                            resolve-missing (that window for the model's missing
//!                                                            parts), add-studio-parts (Checks' offer),
//!                                                            extra-add:path, extra-remove:N, settings-save
//!                                                            (with --open-settings: the extra parts, no dialog),
//!                                                            angle:3673.dat (the thumbnail angle window),
//!                                                            reveal:3673.dat (a tile's Show in category),
//!                                                            press:Ctrl+- (and Ctrl++, Ctrl+0: the UI size),
//!                                                            snap-tuning (its window, in developer mode),
//!                                                            edit:3001.dat (the part in the connector editor),
//!                                                            grab:x;y, drag:x;y, release,
//!                                                            pointer:x;y (egui's pointer, points),
//!                                                            mousedown, mouseup (egui's left button, at that pointer; rightdown, rightup the right),
//!                                                            hold:shift|ctrl|ctrl+shift|none (modifiers held for those clicks),
//!                                                            manual[:topic] (the manual open), example:<file>.ldr
//!                                                            (File > Examples: opens a working copy), seek:T (the
//!                                                            timeline's play head), tlkey:N:T:V[r] (a key on track N),
//!                                                            tlrate:N:R (track N's knob on the Play tab, e.g. -0.5),
//!                                                            sweep (Check interference), sorting:<id> (the palette's Sort by),
//!                                                            ask-submodel (the name dialog), close-discard, tab-new, tab-open:<file>, tab-next, tab-previous, tab-close, tab-discard, tabs (printed), close-window, submodel-cmd (as Ctrl+G), make-submodel:name, release-submodel,
//!                                                            eye:L (the Parts pane's eye of the main file's line L),
//!                                                            parts-view:bodies|file|flat (the Parts pane's view),
//!                                                            curvepoint:F (a double-click at share F of the edited
//!                                                            flexible part's path), enddragat:x;y;z (the held grip
//!                                                            dragged to that model point), editcurve (Edit hose/tube),
//!                                                            newpoint (N), pointeron:F / pointerat:x;y;z (egui's
//!                                                            pointer on the selected part's path / a model point),
//!                                                            pointaxis:K:A (point K's Move arrow A taken, 0 X 1 Y 2 Z, 3 a cable's twist ring),
//!                                                            pointrings / pointarrows (R / G on the point),
//!                                                            pointhandle:K:S (point K's Bézier handle tip S taken, 0 in 1 out),
//!                                                            reset (back to the rest pose, the air let out),
//!                                                            freeze (Freeze model: the pose and the running balls as parts),
//!                                                            quit (closes the window, edits dropped: end a script with it))
//! ```
// Release builds open no console window; `kb_console::attach_parent` gives a terminal its output back.
#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]

mod actions;
mod body_links;
mod body_ui;
mod modes;
use kb_sim::{
    ball_run, balls, conn_view, connect_to, drag, export, linkage, loader, model_lines, motion, overrides, pivot, placement, problems,
    real_motors, report, stall,
};
pub use kb_sim::{cache_dir, load_store, open_library};
mod air_view;
mod autosave;
mod ball_settings_ui;
mod band_ui;
mod bin_resolve;
mod chain_ui;
mod clip_record;
mod common_colours;
mod connect_ui;
mod control_pose;
mod controller_ui;
mod controls_ui;
mod curve_sim;
mod curve_ui;
mod diff;
mod dock;
mod edit_script;
mod examples;
mod fast;
mod ffmpeg_install;
mod flex_axle_convert;
mod flex_spin_sim;
mod follow_cam;
mod gizmo;
mod headless;
mod help;
mod helper_home;
mod joint_ui;
mod keymap;
mod keys_bar;
mod kit;
mod ldcad_cable_ui;
mod library_download;
mod library_ui;
mod limits_ui;
mod link_glyphs;
mod links;
mod live;
mod live_edit;
mod live_explain;
mod live_file;
mod live_look;
mod live_motion;
mod live_picture;
mod live_view;
mod mcp;
mod mech_panel;
mod mechanics_ui;
mod mechanism_ui;
mod messages;
mod missing_parts;
mod motor_pose;
mod moved_parts;
mod palette_sources;
mod palette_ui;
mod part_editor;
mod parts_bodies;
mod parts_ui;
mod path_draw;
mod play_ui;
mod pneumatic_convert;
mod pose_box;
mod problem_ui;
mod program_ui;
mod render;
mod rendered;
mod selection_ui;
mod settings;
mod settings_ui;
mod shock_convert;
mod shock_sim;
mod shock_ui;
mod source_ui;
mod splash;
mod step_log;
mod string_ui;
mod stuck_ui;
mod tabs;
mod theme;
mod thumbs;
mod timeline_ui;
mod tour;
mod turn_about;
mod tutorial;
mod tutorial_editor;
mod tutorial_overlay;
mod ujoint_ui;
mod update;
mod valve_ui;
mod view;
mod why_ui;

use egui_winit::winit;
use help::HelpExt;
use kb_ldraw::Library;
use kb_mesh::{Lod, MeshCache};
use kb_render::{OrbitCamera, Renderer, Viewport, wgpu};
use kit::{MenuItem, icon};
use loader::{LoadMsg, Loader};
use std::collections::{BTreeSet, VecDeque};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant};
use view::ModelView;
use winit::application::ApplicationHandler;
use winit::event::WindowEvent;
use winit::event_loop::{ActiveEventLoop, EventLoop};
use winit::window::{Window, WindowId};

#[derive(Debug, Clone, Default)]
pub struct Args {
    pub model: Option<PathBuf>,
    pub library: Option<PathBuf>,
    pub bench: bool,
    pub no_aa: bool,
    pub frames: u32,
    pub screenshot: Option<PathBuf>,
    /// With --screenshot: the Rendered look, as (passes, frames of a turntable).
    pub rendered: Option<(u32, u32)>,
    /// The window starts in the Rendered view.
    pub rendered_view: bool,
    /// The Rendered view starts with its edge lines on.
    pub rendered_edges: bool,
    pub edge_width: Option<f32>,
    /// --rendered keeps the view's level of detail, not the best.
    pub view_lod: bool,
    /// Stops a --rendered turntable early, for slow orbits.
    pub frames_max: Option<u32>,
    /// A bundled world or a `.hdr` file for --rendered.
    pub world: Option<String>,
    /// The key light and world strength for --rendered.
    pub key: Option<f32>,
    pub sky: Option<f32>,
    /// Headless: write the (posed) model as `.glb` for offline rendering.
    pub export_gltf: Option<PathBuf>,
    /// Headless: write the model with no `0 !KINEBRICK` lines, for other LDraw programs.
    pub export_clean: Option<PathBuf>,
    /// `--export-gltf`: seconds of animation to record after `--sim-time` (0 = a still pose).
    pub anim: f64,
    pub fps: f64,
    /// Windowed capture including the UI, taken once loading finishes.
    pub ui_screenshot: Option<PathBuf>,
    pub size: (u32, u32),
    /// `--size` was given: a scripted window opens at that size too (else 1440 x 900).
    pub size_given: bool,
    pub yaw: Option<f32>,
    pub pitch: Option<f32>,
    /// Camera distance multiplier for screenshots (<1 = closer).
    pub zoom: f32,
    /// Overlays to enable at start: `connectors,joints,gears,clusters`.
    pub overlay: conn_view::OverlayOptions,
    /// Headless: drive a scene instance's body (`auto` = the first gear train).
    pub drive: Option<String>,
    pub rpm: f64,
    pub sim_time: f64,
    /// Headless: run the motors backwards (`--drive motors`).
    pub reverse: bool,
    /// Headless: let binding linkages move anyway (the banner's "Drive anyway").
    pub drive_anyway: bool,
    /// Headless: put driving rings in a mode before driving, by turning their levers:
    /// `RING:SIDE` pairs, comma separated (SIDE `0`, `1` or `n` for neutral).
    pub shift: Option<String>,
    /// Screenshot camera target `x,y,z` (LDU) and distance, overriding the framing.
    pub target: Option<[f32; 3]>,
    pub distance: Option<f32>,
    /// Focus problem N (screenshots).
    pub focus: Option<usize>,
    /// `moving` or `ghost` isolation (screenshots).
    pub isolate: Option<String>,
    /// Headless: sweep the driven mechanism through one driver turn and list collisions.
    pub interference: bool,
    /// Headless: list the placement check's snap proposals.
    pub placement_check: bool,
    /// Headless: accept every proposal (except cautioned ones) and save the model there.
    pub snap_all: Option<PathBuf>,
    /// Window: focus placement row N once the check (--placement-check) is done.
    pub snap_focus: Option<usize>,
    /// Headless: compare the model (A) with this one (B) and print the changes.
    pub diff: Option<PathBuf>,
    /// Headless, no GPU: run the model with its motors and write a JSON record (test pass).
    pub report: Option<PathBuf>,
    /// Headless: print the static torque readout (`docs/plans/static-torque.md`), and add it to
    /// `--report`'s record.
    pub torque: bool,
    /// `--overlaps`: `--report` lists the parts that cut into each other.
    pub overlaps: bool,
    /// Headless: run the report's simulation with *Real motors* (motor dynamics and electrics,
    /// plan p6-dynamics) and add the motors' telemetry to the record.
    pub dynamics: bool,
    /// The power unit (`data/power.ron`) for *Real motors*, over the model's `POWER` line.
    pub power: Option<String>,
    /// Headless, no GPU: `list` moving bodies, or drop balls at `x,y,z;…` and follow them.
    pub ball_test: Option<String>,
    /// Window: open this model (B) compared with the model given first (A, before).
    pub diff_view: Option<PathBuf>,
    /// Window: focus diff row N (and show it before the change) once the comparison is loaded.
    pub diff_focus: Option<(usize, bool)>,
    /// Diff: overrides the saved `max_move` setting for this run.
    pub diff_max_move: Option<f64>,
    /// Window: open the Settings dialog at start.
    pub open_settings: bool,
    /// Window: the Settings page to open on (`settings_ui::Page::parse`), and a search typed in it.
    pub settings_page: Option<String>,
    pub settings_search: Option<String>,
    /// Window: open the Render window at start.
    pub open_render: bool,
    /// Headless: render a photoreal still or video with Cycles, using the saved render settings.
    pub render: Option<PathBuf>,
    /// Headless (--screenshot): write the model's connection overrides back into this copy and
    /// read it again (a round trip of the override writer).
    pub write_connections: Option<PathBuf>,
    /// Headless (`--screenshot`): apply every suggested fix at once and report before and after.
    pub apply_suggested: bool,
    /// Headless: edit commands to run on the model (`kb_editor::script`); with `--screenshot`, the
    /// edited model is rendered.
    pub edit_script: Option<PathBuf>,
    /// Window: select this part once the model is ready (a scene instance number, or an `ID` like
    /// `p1`).
    pub select: Option<String>,
    /// Window: start with a new, empty model.
    pub new_model: bool,
    /// Window: open the model in Simulate instead of Build (benchmarks always do).
    pub simulate: bool,
    /// Window: open maximised (filling the screen).
    pub maximized: bool,
    /// Window: open this recovery copy (an autosave folder) at start.
    pub recover: Option<PathBuf>,
    /// Window: Build actions to run one per frame once the model is ready (a test hook).
    pub ui_actions: Vec<String>,
    /// `--render`: with the app's own renderer, not Cycles.
    pub fast: bool,
    /// Start a ball run once the model is ready (`steady`, `loop`, `batch`, `batch,loop`); headless,
    /// the picture, video or export has its balls.
    pub play_balls: Option<String>,
    /// Window: record the help clip with this id (`data/help/clips.ron`), save it and exit.
    pub record_clip: Option<String>,
    /// Record these help clips (`all`, or ids separated by commas), each in its own window.
    pub record_clips: Option<String>,
    /// `--check-tutorials`: read every tutorial recipe (`data/tutorials/`), list its problems, exit.
    pub check_tutorials: bool,
    /// `--record-tutorial`: record this tutorial (`all`, or ids separated by commas: each in its
    /// own window) as a video.
    pub record_tutorial: Option<String>,
    /// `--out`: where `--record-tutorial` writes (a folder per tutorial).
    pub out: Option<PathBuf>,
    /// `--no-captions`: `--record-tutorial` leaves out the captions and the title and end cards
    /// (a video narrated over); the cursor and the keys stay.
    pub no_captions: bool,
    /// `--no-cursor`: `--record-tutorial` draws no cursor, clicks or keys (a showcase shot).
    pub no_cursor: bool,
    /// `--tutorial`: start this tutorial's guided tour, as Help › Tutorials does.
    pub tutorial: Option<String>,
    /// `--update-from`: check for updates at start (scripted runs too) as if this were that
    /// version, to try the update dialog.
    pub update_from: Option<String>,
    /// `--record-steps`: write what is done as a tutorial recipe here (`step_log`).
    pub record_steps: Option<PathBuf>,
    /// Serve MCP over stdio instead of opening anything.
    pub mcp: bool,
    /// Window: agents may reach it through `--mcp`, whatever the setting says.
    pub allow_agents: bool,
}

impl Args {
    /// What the engine's headless runs take from these.
    fn run_args(&self) -> kb_sim::RunArgs {
        kb_sim::RunArgs {
            model: self.model.clone(),
            sim_time: self.sim_time,
            dynamics: self.dynamics,
            torque: self.torque,
            power: self.power.clone(),
            drive: self.drive.clone(),
            rpm: self.rpm,
            overlaps: self.overlaps,
            balls: self.play_balls.is_some().then(|| self.ball_args(self.anim <= 0.0)),
        }
    }

    /// The ball run `--play-balls` asks for. A still's has gone on for 8 s unless `--sim-time` says
    /// how long; a video's starts with the first picture.
    fn ball_args(&self, still: bool) -> kb_sim::BallArgs {
        let mode = self.play_balls.as_deref().unwrap_or_default();
        kb_sim::BallArgs {
            looped: mode.contains("loop"),
            feed: mode.contains("batch").then_some(ball_run::Feed::BATCH),
            count: None,
            lead: if self.sim_time > 0.0 || !still { self.sim_time } else { 8.0 },
            physics: settings::Settings::load().balls,
        }
    }

    /// The balls of a `--render`: `--play-balls`, or in a moving video the Render window's saved choice.
    fn render_balls(&self, p: &render::RenderPrefs) -> Option<kb_sim::BallArgs> {
        let moving = p.animated() && p.motion != render::Motion::Still;
        // (`--drive` says how to pose it, without balls unless they are asked for.)
        let wanted = self.play_balls.is_some() || (moving && p.balls && self.drive.is_none());
        wanted.then(|| self.ball_args(!moving))
    }
}

fn parse_args() -> Result<Args, String> {
    let mut a = Args { frames: 600, size: (1280, 800), zoom: 1.0, rpm: 30.0, fps: 30.0, ..Default::default() };
    let mut it = std::env::args().skip(1);
    while let Some(arg) = it.next() {
        let mut val = |name: &str| it.next().ok_or(format!("{name} needs a value"));
        match arg.as_str() {
            "--library" => a.library = Some(val("--library")?.into()),
            "--bench" => a.bench = true,
            "--no-aa" => a.no_aa = true,
            "--frames" => a.frames = val("--frames")?.parse().map_err(|_| "bad --frames")?,
            "--screenshot" => a.screenshot = Some(val("--screenshot")?.into()),
            "--rendered" => {
                let v = val("--rendered")?;
                let (p, f) = v.split_once(',').unwrap_or((&v, "1"));
                a.rendered = Some((p.parse().map_err(|_| "bad --rendered")?, f.parse().map_err(|_| "bad --rendered")?));
            }
            "--rendered-view" => a.rendered_view = true,
            "--rendered-edges" => a.rendered_edges = true,
            "--edge-width" => a.edge_width = Some(val("--edge-width")?.parse().map_err(|_| "bad --edge-width")?),
            "--view-lod" => a.view_lod = true,
            "--frames-max" => a.frames_max = Some(val("--frames-max")?.parse().map_err(|_| "bad --frames-max")?),
            "--world" => a.world = Some(val("--world")?),
            "--key" => a.key = Some(val("--key")?.parse().map_err(|_| "bad --key")?),
            "--sky" => a.sky = Some(val("--sky")?.parse().map_err(|_| "bad --sky")?),
            "--export-gltf" => a.export_gltf = Some(val("--export-gltf")?.into()),
            "--export-clean" => a.export_clean = Some(val("--export-clean")?.into()),
            "--anim" => a.anim = val("--anim")?.parse().map_err(|_| "bad --anim")?,
            "--fps" => a.fps = val("--fps")?.parse().map_err(|_| "bad --fps")?,
            "--ui-screenshot" => a.ui_screenshot = Some(val("--ui-screenshot")?.into()),
            "--size" => {
                let v = val("--size")?;
                let (w, h) = v.split_once('x').ok_or("--size is WxH")?;
                a.size = (w.parse().map_err(|_| "bad width")?, h.parse().map_err(|_| "bad height")?);
                a.size_given = true;
            }
            "--yaw" => a.yaw = Some(val("--yaw")?.parse().map_err(|_| "bad --yaw")?),
            "--overlay" => a.overlay = conn_view::OverlayOptions::parse(&val("--overlay")?),
            "--drive" => a.drive = Some(val("--drive")?),
            "--rpm" => a.rpm = val("--rpm")?.parse().map_err(|_| "bad --rpm")?,
            "--sim-time" => a.sim_time = val("--sim-time")?.parse().map_err(|_| "bad --sim-time")?,
            "--target" => {
                let v: Vec<f32> = val("--target")?.split(',').filter_map(|x| x.trim().parse().ok()).collect();
                a.target = Some(<[f32; 3]>::try_from(v.as_slice()).map_err(|_| "--target is x,y,z")?);
            }
            "--distance" => a.distance = Some(val("--distance")?.parse().map_err(|_| "bad --distance")?),
            "--focus" => a.focus = Some(val("--focus")?.parse().map_err(|_| "bad --focus")?),
            "--isolate" => a.isolate = Some(val("--isolate")?),
            "--interference" => a.interference = true,
            "--reverse" => a.reverse = true,
            "--drive-anyway" => a.drive_anyway = true,
            "--shift" => a.shift = Some(val("--shift")?),
            "--placement-check" => a.placement_check = true,
            "--snap-all" => a.snap_all = Some(val("--snap-all")?.into()),
            "--snap-focus" => a.snap_focus = Some(val("--snap-focus")?.parse().map_err(|_| "bad --snap-focus")?),
            "--diff" => a.diff = Some(val("--diff")?.into()),
            "--report" => a.report = Some(val("--report")?.into()),
            "--torque" => a.torque = true,
            "--overlaps" => a.overlaps = true,
            "--dynamics" => a.dynamics = true,
            "--power" => a.power = Some(val("--power")?),
            "--ball-test" => a.ball_test = Some(val("--ball-test")?),
            "--diff-view" => a.diff_view = Some(val("--diff-view")?.into()),
            "--diff-max-move" => a.diff_max_move = Some(val("--diff-max-move")?.parse().map_err(|_| "bad --diff-max-move")?),
            "--open-settings" => a.open_settings = true,
            "--settings-page" => {
                a.settings_page = Some(val("--settings-page")?);
                a.open_settings = true;
            }
            "--settings-search" => {
                a.settings_search = Some(val("--settings-search")?);
                a.open_settings = true;
            }
            "--open-render" => a.open_render = true,
            "--render" => a.render = Some(val("--render")?.into()),
            "--fast" => a.fast = true,
            "--play-balls" => a.play_balls = Some(val("--play-balls")?),
            "--write-connections" => a.write_connections = Some(val("--write-connections")?.into()),
            "--select" => a.select = Some(val("--select")?),
            "--new" => a.new_model = true,
            "--record-clip" => a.record_clip = Some(val("--record-clip")?),
            "--record-clips" => a.record_clips = Some(val("--record-clips")?),
            "--check-tutorials" => a.check_tutorials = true,
            "--record-tutorial" => a.record_tutorial = Some(val("--record-tutorial")?),
            "--tutorial" => a.tutorial = Some(val("--tutorial")?),
            "--update-from" => a.update_from = Some(val("--update-from")?),
            "--record-steps" => a.record_steps = Some(val("--record-steps")?.into()),
            "--dev" => tutorial_editor::set_dev(),
            "--out" => a.out = Some(val("--out")?.into()),
            "--no-captions" => a.no_captions = true,
            "--no-cursor" => a.no_cursor = true,
            "--mcp" => a.mcp = true,
            "--allow-agents" => a.allow_agents = true,
            "--build" => a.simulate = false,
            "--simulate" => a.simulate = true,
            "--maximized" => a.maximized = true,
            "--recover" => a.recover = Some(val("--recover")?.into()),
            "--ui-actions" => {
                a.ui_actions = val("--ui-actions")?.split(',').map(|s| s.trim().to_string()).filter(|s| !s.is_empty()).collect()
            }
            "--apply-suggested" => a.apply_suggested = true,
            "--edit-script" => a.edit_script = Some(val("--edit-script")?.into()),
            "--diff-focus" => {
                let v = val("--diff-focus")?;
                let (n, before) = v.strip_suffix(":before").map_or((v.as_str(), false), |n| (n, true));
                a.diff_focus = Some((n.parse().map_err(|_| "bad --diff-focus")?, before));
            }
            "--zoom" => a.zoom = val("--zoom")?.parse().map_err(|_| "bad --zoom")?,
            "--pitch" => a.pitch = Some(val("--pitch")?.parse().map_err(|_| "bad --pitch")?),
            s if s.starts_with("--") => return Err(format!("unknown option {s}")),
            s => a.model = Some(s.into()),
        }
    }
    Ok(a)
}

/// The logo (`assets/logo/icon-256.png`, made by `cargo xtask icons`) for the title bar and
/// taskbar. macOS takes the app bundle's icon instead.
fn window_icon() -> Option<winit::window::Icon> {
    let (rgba, w, h) = logo_rgba()?;
    winit::window::Icon::from_rgba(rgba, w, h).ok()
}

/// The window at start: 2880 × 1800, or as much of that as fits in 90% of the monitor (same
/// shape), in the middle of it.
/// Where a window `size` big sits centred on a monitor (its top left on the monitor when it is
/// bigger).
fn centred_on(
    monitor: winit::dpi::PhysicalSize<u32>,
    origin: winit::dpi::PhysicalPosition<i32>,
    size: winit::dpi::PhysicalSize<u32>,
) -> winit::dpi::PhysicalPosition<i32> {
    let x = origin.x + (monitor.width.saturating_sub(size.width) / 2) as i32;
    let y = origin.y + (monitor.height.saturating_sub(size.height) / 2) as i32;
    winit::dpi::PhysicalPosition::new(x, y)
}

/// The monitor holding the desktop point `at` ("x,y"), if any.
fn monitor_at(event_loop: &ActiveEventLoop, at: Option<&str>) -> Option<winit::monitor::MonitorHandle> {
    let (x, y) = at?.split_once(',')?;
    let (x, y): (i32, i32) = (x.trim().parse().ok()?, y.trim().parse().ok()?);
    event_loop.available_monitors().find(|m| {
        let (o, s) = (m.position(), m.size());
        x >= o.x && y >= o.y && x < o.x + s.width as i32 && y < o.y + s.height as i32
    })
}

fn centred_window(
    monitor: winit::dpi::PhysicalSize<u32>,
    origin: winit::dpi::PhysicalPosition<i32>,
) -> (winit::dpi::PhysicalSize<u32>, winit::dpi::PhysicalPosition<i32>) {
    let (want_w, want_h) = (2880.0_f64, 1800.0_f64);
    let fit = (0.9 * f64::from(monitor.width) / want_w).min(0.9 * f64::from(monitor.height) / want_h).min(1.0);
    let (w, h) = ((want_w * fit) as u32, (want_h * fit) as u32);
    let x = origin.x + ((monitor.width.saturating_sub(w)) / 2) as i32;
    let y = origin.y + ((monitor.height.saturating_sub(h)) / 2) as i32;
    (winit::dpi::PhysicalSize::new(w, h), winit::dpi::PhysicalPosition::new(x, y))
}

/// The logo's pixels (RGBA, width, height), for the window icon and the splash.
pub fn logo_rgba() -> Option<(Vec<u8>, u32, u32)> {
    let mut dec = png::Decoder::new(std::io::Cursor::new(&include_bytes!("../assets/logo/icon-256.png")[..]));
    dec.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
    let mut reader = dec.read_info().ok()?;
    let mut buf = vec![0; reader.output_buffer_size()?];
    let info = reader.next_frame(&mut buf).ok()?;
    buf.truncate(info.buffer_size());
    Some((buf, info.width, info.height))
}

/// The app's part data: ours, with the copy of LDCad's shadow library in `data/ldcad-shadow`
/// unless the setting turns it off.
pub fn load_app_store(settings: &settings::Settings) -> kb_partdata::PartDataStore {
    let store = load_store();
    if settings.ldcad_shadow { store } else { store.without_ldcad() }
}

/// What the Settings dialog says about LDCad's data: the commit and date of the copy in use.
fn shadow_note(store: &kb_partdata::PartDataStore) -> Option<String> {
    let dir = store.ldcad_dir()?;
    let text = std::fs::read_to_string(dir.join("SOURCE.md")).unwrap_or_default();
    let field = |k: &str| text.lines().find_map(|l| l.strip_prefix(&format!("- {k}: "))).map(|v| v.trim().to_string());
    let commit = field("Commit").and_then(|c| c.split('`').nth(1).map(|s| s.chars().take(7).collect::<String>()));
    Some(match (commit, field("Fetched")) {
        (Some(c), Some(f)) => format!("{} parts, copy of commit {c} fetched {f}.", store.ldcad().map_or(0, |l| l.len())),
        _ => format!("{} parts.", store.ldcad().map_or(0, |l| l.len())),
    })
}

fn main() {
    kb_console::attach_parent();
    // A panic on any thread leaves a report in the log folder (Help › Report a problem…).
    kb_sim::crash::install();
    let mut args = match parse_args() {
        Ok(a) => a,
        Err(e) => {
            eprintln!("error: {e}");
            std::process::exit(2);
        }
    };
    if args.mcp {
        if let Err(e) = mcp::run(args.library.clone()) {
            eprintln!("error: {e}");
            std::process::exit(1);
        }
        return;
    }
    if let Some(l) = &args.library {
        tutorial_editor::set_library(l);
    }
    if args.check_tutorials {
        if let Err(e) = tutorial::check_all() {
            eprintln!("error: {e}");
            std::process::exit(1);
        }
        return;
    }
    let lib = match &args.library {
        Some(p) => open_library(Some(p)),
        None => kb_sim::open_chosen(&settings::Settings::load().library),
    };
    if let Some(spec) = args.ball_test.clone() {
        if let Err(e) = lib.and_then(|lib| balls::ball_test(&lib, &args.run_args(), &spec)) {
            eprintln!("error: {e}");
            std::process::exit(1);
        }
        return;
    }
    if args.report.is_some() || args.torque {
        let out = args.report.clone();
        if let Err(e) = lib.and_then(|lib| report::run(&lib, &args.run_args(), out.as_deref())) {
            eprintln!("error: {e}");
            std::process::exit(1);
        }
        return;
    }
    if let Some(b) = args.diff.clone() {
        let mut opts = settings::Settings::load().diff;
        opts.max_move = args.diff_max_move.unwrap_or(opts.max_move);
        let result = match &args.model {
            Some(a) => lib.and_then(|lib| diff::print_diff(&lib, a, &b, &opts.options())),
            None => Err("--diff needs a model to compare against".into()),
        };
        if let Err(e) = result {
            eprintln!("error: {e}");
            std::process::exit(1);
        }
        return;
    }
    if let Some(out) = args.export_clean.clone() {
        let result = match &args.model {
            Some(model) => export_clean_file(model, &out),
            None => Err("--export-clean needs a model".into()),
        };
        if let Err(e) = result {
            eprintln!("error: {e}");
            std::process::exit(1);
        }
        println!("wrote {}", out.display());
        return;
    }
    if let Some(out) = args.export_gltf.clone() {
        if let Err(e) = lib.and_then(|lib| export::export_gltf(&lib, &args.run_args(), args.anim, args.fps, &out)) {
            eprintln!("error: {e}");
            std::process::exit(1);
        }
        return;
    }
    if let Some(script) = args.edit_script.clone()
        && args.screenshot.is_none()
    {
        let result = match &args.model {
            Some(model) => lib.and_then(|lib| edit_script::run(&lib, model, &script)),
            None => Err("--edit-script needs a model to edit".into()),
        };
        if let Err(e) = result {
            eprintln!("error: {e}");
            std::process::exit(1);
        }
        return;
    }
    if let Some(out) = args.render.clone() {
        if let Err(e) = lib.and_then(|lib| render::render_headless(&lib, &args, &out)) {
            eprintln!("error: {e}");
            std::process::exit(1);
        }
        return;
    }
    if let Some(out) = args.screenshot.clone() {
        let result = lib.and_then(|lib| headless::screenshot(&lib, &args, &out));
        if let Err(e) = result {
            eprintln!("error: {e}");
            std::process::exit(1);
        }
        return;
    }
    if let Some(which) = args.record_clips.clone() {
        if let Err(e) = clip_record::record_all(&which, args.library.as_deref()) {
            eprintln!("error: {e}");
            std::process::exit(1);
        }
        return;
    }
    // A tutorial is recorded at 1920 x 1080 unless --size says otherwise.
    if args.record_tutorial.is_some() && !args.size_given {
        (args.size, args.size_given) = ((1920, 1080), true);
    }
    let tutorial_out = args.out.clone().unwrap_or_else(clip_record::default_tutorial_out);
    if let Some(which) = args.record_tutorial.clone().filter(|w| w == "all" || w.contains(',') || Path::new(w).is_dir()) {
        if let Err(e) =
            clip_record::record_tutorials(&which, &tutorial_out, args.size, args.no_captions, args.no_cursor, args.library.as_deref())
        {
            eprintln!("error: {e}");
            std::process::exit(1);
        }
        return;
    }
    // A help clip or a tutorial: its model and actions, the actions held until the model has
    // settled.
    let recorder = args.record_clip.clone().map(|id| clip_record::Recorder::new(&id));
    let recorder = recorder.or_else(|| {
        args.record_tutorial
            .clone()
            .map(|id| clip_record::Recorder::tutorial(&id, &tutorial_out, args.size, args.no_captions, args.no_cursor))
    });
    let recorder = match recorder {
        Some(Ok((r, model))) => {
            args.model = Some(model);
            args.simulate = r.spec.simulate;
            args.ui_actions = r.spec.actions.clone();
            args.ui_actions.push("wait:0".into());
            Some(r)
        }
        Some(Err(e)) => {
            eprintln!("error: {e}");
            std::process::exit(1);
        }
        None => None,
    };
    let event_loop = EventLoop::<live::Request>::with_user_event().build().expect("create event loop");
    kb_open_files::listen();
    let mut app = App::new(args, lib);
    app.recorder = recorder;
    app.live_proxy = Some(event_loop.create_proxy());
    stall::start();
    event_loop.run_app(&mut app).expect("run event loop");
    app.live = None;
    app.poll_save(Duration::MAX);
    if let Some(code) = app.exit_code {
        std::process::exit(code);
    }
}

/// A save whose files a worker writes: Windows can hold a program's first write into a user
/// folder for seconds (while it checks the program), and the window stays live meanwhile.
struct Saving {
    kind: SaveKind,
    job: view::SaveJob,
    rx: std::sync::mpsc::Receiver<Result<Vec<PathBuf>, String>>,
    started: Instant,
    /// "Saving…" was shown.
    noted: bool,
}

/// How long a save is waited for in its own frame (most finish in a few milliseconds).
const SAVE_WAIT: Duration = Duration::from_millis(100);

/// Samples per pixel of the anti-aliased view.
const MSAA: u32 = 4;

/// The warning on a part whose connectors were worked out from its geometry.
const AUTOMATIC_NOTE: &str = "Not in LDCad's data: its connectors were worked out automatically and may be wrong.";
/// The same on a part that came with its model.
const BUNDLED_NOTE: &str = "Came with this model, with no part data: its connectors were worked out automatically and may be wrong.";

/// Whether the part's connections were worked out from its geometry: connectors found in it, or
/// with no connectors from anyone, anti-studs from its bounds (a tile).
fn worked_out(
    store: &kb_partdata::PartDataStore,
    name: &kb_ldraw::PartName,
    data: &kb_partdata::ResolvedPart,
    bounds: Option<(glam::DVec3, glam::DVec3)>,
) -> bool {
    store.is_automatic(name) || (store.is_bare(name) && bounds.is_some_and(|b| kb_editor::snap::has_anti_studs(data, b)))
}

struct Gfx {
    window: Arc<Window>,
    surface: wgpu::Surface<'static>,
    device: wgpu::Device,
    queue: wgpu::Queue,
    config: wgpu::SurfaceConfiguration,
    renderer: Renderer,
    egui_renderer: egui_wgpu::Renderer,
    egui_state: egui_winit::State,
    adapter_name: String,
    /// Samples per pixel for an anti-aliased view (1 if the GPU can't).
    msaa: u32,
}

struct Bench {
    warmup: u32,
    frames_left: u32,
    times: Vec<f32>,
    /// Time spent building the UI (egui's pass, panes included), per frame.
    ui_times: Vec<f32>,
    ui_last: f32,
    load_ms: f64,
}

struct App {
    args: Args,
    /// The earlier version the opened model is compared with (model diff).
    diff_before: Option<PathBuf>,
    settings: settings::Settings,
    /// The Settings dialog's edits while it is open.
    settings_draft: Option<settings::Settings>,
    lib: Result<Arc<Library>, String>,
    /// Settings' Parts library: the download, and a new library on its way into use.
    library_ui: library_ui::LibraryUi,
    /// Extra parts that couldn't be read at the start: said once the model has opened.
    library_warning: Option<String>,
    /// The model last asked for, to open again under a new library.
    opening: Option<PathBuf>,
    /// The model is opening again under a new library: the camera stays, and this is its `build`.
    reopen_view: Option<bool>,
    /// The world map the renderer has (see `Settings::world`).
    world_set: Option<String>,
    cache: Arc<MeshCache>,
    store: Arc<kb_partdata::PartDataStore>,
    overlay: conn_view::OverlayOptions,
    applied_overlay: Option<(conn_view::OverlayOptions, bool, bool)>,
    /// X-ray as the builder had it when the Connections view opened: the view turns X-ray on and
    /// gives this back when it closes.
    links_xray: Option<bool>,
    /// The slip clutches tinted as slipping (scene instances).
    slip_tinted: Vec<usize>,
    /// Tubes tinted by their pressure (their instances).
    air_tinted: Vec<usize>,
    /// The range-of-motion overlay is on screen (cleared once when switched off).
    motion_shown: bool,
    /// The Render window is open; the render running or last finished in it; who runs Cycles, if found.
    render_open: bool,
    /// The 3D view's width over its height, last frame (the render camera's frame fits it).
    view_aspect: f32,
    /// The Snap tuning window (developer mode).
    snap_tuning: bool,
    /// A save whose files a worker is writing.
    saving: Option<Saving>,
    /// The tool on top of the view (Build): Select, Move or Rotate.
    tool: gizmo::Tool,
    /// The pick under way is for *Pick linked* (L, Shift+L) or *What hangs from it* (Alt+L).
    pick_link: Option<LinkPick>,
    /// The pick on its way back is a double-click's: it enters the submodel under it.
    pick_enter: bool,
    /// Box select: a drag that started on nothing, where it started (target pixels) and how it
    /// selects (Shift adds, Ctrl toggles).
    box_start: Option<((f32, f32), view::SelectMode)>,
    /// Box select let go: waiting for the box's pick ids (the parts seen in it).
    box_waiting: Option<view::SelectMode>,
    /// The `.ldr` model Save last offered to switch to `.mpd` (asked once per file).
    mpd_asked: Option<PathBuf>,
    /// *Make submodel*'s dialog is open, with this name typed.
    submodel_name: Option<String>,
    /// The pick under way is a click in Edit connections mode: where, and whether a double-click.
    links_pick: Option<(egui::Pos2, bool)>,
    /// The Mechanics pane's Connections tab showed last frame (its markers follow it).
    conn_tab_was: bool,
    /// The selection last frame, while connections show: a change puts the shown link away.
    links_sel: BTreeSet<usize>,
    /// The view asked for the hover pick last frame (the pointer is over it, Edit connections on).
    link_hover_wanted: bool,
    /// Frames skipped in a row (the surface not ready): since when, how many, and why.
    skipped: Option<(Instant, u32, String)>,
    /// The Connect tool asked what is under the pointer.
    connect_hover_wanted: bool,
    render_job: Option<render::RenderJob>,
    /// The link to agents, while it is on (`crate::live`).
    live: Option<live::Live>,
    /// What agents asked of this window since it started (the status bar's list).
    live_log: live::Log,
    /// The agents switch was pressed: applied at the start of the next frame.
    agents_toggle: bool,
    live_proxy: Option<winit::event_loop::EventLoopProxy<live::Request>>,
    /// Agents' requests waiting for the window to catch up (`live_edit`).
    live_waiting: Vec<live_edit::Waiting>,
    /// FFmpeg, for the Fast engine's videos, and its install if one is running or just ended.
    ffmpeg: Option<PathBuf>,
    ffmpeg_install: Option<ffmpeg_install::Install>,
    /// The notice after a crash, and Help › Report a problem….
    problems: problem_ui::ProblemUi,
    /// The update check and its dialog (at start, and Help › Check for updates).
    updates: update::UpdateUi,
    /// An update's installer is fetched and checked: the window closes (asking about unsaved
    /// changes first) and runs it on the way out.
    install_update: Option<PathBuf>,
    cycles: Option<render::Cycles>,
    /// Placement fixes were just saved: the reopened model's check reports what they changed.
    snap_report: Option<SnapBefore>,
    gfx: Option<Gfx>,
    egui: egui::Context,
    camera: OrbitCamera,
    camera_touched: bool,
    /// Where on the timeline the camera track last set the view: it sets it again when the play
    /// head moves (playing, scrubbing), and leaves the view alone while the head stands.
    camera_head: Option<f64>,
    /// `camkey:T` (a scripted run): a camera key at T from the view, set with the timeline's edits.
    ui_camera_key: Option<f64>,
    /// View › Follow selected part: the camera goes along with a part as the model plays.
    follow: Option<follow_cam::Follow>,
    /// The model in front; the others wait in `tabs`.
    model: Option<ModelView>,
    model_started: Instant,
    loader: Option<Loader>,
    tabs: tabs::Tabs,
    /// The tab each agent (its connection) last asked the window about (`live_request`).
    agent_tabs: std::collections::HashMap<u64, u64>,
    /// The latest message (set where something happened); [`messages::Log::follow`] logs each
    /// new one for the status bar and the Console pane.
    message: Option<String>,
    messages: messages::Log,
    /// (frame end time, frame duration ms) over the last second, for the FPS counter.
    frame_times: VecDeque<(Instant, f32)>,
    last_frame: Instant,
    bench: Option<Bench>,
    /// `KB_NO_WORKER` is set: playing steps on the UI thread, as before SE2c.
    no_worker: bool,
    settle_frames: u32,
    /// The Timeline pane: the key open for editing, a drag.
    timeline_ui: timeline_ui::State,
    /// Drive mode: left-dragging a moving part turns it (and its gear train).
    drive_mode: bool,
    /// Drive mode as it was last frame: leaving it in Build puts the mechanism back at rest.
    drive_was: bool,
    /// Drive mode: a drag started here (pixels) and waits for the pick under it; then the
    /// picked instance (0 = nothing).
    grab: Option<(f32, f32)>,
    grab_hit: Option<u32>,
    /// The grab had Alt held: a hanging part moves freely instead of swinging.
    grab_free: bool,
    /// Play the motors once the mechanism exists (`--drive motors`).
    auto_run: bool,
    /// The Balls section's options for the next run.
    ball_ui: BallUi,
    /// `--play-balls` started its run (it is not restarted after Stop).
    ball_ui_started: bool,
    /// The window was asked to close with unsaved changes: the close dialog is up.
    confirm_close: bool,
    /// The tab in front was asked to close with unsaved changes: its close dialog is up.
    confirm_tab: bool,
    /// Saving into the model file was asked for: the confirmation (what is saved, its text) is up.
    confirm_save: Option<(SaveKind, String)>,
    /// How the pending pick changes the selection (Shift adds, Ctrl toggles; Build only).
    pick_mode: view::SelectMode,
    /// A click takes the part's whole body (the Select tool's Body toggle), for the session.
    pick_bodies: bool,
    /// It was just turned on: the selection grows to whole bodies once this frame's picks are in.
    pick_bodies_grow: bool,
    /// The open model's recovery copy.
    autosave: Option<autosave::Autosave>,
    /// Recovery copies found at start, offered one by one.
    recover: Vec<(PathBuf, autosave::Entry)>,
    /// The palette dock, and its thumbnails (made with the window).
    palette: palette_ui::PaletteUi,
    /// A part is being dragged out of the palette (it follows the pointer until let go).
    palette_drag: bool,
    thumbs: Option<thumbs::Thumbs>,
    /// The Build and Simulate panel layouts, and whether they are saved (not in scripted runs).
    layouts: dock::Layouts,
    save_layouts: bool,
    parts_ui: parts_ui::PartsUi,
    source_ui: source_ui::SourceUi,
    /// The Program pane: a hub's Pybricks program.
    program_ui: program_ui::ProgramUi,
    /// The Parts workspace (the connector editor) is shown instead of Build or Simulate.
    parts_mode: bool,
    part_editor: part_editor::PartEditor,
    /// The connector editor's renderer (made when the workspace is first shown).
    part_view: Option<part_editor::PartView>,
    /// The guided tour running (Help › Tutorials), the view it was drawn over last frame
    /// (points) and where its step points.
    tour: Option<tour::Tour>,
    tour_view: Option<egui::Rect>,
    tour_target: Option<egui::Rect>,
    /// `--record-steps`: what the author does, written as a recipe; the part put down last
    /// frame (its point), for it.
    step_log: Option<step_log::StepLog>,
    step_placed: Option<glam::DVec3>,
    /// The Tutorial editor (Help › Tutorials › New or Edit, source checkouts), and the name
    /// being typed for a new tutorial.
    tutor: Option<tutorial_editor::Editor>,
    new_tutorial: Option<String>,
    /// The labelled controls the last frame drew, for `ui:` in a plain scripted run.
    ui_widgets: tutorial_overlay::Overlay,
    /// `--ui-actions` still to run, and what its `copy` copied.
    ui_queue: VecDeque<String>,
    ui_clip: Vec<String>,
    ui_last: Option<String>,
    /// `pointer:x;y`: where egui's pointer moves next in a scripted run (points).
    ui_pointer: Option<egui::Pos2>,
    /// `mousedown` / `mouseup` (`rightdown` / `rightup`): the left (right) button changes next, at
    /// the last `pointer:x;y`.
    ui_button: Option<(egui::Pos2, bool, egui::PointerButton)>,
    /// `--ui-actions press:Shift+L`: a key pressed (and let go) in the next frame, as typed.
    ui_key: Option<keymap::Chord>,
    /// `--ui-actions`' `type:text`: text typed into the focused field next frame.
    ui_text: Option<String>,
    /// Its modifiers are let go in the frame after.
    ui_key_held: bool,
    /// `--ui-actions hold:shift|ctrl|ctrl+shift`: modifiers held down for the clicks that follow,
    /// until `hold:none`.
    ui_held: Option<egui::Modifiers>,
    /// `wait:S` outside a recording: the scripted steps rest until then (wall clock).
    ui_wait: Option<Instant>,
    /// The last `pointer:x;y`.
    ui_pointer_at: egui::Pos2,
    exit_code: Option<i32>,
    /// `--record-clip`: the help clip being recorded.
    recorder: Option<clip_record::Recorder>,
    /// The splash screen, until it has faded out (none in scripted and measured runs).
    splash: Option<splash::Splash>,
}

/// Options for the next ball run.
#[derive(Debug, Clone, Copy, Default)]
struct BallUi {
    /// Balls reaching the sink go back to the input (30 in circulation).
    looped: bool,
    /// Pour this many balls every so many seconds (`None`: as each input says).
    feed: Option<ball_run::Feed>,
    /// Balls in all (`None`: as the setup pours).
    count: Option<usize>,
    /// Compute this many seconds ahead and play them back (`None`: live).
    cache: Option<u32>,
    /// "Show colliders" is on: the LOD, edge and body-colour settings it replaced, put back when
    /// it is switched off.
    colliders: Option<(Option<Lod>, bool, bool)>,
}

impl App {
    fn new(args: Args, lib: Result<Arc<Library>, String>) -> Self {
        let mut message = lib.as_ref().err().cloned();
        let store = Arc::new(load_app_store(&settings::Settings::load()));
        if store.is_empty() && message.is_none() {
            message = Some("No part data found (data/ folder); connectivity is disabled. Set KB_DATA.".into());
        }
        let overlay = args.overlay;
        let bench = args.bench.then(|| Bench {
            warmup: 30,
            frames_left: args.frames,
            times: Vec::new(),
            ui_times: Vec::new(),
            ui_last: 0.0,
            load_ms: 0.0,
        });
        let (mut settings, settings_read) = settings::Settings::load_read();
        if let Some(m) = args.diff_max_move {
            settings.diff.max_move = m;
        }
        let render_open = args.open_render;
        // No library is open yet, so older downloads can go on every system: only by settings read
        // from the file (the defaults name none, and would sweep the library in use), and never
        // in a scripted or measured run.
        let scripted = !args.ui_actions.is_empty() || args.ui_screenshot.is_some() || args.screenshot.is_some() || args.bench;
        if settings_read && !scripted {
            let chosen = [&settings.library.official, &settings.library.unofficial, &args.library].into_iter().flatten();
            let keep: Vec<&Path> = chosen.chain(&settings.library.extra).map(|p| p.as_path()).collect();
            library_download::sweep(&kb_sim::library_dir(), &keep);
        }
        let library_warning = if args.library.is_none() { library_ui::extras_warning(&settings.library) } else { None };
        // Scripted and measured runs use the default layout and leave the saved one alone.
        let save_layouts = args.ui_actions.is_empty() && args.ui_screenshot.is_none() && !args.bench;
        let cycles = if render_open { render::find_cycles(&settings.render) } else { None };
        // Scripted runs show the UI at 100% (and say so in the View menu).
        settings.ui_scale = if save_layouts { settings::ui_scale_clamped(settings.ui_scale) } else { 1.0 };
        let ui_scale = settings.ui_scale;
        let settings_page = args.settings_page.as_deref().and_then(settings_ui::Page::parse);
        let settings_search = args.settings_search.clone();
        let splash = match (save_layouts, settings.beta_seen) {
            (false, _) => None,
            (true, false) => Some(splash::Splash::beta_notice(settings.splash)),
            (true, true) => splash::Splash::at_start(settings.splash),
        };
        // Scripted and measured runs don't check for updates.
        let updates = update::UpdateUi::at_start(&settings, save_layouts, args.update_from.clone());
        Self {
            diff_before: if args.diff_view.is_some() { args.model.clone() } else { None },
            settings_draft: args.open_settings.then(|| settings.clone()),
            settings,
            library_warning,
            library_ui: library_ui::LibraryUi::new(args.library.clone()),
            opening: None,
            reopen_view: None,
            args,
            lib,
            cache: Arc::new(MeshCache::new(Some(&cache_dir()))),
            store,
            overlay,
            applied_overlay: None,
            links_xray: None,
            slip_tinted: Vec::new(),
            air_tinted: Vec::new(),
            motion_shown: false,
            render_open,
            view_aspect: 16.0 / 9.0,
            snap_tuning: false,
            saving: None,
            tool: gizmo::Tool::default(),
            pick_link: None,
            pick_enter: false,
            box_start: None,
            box_waiting: None,
            mpd_asked: None,
            submodel_name: None,
            links_pick: None,
            conn_tab_was: false,
            links_sel: BTreeSet::new(),
            link_hover_wanted: false,
            skipped: None,
            connect_hover_wanted: false,
            render_job: None,
            live: None,
            live_log: live::Log::default(),
            agents_toggle: false,
            live_proxy: None,
            live_waiting: Vec::new(),
            ffmpeg: None,
            ffmpeg_install: None,
            // Scripted and measured runs don't show the notice (nor take it away).
            problems: if save_layouts { problem_ui::ProblemUi::at_start() } else { Default::default() },
            updates,
            install_update: None,
            cycles,
            snap_report: None,
            gfx: None,
            egui: {
                let ctx = egui::Context::default();
                theme::install(&ctx);
                kit::init();
                // The UI size is the keymap's (rebindable) and saved; egui's own keys are off.
                ctx.options_mut(|o| o.zoom_with_keyboard = false);
                ctx.set_zoom_factor(ui_scale);
                if let Some(p) = settings_page {
                    settings_ui::goto(&ctx, p);
                }
                settings_ui::opened(&ctx, settings_search.as_deref());
                ctx
            },
            camera: OrbitCamera::default(),
            camera_head: None,
            ui_camera_key: None,
            camera_touched: false,
            follow: None,
            model: None,
            model_started: Instant::now(),
            loader: None,
            tabs: tabs::Tabs::default(),
            agent_tabs: Default::default(),
            message,
            messages: messages::Log::default(),
            frame_times: VecDeque::new(),
            last_frame: Instant::now(),
            bench,
            no_worker: std::env::var_os("KB_NO_WORKER").is_some(),
            settle_frames: 0,
            world_set: None,
            timeline_ui: timeline_ui::State::default(),
            drive_mode: false,
            drive_was: false,
            grab: None,
            grab_hit: None,
            grab_free: false,
            auto_run: false,
            ball_ui: BallUi::default(),
            ball_ui_started: false,
            confirm_close: false,
            confirm_tab: false,
            confirm_save: None,
            pick_mode: view::SelectMode::Replace,
            pick_bodies: false,
            pick_bodies_grow: false,
            autosave: None,
            recover: Vec::new(),
            palette: palette_ui::PaletteUi::default(),
            palette_drag: false,
            layouts: if save_layouts { dock::Layouts::load() } else { dock::Layouts::defaults() },
            save_layouts,
            parts_ui: Default::default(),
            source_ui: Default::default(),
            program_ui: Default::default(),
            parts_mode: false,
            part_editor: Default::default(),
            part_view: None,
            thumbs: None,
            tour: None,
            tour_view: None,
            tour_target: None,
            step_log: None,
            step_placed: None,
            tutor: None,
            new_tutorial: None,
            ui_widgets: tutorial_overlay::Overlay::default(),
            ui_queue: VecDeque::new(),
            ui_clip: Vec::new(),
            ui_last: None,
            ui_pointer: None,
            ui_button: None,
            ui_key: None,
            ui_text: None,
            ui_key_held: false,
            ui_held: None,
            ui_wait: None,
            ui_pointer_at: egui::Pos2::ZERO,
            exit_code: None,
            recorder: None,
            splash,
        }
    }

    /// Starts a new, empty model in Build mode, in a tab of its own.
    fn new_model(&mut self) {
        if self.tab_for_another() {
            self.new_here();
        }
    }

    /// Puts a new, empty model in the tab in front.
    fn new_here(&mut self) {
        self.number_new_model();
        self.show_model_text(None, &loader::new_model_text(), None);
    }

    /// Makes a model from text without the loader: a new model (`path` `None`), or a recovered
    /// copy (`disk`: the file's own bytes, so the recovered text counts as unsaved changes).
    fn show_model_text(&mut self, path: Option<PathBuf>, text: &[u8], disk: Option<Vec<u8>>) {
        if self.gfx.is_none() || self.lib.is_err() {
            return;
        }
        self.drop_autosave();
        (self.opening, self.reopen_view) = (None, None);
        let (Some(g), Ok(lib)) = (&mut self.gfx, &self.lib) else { return };
        self.loader = None;
        g.renderer = Renderer::new(&g.device, &g.queue, g.config.format);
        self.message = None;
        self.applied_overlay = None;
        self.diff_before = None;
        self.model_started = Instant::now();
        let loaded = loader::scene_from_bytes(lib, &self.store, path.as_deref(), text);
        let mut mv = ModelView::new(loaded, &mut g.renderer, lib, self.model_started);
        mv.model.flex = self.store.flex().cloned().map(Arc::new);
        mv.model.untitled = path.is_none();
        mv.build = !self.args.simulate;
        if let Some(d) = disk {
            mv.model.editor.set_saved(0, d.into());
        }
        mv.model.start_without_loader(lib, &self.cache, &self.store);
        let (c, r) = mv.model.bounds();
        self.camera = OrbitCamera::default();
        self.camera.frame(c, r.max(80.0));
        self.camera_touched = false;
        self.autosave = Some(autosave::Autosave::new(autosave::dir_for(path.as_deref())));
        self.model = Some(mv);
    }

    /// Opens a recovery copy, in a tab of its own. Its folder goes once the recovered model is saved
    /// or its changes dropped.
    fn recover(&mut self, dir: PathBuf) {
        let entry = match std::fs::read_to_string(dir.join("autosave.ron"))
            .map_err(|e| e.to_string())
            .and_then(|t| ron::from_str::<autosave::Entry>(&t).map_err(|e| e.to_string()))
        {
            Ok(e) => e,
            Err(e) => {
                self.message = Some(format!("Could not read the recovery copy: {e}"));
                return;
            }
        };
        let text = match std::fs::read(dir.join(&entry.main)) {
            Ok(t) => t,
            Err(e) => {
                self.message = Some(format!("Could not read the recovery copy: {e}"));
                return;
            }
        };
        let lib = self.lib.as_ref().ok().cloned();
        let files = |n: &kb_ldraw::PartName| lib.as_ref()?.load(n).ok();
        // One never saved has no file: all of it counts as unsaved.
        let disk =
            entry.original.as_deref().map_or_else(Vec::new, |p| kb_ldraw::read_model(p, &files).map(|t| t.bytes).unwrap_or_default());
        // The file is open already, unsaved changes and all: the copy waits for the next start.
        if entry.original.as_deref().is_some_and(|p| self.tab_unsaved(p)) {
            self.message =
                Some("That model is open with unsaved changes: its recovery copy is kept, and offered at the next start.".into());
            return;
        }
        if !self.tab_for_file(entry.original.as_deref()) {
            return;
        }
        self.show_model_text(entry.original.clone(), &text, Some(disk));
        // Saving or discarding the recovered model removes the copy it came from.
        self.autosave = Some(autosave::Autosave::new(dir.clone()));
        self.message = Some(if entry.others.is_empty() {
            "Recovered the unsaved changes. Save to keep them.".to_string()
        } else {
            let names: Vec<String> = entry.others.iter().map(|(p, _)| p.display().to_string()).collect();
            format!(
                "Recovered the unsaved changes to the model. Changes to {} were not restored; their copies are in {}.",
                names.join(", "),
                dir.display()
            )
        });
    }

    /// The open model's recovery copy goes (its changes were saved or dropped).
    fn drop_autosave(&mut self) {
        if let Some(mut a) = self.autosave.take() {
            a.clear();
        }
    }

    /// A scripted or measured run (`--ui-actions`, `--ui-screenshot`, clip recording, `--bench`):
    /// it writes no recovery copies and offers none.
    fn scripted(&self) -> bool {
        !self.args.ui_actions.is_empty() || self.args.ui_screenshot.is_some() || self.recorder.is_some() || self.args.bench
    }

    /// Follow selected part, Stop following, Turn with it.
    fn follow_act(&mut self, a: follow_cam::Act) {
        let Some(m) = &self.model else { return };
        let turn = self.follow.as_ref().is_some_and(|f| f.turn);
        let start = |inst: usize| (inst < m.model.loaded.scene.instances.len()).then(|| follow_cam::Follow::new(inst, turn, m.started));
        match a {
            follow_cam::Act::Toggle => match (m.selected, &self.follow) {
                (Some(i), Some(f)) if f.inst != i => self.follow = start(i),
                (_, Some(_)) => self.follow = None,
                (Some(i), None) => self.follow = start(i),
                (None, None) => self.message = Some("Select the part for the camera to follow first.".to_string()),
            },
            follow_cam::Act::Part(i) => self.follow = start(i),
            follow_cam::Act::Off => self.follow = None,
            follow_cam::Act::Turn(on) => {
                if let Some(f) = &mut self.follow {
                    f.turn = on;
                }
            }
        }
        // Starting: the part to the middle of the view, the angle and zoom kept.
        if matches!(a, follow_cam::Act::Toggle | follow_cam::Act::Part(_))
            && let (Some(f), Some(m)) = (&self.follow, &self.model)
        {
            self.camera.target = follow_centre(m, f.inst);
        }
    }

    /// Writes the open model's recovery copy when one is due, or removes it once nothing is
    /// unsaved (not in a scripted run).
    fn tick_autosave(&mut self) {
        stall::step("autosave");
        self.write_autosave(false);
    }

    /// `now`: whether one is due or not (the model leaves the front, where copies are written).
    fn write_autosave(&mut self, now: bool) {
        if self.scripted() {
            return;
        }
        let (Some(m), Some(a)) = (&self.model, &mut self.autosave) else { return };
        if m.model.edited().is_empty() {
            a.clear();
            return;
        }
        let original = (!m.model.untitled).then(|| m.model.loaded.path.clone());
        let main = m.model.loaded.path.file_name().map_or_else(|| loader::UNTITLED.to_string(), |n| n.to_string_lossy().into_owned());
        let files = || {
            let docs = m.model.editor.docs();
            let mut out = vec![(None, kb_ldraw::write_document(&docs[0]))];
            for &d in m.model.edited().iter().filter(|&&d| d != 0) {
                out.push((m.model.loaded.scene.paths.get(d as usize).cloned().flatten(), kb_ldraw::write_document(&docs[d as usize])));
            }
            out
        };
        let written = if now { a.write(original.as_deref(), &main, files()) } else { a.tick(original.as_deref(), &main, files) };
        if let Err(e) = written {
            self.message = Some(format!("Could not write the recovery copy: {e}"));
        }
    }

    /// Help › Tutorials: opens a copy of the tutorial's model and its tour over it (`now`: without
    /// asking about unsaved changes, for the Tutorial editor's Run as tour).
    fn start_tutorial(&mut self, id: &str, now: bool) {
        let list = tour::Tour::list();
        let Some((_, r)) = list.iter().find(|(i, _)| i == id) else { return };
        let copy = tour::Tour::model_path(r).ok_or_else(|| "no data/help folder".to_string()).and_then(|src| self.working_copy(&src));
        match copy {
            Ok(path) => {
                if now {
                    self.open_afresh(path.clone());
                } else {
                    self.open(path.clone());
                }
                // Not when the tab in front could not be left.
                if self.front_is(&path) {
                    self.tour = Some(tour::Tour::new(r.clone(), path));
                    self.tour_target = None;
                }
            }
            Err(e) => self.message = Some(format!("Could not open the tutorial's model: {e}")),
        }
    }

    /// Help › Tutorials › New tutorial…: the model as it is now becomes `data/help/models/<id>.ldr`,
    /// and the Tutorial editor opens on a copy of it.
    fn make_tutorial(&mut self, id: &str) {
        let Some(m) = &self.model else { return };
        let camera = camera_spec(&self.camera, m);
        let simulate = !m.build;
        let made = tutorial_editor::write_start_model(m, id).and_then(|(file, name)| self.working_copy(&file).map(|copy| (name, copy)));
        match made {
            Ok((name, copy)) => {
                self.tour = None;
                self.tutor = Some(tutorial_editor::Editor::blank(id, &name, camera, simulate, copy.clone()));
                self.message = Some(format!("Made data/help/models/{name}: record step 1 in the Tutorial editor."));
                self.open(copy);
            }
            Err(e) => self.message = Some(format!("Could not make the tutorial: {e}")),
        }
    }

    /// Help › Tutorials › Edit tutorial: the editor on its recipe, over a copy of its model.
    fn edit_tutorial(&mut self, id: &str) {
        let list = tour::Tour::list();
        let Some((_, r)) = list.iter().find(|(i, _)| i == id) else { return };
        let copy = tour::Tour::model_path(r).ok_or_else(|| "no data/help folder".to_string()).and_then(|src| self.working_copy(&src));
        match copy {
            Ok(path) => {
                self.tour = None;
                self.tutor = Some(tutorial_editor::Editor::new(id, r.clone(), path.clone()));
                self.open(path);
            }
            Err(e) => self.message = Some(format!("Could not open the tutorial's model: {e}")),
        }
    }

    /// A copy of an example's or tutorial's model to work on: one that is open with unsaved changes
    /// is left alone.
    fn working_copy(&self, src: &Path) -> Result<PathBuf, String> {
        examples::working_copy(src, |p| self.tab_unsaved(p)).map_err(|e| e.to_string())
    }

    /// Opens `path` in the tab in front, dropping the model there and any changes to it (`open`
    /// finds or makes the tab for it).
    fn open_now(&mut self, path: PathBuf) {
        self.poll_save(Duration::MAX);
        (self.opening, self.reopen_view) = (Some(path.clone()), None);
        if self.lib.is_err() {
            return;
        }
        self.drop_autosave();
        let Ok(lib) = &self.lib else { return };
        self.model = None;
        if let Some(g) = &mut self.gfx {
            g.renderer = Renderer::new(&g.device, &g.queue, g.config.format);
        }
        self.message = None;
        self.camera_touched = false;
        self.applied_overlay = None;
        self.diff_before = None;
        self.loader = Some(Loader::start(lib.clone(), self.cache.clone(), self.store.clone(), path.clone()));
        self.model_started = Instant::now();
        self.remember(&path);
    }

    /// Puts a model opened or saved first in File › Open recent (not in scripted or measured runs,
    /// which leave the user's files alone).
    fn remember(&mut self, path: &Path) {
        if !self.save_layouts {
            return;
        }
        self.settings.note_recent(path);
        if let Err(e) = self.settings.save() {
            eprintln!("settings: {e}");
        }
    }

    fn pump_loader(&mut self) {
        let (Some(loader), Some(g), Ok(lib)) = (&self.loader, &mut self.gfx, &self.lib) else { return };
        let budget = Instant::now() + Duration::from_millis(12);
        while Instant::now() < budget {
            let Ok(msg) = loader.rx.try_recv() else { break };
            match msg {
                LoadMsg::Scene(s) => {
                    let mut mv = ModelView::new(*s, &mut g.renderer, lib, self.model_started);
                    mv.model.flex = self.store.flex().cloned().map(Arc::new);
                    let reopened = self.reopen_view.take();
                    if reopened.is_none() {
                        let (c, r) = mv.model.bounds();
                        self.camera.frame(c, r);
                    } else {
                        self.camera_touched = true;
                    }
                    if let Some(before) = &self.diff_before {
                        match loader::load_scene(lib, &self.store, before) {
                            Ok(a) => mv.attach_diff(&mut g.renderer, lib, &self.cache, a, &self.settings.diff.options()),
                            Err(e) => self.message = Some(format!("Could not compare: {e}")),
                        }
                        if let Some((row, before)) = self.args.diff_focus.take() {
                            mv.set_diff_focus(&mut g.renderer, Some(row));
                            mv.set_diff_after(&mut g.renderer, !before);
                            if let Some((c, r)) = mv.diff.as_ref().and_then(|d| d.bounds(row, &mv.model.loaded.scene)) {
                                self.camera.frame(c, r);
                                self.camera_touched = true;
                            }
                        }
                    }
                    self.autosave = Some(autosave::Autosave::new(autosave::dir_for(Some(&mv.model.loaded.path))));
                    // Models open in Build: nothing moves until Simulate is chosen.
                    mv.build = reopened.unwrap_or(!(self.args.simulate || self.args.bench));
                    // Parts the library lacks are not drawn: say so, with the files, and open
                    // the Checks list, which says what can be done.
                    if let Some(note) = mv.missing.note() {
                        self.message = Some(note);
                        mechanics_ui::set_tab(&self.egui, mechanics_ui::Tab::Checks);
                    } else if let Some(note) = moved_parts::note(&mv.moved_parts) {
                        self.message = Some(note);
                    }
                    self.model = Some(mv);
                }
                LoadMsg::Mesh { key, lod, mesh } => {
                    if let Some(m) = &mut self.model {
                        m.on_mesh(&mut g.renderer, key, lod, &mesh);
                    }
                }
                LoadMsg::LodDone { lod, millis } => {
                    if let Some(m) = &mut self.model {
                        m.model.lod_times.push((lod, millis));
                        // What falling parts rest on is measured on the Low meshes: the checks
                        // made before they were all in are made again.
                        if lod == Lod::Low && m.model.conn.is_some() {
                            refresh_named_problems(m, lib);
                        }
                        if lod == Lod::Normal && !self.camera_touched {
                            let (c, r) = m.model.bounds();
                            self.camera.frame(c, r);
                        }
                    }
                }
                LoadMsg::Connectivity(cv, ms) => {
                    if let Some(m) = &mut self.model {
                        m.model.set_conn(*cv);
                        m.model.conn_ms = ms;
                        m.model.build_mechanism();
                        refresh_named_problems(m, lib);
                        // What the model only draws (LDCad pneumatics, shocks as loose pieces) is
                        // converted, each one undo step, unless the setting is off.
                        let auto = self.settings.convert_on_open;
                        if let Some(note) = shock_convert::on_open(m, &mut g.renderer, lib, &self.cache, &self.store, auto) {
                            self.message = Some(note);
                        }
                        self.applied_overlay = None;
                        self.auto_run = self.args.drive.as_deref() == Some("motors");
                    }
                }
                LoadMsg::Error(e) => self.message = Some(e),
            }
        }
    }
}

impl ApplicationHandler<live::Request> for App {
    fn resumed(&mut self, event_loop: &ActiveEventLoop) {
        if self.gfx.is_some() {
            return;
        }
        let attrs = Window::default_attributes().with_title("Kinebrick Studio").with_window_icon(window_icon());
        // Scripted and measured runs keep one size (their screenshots and timings compare).
        // KB_WINDOW_AT=x,y (testing: a point on a screen, in desktop pixels) opens every window,
        // scripted ones too, on that screen.
        let chosen = monitor_at(event_loop, std::env::var("KB_WINDOW_AT").ok().as_deref());
        let monitor = chosen.or_else(|| event_loop.primary_monitor().filter(|_| self.save_layouts));
        let fixed = (!self.save_layouts).then(|| match self.args.size_given {
            true => winit::dpi::PhysicalSize::new(self.args.size.0, self.args.size.1),
            false => winit::dpi::PhysicalSize::new(1440, 900),
        });
        let attrs = match (monitor, fixed) {
            (Some(monitor), None) => {
                let (size, at) = centred_window(monitor.size(), monitor.position());
                attrs.with_inner_size(size).with_position(at)
            }
            (Some(monitor), Some(size)) => attrs.with_inner_size(size).with_position(centred_on(monitor.size(), monitor.position(), size)),
            (None, Some(size)) => attrs.with_inner_size(size),
            (None, None) => attrs.with_inner_size(winit::dpi::PhysicalSize::new(1440, 900)),
        };
        let attrs = attrs.with_maximized(self.args.maximized);
        // On Windows the window icon is only the small one (title bar); the taskbar takes its own.
        #[cfg(windows)]
        let attrs = winit::platform::windows::WindowAttributesExtWindows::with_taskbar_icon(attrs, window_icon());
        let window = Arc::new(event_loop.create_window(attrs).expect("create window"));
        let instance =
            wgpu::Instance::new(wgpu::InstanceDescriptor::new_with_display_handle_from_env(Box::new(event_loop.owned_display_handle())));
        let surface = instance.create_surface(window.clone()).expect("create surface");
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            compatible_surface: Some(&surface),
            ..Default::default()
        }))
        .expect("no suitable GPU adapter");
        let adapter_name = adapter.get_info().name;
        let (device, queue) = pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor::default())).expect("create device");
        let size = window.inner_size();
        let mut config = surface.get_default_config(&adapter, size.width.max(1), size.height.max(1)).expect("surface config");
        // egui wants a non-sRGB target; our shader encodes sRGB itself.
        let caps = surface.get_capabilities(&adapter);
        if let Some(f) = caps.formats.iter().find(|f| !f.is_srgb()) {
            config.format = *f;
        }
        if (self.args.ui_screenshot.is_some() || self.recorder.is_some()) && caps.usages.contains(wgpu::TextureUsages::COPY_SRC) {
            config.usage |= wgpu::TextureUsages::COPY_SRC;
        }
        config.present_mode = if self.args.bench { wgpu::PresentMode::AutoNoVsync } else { wgpu::PresentMode::AutoVsync };
        surface.configure(&device, &config);
        let msaa = if [config.format, kb_render::DEPTH_FORMAT]
            .iter()
            .all(|f| adapter.get_texture_format_features(*f).flags.sample_count_supported(MSAA))
        {
            MSAA
        } else {
            1
        };
        let renderer = Renderer::new(&device, &queue, config.format);
        let egui_renderer = egui_wgpu::Renderer::new(&device, config.format, egui_wgpu::RendererOptions::default());
        let egui_state =
            egui_winit::State::new(self.egui.clone(), egui::ViewportId::ROOT, &window, Some(window.scale_factor() as f32), None, None);
        self.gfx = Some(Gfx { window, surface, device, queue, config, renderer, egui_renderer, egui_state, adapter_name, msaa });
        let before = self.diff_before.clone();
        if let Some(dir) = self.args.recover.clone() {
            self.recover(dir);
        } else if let Some(p) = self.args.diff_view.clone().or(self.args.model.clone()) {
            self.open(p);
        } else {
            // Nothing to open: start building.
            self.new_model();
        }
        // A clip's actions wait for the model to settle (`Recorder::tick_ready`).
        if self.recorder.is_none() {
            self.ui_queue = self.args.ui_actions.iter().cloned().collect();
        }
        self.diff_before = before;
        if !self.scripted() {
            self.recover = autosave::list();
        }
        self.set_live(self.args.allow_agents || (self.settings.agents && !self.scripted()));
    }

    fn user_event(&mut self, _event_loop: &ActiveEventLoop, request: live::Request) {
        self.live_request(request);
    }

    fn window_event(&mut self, event_loop: &ActiveEventLoop, _id: WindowId, event: WindowEvent) {
        let unsaved = matches!(event, WindowEvent::CloseRequested) && !self.unsaved_models().is_empty();
        let Some(g) = &mut self.gfx else { return };
        let resp = g.egui_state.on_window_event(&g.window, &event);
        match event {
            WindowEvent::CloseRequested => {
                if self.save_layouts {
                    self.layouts.save_if_changed(true);
                }
                if !unsaved {
                    event_loop.exit();
                } else {
                    // Asked in the next frame (see `close_dialog`).
                    self.confirm_close = true;
                    g.window.request_redraw();
                }
            }
            WindowEvent::Resized(s) => {
                g.config.width = s.width.max(1);
                g.config.height = s.height.max(1);
                g.surface.configure(&g.device, &g.config);
            }
            WindowEvent::DroppedFile(p) => self.open(p),
            WindowEvent::RedrawRequested => self.redraw(event_loop),
            _ => {}
        }
        if resp.repaint
            && let Some(g) = &self.gfx
        {
            g.window.request_redraw();
        }
    }

    fn about_to_wait(&mut self, _event_loop: &ActiveEventLoop) {
        if let Some(g) = &self.gfx {
            g.window.request_redraw();
        }
    }
}

impl App {
    /// Opens the files Finder sent, each in its tab. They wait while the library is looked for or the
    /// tab in front can't be left (a dialog, a drag).
    fn open_asked(&mut self) {
        if self.lib.is_err() || self.recorder.is_some() || self.tab_held().is_some() {
            return;
        }
        let files = kb_open_files::take();
        if files.is_empty() {
            return;
        }
        for f in files {
            self.open(f);
        }
        if let Some(g) = &self.gfx {
            g.window.set_minimized(false);
            g.window.focus_window();
        }
    }

    fn redraw(&mut self, event_loop: &ActiveEventLoop) {
        let now = Instant::now();
        let mut dt = now.duration_since(self.last_frame).as_secs_f32() * 1e3;
        // A tutorial runs on its recorded clock: one frame of the video a frame.
        if let Some(step) = self.recorder.as_mut().and_then(clip_record::Recorder::tick) {
            dt = (step * 1e3) as f32;
        }
        self.last_frame = now;
        stall::step("frame: load");
        self.frame_times.push_back((now, dt));
        while self.frame_times.front().is_some_and(|(t, _)| now.duration_since(*t) > Duration::from_secs(1)) {
            self.frame_times.pop_front();
        }
        self.pump_library();
        self.open_asked();
        self.pump_loader();
        if std::mem::take(&mut self.agents_toggle) {
            self.toggle_agents();
        }
        self.pump_live();
        self.bench_step(event_loop, dt);
        let (tabs, unsaved) = (self.tab_list(), self.unsaved_models());

        let Some(g) = &mut self.gfx else { return };
        stall::step("frame: sim");
        // The open model's path goes into a crash report.
        kb_sim::crash::set_model(self.model.as_ref().filter(|m| !m.model.untitled).map(|m| m.model.loaded.path.as_path()));
        // Once the model asked for has opened, so its path is in the report.
        if self.model.is_some() || self.args.model.is_none() {
            problem_ui::test_panic();
        }
        if let Some(m) = &mut self.model {
            // Playing steps on a worker (SE2c). A recording runs on its own clock, a frame of
            // the video a frame, so it steps here; `KB_NO_WORKER` does too, to tell the two apart.
            m.model.worker = self.recorder.is_none() && !self.no_worker;
            m.sim_step(&mut g.renderer, f64::from(dt / 1000.0).min(0.05));
            if let Ok(lib) = &self.lib {
                curve_sim::follow(m, &mut g.renderer, lib);
                control_pose::sync(m, &mut g.renderer, lib);
                motor_pose::sync(m, &mut g.renderer, lib);
            }
            shock_sim::follow(m, &mut g.renderer);
            flex_spin_sim::follow(m, &mut g.renderer);
        }
        follow_step(&mut self.follow, self.model.as_ref(), &mut self.camera, self.drive_mode);
        stall::step("frame: pick");
        if let Some(id) = g.renderer.take_hover_pick()
            && let Some(m) = &mut self.model
        {
            let i = (id > 0).then(|| id as usize - 1).filter(|&i| m.pickable(i) && !m.hidden.contains(&i));
            if m.links.is_some() && self.link_hover_wanted {
                m.set_link_hover(&mut g.renderer, i);
            } else if self.connect_hover_wanted {
                // The Connect tool offers the points of the part under the pointer.
                let part = i.and_then(|i| m.model.conn.as_ref().and_then(|c| c.part_of.get(i).copied().flatten()));
                if let Some(c) = &mut m.connect {
                    c.set_under(part);
                }
            }
        }
        if let Some(pick) = g.renderer.take_pick()
            && let Some(m) = &mut self.model
        {
            match &self.lib {
                // Edit connections: a click opens the link to the part, or the new-link popup; a
                // double-click (or the first click) focuses the part.
                _ if m.links.is_some() && self.links_pick.is_some() => {
                    let (at, double) = self.links_pick.take().unwrap_or_default();
                    let target = (pick > 0).then(|| pick as usize - 1);
                    let c = m.model.conn.as_ref().filter(|_| !m.model.conn_busy());
                    let focus = m.links.as_ref().and_then(|l| l.focus);
                    let body = m.links.as_ref().is_some_and(|l| l.body);
                    let part = |i: usize| c.and_then(|c| c.part_of.get(i).copied().flatten());
                    match (target, focus) {
                        (None, _) => {
                            if let Some(l) = &mut m.links {
                                l.menu = None;
                            }
                        }
                        (Some(i), None) => {
                            m.select_with(&mut g.renderer, pick, view::SelectMode::Replace);
                            m.links = Some(links::Mode { focus: Some(i), body, ..Default::default() });
                        }
                        // Slides along: a click adds a guide, or takes it off again.
                        (Some(i), Some(f)) if i != f && m.links.as_ref().is_some_and(|l| l.guides.is_some()) => {
                            if let (Some(q), Some(g)) = (part(i), m.links.as_mut().and_then(|l| l.guides.as_mut())) {
                                match g.parts.iter().position(|&x| x == q) {
                                    Some(k) => {
                                        g.parts.remove(k);
                                    }
                                    None => g.parts.push(q),
                                }
                            }
                        }
                        // Show body has no links to open: a click traces the part.
                        (Some(i), Some(_)) if double || body || part(i).is_none() => {
                            m.select_with(&mut g.renderer, pick, view::SelectMode::Replace);
                            m.links = Some(links::Mode { focus: Some(i), body, ..Default::default() });
                        }
                        (Some(i), Some(f)) if i == f => {
                            if let Some(l) = &mut m.links {
                                l.menu = None;
                            }
                        }
                        (Some(i), Some(f)) => {
                            if let (Some(c), Some(p), Some(q)) = (c, part(f), part(i))
                                && let Some(l) = &mut m.links
                            {
                                l.menu = Some(links::Menu { target: links::target_for(c, m.model.mech.as_deref(), p, q), at });
                            }
                        }
                    }
                }
                _ if self.pick_link.is_some() => {
                    let how = self.pick_link.take();
                    if pick > 0 {
                        let i = pick as usize - 1;
                        match how {
                            Some(LinkPick::Hanging) => m.select_hanging(&mut g.renderer, i),
                            Some(LinkPick::Remove) => m.pick_linked(&mut g.renderer, i, true),
                            _ => m.pick_linked(&mut g.renderer, i, false),
                        }
                    }
                }
                // A double-click on a part of a submodel enters it; on nothing (or the locked rest)
                // it leaves one level; on anything else it selects.
                _ if std::mem::take(&mut self.pick_enter) && m.chain.is_none() => {
                    let part = (pick > 0).then(|| pick as usize - 1).filter(|&i| m.pickable(i));
                    // A double-click on a chain link edits the chain, with that link picked.
                    // (No chain, band or hose is open here, so what else is on ends with nothing to undo.)
                    let entered = if let (Some(i), Ok(lib)) = (part, &self.lib)
                        && chain_ui::enter_at(m, &mut g.renderer, lib, i)
                    {
                        Some(modes::Mode::Chain)
                    } else if part.is_some_and(|i| band_ui::enter_at(m, &mut g.renderer, i)) {
                        Some(modes::Mode::Band)
                    } else {
                        None
                    };
                    if let Some(mode) = entered {
                        let leave = modes::Active::of(self.drive_mode, self.tool, Some(m)).leaving(mode);
                        let lib = self.lib.as_ref().ok();
                        leave_modes(Some(m), &mut g.renderer, lib, &self.cache, &self.store, &mut self.drive_mode, &mut self.tool, &leave);
                    } else if part.is_some_and(|i| m.enter(&mut g.renderer, i)) {
                        self.message = Some(entered_note(m));
                    } else if part.is_none() && m.entered.is_some() {
                        m.leave(&mut g.renderer);
                        self.message = m.entered.is_some().then(|| entered_note(m));
                    } else {
                        m.select_with(&mut g.renderer, pick, self.pick_mode);
                    }
                }
                // Placing a chain: a click on a wheel flips or adds it; anywhere else keeps the
                // chain, as Enter does, and selects as a click does.
                // A click on one of its links picks it (Ctrl, Shift: as for parts); with links
                // picked, a click off the chain and its wheels only clears the pick.
                Ok(lib) if m.chain.is_some() && self.grab.is_none() => {
                    let link = (pick > 0).then(|| chain_ui::link_at(m, pick as usize - 1)).flatten();
                    if let Some(index) = link {
                        chain_ui::pick(m, &mut g.renderer, index, self.pick_mode);
                    } else {
                        let wheel = pick > 0
                            && match chain_ui::click(m, &mut g.renderer, lib, &self.cache, &self.store, pick as usize - 1) {
                                Ok(true) => {
                                    self.applied_overlay = None;
                                    true
                                }
                                Ok(false) => false,
                                Err(e) => {
                                    self.message = Some(format!("Could not change the chain: {e}"));
                                    true
                                }
                            };
                        if wheel {
                        } else if m.chain.as_ref().is_some_and(|s| !s.picked.is_empty()) {
                            chain_ui::clear_pick(m, &mut g.renderer);
                        } else {
                            chain_ui::keep(m, &mut g.renderer);
                            m.select_with(&mut g.renderer, pick, self.pick_mode);
                        }
                    }
                }
                _ => {
                    let mode = if m.build { self.pick_mode } else { view::SelectMode::Replace };
                    // A drag on a selected part moves the whole selection.
                    let keep = m.build && self.grab.is_some() && pick > 0 && m.selection.contains(&(pick as usize - 1));
                    if !keep {
                        let before = m.inline.clone();
                        m.select_with(&mut g.renderer, pick, mode);
                        if m.inline.is_some() && m.inline != before && m.inline_copies() > 1 {
                            self.message =
                                Some(format!("This part's submodel is used {} times: moving it changes every copy.", m.inline_copies()));
                        }
                    }
                    if self.grab.is_some() {
                        self.grab_hit = Some(pick);
                    }
                }
            }
        }
        // --select: a scene instance number or an `ID`, once the connections are in.
        if let Some(m) = &mut self.model
            && m.model.conn.is_some()
            && let Some(s) = self.args.select.take()
        {
            let inst = s.parse::<usize>().ok().or_else(|| {
                let origin = *overrides::ids(&m.model.loaded.scene).get(&s)?;
                m.model.loaded.scene.instances.iter().position(|i| i.origin == origin)
            });
            match inst {
                Some(i) if i < m.model.loaded.scene.instances.len() => m.select(&mut g.renderer, i as u32 + 1),
                _ => self.message = Some(format!("--select {s}: no such part")),
            }
        }
        // The palette (Build only): its categories sort on a worker, thumbnails come from `thumbs`.
        stall::step("frame: palette");
        let building = self.model.as_ref().is_some_and(|m| m.build);
        if building && let Ok(lib) = &self.lib {
            self.palette.ensure_index(lib, cache_dir());
            self.palette.ensure_common(lib, cache_dir());
            if self.thumbs.is_none() {
                self.thumbs = Some(thumbs::Thumbs::new(&g.device, &g.queue, g.msaa, lib.clone(), self.cache.clone(), self.store.clone()));
            }
        }
        self.palette.poll();
        if let (Some(t), Ok(lib)) = (&mut self.thumbs, &self.lib) {
            // Every tile the palette can show is made in the background (again when its colour or
            // sorting changes).
            if let Some(keys) = self.palette.background_keys(lib, &self.settings.palette) {
                t.background(keys);
            }
            let tiles = t.pump();
            self.palette.progress = t.progress.filter(|_| t.busy());
            for (key, img) in tiles {
                let tex = self.egui.load_texture(format!("thumb {} {} {:?}", key.0, key.1.0, key.2), img, egui::TextureOptions::LINEAR);
                self.palette.textures.insert(key, tex);
            }
        }
        stall::step("frame: ui");
        let mut raw = g.egui_state.take_egui_input(&g.window);
        // A tutorial: egui's animations and hover delays run on the recorded clock too.
        if let Some(t) = self.recorder.as_ref().and_then(clip_record::Recorder::egui_time) {
            raw.time = Some(t);
            raw.predicted_dt = 1.0 / clip_record::TUTORIAL_FPS as f32;
        }
        // A scripted run (`--ui-actions`) is driven by its script alone: keys and the mouse of
        // whoever is at the computer don't reach it (a Space press would pause what it measures).
        if !self.args.ui_actions.is_empty() && std::env::var_os("KB_SCRIPT_INPUT").is_none() {
            raw.events.retain(|e| matches!(e, egui::Event::WindowFocused(_)));
        }
        // `--ui-actions pointer:x;y`: egui's pointer moves there (points) and rests, as a mouse
        // would (sent once: a move each frame would keep tooltips from showing).
        if let Some(p) = self.ui_pointer.take() {
            raw.events.push(egui::Event::PointerMoved(p));
        }
        if let Some(m) = self.ui_held {
            raw.events.push(egui::Event::ModifiersChanged(m));
        }
        if let Some((pos, pressed, button)) = self.ui_button.take() {
            raw.events.push(egui::Event::PointerButton { pos, button, pressed, modifiers: self.ui_held.unwrap_or_default() });
        }
        if std::mem::take(&mut self.ui_key_held) {
            raw.events.push(egui::Event::ModifiersChanged(egui::Modifiers::NONE));
        }
        if let Some(c) = self.ui_key.take() {
            let mut modifiers = if c.ctrl { egui::Modifiers::COMMAND } else { egui::Modifiers::NONE };
            modifiers.shift = c.shift;
            modifiers.alt = c.alt;
            raw.events.push(egui::Event::ModifiersChanged(modifiers));
            self.ui_key_held = true;
            for pressed in [true, false] {
                raw.events.push(egui::Event::Key { key: c.key, physical_key: None, pressed, repeat: false, modifiers });
            }
        }
        if let Some(t) = self.ui_text.take() {
            raw.events.push(egui::Event::Text(t));
        }
        // Tab with no control focused, while the view steps through something with it (the
        // Connect tool's points, snaps while placing, a chain's links): egui would give the first
        // control focus, and the view would lose its keys. Taken out here, put back once the
        // pass has begun.
        let view_tabs: Vec<egui::Event> =
            if self.egui.memory(|m| m.focused().is_none()) && self.model.as_ref().is_some_and(view::ModelView::wants_tab) {
                let (tabs, rest) =
                    std::mem::take(&mut raw.events).into_iter().partition(|e| matches!(e, egui::Event::Key { key: egui::Key::Tab, .. }));
                raw.events = rest;
                tabs
            } else {
                Vec::new()
            };
        // Recording steps: where the left button went down this frame (a click on a control).
        let presses: Vec<egui::Pos2> = raw
            .events
            .iter()
            .filter_map(|e| match e {
                egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed: true, .. } => Some(*pos),
                _ => None,
            })
            .collect();
        // The controls' labels and places (AccessKit), for recording steps and a scripted `ui:`.
        let want_widgets = self.step_log.is_some()
            || self.tutor.is_some()
            || self.args.ui_actions.iter().any(|a| a.starts_with("ui:"))
            || self.ui_queue.iter().any(|a| a.starts_with("ui:"));
        let mut actions = UiActions::default();
        // A new message goes to the Console's list and the status bar (not over the view).
        self.messages.follow(self.message.as_ref());
        if self.messages.latest().is_some_and(|e| e.at.elapsed().as_secs_f32() < messages::FRESH_SECS) {
            self.egui.request_repaint_after(std::time::Duration::from_millis(250));
        }
        let ui_data = UiData {
            lib: self.lib.as_ref().ok().cloned(),
            frame_ms: self.frame_times.iter().map(|(_, d)| d).sum::<f32>() / self.frame_times.len().max(1) as f32,
            stats: g.renderer.stats(),
            mesh_mb: g.renderer.mesh_bytes() as f64 / 1e6,
            adapter: g.adapter_name.clone(),
            agents: self.live.as_ref().map_or(0, live::Live::connected),
            agents_on: self.live.is_some(),
            agents_window: self.live.as_ref().map(|l| l.id().to_string()),
            agent_log: self.live_log.lock().map(|l| l.iter().rev().take(AGENT_LOG_SHOWN).cloned().collect()).unwrap_or_default(),
            grabbing: self.grab.is_some()
                || self.model.as_ref().is_some_and(|m| {
                    m.model.drag.is_some() || (m.transform.is_none() && m.placing.as_ref().is_some_and(view::Placing::is_move))
                }),
            palette_drag: self.palette_drag,
            box_start: self.box_start.map(|(p, _)| p),
            developer: self.settings.developer,
            ldcad_note: shadow_note(&self.store),
            tool: self.tool,
            context_bar: self.settings.context_bar,
            dim_outside: self.settings.dim_outside,
            world: self.settings.world.clone(),
            floor: self.settings.floor,
            backdrop: self.settings.backdrop,
            backdrop_map: self.settings.backdrop_map,
            shadow_catcher: self.settings.shadow_catcher,
            anti_aliasing: self.settings.anti_aliasing,
            auto_quality: self.settings.auto_quality,
            edge_widths: [self.settings.edge_width, self.settings.rendered_edge_width],
            ui_scale: self.settings.ui_scale,
            background: self.settings.background,
            render_frame: (self.render_open && self.settings.render.camera == render::CameraView::Current)
                .then(|| self.settings.render.clone()),
            grid: self.settings.grid.clone(),
            overlap: self.settings.overlap,
            select_parts: self.settings.select_parts,
            pick_bodies: self.pick_bodies,
            keys: self.settings.keys.clone(),
            rich_tooltips: self.settings.rich_tooltips,
            follow: follow_label(self.follow.as_ref(), self.model.as_ref(), self.lib.as_ref().ok().map(|l| &**l)),
            recording: self.recorder.is_some(),
            recent: self.settings.recent.clone(),
            tabs,
            saved_settings: self.settings_draft.is_some().then(|| self.settings.clone()),
        };
        if let Some(j) = &mut self.render_job
            && let Some(img) = j.poll()
        {
            j.preview = Some(self.egui.load_texture("render preview", img, egui::TextureOptions::LINEAR));
        }
        let render_info = render::ModelInfo {
            loaded: self.model.is_some(),
            has_mechanism: self.model.as_ref().is_some_and(|m| m.model.mech.is_some()),
            has_motors: self.model.as_ref().and_then(|m| m.model.mech.as_deref()).is_some_and(|m| !m.motors.is_empty()),
            running: self.model.as_ref().and_then(|m| m.model.mech.as_deref()).is_some_and(|m| !m.drivers.is_empty()),
            timeline_length: self.model.as_ref().filter(|m| m.model.mech.is_some()).map(|m| m.model.timeline.length),
        };
        let mut render_act = None;
        // The splash waits for the first model's meshes (or for nothing, without a model).
        let (splash_ready, splash_status) = match (&self.lib, &self.model) {
            (Err(_), _) => (true, "No LDraw library found"),
            _ if self.message.is_some() => (true, "Ready"),
            (_, Some(m)) if !m.model.lod_times.is_empty() || self.loader.is_none() => (true, "Ready"),
            (_, Some(_)) => (false, "Baking part meshes…"),
            (_, None) if self.loader.is_some() || self.args.model.is_some() => (false, "Reading the model…"),
            (_, None) => (true, "Ready"),
        };
        let surface_size = (g.config.width, g.config.height);
        g.renderer.settings.background = self.settings.background.map(|c| f32::from(c) / 255.0);
        g.renderer.look_options.floor = settings::linear(self.settings.floor);
        g.renderer.look_options.backdrop = settings::linear(self.settings.backdrop);
        g.renderer.look_options.backdrop_map = self.settings.backdrop_map;
        g.renderer.look_options.shadow_catcher = self.settings.shadow_catcher;
        g.renderer.settings.rendered |= std::mem::take(&mut self.args.rendered_view);
        g.renderer.settings.rendered_edges |= std::mem::take(&mut self.args.rendered_edges);
        let samples = if self.settings.anti_aliasing && !self.args.no_aa { g.msaa } else { 1 };
        g.renderer.settings.samples = samples;
        g.renderer.settings.high_lod_px = self.settings.auto_quality.high_px();
        let ppp = self.egui.pixels_per_point();
        let [w, rw] = self.args.edge_width.map_or([self.settings.edge_width, self.settings.rendered_edge_width], |w| [w; 2]);
        g.renderer.settings.edge_width = w.clamp(1.0, 4.0) * ppp;
        g.renderer.settings.rendered_edge_width = rw.clamp(1.0, 4.0) * ppp;
        if let Some(pv) = &mut self.part_view {
            pv.renderer.settings.samples = samples;
        }
        let ui_started = std::time::Instant::now();
        // In the connector editor the palette picks the part to look at.
        self.palette.browse = self.parts_mode.then(|| self.part_editor.part.clone());
        let mut close_tour = false;
        let mut full = self.egui.run_ui(raw, |ui| {
            if !view_tabs.is_empty() {
                ui.ctx().input_mut(|i| i.events.extend(view_tabs.iter().cloned()));
            }
            if want_widgets {
                ui.ctx().enable_accesskit();
            }
            // Pixels per point: the screen's scale times the UI size.
            let ppp = ui.ctx().pixels_per_point();
            draw_ui(
                ui,
                &ui_data,
                self.model.as_ref(),
                &mut g.renderer.settings,
                &mut self.overlay,
                &mut self.camera,
                &mut self.timeline_ui,
                &mut self.drive_mode,
                (&mut self.settings_draft, &mut self.library_ui),
                &mut self.ball_ui,
                // The marks are about our part data: for developer mode only.
                (&mut self.palette, &self.settings.palette, self.thumbs.as_ref().filter(|_| self.settings.developer).map(|t| &t.badges)),
                (&mut self.layouts, &mut self.parts_ui, &mut self.source_ui, &mut self.program_ui),
                (&mut self.part_editor, &self.store, self.parts_mode),
                (self.tutor.as_mut(), &mut self.messages),
                &mut actions,
                ppp,
            );
            if let Some(rec) = &mut self.recorder {
                rec.overlay(ui.ctx(), actions.viewport, surface_size, ppp);
            }
            if self.settings.developer && self.snap_tuning {
                let placing = self.model.as_ref().and_then(|m| m.placing.as_ref());
                if snap_tuning_window(ui.ctx(), &mut self.settings.snap, &mut self.snap_tuning, placing) && self.args.ui_actions.is_empty()
                {
                    let _ = self.settings.save();
                }
            }
            if self.render_open {
                render_act = render::window(
                    ui.ctx(),
                    &mut self.render_open,
                    &mut self.settings.render,
                    self.cycles.as_ref(),
                    self.ffmpeg.as_deref(),
                    self.ffmpeg_install.as_ref(),
                    render_info,
                    self.render_job.as_ref(),
                );
            }
            if self.confirm_close {
                discard_dialog(ui, "close_dialog", &unsaved, "Discard and close", &mut actions.close_discard, &mut actions.close_cancel);
            } else if self.confirm_tab {
                let front: Vec<String> = ui_data.tabs.iter().filter(|t| t.front).map(|t| t.name.clone()).collect();
                discard_dialog(ui, "tab_dialog", &front, "Discard and close the tab", &mut actions.tab_discard, &mut actions.tab_cancel);
            } else if let Some((kind, text)) = &self.confirm_save {
                save_dialog(ui, *kind, text, &mut actions.save_confirmed, &mut actions.save_cancel);
            } else if let Some((_, e)) = self.recover.first() {
                recover_dialog(ui, e, self.recover.len(), &mut actions.recover);
            }
            if let Some(id) = &mut self.new_tutorial {
                let (ok, cancel) = new_tutorial_dialog(ui, id);
                if ok {
                    actions.make_tutorial = self.new_tutorial.take();
                } else if cancel {
                    self.new_tutorial = None;
                }
            }
            if let (Some(name), Some(m), Ok(lib)) = (&mut self.submodel_name, &self.model, &self.lib) {
                let (ok, cancel) = submodel_dialog(ui, name, m, lib);
                if ok {
                    actions.make_submodel = self.submodel_name.take();
                } else if cancel {
                    self.submodel_name = None;
                }
            }
            if let Some(s) = &mut self.splash {
                let alive = s.show(ui.ctx(), splash_ready, splash_status);
                if std::mem::take(&mut s.notice_closed) && !self.settings.beta_seen {
                    self.settings.beta_seen = true;
                    if let Err(e) = self.settings.save() {
                        self.message = Some(format!("Could not save the settings: {e}"));
                    }
                }
                if !alive {
                    self.splash = None;
                }
            }
            self.problems.show(ui.ctx());
            let update = self.updates.show(ui.ctx(), &mut self.settings);
            // A scripted run's settings are not the user's (its UI size is fixed): never saved.
            if update.save
                && self.save_layouts
                && let Err(e) = self.settings.save()
            {
                self.message = Some(format!("Could not save the settings: {e}"));
            }
            if update.install.is_some() {
                self.install_update = update.install;
            }
            // The tour's card stays with its model's tab.
            if let Some(t) = self.tour.as_mut().filter(|t| !ui_data.tabs.iter().any(|x| !x.front && x.path.as_ref() == Some(&t.path))) {
                let view = self.tour_view.unwrap_or_else(|| ui.ctx().content_rect());
                close_tour = t.ui(ui.ctx(), view, &self.settings.keys, self.tour_target).close;
            }
        });
        if close_tour {
            self.tour = None;
            self.tour_target = None;
        }
        if let Some(b) = &mut self.bench {
            b.ui_last = ui_started.elapsed().as_secs_f32() * 1e3;
        }
        // A tutorial finds the controls `ui:` clicks in what the frame drew.
        if let Some(rec) = &mut self.recorder {
            rec.read_widgets(&full.platform_output);
        }
        let editor_pane = self.tutor.as_ref().map(|e| e.panel);
        if let Some(t) = &mut self.tour {
            t.read_widgets(&full.platform_output, editor_pane);
        }
        if let Some(log) = &mut self.step_log {
            log.read_widgets(&full.platform_output);
        }
        if want_widgets {
            self.ui_widgets.read_widgets(&full.platform_output);
            if let Some(r) = editor_pane {
                self.ui_widgets.last_in(r);
            }
        }
        g.egui_state.handle_platform_output(&g.window, full.platform_output);
        if self.save_layouts {
            self.layouts.save_if_changed(false);
        }
        stall::step("frame: scripted");
        let tutor_playing = self.tutor.as_ref().is_some_and(tutorial_editor::Editor::playing);
        if tutor_playing {
            actions.place_away = false;
        }
        if !self.args.ui_actions.is_empty() || tutor_playing {
            // A scripted run (or the Tutorial editor playing steps): the real pointer (perhaps
            // passing over the window) plays no part.
            actions.hover = None;
            actions.place_click = false;
            actions.grab = None;
            actions.drag_pointer = None;
            actions.release = false;
            actions.pick = None;
            actions.camera_moved = false;
        }
        if let (Some(rec), Some(m)) = (&mut self.recorder, &self.model) {
            if let Some(vp) = actions.viewport {
                rec.set_view(vp, (g.config.width, g.config.height));
            }
            if m.all_ready() && rec.tick_ready() {
                self.ui_queue = self.args.ui_actions.iter().cloned().collect();
            }
            clip_steps(rec, &mut self.ui_queue, &mut self.camera, m);
        }
        // Scripted steps for the UI around the view: egui's pointer, and the manual. Steps that pick
        // a pane wait for the model, whose workspace (Build or Simulate) holds the pane, and for a
        // recording's `wait:` (or its cursor still on the way).
        let loaded = self.model.is_some() || self.args.model.is_none();
        self.ui_wait = self.ui_wait.filter(|t| Instant::now() < *t);
        let held = self.recorder.as_mut().is_some_and(|r| r.waiting()) || self.ui_wait.is_some();
        match self.ui_queue.front().map(String::as_str).filter(|_| !held) {
            // A recipe's `# not recorded: …` line plays nothing.
            Some(a) if a.starts_with('#') => {
                self.ui_queue.pop_front();
            }
            // `quit`: the scripted run ends here (unsaved edits dropped), so its window doesn't stay open.
            Some("quit") => {
                self.ui_queue.pop_front();
                self.drop_every_autosave();
                self.exit_code = Some(0);
                // This frame's textures go nowhere: dropped unapplied, egui panics (debug builds).
                full.textures_delta.clear();
                event_loop.exit();
                return;
            }
            // `tutor-wait`: holds the script while the Tutorial editor goes to a step's start or
            // plays, until it records or is done.
            Some("tutor-wait") => {
                if !self.tutor.as_ref().is_some_and(|e| e.busy() && e.recording.is_none()) {
                    self.ui_queue.pop_front();
                }
            }
            // Outside a tutorial's recording (which clicks it itself), a help clip's included:
            // `ui:<label>` moves egui's pointer to that control and clicks it, as a user would.
            Some(a) if a.starts_with("ui:") && self.recorder.as_ref().is_none_or(|r| !r.is_tutorial()) => {
                let label = a["ui:".len()..].to_string();
                self.ui_queue.pop_front();
                match self.ui_widgets.widget(&label) {
                    Some(p) => {
                        for step in ["mouseup".to_string(), "mousedown".to_string(), format!("pointer:{:.0};{:.0}", p.x, p.y)] {
                            self.ui_queue.push_front(step);
                        }
                    }
                    None => {
                        eprintln!("--ui-actions: ui:{label}: no control with that label in view");
                        tutorial_editor::trouble(format!("ui:{label}: no control with that label in view"));
                    }
                }
            }
            // A recipe's steps run outside a recording too: `step:N` starts a recorded step, the
            // video's own verbs play nothing, `camera:` frames the model so.
            Some(a) if self.recorder.is_none() && ["step:", "caption:", "point:", "card:"].iter().any(|w| a.starts_with(w)) => {
                if a.starts_with("step:")
                    && a != "step:end"
                    && let Some(log) = &mut self.step_log
                {
                    log.begin_step();
                }
                self.ui_queue.pop_front();
            }
            // `camkey:T`: a camera key at T s on the timeline, looking as the view does.
            Some(a) if a.starts_with("camkey:") && loaded => {
                self.ui_camera_key = a["camkey:".len()..].trim().parse().ok();
                self.ui_queue.pop_front();
            }
            Some(a) if a.starts_with("camera:") && self.recorder.is_none() && loaded => {
                if let Some(m) = &self.model {
                    set_camera(&mut self.camera, m, &a["camera:".len()..], None);
                }
                self.ui_queue.pop_front();
            }
            // Outside a recording a camera move goes straight to its end.
            Some(a) if clip_record::camera_move_secs(a).is_some() && self.recorder.is_none() && loaded => {
                if let Some(m) = &self.model {
                    self.camera = camera_move_end(&self.camera, m, a, None);
                }
                self.ui_queue.pop_front();
            }
            // Outside a recording (which keeps its own clock), `wait:S` rests S seconds.
            Some(a) if a.starts_with("wait:") && self.recorder.is_none() => {
                let secs: f32 = a["wait:".len()..].parse().unwrap_or(0.0);
                self.ui_wait = Some(Instant::now() + Duration::from_secs_f32(secs.max(0.0)));
                self.ui_queue.pop_front();
            }
            Some(a) if a.starts_with("pointer:") => {
                let v: Vec<f32> = a["pointer:".len()..].split(';').filter_map(|x| x.trim().parse().ok()).collect();
                self.ui_pointer = if let [x, y] = v[..] { Some(egui::pos2(x, y)) } else { None };
                self.ui_pointer_at = self.ui_pointer.unwrap_or(self.ui_pointer_at);
                self.ui_queue.pop_front();
            }
            Some(a) if a.starts_with("type:") => {
                self.ui_text = Some(a["type:".len()..].to_string());
                self.ui_queue.pop_front();
            }
            // The context bar's button N, as if clicked (scripted clicks land on the view).
            Some(a) if a.starts_with("barpick:") => {
                let n: usize = a["barpick:".len()..].parse().unwrap_or(0);
                self.egui.data_mut(|d| d.insert_temp(actions::bar_pick_id(), n));
                self.ui_queue.pop_front();
            }
            Some(a) if a.starts_with("press:") => {
                self.ui_key = keymap::Chord::parse(&a["press:".len()..]);
                if self.ui_key.is_none() {
                    eprintln!("--ui-actions: bad {a}");
                }
                self.ui_queue.pop_front();
            }
            // The pointer over a model point (`hoverat:x;y;z`), as `hover:` in pixels: a part being
            // placed follows it there (a tutorial puts a gear on an axle so, at any window size).
            // `grabat:` and `dragat:` are `grab:` and `drag:` at a model point the same way.
            Some(a) if a.starts_with("hoverat:") || a.starts_with("grabat:") || a.starts_with("dragat:") => {
                let (verb, rest) = a.split_once("at:").unwrap_or_default();
                let w: Vec<f64> = rest.split(';').filter_map(|x| x.trim().parse().ok()).collect();
                let px = (|| {
                    let v = actions.viewport.filter(|_| self.model.is_some())?;
                    let [x, y, z] = w[..] else { return None };
                    let proj = drag::Projector::new(self.camera.view_proj(v.w / v.h.max(1.0)), v.x, v.y, v.w, v.h);
                    proj.screen(glam::DVec3::new(x, y, z))
                })();
                if px.is_none() {
                    eprintln!("--ui-actions: bad {a} ({verb}at:x;y;z, a point in view)");
                }
                let verb = verb.to_string();
                self.ui_queue.pop_front();
                if let Some(p) = px {
                    self.ui_queue.push_front(format!("{verb}:{:.1};{:.1}", p.x, p.y));
                }
            }
            // egui's pointer on the selected flexible part's path, at share F along it
            // (`pointeron:F`), or on a model point (`pointerat:x;y;z`).
            Some(a) if a.starts_with("pointeron:") || a.starts_with("pointerat:") => {
                let f: Option<f64> = a.strip_prefix("pointeron:").and_then(|f| f.parse().ok());
                let w: Vec<f64> =
                    a.strip_prefix("pointerat:").map_or(Vec::new(), |w| w.split(';').filter_map(|x| x.trim().parse().ok()).collect());
                let ppp = f64::from(self.egui.pixels_per_point());
                let at = (|| {
                    let (m, v) = (self.model.as_ref()?, actions.viewport?);
                    let proj = drag::Projector::new(self.camera.view_proj(v.w / v.h.max(1.0)), v.x, v.y, v.w, v.h);
                    let target = match w[..] {
                        [x, y, z] => glam::DVec3::new(x, y, z),
                        _ => m.curve_path_point(f?)?,
                    };
                    let px = proj.screen(target)?;
                    Some(egui::pos2((px.x / ppp) as f32, (px.y / ppp) as f32))
                })();
                match at {
                    Some(p) => {
                        self.ui_pointer = Some(p);
                        self.ui_pointer_at = p;
                    }
                    None => eprintln!("--ui-actions: {a}: no selected flexible part in view"),
                }
                self.ui_queue.pop_front();
            }
            Some(a @ ("mousedown" | "mouseup" | "rightdown" | "rightup")) => {
                let button = if a.starts_with("right") { egui::PointerButton::Secondary } else { egui::PointerButton::Primary };
                self.ui_button = Some((self.ui_pointer_at, a.ends_with("down"), button));
                self.ui_queue.pop_front();
            }
            Some(a) if a.starts_with("hold:") => {
                let keys = &a["hold:".len()..];
                let mut m = if keys.contains("ctrl") { egui::Modifiers::COMMAND } else { egui::Modifiers::NONE };
                m.shift = keys.contains("shift");
                // Let go: one frame with nothing held, then as before.
                self.ui_held = Some(m).filter(|m| !m.is_none()).or_else(|| self.ui_held.map(|_| egui::Modifiers::NONE));
                self.ui_queue.pop_front();
            }
            Some(a) if a.starts_with("manual") => {
                help::open(a.strip_prefix("manual:"));
                self.ui_queue.pop_front();
            }
            // The notice a start after a crash shows (scripted runs leave it out), or Help ›
            // Report a problem….
            Some("problem-notice") => {
                self.problems = problem_ui::ProblemUi::at_start();
                self.ui_queue.pop_front();
            }
            Some("report-problem") => {
                self.problems.open();
                self.ui_queue.pop_front();
            }
            // Help › Check for updates.
            Some("check-updates") => {
                self.updates.check_now();
                self.ui_queue.pop_front();
            }
            // A tutorial's guided tour over the model open now (`tour:first-steps`), as a help clip
            // shows it; Help › Tutorials opens a copy of its model instead.
            Some(a) if a.starts_with("tour:") && self.model.is_some() => {
                let id = &a["tour:".len()..];
                let list = tour::Tour::list();
                match (list.iter().find(|(i, _)| i == id), &self.model) {
                    (Some((_, r)), Some(m)) => self.tour = Some(tour::Tour::new(r.clone(), m.model.loaded.path.clone())),
                    _ => eprintln!("--ui-actions: no tutorial {id}"),
                }
                self.ui_queue.pop_front();
            }
            // A pane's tab brought to the front, by its title (`pane:Mechanics`).
            Some(a) if a.starts_with("pane:") && loaded => {
                let workspace =
                    if self.model.as_ref().is_some_and(|m| !m.build) { dock::Workspace::Simulate } else { dock::Workspace::Build };
                match workspace.pane_list().find(|p| p.title().eq_ignore_ascii_case(&a["pane:".len()..])) {
                    Some(p) => self.layouts.get(workspace).show(p),
                    None => eprintln!("--ui-actions: no pane {a}"),
                }
                self.ui_queue.pop_front();
            }
            // The Mechanics pane's tab (`mechtab:limits`), the pane brought up; `connections-all`
            // lists every link.
            Some(a) if a.starts_with("mechtab:") && loaded => {
                mechanics_ui::set_all(g.egui_state.egui_ctx(), a.ends_with("connections-all"));
                let tab = match &a["mechtab:".len()..] {
                    "limits" => mechanics_ui::Tab::Limits,
                    "checks" => mechanics_ui::Tab::Checks,
                    "physics" => mechanics_ui::Tab::Physics,
                    _ => mechanics_ui::Tab::Connections,
                };
                mechanics_ui::set_tab(g.egui_state.egui_ctx(), tab);
                let workspace =
                    if self.model.as_ref().is_some_and(|m| !m.build) { dock::Workspace::Simulate } else { dock::Workspace::Build };
                self.layouts.get(workspace).show(dock::Pane::Selection);
                self.ui_queue.pop_front();
            }
            Some(a) if a.starts_with("parts-view:") && loaded => {
                let view = match a.rsplit(':').next() {
                    Some("bodies") => parts_ui::View::Bodies,
                    Some("flat") => parts_ui::View::Flat,
                    _ => parts_ui::View::File,
                };
                let workspace =
                    if self.model.as_ref().is_some_and(|m| !m.build) { dock::Workspace::Simulate } else { dock::Workspace::Build };
                self.layouts.get(workspace).set_parts_view(view);
                self.ui_queue.pop_front();
            }
            _ => {}
        }
        if let Some(m) = &mut self.model {
            let waiting = self.args.select.is_some() || self.recorder.as_mut().is_some_and(|r| r.waiting()) || self.ui_wait.is_some();
            ui_action(
                &mut self.ui_queue,
                &mut self.ui_clip,
                &mut self.ui_last,
                &mut self.palette,
                m,
                &mut g.renderer,
                waiting,
                &mut actions,
            );
            // A clip's resting pointer, as a real one would be, every frame.
            if let Some(p) = self.recorder.as_ref().and_then(clip_record::Recorder::pointer_px) {
                actions.hover = actions.hover.or(Some(p));
            }
        }
        // The Tutorial editor: getting to a step's start, playing, starting and stopping recording.
        let mut reopen_tutor = None;
        if let Some(e) = &mut self.tutor {
            e.touring = self.tour.is_some();
            let mut asks = actions.tutor_asks.take().unwrap_or_default();
            // Run as tour (saved already): its tour over the model, the editor waiting.
            if asks.tour {
                actions.tutor_tour = Some(e.id.clone());
                e.toured();
            }
            if let Some(m) = self.model.as_ref().filter(|m| m.model.loaded.path == e.path) {
                let now = tutorial_editor::Now {
                    ready: m.all_ready(),
                    opened: m.started,
                    undo: m.model.editor.undo_depth(),
                    simulate: !m.build,
                    playing: m.model.playing || m.build_play,
                    camera: camera_spec(&self.camera, m),
                    idle: !self.ui_queue.iter().any(|a| a == tutorial_editor::MARK),
                };
                let more = e.update(&now);
                asks.queue.extend(more.queue);
                asks.camera = asks.camera.or(more.camera);
                asks.mode = asks.mode.or(more.mode);
                asks.reopen |= more.reopen;
                asks.record = asks.record.or(more.record);
                if let Some(c) = asks.camera.take() {
                    set_camera(&mut self.camera, m, &c, None);
                }
                if let Some(sim) = asks.mode.take() {
                    actions.build = (m.build == sim).then_some(!sim);
                }
                match asks.record {
                    Some(true) => {
                        let name = m.model.loaded.path.file_name().map_or(String::new(), |n| n.to_string_lossy().into_owned());
                        self.step_log = Some(step_log::StepLog::new(None, name));
                    }
                    Some(false) => {
                        if let Some(log) = self.step_log.take() {
                            e.finish(log.take_steps());
                        }
                    }
                    None => {}
                }
            }
            if let Some(log) = &mut self.step_log {
                log.ignore_camera = e.ignore_camera;
            }
            // At the front, so they run next even in a scripted run; the editor's mark ends them.
            for a in asks.queue.into_iter().rev() {
                self.ui_queue.push_front(a);
            }
            if asks.reopen {
                match examples::working_copy(&e.model_file(), |_| false) {
                    Ok(p) => {
                        e.reopened(p.clone());
                        reopen_tutor = Some(p);
                    }
                    Err(err) => self.message = Some(format!("Could not open the tutorial's model again: {err}")),
                }
            }
            if asks.close {
                self.step_log = None;
                self.tutor = None;
            }
        }
        actions.tutor_reopen = reopen_tutor;
        // `--record-steps`: what was done this frame, for the recipe.
        if self.step_log.is_none()
            && let (Some(out), Some(m)) = (&self.args.record_steps, &self.model)
        {
            let name = m.model.loaded.path.file_name().map_or(String::new(), |n| n.to_string_lossy().into_owned());
            self.step_log = Some(step_log::StepLog::new(Some(out.clone()), name));
        }
        if let (Some(log), Some(m)) = (&mut self.step_log, &self.model) {
            let ppp = self.egui.pixels_per_point();
            let view = actions
                .viewport
                .map(|vp| egui::Rect::from_min_size(egui::pos2(vp.x / ppp, vp.y / ppp), egui::vec2(vp.w / ppp, vp.h / ppp)));
            let workspace = if m.build { dock::Workspace::Build } else { dock::Workspace::Simulate };
            let dock = self.layouts.get(workspace);
            let panes = workspace.pane_list().filter(|p| dock.is_open(*p)).map(|p| p.title().to_string()).collect();
            let now = step_log::Snapshot {
                parts: m
                    .model
                    .loaded
                    .scene
                    .instances
                    .iter()
                    .map(|i| {
                        (
                            matches!(&i.mesh, kb_mesh::MeshKey::Library(_)).then(|| match &i.mesh {
                                kb_mesh::MeshKey::Library(p) => p.stem().to_string(),
                                _ => String::new(),
                            }),
                            i.xform,
                        )
                    })
                    .collect(),
                selection: m.selection.clone(),
                simulate: !m.build,
                playing: m.model.playing || m.build_play,
                panes,
            };
            let camera = camera_spec(&self.camera, m);
            let mut keys: Vec<String> = actions
                .transform_keys
                .iter()
                .map(|k| match k {
                    TransformKey::Axis(n, shift) => format!("taxis:{n}{}", if *shift { "s" } else { "" }),
                    TransformKey::Char(c) => format!("ttype:{c}"),
                    TransformKey::Step(by) => format!("tstep:{by}"),
                    TransformKey::Connections => "tconn".into(),
                    TransformKey::Pivot => "tpivot".into(),
                })
                .collect();
            if actions.transform_keep {
                keys.push("tkeep".into());
            }
            if actions.transform_cancel {
                keys.push("tcancel".into());
            }
            log.frame(step_log::Frame {
                now,
                ready: m.all_ready(),
                view,
                presses: &presses,
                query: &self.palette.query,
                camera,
                camera_moved: actions.camera_moved,
                placed: self.step_placed.take(),
                transforming: m.transform.is_some(),
                transform_keys: keys,
                gizmo: actions.gizmo_start.is_some(),
                ignore: self.tutor.as_ref().map(|e| e.panel),
            });
        }
        if let Some(t) = &mut self.tour {
            let ppp = self.egui.pixels_per_point();
            let view = actions
                .viewport
                .map(|vp| egui::Rect::from_min_size(egui::pos2(vp.x / ppp, vp.y / ppp), egui::vec2(vp.w / ppp, vp.h / ppp)));
            self.tour_view = view.or(self.tour_view);
            if let Some(m) = self.model.as_ref().filter(|m| m.model.loaded.path == t.path && m.all_ready()) {
                let workspace = if m.build { dock::Workspace::Build } else { dock::Workspace::Simulate };
                let dock = self.layouts.get(workspace);
                let open: Vec<&str> = workspace.pane_list().filter(|p| dock.is_open(*p)).map(|p| p.title()).collect();
                let pane_open = |title: &str| open.iter().any(|o| o.eq_ignore_ascii_case(title));
                let now = tour::Now {
                    selection: &m.selection,
                    instances: &m.model.loaded.scene.instances,
                    simulate: !m.build,
                    playing: m.model.playing || m.build_play,
                    undo: m.model.editor.undo_depth(),
                    pane_open: &pane_open,
                };
                let first = !t.started();
                t.begin(&now);
                t.update(&now);
                t.feed(&mut self.ui_queue, &now);
                if first && let Some(sim) = t.mode.take() {
                    actions.build = (m.build == sim).then_some(!sim);
                }
                if let Some(c) = t.camera.take() {
                    set_camera(&mut self.camera, m, c.as_str(), None);
                }
                if let Some(p) = t.problem.take() {
                    self.message = Some(p);
                }
                let camera = &self.camera;
                self.tour_target = self.tour_view.and_then(|view| {
                    t.target(&|n| gizmo::to_screen(camera, view, m.model.loaded.scene.instances.get(n)?.xform.translation))
                });
            }
        }
        stall::step("frame: tessellate");
        let tris = self.egui.tessellate(full.shapes, full.pixels_per_point);
        stall::step("frame: actions");
        // Playing in Build locks editing: only the view, the app and stopping go through.
        if self.model.as_ref().is_some_and(|m| m.build_play) {
            actions = actions.build_play_lock();
        }
        if actions.camera_moved {
            self.camera_touched = true;
        }
        // An update's installer is ready: close as the window's own close does, asking first when
        // the model has unsaved changes.
        if (self.install_update.is_some() || actions.close_window) && !self.confirm_close && !actions.close_cancel {
            if unsaved.is_empty() {
                actions.close_discard = true;
            } else {
                self.confirm_close = true;
                self.egui.request_repaint();
            }
        }
        if actions.close_discard
            && let Some(setup) = self.install_update.take()
            && let Err(e) = update::run_installer(&setup)
        {
            // Nothing was installed: the window stays, with the model as it is.
            self.message = Some(e);
            self.confirm_close = false;
            actions.close_discard = false;
        }
        if actions.close_discard {
            self.drop_every_autosave();
            // As `quit`: this frame's textures go nowhere.
            full.textures_delta.clear();
            event_loop.exit();
            return;
        }
        if actions.close_cancel {
            self.confirm_close = false;
            self.install_update = None;
        }
        // The Mechanics pane's Connections tab: coming into sight leaves the markers as they are
        // (its Markers button or C shows them); going out of sight (another tab, the pane closed)
        // hides them. Showing them (C) brings it up.
        if actions.conn_tab_shown != self.conn_tab_was {
            self.conn_tab_was = actions.conn_tab_shown;
            if let Some(m) = &self.model
                && actions.links_set.is_none()
                && !actions.conn_tab_shown
                && m.links.as_ref().is_some_and(|l| l.guides.is_none())
            {
                actions.links_set = Some(None);
            }
        }
        if matches!(actions.links_set, Some(Some(_))) && self.model.as_ref().is_some_and(|m| m.links.is_none()) && !actions.conn_tab_shown {
            actions.show_pane = Some(dock::Pane::Selection);
            mechanics_ui::set_tab(g.egui_state.egui_ctx(), mechanics_ui::Tab::Connections);
            self.conn_tab_was = true;
        }
        // The Program pane, a hub's card and the view's menu: open the pane on a hub, play,
        // restart the programs, write a hub's PROGRAM line.
        let prog = std::mem::take(&mut actions.program);
        actions.toggle_play |= prog.play;
        let by_id = actions.timeline.edit_program.take().and_then(|id| self.model.as_ref().and_then(|m| program_ui::hub_by_id(m, &id)));
        if let Some(at) = prog.open.or(by_id) {
            self.program_ui.open(at);
            actions.show_pane = Some(dock::Pane::Program);
        }
        if let Some(m) = &mut self.model {
            if prog.restart
                && let Some(h) = &m.model.hubs
            {
                h.restart();
            }
            if let Ok(lib) = &self.lib {
                let mut moved = None;
                let done = if let Some(s) = &prog.setup {
                    Some(m.edit(&mut g.renderer, lib, &self.cache, &self.store, "Program a hub", |tx| {
                        moved = Some(program_ui::write_setup(tx, s)?);
                        Ok(())
                    }))
                } else if let Some(hub) = prog.remove {
                    Some(m.edit(&mut g.renderer, lib, &self.cache, &self.store, "Remove a hub's program", |tx| {
                        moved = Some(program_ui::remove_program(tx, hub)?);
                        Ok(())
                    }))
                } else {
                    None
                };
                match done {
                    Some(Err(e)) => self.message = Some(format!("Could not set up the hub: {e}")),
                    Some(Ok(_)) => {
                        if let Some(at) = moved {
                            self.program_ui.moved(at);
                        }
                    }
                    None => {}
                }
            }
        }
        if let Some(pane) = actions.show_pane.take() {
            let workspace = if self.model.as_ref().is_some_and(|m| !m.build) { dock::Workspace::Simulate } else { dock::Workspace::Build };
            self.layouts.get(workspace).show(pane);
        }
        // One mode at a time: what this frame enters leaves the rest first (`modes`).
        if let Some(mode) = entering_mode(&actions, self.drive_mode, self.model.as_ref()) {
            // A link picked in *Edit chain* as a cam's driver: the chain is kept as it is now (a
            // link just swapped stays swapped), not put back as leaving it otherwise would.
            if mode == modes::Mode::Cam
                && let Some(m) = self.model.as_mut()
            {
                // *Make cam* from the menu: what is selected (or picked in the chain) drives.
                if actions.action == Some(actions::ActionId::MakeCam) {
                    let picked = chain_ui::picked_instances(m);
                    actions.cam_prompt = Some(if picked.is_empty() { m.selection.iter().copied().collect() } else { picked });
                }
                if m.chain.is_some() {
                    chain_ui::keep(m, &mut g.renderer);
                }
            }
            let leave = modes::Active::of(self.drive_mode, self.tool, self.model.as_ref()).leaving(mode);
            let lib = self.lib.as_ref().ok();
            leave_modes(self.model.as_mut(), &mut g.renderer, lib, &self.cache, &self.store, &mut self.drive_mode, &mut self.tool, &leave);
        }
        if let Some(t) = actions.set_tool.take() {
            self.tool = t;
        }
        let grid_before = self.settings.grid.clone();
        if let Some(g) = actions.set_grid.take() {
            self.settings.grid = g;
        }
        if actions.grid_step != 0 {
            self.settings.grid.cycle(actions.grid_step);
            self.message = Some(format!("Grid: {}", self.settings.grid.label()));
        }
        if std::mem::take(&mut actions.clear_agent_log)
            && let Ok(mut l) = self.live_log.lock()
        {
            l.clear();
        }
        // (Done at the start of the next frame: `App::toggle_agents`.)
        self.agents_toggle |= std::mem::take(&mut actions.toggle_agents);
        let overlap_before = self.settings.overlap;
        if let Some(on) = actions.set_overlap.take() {
            self.settings.overlap = on;
            self.message = Some(
                if on { "Overlap check on: drops slide to where they fit" } else { "Overlap check off: parts drop where they are" }.into(),
            );
        }
        let asked = actions.set_pick_bodies.take().or(actions.parts.pick_bodies.take());
        if let Some(on) = asked.or(actions.toggle_pick_bodies.then_some(!self.pick_bodies))
            && on != self.pick_bodies
        {
            self.pick_bodies = on;
            self.pick_bodies_grow = on;
            self.message = Some(
                if on { "A click selects the whole body: every part locked to the one clicked" } else { "A click selects the part" }.into(),
            );
        }
        let select_parts_before = self.settings.select_parts;
        if let Some(on) = actions.set_select_parts.take().or(actions.toggle_select_parts.then_some(!select_parts_before)) {
            self.settings.select_parts = on;
            self.message = Some(
                if on {
                    "A click selects only the part, in the submodel it is in"
                } else {
                    "A click selects the whole submodel the part is in"
                }
                .into(),
            );
        }
        if (self.settings.grid != grid_before
            || self.settings.overlap != overlap_before
            || self.settings.select_parts != select_parts_before)
            && self.args.ui_actions.is_empty()
            && let Err(e) = self.settings.save()
        {
            self.message = Some(format!("Could not save the settings: {e}"));
        }
        if let Some(on) = actions.set_dim_outside.take() {
            self.settings.dim_outside = on;
            if self.args.ui_actions.is_empty()
                && let Err(e) = self.settings.save()
            {
                self.message = Some(format!("Could not save the settings: {e}"));
            }
        }
        if let Some(s) = actions.set_ui_scale.take() {
            let s = settings::ui_scale_clamped(s);
            self.settings.ui_scale = s;
            self.egui.set_zoom_factor(s);
            if self.args.ui_actions.is_empty()
                && let Err(e) = self.settings.save()
            {
                self.message = Some(format!("Could not save the settings: {e}"));
            }
        }
        if let Some(on) = actions.set_anti_aliasing.take() {
            self.settings.anti_aliasing = on;
            if self.args.ui_actions.is_empty()
                && let Err(e) = self.settings.save()
            {
                self.message = Some(format!("Could not save the settings: {e}"));
            }
        }
        if let Some(q) = actions.set_auto_quality.take() {
            self.settings.auto_quality = q;
            if self.args.ui_actions.is_empty()
                && let Err(e) = self.settings.save()
            {
                self.message = Some(format!("Could not save the settings: {e}"));
            }
        }
        if let Some((rendered, w)) = actions.set_edge_width.take() {
            *(if rendered { &mut self.settings.rendered_edge_width } else { &mut self.settings.edge_width }) = w;
            if self.args.ui_actions.is_empty()
                && let Err(e) = self.settings.save()
            {
                self.message = Some(format!("Could not save the settings: {e}"));
            }
        }
        if let Some(on) = actions.set_context_bar.take() {
            self.settings.context_bar = on;
            if self.args.ui_actions.is_empty()
                && let Err(e) = self.settings.save()
            {
                self.message = Some(format!("Could not save the settings: {e}"));
            }
        }
        if let Some(name) = actions.set_world.take() {
            self.settings.world = name;
            if self.args.ui_actions.is_empty()
                && let Err(e) = self.settings.save()
            {
                self.message = Some(format!("Could not save the settings: {e}"));
            }
        }
        if std::mem::take(&mut actions.open_hdr) {
            stall::step(stall::DIALOG);
            let picked =
                file_dialog(Some(&*g.window)).set_title("A light: a Radiance .hdr file").add_filter("Radiance HDR", &["hdr"]).pick_file();
            stall::step("frame: after");
            if let Some(p) = picked {
                let name = p.display().to_string();
                // Read once here, so a file that isn't one says so instead of lighting the default.
                match rendered::world_or_file(&name) {
                    Ok(_) => {
                        self.settings.world = name;
                        if let Err(e) = self.settings.save() {
                            self.message = Some(format!("Could not save the settings: {e}"));
                        }
                    }
                    Err(e) => self.message = Some(format!("Could not use that light: {e}")),
                }
            }
        }
        if let Some(on) = actions.set_backdrop_map.take() {
            self.settings.backdrop_map = on;
            if self.args.ui_actions.is_empty()
                && let Err(e) = self.settings.save()
            {
                self.message = Some(format!("Could not save the settings: {e}"));
            }
        }
        if let Some(on) = actions.set_shadow_catcher.take() {
            self.settings.shadow_catcher = on;
            if self.args.ui_actions.is_empty()
                && let Err(e) = self.settings.save()
            {
                self.message = Some(format!("Could not save the settings: {e}"));
            }
        }
        if let Some(c) = actions.set_floor.take() {
            self.settings.floor = c;
            if self.args.ui_actions.is_empty()
                && let Err(e) = self.settings.save()
            {
                self.message = Some(format!("Could not save the settings: {e}"));
            }
        }
        if let Some(c) = actions.set_backdrop.take() {
            self.settings.backdrop = c;
            if self.args.ui_actions.is_empty()
                && let Err(e) = self.settings.save()
            {
                self.message = Some(format!("Could not save the settings: {e}"));
            }
        }
        if let Some(c) = actions.set_background.take() {
            self.settings.background = c;
            if self.args.ui_actions.is_empty()
                && let Err(e) = self.settings.save()
            {
                self.message = Some(format!("Could not save the settings: {e}"));
            }
        }
        // Settings › Appearance shows what is in use, set there or from the View menu.
        if let Some(d) = &mut self.settings_draft {
            d.keep_live(&self.settings);
        }
        if actions.toggle_snap_tuning {
            self.snap_tuning = !self.snap_tuning;
        }
        // The Parts workspace (the connector editor).
        if let Some(on) = actions.parts_mode {
            self.parts_mode = on;
        }
        if let Some(name) = actions.edit_part.take().or(actions.part_ed.open.take()).or(actions.pal.look.take()) {
            if self.part_editor.dirty() {
                let was = self.part_editor.part.as_ref().map_or(String::new(), |p| p.stem().to_string());
                self.part_editor.open(name, &self.store);
                self.part_editor.note = Some(format!("Unsaved changes to {was} were dropped."));
            } else {
                self.part_editor.open(name, &self.store);
            }
            self.parts_mode = true;
        }
        if actions.part_ed.save
            && let Ok(lib) = &self.lib
        {
            match self.part_editor.save(lib) {
                Ok(path) => {
                    // The part data is read again, and the open model finds its connections anew.
                    self.store = Arc::new(load_app_store(&self.settings));
                    if let Some(m) = &mut self.model {
                        m.model.part_data_changed(lib, &self.cache, &self.store);
                    }
                    self.part_editor.note = None;
                    self.message = Some(format!("Saved {}", path.display()));
                    self.part_editor.view_stale = true;
                }
                Err(e) => self.part_editor.note = Some(format!("Could not save: {e}")),
            }
        }
        if self.parts_mode
            && let Ok(lib) = &self.lib
        {
            let pv = self.part_view.get_or_insert_with(|| part_editor::PartView::new(&g.device, &g.queue, g.config.format));
            let step = kb_sim::connect::step_of(self.settings.grid.steps().across);
            if self.part_editor.step != step {
                (self.part_editor.step, self.part_editor.view_stale) = (step, true);
            }
            pv.sync(&mut self.part_editor, lib, &self.cache, &self.store);
        }
        if let Some(m) = &mut self.model {
            m.snap_options = self.settings.snap;
            m.overlap = self.settings.overlap;
            // A body is taken part by part, whatever submodels its parts are in.
            m.select_parts = self.settings.select_parts || self.pick_bodies;
            m.pick_bodies = self.pick_bodies;
        }
        if actions.tab_cancel {
            self.confirm_tab = false;
        }
        if actions.save_cancel {
            self.confirm_save = None;
        }
        let mut snap_save: Option<bool> = None;
        if self.auto_run && self.model.as_ref().is_some_and(|m| m.model.mech.is_some()) {
            self.auto_run = false;
            actions.run_motors = true;
        }
        let tl = std::mem::take(&mut actions.timeline);
        actions.toggle_play |= tl.play;
        actions.reset_sim |= tl.reset;
        actions.keep_pose |= tl.keep_pose;
        if let Some(m) = &mut self.model
            && let Ok(lib) = &self.lib
        {
            if let Some((timeline, label)) = tl.set
                && let Err(e) = m.set_timeline(&mut g.renderer, lib, &self.cache, &self.store, timeline, label)
            {
                self.message = Some(format!("Could not change the timeline: {e}"));
            }
            if let Some(t) = tl.ball_seek
                && let Some(run) = &mut m.model.balls
            {
                run.seek(t);
            }
            if let Some(t) = tl.live {
                if let Some(run) = &m.model.balls {
                    run.set_timeline(t.clone());
                }
                m.model.set_timeline(t);
            }
            if let Some(t) = tl.seek {
                m.seek(&mut g.renderer, t);
            }
            // A camera key from the view as it is now.
            if let Some(t) = tl.camera_key.or(self.ui_camera_key.take()) {
                let mut timeline = m.model.timeline.clone();
                let length = timeline.length;
                timeline.camera.set_key(t, length, &self.camera);
                if let Err(e) = m.set_timeline(&mut g.renderer, lib, &self.cache, &self.store, timeline, "Set camera key") {
                    self.message = Some(format!("Could not set the camera key: {e}"));
                }
                // The key is the view: nothing to move to.
                self.camera_head = m.model.mech.as_deref().map(|mech| m.model.timeline.position(timeline_ui::now(m, mech)));
            }
            if let Some(k) = tl.camera_look {
                self.camera = k.view(&self.camera);
                self.follow = None;
            }
            if let Some((k, setting)) = tl.control {
                match m.set_control(k, setting) {
                    Err(e) => self.message = Some(format!("Could not change the controller: {e}")),
                    // Switched on in Build's Drive mode: its motors run there, Drive mode on.
                    Ok(()) if setting != 0 && m.build && self.drive_mode && !m.build_play => {
                        m.drive_run = true;
                        m.model.playing = true;
                    }
                    // Switched on while simulating: it starts, as the real box would.
                    Ok(()) if setting != 0 && !m.build && !m.model.playing && m.model.balls.is_none() && !actions.toggle_play => {
                        actions.toggle_play = true;
                    }
                    Ok(()) => {}
                }
            }
            // A controller's card or handle under the pointer lights the part up (Edit
            // connections has the hover light to itself).
            if m.links.is_none() && !m.link_hover_pinned {
                let inst = tl.hot.and_then(|p| m.model.conn.as_ref().and_then(|c| c.inst_of.get(p as usize).map(|&i| i as usize)));
                m.set_link_hover(&mut g.renderer, inst);
            }
            if let Some(part) = tl.select
                && let Some(c) = &m.model.conn
            {
                let inst = c.inst_of[part as usize];
                m.select_with(&mut g.renderer, inst + 1, view::SelectMode::Replace);
            }
        }
        // The camera track: playing or scrubbing (the play head moving) takes the view from it. Its
        // tick lets the view be yours in the app; a recording follows it unless its recipe moves
        // the camera itself.
        let recording_follows = self.recorder.as_ref().is_some_and(|r| !r.moves_camera());
        if let Some(m) = &self.model
            && let Some(mech) = m.model.mech.as_deref()
            && (!m.build || m.build_play)
            && !m.model.timeline.camera.is_empty()
            && (m.model.timeline.camera.on || recording_follows)
        {
            let head = m.model.timeline.position(timeline_ui::now(m, mech));
            if self.camera_head.is_none_or(|h| (h - head).abs() > 1e-9) {
                if let Some(c) = m.model.timeline.camera.at(head, &self.camera) {
                    self.camera = c;
                    self.follow = None;
                }
                self.camera_head = Some(head);
            }
        } else {
            self.camera_head = None;
        }
        // Space in Build plays there (editing locked); again, or Esc, stops and puts the parts back.
        if let Some(m) = &mut self.model
            && m.build
        {
            if m.build_play && (std::mem::take(&mut actions.toggle_play) || actions.stop_build_play || actions.reset_sim) {
                actions.reset_sim = false;
                m.stop_build_play(&mut g.renderer);
                self.message = Some("Stopped: every part is back where it is built.".into());
            } else if std::mem::take(&mut actions.toggle_play) {
                match m.start_build_play(&mut g.renderer) {
                    Ok(()) => self.drive_mode = false,
                    Err(why) => self.message = Some(why.into()),
                }
            }
        }
        // Running anything else leaves Build.
        if let Some(m) = &mut self.model
            && m.build
            && (actions.toggle_play || actions.run_motors || actions.drive.is_some() || actions.balls_start || actions.balls_choose)
        {
            m.set_build(&mut g.renderer, false);
        }
        if let Some(m) = &mut self.model {
            if let Some(b) = actions.build {
                m.set_build(&mut g.renderer, b);
                if b {
                    self.drive_mode = false;
                }
            }
            // A double-click on the selected flexible part's path or a point's grip: a point added
            // or taken away, instead of what a double-click on a part does.
            let at = actions.curve_point.take().map(|(x, y)| glam::DVec2::new(x.into(), y.into()));
            let frac = actions.curve_point_frac.take();
            if (at.is_some() || frac.is_some())
                && let (Some(v), Ok(lib)) = (actions.viewport, &self.lib)
            {
                let proj = drag::Projector::new(self.camera.view_proj(v.w / v.h.max(1.0)), v.x, v.y, v.w, v.h);
                let px = at.or_else(|| frac.and_then(|f| m.curve_path_point(f)).and_then(|p| proj.screen(p)));
                if let Some(px) = px
                    && let Some(r) = m.curve_point_at(&mut g.renderer, lib, &self.cache, &self.store, &proj, px)
                {
                    actions.pick = None;
                    actions.pick_enter = false;
                    self.message = Some(r.unwrap_or_else(|e| format!("Could not change the points: {e}")));
                }
            }
            // Delete while a tube's point carries the handles: that point is taken away.
            if actions.delete
                && let Ok(lib) = &self.lib
                && let Some(r) = m.delete_focused_point(&mut g.renderer, lib, &self.cache, &self.store)
            {
                actions.delete = false;
                self.message = Some(r.unwrap_or_else(|e| format!("Could not take the point away: {e}")));
            }
            // Drawing the floor path, Delete is for its points (the view takes it), not parts.
            if m.path_draw.is_some() {
                actions.delete = false;
            }
            // The mode travels with its click: the pick comes back from the GPU a frame or more
            // later, and frames without a click must not reset it (Ctrl+click would replace).
            if actions.pick.is_some() {
                self.pick_mode = actions.pick_mode;
                self.pick_enter = actions.pick_enter;
            }
            if std::mem::take(&mut actions.toggle_drive) {
                self.drive_mode = !self.drive_mode;
            }
            // Edit connections: the mode, its menu, and the part a click picks.
            if let Some(mode) = actions.links_set.take() {
                // A part already selected stays with the rest (two picked for a new link).
                if let Some(i) = mode.as_ref().and_then(|l| l.focus)
                    && !m.selection.contains(&i)
                {
                    m.select_with(&mut g.renderer, i as u32 + 1, view::SelectMode::Replace);
                }
                m.links = mode;
                self.drive_mode = false;
            }
            if let Some(on) = actions.links_close.take() {
                // Applied by `apply_view`, whose signature holds it.
                m.links_close = on;
            }
            // The focused part follows the selection (Slides along keeps its part while picking),
            // and a new selection puts the shown link away: two new parts offer a new link.
            let sel_changed = self.links_sel != m.selection;
            if sel_changed {
                self.links_sel = m.selection.clone();
            }
            if let Some(l) = m.links.as_mut()
                && l.guides.is_none()
            {
                if !l.focus.is_some_and(|f| m.selection.contains(&f)) {
                    l.focus = m.selected;
                    l.menu = None;
                } else if sel_changed {
                    l.menu = None;
                }
            }
            if let (Some(menu), Some(l)) = (actions.links_menu.take(), m.links.as_mut()) {
                l.menu = menu;
            }
            if let Some(click) = actions.links_pick.take() {
                self.links_pick = Some(click);
            }

            // Picking up a new part (palette, paste, duplicate) is building: drive mode ends.
            if self.drive_mode && m.placing.as_ref().is_some_and(|p| !p.is_move()) {
                self.drive_mode = false;
            }
            // Leaving drive mode in Build stops what its controllers ran.
            if self.drive_was && !self.drive_mode && std::mem::take(&mut m.drive_run) {
                m.model.playing = false;
            }
            // Leaving drive mode in Build puts the mechanism back at rest; Keep pose saves one.
            if self.drive_was && !self.drive_mode && m.build && m.model.posed() {
                m.model.end_drag();
                m.reset_sim(&mut g.renderer);
                let key = self.settings.keys.label(keymap::Cmd::KeepPose).map_or(String::new(), |k| format!(" ({k})"));
                self.message = Some(format!("Back to the rest pose. Keep pose{key} in drive mode saves a pose."));
            }
            // Leaving Drive mode forgets its drives (in Build the reset above does too).
            if self.drive_was && !self.drive_mode {
                m.model.drives.clear();
            }
            self.drive_was = self.drive_mode;
            m.driving = self.drive_mode && m.build;
            if actions.pal.drag {
                self.palette_drag = true;
                // The arrow keys turn the part now, not the search field's cursor.
                self.egui.memory_mut(egui::Memory::stop_text_input);
            }
            if actions.palette_drop {
                self.palette_drag = false;
            }
            stall::step("actions: palette");
            if let Ok(lib) = &self.lib {
                let pal = std::mem::take(&mut actions.pal);
                // Scripted runs (--ui-actions) leave the saved settings alone.
                let persist = self.args.ui_actions.is_empty();
                let note = palette_actions(
                    m,
                    &mut g.renderer,
                    lib,
                    &self.cache,
                    &self.store,
                    &mut self.settings,
                    persist,
                    &mut self.palette,
                    self.thumbs.as_mut(),
                    Some(&*g.window),
                    pal,
                );
                if note.is_some() {
                    self.message = note;
                }
                self.applied_overlay = None;
            }
            // Replace part puts the palette's chosen part in the selected part's place.
            m.replace_with = self.palette.chosen.clone();
            // The Parts and Source panes: rows and the text cursor select what their lines place.
            if let Some((lines, mode)) = actions.parts.select.take().or(actions.source.select.take()) {
                let insts: std::collections::BTreeSet<usize> =
                    lines.iter().flat_map(|&at| model_lines::instances_of_line(&m.model.loaded.scene, at)).collect();
                let primary = insts.iter().next().copied();
                let set = match mode {
                    view::SelectMode::Replace => insts,
                    view::SelectMode::Add => m.selection.union(&insts).copied().collect(),
                    view::SelectMode::Toggle if insts.is_subset(&m.selection) => m.selection.difference(&insts).copied().collect(),
                    view::SelectMode::Toggle => m.selection.union(&insts).copied().collect(),
                };
                m.set_selection(&mut g.renderer, set, primary);
            }
            // The Parts pane's Bodies view: rows select and hide scene instances.
            if let Some((insts, mode)) = actions.parts.select_insts.take() {
                let primary = insts.iter().next().copied();
                let set = match mode {
                    view::SelectMode::Replace => insts,
                    view::SelectMode::Add => m.selection.union(&insts).copied().collect(),
                    view::SelectMode::Toggle if insts.is_subset(&m.selection) => m.selection.difference(&insts).copied().collect(),
                    view::SelectMode::Toggle => m.selection.union(&insts).copied().collect(),
                };
                m.set_selection(&mut g.renderer, set, primary);
            }
            // Clicks take bodies from now: what is selected becomes whole bodies.
            if std::mem::take(&mut self.pick_bodies_grow) {
                m.grow_to_bodies(&mut g.renderer);
            }
            if let Some((parts, hide)) = actions.parts.hide_insts.take().filter(|_| m.placing.is_none() && m.transform.is_none()) {
                m.hide_parts(&mut g.renderer, &parts.into_iter().collect(), hide);
            }
            // A row's Show only this / Show everything (not while something follows the pointer).
            let free = m.placing.is_none() && m.transform.is_none();
            let only: Option<BTreeSet<usize>> = match (actions.parts.isolate.take(), actions.parts.isolate_insts.take()) {
                (Some(lines), _) => Some(lines.iter().flat_map(|&at| model_lines::instances_of_line(&m.model.loaded.scene, at)).collect()),
                (None, Some(insts)) => Some(insts.into_iter().collect()),
                (None, None) => None,
            };
            if let Some(only) = only.filter(|_| free) {
                m.isolate(&mut g.renderer, &only);
                let show = self.settings.keys.label(keymap::Cmd::ShowHidden).map_or_else(String::new, |k| format!(" ({k} shows the rest)"));
                self.message = Some(format!("Showing only those parts{show}."));
            }
            if std::mem::take(&mut actions.parts.show_all) && free {
                m.hide(&mut g.renderer, view::Hide::ShowAll);
            }
            // Not while something follows the pointer, as for H.
            if let Some((lines, hide)) = actions.parts.hide.take().filter(|_| m.placing.is_none() && m.transform.is_none()) {
                let parts = lines.iter().flat_map(|&at| model_lines::instances_of_line(&m.model.loaded.scene, at)).collect();
                m.hide_parts(&mut g.renderer, &parts, hide);
            }
            if let (Some((d, f)), Ok(lib)) = (actions.parts.add_step, &self.lib) {
                let end = m.model.editor.doc().end_of(d, f).unwrap_or(0);
                if let Err(e) =
                    m.edit(&mut g.renderer, lib, &self.cache, &self.store, "Add step", |tx| tx.insert((d, f, end), ["0 STEP".to_string()]))
                {
                    self.message = Some(format!("Could not add a step: {e}"));
                }
            }
            if let (Some(a), Ok(lib)) = (actions.source.apply.take(), &self.lib) {
                let run = |tx: &mut kb_editor::Tx| model_lines::apply(tx, a.file, &a.lines, &a.hunks);
                match m.edit_merged(&mut g.renderer, lib, &self.cache, &self.store, "Edit text", a.key, run) {
                    Ok(_) => self.applied_overlay = None,
                    Err(e) => self.source_ui.failed(e),
                }
            }
            if actions.source.seal {
                m.model.editor.seal();
            }
            stall::step("actions: edit");
            if let Ok(lib) = &self.lib {
                let (changed, note) = edit_actions(m, &mut g.renderer, lib, &self.cache, &self.store, &self.egui, &mut actions);
                if changed {
                    self.applied_overlay = None;
                }
                if note.is_some() {
                    self.message = note;
                }
            }
        }
        if let Some(m) = &mut self.model {
            // Connectivity rebuilt after fixes were applied in memory.
            stall::step("actions: poll");
            m.poll_meshes(&mut g.renderer);
            m.show_fitted(&mut g.renderer);
            if m.poll_conn()
                && let Ok(lib) = &self.lib
            {
                refresh_named_problems(m, lib);
                if let Some(note) = shock_convert::on_rebuilt(m, &mut g.renderer, lib, &self.cache, &self.store) {
                    self.message = Some(note);
                }
                if let Some(note) = m.after_connect(&mut g.renderer, lib, &self.cache, &self.store) {
                    self.message = Some(note);
                }
                self.applied_overlay = None;
            }
            // Driving a part (a script's `drive`) gives it a track at that speed; `undrive` takes it
            // off; `runmotors` plays (the motors' tracks drive them).
            if let (Some((b, w)), Some(mech), Ok(lib)) = (actions.drive, &m.model.mech, &self.lib) {
                let mut tl = m.model.timeline.clone();
                let rpm = w * 60.0 / std::f64::consts::TAU;
                let value = |t: kb_sim::timeline::Target| match t {
                    kb_sim::timeline::Target::Motor(i) => mech.motors.get(i).map_or(1.0, |mo| rpm / mo.rpm.max(1e-9)),
                    kb_sim::timeline::Target::FreeMotor(k) => mech.unconnected_motors.get(k).map_or(1.0, |mo| rpm / mo.rpm.max(1e-9)),
                    kb_sim::timeline::Target::Part { .. } | kb_sim::timeline::Target::Pump { .. } => rpm,
                };
                match tl.track_of(mech, b) {
                    Some(i) => {
                        let v = value(tl.tracks[i].target);
                        tl.tracks[i] = kb_sim::timeline::Track::new(tl.tracks[i].target, v);
                    }
                    None => {
                        // A pump's piston runs the pump as a motor, at its own speed.
                        match kb_sim::timeline::target_for_body(mech, b) {
                            Some(t @ kb_sim::timeline::Target::Pump { .. }) => {
                                tl.tracks.push(kb_sim::timeline::Track::new(t, t.own_speed()))
                            }
                            Some(t) => tl.tracks.push(kb_sim::timeline::Track::new(t, rpm)),
                            None => {}
                        }
                    }
                }
                if let Err(e) = m.set_timeline(&mut g.renderer, lib, &self.cache, &self.store, tl, "Drive part") {
                    self.message = Some(format!("Could not drive it: {e}"));
                }
                m.model.playing = true;
            }
            if let (Some(b), Some(mech), Ok(lib)) = (actions.undrive, &m.model.mech, &self.lib)
                && let Some(i) = m.model.timeline.track_of(mech, b)
            {
                let mut tl = m.model.timeline.clone();
                match tl.tracks[i].target {
                    kb_sim::timeline::Target::Motor(_) | kb_sim::timeline::Target::FreeMotor(_) => tl.tracks[i].on = false,
                    kb_sim::timeline::Target::Part { .. } | kb_sim::timeline::Target::Pump { .. } => {
                        tl.tracks.remove(i);
                    }
                }
                let _ = m.set_timeline(&mut g.renderer, lib, &self.cache, &self.store, tl, "Stop driving");
            }
            // Run as motor on a pump: a pump track at its own speed, or that track taken off.
            if let (Some((part, on)), Some(mech), Ok(lib)) = (actions.pump_motor, &m.model.mech, &self.lib) {
                let mut tl = m.model.timeline.clone();
                let had = tl.tracks.iter().position(|t| matches!(t.target, kb_sim::timeline::Target::Pump { part: p, .. } if p == part));
                let done = match (on, had) {
                    (true, None) => match kb_sim::timeline::pump_target(mech, part) {
                        Ok(t) => {
                            tl.tracks.push(kb_sim::timeline::Track::new(t, t.own_speed()));
                            Ok("Run pump as motor")
                        }
                        Err(why) => Err(format!("This pump can't run as a motor: {why}.")),
                    },
                    (false, Some(i)) => {
                        tl.tracks.remove(i);
                        Ok("Stop pump motor")
                    }
                    _ => Err(String::new()),
                };
                match done {
                    Ok(label) => {
                        if let Err(e) = m.set_timeline(&mut g.renderer, lib, &self.cache, &self.store, tl, label) {
                            self.message = Some(format!("Could not change the pump: {e}"));
                        }
                    }
                    Err(e) if !e.is_empty() => self.message = Some(e),
                    Err(_) => {}
                }
            }
            if actions.run_motors
                && m.model.mech.as_deref().is_some_and(|mech| !mech.motors.is_empty() || !mech.unconnected_motors.is_empty())
            {
                m.model.playing = true;
            }
            // --play-balls: start once the model can run balls.
            if let Some(mode) = &self.args.play_balls
                && m.model.balls.is_none()
                && m.can_run_balls()
                && !self.ball_ui_started
            {
                self.ball_ui.looped = mode.contains("loop");
                if mode.contains("batch") {
                    self.ball_ui.feed = Some(ball_run::Feed::BATCH);
                }
                if mode.contains("cache") {
                    self.ball_ui.cache = Some(30);
                }
                // The Balls tab shows (`keep` and `helpers` are applied below, never saved).
                self.timeline_ui.balls = true;
                if mode.contains("colliders") {
                    let s = &mut g.renderer.settings;
                    self.ball_ui.colliders = Some((s.forced_lod, s.edges, self.overlay.clusters));
                    s.forced_lod = Some(Lod::Low);
                    s.edges = false;
                    self.overlay.clusters = true;
                }
                self.ball_ui_started = true;
                actions.balls_start = true;
                // Balls run in Simulate: a model opens in Build, where nothing would step them.
                m.set_build(&mut g.renderer, false);
            }
            if (actions.balls_start || actions.balls_choose)
                && let Ok(lib) = &self.lib
            {
                let start = view::BallStart {
                    looped: self.ball_ui.looped,
                    feed: self.ball_ui.feed,
                    choose: actions.balls_choose,
                    count: self.ball_ui.count,
                    cache: self.ball_ui.cache,
                };
                m.start_balls(&mut g.renderer, lib, &self.cache, &self.store, start);
                self.applied_overlay = None;
            }
            // --play-balls without `pick`: pour into the detected input, without saving it; with
            // `adjust`, open it in the box editor.
            if let Some(mode) = &self.args.play_balls
                && !mode.contains("pick")
                && m.model.pour.as_ref().is_some_and(|p| p.has_detected() && p.draft.is_none())
            {
                m.pour_detected(&mut g.renderer, mode.contains("adjust"));
            }
            if actions.balls_stop {
                m.stop_balls(&mut g.renderer);
            }
            if let Some(t) = actions.ball_seek
                && let Some(run) = &mut m.model.balls
            {
                run.seek(t);
            }
            if let Some(p) = actions.ball_physics {
                self.settings.balls = p;
                if let Err(e) = self.settings.save() {
                    self.message = Some(format!("Could not save the settings: {e}"));
                }
            }
            if let Some(on) = actions.ball_helpers {
                self.settings.ball_helpers = on;
                if let Err(e) = self.settings.save() {
                    self.message = Some(format!("Could not save the settings: {e}"));
                }
            }
            // The next ball run (a Fast video's and an agent's too) takes the builder's settings.
            m.model.ball_physics = self.settings.balls;
            m.ball_helpers = self.settings.ball_helpers;
            // --play-balls `keep` and `helpers`: for this run only, the settings left alone.
            if let Some(mode) = &self.args.play_balls {
                if mode.contains("keep") {
                    let b = &mut m.model.ball_physics;
                    (b.keep_in_sink, b.keep_on_floor, b.freeze_at_rest) = (true, true, true);
                }
                m.ball_helpers |= mode.contains("helpers");
            }
            if (actions.controls.real.is_some() || actions.controls.command.is_some())
                && let Ok(lib) = &self.lib
            {
                let warnings = controls_ui::apply(m, lib, &self.cache, &actions.controls);
                if !warnings.is_empty() {
                    self.message = Some(warnings.join("; "));
                }
            }
            if let Some((x, y)) = actions.pour_click
                && let Some(vp) = actions.viewport
            {
                let ndc = (((x - vp.x) / vp.w) * 2.0 - 1.0, 1.0 - ((y - vp.y) / vp.h) * 2.0);
                let (o, d) = self.camera.ray(ndc.0, ndc.1, vp.w / vp.h.max(1.0));
                if !m.pour_at_ray(&mut g.renderer, o.as_dvec3().to_array(), d.as_dvec3().to_array()) {
                    m.model.ball_note = Some("That click missed the model: click on the bin (or the spot) where balls go in.".into());
                }
                self.applied_overlay = None;
            }
            if actions.pour_detected {
                m.pour_detected(&mut g.renderer, true);
                self.applied_overlay = None;
            }
            if actions.pour_cancel {
                m.cancel_pour(&mut g.renderer);
            }
            if actions.pour_saved {
                m.pour_saved(&mut g.renderer);
            }
            if actions.pour_pick_again {
                m.pour_pick_again(&mut g.renderer);
            }
            if let Some(w) = actions.pour_select {
                m.model.select_pour_zone(w);
            }
            if let Some((w, z)) = actions.pour_zone {
                m.model.set_pour_zone(w, z);
            }
            if actions.pour_start
                && let Ok(lib) = &self.lib
            {
                m.pour_start(&mut g.renderer, lib, &self.cache, &self.store);
                self.applied_overlay = None;
            }
            if let Some(bin) = actions.pour_bin.take() {
                m.set_pour_bin(bin);
            }
            if actions.pour_outfeed {
                m.seek_outfeed();
            }
            if actions.pour_bin_file {
                stall::step(stall::DIALOG);
                let picked = file_dialog(Some(&*g.window))
                    .set_title("Choose the bin's model")
                    .add_filter("LDraw model", &["ldr", "mpd", "dat"])
                    .pick_file();
                stall::step("frame: after");
                if let Some(f) = picked {
                    let file = kb_sim::sink_bin::name_for(&f, &m.model.loaded.path);
                    m.set_pour_bin(Some(kb_physics::SinkBin { file: Some(file), fit: true }));
                }
            }
            if let Ok(lib) = &self.lib {
                m.sync_sink_bin(&mut g.renderer, lib, &self.cache, &self.store);
            }
            // Drive mode: grab the part under the drag once its pick is back, then follow the pointer.
            stall::step("actions: drag");
            if let Some((x, y)) = actions.grab {
                m.model.end_drag();
                self.grab_free = actions.grab_free;
                self.grab = Some((x, y));
                self.grab_hit = None;
                actions.pick = Some((x as u32, y as u32));
                // A grabbed part not yet selected joins the selection as the click would (Ctrl,
                // Shift), or becomes it.
                self.pick_mode = actions.pick_mode;
            }
            if let Some(v) = actions.viewport {
                self.view_aspect = v.w / v.h.max(1.0);
            }
            let proj = actions.viewport.map(|v| drag::Projector::new(self.camera.view_proj(v.w / v.h.max(1.0)), v.x, v.y, v.w, v.h));
            if let (Some(hit), Some((x, y)), Some(proj)) = (self.grab_hit, self.grab, &proj) {
                self.grab = None;
                self.grab_hit = None;
                // Nothing (that moves) under the drag: it orbits instead. In Build the part under
                // it and the rest of the selection follow the cursor.
                let px = glam::DVec2::new(x.into(), y.into());
                // A flexible part is not moved by its body: the end nearer the press is dragged.
                let flex_end = if hit > 0 && m.build && !self.drive_mode { m.curve_end_at(hit as usize - 1, proj, px) } else { None };
                if let Some(grip) = flex_end {
                    if let Ok(lib) = &self.lib
                        && m.start_end_drag(&mut g.renderer, lib, &self.cache, &self.store, &grip, proj, px)
                    {
                        m.end_drag_to(&mut g.renderer, lib, proj, px);
                    }
                } else if hit > 0 && m.build && !self.drive_mode && self.tool == gizmo::Tool::Swing && !self.grab_free {
                    // The Swing tool: a part on a pin or axle swings on it, and one that can't
                    // stays put and says why (Alt moves it). The other tools move it as any part.
                    if let Err(why) = m.start_swing(hit as usize - 1, proj, px) {
                        self.message = Some(format!("Can't swing this part: {why}. Alt+drag moves it."));
                    }
                } else if hit > 0 && m.build && !self.drive_mode {
                    if let Ok(lib) = &self.lib {
                        m.start_place_move(&mut g.renderer, lib, &self.store, hit as usize - 1, proj, px);
                    }
                } else if hit > 0 && self.drive_mode && valve_ui::is_held(m, hit as usize - 1) {
                    // A valve drawn in one position has no lever to turn: it is split into its
                    // box and lever (one undo step), and the lever drags from the next press.
                    if let Ok(lib) = &self.lib {
                        m.set_selection(&mut g.renderer, std::iter::once(hit as usize - 1).collect(), Some(hit as usize - 1));
                        self.message = Some(match valve_ui::split(m, &mut g.renderer, lib, &self.cache, &self.store) {
                            Ok(_) => "The valve is now its box and its lever: drag the lever to work it.".to_string(),
                            Err(e) => format!("Could not split the valve: {e}"),
                        });
                    }
                } else if hit > 0 {
                    m.model.start_drag(hit as usize - 1, proj, px);
                } else if m.build && !self.drive_mode && m.placing.is_none() {
                    // On nothing: a box, whose parts select when it is let go.
                    self.box_start = Some(((x, y), self.pick_mode));
                }
            }
            // The Connect tool follows the model while it is the tool, and does what was asked.
            let connect_on = m.editing() && self.tool == gizmo::Tool::Connect && !self.drive_mode;
            // Undo with a connection only previewed puts the part back (nothing is kept yet).
            if actions.undo && m.connect.as_ref().is_some_and(|c| !c.choices.is_empty()) {
                actions.undo = false;
                actions.connect = Some(connect_ui::Act::Cancel);
            }
            m.connect_frame(&mut g.renderer, connect_on, kb_sim::connect::step_of(self.settings.grid.steps().across));
            if let (Some(a), Ok(lib)) = (actions.connect.take(), &self.lib)
                && let Some(note) = m.connect_act(&mut g.renderer, lib, &self.cache, &self.store, a)
            {
                self.message = Some(note);
            }
            if let Some(start) = actions.box_from.take() {
                self.box_start = Some((start, view::SelectMode::Replace));
            }
            if let Some((end, through)) = actions.box_end.take()
                && let Some(((sx, sy), mode)) = self.box_start.take()
            {
                let (x0, y0) = (sx.min(end.0).max(0.0) as u32, sy.min(end.1).max(0.0) as u32);
                let (x1, y1) = (sx.max(end.0) as u32, sy.max(end.1) as u32);
                if through || g.renderer.view_map_pending() {
                    // Everything whose origin is in the box, behind other parts too.
                    if let Some(proj) = &proj {
                        let hits = m.instances_in_box(proj, (sx.into(), sy.into()), (end.0.into(), end.1.into()));
                        m.select_box(&mut g.renderer, &hits, mode);
                    }
                } else if x1 > x0 && y1 > y0 {
                    g.renderer.request_view_map(x0, y0, x1 - x0, y1 - y0);
                    self.box_waiting = Some(mode);
                }
            }
            if let Some(mode) = self.box_waiting
                && m.placing.is_none()
                && let Some(map) = g.renderer.take_view_map()
            {
                self.box_waiting = None;
                let hits = map.pick.iter().filter(|&&p| p > 0).map(|&p| p as usize - 1).collect();
                m.select_box(&mut g.renderer, &hits, mode);
            }
            if let Some(proj) = proj.as_ref().filter(|_| m.transform.is_none()) {
                m.set_place_free(&mut g.renderer, proj, actions.place_free, actions.place_grid);
            }
            if let (Some((grip, at)), Ok(lib), Some(proj)) = (actions.end_grip.take(), &self.lib, &proj) {
                let px = at.map_or_else(|| proj.screen(grip.at).unwrap_or_default(), |(x, y)| glam::DVec2::new(x.into(), y.into()));
                if m.start_end_drag(&mut g.renderer, lib, &self.cache, &self.store, &grip, proj, px) {
                    m.end_drag_to(&mut g.renderer, lib, proj, px);
                }
            }
            if let Some(k) = actions.point_focus.take() {
                m.point_focus = Some(k);
            }
            if let Some(t) = actions.point_turn.take() {
                m.point_turn = t;
            }
            if let (Some(out), Some(proj)) = (actions.point_handle_script.take(), &proj) {
                match m.point_handle_tips().and_then(|t| proj.screen(t[usize::from(out)])) {
                    Some(px) => actions.point_handle = Some((out, (px.x as f32, px.y as f32))),
                    None => eprintln!("--ui-actions: pointhandle: no such point being edited"),
                }
            }
            if let (Some((out, (x, y))), Ok(lib), Some(proj)) = (actions.point_handle.take(), &self.lib, &proj) {
                let px = glam::DVec2::new(x.into(), y.into());
                if m.start_point_handle(lib, &self.store, out, proj, px) {
                    m.end_drag_to(&mut g.renderer, lib, proj, px);
                }
            }
            if let (Some(a), Some(proj)) = (actions.point_axis_script.take(), &proj) {
                match m.point_arrows_at().and_then(|p| proj.screen(p)) {
                    Some(px) => actions.point_axis = Some((a, (px.x as f32, px.y as f32))),
                    None => eprintln!("--ui-actions: pointaxis: no such point being edited"),
                }
            }
            if let (Some((axis, (x, y))), Ok(lib), Some(proj)) = (actions.point_axis.take(), &self.lib, &proj) {
                let px = glam::DVec2::new(x.into(), y.into());
                if m.start_point_axis(lib, &self.store, axis, &self.settings.grid, proj, px) {
                    m.end_drag_to(&mut g.renderer, lib, proj, px);
                }
            }
            if m.end_dragging() {
                m.set_point_keys(actions.transform_free, actions.transform_fine);
                if let Some(p) = actions.drag_pointer.take() {
                    actions.end_pointer = Some(p);
                }
                actions.end_release |= std::mem::take(&mut actions.release);
                let (roll, tip) = (std::mem::take(&mut actions.place_roll), std::mem::take(&mut actions.place_tip));
                if (roll != 0 || tip != 0)
                    && let (Ok(lib), Some(proj)) = (&self.lib, &proj)
                {
                    m.end_turn(&mut g.renderer, lib, proj, roll, tip);
                }
            }
            if let (Some(k), Some(proj)) = (actions.end_snap.take(), &proj) {
                match m
                    .shock_end
                    .as_ref()
                    .and_then(|d| d.target_px(k, proj))
                    .or_else(|| m.ujoint_end.as_ref().and_then(|d| d.target_px(k, proj)))
                {
                    Some(px) => actions.end_pointer = Some((px.x as f32, px.y as f32)),
                    None => eprintln!("--ui-actions: endsnap:{k}: no such pin in reach"),
                }
            }
            if let (Some(w), Some(proj)) = (actions.end_world.take(), &proj)
                && let Some(px) = proj.screen(w)
            {
                actions.end_pointer = Some((px.x as f32, px.y as f32));
            }
            if let (Some((x, y)), Ok(lib), Some(proj)) = (actions.end_pointer.take(), &self.lib, &proj) {
                m.end_drag_to(&mut g.renderer, lib, proj, glam::DVec2::new(x.into(), y.into()));
            }
            if std::mem::take(&mut actions.point_edit_done) {
                m.set_point_edit(false);
            }
            m.points_follow_selection();
            if let Ok(lib) = &self.lib {
                match m.relax_frame(&mut g.renderer, lib, &self.cache, &self.store, actions.relax_hold) {
                    Some(Ok(note)) => self.message = Some(note),
                    Some(Err(e)) => self.message = Some(format!("Could not relax: {e}")),
                    None => {}
                }
            }
            if std::mem::take(&mut actions.new_point)
                && !m.end_dragging()
                && let (Ok(lib), Some(proj)) = (&self.lib, &proj)
            {
                // Where the pointer is over the view (else the view's middle).
                let px = actions
                    .hover
                    .map(|(x, y)| glam::DVec2::new(x.into(), y.into()))
                    .or_else(|| actions.viewport.map(|v| glam::DVec2::new((v.x + v.w / 2.0).into(), (v.y + v.h / 2.0).into())));
                if let Some(px) = px
                    && !m.start_new_point(&mut g.renderer, lib, &self.store, proj, px)
                {
                    self.message = Some("Select a hose or tube and choose Edit (E) first, then N adds a point.".into());
                }
            }
            if (std::mem::take(&mut actions.end_release) || std::mem::take(&mut actions.end_cancel))
                && let Ok(lib) = &self.lib
            {
                let keep = !std::mem::take(&mut actions.end_cancel);
                match m.finish_end_drag(&mut g.renderer, lib, &self.cache, &self.store, keep) {
                    Ok(Some(note)) => self.message = Some(note),
                    Ok(None) => {}
                    Err(e) => self.message = Some(format!("Could not move the end: {e}")),
                }
            }
            if let (Some((h, (x, y))), Ok(lib), Some(proj)) = (actions.gizmo_start.take(), &self.lib, &proj)
                && m.start_transform(
                    &mut g.renderer,
                    lib,
                    &self.store,
                    h.mode,
                    &self.settings.grid,
                    proj,
                    glam::DVec2::new(x.into(), y.into()),
                )
                && let Some(t) = &mut m.transform
            {
                // A handle: locked to its axis, kept when the button is let go.
                t.press_axis(h.axis, false);
                t.held = true;
            }
            let transform_start = actions.transform_start.take();
            if let (Some((mode, (x, y))), Ok(lib), Some(proj)) = (transform_start, &self.lib, &proj)
                && !m.start_transform(
                    &mut g.renderer,
                    lib,
                    &self.store,
                    mode,
                    &self.settings.grid,
                    proj,
                    glam::DVec2::new(x.into(), y.into()),
                )
            {
                self.message = Some(if m.only_flexible_selected() {
                    "A flexible part is not moved as a whole: drag its points (or move the parts it is on, and it follows).".into()
                } else {
                    "Select the parts to move first.".into()
                });
            }
            match actions.turn_about.take() {
                Some(turn_about::Act::Turn(p, (x, y))) => {
                    // R's pick: turn about it, with the pointer.
                    m.turn_pick = None;
                    m.turn_about = Some(turn_about::About::new(m, p));
                    if let (Ok(lib), Some(proj)) = (&self.lib, &proj) {
                        let px = glam::DVec2::new(x.into(), y.into());
                        m.start_transform(&mut g.renderer, lib, &self.store, view::TransformMode::Turn, &self.settings.grid, proj, px);
                    }
                }
                Some(turn_about::Act::About(p)) => m.turn_about = p.map(|p| turn_about::About::new(m, p)),
                Some(turn_about::Act::Cancel) => m.turn_pick = None,
                None => {}
            }
            for key in std::mem::take(&mut actions.transform_keys) {
                if key == TransformKey::Pivot {
                    if let Err(e) = m.transform_to_pivot(&mut g.renderer) {
                        self.message = Some(e);
                    }
                    continue;
                }
                let Some(t) = &mut m.transform else { break };
                match key {
                    TransformKey::Axis(k, shift) => t.press_axis(k, shift),
                    TransformKey::Char(c) => t.press_char(c),
                    TransformKey::Step(by) => {
                        // The grid preset, for this move and the next.
                        t.change_step(by);
                        self.settings.grid = t.grid.clone();
                        if self.args.ui_actions.is_empty() {
                            let _ = self.settings.save();
                        }
                    }
                    TransformKey::Connections => t.connections = !t.connections && t.mode == view::TransformMode::Move,
                    TransformKey::Pivot => {}
                }
            }
            if let (Some(t), Some(proj)) = (&m.transform, &proj) {
                // The pointer, or where it was (a key changed it, the pointer is off the view).
                let px = actions.transform_pointer.map_or(t.last_px(), |(x, y)| glam::DVec2::new(x.into(), y.into()));
                m.transform_to(&mut g.renderer, proj, px, actions.transform_free, actions.transform_fine);
            }
            if (actions.transform_keep || actions.transform_cancel)
                && let Ok(lib) = &self.lib
                && let Err(e) = m.end_transform(&mut g.renderer, lib, &self.cache, &self.store, actions.transform_keep)
            {
                self.message = Some(format!("Could not move: {e}"));
            }
            if let Some(((x, y), how)) = actions.link_at.take() {
                actions.pick = Some((x as u32, y as u32));
                self.pick_link = Some(how);
            }
            if let (Some((pos, rot)), Ok(lib)) = (actions.pose_set.take(), &self.lib)
                && let Err(e) = m.set_selection_pose(&mut g.renderer, lib, &self.cache, &self.store, pos, rot)
            {
                self.message = Some(format!("Could not move it there: {e}"));
            }
            if std::mem::take(&mut actions.pivot_start)
                && let Err(e) = m.start_pivot()
            {
                // R on a part with no joint to turn on: click the connector to turn about.
                self.message = Some(match pick_turn_about(m) {
                    true => "No joint to turn it on: click the pin, hole, axle or stud to turn about.".into(),
                    false => format!("{e} To turn it freely, use the Rotate tool (T)."),
                });
            }
            if let (Some((x, y)), Some(proj)) = (actions.pivot_pointer, &proj) {
                m.pivot_to(&mut g.renderer, proj, glam::DVec2::new(x.into(), y.into()), actions.pivot_fine, actions.pivot_free);
            }
            if (actions.pivot_keep || actions.pivot_cancel)
                && let Ok(lib) = &self.lib
            {
                match m.end_pivot(&mut g.renderer, lib, &self.cache, &self.store, actions.pivot_keep) {
                    Ok(Some(note)) => self.message = Some(note),
                    Ok(None) => {}
                    Err(e) => self.message = Some(format!("Could not turn it: {e}")),
                }
            }
            if let (Some((x, y)), Some(proj)) = (actions.drag_pointer, &proj) {
                let px = glam::DVec2::new(x.into(), y.into());
                if m.placing.as_ref().is_some_and(view::Placing::is_move) {
                    m.place_hover(&mut g.renderer, proj, px);
                } else {
                    m.drag_to(&mut g.renderer, proj, px, f64::from(dt / 1000.0).min(0.05), actions.drag_pace);
                }
            }
            stall::step("actions: release");
            if actions.release {
                self.grab = None;
                self.grab_hit = None;
                let dragging = m.build && m.model.drag.is_some();
                let closing = m.model.closing.take().filter(linkage::Closing::closed);
                let swung_body = m.model.swing.take();
                let swung = swung_body.is_some();
                m.model.end_drag();
                // A rack the swing left just short of its gear (or into it) goes the rest of the
                // way into mesh: the mesh is a fraction of a degree wide on a long arm.
                if dragging
                    && closing.is_none()
                    && let Some(b) = swung_body
                    && let (Some(mech), Some(c)) = (m.model.mech.as_deref(), m.model.conn.as_ref())
                    && let Some(turn) = kb_sim::pivot::rack_settle(mech, &c.graph, &c.parts, b)
                    && let Some(coord) = mech.bodies[b as usize].coord
                {
                    let mut settled = mech.clone();
                    settled.q[coord] += turn;
                    settled.update_poses();
                    m.model.mech = Some(settled.into());
                    self.message = Some(format!("Swung into mesh with the rack ({:+.1}° more).", turn.to_degrees()));
                }
                // A hanging part swung, or a loop closed: the pose the drag left is the model's
                // now, the loop at the mechanism's closed pose. Drive mode only poses the
                // mechanism: Keep pose writes it, leaving drive mode goes back to rest.
                let posing = dragging && (swung || closing.is_some());
                let label = if closing.is_some() { "Close linkage" } else { "Swing" };
                if let Some(c) = closing {
                    m.model.mech = Some(c.trial.into());
                }
                if posing
                    && let Ok(lib) = &self.lib
                    && let Err(e) = m.keep_pose(&mut g.renderer, lib, &self.cache, &self.store, label)
                {
                    self.message = Some(format!("Could not keep the pose: {e}"));
                }
                if m.placing.as_ref().is_some_and(view::Placing::is_move)
                    && let Ok(lib) = &self.lib
                    && let Err(e) = m.commit_place(&mut g.renderer, lib, &self.cache, &self.store)
                {
                    self.message = Some(format!("Could not move: {e}"));
                }
                if let Some(note) = m.place_note.take() {
                    self.message = Some(note);
                }
            }
            // Placing a new part (or a paste): it follows the pointer; a click puts it down.
            stall::step("actions: place");
            if let Some(proj) = &proj
                && m.placing.as_ref().is_some_and(|p| !p.is_move())
            {
                if let Some((x, y)) = actions.hover {
                    m.place_hover(&mut g.renderer, proj, glam::DVec2::new(x.into(), y.into()));
                } else if actions.place_away {
                    m.place_away(&mut g.renderer);
                }
                if actions.place_tab || actions.place_handle || actions.place_roll != 0 || actions.place_tip != 0 {
                    m.place_key(&mut g.renderer, proj, actions.place_tab, actions.place_handle, actions.place_roll, actions.place_tip);
                }
                if actions.place_click
                    && let Ok(lib) = &self.lib
                {
                    let at = m.placing.as_ref().map(|p| p.pose.translation);
                    match m.commit_place(&mut g.renderer, lib, &self.cache, &self.store) {
                        Ok(Some(part)) => {
                            self.step_placed = at;
                            self.settings.palette.used_part(&part);
                            if self.args.ui_actions.is_empty() {
                                let _ = self.settings.save();
                            }
                        }
                        Ok(None) => {}
                        Err(e) => self.message = Some(format!("Could not place: {e}")),
                    }
                    if let Some(note) = m.place_note.take() {
                        self.message = Some(note);
                    }
                    if let Some(done) = m.replaced.take() {
                        self.message = Some(done);
                    }
                    self.applied_overlay = None;
                }
            }
            if let Some(proj) = &proj
                && m.placing.as_ref().is_some_and(view::Placing::is_move)
                && (actions.place_tab || actions.place_handle || actions.place_roll != 0 || actions.place_tip != 0)
            {
                m.place_key(&mut g.renderer, proj, actions.place_tab, actions.place_handle, actions.place_roll, actions.place_tip);
            }
            if actions.place_cancel {
                m.cancel_place(&mut g.renderer);
                self.palette.chosen = None;
            }
            // Said by a move committed elsewhere (G, a typed position).
            if let Some(note) = m.place_note.take() {
                self.message = Some(note);
            }
            if actions.toggle_play {
                // While balls run, Space pauses the ball run (which moves the mechanism).
                match &mut m.model.balls {
                    Some(run) => {
                        let p = !run.paused;
                        run.set_paused(p);
                    }
                    None => {
                        let tl = &m.model.timeline;
                        if !m.model.playing && tl.stops() && m.model.mech.as_deref().is_some_and(|mech| mech.t >= tl.length - 1e-9) {
                            m.reset_sim(&mut g.renderer);
                        }
                        m.model.playing = !m.model.playing;
                    }
                }
            }
            if actions.reset_sim {
                m.reset_sim(&mut g.renderer);
            }
            stall::step("actions: pose");
            if let (Some(i), Ok(lib)) = (actions.close_at.take(), &self.lib) {
                let text = match m.close_at(&mut g.renderer, lib, &self.cache, &self.store, i) {
                    Ok(text) => text,
                    Err(e) => format!("Could not close: {e}"),
                };
                println!("close: {text}");
                self.message = Some(text);
            }
            if std::mem::take(&mut actions.keep_pose)
                && let Ok(lib) = &self.lib
            {
                let label = if m.build { "Keep pose" } else { "Keep this pose" };
                self.message = Some(match m.keep_pose(&mut g.renderer, lib, &self.cache, &self.store, label) {
                    Ok((0, _, 0)) => "Nothing has moved from where it was built.".to_string(),
                    Ok((0, _, t)) => format!(
                        "Kept {t} flexible part{} as {} settled.",
                        if t == 1 { "" } else { "s" },
                        if t == 1 { "it" } else { "they" }
                    ),
                    Ok((n, k, t)) => {
                        let tubes = if t > 0 {
                            format!("; {t} flexible part{} saved as settled", if t == 1 { "" } else { "s" })
                        } else {
                            String::new()
                        };
                        let apart = if k > 0 {
                            format!("; {k} submodel placement(s) kept as built, their parts moved apart")
                        } else {
                            String::new()
                        };
                        format!("Kept this pose: {n} line{} moved{tubes}{apart}.", if n == 1 { "" } else { "s" })
                    }
                    Err(e) => format!("Could not keep the pose: {e}"),
                });
            }
            if std::mem::take(&mut actions.freeze_model)
                && let Ok(lib) = &self.lib
            {
                self.message = Some(match m.freeze_model(&mut g.renderer, lib, &self.cache, &self.store) {
                    Ok((0, _, 0)) => "Nothing to freeze: no part has moved and no balls are running.".to_string(),
                    Ok((n, k, b)) => {
                        let balls = if b > 0 {
                            format!(
                                " and {b} ball{} as parts (submodel {})",
                                if b == 1 { "" } else { "s" },
                                view::FROZEN_BALLS.trim_end_matches(".ldr")
                            )
                        } else {
                            String::new()
                        };
                        let apart = if k > 0 {
                            format!("; {k} submodel placement(s) kept as built, their parts moved apart")
                        } else {
                            String::new()
                        };
                        format!("Froze the model: {n} line{} moved{balls}{apart}. Undo puts it back.", if n == 1 { "" } else { "s" })
                    }
                    Err(e) => format!("Could not freeze the model: {e}"),
                });
            }
            if actions.sweep {
                m.model.start_sweep();
            }
            if actions.toggle_live_check {
                m.model.live_check = !m.model.live_check;
            }
            stall::step("actions: problems");
            let new_hits = m.model.poll_interference();
            // A train that starts binding mid-run refreshes the problems too.
            let became_stuck = m.model.drag.is_none() && m.model.problems_stale();
            let drivers_changed = actions.drive.is_some() || actions.undrive.is_some() || actions.run_motors || became_stuck || new_hits;
            if drivers_changed && let Ok(lib) = &self.lib {
                let lib = lib.clone();
                let names: Vec<kb_ldraw::PartName> =
                    (0..m.model.conn.as_ref().map_or(0, |c| c.parts.len()) as u32).map(|p| m_scene_name(m, p)).collect();
                m.refresh_problems(&|p| part_label(&lib, names[p as usize].clone()));
                // Running motors into a blocked model, or a model getting stuck, jumps straight to
                // the first blocker.
                if (actions.run_motors || became_stuck)
                    && let Some(i) = m.model.problems.iter().position(|p| p.severity == problems::Severity::Blocker)
                {
                    actions.focus = Some(Some(i));
                }
            }
            m.set_dim_outside(self.settings.dim_outside);
            if let Some(iso) = actions.isolation {
                m.isolation = iso;
            }
            if let Some(depth) = actions.leave.take() {
                m.leave_to(&mut g.renderer, depth);
            }
            if std::mem::take(&mut actions.make_unique)
                && let Ok(lib) = &self.lib
            {
                self.message = Some(match m.make_unique(&mut g.renderer, lib, &self.cache, &self.store) {
                    Ok(Some(name)) => format!("This copy is now {name}: edits change it alone."),
                    Ok(None) => "This submodel is used once already.".to_string(),
                    Err(e) => format!("Could not make it unique: {e}"),
                });
                self.applied_overlay = None;
            }
            if std::mem::take(&mut actions.ask_submodel) {
                self.submodel_name = Some(m.suggest_submodel_name());
            }
            if let Some(name) = actions.make_submodel.take()
                && let Ok(lib) = &self.lib
            {
                self.submodel_name = None;
                self.message = Some(match m.make_submodel(&mut g.renderer, lib, &self.cache, &self.store, &name) {
                    Ok((n, extra)) => {
                        let key = self
                            .settings
                            .keys
                            .label(keymap::Cmd::ReleaseSubmodel)
                            .map_or_else(String::new, |k| format!(" ({k} releases it)"));
                        let with = if extra > 0 { format!(", {extra} of them going with a chain, band or hose") } else { String::new() };
                        format!("{n} part{} now a submodel{with}{key}.", if n == 1 { " is" } else { "s are" })
                    }
                    Err(e) => format!("Could not make a submodel: {e}"),
                });
                self.applied_overlay = None;
            }
            if std::mem::take(&mut actions.release_submodel)
                && let Ok(lib) = &self.lib
            {
                self.message = Some(match m.release_submodel(&mut g.renderer, lib, &self.cache, &self.store) {
                    Ok(Some((0, 1))) => "Released: its parts are loose parts now.".to_string(),
                    Ok(Some((0, n))) => format!("Released {n} submodels: their parts are loose parts now."),
                    Ok(Some((1, _))) => "Released: the one other copy stays a submodel.".to_string(),
                    Ok(Some((k, _))) => format!("Released: the other {k} copies stay a submodel."),
                    Ok(None) => "Select a submodel to release.".to_string(),
                    Err(e) => format!("Could not release it: {e}"),
                });
                self.applied_overlay = None;
            }
            // Not while something follows the pointer: what moves stays in sight.
            if let Some(op) = actions.hide.filter(|_| m.placing.is_none() && m.transform.is_none()) {
                let n = m.hide(&mut g.renderer, op);
                let show = self.settings.keys.label(keymap::Cmd::ShowHidden).map_or_else(String::new, |k| format!(" ({k} shows them)"));
                self.message = Some(if n == 0 { "Every part is shown.".to_string() } else { format!("Parts hidden{show}.") });
            }
            // Placement check: run, collect, focus, choose, preview, save. After saving fixes (or
            // with --placement-check) it runs by itself once the mechanism is built.
            stall::step("actions: placement check");
            // It also runs once by itself when a model has loaded.
            let auto = (self.snap_report.is_some() || self.args.placement_check || m.snap_on_load)
                && m.model.mech.is_some()
                && m.model.snap.is_none();
            if actions.snap_check || (auto && !m.model.snap_busy()) {
                m.snap_on_load = false;
                m.model.start_snap_check();
            }
            if m.model.snap_busy()
                && let (Ok(lib), Some(conn)) = (&self.lib, &m.model.conn)
            {
                let names = placement::part_names(&m.model.loaded.scene, conn, lib);
                if m.poll_snap(&mut g.renderer, &|p| names[p as usize].clone()) {
                    if let Some(before) = self.snap_report.take() {
                        self.message = Some(before.summary(m));
                    }
                    if let Some(row) = self.args.snap_focus.take() {
                        actions.snap_focus = Some(Some(row));
                    }
                }
            }
            if let Some(f) = actions.snap_focus {
                m.set_snap_focus(&mut g.renderer, f);
                if let Some((c, r)) = f.and_then(|i| m.model.snap_bounds(i)) {
                    self.camera.frame(c, r);
                    self.camera_touched = true;
                }
            }
            if let Some(after) = actions.snap_after {
                m.set_snap_after(&mut g.renderer, after);
            }
            // Model diff: meshes of the earlier version, focus, before/after, ghosting.
            m.poll_diff(&mut g.renderer);
            if let Some(f) = actions.diff_focus {
                m.set_diff_focus(&mut g.renderer, f);
                if let Some((c, r)) = f.and_then(|i| m.diff.as_ref()?.bounds(i, &m.model.loaded.scene)) {
                    self.camera.frame(c, r);
                    self.camera_touched = true;
                }
                self.applied_overlay = None;
            }
            if let Some(after) = actions.diff_after {
                m.set_diff_after(&mut g.renderer, after);
            }
            if let Some(ghost) = actions.diff_ghost {
                m.set_diff_ghost(&mut g.renderer, ghost);
            }
            if actions.diff_close {
                m.detach_diff(&mut g.renderer);
                self.diff_before = None;
                self.applied_overlay = None;
            }
            if let Some((i, choice)) = actions.snap_choose
                && let Some(c) = m.model.snap_choice.get_mut(i)
            {
                *c = choice;
            }
            if actions.snap_accept_all {
                m.model.accept_safe_snaps();
            }
            // Accepted fixes move the parts now (saving writes them); Undo puts the last back.
            let accepted = actions.snap_accept_all || matches!(actions.snap_choose, Some((_, view::SnapChoice::Accepted)));
            if (accepted || actions.snap_undo)
                && let Ok(lib) = &self.lib
            {
                let before = SnapBefore { undo: actions.snap_undo, ..SnapBefore::of(m) };
                let done = if actions.snap_undo {
                    Ok(m.undo_edit(&mut g.renderer, lib, &self.cache, &self.store))
                } else {
                    m.apply_snaps(&mut g.renderer, lib, &self.cache, &self.store)
                };
                match done {
                    Ok(true) => {
                        self.snap_report = Some(before);
                        self.applied_overlay = None;
                    }
                    Ok(false) => {}
                    Err(e) => self.message = Some(format!("Could not apply the fix: {e}")),
                }
            }
            if let (Some((rows, apart)), Ok(lib)) = (actions.auto_connected_apply.take(), &self.lib) {
                match m.apply_auto_connected(&mut g.renderer, lib, &self.cache, &self.store, &rows, apart) {
                    Ok(true) if apart => self.message = Some("Left apart: not connected for the simulation. Undo puts it back.".into()),
                    Ok(true) => self.message = Some("Moved into place. Undo puts it back.".into()),
                    Ok(false) => {}
                    Err(e) => self.message = Some(format!("Could not apply the fix: {e}")),
                }
            }
            if let Some(in_place) = actions.snap_save {
                snap_save = Some(in_place);
            }
            if let Some(note) = actions.connection_note.take() {
                m.connection_note = Some(note);
            }
            stall::step("actions: undo");
            // Drive mode undoes and redoes drives, never the model's edits.
            if (actions.undo || actions.redo) && self.drive_mode {
                let done = m.step_drive(&mut g.renderer, actions.undo);
                self.message = Some(
                    match (actions.undo, done) {
                        (true, true) => "Undo drive: back to the pose before the last drive.",
                        (false, true) => "Redo drive.",
                        (true, false) => "Nothing driven to undo. Leave Drive mode (D) to undo edits.",
                        (false, false) => "Nothing to redo in Drive mode.",
                    }
                    .into(),
                );
            } else if (actions.undo || actions.redo)
                && let Ok(lib) = &self.lib
            {
                let step = if actions.undo {
                    let label = m.model.editor.undo_label().map(|l| format!("Undo {l}"));
                    label.filter(|_| m.undo(&mut g.renderer, lib, &self.cache, &self.store))
                } else {
                    let label = m.model.editor.redo_label().map(|l| format!("Redo {l}"));
                    label.filter(|_| m.redo(&mut g.renderer, lib, &self.cache, &self.store))
                };
                // Nothing shows for this in the view, so it is said.
                if let Some(step) = step.filter(|_| m.hidden_edited) {
                    let show = self.settings.keys.label(keymap::Cmd::ShowHidden).map_or_else(String::new, |k| format!(" ({k} shows it)"));
                    self.message = Some(format!("{step} changed a hidden part{show}."));
                }
                self.applied_overlay = None;
            }
            // Find cams: the search runs on a worker; what it finds is saved as `CAM` lines (one
            // undo step), so the model measures only those from then on.
            if actions.find_cams {
                m.model.find_cams();
                self.message = Some("Looking for cams…".into());
            }
            // Find range: measured on a worker; what it finds is saved as the body's `LIMIT` line
            // (one undo step), each end named by the part it runs into.
            if let Some(b) = actions.find_range.take() {
                m.model.find_range(b);
                self.message = Some("Measuring how far it moves…".into());
            }
            m.model.poll_range();
            if let Some(found) = m.model.range_to_save.take()
                && let Some(c) = &m.model.conn
            {
                let name = |p: u32| match &self.lib {
                    Ok(lib) => short_label(lib, m_scene_name(m, p)),
                    Err(_) => m_scene_name(m, p).stem().to_string(),
                };
                let (ov, note) = limits_ui::with_found(c, &found, &name);
                self.message = Some(note);
                if let Some(ov) = ov {
                    actions.connections_set.get_or_insert(ov);
                    actions.connections_label.get_or_insert("Find range");
                }
            }
            if let Some(driver) = actions.cam_driver.take() {
                m.cam_driver = driver;
                m.cam_prompt = false;
            }
            // Make cam from the menu: each step is said, and the parts clicked next complete it.
            if let Some(driver) = actions.cam_prompt.take() {
                // Two parts selected: the one that pushes is worked out, and the cam made at once.
                let order = match (m.model.mech.as_deref(), m.model.conn.as_ref()) {
                    (Some(mech), Some(c)) => mechanism_ui::cam_order(mech, c, &driver),
                    _ => None,
                };
                (m.cam_driver, m.cam_prompt) = (driver, true);
                m.cam_seen.clone_from(&m.selection);
                self.message = Some(if m.cam_driver.is_empty() {
                    "Make cam: click the part that pushes (a lobe or crank, a ramp beside a track, a link of a chain). Esc cancels.".into()
                } else {
                    "Make cam: now click the part it pushes. Esc cancels.".into()
                });
                match order {
                    Some(mechanism_ui::CamOrder::Driver(d)) => {
                        m.cam_driver = d;
                        if let (Some(mech), Some(c)) = (m.model.mech.as_deref(), m.model.conn.as_ref()) {
                            let pick = mechanism_ui::cam_pick(m, mech, c, &|p| m_scene_name(m, p).stem().to_string());
                            self.message =
                                Some(if pick.overrides.is_some() { pick.note() } else { format!("Not a cam: {}.", pick.why.join("; ")) });
                            actions.connections_set = pick.overrides;
                        }
                        (m.cam_prompt, m.cam_driver) = (false, Vec::new());
                    }
                    Some(mechanism_ui::CamOrder::Either) => {
                        m.cam_driver = Vec::new();
                        self.message = Some(
                            "Make cam: either part could push the other. Click the one that pushes, then the part it pushes. Esc cancels."
                                .into(),
                        );
                    }
                    None => {}
                }
            }
            if std::mem::take(&mut actions.cam_cancel) && (m.cam_prompt || !m.cam_driver.is_empty()) {
                (m.cam_prompt, m.cam_driver) = (false, Vec::new());
                self.message = Some("Make cam cancelled.".into());
            }
            if m.cam_prompt && m.selection != m.cam_seen {
                m.cam_seen.clone_from(&m.selection);
                if m.selection.is_empty() {
                    // (A click on nothing: still waiting.)
                } else if m.cam_driver.is_empty() {
                    m.cam_driver = m.selection.iter().copied().collect();
                    self.message = Some("Make cam: now click the part it pushes. Esc cancels.".into());
                } else if let (Some(mech), Some(c)) = (m.model.mech.as_deref(), m.model.conn.as_ref()) {
                    let pick = mechanism_ui::cam_pick(m, mech, c, &|p| m_scene_name(m, p).stem().to_string());
                    if pick.overrides.is_some() {
                        self.message = Some(pick.note());
                        actions.connections_set = pick.overrides;
                        (m.cam_prompt, m.cam_driver) = (false, Vec::new());
                    } else if pick.followers {
                        self.message = Some(format!("Not a cam: {}. Click another part, or Esc.", pick.why.join("; ")));
                    }
                }
            }
            if let Some(note) = actions.cam_note.take() {
                self.message = Some(note);
            }
            // (An agent's search saves what it finds as its own step: `live_edit`.)
            if !self.live_waiting.iter().any(live_edit::Waiting::finds_cams)
                && let Some(found) = m.model.cams_to_save.take()
                && let Some(c) = &m.model.conn
            {
                let mut ov = c.overrides.clone();
                // A cam already saved or switched off is left as it is, whichever of its bodies'
                // parts name it: one removed or switched off stays away.
                let cl = &c.graph.cluster_of;
                let bodies = |(a, b): (u32, u32)| (cl.get(a as usize).copied(), cl.get(b as usize).copied());
                let new: Vec<(u32, u32)> = found
                    .into_iter()
                    .filter(|&p| {
                        let (x, y) = bodies(p);
                        !ov.cams.iter().chain(&ov.cams_off).any(|&q| bodies(q) == (x, y) || bodies(q) == (y, x))
                    })
                    .collect();
                self.message = Some(match new.len() {
                    0 => "No new cams found.".to_string(),
                    n => format!("Found {n} cam{}: saved in the model.", if n == 1 { "" } else { "s" }),
                });
                if !new.is_empty() {
                    ov.cams.extend(new);
                    actions.connections_set.get_or_insert(ov);
                }
            }
            // The Limits pane: the row clicked is drawn in the view until clicked again.
            if let Some(pick) = actions.limit_pick.take() {
                m.limit_focus = pick;
            }
            // The floor path tool: a changed path is a new override set (one undo step).
            if let Some(a) = actions.path.take()
                && let Some(ov) = path_draw::apply(m, &a)
            {
                actions.connections_set = Some(ov);
                actions.connections_label = Some("Floor path");
            }
            // Slides with the body nudged into its opening: moved through its linkage, the pose
            // kept and the slide set, one undo step. Where it can't get there, just the slide.
            if let Some(f) = actions.fit_slide.take()
                && let Ok(lib) = &self.lib
            {
                let mut moved = m.model.mech.as_deref().cloned();
                let gap = moved.as_mut().map_or(f64::INFINITY, |mech| mech.nudge(f.body, f.shift, f.along));
                match moved.filter(|_| gap < view::FIT_GAP) {
                    Some(mech) => {
                        m.model.mech = Some(mech.into());
                        match m.keep_pose_and_connections(&mut g.renderer, lib, &self.cache, &self.store, &f.fitted, "Fit into opening") {
                            Ok(_) => {
                                m.connection_note = Some(format!(
                                    "Fitted into its opening ({:.1} LDU) and set to slide. Ctrl+Z undoes it.",
                                    f.shift.length()
                                ));
                            }
                            Err(e) => self.message = Some(format!("Could not change the connection: {e}")),
                        }
                    }
                    None => actions.connections_set = Some(f.plain),
                }
            }
            // Connections list: a new override set applies at once (saving writes it).
            if let Ok(lib) = &self.lib {
                let done = match (actions.connections_set.take(), actions.connections_undo) {
                    (Some(ov), _) => {
                        // In Simulate the run stops: the mechanism rebuilds from the start pose.
                        if !m.build && m.model.playing {
                            m.model.playing = false;
                            m.connection_note = Some("Paused: the mechanism changed, so the run starts again from the start pose.".into());
                        }
                        let label = actions.connections_label.take().unwrap_or("Connections");
                        Some(m.set_connections_as(&mut g.renderer, lib, &self.cache, &self.store, &ov, label))
                    }
                    (None, true) => {
                        m.undo_edit(&mut g.renderer, lib, &self.cache, &self.store);
                        Some(Ok(Vec::new()))
                    }
                    _ => None,
                };
                match done {
                    Some(Ok(unsaved)) => {
                        self.applied_overlay = None;
                        if !unsaved.is_empty() {
                            m.connection_note = Some(unsaved_note(lib, m, &unsaved));
                        }
                    }
                    Some(Err(e)) => self.message = Some(format!("Could not change the connection: {e}")),
                    None => {}
                }
            }
            if let Some(after) = actions.problem_after {
                m.set_problem_after(after);
            }
            if let Some(f) = actions.focus {
                // A problem opens on Before: what is wrong first.
                if f != m.focus {
                    m.set_problem_after(false);
                }
                m.focus = f;
                // A collision: show the mechanism where it happened.
                if let Some(i) = f {
                    m.show_hit_pose(&mut g.renderer, i);
                }
                if let Some((c, r)) = f.and_then(|i| m.model.focus_bounds(i)) {
                    self.camera.frame(c, r);
                    self.camera_touched = true;
                }
            }
            if let Some(parts) = actions.xray_parts.take()
                && let Some(c) = m.model.conn.as_ref()
            {
                let insts: BTreeSet<usize> = parts.iter().filter_map(|&p| c.inst_of.get(p as usize)).map(|&i| i as usize).collect();
                let primary = insts.iter().next().copied();
                m.set_selection(&mut g.renderer, insts, primary);
                g.renderer.settings.xray = true;
                if let Some((c, r)) = m.model.parts_bounds(&parts) {
                    self.camera.frame(c, r);
                    self.camera_touched = true;
                }
            }
            if let Some((a, b)) = actions.ignore_collision {
                m.model.ignore_hit(a, b);
                if let Ok(lib) = &self.lib {
                    refresh_named_problems(m, lib);
                }
            }
            if actions.drive_anyway
                && let Some(mech) = m.model.mech.as_mut()
            {
                mech.force = true;
                mech.rebuild_islands();
                if let Ok(lib) = &self.lib {
                    refresh_named_problems(m, lib);
                }
            }
            if let (Some(turns), Ok(lib)) = (actions.mesh_turns.take(), &self.lib) {
                let n = turns.len();
                self.message = Some(match m.turn_parts(&mut g.renderer, lib, &self.cache, &self.store, &turns) {
                    Ok(()) if n == 1 => "Turned the gear so the teeth interleave.".into(),
                    Ok(()) => format!("Turned {n} gears so the teeth interleave."),
                    Err(e) => format!("Could not turn the gear: {e}"),
                });
                self.applied_overlay = None;
            }
            if std::mem::take(&mut actions.off_dead_point)
                && let Ok(lib) = &self.lib
            {
                self.message = Some(match m.off_dead_point(&mut g.renderer) {
                    Some((deg, part)) => format!(
                        "Turned {} {deg:+.1}° off the dead point: it runs from there (Keep this pose saves it).",
                        short_label(lib, m_scene_name(m, part as u32))
                    ),
                    None => "No pose within 30° of here gets past the dead point: check the bar lengths and pins.".into(),
                });
                refresh_named_problems(m, lib);
                self.applied_overlay = None;
            }
            if actions.drive_on && m.model.mech.as_deref().is_some_and(|mech| !mech.drivers.is_empty()) {
                m.model.playing = true;
            }
            // The Connections view sees through the model: the selected bodies solid, the rest
            // see-through. Leaving it gives X-ray back as it was.
            match (m.links.is_some(), self.links_xray) {
                (true, None) => {
                    self.links_xray = Some(g.renderer.settings.xray);
                    g.renderer.settings.xray = true;
                }
                (false, Some(was)) => {
                    g.renderer.settings.xray = was;
                    self.links_xray = None;
                }
                _ => {}
            }
            stall::step("actions: view");
            m.apply_view(&mut g.renderer);
            m.update_ground(&mut g.renderer);
            if m.take_instances_rebuilt() {
                self.applied_overlay = None;
            }
        }
        // Overlays are drawn in the rest pose, so they are hidden while the mechanism is posed.
        stall::step("actions: overlays");
        let posed = self.model.as_ref().is_some_and(|m| m.model.posed());
        let mut mode = self.overlay.for_mode(self.model.as_ref().is_none_or(|m| m.build));
        // The Connections view shows the bodies it links: each in its own colour, the frame grey.
        if self.model.as_ref().is_some_and(|m| m.links.is_some()) {
            mode.clusters = true;
        }
        let shown =
            if posed { conn_view::OverlayOptions { clusters: mode.clusters, settings: mode.settings, ..Default::default() } } else { mode };
        if let Some(m) = &mut self.model {
            m.show_snap_targets = shown.snap_targets;
        }
        // The Connections view colours its bodies its own way (`body_links::colours`).
        let want =
            (shown, self.model.as_ref().is_some_and(|m| m.model.conn.is_some()), self.model.as_ref().is_some_and(|m| m.links.is_some()));
        // Slip clutches slipping now are tinted: their colours come back with the overlays'.
        let slipping: Vec<usize> = self.model.as_ref().map_or_else(Vec::new, |m| {
            let Some(c) = &m.model.conn else { return Vec::new() };
            m.model.clutches().into_iter().filter(|&(_, s)| s).map(|(p, _)| c.inst_of[p as usize] as usize).collect()
        });
        if slipping != self.slip_tinted && !self.slip_tinted.is_empty() {
            self.applied_overlay = None;
        }
        // Tubes tinted by their pressure while the model has air; their colours come back with
        // the overlays when it hasn't.
        let air_tints = self.model.as_ref().filter(|m| !m.editing() || m.model.posed()).map_or_else(Vec::new, air_view::tube_tints);
        if air_tints.is_empty() && !self.air_tinted.is_empty() {
            self.applied_overlay = None;
        }
        let mut tint = slipping != self.slip_tinted;
        if self.applied_overlay != Some(want)
            && let Some(m) = &self.model
        {
            m.apply_overlays(&mut g.renderer, shown);
            self.applied_overlay = Some(want);
            tint = true;
        }
        if tint {
            for &i in &slipping {
                g.renderer.set_instance_colors(i, kb_sim::model::pack([255, 140, 30, 255]), kb_sim::model::pack([120, 50, 0, 255]));
            }
            self.slip_tinted = slipping;
        }
        for &(i, c, e) in &air_tints {
            g.renderer.set_instance_colors(i, c, e);
        }
        self.air_tinted = air_tints.iter().map(|t| t.0).collect();
        // Range-of-motion fans follow the moving parents, so they are rebuilt every frame.
        if let Some(m) = &mut self.model {
            if self.overlay.motion {
                m.model.start_motion();
                m.model.poll_motion();
            }
            if self.overlay.motion || self.motion_shown {
                m.apply_motion(&mut g.renderer, self.overlay.motion);
                self.motion_shown = self.overlay.motion;
            }
        }
        // Edit connections: what is under the pointer, read back a frame or two later.
        self.link_hover_wanted = matches!(actions.link_hover, Some(Some(_)));
        self.connect_hover_wanted = actions.connect_hover.is_some();
        if let Some((x, y)) = actions.connect_hover {
            g.renderer.request_hover_pick(x, y);
        }
        match actions.link_hover {
            Some(Some((x, y))) => g.renderer.request_hover_pick(x, y),
            _ => {
                if let Some(m) = self.model.as_mut().filter(|m| !m.link_hover_pinned) {
                    m.set_link_hover(&mut g.renderer, None);
                }
            }
        }
        if let Some((x, y)) = actions.pick {
            g.renderer.request_pick(x, y);
        }
        // Each colour's finish, for the plain view's matte rubber as well as the Rendered view.
        if !g.renderer.has_finishes()
            && let Ok(lib) = &self.lib
        {
            g.renderer.set_finishes(rendered::finishes(lib));
        }
        // The Rendered view's map, read the first time it is wanted and when it changes.
        if g.renderer.settings.rendered && self.world_set.as_ref() != Some(&self.settings.world) {
            g.renderer.set_world(rendered::world(&self.settings.world));
            if let Ok(lib) = &self.lib {
                g.renderer.set_finishes(rendered::finishes(lib));
            }
            self.world_set = Some(self.settings.world.clone());
        }

        // A Fast render draws a picture a frame, so the app stays usable.
        if let Some(mut draw) = self.render_job.as_mut().and_then(|j| j.fast.take()) {
            if !g.renderer.has_world() || self.world_set.is_none() {
                g.renderer.set_world(rendered::world(&self.settings.world));
                if let Ok(lib) = &self.lib {
                    g.renderer.set_finishes(rendered::finishes(lib));
                }
                self.world_set = Some(self.settings.world.clone());
            }
            let more = draw.step(&mut g.renderer, &g.device, &g.queue, g.config.format);
            if more && let Some(j) = &mut self.render_job {
                j.fast = Some(draw);
            }
        }
        if self.render_job.as_ref().is_some_and(render::RenderJob::running) {
            g.window.request_redraw();
        }
        // A part relaxing settles on while Relax is held, and is written the frame it is let go.
        if self.model.as_ref().is_some_and(|m| m.relaxing.is_some() || m.relax_frames > 0) {
            g.window.request_redraw();
        }
        // The update check and its download answer from a worker.
        if self.updates.busy() {
            g.window.request_redraw();
        }
        match self.ffmpeg_install.as_ref().map(ffmpeg_install::Install::stage) {
            Some(ffmpeg_install::Stage::Done) => {
                self.ffmpeg = fast::find_ffmpeg(self.settings.render.ffmpeg.as_deref());
                self.ffmpeg_install = None;
            }
            Some(ffmpeg_install::Stage::Downloading(_) | ffmpeg_install::Stage::Unpacking) => g.window.request_redraw(),
            _ => {}
        }

        // Textures go up before the frame is acquired: a frame skipped while the surface is not
        // ready must not lose them (egui sends the font atlas once).
        for (id, deltas) in &full.textures_delta.set {
            for delta in deltas {
                g.egui_renderer.update_texture(&g.device, &g.queue, *id, delta);
            }
        }
        let freed = std::mem::take(&mut full.textures_delta.free);
        full.textures_delta.clear();
        stall::step("render: acquire");
        let frame = match g.surface.get_current_texture() {
            wgpu::CurrentSurfaceTexture::Success(f) | wgpu::CurrentSurfaceTexture::Suboptimal(f) => {
                // Frames skipped while the surface wasn't ready: nothing showed meanwhile.
                if let Some((since, n, kind)) = self.skipped.take()
                    && since.elapsed() > Duration::from_millis(200)
                {
                    stall::note(&format!("Nothing shown for {} ms: {n} frames skipped, the surface {kind}", since.elapsed().as_millis()));
                }
                f
            }
            skipped => {
                let kind = format!("{skipped:?}");
                let kind = kind.split(['(', ' ']).next().unwrap_or_default().to_string();
                match &mut self.skipped {
                    Some((_, n, _)) => *n += 1,
                    None => self.skipped = Some((Instant::now(), 1, kind)),
                }
                if matches!(skipped, wgpu::CurrentSurfaceTexture::Outdated | wgpu::CurrentSurfaceTexture::Lost) {
                    g.surface.configure(&g.device, &g.config);
                }
                freed.iter().for_each(|id| g.egui_renderer.free_texture(id));
                stall::frame_done();
                return;
            }
        };
        stall::step("render: draw");
        let view = frame.texture.create_view(&Default::default());
        let mut enc = g.device.create_command_encoder(&Default::default());
        let size = (g.config.width, g.config.height);
        let full_vp = Viewport { x: 0.0, y: 0.0, w: size.0 as f32, h: size.1 as f32 };
        // The Parts workspace draws its one part with its own renderer; else the model.
        let part_view = self.part_view.as_mut().filter(|_| self.parts_mode);
        // On the window: on its first frame egui lays the UI out on a default screen far larger
        // than the window (it doesn't know the size yet), and wgpu refuses a viewport past it.
        let on_surface = |v: Option<Viewport>| v.map_or(full_vp, |v| fit_viewport(v, size));
        match part_view {
            Some(pv) => pv.renderer.render(&mut enc, &view, size, on_surface(actions.part_ed.viewport), &self.part_editor.camera),
            None => g.renderer.render(&mut enc, &view, size, on_surface(actions.viewport), &self.camera),
        }

        let screen = egui_wgpu::ScreenDescriptor { size_in_pixels: [size.0, size.1], pixels_per_point: full.pixels_per_point };
        let extra = g.egui_renderer.update_buffers(&g.device, &g.queue, &mut enc, &tris, &screen);
        {
            let mut rp = enc
                .begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("egui"),
                    color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                        view: &view,
                        depth_slice: None,
                        resolve_target: None,
                        ops: wgpu::Operations { load: wgpu::LoadOp::Load, store: wgpu::StoreOp::Store },
                    })],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                    multiview_mask: None,
                })
                .forget_lifetime();
            g.egui_renderer.render(&mut rp, &tris, &screen);
        }
        for id in &freed {
            g.egui_renderer.free_texture(id);
        }
        // --ui-screenshot: capture the finished frame (scene + UI) once loading is done.
        // With --play-balls the capture waits for the ball run to reach --sim-time (default 8 s).
        // With `pick` it captures the pick banner instead.
        let balls_due = self.args.play_balls.is_none()
            || self
                .model
                .as_ref()
                .and_then(|m| m.model.pour.as_ref())
                .is_some_and(|p| p.draft.is_some() || self.args.play_balls.as_ref().is_some_and(|mode| mode.contains("pick")))
            // The run started and has ended (Freeze model, Stop and clear).
            || (self.ball_ui_started
                && self.model.as_ref().is_some_and(|m| m.model.balls.is_none() && m.model.ball_prep.is_none() && m.model.pour.is_none()))
            || self.model.as_ref().and_then(|m| m.model.balls.as_ref()).is_some_and(|r| {
                r.error.is_some()
                    || r.frame.as_ref().is_some_and(|f| f.t >= if self.args.sim_time > 0.0 { self.args.sim_time } else { 8.0 })
            });
        let ready = ((self.model.as_ref().is_some_and(ModelView::all_ready) && balls_due)
            || (self.args.model.is_none() && !self.args.new_model && self.args.recover.is_none() && self.settle_frames < u32::MAX))
            && self.ui_queue.is_empty()
            && self.ui_last.is_none()
            && self.ui_wait.is_none()
            && !self.tour.as_ref().is_some_and(tour::Tour::showing)
            && !self.render_job.as_ref().is_some_and(render::RenderJob::running)
            && !self.ffmpeg_install.as_ref().is_some_and(ffmpeg_install::Install::running)
            && !self.library_ui.opening()
            && self.library_ui.ready.is_none();
        if ready {
            self.settle_frames += 1;
        }
        let capture =
            self.args.ui_screenshot.is_some() && self.settle_frames == 120 && g.config.usage.contains(wgpu::TextureUsages::COPY_SRC);
        let readback = capture.then(|| {
            let (w, h) = size;
            let row = (w * 4).div_ceil(256) * 256;
            let buf = g.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("ui screenshot"),
                size: u64::from(row * h),
                usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            enc.copy_texture_to_buffer(
                wgpu::TexelCopyTextureInfo {
                    texture: &frame.texture,
                    mip_level: 0,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                wgpu::TexelCopyBufferInfo {
                    buffer: &buf,
                    layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: Some(h) },
                },
                wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
            );
            (buf, row)
        });
        if let (Some(rec), Some(vp)) = (&mut self.recorder, actions.viewport) {
            rec.copy(&g.device, &mut enc, &frame.texture, vp);
        }
        g.queue.submit(extra.into_iter().chain([enc.finish()]));
        // A still view in Rendered mode keeps cleaning up until its passes are done.
        if g.renderer.refining() {
            g.window.request_redraw();
        }
        if let Some(rec) = &mut self.recorder {
            let bgra = matches!(g.config.format, wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Bgra8UnormSrgb);
            rec.collect(&g.device, bgra);
            let done = rec.recording() && self.ui_queue.is_empty() && self.ui_last.is_none() && !rec.waiting();
            if rec.due(done) {
                self.exit_code = Some(match rec.save() {
                    Ok(p) => {
                        println!("saved {}", p.display());
                        0
                    }
                    Err(e) => {
                        eprintln!("clip {}: {e}", rec.spec.id);
                        1
                    }
                });
                event_loop.exit();
            }
        }
        if let (Some((buf, row)), Some(out)) = (readback, &self.args.ui_screenshot) {
            let bgra = matches!(g.config.format, wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Bgra8UnormSrgb);
            match headless::save_png(&g.device, &buf, row, size, bgra, out) {
                Ok(()) => println!("saved {}", out.display()),
                Err(e) => eprintln!("ui screenshot failed: {e}"),
            }
            self.exit_code = Some(0);
            event_loop.exit();
        }
        stall::step("render: present");
        g.window.pre_present_notify();
        g.queue.present(frame);
        stall::step("frame: after");
        match self.part_view.as_mut().filter(|_| self.parts_mode) {
            Some(pv) => pv.renderer.after_submit(),
            None => g.renderer.after_submit(),
        }

        if actions.tab_discard && self.confirm_tab {
            self.discard_tab();
        }
        if actions.new_model {
            self.new_model();
        }
        match actions.recover.take() {
            Some(RecoverChoice::Recover) => {
                let (dir, _) = self.recover.remove(0);
                self.recover(dir);
            }
            Some(RecoverChoice::Discard) => {
                let (dir, _) = self.recover.remove(0);
                let _ = std::fs::remove_dir_all(dir);
            }
            Some(RecoverChoice::Later) => self.recover.clear(),
            None => {}
        }
        if actions.save || actions.save_as {
            self.save_model(actions.save_as, false);
        } else if actions.save_example {
            self.save_example();
        }
        stall::step("frame: autosave");
        self.poll_save(Duration::ZERO);
        self.tick_autosave();
        stall::step("frame: after");
        if let Some(path) = actions.open_dialog.then(|| pick_file(self.gfx.as_ref().map(|g| &*g.window))).flatten() {
            self.open(path);
        }
        let append = actions.append_path.take().or_else(|| {
            actions.append_dialog.then(|| {
                stall::step(stall::DIALOG);
                let picked =
                    file_dialog(self.gfx.as_ref().map(|g| &*g.window)).add_filter("LDraw model", &["ldr", "mpd", "dat", "l3b"]).pick_file();
                stall::step("frame: after");
                picked
            })?
        });
        if let (Some(path), Some(m), Some(g), Ok(lib)) = (append, &mut self.model, &mut self.gfx, &self.lib) {
            let name = path.file_name().map_or_else(|| path.display().to_string(), |n| n.to_string_lossy().into_owned());
            self.message = Some(match m.append_model(&mut g.renderer, lib, &self.cache, &self.store, &path) {
                Ok(n) => format!("Appended {name}: {n} part{} where it was built, selected (G moves them).", if n == 1 { "" } else { "s" }),
                Err(e) => format!("Could not append {name}: {e}"),
            });
            self.applied_overlay = None;
        }
        if let Some(path) = actions.open_recent.take() {
            self.open(path);
        }
        if actions.new_tutorial {
            self.new_tutorial = Some(String::new());
        }
        if let Some(id) = actions.make_tutorial.take() {
            self.make_tutorial(&id);
        }
        if let Some(id) = actions.edit_tutorial.take() {
            self.edit_tutorial(&id);
        }
        // The Tutorial editor's start model, opened again (its steps are played from there).
        if let Some(p) = actions.tutor_reopen.take() {
            self.open_afresh(p);
        }
        // `--tutorial` is taken here, not where the frame begins: one that is not shown stops before.
        let asked = if self.lib.is_ok() { self.args.tutorial.take() } else { None };
        if let Some(id) = actions.start_tutorial.take().or(asked) {
            self.start_tutorial(&id, false);
        }
        // Run as tour: the working copy's edits are the editor's, so it opens without asking.
        if let Some(id) = actions.tutor_tour.take() {
            self.start_tutorial(&id, true);
        }
        if let Some(src) = actions.open_example.take() {
            match self.working_copy(&src) {
                Ok(path) => self.open(path),
                Err(e) => self.message = Some(format!("Could not open the example: {e}")),
            }
        }
        // Last of the file actions, once this frame's save is under way.
        if let Some(id) = actions.tab_show.take() {
            self.show_tab(id);
        }
        if actions.tab_step != 0 {
            self.step_tab(actions.tab_step);
        }
        if actions.tab_print {
            for t in self.tab_list() {
                println!("tab: {}{}{}", t.name, if t.unsaved { " (unsaved)" } else { "" }, if t.front { " (front)" } else { "" });
            }
        }
        if let Some(id) = actions.tab_close.take().or_else(|| actions.tab_close_front.then(|| self.front_tab())) {
            self.close_tab(id);
        }
        if actions.report_problem {
            self.problems.open();
        }
        if actions.check_updates {
            self.updates.check_now();
        }
        if actions.about {
            self.splash = Some(splash::Splash::about(self.settings.splash));
        }
        if actions.clear_recent {
            self.settings.recent.clear();
            let _ = self.settings.save();
        }
        if actions.export_clean {
            self.export_clean();
        }
        if let Some(path) = actions.compare_dialog.then(|| pick_file(self.gfx.as_ref().map(|g| &*g.window))).flatten() {
            self.compare(path);
        }
        if actions.open_settings {
            self.settings_draft = Some(self.settings.clone());
            settings_ui::opened(&self.egui, None);
            self.library_ui.forget_checks();
            self.library_ui.error = None;
        }
        if let Some((which, zip)) = actions.library.browse.take() {
            self.pick_library(which, zip);
        }
        if let Some(zip) = actions.library.add_extra.take() {
            self.add_extra_parts(zip);
        }
        if let Some(path) = actions.library.added_extra.take() {
            self.keep_extra_parts(path);
        }
        if let Some(path) = actions.add_studio_parts.take() {
            self.add_studio_parts(path);
        }
        if let (Some(i), Some(draft)) = (actions.library.remove_extra.take(), &mut self.settings_draft)
            && i < draft.library.extra.len()
        {
            draft.library.extra.remove(i);
        }
        if let Some(which) = actions.library.download.take() {
            self.library_ui.start_download(which);
        }
        if actions.library.cancel {
            self.library_ui.download = None;
        }
        if actions.open_render {
            self.render_open = true;
            self.cycles = render::find_cycles(&self.settings.render);
            self.ffmpeg = fast::find_ffmpeg(self.settings.render.ffmpeg.as_deref());
        }
        if actions.install_ffmpeg {
            self.render_action(render::RenderAction::InstallFfmpeg);
        }
        if actions.cancel_ffmpeg {
            self.render_action(render::RenderAction::CancelInstall);
        }
        if let Some((kind, out)) = actions.render_to.take() {
            let r = &mut self.settings.render;
            r.engine = render::Engine::Fast;
            r.output = match kind.as_str() {
                "video" => render::Output::Video,
                "seq" | "balls" | "now" => render::Output::Sequence,
                _ => render::Output::Still,
            };
            r.seconds = if kind == "balls" { 8.0 } else { 2.0 };
            r.balls = kind == "balls";
            r.motion = if kind == "now" { render::Motion::AsNow } else { render::Motion::Timeline };
            self.ffmpeg = fast::find_ffmpeg(self.settings.render.ffmpeg.as_deref());
            self.render_to(out);
        }
        if let Some(a) = render_act {
            self.render_action(a);
        }
        if actions.save_settings
            && let Some(new) = self.settings_draft.take()
        {
            // A new library opens first: only then does anything change.
            if new.library != self.settings.library && self.args.library.is_none() {
                self.library_ui.open(new.library.clone(), true);
                self.settings_draft = Some(new);
            } else {
                self.apply_settings(new);
            }
        }
        if let Some(in_place) = snap_save {
            self.save_snaps(in_place, false);
        }
        if actions.save_now {
            let t = Instant::now();
            self.save_model(false, true);
            println!("save: {:.0} ms: {}", t.elapsed().as_secs_f64() * 1e3, self.message.as_deref().unwrap_or_default());
        }
        if actions.save_confirmed
            && let Some((kind, _)) = self.confirm_save.take()
        {
            match kind {
                SaveKind::Fixes => self.save_snaps(true, true),
                SaveKind::Model => self.save_model(false, true),
            }
        }
        if actions.frame_all
            && let Some(m) = &self.model
        {
            let (c, r) = m.model.bounds();
            self.camera.frame(c, r);
        }
        if let Some(a) = actions.follow.take() {
            self.follow_act(a);
        }
        stall::frame_done();
    }

    /// Saves changed settings and applies them (a changed diff setting compares again).
    fn render_action(&mut self, a: render::RenderAction) {
        use render::RenderAction as A;
        match a {
            A::Start => self.start_render(),
            A::Cancel => {
                if let Some(j) = &self.render_job {
                    j.cancel();
                }
            }
            A::Dismiss => self.render_job = None,
            A::FindCycles => self.cycles = render::find_cycles(&self.settings.render),
            A::ChooseBlender => {
                let exe = if cfg!(windows) { &["exe"][..] } else { &[][..] };
                let mut dialog = file_dialog(self.gfx.as_ref().map(|g| &*g.window)).set_title("Choose Blender");
                if !exe.is_empty() {
                    dialog = dialog.add_filter("Blender", exe);
                }
                stall::step(stall::DIALOG);
                let picked = dialog.pick_file();
                stall::step("frame: after");
                if let Some(p) = picked {
                    self.settings.render.blender = Some(p);
                    self.cycles = render::find_cycles(&self.settings.render);
                    if let Err(e) = self.settings.save() {
                        self.message = Some(format!("Could not save the settings: {e}"));
                    }
                }
            }
            A::InstallFfmpeg => {
                self.ffmpeg_install = ffmpeg_install::BUILD.map(|b| ffmpeg_install::Install::start(b, cache_dir().join("ffmpeg")))
            }
            A::CancelInstall => {
                if let Some(i) = &self.ffmpeg_install {
                    i.cancel();
                }
            }
            A::ChooseFfmpeg => {
                stall::step(stall::DIALOG);
                let picked = file_dialog(self.gfx.as_ref().map(|g| &*g.window)).set_title("Choose FFmpeg").pick_file();
                stall::step("frame: after");
                if let Some(p) = picked {
                    self.settings.render.ffmpeg = Some(p);
                    self.ffmpeg = fast::find_ffmpeg(self.settings.render.ffmpeg.as_deref());
                    if let Err(e) = self.settings.save() {
                        self.message = Some(format!("Could not save the settings: {e}"));
                    }
                }
            }
            A::Open | A::ShowInFolder => {
                if let Some(j) = &self.render_job {
                    render::reveal(&j.out, a == A::Open);
                }
            }
        }
    }

    /// Asks where to save, then exports the model as it is now and renders it in the background.
    fn start_render(&mut self) {
        let Some(m) = &self.model else { return };
        let p = self.settings.render.clone();
        let stem = if m.model.untitled {
            "render".to_string()
        } else {
            m.model.loaded.path.file_stem().map_or("render".into(), |s| s.to_string_lossy().into_owned())
        };
        let mut dialog = file_dialog(self.gfx.as_ref().map(|g| &*g.window)).set_file_name(format!("{stem}.{}", p.extension()));
        dialog = match p.output {
            render::Output::Still => dialog.add_filter("PNG image", &["png"]),
            render::Output::Video => dialog.add_filter("MP4 video", &["mp4"]),
            // The frames are named after it: model_0000.png, model_0001.png, …
            render::Output::Sequence => dialog.set_title("Name the frames (numbered after it)").add_filter("PNG images", &["png"]),
        };
        if !m.model.untitled
            && let Some(dir) = m.model.loaded.path.parent()
        {
            dialog = dialog.set_directory(dir);
        }
        stall::step(stall::DIALOG);
        let out = dialog.save_file();
        stall::step("frame: after");
        if let Some(out) = out {
            self.render_to(out);
        }
    }

    /// Exports the model as it is now and renders it to `out` in the background.
    fn render_to(&mut self, out: PathBuf) {
        let p = self.settings.render.clone();
        if let Err(e) = self.settings.save() {
            self.message = Some(format!("Could not save the settings: {e}"));
        }
        self.render_with(p, out);
    }

    /// Renders the model as it is now to `out`, with these choices, in the background.
    fn render_with(&mut self, p: render::RenderPrefs, out: PathBuf) {
        let (Some(m), Ok(lib)) = (&mut self.model, &self.lib) else { return };
        let moving = p.animated() && p.motion != render::Motion::Still;
        let mut job = export::ExportJob::from_model(&m.model, if moving { p.seconds } else { 0.0 }, f64::from(p.fps));
        if moving && p.motion == render::Motion::Timeline {
            job.play_timeline(&m.model.timeline);
        }
        let mut camera = render::framed(self.camera, self.view_aspect, &p);
        if p.engine == render::Engine::Fast {
            if let Some((yaw, pitch)) = p.camera.yaw_pitch() {
                (camera.yaw, camera.pitch) = (yaw, pitch);
            }
            m.model.ensure_piece_meshes(lib);
            job.follow_flex(&m.model);
            let base = m.renderer_instances();
            let timeline = (p.motion == render::Motion::Timeline).then(|| m.model.timeline.clone());
            let recording = ball_run::Recording {
                looped: self.ball_ui.looped,
                feed: self.ball_ui.feed,
                count: self.ball_ui.count,
                timeline,
                lead: 0.0,
                frames: p.frames() as usize,
                fps: f64::from(p.fps),
            };
            let balls = if moving && p.balls {
                self.gfx.as_mut().and_then(|g| m.ball_clip(&mut g.renderer, lib, &self.cache, &self.store)).map(|clip| (clip, recording))
            } else {
                None
            };
            self.render_job = Some(render::RenderJob::start_fast(job, &p, camera, base, self.ffmpeg.clone(), balls, lib.clone(), out));
        } else if let Some(cycles) = self.cycles.clone() {
            if moving && p.balls && m.can_run_balls() {
                let b = kb_sim::BallArgs {
                    looped: self.ball_ui.looped,
                    feed: self.ball_ui.feed,
                    count: self.ball_ui.count,
                    lead: 0.0,
                    physics: m.model.ball_physics,
                };
                if let Some(spec) = export::BallRunSpec::new(&m.model, lib, &self.cache, &self.store, b) {
                    job.run_balls(spec);
                }
            }
            self.render_job =
                Some(render::RenderJob::start(job, &p, camera, cycles, self.ffmpeg.clone(), out, lib.clone(), self.cache.clone()));
        }
    }

    fn apply_settings(&mut self, mut new: settings::Settings) {
        // The View menu's choices and the recent models are not the draft's to change: they
        // apply at once (Appearance too), and may have moved on meanwhile.
        new.keep_live(&self.settings);
        if new == self.settings {
            return;
        }
        if let Err(e) = new.save() {
            self.message = Some(format!("Could not save the settings: {e}"));
        }
        let rediff = new.diff != self.settings.diff;
        let reload = new.ldcad_shadow != self.settings.ldcad_shadow;
        self.settings = new;
        self.set_live(self.args.allow_agents || (self.settings.agents && !self.scripted()));
        if reload {
            self.reload_part_data();
        }
        if rediff {
            self.compare_parked();
            if let Some(before) = self.diff_before.clone() {
                self.compare(before);
            }
        }
    }

    /// Picks a folder or zip for one half of the library, into the Settings dialog.
    fn pick_library(&mut self, which: library_download::Which, zip: bool) {
        let Some(draft) = &mut self.settings_draft else { return };
        let path = which.get(&mut draft.library);
        let mut d = file_dialog(self.gfx.as_ref().map(|g| &*g.window)).set_title(which.title());
        if let Some(dir) = path.as_deref().and_then(|p| if p.is_dir() { Some(p) } else { p.parent() }) {
            d = d.set_directory(dir);
        }
        stall::step(stall::DIALOG);
        let picked = if zip { d.add_filter("Zip", &["zip"]).pick_file() } else { d.pick_folder() };
        stall::step("frame: after");
        if picked.is_some() {
            *path = picked;
        }
    }

    /// Picks a folder or zip of extra parts, into the Settings dialog.
    fn add_extra_parts(&mut self, zip: bool) {
        let Some(draft) = &self.settings_draft else { return };
        let mut d = file_dialog(self.gfx.as_ref().map(|g| &*g.window)).set_title("Extra parts");
        if let Some(dir) = draft.library.extra.last().and_then(|p| p.parent()) {
            d = d.set_directory(dir);
        }
        stall::step(stall::DIALOG);
        let picked = if zip { d.add_filter("Zip", &["zip"]).pick_file() } else { d.pick_folder() };
        stall::step("frame: after");
        if let Some(p) = picked {
            self.keep_extra_parts(p);
        }
    }

    /// Adds a folder or zip of extra parts to the Settings dialog, once.
    fn keep_extra_parts(&mut self, path: PathBuf) {
        let Some(draft) = &mut self.settings_draft else { return };
        if !draft.library.extra.iter().any(|e| settings::same_file(e, &path)) {
            draft.library.extra.push(path);
        }
    }

    /// Adds BrickLink Studio's parts folder to the library as extra parts (Checks' offer for a
    /// model with parts only Studio has): the library opens again with it, then the model.
    fn add_studio_parts(&mut self, path: PathBuf) {
        if self.args.library.is_some() {
            self.message = Some("Nothing to add to: this run uses --library. Add the folder under Settings, Parts library.".into());
            return;
        }
        let mut choice = self.settings.library.clone();
        if !choice.extra.iter().any(|e| settings::same_file(e, &path)) {
            choice.extra.push(path);
        }
        self.library_ui.open(choice, false);
        self.message = Some("Adding BrickLink Studio's parts: the model opens again once the library has read them.".into());
    }

    /// Follows a download and a library opening on their workers, and puts a library that has
    /// opened into use. While a model has unsaved changes it waits, as using it means opening the
    /// models again.
    fn pump_library(&mut self) {
        if self.splash.is_none() && self.model.is_some() && self.library_warning.is_some() {
            self.message = self.library_warning.take();
        }
        if let Some((which, path)) = self.library_ui.finished_download() {
            let mut choice = self.settings.library.clone();
            *which.get(&mut choice) = Some(path);
            if self.args.library.is_some() {
                self.keep_library(choice);
                self.message = Some("Downloaded: it applies from the next start, as this run uses --library.".into());
            } else {
                self.library_ui.open(choice, false);
            }
        }
        let unsaved = !self.unsaved_models().is_empty();
        if let Some((choice, saving, result)) = self.library_ui.finished_opening() {
            match result {
                Ok(lib) => {
                    if !saving {
                        self.keep_library(choice);
                    } else if let Some(new) = self.settings_draft.take() {
                        self.apply_settings(new);
                    } else {
                        return; // Cancelled meanwhile: the dialog's choice went with it.
                    }
                    self.library_ui.ready = Some(lib);
                    if unsaved {
                        self.message = Some("The new library is ready: it takes over once the changes in every tab are saved.".into());
                    }
                }
                Err(e) => {
                    if self.settings_draft.is_none() {
                        self.message = Some(format!("Kept the library in use: {e}"));
                    }
                    self.library_ui.error = Some(e);
                }
            }
        }
        if !unsaved
            && self.saving.is_none()
            && let Some(lib) = self.library_ui.ready.take()
        {
            self.use_library(lib);
        }
    }

    /// Saves a change of library made outside the dialog (which keeps its other edits).
    fn keep_library(&mut self, choice: kb_ldraw::LibraryChoice) {
        if let Some(d) = &mut self.settings_draft {
            d.library = choice.clone();
        }
        self.settings.library = choice;
        self.library_ui.forget_checks();
        if let Err(e) = self.settings.save() {
            self.message = Some(format!("Could not save the settings: {e}"));
        }
    }

    /// Puts an opened library into use, all at once: everything worked out from the old one goes
    /// and the open model opens again, where it was. With no library before, the model opens now.
    fn use_library(&mut self, lib: Arc<Library>) {
        let reopen = match &self.model {
            Some(m) if m.model.untitled => None,
            Some(m) => Some(m.model.loaded.path.clone()),
            None => self.opening.clone(),
        };
        let build = self.model.as_ref().map(|m| m.build);
        let before = self.diff_before.take();
        self.lib = Ok(lib);
        self.cache = Arc::new(MeshCache::new(Some(&cache_dir())));
        self.thumbs = None;
        self.palette.library_changed();
        self.part_editor.view_stale = true;
        self.world_set = None;
        self.library_ui.forget_checks();
        match reopen {
            Some(path) => {
                self.open_now(path);
                self.reopen_view = build;
                self.diff_before = before;
            }
            None => self.new_here(),
        }
        self.reload_parked();
        self.message = Some("The parts library changed.".into());
    }

    /// Reads the part data again (LDCad's library switched or downloaded) and finds the open
    /// model's connections anew.
    fn reload_part_data(&mut self) {
        self.store = Arc::new(load_app_store(&self.settings));
        if let (Some(m), Ok(lib)) = (&mut self.model, &self.lib) {
            m.model.part_data_changed(lib, &self.cache, &self.store);
        }
        self.part_data_for_parked();
        self.part_editor.view_stale = true;
    }

    /// Compares the opened model with an earlier version of it (`before`), drawn alongside.
    fn compare(&mut self, before: PathBuf) {
        let (Some(g), Ok(lib), Some(m)) = (&mut self.gfx, &self.lib, &mut self.model) else { return };
        match loader::load_scene(lib, &self.store, &before) {
            Ok(a) => {
                m.attach_diff(&mut g.renderer, lib, &self.cache, a, &self.settings.diff.options());
                self.diff_before = Some(before);
                self.applied_overlay = None;
            }
            Err(e) => self.message = Some(format!("Could not compare: {e}")),
        }
    }

    /// Writes the fixes held in memory to the model file (`in_place`, once `confirmed` in the
    /// window: the first call only asks) or to a copy chosen in a dialog, after turning
    /// remembered skips into `NOSNAP` lines, and reopens the result; the next placement check
    /// reports what changed.
    fn save_snaps(&mut self, in_place: bool, confirmed: bool) {
        if self.saving.is_some() {
            self.message = Some("Still saving: try again in a moment.".into());
            return;
        }
        let warning = tabs::undo_warning(&self.would_undo());
        let (Some(m), Some(g), Ok(lib)) = (&mut self.model, &mut self.gfx, &self.lib) else { return };
        if m.model.snap_choice.contains(&view::SnapChoice::Skipped) {
            let before = SnapBefore::of(m);
            match m.apply_snaps(&mut g.renderer, lib, &self.cache, &self.store) {
                Ok(true) => self.snap_report = Some(before),
                Ok(false) => {}
                Err(e) => {
                    self.message = Some(format!("Could not save the placement fixes: {e}"));
                    return;
                }
            }
        }
        let path = m.model.loaded.path.clone();
        // A Studio archive is never rewritten: its fixes go to an LDraw copy.
        let in_place = in_place && !kb_ldraw::is_studio(&path);
        let target = if in_place {
            if !confirmed {
                // Asked in the window (`save_dialog`): a native dialog can hide behind it.
                let files = m.model.edited().len();
                self.confirm_save = Some((
                    SaveKind::Fixes,
                    format!(
                        "Write the placement fixes into {}{}?\n\nOnly the moved lines (and NOSNAP marks for skipped proposals) change.",
                        path.display(),
                        if files > 1 {
                            format!(" and {} referenced file{}", files - 1, if files == 2 { "" } else { "s" })
                        } else {
                            String::new()
                        }
                    ) + &warning,
                ));
                g.window.request_redraw();
                return;
            }
            path.clone()
        } else {
            let stem = path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
            let ext = path
                .extension()
                .map(|s| s.to_string_lossy().into_owned())
                .filter(|e| !e.eq_ignore_ascii_case("io"))
                .unwrap_or_else(|| if m.model.editor.docs().first().is_some_and(|d| d.is_mpd) { "mpd" } else { "ldr" }.into());
            let mut dialog = file_dialog(self.gfx.as_ref().map(|g| &*g.window))
                .set_file_name(format!("{stem}_snap.{ext}"))
                .add_filter("LDraw model", &["ldr", "mpd"]);
            if let Some(dir) = path.parent() {
                dialog = dialog.set_directory(dir);
            }
            stall::step(stall::DIALOG);
            let picked = dialog.save_file();
            stall::step("frame: after");
            match picked {
                Some(p) => p,
                None => return,
            }
        };
        let same = target == path;
        if self.refuse_taken(&target) {
            return;
        }
        let Some(m) = &mut self.model else { return };
        let update = self.lib.as_ref().ok().and_then(|l| l.update());
        match m.model.begin_save(&target, in_place || same, update.as_deref()) {
            Ok(job) => self.start_save(SaveKind::Fixes, job),
            Err(e) => self.message = Some(format!("Could not save the placement fixes: {e}")),
        }
    }

    /// Writes a save's files on a worker, and waits a moment for them (`poll_save` takes the
    /// result in a later frame when the disk is slow).
    fn start_save(&mut self, kind: SaveKind, mut job: view::SaveJob) {
        let files = std::mem::take(&mut job.files);
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let _ = tx.send(kb_mesh::edit::write_files(&files));
        });
        self.saving = Some(Saving { kind, job, rx, started: Instant::now(), noted: false });
        self.poll_save(SAVE_WAIT);
    }

    /// Takes the result of a save writing on a worker, waiting up to `wait` for it
    /// (`Duration::MAX`: until it is written).
    fn poll_save(&mut self, wait: Duration) {
        let Some(s) = &mut self.saving else { return };
        let written = match s.rx.recv_timeout(wait) {
            Ok(r) => r,
            Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {
                if !s.noted && s.started.elapsed() >= Duration::from_millis(500) {
                    s.noted = true;
                    self.message = Some(format!("Saving {}…", s.job.to.display()));
                }
                return;
            }
            Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => Err("the save stopped before it was written".into()),
        };
        let Some(s) = self.saving.take() else { return };
        if let Some(m) = &mut self.model {
            m.model.finish_save(&s.job, &written);
        }
        let files = |w: &[PathBuf]| w.iter().map(|p| p.display().to_string()).collect::<Vec<_>>().join(", ");
        self.message = Some(match (s.kind, written) {
            (SaveKind::Model, Ok(w)) => {
                // The recovery copy now goes by the new file.
                self.drop_autosave();
                self.autosave = Some(autosave::Autosave::new(autosave::dir_for(Some(&s.job.to))));
                self.remember(&s.job.to);
                format!("Saved {}.{}", files(&w), behind_note(&self.files_written(&w)))
            }
            (SaveKind::Fixes, Ok(w)) => format!("Saved the placement fixes to {}.{}", files(&w), behind_note(&self.files_written(&w))),
            (SaveKind::Model, Err(e)) => format!("Could not save: {e}"),
            (SaveKind::Fixes, Err(e)) => format!("Could not save the placement fixes: {e}"),
        });
    }

    /// Saves the model: in place after asking (`confirmed` once asked), or under a new name
    /// (`as_copy`, an untitled model, or a Studio archive, which is never rewritten). The first
    /// save of a model with submodels suggests `.mpd`, and so does the first save of an `.ldr`
    /// model that became MPD content (Make unique, helpers): once per file.
    /// File › Export clean LDraw…: the model as it is now, with no `0 !KINEBRICK` lines, under a
    /// new name; the model keeps its own file and name.
    fn export_clean(&mut self) {
        let Some(m) = &self.model else { return };
        let Some(doc) = m.model.editor.docs().first() else { return };
        let path = &m.model.loaded.path;
        let stem = path.file_stem().map_or_else(|| "untitled".to_string(), |s| s.to_string_lossy().into_owned());
        let ext = if doc.files.len() > 1 { "mpd" } else { "ldr" };
        let mut dialog = file_dialog(self.gfx.as_ref().map(|g| &*g.window))
            .set_title("Export clean LDraw")
            .set_file_name(format!("{stem} (clean).{ext}"))
            .add_filter("LDraw model", &["ldr", "mpd"]);
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            dialog = dialog.set_directory(dir);
        }
        stall::step(stall::DIALOG);
        let picked = dialog.save_file();
        stall::step("frame: after");
        let Some(to) = picked else { return };
        if self.refuse_taken(&to) {
            return;
        }
        let Some(m) = &self.model else { return };
        let Some(doc) = m.model.editor.docs().first() else { return };
        if to == m.model.loaded.path {
            self.message = Some("Export clean LDraw writes a copy: choose another name than the model's own file.".into());
            return;
        }
        let bytes = kb_ldraw::write_document(&kb_mesh::edit::without_kinebrick(doc));
        self.message = Some(match std::fs::write(&to, bytes) {
            Ok(()) => format!("Exported {} without Kinebrick lines.", to.display()),
            Err(e) => format!("Could not export: {}: {e}", to.display()),
        });
    }

    fn save_model(&mut self, as_copy: bool, confirmed: bool) {
        self.save_model_in(as_copy, confirmed, None);
    }

    /// File › Save as example… (developer mode): Save as…, starting at the shipped example this
    /// model is a working copy of, so it goes over it, or in `data/examples` for a new one.
    fn save_example(&mut self) {
        let Some(m) = &self.model else { return };
        match examples::save_target(&m.model.loaded.path) {
            Some(start) => self.save_model_in(true, false, Some(start)),
            None => self.message = Some("Save as example works when running from the source checkout.".into()),
        }
    }

    /// `start`: the folder and file name the save dialog opens at (else the model's own).
    fn save_model_in(&mut self, as_copy: bool, confirmed: bool, start: Option<(PathBuf, String)>) {
        stall::step("save: start");
        if self.saving.is_some() {
            self.message = Some("Still saving: try again in a moment.".into());
            return;
        }
        let warning = tabs::undo_warning(&self.would_undo());
        let Some(m) = &mut self.model else { return };
        let path = m.model.loaded.path.clone();
        let became_mpd = m.model.editor.docs().first().is_some_and(|d| d.is_mpd)
            && path.extension().is_some_and(|e| e.eq_ignore_ascii_case("ldr"))
            && self.mpd_asked.as_ref() != Some(&path)
            && self.args.ui_actions.is_empty();
        if became_mpd {
            self.mpd_asked = Some(path.clone());
        }
        let ask_name = as_copy || m.model.untitled || kb_ldraw::is_studio(&path) || became_mpd;
        if !ask_name && m.model.edited().is_empty() {
            self.message = Some("Nothing to save.".into());
            return;
        }
        let target = if ask_name {
            let mpd = m.model.editor.docs().first().is_some_and(|d| d.is_mpd);
            let stem = path.file_stem().map_or_else(|| "untitled".to_string(), |s| s.to_string_lossy().into_owned());
            let ext = if mpd { "mpd" } else { "ldr" };
            let (dir, name) = match start {
                Some((dir, name)) => (Some(dir), name),
                None => (path.parent().filter(|d| !d.as_os_str().is_empty()).map(Path::to_path_buf), format!("{stem}.{ext}")),
            };
            let mut dialog =
                file_dialog(self.gfx.as_ref().map(|g| &*g.window)).set_file_name(name).add_filter("LDraw model", &["ldr", "mpd"]);
            if let Some(dir) = dir {
                dialog = dialog.set_directory(dir);
            }
            stall::step(stall::DIALOG);
            let picked = dialog.save_file();
            stall::step("save: start");
            match picked {
                Some(p) => p,
                None => return,
            }
        } else if !confirmed {
            let files = m.model.edited().len();
            self.confirm_save = Some((
                SaveKind::Model,
                format!(
                    "Write the changes into {}{}?",
                    path.display(),
                    if files > 1 {
                        format!(" and {} referenced file{}", files - 1, if files == 2 { "" } else { "s" })
                    } else {
                        String::new()
                    }
                ) + &warning,
            ));
            return;
        } else {
            path.clone()
        };
        if self.refuse_taken(&target) {
            return;
        }
        let Some(m) = &mut self.model else { return };
        let in_place = target == path && !m.model.untitled;
        stall::step("save: writing");
        let update = self.lib.as_ref().ok().and_then(|l| l.update());
        match m.model.begin_save(&target, in_place, update.as_deref()) {
            Ok(job) => self.start_save(SaveKind::Model, job),
            Err(e) => self.message = Some(format!("Could not save: {e}")),
        }
    }

    fn bench_step(&mut self, event_loop: &ActiveEventLoop, dt: f32) {
        let ready = self.model.as_ref().is_some_and(ModelView::all_ready);
        let Some(b) = &mut self.bench else { return };
        if !ready {
            return;
        }
        if b.load_ms == 0.0 {
            b.load_ms = self.model.as_ref().map_or(0.0, |m| m.started.elapsed().as_secs_f64() * 1e3);
        }
        self.camera.yaw += 0.01;
        if b.warmup > 0 {
            b.warmup -= 1;
            return;
        }
        b.times.push(dt);
        b.ui_times.push(b.ui_last);
        b.frames_left = b.frames_left.saturating_sub(1);
        if b.frames_left == 0 {
            let mut t = b.times.clone();
            t.sort_by(f32::total_cmp);
            let avg = t.iter().sum::<f32>() / t.len() as f32;
            let p = |q: f32| t[((t.len() - 1) as f32 * q) as usize];
            let (g, m) = (self.gfx.as_ref().expect("gfx"), self.model.as_ref().expect("model"));
            let s = g.renderer.stats();
            println!("adapter: {}", g.adapter_name);
            println!("window: {}x{}", g.config.width, g.config.height);
            println!(
                "model: {} parts, {} unique meshes, {} triangles (normal LOD)",
                m.model.loaded.scene.instances.len(),
                m.unique_meshes(),
                m.model.triangles_normal
            );
            println!("load to all LODs ready: {:.0} ms (lod bake times: {:?})", b.load_ms, m.model.lod_times);
            println!(
                "frames: {}  avg {avg:.2} ms ({:.0} fps)  p50 {:.2}  p95 {:.2}  max {:.2}",
                t.len(),
                1000.0 / avg,
                p(0.5),
                p(0.95),
                p(1.0)
            );
            let mut u = b.ui_times.clone();
            u.sort_by(f32::total_cmp);
            let q = |q: f32| u[((u.len() - 1) as f32 * q) as usize];
            println!("ui pass: avg {:.3} ms  p50 {:.3}  p95 {:.3}", u.iter().sum::<f32>() / u.len() as f32, q(0.5), q(0.95));
            println!(
                "last frame: visible {} / {}, draws {}, triangles {}, lod {:?}, cpu {:.2} ms",
                s.visible, s.instances, s.draw_calls, s.triangles, s.per_lod, s.cpu_ms
            );
            self.exit_code = Some(0);
            event_loop.exit();
        }
    }
}

/// The model before saving placement fixes, to say afterwards what they changed.
struct SnapBefore {
    /// The change was an Undo.
    undo: bool,
    accepted: usize,
    skipped: usize,
    misses: usize,
    joints: usize,
    loops: usize,
}

impl SnapBefore {
    fn of(m: &ModelView) -> Self {
        let count = |want: view::SnapChoice| m.model.snap_choice.iter().filter(|c| **c == want).count();
        Self {
            undo: false,
            accepted: count(view::SnapChoice::Accepted),
            skipped: count(view::SnapChoice::Skipped),
            misses: m.model.snap.as_ref().map_or(0, |c| c.misses),
            joints: m.model.conn.as_ref().map_or(0, |c| c.graph.joints.len()),
            loops: m.model.mech.as_deref().map_or(0, |mech| mech.closures.len()),
        }
    }

    /// "Applied 5 fixes (not saved yet): near misses 8 → 0, joints 412 → 418, linkage loops 4 → 7."
    fn summary(&self, m: &ModelView) -> String {
        let after = Self::of(m);
        let what = if self.undo {
            "Undid the last fixes".to_string()
        } else {
            format!(
                "Applied {} fix{}{}{}",
                self.accepted,
                if self.accepted == 1 { "" } else { "es" },
                if self.skipped > 0 {
                    format!(" and {} skip{}", self.skipped, if self.skipped == 1 { "" } else { "s" })
                } else {
                    String::new()
                },
                if m.model.edited().is_empty() { "" } else { " (not saved yet)" }
            )
        };
        format!(
            "{what}: near misses {} → {}, joints {} → {}, linkage loops {} → {}.",
            self.misses, after.misses, self.joints, after.joints, self.loops, after.loops
        )
    }
}

/// Closing or opening another model with unsaved changes: asked inside the window. A native
/// dialog blocks the event loop and can end up behind the window, which then hangs (it happened
/// both on closing and on opening a file).
fn discard_dialog(ui: &egui::Ui, id: &str, models: &[String], discard_label: &str, discard: &mut bool, cancel: &mut bool) {
    egui::Modal::new(ui.scope_id().with(id)).frame(kit::dialog_frame()).show(ui.ctx(), |ui| {
        ui.set_width(420.0);
        kit::dialog_title(ui, "Discard unsaved changes?");
        let what = match models {
            [one] => format!("{one} has changes that are not saved."),
            _ => format!("{} models have changes that are not saved: {}.", models.len(), models.join(", ")),
        };
        kit::text(ui, what, theme::P.text);
        ui.add_space(theme::space::S);
        kit::text(ui, "To keep them, cancel and use Save (Ctrl+S) or Save as… (Ctrl+Shift+S).", theme::P.text_weak);
        // Destructive: Enter doesn't discard.
        let a = kit::DialogButtons::new(kit::Btn::danger(discard_label)).show(ui);
        *discard |= a.confirm;
        *cancel |= a.cancel;
    });
}

/// *Make submodel*'s name, asked as Studio does. Returns whether OK or Cancel was chosen.
/// Help › Tutorials › New tutorial…: its name, the file it is saved as.
fn new_tutorial_dialog(ui: &egui::Ui, id: &mut String) -> (bool, bool) {
    let (mut ok, mut cancel) = (false, false);
    egui::Modal::new(ui.scope_id().with("new_tutorial_dialog")).frame(kit::dialog_frame()).show(ui.ctx(), |ui| {
        ui.set_width(440.0);
        kit::dialog_title(ui, "New tutorial");
        let edit = ui.add(egui::TextEdit::singleline(id).hint_text("gear-train").desired_width(f32::INFINITY));
        kit::hold_focus(&edit);
        let problem = tutorial_editor::id_problem(id.trim());
        match &problem {
            None => kit::text(
                ui,
                format!("The model as it is now is saved as data/help/models/{0}.ldr, the tutorial as data/tutorials/{0}.ron.", id.trim()),
                theme::P.text_weak,
            ),
            Some(why) => kit::text(ui, why.clone(), if id.is_empty() { theme::P.text_weak } else { theme::P.warn }),
        };
        let a = kit::DialogButtons::new(kit::Btn::primary("Make tutorial")).enabled(problem.is_none()).show(ui);
        (ok, cancel) = (a.confirm, a.cancel);
    });
    if ok {
        *id = id.trim().to_string();
    }
    (ok, cancel)
}

fn submodel_dialog(ui: &egui::Ui, name: &mut String, m: &ModelView, lib: &Library) -> (bool, bool) {
    let (mut ok, mut cancel) = (false, false);
    egui::Modal::new(ui.scope_id().with("submodel_dialog")).frame(kit::dialog_frame()).show(ui.ctx(), |ui| {
        ui.set_width(420.0);
        kit::dialog_title(ui, "Make submodel");
        let mut shown = egui::TextEdit::singleline(name).desired_width(f32::INFINITY).show(ui);
        let edit = shown.response.clone();
        // It opens with the name selected: typing replaces it.
        if !edit.has_focus() {
            let all = egui::text::CCursorRange::two(egui::text::CCursor::new(0), egui::text::CCursor::new(name.chars().count()));
            shown.state.cursor.set_char_range(Some(all));
            shown.state.store(ui.ctx(), edit.id);
        }
        kit::hold_focus(&edit);
        let file = m.submodel_file(lib, name);
        match &file {
            Ok(f) => {
                let extra = m.submodel_extra_parts();
                let with = if extra > 0 {
                    format!(" {extra} more go with it: a chain, band or hose stays with what it runs on.")
                } else {
                    String::new()
                };
                kit::text(ui, format!("Kept inside the model as {f}. Its parts stay where they are.{with}"), theme::P.text_weak)
            }
            Err(why) => kit::text(ui, why.clone(), theme::P.warn),
        };
        let a = kit::DialogButtons::new(kit::Btn::primary("Make submodel")).enabled(file.is_ok()).show(ui);
        (ok, cancel) = (a.confirm, a.cancel);
    });
    (ok, cancel)
}

/// `folder` in at most about `max` characters: its last components, after "…" when some are left
/// out (always the last one).
fn short_folder(folder: &Path, max: usize) -> String {
    let full = folder.display().to_string();
    if full.chars().count() <= max {
        return full;
    }
    let sep = std::path::MAIN_SEPARATOR;
    let mut kept: Vec<String> = Vec::new();
    let mut len = 1;
    for c in folder.components().rev() {
        let c = c.as_os_str().to_string_lossy().into_owned();
        if !kept.is_empty() && len + c.chars().count() + 1 > max {
            break;
        }
        len += c.chars().count() + 1;
        kept.push(c);
    }
    kept.reverse();
    format!("…{sep}{}", kept.join(&sep.to_string()))
}

/// `--ui-actions`: runs the next action once the model is ready (connections in, meshes baked),
/// as if its key were pressed, and prints what is selected once it has taken effect.
#[allow(clippy::too_many_arguments)]
/// A help clip's own steps at the front of the queue: `wait:S` holds the queue, `caption:text`
/// shows a caption (empty: none), `camera:yaw;pitch;zoom` frames the model from there, `point:x;y`
/// rests the pointer at that share of the recorded cut (`point:` alone: none).
/// `camera-to:yaw;pitch;zoom;secs` moves the camera there over that time, eased in and out, and
/// `orbit:degrees;secs[;smooth]` turns it about the model, at one speed unless `smooth`; both run
/// alongside the next actions (a `wait:` holds the queue for them).
fn clip_steps(rec: &mut clip_record::Recorder, queue: &mut VecDeque<String>, camera: &mut OrbitCamera, m: &ModelView) {
    rec.step_camera(camera);
    while !rec.waiting() {
        let Some(a) = queue.front() else { break };
        if a.starts_with('#') {
            // `# not recorded: …`: nothing to play.
        } else if let Some(s) = a.strip_prefix("wait:") {
            rec.wait(s.parse().unwrap_or(0.0));
        } else if let Some(n) = a.strip_prefix("step:") {
            match n {
                "end" => rec.end_step(),
                n => rec.begin_step(n.parse().unwrap_or(0)),
            }
        } else if let Some(t) = a.strip_prefix("caption:") {
            rec.set_caption(t);
        } else if let Some(p) = a.strip_prefix("point:") {
            rec.set_pointer(p);
        } else if let Some(c) = a.strip_prefix("camera:") {
            set_camera(camera, m, c, rec.centre_offset());
        } else if let Some((secs, smooth)) = clip_record::camera_move_secs(a) {
            // `camera-to:` / `orbit:` start the camera moving; the queue goes on meanwhile.
            let to = camera_move_end(camera, m, a, rec.centre_offset());
            rec.move_camera(*camera, to, secs, smooth);
        } else if let Some(c) = a.strip_prefix("card:") {
            rec.show_card(if c == "end" { tutorial_overlay::Card::End } else { tutorial_overlay::Card::Start });
        } else {
            // A tutorial: the cursor goes to what the action points at, then it clicks and shows its
            // keys; `ui:<label>` then becomes a real click on that control.
            if !rec.is_tutorial() {
                break;
            }
            let a = a.clone();
            let ui_label = a.strip_prefix("ui:").map(str::to_string);
            let target = match &ui_label {
                Some(label) => match rec.widget(label) {
                    Some(p) => Some(p),
                    None => {
                        eprintln!("--ui-actions: ui:{label}: no control with that label in view");
                        queue.pop_front();
                        continue;
                    }
                },
                None => action_target(&a, m, camera, rec),
            };
            if rec.hold_for(&a, target) {
                break;
            }
            if let (Some(p), Some(_)) = (target, ui_label) {
                queue.pop_front();
                for step in ["mouseup".to_string(), "mousedown".to_string(), format!("pointer:{:.0};{:.0}", p.x, p.y)] {
                    queue.push_front(step);
                }
            }
            break;
        }
        rec.clear_noted();
        queue.pop_front();
    }
}

/// The camera as `camera:yaw;pitch;zoom` takes it: turned, and zoomed against the framed model
/// (`0.6;1;0.5`). Panning is not kept: `camera:` frames the model's middle.
fn camera_spec(camera: &OrbitCamera, m: &ModelView) -> String {
    let mut framed = *camera;
    let (centre, radius) = m.model.bounds();
    framed.frame(centre, radius);
    let zoom = camera.distance / framed.distance.max(1e-6);
    let short = |v: f32| format!("{:.2}", v + 0.0).trim_end_matches('0').trim_end_matches('.').to_string();
    format!("{};{};{}", short(camera.yaw), short(camera.pitch), short(zoom))
}

/// Where `camera-to:yaw;pitch;zoom;secs` (as `camera:`) or `orbit:degrees;secs` (turned about
/// the model's upright that far from where the camera is) ends.
fn camera_move_end(camera: &OrbitCamera, m: &ModelView, a: &str, offset: Option<(f32, f32)>) -> OrbitCamera {
    let mut to = *camera;
    if let Some(spec) = a.strip_prefix("camera-to:") {
        let view: Vec<&str> = spec.split(';').take(3).collect();
        set_camera(&mut to, m, &view.join(";"), offset);
    } else if let Some(deg) = a.strip_prefix("orbit:").and_then(|s| s.split(';').next()?.trim().parse::<f32>().ok()) {
        to.yaw += deg.to_radians();
    }
    to
}

/// `camera:yaw;pitch;zoom`: the model framed, then turned and zoomed; `offset` pans it (a
/// recording's view centred on the window).
fn set_camera(camera: &mut OrbitCamera, m: &ModelView, spec: &str, offset: Option<(f32, f32)>) {
    let v: Vec<f32> = spec.split(';').filter_map(|x| x.trim().parse().ok()).collect();
    let (centre, radius) = m.model.bounds();
    camera.frame(centre, radius);
    if let [yaw, pitch, zoom] = v[..] {
        camera.yaw = yaw;
        camera.pitch = pitch;
        camera.distance *= zoom;
    }
    if let Some((dy, height)) = offset {
        camera.pan(0.0, dy, height);
    }
}

/// Where a scripted action points (points): a part by its number, a pixel of the view, or egui's
/// pointer. `None`: it points nowhere (a key).
fn action_target(a: &str, m: &ModelView, camera: &OrbitCamera, rec: &clip_record::Recorder) -> Option<egui::Pos2> {
    let view = rec.view_points()?;
    let (verb, arg) = a.split_once(':')?;
    let xy = || -> Option<(f32, f32)> {
        let v: Vec<f32> = arg.split(';').filter_map(|x| x.trim().parse().ok()).collect();
        if let [x, y] = v[..] { Some((x, y)) } else { None }
    };
    match verb {
        "select" | "enter" | "linkhover" => {
            let inst = m.model.loaded.scene.instances.get(arg.trim().parse::<usize>().ok()?)?;
            gizmo::to_screen(camera, view, inst.xform.translation)
        }
        "click" | "shiftclick" | "ctrlclick" | "hover" | "dblclick" => xy().map(|(x, y)| egui::pos2(x / rec.ppp(), y / rec.ppp())),
        "pointer" => xy().map(|(x, y)| egui::pos2(x, y)),
        _ => None,
    }
}

#[allow(clippy::too_many_arguments)]
fn ui_action(
    queue: &mut VecDeque<String>,
    clip: &mut Vec<String>,
    last: &mut Option<String>,
    pal: &mut palette_ui::PaletteUi,
    m: &mut ModelView,
    r: &mut Renderer,
    waiting: bool,
    actions: &mut UiActions,
) {
    // Apply answers what the lookup found, so it waits for that.
    if waiting || !m.all_ready() || (pal.links_loading() && queue.front().is_some_and(|a| a == "resolve-apply")) {
        return;
    }
    // A step for the UI around the view (egui's pointer and buttons, panes, the manual) is taken
    // next frame, before this; so is a recording's own step (`clip_steps`).
    let ui_step = |a: &str| {
        [
            "pointer:",
            "pointeron:",
            "pointerat:",
            "hoverat:",
            "barpick:",
            "press:",
            "hold:",
            "type:",
            "manual",
            "pane:",
            "parts-view:",
            "tour:",
        ]
        .iter()
        .any(|w| a.starts_with(w))
            || matches!(a, "mousedown" | "mouseup" | "rightdown" | "rightup" | "problem-notice" | "report-problem" | "check-updates")
            || ["wait:", "step:", "caption:", "point:", "camera:", "camera-to:", "orbit:", "camkey:", "card:", "ui:", "#", "tutor-wait"]
                .iter()
                .any(|w| a.starts_with(w))
    };
    if queue.front().is_some_and(|a| ui_step(a)) {
        return;
    }
    if let Some(a) = last.take() {
        println!(
            "ui action {a}: {} selected of {} parts, {} hidden{}, {} file(s) edited, next undo {:?}{}",
            m.selection.len(),
            m.model.loaded.scene.instances.len(),
            m.hidden.len(),
            if m.hidden_edited { " (one was edited)" } else { "" },
            m.model.edited().len(),
            m.model.editor.undo_label(),
            match (m.build_play, m.model.posed()) {
                (true, posed) => format!(", playing in Build at {:.2} s (posed: {posed})", m.model.mech.as_deref().map_or(0.0, |x| x.t)),
                (false, true) => ", posed".to_string(),
                (false, false) => String::new(),
            }
        );
    }
    let Some(a) = queue.pop_front() else { return };
    step_log::scripted(&a);
    match a.as_str() {
        "attached" => actions.select_attached = Some(false),
        "attached-all" => actions.select_attached = Some(true),
        "same-part" => actions.action = Some(actions::ActionId::Same { part: true, colour: false }),
        "same-part-colour" => actions.action = Some(actions::ActionId::Same { part: true, colour: true }),
        "same-colour" => actions.action = Some(actions::ActionId::Same { part: false, colour: true }),
        // The Selection pane's Weight and Contacts rows, for every selected part.
        s if s.starts_with("weight:") || s.starts_with("contacts:") => {
            if let Some(mech) = &m.model.mech {
                actions.connections_set = match s {
                    "weight:auto" => selection_ui::with_weight(m, mech, None),
                    "weight:always" => selection_ui::with_weight(m, mech, Some(true)),
                    "weight:never" => selection_ui::with_weight(m, mech, Some(false)),
                    "contacts:on" => selection_ui::with_contacts(m, mech, true),
                    "contacts:off" => selection_ui::with_contacts(m, mech, false),
                    _ => None,
                };
            }
        }
        // L, Shift+L, Alt+L over the pixel x;y.
        s if s.starts_with("link:") || s.starts_with("unlink:") || s.starts_with("hanging:") => {
            let (name, at) = s.split_once(':').unwrap_or_default();
            let v: Vec<f32> = at.split(';').filter_map(|x| x.trim().parse().ok()).collect();
            let how = match name {
                "link" => LinkPick::Add,
                "unlink" => LinkPick::Remove,
                _ => LinkPick::Hanging,
            };
            match v[..] {
                [x, y] => actions.link_at = Some(((x, y), how)),
                _ => eprintln!("--ui-actions: bad {s}"),
            }
        }
        "all" => actions.select_all = true,
        "hide" => actions.hide = Some(view::Hide::Selected),
        // The focused problem's Before / After preview.
        "problem:before" => actions.problem_after = Some(false),
        "problem:after" => actions.problem_after = Some(true),
        // Focus row N of the problems, as a click on it does.
        s if s.starts_with("problem:") => match s["problem:".len()..].parse() {
            Ok(n) => actions.focus = Some(Some(n)),
            Err(_) => eprintln!("--ui-actions: bad {s}"),
        },
        // Box select from x0;y0 to x1;y1 (target pixels); `;alt` takes parts behind others too.
        s if s.starts_with("box:") => {
            let v: Vec<&str> = s["box:".len()..].split(';').collect();
            match v[..4.min(v.len())].iter().map(|t| t.parse::<f32>()).collect::<Result<Vec<_>, _>>() {
                Ok(n) if n.len() == 4 => {
                    actions.box_from = Some((n[0], n[1]));
                    actions.box_end = Some(((n[2], n[3]), v.get(4) == Some(&"alt")));
                }
                _ => eprintln!("--ui-actions: bad {s}"),
            }
        }
        "leave" => actions.leave = m.entered.as_ref().map(|e| e.chain.len() - 1),
        "unique" => actions.make_unique = true,
        // The selection becomes a submodel of that name, as the dialog's OK does.
        s if s.starts_with("make-submodel:") => actions.make_submodel = Some(s["make-submodel:".len()..].to_string()),
        "ask-submodel" => actions.ask_submodel = true,
        // The right-click menu's Make unique, on the selected submodels.
        "make-unique" => actions.action = Some(actions::ActionId::MakeUnique),
        // Make submodel as Ctrl+G asks for it (its checks first, then the name dialog).
        "submodel-cmd" => actions.action = Some(actions::ActionId::MakeSubmodel),
        "release-submodel" => actions.release_submodel = true,
        "xray" => r.settings.xray = !r.settings.xray,
        "rendered" => r.settings.rendered = !r.settings.rendered,
        // The Rendered view's floor and backdrop, as set_look takes them: `floor:wood`, `backdrop:#000000`.
        "backdrop:light" => actions.set_backdrop_map = Some(true),
        "catcher:on" => actions.set_shadow_catcher = Some(true),
        "catcher:off" => actions.set_shadow_catcher = Some(false),
        s if s.starts_with("light:") => actions.set_world = Some(s["light:".len()..].to_string()),
        s if s.starts_with("floor:") || s.starts_with("backdrop:") => {
            let (k, v) = s.split_once(':').unwrap_or_default();
            let presets: &[([u8; 3], &str)] = if k == "floor" { &settings::FLOORS } else { &settings::BACKDROPS };
            match live_look::colour(v, presets) {
                Ok(c) if k == "floor" => actions.set_floor = Some(c),
                Ok(c) => actions.set_backdrop = Some(c),
                Err(e) => eprintln!("--ui-actions: {e}"),
            }
        }
        "about" => actions.about = true,
        "install-ffmpeg" => actions.install_ffmpeg = true,
        "cancel-ffmpeg" => actions.cancel_ffmpeg = true,
        // A Fast render straight to a file: `render:still:a.png`, `render:seq:a.png`, `render:video:a.mp4`, `render:now:a.png` (frames, as it runs).
        s if s.starts_with("render:") => {
            actions.render_to = s["render:".len()..].split_once(':').map(|(k, p)| (k.to_string(), PathBuf::from(p)))
        }
        s if s.starts_with("append:") => actions.append_path = Some(PathBuf::from(&s["append:".len()..])),
        "hide-others" => actions.hide = Some(view::Hide::Others),
        "unhide" => actions.hide = Some(view::Hide::ShowAll),
        "none" => actions.select_none = true,
        s if s.starts_with("eye:") => match s["eye:".len()..].parse::<u32>() {
            Ok(l) => {
                let parts = model_lines::instances_of_line(&m.model.loaded.scene, (0, 0, l));
                actions.parts.hide = Some((vec![(0, 0, l)], !parts.iter().all(|i| m.hidden.contains(i))));
            }
            Err(_) => eprintln!("--ui-actions: bad {s}"),
        },
        "delete" => actions.delete = true,
        "detach" => actions.action = Some(actions::ActionId::Detach),
        // Replace part: the selected part becomes the palette's chosen part (`replace:3649.dat`
        // chooses it first).
        "replace" => actions.action = Some(actions::ActionId::Replace),
        s if s.starts_with("replace:") => {
            let name = kb_ldraw::PartName::new(&s["replace:".len()..]);
            pal.chosen = Some(name.clone());
            m.replace_with = Some(name);
            actions.action = Some(actions::ActionId::Replace);
        }
        "keeppose" => actions.keep_pose = true,
        "freeze" => actions.freeze_model = true,
        // Holds the edited hose's, tube's or cable's Relax for N frames, then lets go (it keeps the
        // shape it reached): `relax:60`.
        s if s.starts_with("relax:") => match s["relax:".len()..].parse::<u32>() {
            Ok(n) => m.relax_frames = n,
            Err(_) => eprintln!("--ui-actions: bad {s}"),
        },
        "drivemode" => actions.toggle_drive = true,
        // The follow camera: on the selected part (`follow`), on scene instance N (`follow:N`),
        // turning with it or not (`followturn:on`), off (`unfollow`).
        "follow" => actions.follow = Some(follow_cam::Act::Toggle),
        "unfollow" => actions.follow = Some(follow_cam::Act::Off),
        // The floor path tool: on (`pathdraw`), off (`pathdraw:off`), a point at X;Z (model LDU)
        // as a click on the floor there puts it (`pathadd:400;-200`, at the end), point N moved
        // (`pathmove:N;X;Z`), taken away (`pathdel:N`), closed or not (`pathclosed:on`), none
        // (`pathclear`).
        "pathdraw" => actions.path = Some(path_draw::Act::Draw(true)),
        "pathdraw:off" => actions.path = Some(path_draw::Act::Draw(false)),
        "pathclear" => actions.path = Some(path_draw::Act::Clear),
        s if s.starts_with("pathclosed:") => actions.path = Some(path_draw::Act::Closed(&s["pathclosed:".len()..] == "on")),
        s if s.starts_with("pathadd:") || s.starts_with("pathmove:") || s.starts_with("pathdel:") => {
            let (verb, rest) = s.split_once(':').unwrap_or_default();
            let n: Vec<f64> = rest.split(';').filter_map(|t| t.parse().ok()).collect();
            actions.path = match (verb, &n[..]) {
                ("pathadd", &[x, z]) => Some(path_draw::Act::Add(None, [x, z])),
                ("pathmove", &[i, x, z]) => Some(path_draw::Act::Move(i as usize, [x, z])),
                ("pathdel", &[i]) => Some(path_draw::Act::Remove(i as usize)),
                _ => {
                    eprintln!("--ui-actions: bad {s}");
                    None
                }
            };
        }
        s if s.starts_with("followturn:") => actions.follow = Some(follow_cam::Act::Turn(&s["followturn:".len()..] == "on")),
        s if s.starts_with("follow:") => match s["follow:".len()..].parse::<usize>() {
            Ok(n) => actions.follow = Some(follow_cam::Act::Part(n)),
            Err(_) => eprintln!("--ui-actions: bad {s}"),
        },
        // Back to the rest pose, as leaving Drive mode or Reset does.
        "reset" => actions.reset_sim = true,
        // Save in place, as Save then confirming the dialog does.
        "save" => actions.save_now = true,
        // The Save button (asks first), then the dialog's Save.
        "savebutton" => actions.save = true,
        "saveconfirm" => actions.save_confirmed = true,
        // Closes the loop a hanging part's free end reaches, as letting go of a swing does.
        s if s.starts_with("closeat:") => match s["closeat:".len()..].parse::<usize>() {
            Ok(n) => actions.close_at = Some(n),
            Err(_) => eprintln!("--ui-actions: bad {s}"),
        },
        // Turns a part's body through the solver: `turn:<instance>:<degrees>`.
        s if s.starts_with("turn:") => {
            let mut it = s["turn:".len()..].split(':');
            match (it.next().and_then(|n| n.parse::<usize>().ok()), it.next().and_then(|d| d.parse::<f64>().ok())) {
                (Some(i), Some(deg)) => {
                    if let Err(e) = m.turn_instance(r, i, deg) {
                        eprintln!("--ui-actions {s}: {e}");
                    }
                }
                _ => eprintln!("--ui-actions: bad {s}"),
            }
        }
        "wrap" => actions.action = Some(actions::ActionId::WrapChain),
        "band" => actions.action = Some(actions::ActionId::AddBand),
        "editband" => actions.action = Some(actions::ActionId::EditBand),
        "string" => actions.action = Some(actions::ActionId::AddString),
        "fitshock" => actions.action = Some(actions::ActionId::FitShock),
        "fitujoint" => actions.action = Some(actions::ActionId::FitUJoint),
        "splitvalve" => actions.action = Some(actions::ActionId::SplitValve),
        "ldcadcables" => actions.action = Some(actions::ActionId::ConvertLdcadCables),
        "pneumatics" => actions.action = Some(actions::ActionId::ConvertPneumatics),
        "pieceswhole" => actions.action = Some(actions::ActionId::MakePiecesWhole),
        "flexaxles" => actions.action = Some(actions::ActionId::ConvertFlexAxles),
        "flexaxle" => actions.action = Some(actions::ActionId::AddCurve(kb_editor::curve::CurveKind::Axle)),
        "hose" => actions.action = Some(actions::ActionId::AddCurve(kb_editor::curve::CurveKind::Hose)),
        "tube" => actions.action = Some(actions::ActionId::AddCurve(kb_editor::curve::CurveKind::Tube)),
        "cable" => actions.action = Some(actions::ActionId::AddCurve(kb_editor::curve::CurveKind::CABLE)),
        "curvelonger" => actions.curve_size = 1,
        "curveshorter" => actions.curve_size = -1,
        "curvekeep" => actions.curve_keep = true,
        "bandkeep" => actions.band_keep = true,
        "bandcancel" => actions.band_cancel = true,
        "bandsmaller" => actions.band_size = -1,
        "bandlarger" => actions.band_size = 1,
        "bandmode" => actions.band_mode = true,
        // Writes the model as it is now to a file (for checks on what the UI made).
        s if s.starts_with("saveto:") => {
            let docs: Vec<(u32, &kb_ldraw::Document)> = vec![(0, m.model.editor.docs()[0].as_ref())];
            match kb_mesh::edit::write_docs(&m.model.loaded.scene, docs, Path::new(&s["saveto:".len()..]), false) {
                Ok(p) => println!("saved {}", p.iter().map(|p| p.display().to_string()).collect::<Vec<_>>().join(", ")),
                Err(e) => eprintln!("--ui-actions {s}: {e}"),
            }
        }
        "keep" => actions.chain_keep = true,
        "chainmore" => actions.chain_size = 1,
        "chainfewer" => actions.chain_size = -1,
        "takeoff" => actions.chain_cancel = true,
        "editchain" => actions.action = Some(actions::ActionId::EditChain),
        "makecam" => actions.action = Some(actions::ActionId::MakeCam),
        "repeatchain" => actions.action = Some(actions::ActionId::RepeatAlongChain),
        "chaincopy" => actions.chain_copy = true,
        s if s.starts_with("chaincopyfrom:") => match s["chaincopyfrom:".len()..].parse::<u32>() {
            Ok(k) => actions.chain_source = Some(k),
            Err(_) => eprintln!("--ui-actions: bad {s}"),
        },
        // The chain's link part; links picked (from 0) as a click, Ctrl+click and Shift+click
        // do, every N-th from link K, and the picked links' part (`chainapply:` alone: plain).
        s if s.starts_with("chainpart:") => actions.chain_part = Some(s["chainpart:".len()..].to_string()),
        s if s.starts_with("chainpick") => {
            let (mode, k) = match s.split_once(':') {
                Some(("chainpick", k)) => (view::SelectMode::Replace, k),
                Some(("chainpickctrl", k)) => (view::SelectMode::Toggle, k),
                Some(("chainpickshift", k)) => (view::SelectMode::Add, k),
                _ => (view::SelectMode::Replace, "?"),
            };
            match k.parse::<u32>() {
                Ok(k) => actions.chain_pick = Some((k, mode)),
                Err(_) => eprintln!("--ui-actions: bad {s}"),
            }
        }
        s if s.starts_with("dblclick:") => match s["dblclick:".len()..].parse::<usize>() {
            Ok(i) => actions.chain_enter = Some(i),
            Err(_) => eprintln!("--ui-actions: bad {s}"),
        },
        s if s.starts_with("chainevery:") => {
            match s["chainevery:".len()..].split_once(':').map(|(n, k)| (n.parse::<u32>(), k.parse::<u32>())) {
                Some((Ok(n), Ok(k))) => {
                    actions.chain_pattern = Some((n, k));
                    actions.chain_pick_every = true;
                }
                _ => eprintln!("--ui-actions: bad {s}"),
            }
        }
        s if s.starts_with("chainapply:") => {
            let part = &s["chainapply:".len()..];
            actions.chain_apply = Some((!part.is_empty()).then(|| part.to_string()));
        }
        s if s.starts_with("chainclick:") => match s["chainclick:".len()..].parse::<usize>() {
            Ok(n) => actions.chain_click = Some(n),
            Err(_) => eprintln!("--ui-actions: bad {s}"),
        },
        "duplicate" => actions.duplicate = true,
        // What the right-click menu lists for the selection (the default keys).
        "menu" => {
            let list: Vec<&str> = actions::menu_actions(m, &keymap::Keymap::default()).iter().map(|a| a.label).collect();
            println!("menu: {}", list.join(" | "));
        }
        "copy" => *clip = m.copy_selection(),
        "paste" => actions.paste = Some(clip.join("\r\n")),
        "paste-unique" => {
            actions.paste = Some(clip.join("\r\n"));
            actions.paste_unique = true;
        }
        // The close dialog's Discard and close (unsaved edits dropped).
        "close-discard" => actions.close_discard = true,
        // The tab row: + (`tab-new`), a file in a tab of its own, the next and previous tab, a
        // tab's ×, its dialog's Discard, and the tabs printed.
        "tab-new" => actions.new_model = true,
        s if s.starts_with("tab-open:") => actions.open_recent = Some(PathBuf::from(&s["tab-open:".len()..])),
        "tab-next" => actions.tab_step = 1,
        "tab-previous" => actions.tab_step = -1,
        "tab-close" => actions.tab_close_front = true,
        "tab-discard" => actions.tab_discard = true,
        "tabs" => actions.tab_print = true,
        // The window's own close button.
        "close-window" => actions.close_window = true,
        "undo" => actions.undo = true,
        // Help › Tutorials › New tutorial… named so, and Edit tutorial (the Tutorial editor).
        s if s.starts_with("tutor-new:") => actions.make_tutorial = Some(s["tutor-new:".len()..].to_string()),
        s if s.starts_with("tutor-edit:") => actions.edit_tutorial = Some(s["tutor-edit:".len()..].to_string()),
        "redo" => actions.redo = true,
        "build" => actions.build = Some(true),
        "simulate" => actions.build = Some(false),
        "play" => actions.toggle_play = true,
        // The Limits pane's row for limit N, clicked.
        s if s.starts_with("limitpick:") => actions.limit_pick = Some(s["limitpick:".len()..].parse().ok()),
        "runmotors" => actions.run_motors = true,
        "sweep" => actions.sweep = true,
        // The play head to T seconds on the timeline.
        s if s.starts_with("seek:") => match s["seek:".len()..].parse::<f64>() {
            Ok(t) => actions.timeline.seek = Some(t),
            Err(_) => eprintln!("--ui-actions: bad {s}"),
        },
        // A key on track N at T seconds with value V (`r` after V: ramps to it), as a double-click
        // and the key's editor would: `tlkey:1:2.5:60r`.
        s if s.starts_with("tlkey:") => {
            let w: Vec<&str> = s["tlkey:".len()..].split(':').collect();
            let mut tl = m.model.timeline.clone();
            let parsed = (w.first().and_then(|n| n.parse::<usize>().ok()), w.get(1).and_then(|t| t.parse::<f64>().ok()), w.get(2));
            match parsed {
                (Some(n), Some(t), Some(v)) if n < tl.tracks.len() => {
                    let (v, ramp) = v.strip_suffix('r').map_or((*v, false), |v| (v, true));
                    let length = tl.length;
                    let k = tl.tracks[n].add_key(t, length);
                    if let Ok(v) = v.parse::<f64>() {
                        tl.tracks[n].keys[k].v = v;
                        tl.tracks[n].keys[k].ramp = ramp;
                        actions.timeline.set = Some((tl, "Add key"));
                    }
                }
                _ => eprintln!("--ui-actions: bad {s} (tlkey:track:time:value)"),
            }
        }
        // Track N's knob on the Play tab at rate R (negative: backward), as turning it does.
        s if s.starts_with("tlrate:") => {
            let mut tl = m.model.timeline.clone();
            match s["tlrate:".len()..].split_once(':').map(|(n, r)| (n.parse::<usize>(), r.parse::<f64>())) {
                Some((Ok(n), Ok(r))) if n < tl.tracks.len() && r.is_finite() => {
                    tl.tracks[n].rate = r;
                    actions.timeline.set = Some((tl, "Turn knob"));
                }
                _ => eprintln!("--ui-actions: bad {s} (tlrate:track:rate)"),
            }
        }
        // Gives a scene instance's body a track at 30 rpm, as + Track (selected) does.
        s if s.starts_with("drive:") => match s["drive:".len()..].parse::<usize>().ok().and_then(|i| m.model.body_of_instance(i)) {
            Some(b) => actions.drive = Some((b, 30.0 * std::f64::consts::TAU / 60.0)),
            None => eprintln!("--ui-actions: bad {s} (no body)"),
        },
        "realmotors" => actions.controls.real = Some((true, None)),
        // What hangs from a scene instance, as Alt+L over it does.
        s if s.starts_with("linked:") => match s["linked:".len()..].parse::<usize>() {
            Ok(i) => m.select_hanging(r, i),
            Err(_) => eprintln!("--ui-actions: bad {s}"),
        },
        "pivot" => actions.pivot_start = true,
        // Turns the turn in progress to an angle (degrees), as the pointer would.
        s if s.starts_with("pivotturn:") => match (s["pivotturn:".len()..].parse::<f64>(), &mut m.pivot, &mut m.model.mech) {
            (Ok(deg), Some(t), Some(mech)) => {
                t.set(mech, deg.to_radians());
                println!("pivot: {}", t.banner());
            }
            _ => eprintln!("--ui-actions: {s}: no turn in progress"),
        },
        "pivotkeep" => actions.pivot_keep = true,
        // G from the middle of the view; its keys (taxis:0..2, taxis:1s for Shift+Y, ttype:40,
        // tstep:1, tconn; tpivot while a Rotate-tool turn runs); keep or put back.
        "g" => {
            actions.transform_start = actions.viewport.map(|v| (view::TransformMode::Move, (v.x + v.w * 0.5, v.y + v.h * 0.5)));
        }
        s if s.starts_with("taxis:") => {
            let v = &s["taxis:".len()..];
            if let Ok(k) = v.trim_end_matches('s').parse::<usize>() {
                actions.transform_keys.push(TransformKey::Axis(k.min(2), v.ends_with('s')));
            }
        }
        s if s.starts_with("ttype:") => actions.transform_keys.extend(s["ttype:".len()..].chars().map(TransformKey::Char)),
        s if s.starts_with("tstep:") => {
            if let Ok(by) = s["tstep:".len()..].parse::<i32>() {
                actions.transform_keys.push(TransformKey::Step(by));
            }
        }
        "tconn" => actions.transform_keys.push(TransformKey::Connections),
        "tpivot" => actions.transform_keys.push(TransformKey::Pivot),
        "tkeep" => actions.transform_keep = true,
        "tool:select" => actions.set_tool = Some(gizmo::Tool::Select),
        "clicks:parts" => actions.set_select_parts = Some(true),
        "clicks:submodels" => actions.set_select_parts = Some(false),
        "pick:body" => actions.set_pick_bodies = Some(true),
        "pick:part" => actions.set_pick_bodies = Some(false),
        // Edit connections on the selected part, off, and the menu of its N-th link (beside the
        // view's top left, out of the way, for clips).
        "links" => actions.links_set = Some(Some(links::Mode { focus: m.selected, ..Default::default() })),
        "links:body" => actions.links_set = Some(Some(links::Mode { focus: m.selected, body: true, ..Default::default() })),
        "links:off" => actions.links_set = Some(None),
        "links:close" => actions.links_close = Some(!m.links_close),
        // Slides along for the selected part, with instances (or `ID`s) N+M+… picked as guides.
        s if s.starts_with("slidealong:") => {
            let c = m.model.conn.as_ref();
            let ids = overrides::ids(&m.model.loaded.scene);
            let scene = &m.model.loaded.scene;
            let guides: Vec<u32> = s["slidealong:".len()..]
                .split('+')
                .filter_map(|n| n.parse::<usize>().ok().or_else(|| scene.instances.iter().position(|i| Some(&i.origin) == ids.get(n))))
                .filter_map(|i| c?.part_of.get(i).copied().flatten())
                .collect();
            match m.selected {
                Some(inst) => actions.links_set = Some(Some(links::slide_along(inst, guides))),
                None => eprintln!("ui action {s}: nothing selected"),
            }
        }
        // Set controller K to setting S (the Play tab's controller card).
        s if s.starts_with("control:") => {
            match s["control:".len()..].split_once(':').and_then(|(k, v)| Some((k.parse().ok()?, v.parse().ok()?))) {
                Some(kv) => actions.timeline.control = Some(kv),
                None => eprintln!("ui action {s}: want control:K:S"),
            }
        }
        // Edit connections: instance N under a pointer that isn't there (for clips), or off.
        "linkhover:off" => {
            m.link_hover_pinned = false;
            m.set_link_hover(r, None);
        }
        s if s.starts_with("linkhover:") => match s["linkhover:".len()..].parse::<usize>() {
            Ok(i) => {
                m.link_hover_pinned = true;
                m.set_link_hover(r, Some(i));
            }
            Err(_) => eprintln!("ui action {s}: bad instance"),
        },
        "linkmenu:off" => actions.links_menu = Some(None),
        s if s.starts_with("linkmenu:") => {
            let focus = m.links.as_ref().and_then(|l| l.focus);
            let c = m.model.conn.as_ref();
            let target = s["linkmenu:".len()..].parse::<usize>().ok().and_then(|k| {
                let (c, p) = (c?, c?.part_of.get(focus?).copied().flatten()?);
                Some(links::all_links(c, m.model.mech.as_deref(), p).get(k)?.target)
            });
            match target {
                Some(target) => actions.links_menu = Some(Some(links::Menu { target, at: egui::pos2(10.0, 200.0) })),
                None => eprintln!("ui action {s}: no such link"),
            }
        }
        "agents" => actions.toggle_agents = true,
        "overlap:on" => actions.set_overlap = Some(true),
        "overlap:off" => actions.set_overlap = Some(false),
        s if s.starts_with("grid:") => {
            let name = &s["grid:".len()..];
            match kb_editor::grid::GridPreset::ALL.into_iter().find(|p| p.name().eq_ignore_ascii_case(name)) {
                Some(p) => actions.set_grid = Some(kb_editor::grid::Grid { preset: p, ..Default::default() }),
                None => eprintln!("ui-actions: no grid preset {name:?}"),
            }
        }
        "contextbar:off" => actions.set_context_bar = Some(false),
        "contextbar:on" => actions.set_context_bar = Some(true),
        "tool:move" => actions.set_tool = Some(gizmo::Tool::Move),
        "tool:rotate" => actions.set_tool = Some(gizmo::Tool::Rotate),
        "tool:swing" => actions.set_tool = Some(gizmo::Tool::Swing),
        "tool:connect" => actions.set_tool = Some(gizmo::Tool::Connect),
        // The Connect tool's picks: graph part, connector index and point along it (0 when left
        // out).
        s if s.starts_with("connectfirst:") || s.starts_with("connectsecond:") => {
            let (second, rest) = match s.strip_prefix("connectfirst:") {
                Some(r) => (false, r),
                None => (true, &s["connectsecond:".len()..]),
            };
            let n: Vec<&str> = rest.split(':').collect();
            let at = match n[..] {
                [p, k] => Some((p, k, "0")),
                [p, k, j] => Some((p, k, j)),
                _ => None,
            }
            .and_then(|(p, k, j)| Some((p.parse::<u32>().ok()?, k.parse::<usize>().ok()?, j.parse::<usize>().ok()?)));
            match (at, m.connect.as_ref()) {
                (Some((p, k, j)), Some(c)) => match c.find(p, k, j) {
                    Some(i) => actions.connect = Some(if second { connect_ui::Act::Second(i) } else { connect_ui::Act::First(Some(i)) }),
                    None => eprintln!("--ui-actions: {s}: no such pin, hole or axle"),
                },
                _ => eprintln!("--ui-actions: {s}: needs part:connector[:point] and the Connect tool"),
            }
        }
        s if s.starts_with("connectroll:") => match s["connectroll:".len()..].parse::<i32>() {
            Ok(n) => actions.connect = Some(connect_ui::Act::Roll(n)),
            Err(_) => eprintln!("--ui-actions: bad {s}"),
        },
        "connectkeep" => actions.connect = Some(connect_ui::Act::Keep),
        // The pose box: the selected part to x;y;z (and rx;ry;rz degrees).
        s if s.starts_with("pose:") => {
            let v: Vec<f64> = s["pose:".len()..].split(';').filter_map(|x| x.trim().parse().ok()).collect();
            if v.len() >= 3 {
                let rot = if v.len() >= 6 { view::Turned::To(pose_box::rotation([v[3], v[4], v[5]])) } else { view::Turned::Kept };
                actions.pose_set = Some((glam::DVec3::new(v[0], v[1], v[2]), rot));
            }
        }
        "tcancel" => actions.transform_cancel = true,
        // The body and speed of every part with this file name (`speeds:6573`).
        s if s.starts_with("speeds:") => {
            let stem = &s["speeds:".len()..];
            for (i, inst) in m.model.loaded.scene.instances.iter().enumerate() {
                let kb_mesh::MeshKey::Library(name) = &inst.mesh else { continue };
                if name.stem() != stem {
                    continue;
                }
                let speed =
                    m.model.body_of_instance(i).zip(m.model.mech.as_deref()).map(|(b, mech)| (b, mech.angular_velocity(b).length()));
                println!("speeds: {stem} instance {i}: body and rad/s {speed:?}");
            }
        }
        // Enter the submodel scene instance N sits in (one level), as a double-click does.
        s if s.starts_with("enter:") => match s["enter:".len()..].parse::<usize>() {
            Ok(n) if m.enter(r, n) => {}
            _ => eprintln!("--ui-actions: {s}: no submodel to enter"),
        },
        // Adds the part named by an agent's handle (`L812`, `p3`) to the selection.
        s if s.starts_with("selecthandle:") => match kb_sim::handles::Handles::new(&m.model).resolve(&s["selecthandle:".len()..]) {
            Ok(insts) => {
                for i in insts {
                    m.select_with(r, i as u32 + 1, view::SelectMode::Add);
                }
            }
            Err(e) => eprintln!("--ui-actions {s}: {e}"),
        },
        s if s.starts_with("select:") => match s["select:".len()..].parse::<u32>() {
            Ok(n) => {
                m.select_with(r, n + 1, view::SelectMode::Add);
            }
            Err(_) => eprintln!("--ui-actions: bad {s}"),
        },
        // The palette: a category path (`Gears/Spur`), a search, a part to add, a colour.
        s if s.starts_with("palette:") => pal.path = s["palette:".len()..].split('/').map(str::to_string).collect(),
        s if s.starts_with("sorting:") => actions.pal.sorting = Some(s["sorting:".len()..].to_string()),
        s if s.starts_with("search:") => pal.query = s["search:".len()..].to_string(),
        // A tile's Show in category.
        s if s.starts_with("reveal:") => actions.pal.show_in_category = Some(kb_ldraw::PartName::new(&s["reveal:".len()..])),
        s if s.starts_with("angle:") => pal.angle_edit = Some(kb_ldraw::PartName::new(&s["angle:".len()..])),
        s if s.starts_with("add:") => actions.pal.add = Some(kb_ldraw::PartName::new(&s["add:".len()..])),
        s if s.starts_with("replace:") => actions.pal.replace = Some(kb_ldraw::PartName::new(&s["replace:".len()..])),
        s if s.starts_with("import-bin:") => actions.pal.import_path = Some(s["import-bin:".len()..].into()),
        s if s.starts_with("extra-add:") => actions.library.added_extra = Some(s["extra-add:".len()..].into()),
        s if s.starts_with("extra-remove:") => actions.library.remove_extra = s["extra-remove:".len()..].parse().ok(),
        "settings-save" => actions.save_settings = true,
        // The Resolve missing parts window: open it for the bin shown, or press Apply.
        "resolve-bin" => actions.pal.resolve_bin = pal.path.get(1).cloned(),
        // The same window for the open model's missing parts (Checks' Use other parts).
        "resolve-missing" => actions.pal.resolve_model = true,
        "resolve-apply" => match pal.resolver.take() {
            Some(r) if r.of_model() => actions.pal.resolved_model = Some(r.answers()),
            Some(r) => actions.pal.resolved = Some(r.answers()),
            None => {}
        },
        // Checks' Use the new numbers, for parts the library has moved.
        "update-moved" => actions.pal.update_moved = true,
        // Checks' Add Studio's parts, when Studio has some of the model's missing parts.
        "add-studio-parts" => actions.add_studio_parts = m.missing.studio.as_ref().map(|s| s.folder.clone()),
        // Placing: pick a part up, move the pointer to a pixel, click, Tab, roll, Esc.
        s if s.starts_with("pick:") => actions.pal.place = Some(kb_ldraw::PartName::new(&s["pick:".len()..])),
        // A palette drag: the part follows the pointer; `drop` lets go over the view.
        s if s.starts_with("dragpick:") => {
            actions.pal.place = Some(kb_ldraw::PartName::new(&s["dragpick:".len()..]));
            actions.pal.drag = true;
        }
        "drop" => {
            actions.palette_drop = true;
            actions.place_click = true;
        }
        s if s.starts_with("hover:") => {
            let v: Vec<f32> = s["hover:".len()..].split(';').filter_map(|x| x.trim().parse().ok()).collect();
            if let [x, y] = v[..] {
                actions.hover = Some((x, y));
            }
        }
        "click" => actions.place_click = true,
        s if s.starts_with("grab:") || s.starts_with("drag:") => {
            let v: Vec<f32> = s[5..].split(';').filter_map(|x| x.trim().parse().ok()).collect();
            if let [x, y] = v[..] {
                if s.starts_with("grab:") {
                    actions.grab = Some((x, y));
                } else {
                    actions.drag_pointer = Some((x, y));
                }
            }
        }
        "release" => actions.release = true,
        s if s.starts_with("endgrab:") => match s["endgrab:".len()..].parse::<usize>().ok().and_then(|n| m.grips().get(n).cloned()) {
            Some(g) => actions.end_grip = Some((g, None)),
            None => eprintln!("--ui-actions: no grip {s}"),
        },
        s if s.starts_with("enddragat:") => {
            let v: Vec<f64> = s["enddragat:".len()..].split(';').filter_map(|x| x.trim().parse().ok()).collect();
            if let [x, y, z] = v[..] {
                actions.end_world = Some(glam::DVec3::new(x, y, z));
            }
        }
        s if s.starts_with("enddrag:") => {
            let v: Vec<f32> = s["enddrag:".len()..].split(';').filter_map(|x| x.trim().parse().ok()).collect();
            if let [x, y] = v[..] {
                actions.end_pointer = Some((x, y));
            }
        }
        "endrelease" => actions.end_release = true,
        "editcurve" => actions.action = Some(actions::ActionId::EditCurve),
        "newpoint" => actions.new_point = true,
        "pointrings" => actions.point_turn = Some(true),
        s if s.starts_with("pointhandle:") => {
            let v: Vec<usize> = s["pointhandle:".len()..].split(':').filter_map(|x| x.trim().parse().ok()).collect();
            match v[..] {
                [k, side] if side < 2 => {
                    m.point_focus = Some(k);
                    actions.point_handle_script = Some(side == 1);
                }
                _ => eprintln!("--ui-actions: {s}: give pointhandle:K:S (S 0 in, 1 out)"),
            }
        }
        "pointarrows" => actions.point_turn = Some(false),
        s if s.starts_with("pointaxis:") => {
            let v: Vec<usize> = s["pointaxis:".len()..].split(':').filter_map(|x| x.trim().parse().ok()).collect();
            match v[..] {
                [k, a] if a <= view::TWIST_AXIS => {
                    m.point_focus = Some(k);
                    actions.point_axis_script = Some(a);
                }
                _ => eprintln!("--ui-actions: {s}: give pointaxis:K:A (A 0, 1 or 2, 3 a cable's twist ring)"),
            }
        }
        s if s.starts_with("curvepoint:") => match s["curvepoint:".len()..].parse::<f64>() {
            Ok(f) => actions.curve_point_frac = Some(f),
            Err(_) => eprintln!("--ui-actions: bad {s}"),
        },
        s if s.starts_with("example:") => match examples::find(&s["example:".len()..]) {
            Some(p) => actions.open_example = Some(p),
            None => eprintln!("--ui-actions: no example {s}"),
        },
        s if s.starts_with("endsnap:") => match s["endsnap:".len()..].parse::<usize>() {
            Ok(k) => actions.end_snap = Some(k),
            Err(_) => eprintln!("--ui-actions: bad {s}"),
        },
        // A click on a pixel through the GPU pick, as with the mouse: plain, Shift or Ctrl held.
        s if s.starts_with("click:") || s.starts_with("shiftclick:") || s.starts_with("ctrlclick:") => {
            let (mode, rest) = match s.split_once(':') {
                Some(("ctrlclick", r)) => (view::SelectMode::Toggle, r),
                Some(("shiftclick", r)) => (view::SelectMode::Add, r),
                Some((_, r)) => (view::SelectMode::Replace, r),
                None => (view::SelectMode::Replace, ""),
            };
            let v: Vec<u32> = rest.split(';').filter_map(|x| x.trim().parse().ok()).collect();
            if let [x, y] = v[..] {
                actions.pick = Some((x, y));
                actions.pick_mode = mode;
            }
        }
        "tab" => actions.place_tab = true,
        "roll" => actions.place_roll = 1,
        "tip" => actions.place_tip = 1,
        "snap-tuning" => actions.toggle_snap_tuning = true,
        s if s.starts_with("edit:") => actions.edit_part = Some(kb_ldraw::PartName::new(&s["edit:".len()..])),
        "esc" => actions.place_cancel = true,
        s if s.starts_with("colour:") => match s["colour:".len()..].parse::<u32>() {
            Ok(c) => actions.pal.colour = Some(kb_ldraw::ColorCode(c)),
            Err(_) => eprintln!("--ui-actions: bad {s}"),
        },
        s => {
            eprintln!("--ui-actions: unknown action {s}");
            tutorial_editor::trouble(format!("{s}: not an action the app takes"));
        }
    }
    *last = Some(a);
}

/// The palette dock's requests: thumbnails for tiles on screen, adding a part, favourites and the
/// colour (which also recolours the new part on the pointer, else the selection). Returns a note
/// for the user.
#[allow(clippy::too_many_arguments)]
fn palette_actions(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    settings: &mut settings::Settings,
    persist: bool,
    pal: &mut palette_ui::PaletteUi,
    thumbs: Option<&mut thumbs::Thumbs>,
    window: Option<&Window>,
    act: palette_ui::Actions,
) -> Option<String> {
    if let Some(t) = thumbs {
        // Tiles on screen without a texture, first seen first: from the disk cache or rendered,
        // on the thumbnail worker. Off-screen ones are dropped.
        let mut seen = std::collections::HashSet::new();
        let want = act.wanted.into_iter().filter(|k| !pal.textures.contains_key(k) && seen.insert(k.clone())).collect();
        t.want(want);
    }
    let mut note = None;
    let mut save = false;
    if let Some(name) = act.show_in_category
        && !pal.show_in_category(&settings.palette, &name)
    {
        note = Some(format!("{} is in no category of this sorting", name.stem()));
    }
    if let Some(name) = act.place {
        let line = kb_ldraw::format_line(&kb_ldraw::Line::Ref {
            color: pal.colour_for(&settings.palette, &name),
            xform: glam::DAffine3::IDENTITY,
            file: name.clone(),
        });
        m.start_place_new(r, lib, cache, store, "Add part", &[line]);
    }
    if let Some(name) = act.add {
        match m.add_part(r, lib, cache, store, &name, pal.colour_for(&settings.palette, &name)) {
            Ok(()) => {
                settings.palette.used_part(&name);
                save = true;
            }
            Err(e) => note = Some(format!("Could not add {}: {e}", name.stem())),
        }
    }
    if let Some(name) = act.replace.clone()
        && m.replace_target().is_ok()
    {
        // One part selected: in its place, joined as it was, its colour kept.
        pal.chosen = Some(name.clone());
        match m.replace_selected(r, lib, cache, store, &name) {
            Ok(done) => {
                settings.palette.used_part(&name);
                save = true;
                note = Some(done);
            }
            Err(e) => note = Some(e),
        }
    } else if let Some(name) = act.replace {
        // Several: each becomes it where it is, in the palette's own colour, not the part's most
        // common one.
        let colour = kb_ldraw::ColorCode(settings.palette.colour);
        match m.replace_selection(r, lib, cache, store, &name, colour) {
            Ok(0) => note = Some("Select the parts to replace first, then Alt+click the new part".into()),
            Ok(n) => {
                settings.palette.used_part(&name);
                save = true;
                note = Some(format!("Replaced {n} part{} with {}", if n == 1 { "" } else { "s" }, name.stem()));
            }
            Err(e) => note = Some(format!("Could not replace with {}: {e}", name.stem())),
        }
    }
    if let Some(name) = act.favourite {
        settings.palette.toggle_favourite(&name);
        save = true;
    }
    if let Some(on) = act.common_colours {
        settings.palette.common_colours = on;
        save = true;
    }
    if let Some(on) = act.bin_deplete {
        settings.palette.bin_deplete = on;
        save = true;
    }
    if let Some(id) = act.sorting {
        settings.palette.sorting = id;
        save = true;
    }
    if let Some(on) = act.common_first {
        settings.palette.common_first = on;
        save = true;
    }
    if let Some(on) = act.made_colours_only {
        settings.palette.made_colours_only = on;
        save = true;
    }
    if let Some(px) = act.tile {
        settings.palette.tile = px;
        save = true;
    }
    if let Some(on) = act.hide_decorated {
        settings.palette.hide_decorated = on;
        save = true;
    }
    if let Some((name, angle)) = &act.angle {
        settings.palette.set_angle(name, *angle);
        save = true;
    }
    let picked = act.import_path.or_else(|| {
        act.import_bin.then(|| {
            stall::step(stall::DIALOG);
            let picked = file_dialog(window).set_title("Import an LDCad parts bin").add_filter("LDCad parts bin", &["pbg"]).pick_file();
            stall::step("frame: after");
            picked
        })?
    });
    if let Some(path) = picked {
        match std::fs::read(&path) {
            Ok(bytes) => {
                let stem = path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
                let bin = kb_editor::partbin::PartBin::parse_pbg(&String::from_utf8_lossy(&bytes), &stem);
                let missing = palette_ui::BinView::of(&bin, lib, &settings.palette.overrides).missing.len();
                let mut msg = format!("Imported the parts bin {} ({} lines)", bin.name, bin.items.len());
                if missing > 0 {
                    msg.push_str(&format!("; {}", palette_ui::missing_note(missing)));
                }
                note = Some(msg);
                pal.show_bin(&bin.name);
                pal.bin_changed();
                let name = bin.name.clone();
                settings.palette.add_bin(bin);
                pal.open_resolver(&name, &settings.palette, lib, false);
                save = true;
            }
            Err(e) => note = Some(format!("Could not read {}: {e}", path.display())),
        }
    }
    if let Some(name) = act.remove_bin {
        settings.palette.remove_bin(&name);
        save = true;
    }
    if let Some(name) = act.resolve_bin {
        pal.open_resolver(&name, &settings.palette, lib, true);
    }
    if act.resolve_model {
        let name = m.model.loaded.path.file_name().map(|f| f.to_string_lossy().into_owned()).unwrap_or_default();
        pal.open_model_resolver(&name, &m.missing, &settings.palette, lib);
    }
    if act.update_moved {
        note = Some(match m.update_moved(r, lib, cache, store) {
            Ok(n) => format!(
                "{n} part{} now use{} the new number (Undo puts the old ones back).",
                if n == 1 { "" } else { "s" },
                if n == 1 { "s" } else { "" }
            ),
            Err(e) => format!("Could not update the moved parts: {e}"),
        });
    }
    if let Some(answers) = act.resolved_model {
        let left = answers.iter().filter(|(_, to)| to.is_none()).count();
        note = Some(match m.replace_missing(r, lib, cache, store, &answers) {
            Ok(n) => {
                let left =
                    if left == 0 { String::new() } else { format!("; {left} kind{} left missing", if left == 1 { "" } else { "s" }) };
                format!("Swapped {n} missing part{} for parts of the library{left} (Undo puts them back).", if n == 1 { "" } else { "s" })
            }
            Err(e) => format!("Could not swap the missing parts: {e}"),
        });
    }
    if let Some(answers) = act.resolved {
        for (part, to) in &answers {
            settings.palette.resolve_part(part, to.as_ref());
        }
        let used = answers.iter().filter(|(_, to)| to.is_some()).count();
        note = Some(format!("Missing parts: {used} resolved, {} left missing", answers.len() - used));
        pal.bin_changed();
        save = true;
    }
    if let Some(c) = act.colour {
        settings.palette.used_colour(c);
        save = true;
        // Placing a chain with links picked: the colour is theirs.
        let links = m.chain.as_ref().is_some_and(|s| !s.picked.is_empty());
        let done = if links {
            chain_ui::recolour(m, r, lib, cache, store, c.0)
        } else if m.recolour_placing(r, lib, c) {
            // A new part on the pointer: the colour is its own, the selected parts keep theirs.
            Ok(())
        } else {
            m.recolour_selection(r, lib, cache, store, c).map(|_| ())
        };
        if let Err(e) = done {
            note = Some(format!("Could not recolour: {e}"));
        }
    }
    if save
        && persist
        && let Err(e) = settings.save()
    {
        note = Some(format!("Could not save the palette settings: {e}"));
    }
    note
}

/// The tool keys (`tools`: the tools too, not only the grid and the overlap toggle; the keymap's).
fn tool_keys(ui: &egui::Ui, keys: &keymap::Keymap, overlap: bool, tools: bool, act: &mut UiActions) {
    use keymap::Cmd;
    ui.input(|i| {
        if tools {
            for (cmd, t) in [
                (Cmd::ToolSelect, gizmo::Tool::Select),
                (Cmd::ToolMove, gizmo::Tool::Move),
                (Cmd::ToolRotate, gizmo::Tool::Rotate),
                (Cmd::ToolSwing, gizmo::Tool::Swing),
                (Cmd::ToolConnect, gizmo::Tool::Connect),
            ] {
                if keys.pressed(i, cmd) {
                    act.set_tool = Some(t);
                }
            }
            if keys.pressed(i, Cmd::ToggleSelectParts) {
                act.toggle_select_parts = true;
            }
        }
        if keys.pressed(i, Cmd::TogglePickBodies) {
            act.toggle_pick_bodies = true;
        }
        if keys.pressed(i, Cmd::GridNext) {
            act.grid_step += 1;
        }
        if keys.pressed(i, Cmd::GridPrev) {
            act.grid_step -= 1;
        }
        if keys.pressed(i, Cmd::ToggleOverlap) {
            act.set_overlap = Some(!overlap);
        }
    });
}

/// Requests in the status bar's agents list.
const AGENT_LOG_SHOWN: usize = 40;

/// The status bar's agents item: whether agents may reach this window and whether one is
/// connected. A click opens the switch and what they asked last.
fn agents_status(ui: &mut egui::Ui, d: &UiData, act: &mut UiActions) {
    let key = d.keys.label(keymap::Cmd::ToggleAgents);
    let (colour, text, state) = match (d.agents_on, d.agents) {
        (false, _) => (theme::P.text_faint, String::new(), "Agents are shut out of this window".to_string()),
        (true, 0) => (theme::P.text_weak, String::new(), "Agents may reach this window; none is connected".to_string()),
        (true, 1) => (theme::P.warn, " Agent connected".to_string(), "An agent is connected to this window".to_string()),
        (true, n) => (theme::P.warn, format!(" {n} agents connected"), format!("{n} agents are connected to this window")),
    };
    let mut label = egui::text::LayoutJob::default();
    label.append(
        kit::icon::ROBOT,
        0.0,
        egui::TextFormat { font_id: egui::FontId::proportional(15.0), color: colour, ..Default::default() },
    );
    label.append(
        &text,
        0.0,
        egui::TextFormat { font_id: egui::FontId::proportional(theme::size::LABEL), color: colour, ..Default::default() },
    );
    let hover = match &key {
        Some(k) => format!("{state} · {k}: on or off · Click: what they asked"),
        None => format!("{state} · Click: what they asked"),
    };
    let button = ui.add(egui::Button::new(label).frame(false)).on_hover_text(hover);
    button.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, true, "Agents"));
    egui::Popup::menu(&button).close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside).show(|ui| {
        ui.set_width(460.0);
        egui::Frame::new().inner_margin(egui::Margin::same(theme::space::XL as i8)).show(ui, |ui| {
            ui.spacing_mut().item_spacing.y = theme::space::M;
            ui.horizontal(|ui| {
                ui.label(egui::RichText::new("AI agents").size(theme::size::HEADING).strong());
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let mut on = d.agents_on;
                    let text = if on { "Shut agents out" } else { "Let agents in" };
                    let mut b = kit::Btn::toggle(text, on).small();
                    if let Some(k) = &key {
                        b = b.key(k);
                    }
                    if ui.add(b).help("agents").clicked() {
                        on = !on;
                        act.toggle_agents = true;
                    }
                    let _ = on;
                });
            });
            ui.label(egui::RichText::new(&state).color(colour.gamma_multiply(1.0)));
            if let Some(id) = &d.agents_window {
                ui.weak(format!("Agents know this window as {id}. With several windows open, they pick one by its id."));
            }
            if d.agents_on && d.agents == 0 {
                ui.horizontal(|ui| {
                    ui.weak("To add this app to Claude Code, run the command once in a terminal.");
                    if ui.add(kit::Btn::secondary("Copy the command").small()).clicked() {
                        ui.ctx().copy_text(live::agent_command());
                    }
                });
            }
            ui.add_space(theme::space::M);
            ui.separator();
            ui.add_space(theme::space::M);
            if d.agent_log.is_empty() {
                ui.weak("No agent has asked anything since the app started.");
                return;
            }
            ui.horizontal(|ui| {
                ui.weak(format!("What they asked, the latest first ({} shown)", d.agent_log.len()));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.add(kit::Btn::secondary("Clear").small()).clicked() {
                        act.clear_agent_log = true;
                    }
                });
            });
            egui::ScrollArea::vertical().max_height(320.0).show(ui, |ui| {
                egui::Grid::new("agent log").num_columns(3).spacing([theme::space::XL, theme::space::M]).show(ui, |ui| {
                    for e in &d.agent_log {
                        let ago = e.at.elapsed().as_secs();
                        let ago = match ago {
                            0..=59 => format!("{ago} s ago"),
                            60..=3599 => format!("{} min ago", ago / 60),
                            _ => format!("{} h ago", ago / 3600),
                        };
                        ui.label(egui::RichText::new(ago).color(theme::P.text_faint).size(theme::size::SMALL));
                        let (mark, tone, note) = match &e.done {
                            None => ("…", theme::P.text_weak, "working on it".to_string()),
                            Some(Ok(())) => (kit::icon::CHECK, theme::P.ok, format!("answered in {:.1} s", e.took.as_secs_f32())),
                            Some(Err(why)) => (kit::icon::X, theme::P.error, format!("refused: {why}")),
                        };
                        ui.label(egui::RichText::new(mark).color(tone)).on_hover_text(&note);
                        let what: String = e.what.chars().take(90).collect();
                        let line =
                            ui.add(egui::Label::new(egui::RichText::new(what).font(egui::FontId::monospace(theme::size::MONO))).truncate());
                        line.on_hover_text(format!("{}\n{note}", e.what));
                        ui.end_row();
                    }
                });
            });
        });
    });
    // The times in an open list tick on.
    if egui::Popup::is_id_open(ui.ctx(), egui::Popup::default_response_id(&button)) {
        ui.ctx().request_repaint_after(std::time::Duration::from_secs(1));
    }
}

/// Keys while a part follows the cursor: Tab, Shift+Tab, the arrows, Esc.
fn place_keys(ui: &mut egui::Ui, act: &mut UiActions) {
    ui.input_mut(|i| {
        if i.consume_key(egui::Modifiers::SHIFT, egui::Key::Tab) {
            act.place_handle = true;
        }
        if i.consume_key(egui::Modifiers::NONE, egui::Key::Tab) {
            act.place_tab = true;
        }
        if i.consume_key(egui::Modifiers::NONE, egui::Key::ArrowRight) {
            act.place_roll += 1;
        }
        if i.consume_key(egui::Modifiers::NONE, egui::Key::ArrowLeft) {
            act.place_roll -= 1;
        }
        if i.consume_key(egui::Modifiers::NONE, egui::Key::ArrowUp) {
            act.place_tip += 1;
        }
        if i.consume_key(egui::Modifiers::NONE, egui::Key::ArrowDown) {
            act.place_tip -= 1;
        }
        if i.consume_key(egui::Modifiers::NONE, egui::Key::Escape) {
            act.place_cancel = true;
        }
    });
}

/// How a click (or a drag's first click) changes the selection: Ctrl toggles, Shift adds.
fn click_mode(m: egui::Modifiers) -> view::SelectMode {
    if m.command {
        view::SelectMode::Toggle
    } else if m.shift {
        view::SelectMode::Add
    } else {
        view::SelectMode::Replace
    }
}

/// A one-line banner at the bottom of the viewport.
/// How a drag moves the camera: the right button orbits (with Shift it pans, for a mouse with no
/// middle button), the middle pans. The left button never moves the camera: it selects and drags
/// parts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CameraDrag {
    Orbit,
    Pan,
}

pub fn camera_drag(ui: &egui::Ui, resp: &egui::Response) -> Option<CameraDrag> {
    let shift = ui.input(|i| i.modifiers.shift);
    if resp.dragged_by(egui::PointerButton::Middle) || (shift && resp.dragged_by(egui::PointerButton::Secondary)) {
        Some(CameraDrag::Pan)
    } else if resp.dragged_by(egui::PointerButton::Secondary) {
        Some(CameraDrag::Orbit)
    } else {
        None
    }
}

/// What the render will show: the rest of the view dimmed round the picture's frame, and its size.
fn render_frame(ui: &egui::Ui, rect: egui::Rect, p: &render::RenderPrefs) {
    let f = render::frame_in(rect, p);
    let shade = egui::Color32::from_black_alpha(110);
    let painter = ui.painter_at(rect);
    for r in [
        egui::Rect::from_min_max(rect.min, egui::pos2(rect.max.x, f.min.y)),
        egui::Rect::from_min_max(egui::pos2(rect.min.x, f.max.y), rect.max),
        egui::Rect::from_min_max(egui::pos2(rect.min.x, f.min.y), egui::pos2(f.min.x, f.max.y)),
        egui::Rect::from_min_max(egui::pos2(f.max.x, f.min.y), egui::pos2(rect.max.x, f.max.y)),
    ] {
        if r.is_positive() {
            painter.rect_filled(r, 0.0, shade);
        }
    }
    painter.rect_stroke(f.shrink(0.5), 0.0, egui::Stroke::new(1.0, egui::Color32::from_white_alpha(140)), egui::StrokeKind::Inside);
    let label = format!("Render {}×{}", p.width, p.height);
    // Bottom middle, clear of the axis marker and above the shortcut bar.
    let at = egui::pos2(f.center().x, f.max.y - 8.0 - keys_bar::HEIGHT * f32::from(f.max.y > rect.max.y - keys_bar::HEIGHT - 1.0));
    painter.text(at, egui::Align2::CENTER_BOTTOM, label, egui::FontId::proportional(12.0), egui::Color32::from_white_alpha(170));
}

/// The BETA pill in the top bar; its card says what that means.
/// **Build** and **Simulate**, the model's two workspaces.
fn workspace_switch(ui: &mut egui::Ui, m: &ModelView, parts_mode: bool, act: &mut UiActions) {
    let frame = egui::Frame::new().fill(theme::P.sunken).stroke(egui::Stroke::new(1.0, theme::P.border));
    frame.corner_radius(7.0).inner_margin(2.0).show(ui, |ui| {
        ui.spacing_mut().item_spacing.x = 2.0;
        ui.spacing_mut().button_padding.x = 16.0;
        // The chosen one is solid accent, like a primary button.
        let switch = |on: bool, text: &str| {
            if on {
                let label = egui::RichText::new(text).color(theme::P.on_accent).family(theme::strong());
                egui::Button::new(label).fill(theme::P.accent)
            } else {
                egui::Button::new(text).frame(false)
            }
            .corner_radius(5.0)
            // One width for both, chosen or not, so nothing shifts on a click.
            .min_size(egui::vec2(96.0, 0.0))
        };
        // From the right end of the row: Simulate comes first.
        if ui.add(switch(!m.build && !parts_mode, "Simulate")).help("build-simulate").clicked() {
            act.build = m.build.then_some(false);
            act.parts_mode = Some(false);
        }
        if ui.add(switch(m.build && !parts_mode, "Build")).help("build-simulate").clicked() {
            act.build = (!m.build).then_some(true);
            act.parts_mode = Some(false);
        }
    });
}

fn beta_badge(ui: &mut egui::Ui) {
    let text = egui::RichText::new("BETA").size(10.5).strong().color(theme::P.accent);
    let r = egui::Frame::new()
        .stroke(egui::Stroke::new(1.0, theme::P.accent))
        .corner_radius(8.0)
        .inner_margin(egui::Margin::symmetric(6, 0))
        .show(ui, |ui| ui.label(text))
        .response;
    r.on_hover_text("Kinebrick Studio is in beta: things can change between versions, and some changes may break what worked before. Keep copies of the models you care about.");
}

/// Inside a submodel: where you are (each level clickable), how many copies an edit changes,
/// *Make unique* and *Leave*, at top left of the view under the tool strip, beside the Select
/// tool's part / submodel toggle.
fn submodel_bar(ui: &mut egui::Ui, rect: egui::Rect, m: &ModelView, act: &mut UiActions) {
    let crumbs = m.breadcrumb();
    let area = egui::Rect::from_min_size(rect.left_top() + egui::vec2(52.0, 44.0), egui::vec2(rect.width() - 60.0, 28.0));
    ui.scope_builder(egui::UiBuilder::new().max_rect(area).layout(egui::Layout::left_to_right(egui::Align::Center)), |ui| {
        egui::Frame::new()
            .fill(theme::P.overlay_bg)
            .corner_radius(4.0)
            .inner_margin(egui::Margin::symmetric(6, 3))
            .show(ui, |ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                let last = crumbs.len() - 1;
                for (k, c) in crumbs.iter().enumerate() {
                    if k == last {
                        ui.strong(&c.name);
                    } else {
                        if ui.small_button(&c.name).on_hover_text("Leave to this level").clicked() {
                            act.leave = Some(k);
                        }
                        ui.weak("›");
                    }
                }
                let copies = crumbs[last].copies;
                ui.separator();
                if copies > 1 {
                    ui.colored_label(theme::P.warn, format!("{copies} copies: edits change all"));
                    if ui
                        .small_button("Make unique")
                        .help("submodels")
                        .on_hover_text("Give this copy a file of its own, so edits change it alone")
                        .clicked()
                    {
                        act.make_unique = true;
                    }
                } else {
                    ui.weak("used once");
                }
                if ui
                    .small_button("Release")
                    .help("make-submodel")
                    .on_hover_text("This copy's parts become loose parts of the level above, where they are")
                    .clicked()
                {
                    act.release_submodel = true;
                }
                if ui.small_button("Leave").on_hover_text("Back to the level above (Esc with nothing selected)").clicked() {
                    act.leave = Some(last - 1);
                }
            })
            .response
            .help("submodels");
    });
}

/// How near a flexible part's end grip the pointer must press to take it (points).
const GRIP_PICK: f32 = 12.0;

fn text_banner(ui: &egui::Ui, rect: egui::Rect, text: String) {
    let pos = egui::pos2(rect.center().x, rect.bottom() - 14.0 - keys_bar::HEIGHT);
    let font = egui::FontId::proportional(13.0);
    let galley = ui.painter().layout(text, font, ui.visuals().strong_text_color(), rect.width() - 40.0);
    let r = egui::Rect::from_center_size(pos - egui::vec2(0.0, galley.size().y * 0.5 - 6.0), galley.size() + egui::vec2(16.0, 8.0));
    ui.painter().rect_filled(r, 4.0, ui.visuals().extreme_bg_color.gamma_multiply(0.9));
    ui.painter().galley(r.min + egui::vec2(8.0, 4.0), galley, ui.visuals().strong_text_color());
}

/// What the moving set snaps to, and the keys, at the bottom of the view.
fn place_banner(ui: &egui::Ui, rect: egui::Rect, p: &view::Placing) {
    let grid = match p.grid {
        g if g <= 0.0 => "free",
        g if g < 2.0 => "1 LDU",
        g if g < 9.0 => "1 plate",
        g if g < 15.0 => "½ stud",
        _ => "1 stud",
    };
    let text = match p.snapped() {
        Some(c) => format!(
            "Snap {} of {} · {} connection{} · Tab: next · Shift+Tab: other connector · ←/→: turn · ↑/↓: tip · Alt: no snap · Esc: {}",
            p.pick % p.found.len().max(1) + 1,
            p.found.len(),
            c.matches,
            if c.matches == 1 { "" } else { "s" },
            if p.is_move() { "put back" } else { "drop" }
        ),
        None if p.followed && p.free => {
            format!(
                "Not snapping (Alt): on the {grid} grid (Shift: 1 LDU · Ctrl: 1 stud · both: 1 plate) · ←/→: turn · ↑/↓: tip · Esc: {}",
                if p.is_move() { "put back" } else { "drop" }
            )
        }
        None if p.followed => format!(
            "On the {grid} grid, nothing to connect to near the pointer (Shift: 1 LDU · Ctrl: 1 stud · both: 1 plate) · ←/→: turn · ↑/↓: tip · Esc: {}",
            if p.is_move() { "put back" } else { "drop" }
        ),
        None => "Move the pointer over the model to place it · Esc: drop".to_string(),
    };
    // The overlap check's word on where it lands.
    let text = match p.landing {
        Some(l) if l.blocked => format!("Overlap: nothing near fits, it drops here · {text}"),
        Some(l) if l.slid => format!("Overlap: slid to where it fits · {text}"),
        _ => text,
    };
    let pos = egui::pos2(rect.center().x, rect.bottom() - 14.0 - keys_bar::HEIGHT);
    let font = egui::FontId::proportional(13.0);
    let galley = ui.painter().layout_no_wrap(text, font, ui.visuals().strong_text_color());
    let r = egui::Rect::from_center_size(pos, galley.size() + egui::vec2(16.0, 8.0));
    ui.painter().rect_filled(r, 4.0, ui.visuals().extreme_bg_color.gamma_multiply(0.9));
    ui.painter().galley(r.min + egui::vec2(8.0, 4.0), galley, ui.visuals().strong_text_color());
}

/// The Build keys: delete, the clipboard, duplicate and the selection.
/// The keys of a G (or a Move or Rotate tool drag) in progress (see `view::Transform`).
fn transform_keys(ui: &egui::Ui, act: &mut UiActions) {
    ui.input(|i| {
        act.transform_free = i.modifiers.command;
        act.transform_fine = i.modifiers.shift;
        for (k, key) in [egui::Key::X, egui::Key::Y, egui::Key::Z].into_iter().enumerate() {
            // Not with Alt: Alt+X is X-ray, which works during a G.
            if i.key_pressed(key) && !i.modifiers.command && !i.modifiers.alt {
                act.transform_keys.push(TransformKey::Axis(k, i.modifiers.shift));
            }
        }
        for e in &i.events {
            if let egui::Event::Text(t) = e {
                act.transform_keys.extend(t.chars().filter(|c| c.is_ascii_digit() || *c == '.' || *c == '-').map(TransformKey::Char));
            }
        }
        if i.key_pressed(egui::Key::Backspace) {
            act.transform_keys.push(TransformKey::Char('\u{8}'));
        }
        if i.key_pressed(egui::Key::OpenBracket) {
            act.transform_keys.push(TransformKey::Step(-1));
        }
        if i.key_pressed(egui::Key::CloseBracket) {
            act.transform_keys.push(TransformKey::Step(1));
        }
        if i.key_pressed(egui::Key::C) && !i.modifiers.command {
            act.transform_keys.push(TransformKey::Connections);
        }
        if i.key_pressed(egui::Key::P) {
            act.transform_keys.push(TransformKey::Pivot);
        }
        act.transform_keep |= i.key_pressed(egui::Key::Enter);
        act.transform_cancel |= i.key_pressed(egui::Key::Escape) || i.pointer.secondary_clicked();
    });
}

fn build_keys(ui: &egui::Ui, m: &ModelView, keys: &keymap::Keymap, act: &mut UiActions) {
    use keymap::Cmd;
    let flexible = m.selected_curve().is_some();
    ui.input(|i| {
        // A selected flexible part: U / I a shorter or longer one (a hose: tighter or rounder).
        if flexible {
            if i.key_pressed(egui::Key::U) && !i.modifiers.command {
                act.curve_size = -1;
            } else if i.key_pressed(egui::Key::I) {
                act.curve_size = 1;
            }
        }
        if keys.pressed(i, Cmd::Delete) {
            act.delete = true;
        }
        if keys.pressed(i, Cmd::Duplicate) {
            act.duplicate = true;
        }
        if !m.selection.is_empty() {
            if keys.pressed(i, Cmd::SelectAttached) {
                act.select_attached = Some(false);
            } else if keys.pressed(i, Cmd::SelectAttachedAll) {
                act.select_attached = Some(true);
            } else if keys.pressed(i, Cmd::SelectSamePart) {
                act.action = Some(actions::ActionId::Same { part: true, colour: false });
            } else if keys.pressed(i, Cmd::SelectSamePartColour) {
                act.action = Some(actions::ActionId::Same { part: true, colour: true });
            } else if keys.pressed(i, Cmd::SelectSameColour) {
                act.action = Some(actions::ActionId::Same { part: false, colour: true });
            }
        }
        if keys.pressed(i, Cmd::SelectAll) {
            act.select_all = true;
        }
        if keys.pressed(i, Cmd::SelectNone) {
            // With nothing selected, Esc leaves the submodel being edited (one level).
            match &m.entered {
                Some(e) if m.selection.is_empty() => act.leave = Some(e.chain.len() - 1),
                _ => act.select_none = true,
            }
        }
        for e in &i.events {
            match e {
                egui::Event::Copy => act.copy = true,
                egui::Event::Cut => act.cut = true,
                egui::Event::Paste(text) => act.paste = Some(text.clone()),
                _ => {}
            }
        }
    });
}

/// Delete, copy, cut, paste, duplicate and the selection keys (Build mode). Returns whether the
/// model changed, and a note for the user.
/// The mode this frame's actions enter, if any (`modes`): Drive mode turned on, a tool chosen,
/// Edit connections, or an action that starts a session.
fn entering_mode(a: &UiActions, drive_mode: bool, m: Option<&view::ModelView>) -> Option<modes::Mode> {
    use actions::ActionId as Id;
    use modes::Mode;
    if a.toggle_drive && !drive_mode {
        return Some(Mode::Drive);
    }
    if let Some(t) = a.set_tool {
        return Some(Mode::Tool(t));
    }
    if matches!(a.links_set, Some(Some(_))) && m.is_some_and(|m| m.links.is_none()) {
        return Some(Mode::Links);
    }
    if a.chain_enter.is_some() {
        return Some(Mode::Chain);
    }
    if a.cam_driver.as_ref().is_some_and(|d| !d.is_empty()) || a.action == Some(Id::MakeCam) {
        return Some(Mode::Cam);
    }
    match a.action? {
        Id::WrapChain | Id::EditChain | Id::RepeatAlongChain => Some(Mode::Chain),
        Id::AddBand | Id::EditBand => Some(Mode::Band),
        Id::AddCurve(_) => Some(Mode::Curve),
        Id::EditCurve => Some(Mode::PointEdit),
        Id::TurnPivot => Some(Mode::Pivot),
        Id::EditConnections => Some(Mode::Links),
        _ => None,
    }
}

/// R with no joint to turn on: picks the connector to turn about, if the selection has any.
fn pick_turn_about(m: &mut view::ModelView) -> bool {
    let points = turn_about::points(m);
    m.turn_pick = (!m.selection.is_empty() && !points.is_empty()).then_some(points);
    m.turn_pick.is_some()
}

/// Ends the modes in `leave`, as Esc would: Drive mode off, the Select tool in the Connect
/// tool's place, an unfinished chain, band or hose dropped, a pivot turn put back.
#[allow(clippy::too_many_arguments)]
fn leave_modes(
    mut m: Option<&mut view::ModelView>,
    r: &mut Renderer,
    lib: Option<&Arc<Library>>,
    cache: &Arc<MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    drive_mode: &mut bool,
    tool: &mut gizmo::Tool,
    leave: &[modes::Mode],
) {
    use modes::Mode;
    for &mode in leave {
        match (mode, m.as_deref_mut(), lib) {
            (Mode::Drive, ..) => *drive_mode = false,
            (Mode::Tool(_), ..) => *tool = gizmo::Tool::Select,
            (Mode::Links, Some(m), _) => m.links = None,
            (Mode::PointEdit, Some(m), _) => {
                m.set_point_edit(false);
            }
            (Mode::Cam, Some(m), _) => {
                m.cam_driver.clear();
                m.cam_prompt = false;
            }
            (Mode::Chain, Some(m), Some(lib)) => chain_ui::cancel(m, r, lib, cache, store),
            (Mode::Band, Some(m), Some(lib)) => band_ui::cancel(m, r, lib, cache, store),
            (Mode::Curve, Some(m), Some(lib)) => curve_ui::cancel(m, r, lib, cache, store),
            (Mode::Pivot, Some(m), Some(lib)) => {
                let _ = m.end_pivot(r, lib, cache, store, false);
            }
            _ => {}
        }
    }
}

fn edit_actions(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    ctx: &egui::Context,
    actions: &mut UiActions,
) -> (bool, Option<String>) {
    if !m.build {
        return (false, None);
    }
    let mut note = None;
    if let Some(i) = actions.chain_click.take() {
        match chain_ui::click(m, r, lib, cache, store, i) {
            Ok(true) => return (true, None),
            // Not a wheel: the chain is kept, as a click away does.
            Ok(false) => chain_ui::keep(m, r),
            Err(e) => return (false, Some(format!("Could not change the chain: {e}"))),
        }
    }
    // A click (or a press that starts a drag) while a band or flexible part is being put in
    // keeps it, as Enter does.
    if actions.pick.is_some() {
        actions.band_keep |= m.band.is_some();
        actions.curve_keep |= m.curve.is_some();
    }
    if std::mem::take(&mut actions.band_keep) {
        band_ui::keep(m, r);
    }
    if std::mem::take(&mut actions.curve_keep) {
        curve_ui::keep(m, r);
    }
    if std::mem::take(&mut actions.curve_cancel) {
        curve_ui::cancel(m, r, lib, cache, store);
        return (true, None);
    }
    if actions.curve_size != 0 {
        let by = std::mem::take(&mut actions.curve_size);
        if let Err(e) = curve_ui::resize(m, r, lib, cache, store, by) {
            return (false, Some(format!("Could not change its length: {e}")));
        }
        return (true, None);
    }
    if std::mem::take(&mut actions.band_cancel) {
        band_ui::cancel(m, r, lib, cache, store);
        return (true, None);
    }
    if std::mem::take(&mut actions.band_mode) {
        if let Err(e) = band_ui::next_mode(m, r, lib, cache, store) {
            return (false, Some(format!("Could not change the band: {e}")));
        }
        return (true, None);
    }
    if actions.band_size != 0 {
        let by = std::mem::take(&mut actions.band_size);
        if let Err(e) = band_ui::resize(m, r, lib, cache, store, by) {
            return (false, Some(format!("Could not change the band: {e}")));
        }
        return (true, None);
    }
    if let Some(k) = actions.band_pick.take() {
        if let Err(e) = band_ui::set_size(m, r, lib, cache, store, k) {
            return (false, Some(format!("Could not change the band: {e}")));
        }
        return (true, None);
    }
    if actions.chain_size != 0 {
        let by = std::mem::take(&mut actions.chain_size);
        if let Err(e) = chain_ui::resize(m, r, lib, cache, store, by) {
            return (false, Some(format!("Could not change the chain: {e}")));
        }
        return (true, None);
    }
    if let Some(i) = actions.chain_enter.take() {
        chain_ui::enter_at(m, r, lib, i);
    }
    if let Some((k, mode)) = actions.chain_pick.take() {
        chain_ui::pick(m, r, k, mode);
    }
    if let Some((every, from)) = actions.chain_pattern.take()
        && let Some(s) = &mut m.chain
    {
        (s.every, s.from) = (every, from);
    }
    if std::mem::take(&mut actions.chain_pick_every)
        && let Some(s) = &m.chain
    {
        let (every, from) = (s.every, s.from);
        chain_ui::pick_every(m, r, every, from);
    }
    if std::mem::take(&mut actions.chain_pick_clear) {
        chain_ui::clear_pick(m, r);
    }
    if let Some(k) = actions.chain_source.take()
        && let Some(s) = &mut m.chain
    {
        s.source = chain_ui::Source { link: k, lines: None };
    }
    if std::mem::take(&mut actions.chain_copy) {
        if let Err(e) = chain_ui::copy(m, r, lib, cache, store) {
            return (false, Some(format!("Could not copy: {e}")));
        }
        return (true, None);
    }
    if let Some(part) = actions.chain_part.take() {
        if let Err(e) = chain_ui::set_part(m, r, lib, cache, store, &part) {
            return (false, Some(format!("Could not change the chain: {e}")));
        }
        return (true, None);
    }
    if actions.chain_cycle != 0 {
        let by = std::mem::take(&mut actions.chain_cycle);
        if let Err(e) = chain_ui::cycle_part(m, r, lib, cache, store, by) {
            return (false, Some(format!("Could not change the chain: {e}")));
        }
        return (true, None);
    }
    if let Some(part) = actions.chain_apply.take() {
        if let Err(e) = chain_ui::apply(m, r, lib, cache, store, part.as_deref()) {
            return (false, Some(format!("Could not change the links: {e}")));
        }
        return (true, None);
    }
    if std::mem::take(&mut actions.chain_keep) {
        chain_ui::keep(m, r);
    }
    if std::mem::take(&mut actions.chain_cancel) {
        chain_ui::cancel(m, r, lib, cache, store);
        return (true, None);
    }
    // Bands and chains go into the submodel their parts are in (`helper_home`); these start in
    // the main model.
    if m.within().is_some()
        && matches!(
            actions.action,
            Some(
                actions::ActionId::RepeatAlongChain
                    | actions::ActionId::AddString
                    | actions::ActionId::AddCurve(_)
                    | actions::ActionId::FitShock
            )
        )
    {
        actions.action = None;
        let why = match m.entered {
            Some(_) => {
                "Strings, hoses and shocks start in the main model: leave the submodel (Esc), add it there and make the submodel after."
            }
            None => "Strings, hoses and shocks start in the main model: select parts of it, not of a submodel.",
        };
        return (false, Some(why.to_string()));
    }
    match actions.action.take() {
        Some(actions::ActionId::FitShock) => match shock_ui::fit(m, r, lib, cache, store) {
            Ok(note) => return (true, Some(note)),
            Err(e) => return (false, Some(format!("Could not fit the shock: {e}"))),
        },
        Some(actions::ActionId::FitUJoint) => match ujoint_ui::fit(m, r, lib, cache, store) {
            Ok(note) => return (true, Some(note)),
            Err(e) => return (false, Some(format!("Could not fit the universal joint: {e}"))),
        },
        Some(actions::ActionId::EditCurve) => {
            if m.set_point_edit(true).is_none() {
                note = Some("Select a hose or tube first.".to_string());
            }
        }
        Some(actions::ActionId::SplitValve) => match valve_ui::split(m, r, lib, cache, store) {
            Ok(note) => return (true, Some(note)),
            Err(e) => return (false, Some(format!("Could not split the valve: {e}"))),
        },
        Some(actions::ActionId::ConvertLdcadCables) => match ldcad_cable_ui::convert(m, r, lib, cache, store) {
            Ok(note) => return (true, Some(note)),
            Err(e) => return (false, Some(format!("Could not make the cables editable: {e}"))),
        },
        Some(actions::ActionId::ConvertPneumatics) => match pneumatic_convert::convert(m, r, lib, cache, store) {
            Ok(note) => return (true, Some(note)),
            Err(e) => return (false, Some(format!("Could not convert the pneumatics: {e}"))),
        },
        Some(actions::ActionId::MakePiecesWhole) => match shock_convert::whole_note(m, r, lib, cache, store, None) {
            Some(note) => return (true, Some(note)),
            None => return (false, Some("No loose pieces to make whole.".to_string())),
        },
        Some(actions::ActionId::ConvertFlexAxles) => match flex_axle_convert::convert(m, r, lib, cache, store) {
            Some(Ok(note)) => return (true, Some(note)),
            Some(Err(e)) => return (false, Some(format!("Could not convert the flexible axles: {e}"))),
            None => return (false, Some("No LDCad flexible axles to convert.".to_string())),
        },
        Some(actions::ActionId::AddCurve(kind)) => match curve_ui::add(m, r, lib, cache, store, kind) {
            Ok(()) => return (true, None),
            Err(e) => return (false, Some(format!("Could not bend it in: {e}"))),
        },
        Some(actions::ActionId::AddString) => match string_ui::add(m, r, lib, cache, store) {
            Ok(note) => return (true, Some(note)),
            Err(e) => return (false, Some(format!("Could not add a string: {e}"))),
        },
        Some(actions::ActionId::AddBand) => match band_ui::add(m, r, lib, cache, store) {
            Ok(()) => return (true, None),
            Err(e) => return (false, Some(format!("Could not add a band: {e}"))),
        },
        Some(actions::ActionId::WrapChain) => match chain_ui::wrap(m, r, lib, cache, store) {
            Ok(()) => return (true, None),
            Err(e) => return (false, Some(format!("Could not wrap: {e}"))),
        },
        Some(actions::ActionId::EditBand) => {
            if let Err(e) = band_ui::edit(m, r) {
                note = Some(format!("Could not edit the band: {e}"));
            }
        }
        Some(actions::ActionId::EditChain) => {
            if let Err(e) = chain_ui::edit(m, r, lib) {
                note = Some(format!("Could not edit the chain: {e}"));
            }
        }
        Some(actions::ActionId::RepeatAlongChain) => {
            if let Err(e) = chain_ui::repeat(m, r, lib) {
                note = Some(format!("Could not repeat along the chain: {e}"));
            }
        }
        Some(actions::ActionId::Attached(every)) => actions.select_attached = Some(every),
        Some(actions::ActionId::Hanging) => {
            if let Some(i) = m.selected {
                m.select_hanging(r, i);
            }
        }
        Some(actions::ActionId::Same { part, colour }) => {
            let before = m.selection.len();
            m.select_same(r, part, colour);
            note = Some(format!("Added {} parts", m.selection.len().saturating_sub(before)));
        }
        Some(actions::ActionId::TurnPivot) => {
            if let Err(e) = m.start_pivot() {
                note = Some(if pick_turn_about(m) {
                    "No joint to turn it on: click the pin, hole, axle or stud to turn about.".into()
                } else {
                    e
                });
            }
        }
        Some(actions::ActionId::EditConnections) => m.links = Some(links::Mode { focus: m.selected, ..Default::default() }),
        // (Taken where its mode is entered: the driver is what was selected then.)
        Some(actions::ActionId::MakeCam) => {}
        Some(actions::ActionId::MakeSubmodel) => match m.cannot_make_submodel() {
            Some(why) => note = Some(why),
            None => actions.ask_submodel = true,
        },
        Some(actions::ActionId::ReleaseSubmodel) => actions.release_submodel = true,
        Some(actions::ActionId::MakeUnique) => match m.make_selected_unique(r, lib, cache, store, "Make unique", None) {
            Ok(names) if !names.is_empty() => {
                return (
                    true,
                    Some(format!("Now {}: edits change {} alone.", names.join(", "), if names.len() == 1 { "it" } else { "each" })),
                );
            }
            Ok(_) => note = Some("The selected submodels are used once already.".to_string()),
            Err(e) => return (false, Some(format!("Could not make it unique: {e}"))),
        },
        Some(actions::ActionId::Replace) => {
            let Some(new) = m.replace_with.clone() else { return (false, Some("Choose the new part in the Palette first.".to_string())) };
            return match m.replace_selected(r, lib, cache, store, &new) {
                Ok(done) => (true, Some(done)),
                Err(e) => (false, Some(e)),
            };
        }
        Some(actions::ActionId::Duplicate) => actions.duplicate = true,
        Some(actions::ActionId::Delete) => actions.delete = true,
        Some(actions::ActionId::FreezeModel) => actions.freeze_model = true,
        Some(actions::ActionId::Detach) => match m.detach_selection(r, lib, cache, store) {
            Ok(true) => return (true, None),
            Ok(false) => note = Some("No helper is selected (its generated parts select together).".to_string()),
            Err(e) => return (false, Some(format!("Could not detach: {e}"))),
        },
        None => {}
    }
    // Select these instances (the Physics tab's Select them).
    if let Some(set) = actions.select_instances.take() {
        m.select_box(r, &set, view::SelectMode::Replace);
    }
    if actions.select_all {
        let all = (0..m.model.loaded.scene.instances.len()).filter(|&i| !m.hidden.contains(&i) && m.pickable(i)).collect();
        let primary = m.selected;
        m.set_selection(r, all, primary);
    }
    if actions.select_none {
        m.set_selection(r, Default::default(), None);
    }
    if let Some(every) = actions.select_attached {
        if m.model.conn.is_none() {
            note = Some("Connections are still being found; try again in a moment.".to_string());
        }
        m.select_attached(r, every);
    }
    if actions.copy || actions.cut {
        let lines = m.copy_selection();
        if !lines.is_empty() {
            ctx.copy_text(lines.join("\r\n") + "\r\n");
        }
    }
    // A paste or a duplicate picks the copies up: they follow the cursor until a click.
    // *Paste as unique copy* gives the pasted submodels files of their own once they are down.
    if std::mem::take(&mut actions.paste_unique) {
        m.paste_unique = true;
    }
    if let Some(text) = actions.paste.take()
        && let label = if std::mem::take(&mut m.paste_unique) { view::PASTE_UNIQUE } else { "Paste" }
        && !m.start_place_new(r, lib, cache, store, label, &[text])
    {
        note = Some("The clipboard holds no LDraw part lines.".to_string());
    }
    if actions.duplicate {
        let lines = m.copy_selection();
        m.start_place_new(r, lib, cache, store, "Duplicate", &lines);
    }
    let done = if actions.cut || actions.delete { m.delete_selection(r, lib, cache, store) } else { Ok(false) };
    match done {
        Ok(changed) => (changed, note),
        Err(e) => (false, Some(format!("Could not edit: {e}"))),
    }
}

/// What a save confirmation is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SaveKind {
    /// The placement check's fixes (Placement check section).
    Fixes,
    /// Every change (Save, Ctrl+S).
    Model,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RecoverChoice {
    Recover,
    /// Delete the copy.
    Discard,
    /// Keep the copies and ask on the next start.
    Later,
}

/// A recovery copy found at start, as a note in the bottom right corner that blocks nothing:
/// recover it, delete it, or dismiss it (asked again on the next start).
fn recover_dialog(ui: &egui::Ui, e: &autosave::Entry, count: usize, choice: &mut Option<RecoverChoice>) {
    egui::Area::new(ui.scope_id().with("recover_note"))
        .anchor(egui::Align2::RIGHT_BOTTOM, egui::vec2(-12.0, -40.0))
        .order(egui::Order::Foreground)
        .show(ui.ctx(), |ui| {
            kit::window_frame().show(ui, |ui| {
                ui.set_max_width(340.0);
                let (name, full) = match &e.original {
                    Some(p) => (
                        p.file_name().map_or_else(|| p.display().to_string(), |n| n.to_string_lossy().into_owned()),
                        p.display().to_string(),
                    ),
                    None => ("an untitled model".to_string(), "an untitled model".to_string()),
                };
                ui.horizontal(|ui| {
                    kit::text(ui, format!("Unsaved changes to {name} ({}) were kept.", autosave::age(e)), theme::P.text)
                        .on_hover_text(format!("Kinebrick Studio closed without saving {full}. A recovery copy is kept."));
                    if ui.add(kit::IconBtn::new(kit::icon::X, "Dismiss: asked again on the next start")).clicked() {
                        *choice = Some(RecoverChoice::Later);
                    }
                });
                ui.add_space(theme::space::L);
                ui.horizontal(|ui| {
                    if ui.add(kit::Btn::danger("Delete the copy").small()).clicked() {
                        *choice = Some(RecoverChoice::Discard);
                    }
                    if count > 1 {
                        kit::text(ui, format!("{} more", count - 1), theme::P.text_weak);
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.add(kit::Btn::primary("Recover").small()).clicked() {
                            *choice = Some(RecoverChoice::Recover);
                        }
                    });
                });
            });
        });
}

/// What a save says of the tabs left behind the files it wrote.
fn behind_note(tabs: &[String]) -> String {
    match tabs {
        [] => String::new(),
        _ => format!(" {} uses a file saved here and has unsaved changes, so it still shows the old one.", tabs.join(", ")),
    }
}

/// Saving into the model file: asked inside the window, like `discard_dialog`.
fn save_dialog(ui: &egui::Ui, kind: SaveKind, text: &str, save: &mut bool, cancel: &mut bool) {
    egui::Modal::new(ui.scope_id().with("save_dialog")).frame(kit::dialog_frame()).show(ui.ctx(), |ui| {
        ui.set_width(460.0);
        kit::dialog_title(
            ui,
            match kind {
                SaveKind::Fixes => "Save the placement fixes?",
                SaveKind::Model => "Save the model?",
            },
        );
        kit::text(ui, text, theme::P.text);
        let a = kit::DialogButtons::new(kit::Btn::primary("Save")).show(ui);
        *save |= a.confirm;
        *cancel |= a.cancel;
    });
}

/// Recomputes the problem list, naming parts by their library description.
fn refresh_named_problems(m: &mut ModelView, lib: &Library) {
    let names: Vec<kb_ldraw::PartName> =
        (0..m.model.conn.as_ref().map_or(0, |c| c.parts.len()) as u32).map(|p| m_scene_name(m, p)).collect();
    m.refresh_problems(&|p| part_label(lib, names[p as usize].clone()));
}

/// `--export-clean`: the model file at `model` written to `out` with no `0 !KINEBRICK` lines.
fn export_clean_file(model: &std::path::Path, out: &std::path::Path) -> Result<(), String> {
    let text = kb_ldraw::read_model(model, &|_| None)?;
    let (doc, _) = kb_ldraw::parse_document(&text.bytes);
    std::fs::write(out, kb_ldraw::write_document(&kb_mesh::edit::without_kinebrick(&doc))).map_err(|e| format!("{}: {e}", out.display()))
}

/// A native file dialog owned by the window (when there is one): it opens over the window and
/// keeps it disabled while open, never behind it, where the window would seem to hang.
fn file_dialog(window: Option<&Window>) -> rfd::FileDialog {
    let d = rfd::FileDialog::new();
    match window {
        Some(w) => d.set_parent(w),
        None => d,
    }
}

fn pick_file(window: Option<&Window>) -> Option<PathBuf> {
    stall::step(stall::DIALOG);
    let picked = file_dialog(window).add_filter("LDraw or Studio model", &["ldr", "mpd", "dat", "l3b", "io"]).pick_file();
    stall::step("frame: after");
    picked
}

/// A key pressed during a G or a tool drag.
#[derive(Debug, Clone, Copy, PartialEq)]
enum TransformKey {
    /// X, Y, Z (0, 1, 2), with Shift.
    Axis(usize, bool),
    /// A digit, the point, minus, or Backspace ('\u{8}').
    Char(char),
    Step(i32),
    Connections,
    Pivot,
}

/// What a select-linked key over a part does (Blender's L and Shift+L, and Alt+L).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LinkPick {
    /// L: add the part and every part linked to it.
    Add,
    /// Shift+L: take them out.
    Remove,
    /// Alt+L: the part's body and what hangs from it, in place of the selection.
    Hanging,
}

#[derive(Default)]
struct UiActions {
    /// Checks: add BrickLink Studio's parts folder (this one) to the library as extra parts.
    add_studio_parts: Option<PathBuf>,
    /// A Build action from the context bar, the right-click menu, the palette or its key.
    action: Option<actions::ActionId>,
    /// Edit connections mode: enter it as given (`Some(None)`: leave).
    links_set: Option<Option<links::Mode>>,
    /// Edit connections: open this link menu (`Some(None)`: close it).
    links_menu: Option<Option<links::Menu>>,
    /// Edit connections: a click on a part (sent as a pick), and whether it was a double-click.
    links_pick: Option<(egui::Pos2, bool)>,
    /// The Mechanics pane's Connections tab drew this frame (its markers show while it does).
    conn_tab_shown: bool,
    /// Edit connections: *Close parts only* on or off.
    links_close: Option<bool>,
    /// Bring this pane's tab to the front (opening it if closed).
    show_pane: Option<dock::Pane>,
    /// Edit connections is on: the pointer's target pixel over the view (`None`: elsewhere).
    link_hover: Option<Option<(u32, u32)>>,
    /// The Connect tool is on: the pointer's target pixel over the view.
    connect_hover: Option<(u32, u32)>,
    /// The grab had Alt held (a hanging part moves freely instead of swinging).
    grab_free: bool,
    /// Placing a band: keep it (Enter), take it off (Esc), a smaller or larger belt (`U`, `I`).
    band_keep: bool,
    band_cancel: bool,
    band_size: i32,
    /// The belt picked in the band banner's dropdown (its index in the family).
    band_pick: Option<usize>,
    /// `M` while a band goes in: belt, spring, or decided from its anchors, in turn.
    band_mode: bool,
    /// Placing a flexible axle or hose: keep it (Enter), take it off (Esc), shorter or longer
    /// (`U`, `I`).
    curve_keep: bool,
    curve_cancel: bool,
    curve_size: i32,
    /// Placing a chain: keep it (Enter) or take it off (Esc), a link fewer or more (`U`, `I`).
    chain_keep: bool,
    chain_size: i32,
    chain_cancel: bool,
    /// Placing a chain: an instance clicked (flip or add a wheel).
    chain_click: Option<usize>,
    /// Placing a chain: its link part (the banner's list), the next or previous one (Tab), a
    /// the picked links' part (`None`: the chain's own part again).
    chain_part: Option<String>,
    chain_cycle: i32,
    chain_apply: Option<Option<String>>,
    /// Placing a chain: link K picked as a click with that mode does (scripts), *Pick every*'s
    /// n and start link (and pick them: `chain_pick_every`), no link picked.
    chain_pick: Option<(u32, view::SelectMode)>,
    /// A double-click on part N (scripts): a chain link opens the chain with it picked.
    chain_enter: Option<usize>,
    chain_pattern: Option<(u32, u32)>,
    chain_pick_every: bool,
    chain_pick_clear: bool,
    /// Placing a chain: the link whose parts are copied, and copy them to the picked links.
    chain_source: Option<u32>,
    chain_copy: bool,
    open_dialog: bool,
    frame_all: bool,
    /// Show these graph parts in X-ray: select them, X-ray on and the camera on them (a part held
    /// back while playing, so it can be fixed by hand).
    xray_parts: Option<Vec<u32>>,
    /// The follow camera on, off, or turning with its part.
    follow: Option<follow_cam::Act>,
    camera_moved: bool,
    /// Pick request in target pixels.
    pick: Option<(u32, u32)>,
    /// 3D viewport (central panel) in target pixels.
    viewport: Option<Viewport>,
    toggle_play: bool,
    /// Build: stop playing the timeline and put the parts back (Esc, or the banner's Stop).
    stop_build_play: bool,
    reset_sim: bool,
    /// Simulate: write the current pose into the model.
    keep_pose: bool,
    /// Build, editing a hose's, tube's or cable's points: its Relax is held (button or key).
    relax_hold: bool,
    /// Drive mode on or off (scripted runs).
    toggle_drive: bool,
    /// Save in place without the dialog (scripted runs).
    save_now: bool,
    /// *Pick linked* (L, Shift+L) or *What hangs from it* (Alt+L) on the part under this pixel.
    link_at: Option<((f32, f32), LinkPick)>,
    /// The pose box let go of a value: the selected part's position and rotation (degrees).
    pose_set: Option<(glam::DVec3, view::Turned)>,
    /// A tool button clicked, and a gizmo handle grabbed at a pixel.
    set_tool: Option<gizmo::Tool>,
    /// The toolbar's grid and overlap toggle; `[` / `]` step the grid preset.
    set_grid: Option<kb_editor::grid::Grid>,
    set_overlap: Option<bool>,
    /// Let agents in, or shut them out (the status bar's switch and its key).
    toggle_agents: bool,
    clear_agent_log: bool,
    grid_step: i32,
    /// The Select tool's toggle (or its key): a click takes only the part, or its submodel.
    set_select_parts: Option<bool>,
    toggle_select_parts: bool,
    /// The Select tool's Body toggle (or its key, a body row, the Selection pane's body line): a
    /// click takes the part's whole body, or the part.
    set_pick_bodies: Option<bool>,
    toggle_pick_bodies: bool,
    /// The View menu's context bar switch.
    set_context_bar: Option<bool>,
    /// The View menu's *Dim the rest in a submodel*.
    set_dim_outside: Option<bool>,
    set_anti_aliasing: Option<bool>,
    set_auto_quality: Option<settings::AutoQuality>,
    /// The View menu's *Line width*: (for the Rendered view, points).
    set_edge_width: Option<(bool, f32)>,
    /// The View menu's UI size, or its keys.
    set_ui_scale: Option<f32>,
    /// The View menu's background colour (sRGB).
    set_background: Option<[u8; 3]>,
    /// The View menu's world map for the Rendered view.
    set_world: Option<String>,
    /// View › Rendered look's floor and backdrop (sRGB).
    set_floor: Option<[u8; 3]>,
    set_backdrop: Option<[u8; 3]>,
    /// View › Rendered look's *Backdrop shows the light* and *Shadow catcher*.
    set_backdrop_map: Option<bool>,
    set_shadow_catcher: Option<bool>,
    /// View › Rendered look's *Open .hdr…*.
    open_hdr: bool,
    /// `--ui-actions render:…`.
    render_to: Option<(String, PathBuf)>,
    /// `--ui-actions install-ffmpeg`, `cancel-ffmpeg`.
    install_ffmpeg: bool,
    cancel_ffmpeg: bool,
    /// H, Shift+H, Alt+H.
    hide: Option<view::Hide>,
    /// A double-click in the view: the pick enters the submodel under it.
    pick_enter: bool,
    /// A double-click in Build (pixels): on the selected flexible part's path it adds a point, on
    /// a point's grip it takes it away (else the pick goes on as a double-click does).
    curve_point: Option<(f32, f32)>,
    /// `--ui-actions curvepoint:F`: the same, at share F of the selected part's path.
    curve_point_frac: Option<f64>,
    /// Box select let go here (target pixels); `true`: Alt held, parts behind others count too.
    box_end: Option<((f32, f32), bool)>,
    /// `--ui-actions box:…`: the box's first corner (it replaces the selection).
    box_from: Option<(f32, f32)>,
    /// Leave the entered submodel up to this breadcrumb level (Esc: one level).
    leave: Option<usize>,
    /// The breadcrumb's *Make unique*.
    make_unique: bool,
    /// *Paste as unique copy* asked for the clipboard: the paste it brings makes its submodels unique.
    paste_unique: bool,
    /// The selection may become a submodel: ask its name.
    ask_submodel: bool,
    /// The name dialog's OK: the selection becomes this submodel.
    make_submodel: Option<String>,
    release_submodel: bool,
    /// File › Append model…, and `--ui-actions append:<file>`.
    append_dialog: bool,
    append_path: Option<PathBuf>,
    gizmo_start: Option<(gizmo::Handle, (f32, f32))>,
    /// Editing a tube's points: the point clicked (its arrows show), and one of its arrows
    /// grabbed at a pixel (`--ui-actions pointaxis:K:A`: point K's arrow A, at the point).
    point_focus: Option<usize>,
    point_axis: Option<(usize, (f32, f32))>,
    point_axis_script: Option<usize>,
    /// R (rings) or G (arrows) while a tube's point carries the handles.
    point_turn: Option<bool>,
    /// A Bézier handle's tip of that point grabbed (`true`: the one out) at a pixel
    /// (`--ui-actions pointhandle:K:S`: point K's tip S, 0 in 1 out, at the tip).
    point_handle: Option<(bool, (f32, f32))>,
    point_handle_script: Option<bool>,
    /// A flexible part's or a shock's end grip pressed (and where), the pointer while it drags
    /// (`--ui-actions endsnap:K`: onto the shock end's K-th ringed pin, the reachable ones
    /// first), letting go, Esc.
    end_grip: Option<(view::Grip, Option<(f32, f32)>)>,
    /// The Connect tool's request.
    connect: Option<connect_ui::Act>,
    /// Turning about a connector: R's pick, or the Rotate tool's dot.
    turn_about: Option<turn_about::Act>,
    end_pointer: Option<(f32, f32)>,
    /// `--ui-actions enddragat:x;y;z`: the held grip dragged to where that model point is on screen.
    end_world: Option<glam::DVec3>,
    end_snap: Option<usize>,
    end_release: bool,
    end_cancel: bool,
    /// N while editing a flexible part's points: a new point following the pointer.
    new_point: bool,
    /// Enter or Esc while editing a flexible part's points (nothing held): editing ends.
    point_edit_done: bool,
    /// G (or a gizmo handle): start moving or turning at this pixel; while one runs, its keys, the pointer
    /// (with Ctrl, Shift held), and keep or put back.
    transform_start: Option<(view::TransformMode, (f32, f32))>,
    transform_keys: Vec<TransformKey>,
    transform_pointer: Option<(f32, f32)>,
    transform_free: bool,
    transform_fine: bool,
    transform_keep: bool,
    transform_cancel: bool,
    /// *Turn on pivot*: start (R), the pointer while turning (with Ctrl, Alt), keep or put back.
    pivot_start: bool,
    pivot_pointer: Option<(f32, f32)>,
    pivot_fine: bool,
    pivot_free: bool,
    pivot_keep: bool,
    pivot_cancel: bool,
    /// Close the loop this hanging part reaches (scripted runs: a swing let go where it is).
    close_at: Option<usize>,
    run_motors: bool,
    /// Interference: sweep one driver turn, or switch the live check.
    sweep: bool,
    toggle_live_check: bool,
    /// Physics tab: look for every cam (**Find cams**).
    find_cams: bool,
    /// The Motion card's **Find range**: measure how far this body moves each way, and save it as
    /// its `LIMIT` line.
    find_range: Option<u32>,
    /// Physics tab, **Make cam**: the driver parts picked (instance indices; empty clears).
    cam_driver: Option<Vec<usize>>,
    /// **Make cam** from the menu: the driver (instance indices; empty asks for it), with the
    /// parts selected next completing the cam.
    cam_prompt: Option<Vec<usize>>,
    /// Esc while a cam is being made: the driver is dropped.
    cam_cancel: bool,
    /// Said in the status line (what **Make cam** did).
    cam_note: Option<String>,
    /// Focus a problem (`Some(None)` leaves focus).
    focus: Option<Option<usize>>,
    isolation: Option<view::Isolation>,
    /// Set an ideal driver: (body, rad/s).
    drive: Option<(kb_mech::BodyId, f64)>,
    undrive: Option<kb_mech::BodyId>,
    /// Run a pump as a motor (its graph part; true) or stop (false): its track.
    pump_motor: Option<(u32, bool)>,
    /// Drive mode: a drag started at this pixel, the pointer while it lasts, and its end.
    grab: Option<(f32, f32)>,
    drag_pointer: Option<(f32, f32)>,
    /// Drive drags: the speed or steps the held modifiers ask for.
    drag_pace: drag::Pace,
    release: bool,
    /// Placement check: run it, focus a row (`Some(None)` leaves focus), choose for a row,
    /// accept every safe row, preview before/after, save (`true`: in place, `false`: a copy).
    snap_check: bool,
    snap_focus: Option<Option<usize>>,
    snap_choose: Option<(usize, view::SnapChoice)>,
    snap_accept_all: bool,
    /// Put back the last applied batch of fixes.
    snap_undo: bool,
    snap_after: Option<bool>,
    /// The focused problem's Before/After.
    problem_after: Option<bool>,
    snap_save: Option<bool>,
    /// Model diff: pick the earlier version, focus a row (`Some(None)` leaves focus), preview
    /// before/after, ghost unchanged parts, stop comparing.
    compare_dialog: bool,
    /// Help › About: show the splash.
    about: bool,
    /// Help › Report a problem….
    report_problem: bool,
    /// Help › Check for updates.
    check_updates: bool,
    /// File › Open recent: the model to open, or clear the list.
    open_recent: Option<PathBuf>,
    /// *File > Examples*: the example to open a working copy of.
    open_example: Option<PathBuf>,
    /// Help › Tutorials: the tutorial to start (its id).
    start_tutorial: Option<String>,
    /// Help › Tutorials › New tutorial… (ask its name), the name given, Edit tutorial, and what
    /// the Tutorial editor's pane asked.
    new_tutorial: bool,
    make_tutorial: Option<String>,
    edit_tutorial: Option<String>,
    tutor_asks: Option<tutorial_editor::Asks>,
    tutor_reopen: Option<PathBuf>,
    tutor_tour: Option<String>,
    clear_recent: bool,
    diff_focus: Option<Option<usize>>,
    diff_after: Option<bool>,
    diff_ghost: Option<bool>,
    diff_close: bool,
    /// Settings dialog: open it, or save its edits (closing without saving drops them).
    open_settings: bool,
    toggle_snap_tuning: bool,
    open_render: bool,
    save_settings: bool,
    /// The Settings dialog's Parts library section.
    library: library_ui::Actions,
    /// Ball run: start one (with the Balls section's options), or stop it.
    balls_start: bool,
    balls_stop: bool,
    /// The Balls tab changed the ball settings (saved at once).
    ball_physics: Option<kb_physics::BallPhysics>,
    /// Show or hide the ball-run helpers while balls run (saved).
    ball_helpers: Option<bool>,
    /// Freeze model: the parts where they have moved to and the balls as parts (one undo step).
    freeze_model: bool,
    /// A cached ball run's play head moved to this time (s).
    ball_seek: Option<f64>,
    /// Start a run and ask where to pour even if a setup is saved.
    balls_choose: bool,
    /// Picking where to pour: a click in the view (target pixels), the detected input (Enter),
    /// or cancel (Esc).
    pour_click: Option<(f32, f32)>,
    pour_detected: bool,
    pour_cancel: bool,
    /// Adjusting the draft: a box changed (which, new box), a box selected, use the saved setup,
    /// back to clicking, start.
    pour_zone: Option<(usize, kb_physics::Zone)>,
    pour_select: Option<usize>,
    pour_saved: bool,
    pour_pick_again: bool,
    pour_start: bool,
    /// The bin the sink is shown as (`Some(None)`: none), chosen from a file, put at the outfeed.
    pour_bin: Option<Option<kb_physics::SinkBin>>,
    pour_bin_file: bool,
    pour_outfeed: bool,
    /// *Real motors*: the mode, the power unit and the motors' settings.
    controls: controls_ui::Act,
    /// The Timeline pane's requests.
    timeline: timeline_ui::Act,
    /// Connections list: a new override set to apply, Undo, and what the pointer is on.
    connections_set: Option<kb_connect::Overrides>,
    /// The undo label for `connections_set` (`Connections` when unset).
    connections_label: Option<&'static str>,
    /// Slides with the body nudged into the middle of its opening first.
    fit_slide: Option<mech_panel::FitSlide>,
    /// The floor path tool's requests.
    path: Option<path_draw::Act>,
    /// Settle these near misses connected for the simulation (`ConnView::auto_connected`) in
    /// the model: write their moves, or (true) mark them to stay apart.
    auto_connected_apply: Option<(Vec<usize>, bool)>,
    connections_undo: bool,
    /// *Turn to mesh*: gear parts (scene instances) to turn, each by its turn in model space.
    mesh_turns: Option<Vec<(usize, glam::DAffine3)>>,
    /// The palette dock's requests.
    pal: palette_ui::Actions,
    parts: parts_ui::Actions,
    source: source_ui::Actions,
    /// The Program pane's requests (and the view menu's *Program this hub…*).
    program: program_ui::Actions,
    part_ed: part_editor::Actions,
    /// Show (or leave) the Parts workspace.
    parts_mode: Option<bool>,
    /// Open this part in the connector editor (Edit connectors on a selected part).
    edit_part: Option<kb_ldraw::PartName>,
    /// Placing (Build): the pointer over the view, a click there, Tab (next candidate), Shift+Tab
    /// (next handle), the arrows (quarter turns), Esc.
    hover: Option<(f32, f32)>,
    place_click: bool,
    place_tab: bool,
    place_handle: bool,
    place_roll: i32,
    /// Alt is held while placing: no connection snapping.
    place_free: bool,
    /// Placing: the grid step for the held Shift / Ctrl and the building grid (LDU; 0: free).
    place_grid: Option<f64>,
    /// Up and down arrows: quarter tips over.
    place_tip: i32,
    place_cancel: bool,
    /// The pointer is off the view while a new part follows it.
    place_away: bool,
    /// A palette drag ended (let go over the view places the part, anywhere else drops it).
    palette_drop: bool,
    /// The top bar's Undo and Redo (every edit).
    undo: bool,
    redo: bool,
    /// File: a new model, Save (in place, asking first), Save as… (a new name).
    new_model: bool,
    save: bool,
    save_as: bool,
    /// File › Save as example… (developer mode): Save as…, starting in the checkout's examples.
    save_example: bool,
    /// File › Export clean LDraw…: a copy without `0 !KINEBRICK` lines.
    export_clean: bool,
    /// The answer in the recovery dialog.
    recover: Option<RecoverChoice>,
    /// Switch to Build (`true`) or Simulate.
    build: Option<bool>,
    /// How the next pick changes the selection.
    pick_mode: view::SelectMode,
    /// Build: edits and selection keys. `paste`: the clipboard's text.
    delete: bool,
    copy: bool,
    cut: bool,
    paste: Option<String>,
    duplicate: bool,
    /// Select attached: through rigid joints (`false`) or every joint.
    select_attached: Option<bool>,
    select_all: bool,
    /// Replace the selection with these instances.
    select_instances: Option<std::collections::BTreeSet<usize>>,
    select_none: bool,
    connection_hover: Option<joint_ui::Hover>,
    /// The Limits pane: the limit pointed at (drawn in the view this frame), and one clicked
    /// (`Some(None)`: clicked again, unselected).
    limit_hover: Option<usize>,
    limit_pick: Option<Option<usize>>,
    /// The Limits pane is on screen this frame: the clicked limit's ends are handles in the view.
    limits_shown: bool,
    /// A collision to ignore from now on (its two parts), and whether to play on after it.
    ignore_collision: Option<(u32, u32)>,
    drive_on: bool,
    /// Let binding linkages move anyway (best fit of their joints and gears).
    drive_anyway: bool,
    /// The binding banner's *Move off the dead point*.
    off_dead_point: bool,
    /// The close dialog: discard the changes and close, or keep working.
    close_discard: bool,
    close_cancel: bool,
    /// The tab's close dialog: discard the changes and close it, or keep it.
    tab_discard: bool,
    tab_cancel: bool,
    /// The tab row: a tab to show or close (its id), or how many along to go.
    tab_show: Option<u64>,
    tab_close: Option<u64>,
    tab_step: isize,
    tab_close_front: bool,
    /// Prints the tabs (a scripted run).
    tab_print: bool,
    /// The window's close button was pressed (a scripted run).
    close_window: bool,
    /// The save dialog: write the fixes into the model file, or not.
    save_confirmed: bool,
    save_cancel: bool,
    /// A note on the last connection change, for the Connections section.
    connection_note: Option<String>,
}

impl UiActions {
    /// What still goes through while the timeline plays in Build: the view, the app's files,
    /// settings and dialogs, and playing or stopping. Every edit of the model is dropped (a list
    /// of what is kept, so a new action is locked until it is added here).
    fn build_play_lock(self) -> Self {
        let tl = self.timeline;
        UiActions {
            viewport: self.viewport,
            camera_moved: self.camera_moved,
            frame_all: self.frame_all,
            xray_parts: self.xray_parts,
            follow: self.follow,
            toggle_play: self.toggle_play || tl.play,
            stop_build_play: self.stop_build_play,
            reset_sim: self.reset_sim || tl.reset,
            // The Play window's knobs and controller cards drive the motors while it plays.
            timeline: timeline_ui::Act {
                set: tl.set,
                live: tl.live,
                control: tl.control,
                hot: tl.hot,
                edit_program: tl.edit_program,
                ..Default::default()
            },
            // The program is a file, not the model: it is edited and restarted while it plays.
            program: program_ui::Actions { setup: None, remove: None, ..self.program },
            build: self.build,
            open_dialog: self.open_dialog,
            open_recent: self.open_recent,
            open_example: self.open_example,
            start_tutorial: self.start_tutorial,
            new_tutorial: self.new_tutorial,
            make_tutorial: self.make_tutorial,
            edit_tutorial: self.edit_tutorial,
            tutor_reopen: self.tutor_reopen,
            tutor_tour: self.tutor_tour,
            clear_recent: self.clear_recent,
            new_model: self.new_model,
            save: self.save,
            save_as: self.save_as,
            save_example: self.save_example,
            export_clean: self.export_clean,
            save_now: self.save_now,
            recover: self.recover,
            compare_dialog: self.compare_dialog,
            about: self.about,
            check_updates: self.check_updates,
            open_settings: self.open_settings,
            save_settings: self.save_settings,
            toggle_snap_tuning: self.toggle_snap_tuning,
            open_render: self.open_render,
            render_to: self.render_to,
            install_ffmpeg: self.install_ffmpeg,
            cancel_ffmpeg: self.cancel_ffmpeg,
            library: self.library,
            set_context_bar: self.set_context_bar,
            set_dim_outside: self.set_dim_outside,
            set_anti_aliasing: self.set_anti_aliasing,
            set_auto_quality: self.set_auto_quality,
            set_edge_width: self.set_edge_width,
            set_ui_scale: self.set_ui_scale,
            set_background: self.set_background,
            set_world: self.set_world,
            set_floor: self.set_floor,
            set_backdrop: self.set_backdrop,
            set_backdrop_map: self.set_backdrop_map,
            set_shadow_catcher: self.set_shadow_catcher,
            open_hdr: self.open_hdr,
            parts_mode: self.parts_mode,
            part_ed: self.part_ed,
            close_discard: self.close_discard,
            close_cancel: self.close_cancel,
            tab_discard: self.tab_discard,
            tab_cancel: self.tab_cancel,
            tab_show: self.tab_show,
            tab_close: self.tab_close,
            tab_step: self.tab_step,
            tab_close_front: self.tab_close_front,
            tab_print: self.tab_print,
            close_window: self.close_window,
            save_confirmed: self.save_confirmed,
            save_cancel: self.save_cancel,
            connection_note: self.connection_note,
            ..Default::default()
        }
    }
}

struct UiData {
    /// The settings in use, while the Settings window is open (its pages' dots).
    saved_settings: Option<settings::Settings>,
    lib: Option<Arc<Library>>,
    frame_ms: f32,
    stats: kb_render::FrameStats,
    mesh_mb: f64,
    adapter: String,
    /// Agents connected to this window now.
    agents: usize,
    /// Agents may reach this window.
    agents_on: bool,
    /// The window's id for agents (`w1`, `w2`…), while they may reach it.
    agents_window: Option<String>,
    /// What agents asked last, the latest first.
    agent_log: Vec<live::Logged>,
    /// Drive mode: a drag is turning a part (or waiting for the pick under it).
    grabbing: bool,
    /// A part is being dragged from the palette: letting go over the view places it.
    palette_drag: bool,
    /// Box select under way: where the drag started (target pixels).
    box_start: Option<(f32, f32)>,
    /// Developer mode is on: the Snap tuning button shows.
    developer: bool,
    /// What became of the LDCad library download, for the Settings dialog.
    ldcad_note: Option<String>,
    tool: gizmo::Tool,
    /// The context bar is on (View menu; on unless turned off).
    context_bar: bool,
    /// Inside a submodel, the rest is dimmed (View menu).
    dim_outside: bool,
    /// The Rendered view's world map, floor and backdrop (View menu).
    world: String,
    floor: [u8; 3],
    backdrop: [u8; 3],
    backdrop_map: bool,
    shadow_catcher: bool,
    /// The 3D view's edges are smoothed (View menu).
    anti_aliasing: bool,
    /// How early Auto detail steps down (View menu).
    auto_quality: settings::AutoQuality,
    /// The part edges' width in the build view and the Rendered view (View menu).
    edge_widths: [f32; 2],
    ui_scale: f32,
    /// The 3D view's background (View menu).
    background: [u8; 3],
    /// The Render window is open on the current view: its picture's frame shows in the view.
    render_frame: Option<render::RenderPrefs>,
    /// The building grid, the overlap check and the keymap (Settings).
    grid: kb_editor::grid::Grid,
    overlap: bool,
    /// A click selects only the part (the Select tool's toggle).
    select_parts: bool,
    /// A click selects the part's whole body (the Select tool's Body toggle).
    pick_bodies: bool,
    keys: keymap::Keymap,
    /// Hover cards grow to their clips (Settings).
    rich_tooltips: bool,
    /// The follow camera: the part followed, and whether the view turns with it.
    follow: Option<(String, bool)>,
    /// A help clip is being recorded: the FPS box is left off.
    recording: bool,
    /// File › Open recent.
    recent: Vec<PathBuf>,
    /// The tab row.
    tabs: Vec<tabs::TabInfo>,
}

#[allow(clippy::too_many_arguments)]
fn draw_ui(
    ui: &mut egui::Ui,
    d: &UiData,
    model: Option<&ModelView>,
    settings: &mut kb_render::RenderSettings,
    overlay: &mut conn_view::OverlayOptions,
    camera: &mut OrbitCamera,
    timeline_state: &mut timeline_ui::State,
    drive_mode: &mut bool,
    (settings_draft, library): (&mut Option<settings::Settings>, &mut library_ui::LibraryUi),
    ball_ui: &mut BallUi,
    (palette, palette_settings, badges): (&mut palette_ui::PaletteUi, &palette_ui::PaletteSettings, Option<&thumbs::Badges>),
    (layouts, parts, source, program): (&mut dock::Layouts, &mut parts_ui::PartsUi, &mut source_ui::SourceUi, &mut program_ui::ProgramUi),
    (part_ed, store, parts_mode): (&mut part_editor::PartEditor, &kb_partdata::PartDataStore, bool),
    (tutor, log): (Option<&mut tutorial_editor::Editor>, &mut messages::Log),
    act: &mut UiActions,
    ppp: f32,
) {
    settings_ui::window(ui, settings_draft, d.saved_settings.as_ref(), library, d.ldcad_note.as_deref(), act);
    // Resolve missing parts: a parts bin's (from the palette) or the model's (from Checks).
    if let Some(lib) = &d.lib {
        bin_resolve::window(ui, palette, palette_settings, lib, &mut act.pal);
    }
    help::set_frame(&d.keys, d.rich_tooltips);
    // Build and Simulate each have their own layout; with no model the app is in Build.
    let workspace = if parts_mode {
        dock::Workspace::Parts
    } else if model.is_some_and(|m| !m.build) {
        dock::Workspace::Simulate
    } else {
        dock::Workspace::Build
    };
    layouts.track(workspace);
    parts.view = layouts.get(workspace).parts_view;
    save_layout_window(ui.ctx(), layouts, workspace);
    // The shortcuts of the menu items, read here so they work with the menus shut.
    let keys = !ui.ctx().egui_wants_keyboard_input();
    let cmd = |c: keymap::Cmd| keys && ui.input(|i| d.keys.pressed(i, c));
    let unsaved = model.is_some_and(|m| !m.model.edited().is_empty() || m.model.untitled);
    let can_drive = model.is_some_and(|m| m.model.mech.is_some());
    // In Drive mode undo and redo step through the drives (`Model::undo_drive`), not the edits.
    let driving = *drive_mode && can_drive;
    let previewing = model.is_some_and(|m| m.connect.as_ref().is_some_and(|c| !c.choices.is_empty()));
    let can_undo =
        model.is_some_and(|m| if driving { m.model.drives.can_undo() || m.model.drag.is_some() } else { m.model.can_undo() }) || previewing;
    let can_redo = model.is_some_and(|m| if driving { m.model.drives.can_redo() } else { m.model.can_redo() });
    act.new_model |= cmd(keymap::Cmd::New);
    act.open_dialog |= cmd(keymap::Cmd::Open);
    // Ctrl+Tab too, as in a browser: the Ctrl key itself on a Mac, where Cmd+Tab is the system's.
    let ctrl_tab =
        |back: bool| ui.input(|i| i.modifiers.ctrl && !i.modifiers.alt && i.modifiers.shift == back && i.key_pressed(egui::Key::Tab));
    if ctrl_tab(false) || cmd(keymap::Cmd::NextTab) {
        act.tab_step = 1;
    } else if ctrl_tab(true) || cmd(keymap::Cmd::PreviousTab) {
        act.tab_step = -1;
    }
    act.tab_close_front |= cmd(keymap::Cmd::CloseTab);
    act.save |= unsaved && cmd(keymap::Cmd::Save);
    act.save_as |= model.is_some() && cmd(keymap::Cmd::SaveAs);
    // One undo stack for every edit (fixes, connections, parts): Ctrl+Z, Ctrl+Y or Ctrl+Shift+Z.
    // Drive mode says so when there is nothing driven to undo.
    act.undo |= (can_undo || driving) && cmd(keymap::Cmd::Undo);
    act.redo |= (can_redo || driving) && cmd(keymap::Cmd::Redo);
    act.frame_all |= cmd(keymap::Cmd::FrameAll);
    act.toggle_agents |= cmd(keymap::Cmd::ToggleAgents);
    if model.is_some() && cmd(keymap::Cmd::Follow) {
        act.follow = Some(follow_cam::Act::Toggle);
    }
    // The UI size, like a browser's zoom: also while a text box has the keys.
    let size_key = |c: keymap::Cmd| ui.input(|i| d.keys.pressed(i, c));
    if size_key(keymap::Cmd::UiBigger) {
        act.set_ui_scale = Some(settings::ui_scale_step(d.ui_scale, true));
    } else if size_key(keymap::Cmd::UiSmaller) {
        act.set_ui_scale = Some(settings::ui_scale_step(d.ui_scale, false));
    } else if size_key(keymap::Cmd::UiScaleReset) {
        act.set_ui_scale = Some(1.0);
    }
    if cmd(keymap::Cmd::XRay) {
        settings.xray = !settings.xray;
    }
    // F1 over a control opens its page instead (`help::HelpExt`), later this frame.
    if cmd(keymap::Cmd::Manual) {
        help::open(None);
    }
    if can_drive && cmd(keymap::Cmd::Drive) {
        act.toggle_drive = true;
    }
    // Keep pose: in Build's drive mode, or in Simulate; not while a turn or pivot takes keys.
    let can_keep = model.is_some_and(|m| {
        (m.model.posed() || (*drive_mode && m.build))
            && (*drive_mode || !m.build)
            && m.transform.is_none()
            && m.pivot.is_none()
            && m.chain.is_none()
    });
    act.keep_pose |= can_keep && cmd(keymap::Cmd::KeepPose);
    let can_freeze = model.is_some_and(view::ModelView::can_freeze);
    act.freeze_model |= can_freeze && cmd(keymap::Cmd::FreezeModel);
    if model.is_some() {
        for (c, op) in [
            (keymap::Cmd::HideSelected, view::Hide::Selected),
            (keymap::Cmd::HideOthers, view::Hide::Others),
            (keymap::Cmd::ShowHidden, view::Hide::ShowAll),
        ] {
            if cmd(c) {
                act.hide = Some(op);
            }
        }
    }
    egui::Panel::top("top").show(ui, |ui| {
        egui::MenuBar::new().ui(ui, |ui| {
            ui.menu_button("File", |ui| {
                kit::menu_setup(ui);
                let none = "Open a model first";
                if MenuItem::new("New").icon(icon::FILE_PLUS).key("Ctrl+N").show(ui).help("open-save").clicked() {
                    act.new_model = true;
                }
                if MenuItem::new("Open…").icon(icon::FOLDER_OPEN).key("Ctrl+O").show(ui).clicked() {
                    act.open_dialog = true;
                }
                if MenuItem::new("Close tab").icon(icon::X).key("Ctrl+W").show(ui).help("open-save").clicked() {
                    act.tab_close_front = true;
                }
                MenuItem::new("Open recent").icon(icon::RECENT).enabled(!d.recent.is_empty()).why("No models opened yet").submenu(
                    ui,
                    |ui| {
                        for path in &d.recent {
                            let name = path.file_name().map_or_else(|| path.display().to_string(), |n| n.to_string_lossy().into_owned());
                            // The folder shortened from the front (the whole path is the tip), so a
                            // deep one leaves the name room on one line.
                            let folder = path.parent().map(|p| short_folder(p, 40)).unwrap_or_default();
                            let here = path.exists();
                            let item = MenuItem::new(name)
                                .weak(folder)
                                .enabled(here)
                                .why(format!("{} (not found)", path.display()))
                                .tip(path.display().to_string());
                            if item.show(ui).clicked() {
                                act.open_recent = Some(path.clone());
                            }
                        }
                        kit::menu_sep(ui);
                        if MenuItem::new("Clear the list").show(ui).clicked() {
                            act.clear_recent = true;
                        }
                    },
                );
                let list = examples::list();
                let ours = if d.developer { examples::developer_list() } else { Default::default() };
                MenuItem::new("Examples")
                    .enabled(!list.is_empty() || !ours.is_empty())
                    .why("No examples were installed with the app")
                    .tip("Small models to open and run; each opens as a copy of its own")
                    .submenu(ui, |ui| {
                        for e in list.iter() {
                            if MenuItem::new(&e.label).tip(&e.about).show(ui).clicked() {
                                act.open_example = Some(e.path.clone());
                            }
                        }
                        let mechanisms = examples::mechanisms_list();
                        if !mechanisms.is_empty() {
                            MenuItem::new("Mechanisms").tip("One small model per kind of mechanism the app simulates").submenu(ui, |ui| {
                                for e in mechanisms.iter() {
                                    if MenuItem::new(&e.label).tip(&e.about).show(ui).clicked() {
                                        act.open_example = Some(e.path.clone());
                                    }
                                }
                            });
                        }
                        if !ours.is_empty() {
                            kit::menu_sep(ui);
                            kit::menu_header(ui, "Developer");
                            for e in ours.iter() {
                                if MenuItem::new(&e.label).tip(&e.about).show(ui).clicked() {
                                    act.open_example = Some(e.path.clone());
                                }
                            }
                        }
                    });
                if MenuItem::new("Append model…")
                    .icon(icon::APPEND)
                    .enabled(model.is_some())
                    .why(none)
                    .tip("Add another model's parts to this one, where they were built; they come selected, so G moves them")
                    .show(ui)
                    .help("open-save")
                    .clicked()
                {
                    act.append_dialog = true;
                }
                kit::menu_sep(ui);
                let save_why = if model.is_some() { "No changes to save" } else { none };
                if MenuItem::new("Save")
                    .icon(icon::FLOPPY_DISK)
                    .key("Ctrl+S")
                    .enabled(unsaved)
                    .why(save_why)
                    .tip("Write the changes into the model file")
                    .show(ui)
                    .clicked()
                {
                    act.save = true;
                }
                if MenuItem::new("Save as…")
                    .key("Ctrl+Shift+S")
                    .enabled(model.is_some())
                    .why(none)
                    .tip("Save under a new name; the model then goes by it")
                    .show(ui)
                    .clicked()
                {
                    act.save_as = true;
                }
                if d.developer
                    && examples::source_folder().is_some()
                    && MenuItem::new("Save as example…")
                        .enabled(model.is_some())
                        .why(none)
                        .tip("Developer mode: save into data/examples in the checkout, over the example this is a copy of")
                        .show(ui)
                        .help("open-save")
                        .clicked()
                {
                    act.save_example = true;
                }
                if MenuItem::new("Export clean LDraw…")
                    .icon(icon::EXPORT)
                    .enabled(model.is_some())
                    .why(none)
                    .show(ui)
                    .help("export-clean")
                    .clicked()
                {
                    act.export_clean = true;
                }
                kit::menu_sep(ui);
                if MenuItem::new("Compare with…").icon(icon::DIFF).enabled(model.is_some()).why(none).show(ui).help("compare").clicked() {
                    act.compare_dialog = true;
                }
            });
            ui.menu_button("Edit", |ui| {
                kit::menu_setup(ui);
                let undo = if driving {
                    "Undo drive".to_string()
                } else {
                    model.and_then(|m| m.model.editor.undo_label()).map_or("Undo".to_string(), |l| format!("Undo {l}"))
                };
                if MenuItem::new(undo).icon(icon::UNDO).key("Ctrl+Z").enabled(can_undo).why("Nothing to undo").show(ui).clicked() {
                    act.undo = true;
                }
                let redo = if driving {
                    "Redo drive".to_string()
                } else {
                    model.and_then(|m| m.model.editor.redo_label()).map_or("Redo".to_string(), |l| format!("Redo {l}"))
                };
                if MenuItem::new(redo).icon(icon::REDO).key("Ctrl+Y").enabled(can_redo).why("Nothing to redo").show(ui).clicked() {
                    act.redo = true;
                }
                kit::menu_sep(ui);
                if MenuItem::new("Drive mode")
                    .icon(icon::DRIVE)
                    .check(*drive_mode)
                    .key("D")
                    .enabled(can_drive)
                    .why("Nothing to drive: the model has no motor or crank that turns")
                    .show(ui)
                    .help("drive-mode")
                    .clicked()
                {
                    act.toggle_drive = true;
                }
                let keep = d.keys.label(keymap::Cmd::KeepPose).unwrap_or_default();
                if MenuItem::new("Keep pose")
                    .key(keep)
                    .enabled(can_keep)
                    .why("Drive the model to a pose first")
                    .show(ui)
                    .help("drive-mode")
                    .clicked()
                {
                    act.keep_pose = true;
                }
                if MenuItem::new("Freeze model")
                    .key(d.keys.label(keymap::Cmd::FreezeModel).unwrap_or_default())
                    .enabled(can_freeze)
                    .why("Simulate balls or play the model first")
                    .tip("Keep the model as it is now: every part where it has moved to, and the running balls as parts (one undo step)")
                    .show(ui)
                    .help("freeze-model")
                    .clicked()
                {
                    act.freeze_model = true;
                }
                kit::menu_sep(ui);
                if MenuItem::new("Settings…").icon(icon::GEAR).show(ui).help("settings").clicked() {
                    act.open_settings = true;
                }
                if d.developer && MenuItem::new("Snap tuning").tip("Developer mode: adjust snapping live").show(ui).clicked() {
                    act.toggle_snap_tuning = true;
                }
            });
            view_menu(ui, d, model, parts_mode, act);
            window_menu(ui, layouts, workspace);
            ui.menu_button("Render", |ui| {
                kit::menu_setup(ui);
                if MenuItem::new("Render…")
                    .icon(icon::IMAGE)
                    .enabled(model.is_some())
                    .why("Open a model first")
                    .show(ui)
                    .help("render")
                    .clicked()
                {
                    act.open_render = true;
                }
            });
            ui.menu_button("Help", |ui| {
                kit::menu_setup(ui);
                if MenuItem::new("Manual").icon(icon::BOOK).key(d.keys.labels(keymap::Cmd::Manual)).show(ui).clicked() {
                    help::open(None);
                    ui.close();
                }
                if MenuItem::new("Keyboard shortcuts").icon(icon::KEYBOARD).show(ui).clicked() {
                    help::open(Some(help::SHORTCUTS));
                    ui.close();
                }
                let tutorials = tour::Tour::list();
                let author = tutorial_editor::available();
                MenuItem::new("Tutorials")
                    .icon(icon::PLAY)
                    .enabled(!tutorials.is_empty() || author)
                    .why("No tutorials in data/tutorials")
                    .submenu(ui, |ui| {
                        kit::menu_setup(ui);
                        for (id, r) in tutorials.iter() {
                            if MenuItem::new(tour::name(&r.title)).tip(&r.summary).show(ui).help("tutorials").clicked() {
                                act.start_tutorial = Some(id.clone());
                                ui.close();
                            }
                        }
                        // Making tutorials: for the app's authors, in a source checkout.
                        if author {
                            kit::menu_sep(ui);
                            if MenuItem::new("New tutorial…")
                                .icon(icon::RECORD)
                                .enabled(model.is_some())
                                .why("Open the model it starts from first")
                                .tip("A tutorial starting from this model as it is now, made by doing it")
                                .show(ui)
                                .clicked()
                            {
                                act.new_tutorial = true;
                                ui.close();
                            }
                            MenuItem::new("Edit tutorial").enabled(!tutorials.is_empty()).submenu(ui, |ui| {
                                kit::menu_setup(ui);
                                for (id, r) in tutorials.iter() {
                                    if MenuItem::new(tour::name(&r.title)).tip(format!("data/tutorials/{id}.ron")).show(ui).clicked() {
                                        act.edit_tutorial = Some(id.clone());
                                        ui.close();
                                    }
                                }
                            });
                        }
                    });
                if MenuItem::new("Report a problem…").icon(icon::BUG).show(ui).help("report-problem").clicked() {
                    act.report_problem = true;
                    ui.close();
                }
                if MenuItem::new("Check for updates").icon(icon::ARROW_UP).show(ui).help("updates").clicked() {
                    act.check_updates = true;
                    ui.close();
                }
                kit::menu_sep(ui);
                if MenuItem::new("About Kinebrick Studio").icon(icon::INFO).show(ui).clicked() {
                    act.about = true;
                }
            });
            beta_badge(ui);
            // On the right: the version.
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(egui::RichText::new(concat!("v", env!("CARGO_PKG_VERSION"))).size(11.0).color(theme::P.text_weak))
                    .on_hover_text("The version of Kinebrick Studio you are running");
            });
        });
    });
    // The open models, and at the right Build and Simulate for the one in front.
    egui::Panel::top("tabs").show(ui, |ui| {
        ui.add_space(2.0);
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center).with_cross_align(egui::Align::Center), |ui| {
            ui.set_height(30.0);
            if let Some(m) = model {
                workspace_switch(ui, m, parts_mode, act);
                ui.add_space(8.0);
            }
            ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| tabs::row(ui, &d.tabs, act));
        });
        ui.add_space(2.0);
    });
    egui::Panel::bottom("status").show(ui, |ui| {
        let s = &d.stats;
        // What the mouse does now, in the details behind the icon.
        let hint = if model.is_some_and(|m| m.build_play) {
            "Playing in Build: editing is locked · Space or Esc: stop (every part goes back) · Right drag: orbit · Middle drag: pan · Wheel: zoom"
        } else if model.is_some_and(|m| m.build) && *drive_mode {
            "Drive mode: drag a gear or crank to turn it, the mechanism follows · Shift: fine · Ctrl: fast · Alt: 15° steps (Shift 5°, Ctrl 45°) · P: keep the pose · D: leave (back to rest)"
        } else if model.is_some_and(|m| m.build) {
            "Click: select (Shift adds, Ctrl toggles) · Drag a part: move it · A: attached · Del: delete · Ctrl+C/V/D: copy, paste, duplicate · Ctrl+K or right-click: actions"
        } else if *drive_mode {
            "Drive mode: drag a moving part to turn it, elsewhere to orbit · Shift: fine · Ctrl: fast · Alt: 15° steps (Shift 5°, Ctrl 45°) · D: leave"
        } else {
            "Left drag: orbit · Right/middle drag: pan · Wheel: zoom · Click: select · F: frame · D: drive mode"
        };
        // The bar is the latest message's; the figures and the mouse hints are behind the icon at
        // the right end. A click on the message opens the Console.
        let mut open_console = false;
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let details = ui
                .add(egui::Button::new(egui::RichText::new(kit::icon::PULSE).size(15.0).color(theme::P.icon)).frame(false))
                .on_hover_text("Frame time, parts drawn, GPU and the mouse controls");
            egui::Popup::menu(&details).show(|ui| {
                ui.set_min_width(320.0);
                // A recording leaves the figures out (a video shows the app, not this machine).
                if !d.recording {
                    egui::Grid::new("status details").num_columns(2).spacing([16.0, 4.0]).show(ui, |ui| {
                        let mut row = |k: &str, v: String| {
                            ui.weak(k);
                            ui.label(v);
                            ui.end_row();
                        };
                        row("Frame", format!("{:.1} ms ({:.0} fps)", d.frame_ms, 1000.0 / d.frame_ms.max(0.01)));
                        row("Visible", format!("{} / {} parts", s.visible, s.instances));
                        row("Draws", s.draw_calls.to_string());
                        row("Triangles", format!("{:.2} M", s.triangles as f64 / 1e6));
                        row("LOD H/N/L", format!("{}/{}/{}", s.per_lod[0], s.per_lod[1], s.per_lod[2]));
                        row("Cull", format!("{:.2} ms", s.cpu_ms));
                        row("GPU meshes", format!("{:.0} MB", d.mesh_mb));
                        row("GPU", d.adapter.clone());
                    });
                    ui.separator();
                }
                ui.add(egui::Label::new(egui::RichText::new(hint).color(theme::P.text_weak)).wrap());
            });
            // Next to the icon, before the message, so a narrow window cannot cut it off.
            agents_status(ui, d, act);
            ui.separator();
            // Driving modes: each gearbox's driving ring and the side it engages.
            if *drive_mode
                && let Some(mech) = model.and_then(|m| m.model.mech.as_deref())
                && !mech.shifts.is_empty()
            {
                let states: Vec<String> = mech
                    .shifts
                    .iter()
                    .map(|r| match r.state {
                        kb_mech::ShiftState::Neutral => "neutral".to_string(),
                        kb_mech::ShiftState::Engaged(k) => format!("side {k} engaged"),
                    })
                    .collect();
                ui.label(format!("Gearbox: {}", states.join(", ")));
                ui.separator();
            }
            // The mouse hints stay behind the icon; the bar itself shows only messages.
            ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                if let Some(e) = log.latest() {
                    open_console = messages::status(ui, e, ui.available_width());
                }
            });
        });
        if open_console {
            layouts.get(workspace).show(dock::Pane::Console);
        }
    });
    // The Tutorial editor, on the right beside the dock.
    if let Some(e) = tutor {
        let (cam, sim) = model.map_or((String::new(), false), |m| (camera_spec(camera, m), !m.build));
        act.tutor_asks = Some(e.ui(ui, &cam, sim));
    }
    let none = thumbs::Badges::default();
    egui::CentralPanel::default().frame(egui::Frame::NONE).show(ui, |ui| {
        let full = ui.max_rect();
        // The scene is drawn under the UI: the dock's background leaves the viewport out. Its
        // place in the paint order is taken now, the shape is known after the panes are drawn.
        let bg = ui.painter().add(egui::Shape::Noop);
        let mut view_rect = None;
        // Playing in Build locks editing: the panes that edit the model are greyed out until it stops.
        let locked = model.is_some_and(|m| m.build_play);
        // Playing in Build: Simulate's Play pane under the viewport, for as long as it plays (the
        // Build layout itself is left as it is).
        layouts.get(workspace).set_play_pane(locked && workspace == dock::Workspace::Build);
        layouts.get(workspace).ui(ui, &mut |ui, pane| {
            // Its knobs and controllers still work: they drive the motors while it plays.
            // The Program pane edits the program, not the model: it stays, to change it while it runs.
            if locked
                && !matches!(
                    pane,
                    dock::Pane::Viewport | dock::Pane::Model | dock::Pane::Timeline | dock::Pane::Program | dock::Pane::Unknown
                )
            {
                ui.disable();
            }
            match (pane, model, &d.lib) {
                (dock::Pane::Viewport, ..) if parts_mode => {
                    view_rect = Some(ui.max_rect());
                    part_editor::viewport_pane(ui, part_ed, &mut act.part_ed, ppp);
                }
                (dock::Pane::PartList, _, Some(lib)) => part_editor::list_pane(ui, part_ed, lib, store, model, &mut act.part_ed),
                (dock::Pane::Connectors, _, Some(lib)) => part_editor::inspector_pane(ui, part_ed, lib, store, &mut act.part_ed),
                (dock::Pane::Viewport, ..) => {
                    view_rect = Some(ui.max_rect());
                    let cat = |n: &kb_ldraw::PartName| palette.category_label(palette_settings, n);
                    viewport_pane(ui, d, model, overlay, settings, camera, drive_mode, Some(&cat), act, ppp);
                }
                (dock::Pane::Palette, Some(m), Some(lib)) => {
                    palette_ui::pane(ui, palette, palette_settings, lib, Some(m), badges.unwrap_or(&none), &mut act.pal);
                }
                (dock::Pane::Parts, Some(m), Some(lib)) => {
                    // The overlay shows in the rest pose only, except the Bodies one.
                    let bodies = overlay.for_mode(m.build).clusters || m.links.is_some();
                    // Show in palette, in Build (Simulate has no palette).
                    let cat = |n: &kb_ldraw::PartName| palette.category_label(palette_settings, n);
                    let cat = m.build.then_some(&cat as &dyn Fn(&kb_ldraw::PartName) -> Option<String>);
                    // Build marks parts in a colour that part doesn't come in.
                    let colours = palette.common().filter(|_| m.build);
                    parts_ui::pane(ui, parts, m, lib, bodies, cat, colours, &mut act.parts);
                    if let Some(n) = act.parts.reveal.take() {
                        act.pal.show_in_category = Some(n);
                        act.show_pane = Some(dock::Pane::Palette);
                    }
                }
                (dock::Pane::Source, Some(m), Some(lib)) => source_ui::pane(ui, source, m, lib, &mut act.source),
                (dock::Pane::Program, Some(m), Some(lib)) => program_ui::pane(ui, program, m, lib, &mut act.program),
                (dock::Pane::Model, ..) => model_pane(ui, d, model, store, act),
                (dock::Pane::Console, ..) => messages::pane(ui, log),
                (dock::Pane::Selection, Some(m), Some(lib)) => {
                    let name = |p| short_label(lib, m_scene_name(m, p));
                    let mut limits = |ui: &mut egui::Ui, act: &mut UiActions| match &m.model.mech {
                        Some(mech) => limits_ui::pane(ui, m, mech, &name, act),
                        None => {
                            ui.weak("The limits show once the mechanism is built…");
                        }
                    };
                    let mut checks = |ui: &mut egui::Ui, act: &mut UiActions| checks_tab(ui, m, act);
                    let mut physics = |ui: &mut egui::Ui, act: &mut UiActions| match &m.model.mech {
                        Some(mech) => mechanism_summary(ui, m, mech, act),
                        None => {
                            ui.weak("The mechanism is built once the connections between parts are found…");
                        }
                    };
                    selection_ui::pane(ui, m, lib, store, d.developer, &mut physics, &mut limits, &mut checks, act);
                }
                (dock::Pane::Timeline, Some(m), Some(lib)) => match &m.model.mech {
                    Some(mech) => {
                        if play_pane(ui, timeline_state, m, mech, lib, act) {
                            if m.build_play {
                                // Balls run in Simulate: they are not part of playing in Build.
                                ui.weak("Balls run in Simulate. Stop playing (Space) and switch to Simulate to run them.");
                            } else {
                                balls_panel(ui, m, ball_ui, settings, overlay, act);
                            }
                        }
                    }
                    None => {
                        ui.weak("The timeline shows once the mechanism is built…");
                    }
                },
                (dock::Pane::Unknown, ..) => {}
                _ => {
                    ui.weak("Open a model, or start a new one.");
                }
            }
        });
        if let Some(v) = act.parts.view.take() {
            layouts.get(workspace).set_parts_view(v);
        }
        let shapes = match view_rect {
            Some(v) => [
                egui::Rect::from_min_max(full.min, egui::pos2(full.max.x, v.min.y)),
                egui::Rect::from_min_max(egui::pos2(full.min.x, v.max.y), full.max),
                egui::Rect::from_min_max(egui::pos2(full.min.x, v.min.y), egui::pos2(v.min.x, v.max.y)),
                egui::Rect::from_min_max(egui::pos2(v.max.x, v.min.y), egui::pos2(full.max.x, v.max.y)),
            ]
            .into_iter()
            .filter(|r| r.is_positive())
            .map(|r| egui::Shape::rect_filled(r, 0.0, theme::P.bg))
            .collect(),
            None => vec![egui::Shape::rect_filled(full, 0.0, theme::P.bg)],
        };
        ui.painter().set(bg, egui::Shape::Vec(shapes));
    });
    help::manual(ui.ctx());
}

/// The Play pane's tabs (`timeline_ui::pane`) with the names of its tracks and the selected
/// part's track: in the dock in Simulate, and while Build plays. True when
/// the Balls tab is in front (the caller draws it).
fn play_pane(
    ui: &mut egui::Ui,
    st: &mut timeline_ui::State,
    m: &ModelView,
    mech: &kb_mech::Mechanism,
    lib: &Library,
    act: &mut UiActions,
) -> bool {
    let label = |t: kb_sim::timeline::Target| match t {
        kb_sim::timeline::Target::Motor(i) => {
            mech.motors.get(i).map_or_else(|| "motor".to_string(), |mo| short_label(lib, m_scene_name(m, mo.part)))
        }
        kb_sim::timeline::Target::FreeMotor(k) => {
            mech.unconnected_motors.get(k).map_or_else(|| "motor".to_string(), |mo| short_label(lib, m_scene_name(m, mo.part)))
        }
        kb_sim::timeline::Target::Part { part, .. } => short_label(lib, m_scene_name(m, part)),
        kb_sim::timeline::Target::Pump { part, .. } => format!("{} (pump)", short_label(lib, m_scene_name(m, part))),
    };
    // The selected part when its body can turn or slide, else why it can't have a track.
    let selected = match m.selected.zip(m.model.conn.as_ref()) {
        None => Err("Select a gear, axle or slide to give it a track."),
        Some((i, c)) => match c.part_of.get(i).copied().flatten() {
            None => Err("The selected part is not in the mechanism."),
            Some(part) if kb_sim::timeline::pump_of(mech, part).is_some() => kb_sim::timeline::pump_target(mech, part),
            Some(part) => {
                // A handle on a crank drives the crank.
                let own = c.graph.cluster_of[part as usize];
                let body = kb_sim::drag::handle_arm(mech, &c.parts, own);
                let part = if body == own { part } else { mech.bodies[body as usize].parts.first().copied().unwrap_or(part) };
                if body == mech.ground {
                    Err("The selected part is in the frame, which stays still: select a gear, axle or slide.")
                } else if mech.bodies[body as usize].coord.is_none() {
                    Err("The selected part has no joint to turn or slide on.")
                } else {
                    Ok(kb_sim::timeline::Target::Part { part, body })
                }
            }
        },
    };
    timeline_ui::pane(ui, st, m, mech, &label, selected, &mut act.timeline)
}

/// The Model pane: the model's state (loading, connectivity, a comparison, problems, placement).
fn model_pane(ui: &mut egui::Ui, d: &UiData, model: Option<&ModelView>, store: &kb_partdata::PartDataStore, act: &mut UiActions) {
    match (model, &d.lib) {
        (Some(m), Some(lib)) => {
            let name = m.model.loaded.path.file_name().map(|f| f.to_string_lossy().into_owned()).unwrap_or_default();
            if m.model.edited().is_empty() {
                ui.heading(name);
            } else {
                ui.heading(format!("{name} •")).on_hover_text("Changed, not saved");
            }
            ui.label(format!("{} parts, {} unique meshes", m.model.loaded.scene.instances.len(), m.unique_meshes()));
            let automatic = m
                .model
                .loaded
                .keys
                .iter()
                .zip(&m.model.key_bounds)
                .filter(|(k, b)| match k {
                    kb_mesh::MeshKey::Library(n) => worked_out(store, n, &store.resolve(lib, n), **b),
                    kb_mesh::MeshKey::Doc { doc, file } => {
                        m.model.loaded.scene.doc_file(*doc, *file).is_some_and(|(_, f)| kb_ldraw::is_bundled(f))
                    }
                })
                .count();
            if d.developer && automatic > 0 {
                ui.colored_label(theme::P.warn, format!("⚠ {automatic} kinds of part are not in LDCad's data")).on_hover_text(
                    "Their connectors were worked out automatically and may be wrong. Select a part to see if it is one of them.",
                );
            }
            ui.label(format!("parse + flatten {:.0} ms", m.model.loaded.parse_ms));
            let n = m.unique_meshes();
            for (lod, label) in [(Lod::Normal, "Normal"), (Lod::Low, "Low"), (Lod::High, "High")].into_iter().filter(|_| n > 0) {
                let done = m.model.meshes_ready[lod as usize];
                let time = m.model.lod_times.iter().find(|(l, _)| *l == lod).map(|(_, t)| format!(" in {t:.0} ms")).unwrap_or_default();
                ui.add(egui::ProgressBar::new(done as f32 / n as f32).text(format!("{label} {done}/{n}{time}")));
            }
            if !m.model.loaded.scene.missing.is_empty() {
                ui.collapsing(format!("Missing files ({})", m.model.loaded.scene.missing.len()), |ui| {
                    for f in &m.model.loaded.scene.missing {
                        ui.label(f);
                    }
                });
            }
            bundled_parts(ui, &m.model.loaded.bundled);
            ui.separator();
            match &m.model.conn {
                Some(c) => {
                    let s = c.graph.stats;
                    ui.label(format!("Connectivity ({:.0} ms)", s.millis));
                    ui.weak(format!("{} contacts · {} joints · {} bodies · {} gear meshes", s.contacts, s.joints, s.clusters, s.meshes));
                    ui.weak(format!(
                        "part data on {} / {} parts ({:.0}%)",
                        c.coverage.0,
                        c.coverage.1,
                        100.0 * c.coverage.0 as f64 / c.coverage.1.max(1) as f64
                    ));
                }
                None => {
                    ui.weak("Connectivity: waiting for meshes…");
                }
            }
            if m.diff.is_some() {
                diff_panel(ui, m, act);
            }
            // Problems, placement and collisions: the Mechanics pane's Checks tab.
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                let n = listed_problems(m).count() + usize::from(!m.missing.is_empty());
                if n > 0 {
                    ui.colored_label(theme::P.warn, format!("{n} problem{}", if n == 1 { "" } else { "s" }));
                } else {
                    ui.weak("No problems");
                }
                if ui.link("Show in Checks").clicked() {
                    act.show_pane = Some(dock::Pane::Selection);
                    mechanics_ui::set_tab(ui.ctx(), mechanics_ui::Tab::Checks);
                }
            });
        }
        (None, Some(lib)) => {
            ui.label(format!("Library: {} parts indexed", lib.entries().len()));
            ui.label("Open a model, or drop an .ldr / .mpd file on the window.");
        }
        _ => {}
    }
}

/// The Selection pane (`selection_ui.rs`).
/// Viewport `v` cut to a surface of `size` pixels (a viewport past the surface is a wgpu error).
fn fit_viewport(v: Viewport, size: (u32, u32)) -> Viewport {
    let (sw, sh) = (size.0 as f32, size.1 as f32);
    let (x, y) = (v.x.clamp(0.0, sw), v.y.clamp(0.0, sh));
    let (w, h) = ((v.x + v.w).min(sw) - x, (v.y + v.h).min(sh) - y);
    // None of it on the surface (the renderer draws at least a pixel): the whole surface.
    if w < 1.0 || h < 1.0 { Viewport { x: 0.0, y: 0.0, w: sw, h: sh } } else { Viewport { x, y, w, h } }
}

#[cfg(test)]
#[test]
fn viewports_stay_on_the_surface() {
    let v = fit_viewport(Viewport { x: 3030.0, y: 57.0, w: 6718.0, h: 8744.0 }, (1920, 1080));
    assert_eq!((v.x, v.y, v.w, v.h), (0.0, 0.0, 1920.0, 1080.0));
    let v = fit_viewport(Viewport { x: 300.0, y: 57.0, w: 6718.0, h: 8744.0 }, (1920, 1080));
    assert_eq!((v.x, v.y, v.w, v.h), (300.0, 57.0, 1620.0, 1023.0));
    let v = fit_viewport(Viewport { x: 300.0, y: 50.0, w: 1000.0, h: 900.0 }, (1920, 1080));
    assert_eq!((v.x, v.y, v.w, v.h), (300.0, 50.0, 1000.0, 900.0));
}

/// The Viewport pane: input on the 3D view (orbit, pick, drag, place) and what is drawn over it.
#[allow(clippy::too_many_arguments)]
fn viewport_pane(
    ui: &mut egui::Ui,
    d: &UiData,
    model: Option<&ModelView>,
    overlay: &mut conn_view::OverlayOptions,
    settings: &mut kb_render::RenderSettings,
    camera: &mut OrbitCamera,
    drive_mode: &mut bool,
    cat: parts_ui::Category,
    act: &mut UiActions,
    ppp: f32,
) {
    let rect = ui.max_rect();
    let resp = ui.allocate_rect(rect, egui::Sense::click_and_drag());
    if let Some(p) = &d.render_frame {
        render_frame(ui, rect, p);
    }
    let header = viewport_menus(ui, rect, model, settings, overlay, d, act);
    // Where the banners at top left start: under what else stands in that corner.
    let mut banner_top = rect.top() + 10.0;
    if let Some(m) = model.filter(|m| m.entered.is_some()) {
        submodel_bar(ui, rect, m, act);
        banner_top = rect.top() + 78.0;
    }
    act.viewport = Some(Viewport { x: rect.min.x * ppp, y: rect.min.y * ppp, w: rect.width() * ppp, h: rect.height() * ppp });
    // What the mouse and keys do now, along the bottom (banners sit above it), and the axes.
    keys_bar::draw(ui, rect, &keys_bar::shortcuts(model, *drive_mode, &d.keys));
    if model.is_some() {
        pose_box::axis_marker(ui, rect, camera);
    }
    // The tools, and the handles of Move and Rotate on the selection (not while something moves).
    let mut point_arrows = false;
    let handles = match model.filter(|m| m.editing()) {
        Some(m) => {
            let (picks, bottom) = gizmo::toolbar(ui, rect, d.tool, d.select_parts, d.pick_bodies, &d.grid, d.overlap, m.links.is_some());
            banner_top = banner_top.max(bottom + 6.0);
            act.set_tool = act.set_tool.or(picks.tool);
            act.set_select_parts = act.set_select_parts.or(picks.select_parts);
            act.set_pick_bodies = act.set_pick_bodies.or(picks.pick_bodies);
            if let Some(on) = picks.links {
                act.links_set = Some(on.then_some(links::Mode { focus: m.selected, ..Default::default() }));
            }
            act.set_grid = act.set_grid.take().or(picks.grid);
            act.set_overlap = act.set_overlap.or(picks.overlap);
            if let Some(c) = m.point_arrows_at() {
                // Editing a tube's points: the arrows (or with R the rings) on the point last
                // clicked.
                point_arrows = true;
                let mut hs = if m.point_turn { gizmo::rings(camera, rect, c) } else { gizmo::arrows(camera, rect, c) };
                // A cable's point: its twist ring too, about the way the cable runs there.
                hs.extend(m.point_twist_ring().and_then(|(at, way)| gizmo::twist_ring(camera, rect, at, way)));
                hs
            } else if m.transform.is_none()
                && m.placing.is_none()
                && m.pivot.is_none()
                && m.turn_pick.is_none()
                && m.model.drag.is_none()
                && m.links.is_none()
            {
                gizmo::handles(m, camera, rect, d.tool)
            } else {
                Vec::new()
            }
        }
        None => Vec::new(),
    };
    let hot = ui.input(|i| i.pointer.latest_pos()).filter(|p| rect.contains(*p)).and_then(|p| gizmo::hit(&handles, p));
    gizmo::draw(ui, rect, &handles, hot);
    // A G or handle drag locked to an axis or plane: its guide lines through the part.
    if let Some(t) = model.and_then(|m| m.transform.as_ref()) {
        gizmo::draw_guides(ui, rect, camera, t);
    }
    // That point's Bézier handles: a line through it with a tip each side to drag.
    let tips: Vec<(bool, egui::Pos2)> = match (point_arrows, model.and_then(|m| m.point_handle_tips())) {
        (true, Some([a, b])) => {
            [(false, a), (true, b)].into_iter().filter_map(|(out, p)| Some((out, gizmo::to_screen(camera, rect, p)?))).collect()
        }
        _ => Vec::new(),
    };
    let near_tip = |p: egui::Pos2| {
        tips.iter().filter(|(_, q)| q.distance(p) <= GRIP_PICK).min_by(|a, b| a.1.distance(p).total_cmp(&b.1.distance(p))).copied()
    };
    if let [(_, a), (_, b)] = tips[..] {
        let hot_tip = ui.input(|i| i.pointer.latest_pos()).and_then(near_tip).map(|t| t.0);
        let line = ui.visuals().strong_text_color().gamma_multiply(0.7);
        ui.painter().line_segment([a, b], egui::Stroke::new(1.5, line));
        for (out, p) in &tips {
            let lit = hot_tip == Some(*out);
            let colour = if lit { ui.visuals().selection.stroke.color } else { ui.visuals().strong_text_color() };
            let r = if lit { 6.0 } else { 4.5 };
            ui.painter().rect(
                egui::Rect::from_center_size(*p, egui::vec2(2.0 * r, 2.0 * r)),
                1.0,
                colour,
                egui::Stroke::NONE,
                egui::StrokeKind::Middle,
            );
        }
    }
    // A selected flexible part's ends: grips to drag them into another hole.
    let grips: Vec<(view::Grip, egui::Pos2)> = model
        .map(|m| m.grips())
        .unwrap_or_default()
        .into_iter()
        .filter_map(|g| {
            let p = gizmo::to_screen(camera, rect, g.at)?;
            Some((g, p))
        })
        .collect();
    let near_grip =
        |p: egui::Pos2| grips.iter().filter(|(_, q)| q.distance(p) <= GRIP_PICK).min_by(|a, b| a.1.distance(p).total_cmp(&b.1.distance(p)));
    let hot_grip = ui.input(|i| i.pointer.latest_pos()).and_then(|p| near_grip(p).map(|(g, _)| g.clone()));
    for (g, p) in &grips {
        let hot = hot_grip.as_ref() == Some(g);
        let colour = if hot { ui.visuals().selection.stroke.color } else { ui.visuals().strong_text_color() };
        let r = if hot { 8.0 } else { 6.0 };
        if g.guide.is_some() {
            // A guide point: a diamond.
            let pts = vec![
                *p + egui::vec2(0.0, -r - 1.0),
                *p + egui::vec2(r + 1.0, 0.0),
                *p + egui::vec2(0.0, r + 1.0),
                *p + egui::vec2(-r - 1.0, 0.0),
            ];
            ui.painter().add(egui::Shape::convex_polygon(
                pts,
                ui.visuals().extreme_bg_color.gamma_multiply(0.6),
                egui::Stroke::new(2.0, colour),
            ));
        } else if g.ujoint && g.end == ujoint_ui::BEND_RING {
            // A universal joint's bend ring, round its cross.
            ui.painter().circle_stroke(*p, r + 6.0, egui::Stroke::new(2.0, colour));
            ui.painter().circle_filled(*p, 2.5, colour);
        } else {
            ui.painter().circle(*p, r, ui.visuals().extreme_bg_color.gamma_multiply(0.6), egui::Stroke::new(2.0, colour));
        }
        if g.linked {
            ui.painter().circle_filled(*p, 2.5, colour);
        }
    }
    let pressed_on_grip = ui
        .input(|i| i.pointer.press_origin())
        .filter(|_| resp.drag_started_by(egui::PointerButton::Primary))
        .and_then(|p| near_grip(p).map(|(g, _)| (g.clone(), p)));
    if let Some((g, p)) = pressed_on_grip.clone() {
        act.end_grip = Some((g, Some((p.x * ppp, p.y * ppp))));
    }
    // A click on a tube's point gives it the Move arrows.
    if resp.clicked()
        && let Some(p) = resp.interact_pointer_pos()
        && let Some(k) = near_grip(p).and_then(|(g, _)| g.guide)
    {
        act.point_focus = Some(k);
    }
    let end_dragging = model.is_some_and(|m| m.end_dragging());
    let sticky = model.is_some_and(|m| m.point_sticky());
    if end_dragging && sticky {
        // A new point follows the pointer; a click puts it down.
        if let Some(p) = ui.input(|i| i.pointer.latest_pos()).filter(|p| rect.contains(*p)) {
            act.end_pointer = Some((p.x * ppp, p.y * ppp));
        }
        if resp.clicked() {
            act.end_release = true;
        }
    } else if end_dragging {
        if let Some(p) = ui.input(|i| i.pointer.latest_pos()).filter(|_| ui.input(|i| i.pointer.primary_down())) {
            act.end_pointer = Some((p.x * ppp, p.y * ppp));
        }
        if resp.drag_stopped_by(egui::PointerButton::Primary) || ui.input(|i| i.pointer.primary_released()) {
            act.end_release = true;
        }
        if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
            act.end_cancel = true;
        }
        // Ctrl and Shift for a point moved by an arrow.
        ui.input(|i| (act.transform_free, act.transform_fine) = (i.modifiers.command, i.modifiers.shift));
        place_keys(ui, act);
        if let Some(b) = model.and_then(|m| m.end_banner()) {
            text_banner(ui, rect, b);
        }
        // The pins a shock's end reaches within its stroke, or the axles a universal joint's end
        // reaches within its bend (the one it snaps to filled), and faint the ones near it can't
        // take (the banner says why for the one under the pointer).
        for (p, ring) in model.map(|m| m.end_rings()).unwrap_or_default() {
            use shock_ui::Ring;
            let Some(q) = gizmo::to_screen(camera, rect, p) else { continue };
            let strong = ui.visuals().strong_text_color();
            let (colour, radius) = match ring {
                Ring::Snapped => (ui.visuals().selection.stroke.color, 7.0),
                Ring::Reaches => (strong, 5.0),
                Ring::Out => (strong.gamma_multiply(0.3), 4.0),
                Ring::Pointed => (ui.visuals().warn_fg_color, 5.0),
            };
            ui.painter().circle_stroke(q, radius, egui::Stroke::new(1.5, colour));
            if ring == Ring::Snapped {
                ui.painter().circle_filled(q, 3.0, colour);
            }
        }
        // A universal joint's bend ring, held.
        if let Some(q) = model.and_then(|m| m.ujoint_end.as_ref()).and_then(|d| d.ring()).and_then(|c| gizmo::to_screen(camera, rect, c)) {
            let colour = ui.visuals().selection.stroke.color;
            ui.painter().circle_stroke(q, 14.0, egui::Stroke::new(2.0, colour));
            ui.painter().circle_filled(q, 2.5, colour);
        }
    } else if let Some(b) = model.and_then(|m| m.point_edit_banner()) {
        // Editing a flexible part's points: Enter or Esc ends it.
        text_banner(ui, rect, b);
        if ui.input(|i| i.key_pressed(egui::Key::Escape) || i.key_pressed(egui::Key::Enter)) {
            act.point_edit_done = true;
        }
    }
    let pressed_on_handle = ui
        .input(|i| i.pointer.press_origin())
        .filter(|_| resp.drag_started_by(egui::PointerButton::Primary) && pressed_on_grip.is_none())
        .and_then(|p| gizmo::hit(&handles, p).map(|h| (h, p)));
    let pressed_on_tip = ui
        .input(|i| i.pointer.press_origin())
        .filter(|_| resp.drag_started_by(egui::PointerButton::Primary) && pressed_on_grip.is_none())
        .and_then(|p| near_tip(p).map(|(out, _)| (out, p)));
    if let Some((out, p)) = pressed_on_tip {
        act.point_handle = Some((out, (p.x * ppp, p.y * ppp)));
    }
    match pressed_on_handle.filter(|_| pressed_on_tip.is_none()) {
        Some((h, p)) if point_arrows => act.point_axis = Some((h.axis, (p.x * ppp, p.y * ppp))),
        Some((h, p)) => act.gizmo_start = Some((h, (p.x * ppp, p.y * ppp))),
        None => {}
    }
    // Letting go of a handle keeps its move.
    if model.and_then(|m| m.transform.as_ref()).is_some_and(|t| t.held) && ui.input(|i| i.pointer.primary_released()) {
        act.transform_keep = true;
    }
    // Edit connections: the focused part's links, which clicks open, and the mode's keys.
    let linking = model.is_some_and(|m| m.links.is_some());
    let badges = match (model.filter(|m| m.links.is_some()), &d.lib) {
        (Some(m), Some(lib)) => links::draw(ui, rect, camera, m, &|p| short_label(lib, m_scene_name(m, p)), act),
        _ => Vec::new(),
    };
    if let Some(m) = model
        && !ui.ctx().egui_wants_keyboard_input()
        && m.placing.is_none()
        && m.transform.is_none()
    {
        ui.input(|i| {
            if d.keys.pressed(i, keymap::Cmd::EditConnections) {
                act.links_set = Some(m.links.is_none().then_some(links::Mode { focus: m.selected, ..Default::default() }));
            } else if linking && i.key_pressed(egui::Key::Escape) && m.links.as_ref().is_some_and(|l| l.guides.is_some()) {
                // Slides along: Esc cancels picking, not the mode.
                act.links_set = Some(m.links.as_ref().map(|l| links::Mode { focus: l.focus, ..Default::default() }));
            } else if linking && i.key_pressed(egui::Key::Escape) && m.links.as_ref().is_some_and(|l| l.menu.is_some()) {
                // A link shown: Esc puts it away first.
                act.links_menu = Some(None);
            } else if linking && i.key_pressed(egui::Key::Escape) {
                act.links_set = Some(None);
            }
        });
    }
    if linking && let Some(m) = model {
        // The focused part's badges are drawn last, over the other markers: they win.
        let badge_at = |p: egui::Pos2| badges.iter().rev().find(|(_, _, q, r)| q.distance(p) <= *r).map(|(part, t, ..)| (*part, *t));
        let picking_guides = m.links.as_ref().is_some_and(|l| l.guides.is_some());
        let click = (resp.clicked() || resp.secondary_clicked()).then(|| resp.interact_pointer_pos()).flatten();
        if let Some(p) = click {
            match (badge_at(p), &m.model.conn) {
                // A marker selects its link (details in the Mechanics pane).
                (Some((part, target)), Some(c)) if !picking_guides => {
                    let inst = c.inst_of[part as usize] as usize;
                    act.links_set = Some(Some(links::Mode { focus: Some(inst), ..Default::default() }));
                    act.links_menu = Some(Some(links::Menu { target, at: p }));
                }
                // Slides along: a click adds a guide, or takes it off.
                _ if picking_guides => {
                    act.pick = Some(((p.x * ppp) as u32, (p.y * ppp) as u32));
                    act.links_pick = Some((p, false));
                }
                // A part is selected as anywhere else (Ctrl or Shift adds it).
                _ => {
                    act.pick = Some(((p.x * ppp) as u32, (p.y * ppp) as u32));
                    act.pick_mode = ui.input(|i| click_mode(i.modifiers));
                }
            }
        }
        // The part under the pointer (not over a badge or a popup) lights up and says its link.
        act.link_hover = Some(resp.hover_pos().filter(|&p| badge_at(p).is_none()).map(|p| ((p.x * ppp) as u32, (p.y * ppp) as u32)));
    }
    let delta = resp.drag_delta();
    // A ball run moves the mechanism itself, and choosing where to pour uses the pointer:
    // dragging parts waits until both are over.
    // Drive mode turns parts; Build moves them (unless a new part is on the cursor).
    let building = model.is_some_and(|m| m.editing());
    let build_play = model.is_some_and(|m| m.build_play);
    let placing_new = model.and_then(|m| m.placing.as_ref()).is_some_and(|p| !p.is_move());
    let turning = model.is_some_and(|m| m.pivot.is_some() || m.transform.is_some());
    let grabbing = if building {
        !placing_new && !turning
    } else {
        *drive_mode && !model.is_some_and(|m| m.model.balls.is_some() || m.model.pour.is_some() || m.model.balls_preparing())
    };
    // The Connect tool: its markers, and presses on them (which neither grab nor select).
    let connecting = building && d.tool == gizmo::Tool::Connect && model.is_some_and(|m| m.connect.is_some());
    let mut connect_took = false;
    if connecting && let (Some(m), Some(lib)) = (model, &d.lib) {
        connect_took = connect_ui::draw(ui, rect, &resp, camera, m, &|p| short_label(lib, m_scene_name(m, p)), &mut act.connect);
        let ppp = ui.ctx().pixels_per_point();
        act.connect_hover = resp.hover_pos().map(|p| ((p.x * ppp) as u32, (p.y * ppp) as u32));
    }
    // Turning about a connector: R's pick, the Rotate tool's dots (which take the press).
    let about_took = building && model.is_some_and(|m| turn_about::draw(ui, rect, &resp, camera, m, d.tool, &mut act.turn_about));
    // The limits in the view (and the Limits pane's end handles, which take the press).
    let limit_dragging = model.is_some_and(|m| limits_ui::viewport(ui, rect, &resp, camera, m, act));
    // The floor path (and, drawing it, its points, which take the presses).
    let path_drawing = model.is_some_and(|m| path_draw::viewport(ui, rect, &resp, camera, m, act));
    if let Some(b) = model.and_then(path_draw::banner) {
        text_banner(ui, rect, b);
    }
    let grabbing = grabbing
        && !build_play
        && pressed_on_grip.is_none()
        && !end_dragging
        && !linking
        && !connecting
        && !limit_dragging
        && !about_took
        && !path_drawing;
    if grabbing && pressed_on_handle.is_none() && resp.drag_started_by(egui::PointerButton::Primary) {
        let p = ui.input(|i| i.pointer.press_origin()).or(resp.interact_pointer_pos()).unwrap_or_default();
        act.grab = Some((p.x * ppp, p.y * ppp));
        act.grab_free = ui.input(|i| i.modifiers.alt);
        // A click that moved a few pixels starts a drag: it selects as the click would have.
        act.pick_mode = ui.input(|i| click_mode(i.modifiers));
    }
    if grabbing && resp.drag_stopped_by(egui::PointerButton::Primary) {
        act.release = true;
    }
    if let Some((sx, sy)) = d.box_start
        && let Some(p) = ui.input(|i| i.pointer.latest_pos())
    {
        let r = egui::Rect::from_two_pos(egui::pos2(sx / ppp, sy / ppp), p).intersect(rect);
        ui.painter().rect_filled(r, 0.0, theme::P.accent.gamma_multiply(0.12));
        ui.painter().rect_stroke(r, 0.0, egui::Stroke::new(1.0, theme::P.accent), egui::StrokeKind::Inside);
        if !ui.input(|i| i.pointer.primary_down()) {
            act.box_end = Some(((p.x * ppp, p.y * ppp), ui.input(|i| i.modifiers.alt)));
        }
    }
    if (grabbing && resp.dragged_by(egui::PointerButton::Primary) && (d.grabbing || act.grab.is_some()))
        || (d.grabbing && resp.drag_stopped_by(egui::PointerButton::Primary))
    {
        if let Some(p) = resp.interact_pointer_pos().or(ui.input(|i| i.pointer.latest_pos())) {
            act.drag_pointer = Some((p.x * ppp, p.y * ppp));
            act.drag_pace = ui.input(|i| drag::Pace::from_modifiers(i.modifiers.shift, i.modifiers.command, i.modifiers.alt));
        }
    } else if let Some(how) = camera_drag(ui, &resp) {
        // The left button is for parts; the camera turns with the right, pans with the middle.
        match how {
            CameraDrag::Orbit => camera.orbit(delta.x, delta.y),
            CameraDrag::Pan => camera.pan(delta.x * ppp, delta.y * ppp, rect.height() * ppp),
        }
        act.camera_moved = true;
    }
    if resp.hovered() {
        let scroll = ui.input(|i| i.smooth_scroll_delta.y);
        if scroll != 0.0 {
            camera.zoom(scroll / 50.0);
            act.camera_moved = true;
        }
    }
    let pouring = model.and_then(|m| m.model.pour.as_ref());
    if resp.clicked()
        && !linking
        && let Some(p) = resp.interact_pointer_pos()
    {
        // While picking where to pour, a click answers that instead of selecting a part (and
        // while adjusting the boxes it does nothing).
        match pouring {
            Some(pour) if pour.draft.is_none() => act.pour_click = Some((p.x * ppp, p.y * ppp)),
            Some(_) => {}
            None if model.is_some_and(|m| m.transform.is_some()) => act.transform_keep = true,
            None if turning => act.pivot_keep = true,
            None if about_took => {}
            None if placing_new && !d.palette_drag => act.place_click = true,
            // Connect takes clicks on its points; one elsewhere selects the part to move.
            None if connecting && connect_took => {}
            None if sticky => {}
            None if path_drawing => {}
            None => {
                act.pick = Some(((p.x * ppp) as u32, (p.y * ppp) as u32));
                act.pick_mode = ui.input(|i| click_mode(i.modifiers));
                act.pick_enter = building && resp.double_clicked();
                if act.pick_enter {
                    act.curve_point = Some((p.x * ppp, p.y * ppp));
                }
            }
        }
    }
    // The pointer over the view moves a new part, also while it is dragged in from the palette
    // (the view does not count as hovered then). Off the view the part hides: let go there (over
    // the palette, say) and it is dropped.
    let pointer = ui.input(|i| i.pointer.latest_pos()).filter(|p| rect.contains(*p) && ui.ctx().layer_id_at(*p) == Some(ui.layer_id()));
    // Pick linked (L, Shift+L) and What hangs from it (Alt+L) pick the part under the pointer; G moves the selection with it, R
    // turns it on its joint (Turn on pivot) and the turn follows it.
    if let Some(m) = model.filter(|m| m.editing() && m.chain.is_none() && m.band.is_none() && m.curve.is_none() && m.links.is_none()) {
        let px = pointer.map(|p| (p.x * ppp, p.y * ppp));
        if m.transform.is_some() {
            act.transform_pointer = px;
            if !ui.ctx().egui_wants_keyboard_input() {
                transform_keys(ui, act);
            }
        } else if m.pivot.is_some() {
            act.pivot_pointer = px;
        } else if m.placing.is_none() && m.turn_pick.is_none() && !ui.ctx().egui_wants_keyboard_input() {
            ui.input(|i| {
                let how = [
                    (keymap::Cmd::SelectLinked, LinkPick::Add),
                    (keymap::Cmd::DeselectLinked, LinkPick::Remove),
                    (keymap::Cmd::SelectHanging, LinkPick::Hanging),
                ]
                .into_iter()
                .find(|&(c, _)| d.keys.pressed(i, c));
                if let (Some((_, how)), Some(px)) = (how, px) {
                    act.link_at = Some((px, how));
                }
                let at = px.or_else(|| act.viewport.map(|v| (v.x + v.w * 0.5, v.y + v.h * 0.5)));
                if m.point_arrows_at().is_some() {
                    // A tube's point carries the handles: G arrows, R rings.
                    if d.keys.pressed(i, keymap::Cmd::Grab) {
                        act.point_turn = Some(false);
                    } else if d.keys.pressed(i, keymap::Cmd::TurnPivot) {
                        act.point_turn = Some(true);
                    }
                } else if !m.selection.is_empty() {
                    if d.keys.pressed(i, keymap::Cmd::Grab) {
                        act.transform_start = at.map(|p| (view::TransformMode::Move, p));
                    } else if d.keys.pressed(i, keymap::Cmd::TurnPivot) {
                        act.pivot_start = true;
                    }
                }
            });
        }
    }
    if let Some(t) = model.and_then(|m| m.pivot.as_ref()) {
        text_banner(ui, rect, t.banner());
    }
    if let Some(t) = model.and_then(|m| m.transform.as_ref()) {
        text_banner(ui, rect, t.readout());
    }
    if placing_new {
        match pointer {
            Some(p) => act.hover = Some((p.x * ppp, p.y * ppp)),
            None => act.place_away = true,
        }
    }
    if d.palette_drag
        && pointer.is_none()
        && let Some(p) = ui.input(|i| i.pointer.latest_pos())
    {
        egui::Tooltip::always_open(ui.ctx().clone(), ui.layer_id(), ui.scope_id().with("drop_hint"), egui::PopupAnchor::Position(p))
            .show(|ui| ui.label("Let go to put it back"));
    }
    // Over the part a palette part would replace: what a click or a drop does there.
    if let Some(r) = model.and_then(|m| m.placing.as_ref()).filter(|p| p.over_replace).and_then(|p| p.replace.as_ref())
        && let Some(p) = pointer
    {
        egui::Tooltip::always_open(
            ui.ctx().clone(),
            ui.layer_id(),
            ui.scope_id().with("replace_hint"),
            egui::PopupAnchor::Position(p + egui::vec2(16.0, 16.0)),
        )
        .show(|ui| ui.label(r.hint(d.palette_drag)));
    }
    if d.palette_drag && ui.input(|i| i.pointer.primary_released()) {
        act.palette_drop = true;
        if placing_new && pointer.is_some() {
            act.place_click = true;
        } else {
            act.place_cancel = true;
        }
    }
    if let Some(m) = model.filter(|m| m.editing() && !ui.ctx().egui_wants_keyboard_input()) {
        // Make cam waiting for a part: Esc drops it (the keys work as ever meanwhile).
        if m.cam_prompt || !m.cam_driver.is_empty() {
            act.cam_cancel = ui.input(|i| i.key_pressed(egui::Key::Escape));
        }
        if m.transform.is_some() {
            // (transform_keys, above)
        } else if m.placing.is_some() {
            place_keys(ui, act);
            tool_keys(ui, &d.keys, d.overlap, false, act);
            // With a palette part on the cursor, Shift+R puts it in the selected part's place.
            if m.placing.as_ref().is_some_and(|p| p.replace.is_some()) && ui.input(|i| d.keys.pressed(i, keymap::Cmd::Replace)) {
                act.action = Some(actions::ActionId::Replace);
            }
        } else if m.chain.is_some() {
            let picked = m.chain.as_ref().is_some_and(|s| !s.picked.is_empty());
            ui.input(|i| {
                act.chain_keep = i.key_pressed(egui::Key::Enter);
                // Esc with links picked clears only the pick.
                act.chain_cancel = i.key_pressed(egui::Key::Escape) && !picked;
                act.chain_pick_clear |= i.key_pressed(egui::Key::Escape) && picked;
                act.chain_size = size_step(i);
                if i.key_pressed(egui::Key::Tab) {
                    act.chain_cycle = if i.modifiers.shift { -1 } else { 1 };
                }
            });
        } else if m.pivot.is_some() {
            // Read outside `ui.input`: the response reads the input itself, and egui's lock is not
            // reentrant (a click that moved a little hung the window).
            let dragged = resp.drag_stopped_by(egui::PointerButton::Primary);
            ui.input(|i| {
                // On top of a click in the view (above), and a click that moved a little.
                act.pivot_keep |= i.key_pressed(egui::Key::Enter) || dragged;
                act.pivot_cancel = i.key_pressed(egui::Key::Escape) || i.pointer.secondary_clicked();
                act.pivot_fine = i.modifiers.command;
                act.pivot_free = i.modifiers.alt;
            });
        } else if m.curve.is_some() {
            ui.input(|i| {
                act.curve_keep |= i.key_pressed(egui::Key::Enter);
                act.curve_cancel = i.key_pressed(egui::Key::Escape);
                act.curve_size = size_step(i);
            });
        } else if m.band.is_some() {
            ui.input(|i| {
                act.band_keep |= i.key_pressed(egui::Key::Enter);
                act.band_cancel = i.key_pressed(egui::Key::Escape);
                act.band_size = size_step(i);
                act.band_mode = i.key_pressed(egui::Key::M);
            });
        } else if m.links.is_some() || m.turn_pick.is_some() {
            // Edit connections, and picking the connector to turn about, take the clicks and Esc
            // (above).
        } else {
            build_keys(ui, m, &d.keys, act);
            actions::keys(ui, m, &d.keys, act);
            if m.pivot.is_none() {
                tool_keys(ui, &d.keys, d.overlap, true, act);
            }
        }
    }
    // What the right-click menu names: the part, or how many.
    let title = model.map(|m| selection_title(m, d.lib.as_deref())).unwrap_or_default();
    // A hub selected: *Program this hub…* in the menu.
    let hub = model.zip(d.lib.as_deref()).and_then(|(m, lib)| program_ui::selected_hub(m, lib));
    if let Some(m) = model.filter(|m| !m.editing() && m.pivot.is_none() && m.links.is_none() && m.path_draw.is_none()) {
        resp.context_menu(|ui| {
            actions::sim_menu(ui, m, &d.keys, &title, act);
            program_ui::menu_item(ui, hub, &mut act.program);
        });
    }
    if let Some(m) = model.filter(|m| m.editing()) {
        let mut bar = None;
        if d.context_bar && !d.grabbing && m.model.drag.is_none() && m.pivot.is_none() && m.transform.is_none() {
            let around = handles.iter().flat_map(|(_, l)| l.iter()).map(|p| egui::Rect::from_min_max(*p, *p)).reduce(|a, b| a.union(b));
            let lib = d.lib.as_deref();
            let name = |p: u32| lib.map_or_else(|| format!("part {p}"), |lib| short_label(lib, m_scene_name(m, p)));
            bar = actions::context_bar(ui, rect, banner_top, m, camera, around, &d.keys, &name, act);
        }
        // The pose box beside the selection, with the Move and Rotate tools (also during G and
        // R, with what has moved).
        if matches!(d.tool, gizmo::Tool::Move | gizmo::Tool::Rotate)
            && !d.grabbing
            && m.model.drag.is_none()
            && m.pivot.is_none()
            && (m.placing.is_none() || m.transform.is_some())
            && let Some(at) = actions::selection_rect(rect, m, camera)
        {
            // Beside the handles and the context bar too, so it covers none of them.
            let at = handles.iter().flat_map(|(_, l)| l.iter()).fold(at, |r, p| r.union(egui::Rect::from_min_max(*p, *p)));
            let at = bar.map_or(at, |b| at.union(b));
            pose_box::draw(ui, rect, at, m, act);
        }
        if m.pivot.is_none() && m.transform.is_none() && m.links.is_none() && m.path_draw.is_none() {
            resp.context_menu(|ui| {
                // Show in palette: the selection is one part (or copies of it).
                let part = actions::one_part(m.selection.iter().map(|&i| parts_bodies::library_part(m, i)));
                let reveal = part.map(|n| (n.clone(), cat.and_then(|c| c(&n))));
                actions::context_menu(ui, m, &d.keys, &title, reveal, act);
                program_ui::menu_item(ui, hub, &mut act.program);
            });
        }
        actions::palette(ui.ctx(), m, &d.keys, act);
    }
    if let Some(p) = model.filter(|m| m.transform.is_none()).and_then(|m| m.placing.as_ref()) {
        act.place_free = ui.input(|i| i.modifiers.alt);
        act.place_grid = Some(ui.input(|i| view::grid_for(d.grid.steps().across, i.modifiers.shift, i.modifiers.command)));
        place_banner(ui, rect, p);
    }
    if let Some(m) = model.filter(|m| m.chain.is_some()) {
        chain_ui::banner_ui(ui, rect, m, act);
    }
    if let Some(m) = model.filter(|m| m.band.is_some()) {
        band_ui::banner_ui(ui, rect, m, act);
    }
    if let Some(s) = model.and_then(|m| m.curve.as_ref()) {
        text_banner(ui, rect, curve_ui::banner(s));
    }
    if let Some(m) = model.filter(|m| m.model.swing.is_some()) {
        text_banner(ui, rect, linkage::banner(&m.model, &|p| m_scene_name(m, p).stem().to_string()));
    }
    if let Some(pour) = pouring {
        if pour.draft.is_some() {
            setup_editor(ui, rect, camera, pour, act);
        }
        let (searching, overlapping) = model.map_or((false, false), |m| (m.sink_bin.searching(), m.sink_bin.overlapping()));
        pour_banner(ui, rect, banner_top, pour, (searching, overlapping), act);
    }

    if let Some(f) = &d.follow {
        follow_chip(ui, rect, f, &d.keys, act);
    }
    // Playing a model that computes slower than it runs: the play head waits for more.
    if let Some(wait) = model.and_then(|m| m.model.play_wait()) {
        computing_chip(ui, rect, wait, d.follow.is_some());
    }
    // Space plays in Simulate, and in Build too (editing locked until it stops: Space or Esc).
    if !ui.ctx().egui_wants_keyboard_input() && ui.input(|i| d.keys.pressed(i, keymap::Cmd::Play)) {
        act.toggle_play = true;
    }
    // A problem in focus takes the banner's place (and Esc, which leaves the focus first).
    if let Some(m) = model.filter(|m| m.build_play && m.focus.and_then(|f| m.model.problems.get(f)).is_none()) {
        if !ui.ctx().egui_wants_keyboard_input() && ui.input(|i| i.key_pressed(egui::Key::Escape)) {
            act.stop_build_play = true;
        }
        build_play_banner(ui, rect, banner_top, m, &d.keys, act);
    }
    // A driven part held back by contacts while playing: what holds it, and fixes.
    if let Some(m) = model.filter(|m| m.model.playing && m.focus.is_none()) {
        stuck_ui::banner(ui, rect, m, &|p| part_name(d.lib.as_deref(), m, p), act);
    }
    if let Some(m) = model
        && let Some(pr) = m.focus.and_then(|f| m.model.problems.get(f))
    {
        focus_banner(ui, rect, banner_top, m, d.lib.as_deref(), pr, m.problem_after, act);
        if m.problem_after {
            fix_links(ui, rect, m, camera, pr);
        }
    }
    if let Some(m) = model
        && m.snap_focus.is_some()
        && m.focus.is_none()
        && ui.input(|i| i.key_pressed(egui::Key::Escape))
    {
        act.snap_focus = Some(None);
    }
    if let Some(m) = model
        && m.diff.as_ref().is_some_and(|d| d.focus.is_some())
        && m.focus.is_none()
        && m.snap_focus.is_none()
        && ui.input(|i| i.key_pressed(egui::Key::Escape))
    {
        act.diff_focus = Some(None);
    }
    if let Some(m) = model {
        // Speeds and torques are Simulate's overlays: a swing or a Drive mode drag in Build shows none.
        if !m.build {
            rpm_labels(ui, rect, m, camera, overlay.rpm, overlay.torque);
        }
        // Paused with a part selected: what pushes it, where.
        why_ui::arrows(ui, rect, m, camera);
        if overlay.settings {
            why_ui::legend(ui, rect, m, act);
        }
        // Playing waits while the cams are measured: say so, or it looks stuck.
        if m.model.playing && m.model.finding_cams() {
            let painter = ui.painter_at(rect);
            let g = painter.layout_no_wrap(
                "Measuring the cams… the run starts when they are ready".into(),
                egui::FontId::proportional(12.0),
                theme::P.accent,
            );
            let pos = rect.center_bottom() + egui::vec2(-g.size().x * 0.5, -crate::keys_bar::HEIGHT - 16.0 - g.size().y);
            painter.rect_filled(egui::Rect::from_min_size(pos, g.size()).expand(6.0), 4.0, theme::P.overlay_bg);
            painter.galley(pos, g, theme::P.accent);
            ui.ctx().request_repaint();
        }
        controls_ui::motor_labels(ui, rect, m, camera);
        // Simulate, or Build while driving or playing: the controllers are worked.
        if !m.build || *drive_mode || m.build_play {
            controller_ui::handles(ui, rect, m, camera, &mut act.timeline);
            controller_ui::pieces(ui, rect, m, camera, &mut act.timeline);
        }
        // Pressure labels: an overlay, while driving or playing.
        if overlay.air && (*drive_mode || m.model.playing || m.build_play) {
            air_view::labels(ui, rect, m, camera);
        }
        motion_labels(ui, rect, m, camera);
        diff_arrows(ui, rect, m, camera);
        // The Selection pane is drawn after the view: what it marked last frame holds for this one.
        if let Some(h) = act.connection_hover.or_else(|| joint_ui::Hover::last(ui.ctx())) {
            connection_hover(ui, rect, m, camera, h);
        }
    }

    // Drive mode: a frame round the view and a badge, so a drag's effect is never a surprise.
    if *drive_mode && model.is_some() {
        let painter = ui.painter_at(rect);
        painter.rect_stroke(rect.shrink(1.5), 0.0, egui::Stroke::new(3.0, theme::P.accent), egui::StrokeKind::Inside);
        let text =
            if building { "Drive mode: drags turn parts · D: leave, back to rest" } else { "Drive mode: drags turn parts · D: leave" };
        // Dark text on the bright accent, in the lower right corner above the keys bar.
        let galley = painter.layout_no_wrap(text.into(), egui::FontId::proportional(13.0), theme::P.on_accent);
        let pos = rect.right_bottom() - galley.size() - egui::vec2(20.0, keys_bar::HEIGHT + 14.0);
        let badge = egui::Rect::from_min_size(pos, galley.size()).expand2(egui::vec2(8.0, 4.0));
        painter.rect_filled(badge, 4.0, theme::P.accent);
        painter.galley(pos, galley, theme::P.on_accent);
        // A limit set by dragging: where the last drag let go, as the joint's lower or upper end.
        if let Some(m) = model
            && m.model.drag.is_none()
            && let (Some(ld), Some(mech), Some(c)) = (m.model.last_drag, m.model.mech.as_deref(), m.model.conn.as_ref())
        {
            limit_bar(ui, badge, ld, mech, c, act);
        }
        // In Build the pose goes when drive mode does: Keep pose, beside the badge, saves it.
        if building && model.is_some_and(|m| m.model.posed()) {
            let key = d.keys.label(keymap::Cmd::KeepPose).map_or(String::new(), |k| format!(" ({k})"));
            let size = egui::vec2(110.0, badge.height());
            let at = egui::Rect::from_min_size(badge.left_top() - egui::vec2(size.x + 8.0, 0.0), size);
            let button = egui::Button::new(egui::RichText::new(format!("Keep pose{key}")).color(theme::P.on_accent)).fill(theme::P.accent);
            if ui.put(at, button).help("drive-mode").clicked() {
                act.keep_pose = true;
            }
        }
    }

    // FPS counter in the top-right corner of the 3D view, under the menus.
    if d.recording {
        return;
    }
    let text = format!("{:.0} FPS  {:.1} ms\n{} / {} parts", 1000.0 / d.frame_ms.max(0.01), d.frame_ms, d.stats.visible, d.stats.instances);
    let painter = ui.painter_at(rect);
    let galley = painter.layout(text, egui::FontId::monospace(13.0), theme::P.overlay_label, f32::INFINITY);
    let pos = rect.right_top() + egui::vec2(-galley.size().x - 12.0, header + 10.0);
    let bg = egui::Rect::from_min_size(pos, galley.size()).expand(5.0);
    painter.rect_filled(bg, 4.0, theme::P.overlay_bg);
    painter.galley(pos, galley, egui::Color32::WHITE);
}

/// The viewport's header, Blender-style in its top-right corner: View (how the model is drawn) and
/// Overlays (what is drawn over it: Build and Simulate each have their own). Returns its height.
fn viewport_menus(
    ui: &mut egui::Ui,
    rect: egui::Rect,
    model: Option<&ModelView>,
    settings: &mut kb_render::RenderSettings,
    overlay: &mut conn_view::OverlayOptions,
    d: &UiData,
    act: &mut UiActions,
) -> f32 {
    let bar = egui::Rect::from_min_size(rect.right_top() + egui::vec2(-320.0, 6.0), egui::vec2(312.0, 26.0));
    let build = model.is_none_or(|m| m.build);
    ui.scope_builder(egui::UiBuilder::new().max_rect(bar).layout(egui::Layout::right_to_left(egui::Align::Center)), |ui| {
        let frame = |ui: &mut egui::Ui, add: &mut dyn FnMut(&mut egui::Ui)| {
            egui::Frame::new().fill(theme::P.overlay_bg).corner_radius(4.0).inner_margin(egui::Margin::symmetric(4, 2)).show(ui, |ui| add(ui));
        };
        // The dropdowns stay open while toggles are clicked, so several can be set in one go.
        let stay = || egui::containers::menu::MenuConfig::new().close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside);
        let toggle = |ui: &mut egui::Ui, on: &mut bool, label: &str, tip: &str| {
            let mut item = MenuItem::new(label).check(*on);
            if !tip.is_empty() {
                item = item.tip(tip);
            }
            if item.show(ui).clicked() {
                *on = !*on;
            }
        };
        frame(ui, &mut |ui| {
            let on = [overlay.connectors, overlay.joints, overlay.clusters, overlay.air, overlay.settings]
                .into_iter()
                .chain(if build { [overlay.missing, overlay.steps, overlay.snap_targets, false, false] } else { [overlay.gears, overlay.motion, overlay.rpm, overlay.torque, false] })
                .filter(|&b| b)
                .count();
            let title = match (build, on) {
                (true, 0) => "Overlays: Build".to_string(),
                (false, 0) => "Overlays: Simulate".to_string(),
                (true, n) => format!("Overlays: Build · {n}"),
                (false, n) => format!("Overlays: Simulate · {n}"),
            };
            egui::containers::menu::MenuButton::new(title)
                .config(stay())
                .ui(ui, |ui| {
                    kit::menu_setup(ui);
                    ui.set_min_width(240.0);
                    kit::menu_header(ui, "Always");
                    toggle(ui, &mut overlay.connectors, "Connectors", "Every connector: studs, holes, pins, axles");
                    toggle(ui, &mut overlay.joints, "Joints", "The connections between parts and how they move");
                    toggle(ui, &mut overlay.clusters, "Bodies", "Each rigid body in its own colour, the frame grey");
                    toggle(ui, &mut overlay.air, "Air pressure", "While driving (D) or playing: the pressure by each cylinder, pump and tank");
                    toggle(
                        ui,
                        &mut overlay.settings,
                        "Settings",
                        "Each part tinted by the setting that applies to it: contacts off, passing through a part, fixed to the frame, driven by a hub. A legend shows in the view.",
                    );
                    kit::menu_sep(ui);
                    if build {
                        kit::menu_header(ui, "Build");
                        toggle(ui, &mut overlay.missing, "Missing data", "Red: parts without connector data. Amber: parts attached to nothing. The rest grey.");
                        toggle(ui, &mut overlay.steps, "Build steps", "Each build step in its own colour");
                        toggle(
                            ui,
                            &mut overlay.snap_targets,
                            "Snap targets",
                            "While placing: the other connections the snap considered (blue), next to the one it took (green)",
                        );
                    } else {
                        kit::menu_header(ui, "Simulate");
                        toggle(ui, &mut overlay.gears, "Gear meshes", "");
                        let measuring = model.is_some_and(|m| m.model.motion_busy());
                        toggle(
                            ui,
                            &mut overlay.motion,
                            if measuring { "Range of motion (measuring…)" } else { "Range of motion" },
                            "Fans for parts that swing back and forth, bands for slides, measured over the whole cycle",
                        );
                        toggle(ui, &mut overlay.rpm, "rpm", "While driving: the speed of each turning shaft");
                        toggle(
                            ui,
                            &mut overlay.torque,
                            "Torque",
                            "While driving: the torque on each turning shaft at the motor's working load (stall in brackets), after gear losses. Amber or red where a part on the shaft may slip, skip or break.",
                        );
                        if let Some(m) = model {
                            kit::menu_sep(ui);
                            kit::menu_header(ui, "Parts");
                            for (i, label) in [
                                (view::Isolation::All, "All parts"),
                                (view::Isolation::MovingOnly, "Moving parts only"),
                                (view::Isolation::MovingGhost, "Moving + ghosted rest"),
                            ] {
                                if MenuItem::new(label).radio(m.isolation == i).show(ui).clicked() {
                                    act.isolation = Some(i);
                                }
                            }
                        }
                    }
                })
                .0
                .help("overlays");
        });
        frame(ui, &mut |ui| {
            egui::containers::menu::MenuButton::new("View").config(stay()).ui(ui, |ui| {
                kit::menu_setup(ui);
                ui.set_min_width(230.0);
                kit::menu_header(ui, "Look");
                let rendered = MenuItem::new("Rendered")
                    .check(settings.rendered)
                    .enabled(!settings.xray)
                    .why("X-ray shows the build view")
                    .tip("Materials, shadows and studio light, with everything still editable. Rendered by this app: no Blender needed")
                    .show(ui)
                    .help("rendered-view");
                if rendered.clicked() {
                    settings.rendered = !settings.rendered;
                }
                if settings.rendered {
                    MenuItem::new("Rendered look").submenu(ui, |ui| {
                        toggle(ui, &mut settings.rendered_edges, "Edges", "");
                        line_width_menu(ui, d.edge_widths[1], settings.rendered_edges, &mut |w| act.set_edge_width = Some((true, w)));
                        toggle(ui, &mut settings.rendered_ground, "Ground", "");
                        kit::menu_sep(ui);
                        kit::menu_header(ui, "Light");
                        for (name, _) in rendered::WORLDS {
                            if MenuItem::new(name).radio(d.world == name).show(ui).clicked() {
                                act.set_world = Some(name.to_string());
                            }
                        }
                        // A light of your own: the file in use shows as the chosen one.
                        if !rendered::WORLDS.iter().any(|w| w.0 == d.world) {
                            MenuItem::new(rendered::world_label(&d.world)).radio(true).tip(&d.world).show(ui);
                        }
                        if MenuItem::new("Open .hdr…")
                            .tip("Light the model with a Radiance .hdr map of your own: a photo studio, a sky, a room")
                            .show(ui)
                            .clicked()
                        {
                            act.open_hdr = true;
                        }
                        kit::menu_sep(ui);
                        let mut catcher = d.shadow_catcher;
                        toggle(ui, &mut catcher, "Shadow catcher", "The floor disappears and only the model's shadows stay, over the backdrop");
                        if catcher != d.shadow_catcher {
                            act.set_shadow_catcher = Some(catcher);
                        }
                        if let Some(c) = swatch_row(ui, "Floor", &settings::FLOORS, d.floor) {
                            act.set_floor = Some(c);
                        }
                        if let Some(c) = swatch_row(ui, "Backdrop", &settings::BACKDROPS, d.backdrop) {
                            act.set_backdrop = Some(c);
                            act.set_backdrop_map = Some(false);
                        }
                        let mut map = d.backdrop_map;
                        toggle(ui, &mut map, "Show the light behind", "The light's own map shows behind the model instead of the backdrop colour");
                        if map != d.backdrop_map {
                            act.set_backdrop_map = Some(map);
                        }
                    });
                }
                toggle(ui, &mut settings.edges, "Edges", "");
                if MenuItem::new("Conditional lines").check(settings.cond_lines).enabled(settings.edges).why("Edges are off").show(ui).clicked() {
                    settings.cond_lines = !settings.cond_lines;
                }
                line_width_menu(ui, d.edge_widths[0], settings.edges, &mut |w| act.set_edge_width = Some((false, w)));
                toggle(
                    ui,
                    &mut settings.xray,
                    "X-ray",
                    "The selection stays solid and every other part turns to faint glass, so it shows through what covers it. With nothing selected, the parts are glass and the lines inside show through",
                );
                let mut aa = d.anti_aliasing;
                toggle(ui, &mut aa, "Anti-aliasing", "Smooth the edges of the parts. Turn it off for more speed on a slow GPU.");
                if aa != d.anti_aliasing {
                    act.set_anti_aliasing = Some(aa);
                }
                toggle(ui, &mut settings.ground, "Ground grid", "A stud grid on the ground under the model");
                let mut dim = d.dim_outside;
                if MenuItem::new("Dim the rest in a submodel")
                    .check(dim)
                    .tip("While editing inside a submodel, the rest of the model is faded. Off: it shows as usual (and still can't be picked).")
                    .show(ui)
                    .help("submodels")
                    .clicked()
                {
                    dim = !dim;
                    act.set_dim_outside = Some(dim);
                }
                if MenuItem::new("Context bar").check(d.context_bar).show(ui).help("context-bar").clicked() {
                    act.set_context_bar = Some(!d.context_bar);
                }
                kit::menu_sep(ui);
                kit::menu_header(ui, "Detail");
                for (lod, label) in [(None, "Auto"), (Some(Lod::High), "High"), (Some(Lod::Normal), "Normal"), (Some(Lod::Low), "Low")] {
                    if MenuItem::new(label).radio(settings.forced_lod == lod).show(ui).clicked() {
                        settings.forced_lod = lod;
                    }
                }
                kit::menu_header(ui, "Auto quality");
                for (q, label, tip) in [
                    (settings::AutoQuality::High, "High", "Parts stay in high detail even when fairly small on screen. Needs the most from the graphics card."),
                    (settings::AutoQuality::Medium, "Medium", "In between."),
                    (settings::AutoQuality::Low, "Low", "High detail only very close in, for more speed."),
                ] {
                    let item = MenuItem::new(label).radio(d.auto_quality == q).enabled(settings.forced_lod.is_none()).why("Detail is not on Auto");
                    if item.tip(tip).show(ui).clicked() {
                        act.set_auto_quality = Some(q);
                    }
                }
                kit::menu_sep(ui);
                ui.horizontal(|ui| {
                    kit::menu_header(ui, "Background");
                    if d.background != settings::DEFAULT_BACKGROUND && ui.small_button("Reset").clicked() {
                        act.set_background = Some(settings::DEFAULT_BACKGROUND);
                    }
                })
                .response
                .help("view-camera");
                ui.horizontal(|ui| {
                    ui.add_space(8.0);
                    ui.spacing_mut().item_spacing.x = 6.0;
                    for (c, name) in settings::BACKGROUNDS {
                        let (r, resp) = ui.allocate_exact_size(egui::vec2(18.0, 18.0), egui::Sense::click());
                        ui.painter().rect_filled(r, 3.0, egui::Color32::from_rgb(c[0], c[1], c[2]));
                        let stroke = if c == d.background { theme::P.accent } else { theme::P.border };
                        ui.painter().rect_stroke(r, 3.0, egui::Stroke::new(1.0, stroke), egui::StrokeKind::Inside);
                        if resp.on_hover_text(name).clicked() {
                            act.set_background = Some(c);
                        }
                    }
                });
                ui.add_space(4.0);
                // Any colour, in the menu itself: a picker in a popup of its own would shut the menu.
                ui.collapsing("Any colour…", |ui| {
                    let [r, g, b] = d.background;
                    let mut c = egui::Color32::from_rgb(r, g, b);
                    if egui::widgets::color_picker::color_picker_color32(ui, &mut c, egui::widgets::color_picker::Alpha::Opaque) {
                        act.set_background = Some([c.r(), c.g(), c.b()]);
                    }
                });
                kit::menu_sep(ui);
                follow_items(ui, model, d, act);
                path_items(ui, model, act);
                let hidden = model.is_some_and(|m| !m.hidden.is_empty());
                let selected = model.is_some_and(|m| !m.selection.is_empty());
                kit::menu_sep(ui);
                let key = |c| d.keys.label(c).unwrap_or_default();
                if MenuItem::new("Hide selected")
                    .icon(icon::EYE_SLASH)
                    .key(key(keymap::Cmd::HideSelected))
                    .enabled(selected)
                    .why("Select parts first")
                    .show(ui)
                    .help("hide")
                    .clicked()
                {
                    act.hide = Some(view::Hide::Selected);
                    ui.close();
                }
                if MenuItem::new("Hide the rest").key(key(keymap::Cmd::HideOthers)).enabled(selected).why("Select parts first").show(ui).help("hide").clicked() {
                    act.hide = Some(view::Hide::Others);
                    ui.close();
                }
                if MenuItem::new("Show hidden")
                    .icon(icon::EYE)
                    .key(key(keymap::Cmd::ShowHidden))
                    .enabled(hidden)
                    .why("Nothing is hidden")
                    .show(ui)
                    .help("hide")
                    .clicked()
                {
                    act.hide = Some(view::Hide::ShowAll);
                    ui.close();
                }
            });
        });
    });
    bar.height() + 6.0
}

/// The View menu: the UI's zoom, framing the model and, in developer mode (or while it is open,
/// to leave it), the connector editor.
fn view_menu(ui: &mut egui::Ui, d: &UiData, model: Option<&ModelView>, parts_mode: bool, act: &mut UiActions) {
    ui.menu_button("View", |ui| {
        kit::menu_setup(ui);
        ui.set_min_width(220.0);
        let key = |c| d.keys.label(c).unwrap_or_default();
        let (min, max) = (settings::UI_SCALES[0], settings::UI_SCALES[settings::UI_SCALES.len() - 1]);
        if MenuItem::new("Zoom UI in")
            .icon(icon::ZOOM_IN)
            .key(key(keymap::Cmd::UiBigger))
            .enabled(d.ui_scale < max - 0.001)
            .why("The UI is at its largest")
            .show(ui)
            .help("ui-size")
            .clicked()
        {
            act.set_ui_scale = Some(settings::ui_scale_step(d.ui_scale, true));
        }
        if MenuItem::new("Zoom UI out")
            .icon(icon::ZOOM_OUT)
            .key(key(keymap::Cmd::UiSmaller))
            .enabled(d.ui_scale > min + 0.001)
            .why("The UI is at its smallest")
            .show(ui)
            .help("ui-size")
            .clicked()
        {
            act.set_ui_scale = Some(settings::ui_scale_step(d.ui_scale, false));
        }
        let reset = format!("Reset UI zoom ({:.0}%)", d.ui_scale * 100.0);
        if MenuItem::new(reset)
            .key(key(keymap::Cmd::UiScaleReset))
            .enabled((d.ui_scale - 1.0).abs() > 0.001)
            .why("The UI is at 100%")
            .show(ui)
            .help("ui-size")
            .clicked()
        {
            act.set_ui_scale = Some(1.0);
        }
        kit::menu_sep(ui);
        if MenuItem::new("Frame all").icon(icon::FRAME).key(key(keymap::Cmd::FrameAll)).show(ui).help("view-camera").clicked() {
            act.frame_all = true;
        }
        if model.is_some() && !parts_mode {
            follow_items(ui, model, d, act);
            path_items(ui, model, act);
        }
        if d.developer || parts_mode {
            kit::menu_sep(ui);
            if MenuItem::new("Connector editor").icon(icon::CODE).check(parts_mode).show(ui).help("connector-editor").clicked() {
                act.parts_mode = Some(!parts_mode);
            }
        }
    });
}

/// Where the Save layout window keeps the name being typed (open while set).
fn layout_name_id() -> egui::Id {
    egui::Id::unique("save layout name")
}

/// The Window menu: the workspace's panes, ticked while open (the Viewport always is, so it is
/// not listed), and its layouts: the ones saved by name, Save layout as…, Delete and Reset to
/// default.
fn window_menu(ui: &mut egui::Ui, layouts: &mut dock::Layouts, workspace: dock::Workspace) {
    ui.menu_button("Window", |ui| {
        kit::menu_setup(ui);
        kit::menu_header(ui, &format!("Panes · {}", workspace.title()));
        let dock = layouts.get(workspace);
        for pane in workspace.pane_list().filter(|&p| p != dock::Pane::Viewport) {
            let open = dock.is_open(pane);
            if MenuItem::new(pane.title()).check(open).show(ui).help("workspace").clicked() {
                if open {
                    dock.hide(pane);
                } else {
                    dock.show(pane);
                }
            }
        }
        kit::menu_sep(ui);
        kit::menu_header(ui, "Layouts");
        let names = layouts.names(workspace);
        for name in &names {
            if MenuItem::new(name).icon(icon::LAYOUT).tip("Use this layout").show(ui).help("workspace").clicked() {
                layouts.apply_named(workspace, name);
                ui.close();
            }
        }
        if MenuItem::new("Save layout as…").show(ui).help("workspace").clicked() {
            ui.data_mut(|d| d.insert_temp(layout_name_id(), String::new()));
            ui.close();
        }
        MenuItem::new("Delete").enabled(!names.is_empty()).why("No layouts saved yet").submenu(ui, |ui| {
            for name in &names {
                if MenuItem::new(name).show(ui).clicked() {
                    layouts.delete_named(workspace, name);
                    ui.close();
                }
            }
        });
        if MenuItem::new("Reset to default").icon(icon::UNDO).show(ui).help("workspace").clicked() {
            layouts.get(workspace).reset();
            ui.close();
        }
    });
}

/// Save layout as…: a name for the workspace's layout as it is now (a name in use is replaced).
fn save_layout_window(ctx: &egui::Context, layouts: &mut dock::Layouts, workspace: dock::Workspace) {
    let Some(mut name) = ctx.data(|d| d.get_temp::<String>(layout_name_id())) else { return };
    let mut open = true;
    let mut done = false;
    let taken = layouts.names(workspace).iter().any(|n| n == name.trim());
    let modal = egui::Modal::new(egui::Id::unique("save_layout")).frame(kit::dialog_frame()).show(ctx, |ui| {
        ui.set_width(420.0);
        kit::dialog_title(ui, "Save layout");
        kit::text(ui, format!("A name for this {} layout:", workspace.title()), theme::P.text);
        ui.add_space(theme::space::M);
        let edit = ui.add(egui::TextEdit::singleline(&mut name).hint_text("Small screen").desired_width(f32::INFINITY));
        kit::hold_focus(&edit);
        if taken {
            ui.add_space(theme::space::S);
            kit::text(ui, "A layout of that name is replaced.", theme::P.warn);
        }
        let a = kit::DialogButtons::new(kit::Btn::primary("Save")).enabled(!name.trim().is_empty()).show(ui);
        if a.confirm {
            layouts.save_named(workspace, &name);
        }
        done = a.confirm || a.cancel;
    });
    open &= !modal.should_close();
    ctx.data_mut(|d| {
        if done || !open {
            d.remove::<String>(layout_name_id());
        } else {
            d.insert_temp(layout_name_id(), name);
        }
    });
}

fn state_text(s: kb_mech::IslandState) -> (&'static str, egui::Color32) {
    match s {
        kb_mech::IslandState::Idle => ("idle", theme::P.text_weak),
        kb_mech::IslandState::Moving => ("turning", theme::P.ok),
        kb_mech::IslandState::Locked => ("locked (cannot turn)", theme::P.warn),
        kb_mech::IslandState::Jammed => ("JAMMED", theme::P.error),
        kb_mech::IslandState::Bound => ("linkage binds", theme::P.error),
        kb_mech::IslandState::AtLimit => ("stopped at a limit", theme::P.warn),
    }
}

/// Mechanism overview: time, counts, problems, the motor model and the interference check.
fn mechanism_summary(ui: &mut egui::Ui, m: &ModelView, mech: &kb_mech::Mechanism, act: &mut UiActions) {
    let trains = mech.islands.iter().filter(|i| !i.couplings.is_empty()).count();
    let driven = problems::driven_islands(mech);
    let is_locked = |i: &kb_mech::IslandReport| i.state == kb_mech::IslandState::Locked && !i.couplings.is_empty();
    // A train its linkage holds rigid from the start: with the locked ones when nothing drives it.
    let is_held = |i: &kb_mech::IslandReport| i.state == kb_mech::IslandState::Bound && i.free_dof == 0;
    let locked = mech.islands.iter().zip(&driven).filter(|(i, d)| is_locked(i) && **d).count();
    let idle = mech.islands.iter().zip(&driven).filter(|(i, d)| (is_locked(i) || is_held(i)) && !**d).count();
    let jammed = mech.islands.iter().filter(|i| i.state == kb_mech::IslandState::Jammed).count();
    let bound = mech.islands.iter().zip(&driven).filter(|(i, d)| i.state == kb_mech::IslandState::Bound && !(is_held(i) && !**d)).count();
    match Some(m.model.speed).filter(|&s| m.model.playing && s < 0.95) {
        // Computed ahead and played back at real speed: say how far ahead, and when it waits.
        Some(s) if m.model.computes_ahead() => {
            let text = if m.model.play_waiting {
                format!("Mechanism · t = {:.2} s · computing ahead ({:.1} s ready)", mech.t, m.model.play_ahead)
            } else {
                format!("Mechanism · t = {:.2} s · {:.1} s computed ahead", mech.t, m.model.play_ahead)
            };
            ui.colored_label(theme::P.warn, text).on_hover_text(format!(
                "This model takes longer to compute than it runs (it computes at {s:.2}× real time). It plays at real speed \
                 from what is computed ahead, and waits now and then for more."
            ));
        }
        // A model that cannot keep up runs in slow motion.
        Some(s) => {
            ui.colored_label(theme::P.warn, format!("Mechanism · t = {:.2} s · {s:.2}× real time", mech.t))
                .on_hover_text("The model takes longer to simulate than the frame allows: it runs slower than real time.");
        }
        None => {
            ui.label(format!("Mechanism · t = {:.2} s", mech.t));
        }
    }
    ui.weak(format!("{} moving bodies · {trains} gear trains · {} linkage loops", mech.coord_count(), mech.closures.len()));
    if !mech.unconnected_motors.is_empty() {
        let n = mech.unconnected_motors.len();
        ui.colored_label(
            theme::P.warn,
            format!("{n} motor{} not connected: {} nothing", if n == 1 { "" } else { "s" }, if n == 1 { "it turns" } else { "they turn" }),
        )
        .help("motors");
    }
    if locked + jammed > 0 {
        ui.colored_label(theme::P.warn, format!("{locked} locked, {jammed} jammed gear trains"));
    }
    if idle > 0 {
        ui.weak(format!("{idle} gear train{} nothing drives can't turn", if idle == 1 { "" } else { "s" }))
            .on_hover_text("Not counted as problems: no motor or driver turns them");
    }
    if bound > 0 {
        ui.colored_label(theme::P.error, format!("{bound} linkages bind"));
    }
    controls_ui::panel(ui, m, mech, &|p| m_scene_name(m, p).stem().to_string());
    mechanism_ui::simulated(ui, m, mech, &|p| m_scene_name(m, p).stem().to_string(), act);
    ui.horizontal_wrapped(|ui| {
        if !m.model.hits.is_empty() {
            ui.colored_label(theme::P.warn, format!("{} part pairs collide", m.model.hits.len()));
        }
        if ui.link("Collisions and other checks: the Checks fold").clicked() {
            mechanics_ui::set_tab(ui.ctx(), mechanics_ui::Tab::Checks);
        }
    });
    ui.weak("Play, speeds, driven parts and balls are on the Play pane.");
}

/// The Mechanics pane's Checks tab: Run checks (placement, and collisions over a cycle), the
/// problems, and the placement check's moves to step through.
fn checks_tab(ui: &mut egui::Ui, m: &ModelView, act: &mut UiActions) {
    use kit::Btn;
    let moves = m.model.mech.as_deref().is_some_and(|mech| !mech.drivers.is_empty() || !mech.motors.is_empty());
    let busy = m.model.snap_busy() || m.model.interference_busy();
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = theme::space::L;
        if ui
            .add_enabled(!busy && m.model.conn.is_some(), Btn::primary("Run checks"))
            .on_hover_text("Parts placed a little off a connection, and parts that collide as the model moves")
            .help("interference")
            .clicked()
        {
            act.snap_check = true;
            act.sweep = moves;
        }
        if busy {
            ui.spinner();
            ui.label(egui::RichText::new("Checking…").size(theme::size::LABEL).color(theme::P.text_weak));
        } else {
            let mut live = m.model.live_check;
            if ui.checkbox(&mut live, "while playing").on_hover_text("Check for collisions while the model plays").changed() {
                act.toggle_live_check = true;
            }
        }
    });
    let clear = listed_problems(m).next().is_none()
        && m.missing.is_empty()
        && m.moved_parts.is_empty()
        && m.model.snap.is_none()
        && !m.model.snap_busy()
        && m.model.hits.is_empty()
        && !pneumatic_convert::offered(m)
        && m.loose_sets == 0
        && m.flex_axle_sets == 0;
    if clear {
        kit::empty(
            ui,
            icon::CHECK_CIRCLE,
            "Nothing to look at",
            "Problems update after each edit. Run checks also finds parts a little off and parts that collide as the model moves.",
        );
    }
    // A model whose pneumatics are only drawn (LDCad's): the app offers to make them run.
    if pneumatic_convert::checks_note(ui, m) {
        act.action = Some(actions::ActionId::ConvertPneumatics);
    }
    // Shocks, actuators and cylinders drawn as loose pieces: the app offers to make them whole.
    if shock_convert::checks_note(ui, m) {
        act.action = Some(actions::ActionId::MakePiecesWhole);
    }
    // Flexible axles made in LDCad: the app offers to make them ours (smooth, editable).
    if flex_axle_convert::checks_note(ui, m) {
        act.action = Some(actions::ActionId::ConvertFlexAxles);
    }
    // Parts the library lacks: which, and what to do about them.
    let asked = missing_parts::checks(ui, &m.missing);
    if asked.resolve {
        act.pal.resolve_model = true;
    }
    if asked.add_studio.is_some() {
        act.add_studio_parts = asked.add_studio;
    }
    // Parts named by numbers the library has moved: the app offers the new numbers.
    if moved_parts::checks(ui, &m.moved_parts) {
        act.pal.update_moved = true;
    }
    problem_list(ui, m, act);
    if !m.model.hits.is_empty() {
        let n = m.model.hits.len();
        kit::gap(ui);
        kit::section(ui, "Collisions", Some("over one cycle"), |_| {});
        kit::note(ui, kit::Tone::Warn, &format!("{n} part pair{} collide as the model moves.", if n == 1 { "" } else { "s" }), None);
    }
    if m.model.conn.is_some() && (m.model.snap.is_some() || m.model.snap_busy()) {
        placement_panel(ui, m, act);
    }
    kit::footer(ui, Some(icon::INFO), "Overlap: while you place a part, O checks it doesn't overlap another (Settings › Building).");
}

/// The problems the Checks list shows, with their indices in the model's: while building, parts
/// attached to nothing are left out (a model half built is full of them); Simulate lists them.
pub(crate) fn listed_problems(m: &ModelView) -> impl Iterator<Item = (usize, &problems::Problem)> {
    m.model.problems.iter().enumerate().filter(|(_, p)| !(m.build && p.title.starts_with("Loose:")))
}

/// The problems: one row each (a click shows it in the view, and its fix), and Apply all.
fn problem_list(ui: &mut egui::Ui, m: &ModelView, act: &mut UiActions) {
    use kit::Btn;
    if listed_problems(m).next().is_none() {
        return;
    }
    kit::gap(ui);
    // Suggested fixes (plan joint-editor J4): each a connection change; all of them at once are
    // one change (one Undo).
    let fixes: Vec<&problems::Fix> = listed_problems(m).flat_map(|(_, p)| &p.fixes).collect();
    kit::section(ui, "Problems", Some(&listed_problems(m).count().to_string()), |ui| {
        if !fixes.is_empty()
            && ui
                .add_enabled(!m.model.conn_busy(), Btn::ghost("Apply all suggested").small())
                .on_hover_text(format!("Make all {} suggested connections at once (one Undo puts them all back)", fixes.len()))
                .clicked()
        {
            let ov = fixes.iter().fold(m.model.connections(), |ov, f| connect_to::with_proposal(&ov, f.a, f.b, f.change));
            act.connections_set = Some(ov);
            act.connection_note = Some(format!("Applied {} suggested connection{}.", fixes.len(), if fixes.len() == 1 { "" } else { "s" }));
        }
    });
    egui::ScrollArea::vertical().id_salt("problems").max_height(260.0).show(ui, |ui| {
        ui.spacing_mut().item_spacing.y = 1.0;
        for (i, p) in listed_problems(m) {
            let selected = m.focus == Some(i);
            let ic = match p.severity {
                problems::Severity::Blocker => icon::ERROR,
                problems::Severity::Warning => icon::WARNING,
                problems::Severity::Info => icon::INFO,
            };
            let detail = if selected { p.detail.as_str() } else { "" };
            let resp = kit::row2(ui, ic, severity_colour(p.severity), &p.title, detail, selected);
            let resp = if selected { resp } else { resp.on_hover_text(&p.detail) };
            if resp.clicked() {
                act.focus = Some(if selected { None } else { Some(i) });
            }
            let fix = match p.fixes.as_slice() {
                [] => None,
                [f] => Some(f.label.clone()),
                all => Some(format!("Make all {} suggested connections", all.len())),
            };
            if selected {
                ui.add_space(2.0);
                kit::card(ui, true, |ui| problem_card(ui, m, p, i, fix.as_deref(), act));
                ui.add_space(4.0);
            }
        }
    });
}

/// The problem open in the list, as a placement move: its fix, Before/After (the parts in red,
/// or the parts the fix links in green), Apply, Next and Close.
fn problem_card(ui: &mut egui::Ui, m: &ModelView, p: &problems::Problem, i: usize, fix: Option<&str>, act: &mut UiActions) {
    if !p.snaps.is_empty() {
        // A near miss connected for the simulation: Apply writes the move.
        let n = p.snaps.len();
        kit::text(
            ui,
            format!("Fix: move {} into place in the model", if n == 1 { "it" } else { "them" }),
            egui::Color32::from_rgb(0xd3, 0xd3, 0xcd),
        );
        if ui
            .add_enabled(!m.model.conn_busy(), kit::Btn::ghost("Leave apart").small())
            .on_hover_text("Don't connect this for the simulation: marks its lines NOSNAP (Undo puts it back)")
            .clicked()
        {
            act.auto_connected_apply = Some((p.snaps.clone(), true));
        }
        let apply = |act: &mut UiActions| act.auto_connected_apply = Some((p.snaps.clone(), false));
        problem_buttons(ui, m, i, Some(&apply), act);
        return;
    }
    let Some(fix) = fix else {
        kit::hint(ui, None, "The app knows no fix for this one.");
        problem_buttons(ui, m, i, None, act);
        return;
    };
    kit::text(ui, format!("Fix: {fix}"), egui::Color32::from_rgb(0xd3, 0xd3, 0xcd));
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new("Preview").size(theme::size::LABEL).color(theme::P.text_weak));
        if let Some(k) =
            kit::segmented(ui, ("problem-preview", i), &[("Before", None), ("After", None)], usize::from(m.problem_after), false)
        {
            act.problem_after = Some(k == 1);
        }
    });
    let apply = |act: &mut UiActions| {
        act.connections_set = Some(p.fixes.iter().fold(m.model.connections(), |ov, f| connect_to::with_proposal(&ov, f.a, f.b, f.change)));
        act.connection_note = Some(fix.to_string());
    };
    problem_buttons(ui, m, i, Some(&apply), act);
}

/// A problem card's buttons: Apply (when it has a fix), Next, Close.
fn problem_buttons(ui: &mut egui::Ui, m: &ModelView, i: usize, apply: Option<&dyn Fn(&mut UiActions)>, act: &mut UiActions) {
    use kit::Btn;
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = theme::space::S;
        if let Some(apply) = apply
            && ui
                .add_enabled(!m.model.conn_busy(), Btn::secondary("Apply").small())
                .on_hover_text("Make the connection now; saving writes it to the file (Undo puts it back)")
                .clicked()
        {
            apply(act);
        }
        let next = listed_problems(m).map(|(k, _)| k).find(|&k| k > i);
        if let Some(next) = next
            && ui.add(Btn::ghost("Next").small()).on_hover_text("The next problem").clicked()
        {
            act.focus = Some(Some(next));
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if ui.add(Btn::ghost("Close").key("Esc").small()).clicked() {
                act.focus = Some(None);
            }
        });
    });
}

/// Placement check (P4S T9): proposals to snap parts placed a little off onto their connection,
/// with a before/after preview, accept/skip, and saving the result.
fn placement_panel(ui: &mut egui::Ui, m: &ModelView, act: &mut UiActions) {
    use kit::{Btn, Row, Trailing};
    use view::SnapChoice;
    kit::gap(ui);
    let skipped = m.model.snap_choice.iter().filter(|ch| **ch == SnapChoice::Skipped).count();
    let count = m
        .model
        .snap
        .as_ref()
        .map(|c| format!("{} move{} · {skipped} skipped", c.proposals.len(), if c.proposals.len() == 1 { "" } else { "s" }));
    kit::section(ui, "Placement", count.as_deref(), |ui| {
        if m.model.snap_busy() {
            ui.spinner();
        } else if ui
            .add(Btn::ghost(if m.model.snap.is_some() { "Check again" } else { "Check placement" }).small())
            .on_hover_text("Find parts placed a little off a connection (axes 0.5–3 LDU apart) and propose small moves that snap them on")
            .clicked()
        {
            act.snap_check = true;
        }
    });
    let Some(c) = &m.model.snap else { return };
    if c.proposals.is_empty() {
        kit::hint(
            ui,
            None,
            &format!(
                "Nothing to snap: {} near miss{} that no small move fixes{}.",
                c.unresolved,
                if c.unresolved == 1 { "" } else { "es" },
                if c.skipped > 0 { format!(", {} skipped earlier (NOSNAP)", c.skipped) } else { String::new() }
            ),
        );
    } else {
        if c.unresolved > 0 {
            kit::hint(ui, None, &format!("{} near miss{} left unfixed.", c.unresolved, if c.unresolved == 1 { "" } else { "es" }));
        }
        let safe_open = c.proposals.iter().zip(&m.model.snap_choice).filter(|(p, ch)| !p.caution && **ch == SnapChoice::Open).count();
        if ui
            .add_enabled(safe_open > 0 && !m.model.conn_busy(), Btn::secondary(&format!("Accept all safe ({safe_open})")).small())
            .on_hover_text(
                "Move every proposal not marked with a warning now (those move other parts, every copy of a submodel, or pull a connection apart)",
            )
            .clicked()
        {
            act.snap_accept_all = true;
        }
        egui::ScrollArea::vertical().id_salt("placement").max_height(240.0).show(ui, |ui| {
            ui.spacing_mut().item_spacing.y = 1.0;
            for (i, p) in c.proposals.iter().enumerate() {
                let choice = m.model.snap_choice.get(i).copied().unwrap_or_default();
                let (mark, tone) = match choice {
                    SnapChoice::Accepted => ("accepted", kit::Tone::Ok),
                    SnapChoice::Skipped => ("skipped", kit::Tone::Plain),
                    SnapChoice::Open if p.caution => ("careful", kit::Tone::Warn),
                    SnapChoice::Open => ("", kit::Tone::Plain),
                };
                let selected = m.snap_focus == Some(i);
                let mut row = Row::new(&p.title).selected(selected).weak(choice == SnapChoice::Skipped);
                if !mark.is_empty() {
                    row = row.trailing(Trailing::Tag(mark.into(), tone));
                }
                if ui.add(row).on_hover_text(format!("{}\n{}", p.title, p.detail)).clicked() {
                    act.snap_focus = Some(if selected { None } else { Some(i) });
                }
                if selected {
                    ui.add_space(2.0);
                    kit::card(ui, true, |ui| placement_move(ui, m, p, i, act));
                    ui.add_space(4.0);
                }
            }
        });
    }
    join_list(ui, m, c, act);
    // Saving the fixes.
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = theme::space::S;
        if m.model.conn_busy() {
            ui.spinner();
            ui.label(egui::RichText::new("updating…").size(theme::size::LABEL).color(theme::P.text_weak));
        } else if !m.model.edited().is_empty() {
            ui.label(egui::RichText::new("Changes not saved").size(theme::size::LABEL).color(theme::P.warn));
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            let any = !m.model.edited().is_empty() || skipped > 0;
            let studio = kb_ldraw::is_studio(&m.model.loaded.path);
            if !studio
                && ui
                    .add_enabled(any, Btn::secondary("Save…").small())
                    .on_hover_text("Write the fixes into this model file (asks first)")
                    .clicked()
            {
                act.snap_save = Some(true);
            }
            if ui
                .add_enabled(any, Btn::ghost("Save copy…").small())
                .on_hover_text("Write the fixes to a new file and keep working on it")
                .clicked()
            {
                act.snap_save = Some(false);
            }
            if m.model.can_undo_edit()
                && ui
                    .add_enabled(!m.model.conn_busy(), Btn::ghost("Undo").small())
                    .on_hover_text("Put back the last applied fixes")
                    .clicked()
            {
                act.snap_undo = true;
            }
        });
    });
}

/// The placement move open in the list: what it does, Before/After, Accept, Skip and Close.
fn placement_move(ui: &mut egui::Ui, m: &ModelView, p: &placement::Proposal, i: usize, act: &mut UiActions) {
    use kit::Btn;
    use view::SnapChoice;
    kit::text(ui, &p.detail, egui::Color32::from_rgb(0xd3, 0xd3, 0xcd));
    for miss in &p.misses {
        kit::hint(ui, None, &format!("· {miss}"));
    }
    for w in &p.warnings {
        kit::note(ui, kit::Tone::Warn, w, None);
    }
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new("Preview").size(theme::size::LABEL).color(theme::P.text_weak));
        if let Some(k) = kit::segmented(ui, ("snap-preview", i), &[("Before", None), ("After", None)], usize::from(m.snap_after), false) {
            act.snap_after = Some(k == 1);
        }
    });
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = theme::space::S;
        let choice = m.model.snap_choice.get(i).copied().unwrap_or_default();
        if ui
            .add_enabled(choice != SnapChoice::Accepted && !m.model.conn_busy(), Btn::secondary("Accept").small())
            .on_hover_text("Move it now; saving writes it to the file")
            .clicked()
        {
            act.snap_choose = Some((i, SnapChoice::Accepted));
        }
        if choice == SnapChoice::Skipped {
            if ui.add(Btn::ghost("Don't skip").small()).clicked() {
                act.snap_choose = Some((i, SnapChoice::Open));
            }
        } else if ui
            .add(Btn::ghost("Skip").small())
            .on_hover_text("Leave it, and remember: saving marks it 0 !KINEBRICK NOSNAP so it is not proposed again")
            .clicked()
        {
            act.snap_choose = Some((i, SnapChoice::Skipped));
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if ui.add(Btn::ghost("Close").key("Esc").small()).clicked() {
                act.snap_focus = Some(None);
            }
        });
    });
}

/// The placement check's near misses that no small move fixes (a linkage closing a little off,
/// a model built with some slop), each with *Join* to connect the parts where they stand. Rows
/// already joined (an edited joint for the pair) drop out until the check runs again.
fn join_list(ui: &mut egui::Ui, m: &ModelView, c: &placement::Check, act: &mut UiActions) {
    use kit::Btn;
    let ov = m.model.connections();
    let edited = |f: &problems::Fix| ov.joints.iter().any(|j| (j.a, j.b) == (f.a, f.b) || (j.a, j.b) == (f.b, f.a));
    let open: Vec<&placement::Join> = c.joins.iter().filter(|j| !edited(&j.fix)).collect();
    if open.is_empty() {
        return;
    }
    kit::gap(ui);
    kit::section(ui, "Join as they are", Some(&open.len().to_string()), |ui| {
        if ui
            .add_enabled(!m.model.conn_busy(), Btn::ghost("Join all").small())
            .on_hover_text("Make every one of these connections at once (one Undo puts them all back)")
            .clicked()
        {
            act.connections_set = Some(open.iter().fold(ov.clone(), |o, j| connect_to::with_proposal(&o, j.fix.a, j.fix.b, j.fix.change)));
            act.connection_note = Some(format!("Joined {} near miss{}.", open.len(), if open.len() == 1 { "" } else { "es" }));
        }
    })
    .on_hover_text(
        "Pins and axles a little off a hole where no small move fits them: a linkage that closes a little off, or a model \
         built with some slop. Joining connects them where they stand, as Connect to… would; nothing moves.",
    );
    egui::ScrollArea::vertical().id_salt("placement joins").max_height(160.0).show(ui, |ui| {
        for j in &open {
            ui.horizontal(|ui| {
                if ui.add_enabled(!m.model.conn_busy(), Btn::secondary("Join").small()).on_hover_text(&j.fix.label).clicked() {
                    act.connections_set = Some(connect_to::with_proposal(&ov, j.fix.a, j.fix.b, j.fix.change));
                    act.connection_note = Some(j.fix.label.clone());
                }
                ui.add(egui::Label::new(egui::RichText::new(&j.title).size(theme::size::LABEL)).truncate()).on_hover_text(&j.title);
            });
        }
    });
}

/// Drive mode, after a drag: **Lower limit here** / **Upper limit here** for the joint it moved, at
/// the value it was let go at (a `LIMIT` line, one undo step), and **Clear limit** when it has one.
/// Above the drive-mode badge.
fn limit_bar(
    ui: &egui::Ui,
    badge: egui::Rect,
    ld: kb_sim::model::LastDrag,
    mech: &kb_mech::Mechanism,
    c: &conn_view::ConnView,
    act: &mut UiActions,
) {
    let (Some(&child), Some(&parent)) = (mech.bodies[ld.child as usize].parts.first(), mech.bodies[ld.parent as usize].parts.first())
    else {
        return;
    };
    let bodies = |l: &kb_connect::LimitOverride| {
        let (a, b) = (c.graph.cluster_of[l.a as usize], c.graph.cluster_of[l.b as usize]);
        (a, b) == (ld.child, ld.parent) || (a, b) == (ld.parent, ld.child)
    };
    let ov = &c.overrides;
    let existing = ov.limits.iter().find(|l| bodies(l)).copied();
    // The other end stays where it was, or is far enough off to be no end at all.
    let far = if ld.slide { 1.0e5 } else { 36000.0 };
    let unit = if ld.slide { " LDU" } else { "°" };
    let set = |min: f64, max: f64| {
        let mut out = ov.clone();
        out.limits.retain(|l| !bodies(l));
        out.limits.push(kb_connect::LimitOverride {
            a: parent,
            b: child,
            min: (min * 10.0).round() / 10.0,
            max: (max * 10.0).round() / 10.0,
            slide: Some(ld.slide),
        });
        out
    };
    let v = ld.value;
    // The joint's limit now, to open in the Mechanics pane's Limits tab.
    let body = &mech.bodies[ld.child as usize];
    let coord = if ld.slide { body.slide_coord.or(body.coord) } else { body.coord };
    let index = coord.and_then(|k| mech.limits.iter().position(|l| l.on == kb_mech::LimitOn::Coord(k)));
    // Joined to the Drive badge, along its top.
    egui::Area::new(ui.scope_id().with("limit_bar"))
        .pivot(egui::Align2::RIGHT_BOTTOM)
        .fixed_pos(egui::pos2(badge.right(), badge.top() - 2.0))
        .show(ui.ctx(), |ui| {
            egui::Frame::popup(ui.style()).stroke(egui::Stroke::new(1.5, theme::P.accent)).show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(format!("Limit here, at {v:.1}{unit}:"));
                    if ui.button("Lower").on_hover_text("The joint can't go below where you let go").clicked() {
                        let max = existing.map_or(far, |l| l.max).max(v);
                        act.connections_set = Some(set(v, max));
                    }
                    if ui.button("Upper").on_hover_text("The joint can't go past where you let go").clicked() {
                        let min = existing.map_or(-far, |l| l.min).min(v);
                        act.connections_set = Some(set(min, v));
                    }
                    if existing.is_some() && ui.button("Clear").on_hover_text("Take your limit on this joint away").clicked() {
                        let mut out = ov.clone();
                        out.limits.retain(|l| !bodies(l));
                        act.connections_set = Some(out);
                    }
                    if let Some(i) = index
                        && ui.link("Show in Limits").clicked()
                    {
                        act.limit_pick = Some(Some(i));
                        act.show_pane = Some(dock::Pane::Selection);
                        mechanics_ui::set_tab(ui.ctx(), mechanics_ui::Tab::Limits);
                    }
                });
            });
        });
}

/// Balls (P7a): start a run with the setup found (or given), pause and stop it, and its meters.
fn balls_panel(
    ui: &mut egui::Ui,
    m: &ModelView,
    opts: &mut BallUi,
    settings: &mut kb_render::RenderSettings,
    overlay: &mut conn_view::OverlayOptions,
    act: &mut UiActions,
) {
    ui.separator();
    egui::CollapsingHeader::new("Balls").default_open(true).show(ui, |ui| {
        // The pane is short: the run and the settings scroll, and side by side when it is wide.
        egui::ScrollArea::vertical().id_salt("balls-scroll").auto_shrink([false, true]).show(ui, |ui| {
            if ui.available_width() >= 720.0 {
                ui.columns(2, |c| {
                    balls_run_section(&mut c[0], m, opts, settings, overlay, act);
                    ball_settings_section(&mut c[1], m, act, true);
                });
            } else {
                balls_run_section(ui, m, opts, settings, overlay, act);
                ui.add_space(4.0);
                ball_settings_section(ui, m, act, false);
            }
            ui.add_space(8.0);
        });
    });
}

/// The Balls section's run: the options and Simulate balls, or the run's controls and meters.
fn balls_run_section(
    ui: &mut egui::Ui,
    m: &ModelView,
    opts: &mut BallUi,
    settings: &mut kb_render::RenderSettings,
    overlay: &mut conn_view::OverlayOptions,
    act: &mut UiActions,
) {
    {
        // The balls collide with each part's Low LOD mesh, placed with its body: drawing every part
        // at Low LOD, coloured by body, shows exactly what they hit.
        let mut show = opts.colliders.is_some();
        if ui
            .checkbox(&mut show, "Show colliders")
            .on_hover_text(
                "Draw every part as the balls see it: its Low LOD mesh, coloured by body (one colour per part that moves as one). Holes and gaps here are holes for the balls.",
            )
            .changed()
        {
            if show {
                opts.colliders = Some((settings.forced_lod, settings.edges, overlay.clusters));
                settings.forced_lod = Some(Lod::Low);
                settings.edges = false;
                overlay.clusters = true;
            } else if let Some((lod, edges, clusters)) = opts.colliders.take() {
                settings.forced_lod = lod;
                settings.edges = edges;
                overlay.clusters = clusters;
            }
        }
        level_section(ui, m);
        if let Some(note) = &m.model.ball_note {
            ui.weak(note);
        }
        if m.model.balls_preparing() {
            ui.weak("Looking for the input bin…");
            return;
        }
        if let Some(pour) = &m.model.pour {
            ui.colored_label(
                theme::P.ok,
                if pour.draft.is_some() {
                    "Adjust the input and sink boxes, then Start (see the view)."
                } else {
                    "Click where the balls go in (see the view)."
                },
            );
            if ui.button("Cancel").clicked() {
                act.pour_cancel = true;
            }
            return;
        }
        let Some(run) = &m.model.balls else {
            ui.horizontal(|ui| {
                ui.checkbox(&mut opts.looped, "Loop").on_hover_text("Balls that reach the sink go back to the input (30 in circulation).");
            });
            feed_row(ui, &mut opts.feed);
            keep_options(ui, m, opts.looped, act);
            ui.horizontal(|ui| {
                ui.label("Balls");
                let name = |c: Option<usize>| c.map_or("All".to_string(), |n| n.to_string());
                egui::ComboBox::from_id_salt("ball-count")
                    .selected_text(name(opts.count))
                    .show_ui(ui, |ui| {
                        for c in [None, Some(1), Some(5), Some(10)] {
                            ui.selectable_value(&mut opts.count, c, name(c));
                        }
                    })
                    .response
                    .on_hover_text(
                        "How many balls to pour in all: one ball first shows how a mechanism takes it, and runs fast on a slow computer.",
                    );
            });
            ui.horizontal(|ui| {
                ui.label("Run").help("ball-cache");
                let name = |c: Option<u32>| c.map_or("Live".to_string(), |s| format!("Cached, {s} s ahead"));
                egui::ComboBox::from_id_salt("ball-cache")
                    .selected_text(name(opts.cache))
                    .show_ui(ui, |ui| {
                        for c in [None, Some(10), Some(30), Some(60), Some(120)] {
                            ui.selectable_value(&mut opts.cache, c, name(c));
                        }
                    })
                    .response
                    .on_hover_text("Live runs the balls as you watch, slower than real time when the model is heavy. Cached computes the run as fast as it can, up to that far past the play head, and plays it back in real time: scrub back and forth, play on and it computes on. It is kept on disk, so the same run plays at once next time.");
            });
            let why = if m.diff.is_some() { "Not while comparing models." } else { "Waiting for the meshes and the mechanism." };
            ui.horizontal(|ui| {
                if ui
                    .add_enabled(m.can_run_balls(), egui::Button::new("Simulate balls"))
                    .help("balls")
                    .on_disabled_hover_text(why)
                    .clicked()
                {
                    act.balls_start = true;
                }
                if ui.add_enabled(m.can_run_balls(), egui::Button::new("Choose input…")).help("balls").on_disabled_hover_text(why).clicked()
                {
                    act.balls_choose = true;
                }
            });
            return;
        };
        ui.horizontal(|ui| {
            if ui.button(if run.paused { "Resume (Space)" } else { "Pause (Space)" }).clicked() {
                act.toggle_play = true;
            }
            if ui.button("Stop and clear").clicked() {
                act.balls_stop = true;
            }
            if ui
                .add_enabled(run.frame.is_some(), egui::Button::new("Freeze model"))
                .help("freeze-model")
                .on_hover_text("Keep the model as it is now: every part where it has moved to, and the balls as parts (one undo step).")
                .on_disabled_hover_text("Wait for the run to start.")
                .clicked()
            {
                act.freeze_model = true;
            }
            helpers_toggle(ui, m.ball_helpers, act);
        });
        if let Some(e) = &run.error {
            ui.colored_label(theme::P.warn, e);
            return;
        }
        if run.starting() {
            ui.weak("Building the ball world…");
        }
        if let Some(s) = &run.setup {
            let origin = match s.setup.origin {
                kb_physics::SetupOrigin::Detected => "found by bin detection",
                kb_physics::SetupOrigin::Model => "from the model's !KINEBRICK lines",
                kb_physics::SetupOrigin::Sidecar => "chosen (bench/ball-setups.ron)",
            };
            if m.ball_helpers {
                ui.weak(format!("Setup {origin}: input green, sink blue, drop area red, other bins yellow."));
            } else {
                ui.weak(format!("Setup {origin}. Helpers shows its boxes."));
            }
            let st = m.model.ball_start;
            let mut mode: Vec<String> = st.feed.iter().map(ToString::to_string).collect();
            if st.looped {
                mode.push("loop".into());
            }
            if !mode.is_empty() {
                ui.weak(format!("Pour: {}", mode.join(", ")));
            }
        }
        if let Some(c) = run.cache_state() {
            cache_bar(ui, &c, act);
        }
        let Some(f) = &run.frame else { return };
        let slow = if f.speed < 0.95 { format!(" · {:.2}× real time", f.speed) } else { String::new() };
        ui.label(format!("t = {:.1} s{slow} · {:.1} ms a step", f.t, f.ms_per_step));
        ui.label(format!("{} dropped · {} in the model · {} waiting", f.meters.spawned, f.balls.len(), f.owed));
        ui.label(format!("Delivered {} ({:.0} a minute; the standard asks 60)", f.meters.delivered_total(), f.meters.per_minute(f.t)));
        let (sink, floor, frozen) = f.kept;
        if sink + floor > 0 {
            ui.weak(format!("Kept: {sink} in the sink · {floor} on the floor · {frozen} frozen at rest")).help("ball-keep");
        }
        if !f.meters.escaped.is_empty() {
            ui.colored_label(theme::P.warn, format!("Escaped {}", f.meters.escaped.len()));
        }
        if f.meters.jammed_now > 0 || !f.meters.jammed.is_empty() {
            ui.colored_label(theme::P.error, format!("Jammed {} now ({} in all)", f.meters.jammed_now, f.meters.jammed.len()));
        }
    }
}

/// Where balls end up (kept in the sink, on the floor, frozen at rest): saved with the ball
/// settings, taken by the next run.
fn keep_options(ui: &mut egui::Ui, m: &ModelView, looped: bool, act: &mut UiActions) {
    let mut p = m.model.ball_physics;
    let mut any = false;
    ui.horizontal_wrapped(|ui| {
        ui.add_enabled_ui(!looped, |ui| {
            any |= ball_settings_ui::keep_control(ui, 0, &mut p, true);
        })
        .response
        .on_disabled_hover_text("In loop mode the sink hands its balls back to the input.");
        any |= ball_settings_ui::keep_control(ui, 1, &mut p, true);
    });
    ui.add_enabled_ui(p.keep_in_sink || p.keep_on_floor, |ui| {
        any |= ball_settings_ui::keep_control(ui, 2, &mut p, true);
    })
    .response
    .on_disabled_hover_text("Keep balls in the sink or on the floor first.");
    if any {
        act.ball_physics = Some(p);
    }
}

/// The small eye button that shows or hides the ball-run helpers (input, sink, drop area, bins)
/// while balls run.
fn helpers_toggle(ui: &mut egui::Ui, shown: bool, act: &mut UiActions) {
    let icon = if shown { kit::icon::EYE } else { kit::icon::EYE_SLASH };
    if ui
        .selectable_label(shown, format!("{icon} Helpers"))
        .help("ball-helpers")
        .on_hover_text("Show or hide the input, sink, drop area and bins while the balls run (they always show while you place them).")
        .clicked()
    {
        act.ball_helpers = Some(!shown);
    }
}

/// How the balls are poured: as each input says, or so many balls every so many seconds (one every
/// second and 30 every 30 s to start from).
fn feed_row(ui: &mut egui::Ui, feed: &mut Option<ball_run::Feed>) {
    use ball_run::Feed;
    ui.horizontal(|ui| {
        ui.label("Pour").help("balls");
        let name = |f: &Option<Feed>| match f {
            None => "As the input says".to_string(),
            Some(f) if *f == Feed::STEADY => "1 every second (the standard)".to_string(),
            Some(f) if *f == Feed::BATCH => "30 every 30 s (the largest batch)".to_string(),
            Some(_) => "Your own".to_string(),
        };
        egui::ComboBox::from_id_salt("ball-feed")
            .selected_text(name(feed))
            .show_ui(ui, |ui| {
                for f in [None, Some(Feed::STEADY), Some(Feed::BATCH)] {
                    let label = name(&f);
                    ui.selectable_value(feed, f, label);
                }
                if ui.selectable_label(feed.is_some_and(|f| f != Feed::STEADY && f != Feed::BATCH), "Your own…").clicked() {
                    *feed = Some(Feed { balls: 5, every: 10.0 });
                }
            })
            .response
            .on_hover_text("How balls are poured into each input. As the input says: its own rate and batch (one a second unless it was set otherwise). Or so many balls at once, every so many seconds.");
    });
    if let Some(f) = feed {
        ui.horizontal(|ui| {
            ui.add_space(12.0);
            ui.add(egui::DragValue::new(&mut f.balls).range(Feed::BALLS).speed(0.2))
                .on_hover_text("Balls dropped at once. One at a time is a steady feed spread over the drop area; more are piled at once, like a basket tipped in.");
            ui.label(if f.balls == 1 { "ball every" } else { "balls every" });
            ui.add(egui::DragValue::new(&mut f.every).range(Feed::EVERY).speed(0.1).max_decimals(1).suffix(" s"))
                .on_hover_text("Seconds between drops.");
            ui.weak(format!("{:.2} a second", f.rate()));
        });
    }
}

/// A cached run's timeline: the cached part as a line, the play head on it, click or drag to go
/// there; and how it stands.
fn cache_bar(ui: &mut egui::Ui, c: &kb_sim::ball_run::CacheState, act: &mut UiActions) {
    use egui::{Sense, Stroke, pos2, vec2};
    ui.add_space(4.0);
    let max = kb_sim::ball_run::CACHE_MAX;
    // Its length: what is cached and what it computes ahead, in whole 10 s.
    let length = ((c.cached.max(c.head) + c.ahead).max(10.0) / 10.0).ceil().min(max / 10.0) * 10.0;
    let w = ui.available_width().clamp(160.0, 560.0);
    let (rect, resp) = ui.allocate_exact_size(vec2(w, 30.0), Sense::click_and_drag());
    let pad = 6.0;
    let x = |t: f64| rect.left() + pad + (t / length).clamp(0.0, 1.0) as f32 * (rect.width() - 2.0 * pad);
    let p = ui.painter();
    let mid = rect.top() + 12.0;
    p.line_segment([pos2(x(0.0), mid), pos2(x(length), mid)], Stroke::new(4.0, theme::P.sunken));
    // Read from the disk and not caught up with yet: dimmer, like a cache still being checked.
    if c.simulated < c.from_disk {
        p.line_segment([pos2(x(0.0), mid), pos2(x(c.cached), mid)], Stroke::new(4.0, theme::P.accent_dim));
        p.line_segment([pos2(x(0.0), mid), pos2(x(c.simulated), mid)], Stroke::new(4.0, theme::P.ok));
    } else {
        p.line_segment([pos2(x(0.0), mid), pos2(x(c.cached), mid)], Stroke::new(4.0, theme::P.ok));
    }
    let step = if length > 60.0 { 30.0 } else { 10.0 };
    let font = egui::FontId::proportional(11.0);
    let mut t = 0.0;
    while t <= length + 1e-9 {
        p.line_segment([pos2(x(t), mid + 3.0), pos2(x(t), mid + 6.0)], Stroke::new(1.0, theme::P.text_weak));
        let align = if t == 0.0 {
            egui::Align2::LEFT_TOP
        } else if t >= length - 1e-9 {
            egui::Align2::RIGHT_TOP
        } else {
            egui::Align2::CENTER_TOP
        };
        p.text(pos2(x(t), mid + 6.0), align, format!("{t:.0} s"), font.clone(), theme::P.text_weak);
        t += step;
    }
    let hx = x(c.head);
    p.line_segment([pos2(hx, rect.top()), pos2(hx, mid + 5.0)], Stroke::new(2.0, theme::P.accent));
    if (resp.clicked() || resp.dragged())
        && let Some(at) = resp.interact_pointer_pos()
    {
        let t = ((at.x - rect.left() - pad) / (rect.width() - 2.0 * pad)) as f64 * length;
        let t = t.clamp(0.0, c.cached);
        if (t - c.head).abs() > 1e-6 {
            act.ball_seek = Some(t);
        }
    }
    let resp = resp.on_hover_text("The cache: green is computed. Click or drag to move the play head through it.");
    let _ = resp.help("ball-cache");
    let mut text = format!("Cached {:.1} s", c.cached);
    if c.from_disk > 0.0 {
        text += &format!(" ({:.1} s kept from before)", c.from_disk);
    }
    if c.simulated < c.from_disk {
        text += &format!(" · catching up, {:.1} s", c.simulated);
    } else if c.done {
        text += &format!(" · the longest a cache goes ({max:.0} s)");
    } else {
        text += &format!(" · computes {:.0} s ahead at {:.1}× real time", c.ahead, c.speed);
    }
    if c.waiting {
        text += " · playing on when a second more is ready";
    }
    if !c.saved {
        text += " · not kept on disk";
    }
    ui.weak(text).help("ball-cache");
    ui.add_space(4.0);
}

/// The ball settings (sub-steps, solver, materials, speed limit), applied to the next run and saved
/// at once, with a reset to the defaults.
fn ball_settings_section(ui: &mut egui::Ui, m: &ModelView, act: &mut UiActions, open: bool) {
    let mut p = m.model.ball_physics;
    let changed = ball_settings_ui::summary(&p);
    let title = if changed.is_some() { "Ball settings (changed)" } else { "Ball settings" };
    egui::CollapsingHeader::new(title).id_salt("ball-settings").default_open(open).show(ui, |ui| {
        egui::Frame::new().inner_margin(egui::Margin::symmetric(4, 6)).show(ui, |ui| {
            let mut any = false;
            egui::Grid::new("ball-settings-grid").num_columns(2).spacing([12.0, 8.0]).show(ui, |ui| {
                for (i, (label, desc)) in ball_settings_ui::ROWS.iter().enumerate() {
                    ui.label(*label).on_hover_text(*desc).help("ball-settings");
                    any |= ball_settings_ui::control(ui, i, &mut p, 120.0);
                    ui.end_row();
                }
            });
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                if ui
                    .add_enabled(changed.is_some(), egui::Button::new("Reset to defaults"))
                    .on_hover_text("Put every ball setting back to the value the balls were tuned with.")
                    .clicked()
                {
                    p = kb_physics::BallPhysics::default();
                    any = true;
                }
            });
            if m.model.balls.is_some() {
                ui.add_space(4.0);
                ui.weak("Changes apply from the next run: Stop and clear, then Simulate balls.");
            }
            if any {
                act.ball_physics = Some(p);
            }
        });
    });
}

/// A level (`!KINEBRICK LEVEL`, plan engine-split E5): its goal and rules, how the model keeps
/// them, and, while the balls run, whether it is solved. Studio is the level editor, so locked
/// parts stay editable here.
fn level_section(ui: &mut egui::Ui, m: &ModelView) {
    use kb_sim::level::LevelState;
    let scene = &m.model.loaded.scene;
    let (level, warnings) = kb_sim::level::parse(scene);
    for w in &warnings {
        ui.colored_label(theme::P.warn, w);
    }
    let Some(level) = level else { return };
    let name = if level.name.is_empty() { "Level" } else { level.name.as_str() };
    ui.strong(name).help("levels");
    ui.label(format!("Goal: {} ball{} in the sink within {} s", level.balls, if level.balls == 1 { "" } else { "s" }, level.time));
    let r = &level.rules;
    let mut rules = Vec::new();
    if let Some(p) = &r.parts {
        let each = p.iter().map(|n| level.limit(n).map_or(n.clone(), |k| format!("{n} ×{k}")));
        rules.push(format!("parts {}", each.collect::<Vec<_>>().join(", ")));
    }
    if let Some(b) = r.budget {
        rules.push(format!("at most {b} parts"));
    }
    if let Some(n) = r.motors {
        rules.push(format!("at most {n} motors"));
    }
    let locked = scene.instances.len() - level.player_parts(scene).len();
    let text = format!("{locked} locked parts{}{}", if rules.is_empty() { "" } else { " · rules: " }, rules.join("; "));
    ui.weak(&text).on_hover_text(text);
    let motors = match (&m.model.conn, &m.model.mech) {
        (Some(c), Some(mech)) => kb_sim::level::motor_instances(c, mech),
        _ => Vec::new(),
    };
    let breaks = level.rule_breaks(scene, &motors);
    for b in &breaks {
        let text = format!("Rule broken: {b}");
        ui.colored_label(theme::P.error, &text).on_hover_text(text);
    }
    let Some(run) = &m.model.balls else {
        ui.weak("Simulate balls to play-test the level.");
        return;
    };
    if m.model.ball_start.looped || m.model.ball_start.feed.is_some() {
        ui.weak("Loop runs and runs poured by the Pour choice are not judged; pour as the level says to test it.");
        return;
    }
    let (Some(f), Some(setup)) = (&run.frame, &run.setup) else { return };
    let (colour, text) = match level.judge(f.t, &f.meters, kb_sim::level::total_balls(&setup.setup), &breaks) {
        LevelState::Running => {
            (ui.visuals().text_color(), format!("Running · {} of {} arrived", f.meters.delivered_total().min(level.balls), level.balls))
        }
        LevelState::Solved { at } => (theme::P.ok, format!("Solved in {at:.2} s")),
        LevelState::Failed(why) => (theme::P.error, format!("Failed: {why}")),
    };
    ui.colored_label(colour, &text).on_hover_text(text);
}

/// The range written next to each range-of-motion fan, ring and band.
fn motion_labels(ui: &egui::Ui, rect: egui::Rect, m: &ModelView, camera: &OrbitCamera) {
    let vp = camera.view_proj(rect.width() / rect.height().max(1.0));
    let painter = ui.painter_at(rect);
    for l in &m.motion_labels {
        let clip = vp * l.at.extend(1.0);
        if clip.w <= 0.0 {
            continue;
        }
        let ndc = clip.truncate() / clip.w;
        let screen = egui::pos2(rect.min.x + (ndc.x * 0.5 + 0.5) * rect.width(), rect.min.y + (0.5 - ndc.y * 0.5) * rect.height());
        if !rect.contains(screen) {
            continue;
        }
        let [r, g, b, _] = l.colour;
        let colour = egui::Color32::from_rgb(r, g, b);
        let galley = painter.layout_no_wrap(l.text.clone(), egui::FontId::proportional(12.0), colour);
        let bg = egui::Rect::from_center_size(screen, galley.size()).expand(2.0);
        painter.rect_filled(bg, 3.0, theme::P.overlay_bg);
        painter.galley(bg.min + egui::vec2(2.0, 2.0), galley, colour);
    }
}

/// RPM labels (`rpm`) at every body of a driven gear train, and JAMMED markers.
fn rpm_labels(ui: &egui::Ui, rect: egui::Rect, m: &ModelView, camera: &OrbitCamera, rpm: bool, torque: bool) {
    use kb_mech::torque::Strain;
    let (Some(mech), Some(conn)) = (&m.model.mech, &m.model.conn) else { return };
    if mech.drivers.is_empty() {
        return;
    }
    // The Torque overlay adds each turning shaft's static torque (`report::torque_report`): at the
    // motors' working load with the stall torque in brackets, or, driven without a motor, the
    // torque per 1 N·cm put in.
    let motors = mech.motors.iter().any(|mo| mech.drivers.iter().any(|d| d.body == mo.output));
    let report = if torque {
        let stem = |p: u32| m_scene_name(m, p).stem().to_string();
        // With Real motors the working torque is each motor's torque now.
        let actual: Option<Vec<f64>> = m.model.real.as_ref().map(|r| r.electrics.ports.iter().map(|p| p.torque * 100.0).collect());
        report::torque_report_with(mech, conn, &stem, motors, actual.as_deref()).0
    } else {
        None
    };
    let vp = camera.view_proj(rect.width() / rect.height().max(1.0));
    let painter = ui.painter_at(rect);
    let mut drawn: Vec<egui::Rect> = Vec::new();
    for (b, body) in mech.bodies.iter().enumerate() {
        let Some(coord) = body.coord else { continue };
        let isl = &mech.islands[mech.island_of[coord]];
        let jammed = isl.state == kb_mech::IslandState::Jammed;
        let moving = isl.state == kb_mech::IslandState::Moving;
        let is_driver = mech.drivers.iter().any(|d| d.body == b as u32);
        if !isl.driven || !(moving || jammed) || (isl.couplings.is_empty() && !is_driver) {
            continue;
        }
        let Some(&part) = body.parts.first() else { continue };
        let inst = conn.inst_of[part as usize] as usize;
        let pos = (mech.poses[b] * m.model.loaded.scene.instances[inst].xform).translation.as_vec3();
        let clip = vp * pos.extend(1.0);
        if clip.w <= 0.0 {
            continue;
        }
        let ndc = clip.truncate() / clip.w;
        let screen = egui::pos2(rect.min.x + (ndc.x * 0.5 + 0.5) * rect.width(), rect.min.y + (0.5 - ndc.y * 0.5) * rect.height());
        if !rect.contains(screen) {
            continue;
        }
        let shaft = report.as_ref().and_then(|r| r.shafts.iter().find(|s| s.body == b as u32));
        if !(jammed || rpm || shaft.is_some()) {
            continue;
        }
        let mut text = if jammed {
            "JAMMED".to_string()
        } else if rpm {
            format!("{:+.0} rpm", mech.qd[coord] * 60.0 / std::f64::consts::TAU)
        } else {
            String::new()
        };
        let mut colour = if jammed { theme::P.error } else { theme::P.overlay_label };
        if let Some(s) = shaft
            && !jammed
        {
            let sep = if text.is_empty() { "" } else { " · " };
            text += &if motors {
                format!("{sep}{:.1} N·cm ({:.0})", s.working_ncm, s.stall_ncm)
            } else {
                format!("{sep}×{:.2} torque", s.stall_ncm)
            };
            colour = match (s.working_strain, s.strain) {
                (Strain::Over, _) => theme::P.error,
                (Strain::Near, _) | (_, Strain::Near | Strain::Over) => theme::P.warn,
                _ => colour,
            };
        }
        let galley = painter.layout_no_wrap(text, egui::FontId::proportional(12.0), colour);
        let mut r = egui::Rect::from_center_size(screen, galley.size()).expand(3.0);
        // Labels of shafts close together on screen: step down until clear (a few tries).
        for _ in 0..6 {
            match drawn.iter().find(|d| d.intersects(r)) {
                Some(d) => r = r.translate(egui::vec2(0.0, d.max.y - r.min.y + 2.0)),
                None => break,
            }
        }
        drawn.push(r);
        painter.rect_filled(r, 3.0, theme::P.overlay_bg);
        if shaft.is_some() {
            painter.rect_stroke(r, 3.0, egui::Stroke::new(1.0, colour), egui::StrokeKind::Inside);
        }
        painter.galley(r.min + egui::vec2(3.0, 3.0), galley, colour);
        if let Some(s) = shaft {
            ui.interact(r, ui.scope_id().with(("torque", b)), egui::Sense::hover()).on_hover_text(torque_tip(s, motors));
        }
        if drawn.len() >= 200 {
            break;
        }
    }
}

/// A Torque overlay label's hover text: the shaft's torque, losses and part limit.
fn torque_tip(s: &kb_mech::torque::ShaftTorque, motors: bool) -> String {
    use kb_mech::torque::Strain;
    let mut tip = format!(
        "{:.1} rpm, {} gear mesh(es) from the drive, efficiency {:.0} %
",
        s.rpm,
        s.meshes,
        s.eta * 100.0
    );
    tip += &if motors {
        format!("Working load: {:.2} N·cm. Stall: {:.2} N·cm (without losses {:.2})", s.working_ncm, s.stall_ncm, s.ideal_ncm)
    } else {
        format!("No motor: {:.2} N·cm here per 1 N·cm put in (without losses {:.2})", s.stall_ncm, s.ideal_ncm)
    };
    if let Some(l) = &s.limit {
        let est = if l.estimate { " (estimate)" } else { "" };
        let how = |st: Strain| match st {
            Strain::Ok => "ok",
            Strain::Near => "near the limit",
            Strain::Over => "over the limit",
        };
        tip += &format!(
            "
{}: limit {}–{} N·cm{est}. Working: {}, stall: {}",
            l.name,
            l.low_ncm,
            l.high_ncm,
            how(s.working_strain),
            how(s.strain)
        );
    }
    match s.limited_by {
        Some(b) if b == s.body => {
            tip += &format!(
                "
Slip clutch here: {:.2} N·cm arrives at stall; it passes at most its limit",
                s.demand_ncm
            )
        }
        Some(_) => {
            tip += "
Capped by a slip clutch upstream"
        }
        None => {}
    }
    tip + "
An upper bound: the shaft gets the motor's whole output, as if everything past it jammed."
}

/// What the status line says on going into a submodel.
fn entered_note(m: &ModelView) -> String {
    match m.entered_copies() {
        copies if copies > 1 => format!("Editing a submodel used {copies} times: edits change every copy. Esc leaves."),
        _ => "Editing the submodel. Esc leaves.".to_string(),
    }
}

/// Why links between these scene instances were not kept: one end is a copy of a part in a
/// submodel used several times, and a link names the part's line, which reads back as the nearest
/// copy.
fn unsaved_note(lib: &Library, m: &ModelView, pairs: &[(usize, usize)]) -> String {
    let name = |i: usize| match &m.model.loaded.scene.instances[i].mesh {
        kb_mesh::MeshKey::Library(n) => short_label(lib, n.clone()),
        kb_mesh::MeshKey::Doc { doc, file } => {
            let scene = &m.model.loaded.scene;
            scene.doc_file(*doc, *file).and_then(|(_, f)| f.name.as_ref()).map_or_else(|| "embedded part".into(), |n| n.to_string())
        }
    };
    let list: Vec<String> = pairs.iter().map(|&(a, b)| format!("{} and {}", name(a), name(b))).collect();
    format!(
        "Could not keep the link between {}: a part in a submodel used more than once links to the nearest copy only. \
         Make the submodel unique first (Make unique in its bar).",
        list.join(", ")
    )
}

/// The library name of a graph part of the loaded model.
fn m_scene_name(m: &ModelView, part: u32) -> kb_ldraw::PartName {
    let Some(c) = &m.model.conn else { return kb_ldraw::PartName::new("?") };
    let inst = c.inst_of[part as usize] as usize;
    let scene = &m.model.loaded.scene;
    match &scene.instances[inst].mesh {
        kb_mesh::MeshKey::Library(n) => n.clone(),
        kb_mesh::MeshKey::Doc { doc, file } => {
            scene.doc_file(*doc, *file).and_then(|(_, f)| f.name.clone()).unwrap_or_else(|| kb_ldraw::PartName::new("embedded part"))
        }
    }
}

/// The model panel's account of the parts a Studio file bundled.
fn bundled_parts(ui: &mut egui::Ui, b: &kb_ldraw::Bundled) {
    if b.loaded.is_empty() && b.from_library.is_empty() && b.differ.is_empty() && b.left_out.is_empty() {
        return;
    }
    let n = b.loaded.len();
    let resp = ui.collapsing(format!("Bundled parts ({n})"), |ui| {
        if n > 0 {
            ui.weak("Loaded with this model:");
        }
        for name in &b.loaded {
            ui.label(name.as_str());
        }
        if !b.from_library.is_empty() {
            ui.weak("The same as in your library, which is used instead:");
            for name in &b.from_library {
                ui.label(name.as_str());
            }
        }
        if !b.differ.is_empty() {
            ui.weak("Not the same as in your library, so this model keeps its own:");
            for name in &b.differ {
                ui.label(name.as_str());
            }
        }
        for (name, why) in &b.left_out {
            ui.colored_label(theme::P.warn, format!("⚠ Left out {name}: {why}"));
        }
    });
    resp.header_response.help("bundled-parts");
}

/// The Connections list's hover: the joint's axis as a line through the view, and a ring on the
/// part at the other end (both where the mechanism has them now).
fn connection_hover(ui: &egui::Ui, rect: egui::Rect, m: &ModelView, camera: &OrbitCamera, h: joint_ui::Hover) {
    let vp = camera.view_proj(rect.width() / rect.height().max(1.0));
    let to_screen = |p: glam::DVec3| {
        let clip = vp * p.as_vec3().extend(1.0);
        (clip.w > 0.0).then(|| {
            let ndc = clip.truncate() / clip.w;
            egui::pos2(rect.min.x + (ndc.x * 0.5 + 0.5) * rect.width(), rect.min.y + (0.5 - ndc.y * 0.5) * rect.height())
        })
    };
    let painter = ui.painter_at(rect);
    let colour = egui::Color32::from_rgb(255, 170, 40);
    let partner = m.model.instance_world(h.partner).translation;
    if let Some(axis) = h.axis {
        // Through the point of the axis nearest the partner, 3 studs either way.
        let mid = axis.point + axis.dir * (partner - axis.point).dot(axis.dir);
        if let (Some(a), Some(b)) = (to_screen(mid - axis.dir * 60.0), to_screen(mid + axis.dir * 60.0)) {
            painter.line_segment([a, b], egui::Stroke::new(3.0, colour));
            painter.circle_filled(a, 3.0, colour);
            painter.circle_filled(b, 3.0, colour);
        }
    }
    if let Some(p) = to_screen(partner) {
        painter.circle_stroke(p, 14.0, egui::Stroke::new(2.5, colour));
        painter.arrow(p + egui::vec2(-40.0, -40.0), egui::vec2(28.0, 28.0), egui::Stroke::new(2.0, colour));
    }
}

/// "3648b Technic Gear 24…": the part number and the start of its description, for lists.
/// The selection named for a menu's header: the part ("3648b Technic Gear 24 Tooth"), or how many.
/// The follow camera, after the frame's step: the view goes with its part. While editing in
/// Build it only keeps up (a part moved by hand does not carry the view); another model, or the
/// part gone, ends it.
fn follow_step(follow: &mut Option<follow_cam::Follow>, model: Option<&ModelView>, camera: &mut OrbitCamera, drive_mode: bool) {
    let Some(f) = follow else { return };
    let Some(m) = model.filter(|m| m.started == f.model && f.inst < m.model.loaded.scene.instances.len()) else {
        *follow = None;
        return;
    };
    if m.editing() && !drive_mode {
        f.rebase();
    } else {
        f.step(camera, m.model.instance_world(f.inst));
    }
}

/// The followed part's name for the view's chip and the menus, and whether the view turns.
fn follow_label(follow: Option<&follow_cam::Follow>, model: Option<&ModelView>, lib: Option<&Library>) -> Option<(String, bool)> {
    let (f, m) = (follow?, model?);
    let name = match (m.model.loaded.scene.instances.get(f.inst).map(|i| &i.mesh), lib) {
        (Some(kb_mesh::MeshKey::Library(n)), Some(lib)) => short_label(lib, n.clone()),
        _ => format!("part {}", f.inst),
    };
    Some((name, f.turn))
}

/// Playing, waiting for more to be computed: a chip at the top of the view with how much is
/// ready of what it waits for (below the follow camera's chip when that shows too).
fn computing_chip(ui: &egui::Ui, rect: egui::Rect, (ready, needed): (f64, f64), below: bool) {
    let top = rect.top() + if below { 52.0 } else { 10.0 };
    egui::Area::new(ui.scope_id().with("computing_chip"))
        .pivot(egui::Align2::CENTER_TOP)
        .fixed_pos(egui::pos2(rect.center().x, top))
        .interactable(false)
        .show(ui.ctx(), |ui| {
            egui::Frame::new()
                .fill(theme::P.overlay_bg)
                .corner_radius(6.0)
                .inner_margin(egui::Margin::symmetric(10, 6))
                .stroke(egui::Stroke::new(1.0, theme::P.accent_dim))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label(
                            egui::RichText::new(format!("Computing ahead · {ready:.1} of {needed:.1} s ready")).color(theme::P.accent),
                        );
                    });
                    let f = (ready / needed.max(1e-6)) as f32;
                    ui.add(egui::ProgressBar::new(f.clamp(0.0, 1.0)).desired_height(4.0).desired_width(ui.min_rect().width()));
                })
                .response
                .on_hover_text("This model takes longer to compute than it runs. It plays at real speed from what is computed ahead, and waits here for more.");
        });
}

/// The follow camera on: a chip at the top of the view with the part, Turn with it, and Stop.
fn follow_chip(ui: &egui::Ui, rect: egui::Rect, (name, turn): &(String, bool), keys: &keymap::Keymap, act: &mut UiActions) {
    egui::Area::new(ui.scope_id().with("follow_chip"))
        .pivot(egui::Align2::CENTER_TOP)
        .fixed_pos(egui::pos2(rect.center().x, rect.top() + 10.0))
        .show(ui.ctx(), |ui| {
            egui::Frame::new()
                .fill(theme::P.overlay_bg)
                .corner_radius(6.0)
                .inner_margin(egui::Margin::symmetric(10, 6))
                .stroke(egui::Stroke::new(1.0, theme::P.accent_dim))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(egui::RichText::new(format!("Camera follows {name}")).strong().color(theme::P.accent))
                            .help("follow-camera");
                        let mut t = *turn;
                        if ui
                            .checkbox(&mut t, "Turn with it")
                            .on_hover_text("The view also turns as the part turns, so it stays behind a car going round a bend")
                            .help("follow-camera")
                            .changed()
                        {
                            act.follow = Some(follow_cam::Act::Turn(t));
                        }
                        let key = keys.label(keymap::Cmd::Follow).unwrap_or_default();
                        let stop = if key.is_empty() { "Stop".to_string() } else { format!("Stop ({key})") };
                        if ui.button(stop).on_hover_text("The camera stays where it is now").help("follow-camera").clicked() {
                            act.follow = Some(follow_cam::Act::Off);
                        }
                    });
                });
        });
}

/// The follow camera's menu items (both View menus): Follow selected part, Turn with it.
fn follow_items(ui: &mut egui::Ui, model: Option<&ModelView>, d: &UiData, act: &mut UiActions) {
    kit::menu_header(ui, "Camera");
    let following = d.follow.as_ref();
    let one = model.is_some_and(|m| m.selected.is_some());
    let label = match following {
        Some((name, _)) => format!("Following {name}"),
        None => "Follow selected part".to_string(),
    };
    if MenuItem::new(label)
        .key(d.keys.label(keymap::Cmd::Follow).unwrap_or_default())
        .check(following.is_some())
        .enabled(following.is_some() || one)
        .why("Select the part to follow first")
        .tip("The camera goes along with the part while the model plays. Orbit, pan and zoom still work. Click again to stop.")
        .show(ui)
        .help("follow-camera")
        .clicked()
    {
        act.follow = Some(if following.is_some() { follow_cam::Act::Off } else { follow_cam::Act::Toggle });
    }
    let turn = following.is_some_and(|f| f.1);
    if MenuItem::new("Turn with it")
        .check(turn)
        .enabled(following.is_some())
        .why("Follow a part first")
        .tip("The view also turns as the part turns, so it stays behind a car going round a bend")
        .show(ui)
        .help("follow-camera")
        .clicked()
    {
        act.follow = Some(follow_cam::Act::Turn(!turn));
    }
}

/// View › Draw floor path: the floor path tool on or off.
fn path_items(ui: &mut egui::Ui, model: Option<&ModelView>, act: &mut UiActions) {
    let drawing = model.is_some_and(|m| m.path_draw.is_some());
    if MenuItem::new("Draw floor path")
        .check(drawing)
        .enabled(model.is_some_and(|m| m.model.conn.is_some()))
        .why("Open a model first")
        .tip("Click points on the floor for a vehicle on the floor to keep to: drag one to move it, right-click to take it away")
        .show(ui)
        .help("floor")
        .clicked()
    {
        act.path = Some(path_draw::Act::Draw(!drawing));
    }
}

/// The middle of scene instance `inst` where it is now: its mesh's sphere, else its origin.
fn follow_centre(m: &ModelView, inst: usize) -> glam::Vec3 {
    let world = m.model.instance_world(inst);
    let k = m.model.loaded.instance_key.get(inst).copied().unwrap_or(0) as usize;
    let c = m.model.spheres.get(k).copied().flatten().map_or(glam::Vec3::ZERO, |(c, _)| c);
    world.transform_point3(c.as_dvec3()).as_vec3()
}

fn selection_title(m: &ModelView, lib: Option<&Library>) -> String {
    let scene = &m.model.loaded.scene;
    match (m.selection.len(), m.selection.first(), lib) {
        (1, Some(&i), Some(lib)) => match scene.instances.get(i).map(|inst| &inst.mesh) {
            Some(kb_mesh::MeshKey::Library(n)) => short_label(lib, n.clone()),
            _ => "1 part".to_string(),
        },
        (n, _, _) => format!("{n} parts"),
    }
}

/// Graph part `p` by what it is ("Technic Axle 6"), as the Parts pane lists it; its number
/// without the library.
fn part_name(lib: Option<&Library>, m: &ModelView, p: u32) -> String {
    let n = m_scene_name(m, p);
    lib.and_then(|l| l.entry(&n))
        .map(|e| e.description.trim_start_matches(['~', '=', '_']).split_whitespace().collect::<Vec<_>>().join(" "))
        .unwrap_or_else(|| n.stem().to_string())
}

fn short_label(lib: &Library, name: kb_ldraw::PartName) -> String {
    let d = lib.entry(&name).map(|e| e.description.to_string()).unwrap_or_default();
    let words: Vec<&str> = d.split_whitespace().collect();
    let short = words.iter().take(4).copied().collect::<Vec<_>>().join(" ");
    format!("{} {}{}", name.stem(), short, if words.len() > 4 { "…" } else { "" })
}

/// "3648b Technic Gear 24 Tooth…" style label for problem texts.
fn part_label(lib: &Library, name: kb_ldraw::PartName) -> String {
    let d = lib.entry(&name).map(|e| e.description.to_string()).unwrap_or_default();
    let d: String = d.split_whitespace().collect::<Vec<_>>().join(" ");
    format!("{} ({})", name.stem(), d)
}

fn severity_colour(s: problems::Severity) -> egui::Color32 {
    match s {
        problems::Severity::Blocker => theme::P.error,
        problems::Severity::Warning => theme::P.warn,
        problems::Severity::Info => theme::P.text_weak,
    }
}

/// Model diff: what changed since the earlier version, by kind, with focus and a before/after
/// preview of the focused change.
fn diff_panel(ui: &mut egui::Ui, m: &ModelView, act: &mut UiActions) {
    use kb_mesh::diff::ChangeKind;
    let Some(d) = &m.diff else { return };
    ui.separator();
    ui.horizontal(|ui| {
        let name = d.before.path.file_name().map(|f| f.to_string_lossy().into_owned()).unwrap_or_default();
        ui.label(egui::RichText::new(format!("Changes since {name}")).strong()).on_hover_text(d.before.path.display().to_string());
        if ui.small_button("Stop").on_hover_text("Stop comparing").clicked() {
            act.diff_close = true;
        }
    });
    if !d.meshes_ready() {
        ui.horizontal(|ui| {
            ui.spinner();
            ui.weak("loading the earlier version's parts…");
        });
    }
    let kinds = [ChangeKind::Moved, ChangeKind::Recoloured, ChangeKind::Swapped, ChangeKind::Added, ChangeKind::Removed];
    if d.diff.changes.is_empty() {
        ui.weak(format!("No changes: all {} parts are where they were.", d.diff.unchanged()));
    } else {
        ui.horizontal_wrapped(|ui| {
            ui.weak(format!("{} unchanged", d.diff.unchanged()));
            for k in kinds {
                let n = d.diff.count(k);
                if n > 0 {
                    ui.colored_label(diff::kind_colour(k), format!("{n} {}", k.label()));
                }
            }
        });
    }
    let mut ghost = d.ghost_unchanged;
    if ui.checkbox(&mut ghost, "Ghost unchanged parts").changed() {
        act.diff_ghost = Some(ghost);
    }
    if let Some(row) = m.selected_diff_row().filter(|&r| d.focus != Some(r)) {
        ui.horizontal(|ui| {
            ui.weak(format!("Selected part: {}", d.rows[row].kind.label()));
            if ui.small_button("Show").clicked() {
                act.diff_focus = Some(Some(row));
            }
        });
    }
    // The focused change, above the list so it stays in view.
    if let Some(i) = d.focus.filter(|&i| i < d.rows.len()) {
        let r = &d.rows[i];
        ui.add_space(4.0);
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.set_max_width(ui.available_width());
            ui.add(egui::Label::new(egui::RichText::new(format!("{} {}", capitalised(r.kind.label()), r.title)).strong()).wrap());
            ui.label(egui::RichText::new(&r.lines).small());
            if !r.detail.is_empty() {
                ui.label(egui::RichText::new(&r.detail).small());
            }
            ui.horizontal(|ui| {
                ui.label("Preview:");
                if ui.selectable_label(!d.after, "Before").clicked() {
                    act.diff_after = Some(false);
                }
                if ui.selectable_label(d.after, "After").clicked() {
                    act.diff_after = Some(true);
                }
                if ui.button("Close (Esc)").clicked() {
                    act.diff_focus = Some(None);
                }
            });
        });
    }
    egui::ScrollArea::vertical().id_salt("diff").max_height(220.0).show(ui, |ui| {
        for k in kinds {
            let rows: Vec<usize> = (0..d.rows.len()).filter(|&i| d.rows[i].kind == k).collect();
            if rows.is_empty() {
                continue;
            }
            let title = egui::RichText::new(format!("{} ({})", capitalised(k.label()), rows.len())).color(diff::kind_colour(k));
            egui::CollapsingHeader::new(title).id_salt(("diff", k.label())).default_open(true).show(ui, |ui| {
                for i in rows {
                    let r = &d.rows[i];
                    let selected = d.focus == Some(i);
                    let text = match k {
                        ChangeKind::Moved => format!("{} · {:.2} LDU", r.title, d.diff.changes[i].offset.length()),
                        _ => r.title.clone(),
                    };
                    let row = ui.add(egui::Button::selectable(selected, text).truncate());
                    if row.on_hover_text(format!("{}\n{}\n{}", r.title, r.lines, r.detail)).clicked() {
                        act.diff_focus = Some(if selected { None } else { Some(i) });
                    }
                }
            });
        }
    });
}

/// The Snap tuning window (developer mode): every snapping distance and weight, applied at once,
/// with what the snap under the pointer scores. Returns whether to save (a change was let go of).
fn snap_tuning_window(ctx: &egui::Context, o: &mut kb_editor::snap::SnapOptions, open: &mut bool, placing: Option<&view::Placing>) -> bool {
    // One slider row: (label, hover, value, range, step, suffix).
    type Row<'a> = (&'a str, &'a str, &'a mut f64, std::ops::RangeInclusive<f64>, f64, &'a str);
    let mut save = false;
    egui::Window::new("Snap tuning")
        .id(egui::Id::unique("snap_tuning"))
        .frame(kit::window_frame())
        .open(open)
        .resizable(false)
        .default_width(320.0)
        .show(ctx, |ui| {
            ui.weak("Snapping as in LDCad: the connector the pointer's ray passes near (20 LDU = 1 stud).");
            let rows: Vec<Row> = vec![
                (
                    "Pick margin",
                    "A connector is a target while the pointer's ray passes within its radius plus this of its axis (LDCad: 5)",
                    &mut o.pick_margin_ldu,
                    0.0..=20.0,
                    0.5,
                    " LDU",
                ),
                (
                    "Grab reach",
                    "Only the moving part's connectors this close to where it was picked up are tried",
                    &mut o.grab_reach_ldu,
                    0.0..=200.0,
                    5.0,
                    " LDU",
                ),
                (
                    "Per connection",
                    "Pixels a snap gains per connector of the part that engages (a beam on two pins beats one on one)",
                    &mut o.per_match_px,
                    0.0..=80.0,
                    1.0,
                    " px",
                ),
                (
                    "Loose fit",
                    "How much nearer a loose fit (an axle in a round hole, a pin in an axle hole) must be to win over a keyed one",
                    &mut o.loose_fit_ldu,
                    0.0..=60.0,
                    1.0,
                    " LDU",
                ),
            ];
            egui::Grid::new("snap_tuning_grid").num_columns(2).spacing([10.0, 4.0]).show(ui, |ui| {
                for (label, tip, value, range, step, suffix) in rows {
                    ui.label(label).on_hover_text(tip);
                    let r = ui.add(egui::Slider::new(value, range).step_by(step).suffix(suffix));
                    save |= r.drag_stopped() || (r.changed() && !r.dragged());
                    ui.end_row();
                }
            });
            egui::Grid::new("snap_tuning_targets").num_columns(2).spacing([10.0, 4.0]).show(ui, |ui| {
                ui.label("Targets")
                    .on_hover_text("At most this many fixed connectors under the pointer, the nearest along its ray, are tried");
                let r = ui.add(egui::Slider::new(&mut o.max_targets, 1..=96));
                save |= r.drag_stopped() || (r.changed() && !r.dragged());
                ui.end_row();
            });
            ui.horizontal(|ui| {
                if ui.button("Defaults").clicked() {
                    *o = kb_editor::snap::SnapOptions::default();
                    save = true;
                }
                ui.weak("Saved in settings.ron.");
            });
            ui.separator();
            match placing {
                Some(p) => {
                    let score = |i: usize| {
                        p.found
                            .get(i)
                            .map_or("–".to_string(), |c| format!("{:.1} (connector {}, {} connections)", c.score, c.target, c.matches))
                    };
                    ui.label(format!("Snap: {}", score(0)));
                    ui.label(format!("Next: {}", score(1)));
                    ui.weak(format!("{} candidates{}", p.found.len(), if p.free { " · Alt: not snapping" } else { "" }));
                }
                None => {
                    ui.weak("Drag a part to see what the snap under the pointer scores.");
                }
            }
        });
    save
}

fn capitalised(s: &str) -> String {
    let mut c = s.chars();
    c.next().map_or_else(String::new, |f| f.to_uppercase().chain(c).collect())
}

/// Model diff: an arrow from each moved change's old place to its new one (the focused change
/// only, while one is focused). Short moves are drawn at a readable length.
fn diff_arrows(ui: &egui::Ui, rect: egui::Rect, m: &ModelView, camera: &OrbitCamera) {
    let Some(d) = &m.diff else { return };
    if m.focus.is_some() || m.snap_focus.is_some() {
        return;
    }
    let arrows = d.arrows(&m.model.loaded.scene);
    let vp = camera.view_proj(rect.width() / rect.height().max(1.0));
    let to_screen = |p: glam::Vec3| {
        let clip = vp * p.extend(1.0);
        (clip.w > 0.0).then(|| {
            let ndc = clip.truncate() / clip.w;
            egui::pos2(rect.min.x + (ndc.x * 0.5 + 0.5) * rect.width(), rect.min.y + (0.5 - ndc.y * 0.5) * rect.height())
        })
    };
    let painter = ui.painter_at(rect);
    let colour = theme::P.diff_moved;
    let labels = d.focus.is_some() || arrows.len() <= 30;
    for (old, new, label) in arrows {
        let (Some(a), Some(b)) = (to_screen(old), to_screen(new)) else { continue };
        if !rect.contains(b) {
            continue;
        }
        let dir = b - a;
        if dir.length() < 1e-3 {
            // A turn in place: a ring instead of an arrow.
            painter.circle_stroke(b, 7.0, egui::Stroke::new(2.0, colour));
        } else {
            let start = if dir.length() < 24.0 { b - dir.normalized() * 24.0 } else { a };
            painter.circle_filled(start, 2.5, colour);
            painter.arrow(start, b - start, egui::Stroke::new(2.0, colour));
        }
        if labels {
            let galley = painter.layout_no_wrap(label, egui::FontId::proportional(12.0), theme::P.overlay_label);
            let bg = egui::Rect::from_min_size(b + egui::vec2(8.0, -8.0), galley.size()).expand(2.0);
            painter.rect_filled(bg, 3.0, theme::P.overlay_bg);
            painter.galley(bg.min + egui::vec2(2.0, 2.0), galley, theme::P.overlay_label);
        }
    }
}

/// Banner over the 3D view while a problem is focused.
/// Colours of the input and sink boxes.
const INPUT_COLOUR: egui::Color32 = egui::Color32::from_rgb(40, 210, 60);
const SINK_COLOUR: egui::Color32 = egui::Color32::from_rgb(60, 120, 255);

/// Picking where to pour the balls, then adjusting the boxes: what to do, and the buttons for it.
fn pour_banner(ui: &egui::Ui, rect: egui::Rect, top: f32, pour: &view::Pour, bin: (bool, bool), act: &mut UiActions) {
    if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
        act.pour_cancel = true;
    }
    let adjusting = pour.draft.is_some();
    let detected = pour.has_detected();
    if ui.input(|i| i.key_pressed(egui::Key::Enter)) {
        if adjusting {
            act.pour_start = true;
        } else if detected {
            act.pour_detected = true;
        }
    }
    egui::Area::new(ui.scope_id().with("pour_banner")).fixed_pos(egui::pos2(rect.left() + 12.0, top)).show(ui.ctx(), |ui| {
        egui::Frame::new()
            .fill(theme::P.overlay_bg)
            .corner_radius(6.0)
            .inner_margin(10.0)
            .stroke(egui::Stroke::new(1.5, theme::P.ok))
            .show(ui, |ui| {
                ui.set_max_width((rect.width() - 200.0).clamp(240.0, 640.0));
                if adjusting {
                    ui.label(egui::RichText::new("Adjust the input and the sink").strong().color(theme::P.ok));
                    ui.label(
                        "Balls drop from the top of the green box, spread over its width; the blue box counts them out. Drag a dot to move that face, an arrow to move the box.",
                    );
                    let size = |z: Option<kb_physics::Zone>| {
                        z.map_or(String::new(), |z| format!("{:.1} × {:.1} studs, {:.1} bricks", (z.hi[0] - z.lo[0]) / 20.0, (z.hi[2] - z.lo[2]) / 20.0, (z.hi[1] - z.lo[1]) / 24.0))
                    };
                    ui.horizontal(|ui| {
                        ui.label("Move:");
                        if ui.selectable_label(pour.selected == view::Pour::INPUT, egui::RichText::new("Input").color(INPUT_COLOUR)).clicked() {
                            act.pour_select = Some(view::Pour::INPUT);
                        }
                        ui.weak(size(pour.zone(view::Pour::INPUT)));
                    });
                    ui.horizontal(|ui| {
                        ui.label("Move:");
                        if ui.selectable_label(pour.selected == view::Pour::SINK, egui::RichText::new("Sink").color(SINK_COLOUR)).clicked() {
                            act.pour_select = Some(view::Pour::SINK);
                        }
                        ui.weak(size(pour.zone(view::Pour::SINK)));
                    });
                    bin_rows(ui, pour, bin, act);
                    ui.horizontal(|ui| {
                        if ui.button("Start (Enter)").clicked() {
                            act.pour_start = true;
                        }
                        if ui.button("Pick again").clicked() {
                            act.pour_pick_again = true;
                        }
                        if ui.button("Cancel (Esc)").clicked() {
                            act.pour_cancel = true;
                        }
                    });
                    ui.weak("Start saves this for the model in bench/ball-setups.ron.");
                } else {
                    ui.label(egui::RichText::new("Where do the balls go in?").strong().color(theme::P.ok));
                    ui.label(if detected {
                        "Click the input bin (or the spot where balls are poured); you can adjust the boxes next. The green outline is the input found by the GBC standard; the blue one is where balls are counted out."
                    } else {
                        "No input bin was found. Click the bin (or the spot) where balls are poured; you can adjust the boxes next."
                    });
                    ui.horizontal(|ui| {
                        if detected && ui.button("Use the green one (Enter)").clicked() {
                            act.pour_detected = true;
                        }
                        if pour.has_saved() && ui.button("Edit the saved one").clicked() {
                            act.pour_saved = true;
                        }
                        if ui.button("Cancel (Esc)").clicked() {
                            act.pour_cancel = true;
                        }
                    });
                }
            });
    });
}

/// The bin the sink is shown as: none, the standard one or a file's; fitted, and put where balls
/// leave the module.
fn bin_rows(ui: &mut egui::Ui, pour: &view::Pour, (searching, overlapping): (bool, bool), act: &mut UiActions) {
    let bin = pour.draft.as_ref().and_then(|d| d.bin.clone());
    let name = |b: &Option<kb_physics::SinkBin>| match b {
        None => "None".to_string(),
        Some(kb_physics::SinkBin { file: None, .. }) => "Standard GBC bin".to_string(),
        Some(kb_physics::SinkBin { file: Some(f), .. }) => {
            std::path::Path::new(f).file_name().map_or_else(|| f.clone(), |n| n.to_string_lossy().into_owned())
        }
    };
    let fit = bin.as_ref().is_none_or(|b| b.fit);
    ui.horizontal(|ui| {
        ui.label("Bin:").help("ball-sink-bin");
        egui::ComboBox::from_id_salt("sink-bin").selected_text(name(&bin)).show_ui(ui, |ui| {
            if ui.selectable_label(bin.is_none(), "None").clicked() {
                act.pour_bin = Some(None);
            }
            if ui.selectable_label(bin.as_ref().is_some_and(|b| b.file.is_none()), "Standard GBC bin").clicked() {
                act.pour_bin = Some(Some(kb_physics::SinkBin { file: None, fit }));
            }
            if ui.selectable_label(false, "Choose a file…").clicked() {
                act.pour_bin_file = true;
            }
        });
    });
    let Some(bin) = bin else { return };
    if overlapping {
        ui.colored_label(theme::P.warn, "The bin's walls go through the module here.");
    }
    let mut on = bin.fit;
    if ui.checkbox(&mut on, "Fit the sink to the bin").on_hover_text("The sink box takes the size of the bin's inside.").changed() {
        act.pour_bin = Some(Some(kb_physics::SinkBin { fit: on, ..bin }));
    }
    ui.horizontal(|ui| {
        if searching {
            ui.spinner();
            ui.label("Looking for where balls leave the module… (up to two minutes)");
        } else if ui
            .button("Put it at the outfeed")
            .on_hover_text("Runs the balls on their own for a while and moves the bin under where they leave the module.")
            .clicked()
        {
            act.pour_outfeed = true;
        }
    });
}

/// The ball setup editor: the draft's input (green) and sink (blue) boxes, a dot on each face to
/// drag that face, and arrows on the selected box to move it, like a box in a 3D program.
fn setup_editor(ui: &egui::Ui, rect: egui::Rect, camera: &OrbitCamera, pour: &view::Pour, act: &mut UiActions) {
    use glam::DVec3;
    let vp = camera.view_proj(rect.width() / rect.height().max(1.0));
    let to_screen = |p: DVec3| {
        let clip = vp * p.as_vec3().extend(1.0);
        (clip.w > 0.0).then(|| {
            let ndc = clip.truncate() / clip.w;
            egui::pos2(rect.min.x + (ndc.x * 0.5 + 0.5) * rect.width(), rect.min.y + (0.5 - ndc.y * 0.5) * rect.height())
        })
    };
    // A drag on screen as LDU along `dir` (a unit model vector) at `p`.
    let along = |p: DVec3, dir: DVec3, drag: egui::Vec2| -> f64 {
        let (Some(a), Some(b)) = (to_screen(p), to_screen(p + dir * 20.0)) else { return 0.0 };
        let v = b - a;
        let len = v.length();
        if len < 1e-3 { 0.0 } else { f64::from(drag.dot(v / len) / (len / 20.0)) }
    };
    let painter = ui.painter_at(rect);
    // The smallest box: a ball and a bit.
    let min = 2.0 * pour.radius() + 4.0;
    for which in [view::Pour::INPUT, view::Pour::SINK] {
        let Some(z) = pour.zone(which) else { continue };
        let colour = if which == view::Pour::INPUT { INPUT_COLOUR } else { SINK_COLOUR };
        let selected = pour.selected == which;
        let corner = |i: usize| DVec3::new([z.lo[0], z.hi[0]][i & 1], [z.lo[1], z.hi[1]][(i >> 1) & 1], [z.lo[2], z.hi[2]][(i >> 2) & 1]);
        for (a, b) in [(0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 4), (1, 5), (2, 6), (3, 7)] {
            if let (Some(pa), Some(pb)) = (to_screen(corner(a)), to_screen(corner(b))) {
                painter.line_segment([pa, pb], egui::Stroke::new(if selected { 2.0 } else { 1.2 }, colour));
            }
        }
        let c = DVec3::from(z.center());
        // A dot on each face: drag it to move that face along its axis. (A sink fitted to its bin
        // keeps the bin's size.)
        let fitted = which == view::Pour::SINK && pour.draft.as_ref().and_then(|d| d.bin.as_ref()).is_some_and(|b| b.fit);
        for axis in 0..if fitted { 0 } else { 3 } {
            for hi in [false, true] {
                let mut p = c;
                p[axis] = if hi { z.hi[axis] } else { z.lo[axis] };
                let Some(sp) = to_screen(p) else { continue };
                let resp = ui.interact(
                    egui::Rect::from_center_size(sp, egui::vec2(16.0, 16.0)),
                    ui.scope_id().with(("ball_face", which, axis, hi)),
                    egui::Sense::click_and_drag(),
                );
                let hot = resp.hovered() || resp.dragged();
                painter.circle(sp, if hot { 6.5 } else { 4.5 }, colour, egui::Stroke::new(1.0, egui::Color32::WHITE));
                if resp.clicked() || resp.drag_started() {
                    act.pour_select = Some(which);
                }
                if resp.dragged() {
                    let mut dir = DVec3::ZERO;
                    dir[axis] = 1.0;
                    let d = along(p, dir, resp.drag_delta());
                    let mut nz = z;
                    if hi {
                        nz.hi[axis] = (nz.hi[axis] + d).max(nz.lo[axis] + min);
                    } else {
                        nz.lo[axis] = (nz.lo[axis] + d).min(nz.hi[axis] - min);
                    }
                    act.pour_zone = Some((which, nz));
                }
            }
        }
        if !selected {
            continue;
        }
        // The move gizmo: an arrow along X (red), up (green, LDraw −Y) and Z (blue), 70 px long.
        let Some(sc) = to_screen(c) else { continue };
        for (dir, col) in [
            (DVec3::X, egui::Color32::from_rgb(230, 70, 70)),
            (DVec3::NEG_Y, egui::Color32::from_rgb(90, 220, 90)),
            (DVec3::Z, egui::Color32::from_rgb(80, 140, 255)),
        ] {
            let Some(s1) = to_screen(c + dir * 20.0) else { continue };
            let px_per_ldu = (s1 - sc).length() / 20.0;
            if px_per_ldu < 1e-4 {
                continue;
            }
            let tip_ldu = f64::from(70.0 / px_per_ldu);
            let Some(tip) = to_screen(c + dir * tip_ldu) else { continue };
            let resp = ui.interact(
                egui::Rect::from_center_size(tip, egui::vec2(20.0, 20.0)),
                ui.scope_id().with(("ball_move", which, dir.to_array().map(|x| x as i8))),
                egui::Sense::drag(),
            );
            let hot = resp.hovered() || resp.dragged();
            painter.line_segment([sc, tip], egui::Stroke::new(if hot { 4.0 } else { 2.5 }, col));
            painter.circle_filled(tip, if hot { 8.0 } else { 6.0 }, col);
            if resp.dragged() {
                let d = along(c, dir, resp.drag_delta());
                let shift = (dir * d).to_array();
                act.pour_zone = Some((
                    which,
                    kb_physics::Zone { lo: [0, 1, 2].map(|k| z.lo[k] + shift[k]), hi: [0, 1, 2].map(|k| z.hi[k] + shift[k]) },
                ));
            }
        }
        painter.circle_filled(sc, 3.0, egui::Color32::WHITE);
    }
}

/// Build, playing the timeline: says so, that editing is locked, and how to stop.
fn build_play_banner(ui: &egui::Ui, rect: egui::Rect, top: f32, m: &ModelView, keys: &keymap::Keymap, act: &mut UiActions) {
    let space = keys.labels(keymap::Cmd::Play);
    let stop = if space.is_empty() { "Esc".to_string() } else { format!("{space} / Esc") };
    let t = m.model.mech.as_deref().map_or(0.0, |mech| mech.t);
    let length = m.model.timeline.length;
    let ended = !m.model.playing;
    egui::Area::new(ui.scope_id().with("build_play_banner")).fixed_pos(egui::pos2(rect.left() + 12.0, top)).show(ui.ctx(), |ui| {
        egui::Frame::new()
            .fill(theme::P.overlay_bg)
            .corner_radius(6.0)
            .inner_margin(10.0)
            .stroke(egui::Stroke::new(1.5, theme::P.accent))
            .show(ui, |ui| {
                let title = if ended { "Played to the end" } else { "Playing in Build" };
                ui.label(egui::RichText::new(format!("{title} · {t:.2} / {length:.2} s")).strong().color(theme::P.accent));
                ui.label("Editing is locked while it plays; orbit, pan and zoom still work.");
                ui.horizontal(|ui| {
                    if ui
                        .button(format!("Stop ({stop})"))
                        .on_hover_text("Stop and put every part back where it is built")
                        .help("build-play")
                        .clicked()
                    {
                        act.stop_build_play = true;
                    }
                    ui.weak("Stopping puts every part back.");
                });
            });
    });
}

/// A problem's After: a green line with a dot at each end between the parts each fix links.
fn fix_links(ui: &egui::Ui, rect: egui::Rect, m: &ModelView, camera: &OrbitCamera, pr: &problems::Problem) {
    let Some(c) = &m.model.conn else { return };
    let vp = camera.view_proj(rect.width() / rect.height().max(1.0));
    let screen = |p: u32| {
        let clip = vp * links::centre(c, p).as_vec3().extend(1.0);
        (clip.w > 0.0).then(|| {
            let ndc = clip.truncate() / clip.w;
            egui::pos2(rect.min.x + (ndc.x * 0.5 + 0.5) * rect.width(), rect.min.y + (0.5 - ndc.y * 0.5) * rect.height())
        })
    };
    let painter = ui.painter_at(rect);
    let green = egui::Color32::from_rgb(0x6c, 0xd8, 0x4c);
    for f in &pr.fixes {
        let (Some(a), Some(b)) = (screen(f.a), screen(f.b)) else { continue };
        painter.line_segment([a, b], egui::Stroke::new(3.0, egui::Color32::from_black_alpha(160)));
        painter.line_segment([a, b], egui::Stroke::new(2.0, green));
        for p in [a, b] {
            painter.circle(p, 4.5, green, egui::Stroke::new(1.5, egui::Color32::from_black_alpha(160)));
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn focus_banner(
    ui: &egui::Ui,
    rect: egui::Rect,
    top: f32,
    m: &ModelView,
    lib: Option<&Library>,
    pr: &problems::Problem,
    after: bool,
    act: &mut UiActions,
) {
    // A collision found by the interference check: the user may let it be and drive on.
    let collision = pr.title == view::COLLIDE_TITLE && pr.culprits.len() == 2;
    // A linkage that binds: the user may let it move on a best fit of its joints and gears.
    let binds = pr.title == problems::LINKAGE_BINDS;
    if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
        act.focus = Some(None);
    }
    let width = (rect.width() - 200.0).clamp(240.0, 720.0);
    egui::Area::new(ui.scope_id().with("focus_banner")).fixed_pos(egui::pos2(rect.left() + 12.0, top)).show(ui.ctx(), |ui| {
        egui::Frame::new()
            .fill(theme::P.overlay_bg)
            .corner_radius(6.0)
            .inner_margin(10.0)
            .stroke(egui::Stroke::new(1.5, severity_colour(pr.severity)))
            .show(ui, |ui| {
                ui.set_max_width(width);
                ui.label(egui::RichText::new(&pr.title).strong().color(severity_colour(pr.severity)));
                ui.label(&pr.detail);
                // Parts held by a contact: often only a near miss in the build (a tolerance), so
                // the fixes that let them by.
                if !pr.touching.is_empty() {
                    ui.add_space(4.0);
                    ui.weak("If they only touch because the build is a hair tight, try:");
                    let (a, b) = pr.touching[0];
                    let frame = |p: u32| m.model.mech.as_deref().zip(m.model.conn.as_ref()).is_some_and(|(x, c)| c.graph.cluster_of[p as usize] == x.ground);
                    // The moving part first: leaving it out is the smaller change.
                    let parts = if frame(a) && !frame(b) { [b, a] } else { [a, b] };
                    let name = |p: u32| part_name(lib, m, p);
                    let before = act.connections_set.is_some();
                    stuck_ui::contact_fixes(ui, m, &pr.touching, &parts, &name, act);
                    if !before && act.connections_set.is_some() {
                        act.focus = Some(None);
                    }
                }
                ui.horizontal(|ui| {
                    if after && !pr.fixes.is_empty() {
                        ui.weak("After the fix: the parts it links, in green");
                    } else {
                        ui.weak(format!("{} part(s) in red", pr.culprits.len()));
                    }
                    if ui.button("Exit focus (Esc)").clicked() {
                        act.focus = Some(None);
                    }
                    if collision {
                        if ui
                            .button("Ignore and drive on")
                            .on_hover_text("Stop reporting these two parts passing through each other (until the model is reopened), and keep driving.")
                            .clicked()
                        {
                            act.ignore_collision = Some((pr.culprits[0], pr.culprits[1]));
                            act.focus = Some(None);
                            act.drive_on = true;
                        }
                        if ui.button("Drive on").on_hover_text("Leave this pose and keep driving.").clicked() {
                            act.focus = Some(None);
                            act.drive_on = true;
                        }
                    }
                    if binds
                        && ui
                            .button("Move off the dead point")
                            .on_hover_text("Turn the driven part the least it takes (from 0.5°) to a pose the linkage can start from, then run on. Keep this pose saves it.")
                            .clicked()
                    {
                        act.off_dead_point = true;
                        act.focus = Some(None);
                    }
                    if binds
                        && ui
                            .button("Drive anyway")
                            .on_hover_text("Let binding linkages move on the best fit of their joints and gears (parts may stretch a little), until the model is reopened.")
                            .clicked()
                    {
                        act.drive_anyway = true;
                        act.focus = Some(None);
                        act.drive_on = true;
                    }
                });
            });
    });
}

/// A helper session's size step: `U` (or `[`) one smaller, `I` (or `]`) one larger.
fn size_step(i: &egui::InputState) -> i32 {
    if i.key_pressed(egui::Key::U) || i.key_pressed(egui::Key::OpenBracket) {
        -1
    } else if i.key_pressed(egui::Key::I) || i.key_pressed(egui::Key::CloseBracket) {
        1
    } else {
        0
    }
}

/// View › *Line width ›*: the part edges' width, 1 to 4 points in half steps.
/// A row of colour swatches under a header with a Reset beside it, the chosen one outlined.
/// Returns the colour clicked.
fn swatch_row(ui: &mut egui::Ui, header: &str, presets: &[([u8; 3], &str)], now: [u8; 3]) -> Option<[u8; 3]> {
    let mut chosen = None;
    ui.horizontal(|ui| {
        kit::menu_header(ui, header);
        if now != presets[0].0 && ui.small_button("Reset").clicked() {
            chosen = Some(presets[0].0);
        }
    });
    ui.horizontal(|ui| {
        ui.add_space(8.0);
        ui.spacing_mut().item_spacing.x = 6.0;
        for &(c, name) in presets {
            let (r, resp) = ui.allocate_exact_size(egui::vec2(18.0, 18.0), egui::Sense::click());
            ui.painter().rect_filled(r, 3.0, egui::Color32::from_rgb(c[0], c[1], c[2]));
            let stroke = if c == now { theme::P.accent } else { theme::P.border };
            ui.painter().rect_stroke(r, 3.0, egui::Stroke::new(1.0, stroke), egui::StrokeKind::Inside);
            if resp.on_hover_text(name).clicked() {
                chosen = Some(c);
            }
        }
    });
    ui.add_space(4.0);
    chosen
}

fn line_width_menu(ui: &mut egui::Ui, width: f32, edges: bool, set: &mut dyn FnMut(f32)) {
    MenuItem::new("Line width").enabled(edges).why("Edges are off").submenu(ui, |ui| {
        for w in (2..=8).map(|h| h as f32 * 0.5) {
            let label = if w.fract() == 0.0 { format!("{w:.0} px") } else { format!("{w:.1} px") };
            if MenuItem::new(label).radio((width - w).abs() < 0.01).show(ui).clicked() {
                set(w);
            }
        }
    });
}

#[cfg(test)]
mod tests {
    use super::short_folder;
    use std::path::Path;

    /// What `transform_keys` takes from X pressed with `modifiers`.
    fn transform_keys_for_x(modifiers: egui::Modifiers) -> Vec<super::TransformKey> {
        let input = egui::RawInput {
            events: vec![
                egui::Event::ModifiersChanged(modifiers),
                egui::Event::Key { key: egui::Key::X, physical_key: None, pressed: true, repeat: false, modifiers },
            ],
            ..Default::default()
        };
        let mut act = super::UiActions::default();
        egui::Context::default().run_ui(input, |ui| super::transform_keys(ui, &mut act)).drop_without_applying_deltas();
        act.transform_keys
    }

    #[test]
    fn every_way_into_a_mode_is_one_the_mode_switch_sees() {
        use super::modes::Mode;
        use super::{UiActions, actions::ActionId, entering_mode, gizmo::Tool};
        let with = |f: &dyn Fn(&mut UiActions)| {
            let mut a = UiActions::default();
            f(&mut a);
            a
        };
        // D turns Drive mode on; pressed again it only leaves, entering nothing.
        assert_eq!(entering_mode(&with(&|a| a.toggle_drive = true), false, None), Some(Mode::Drive));
        assert_eq!(entering_mode(&with(&|a| a.toggle_drive = true), true, None), None);
        assert_eq!(entering_mode(&with(&|a| a.set_tool = Some(Tool::Select)), true, None), Some(Mode::Tool(Tool::Select)));
        assert_eq!(entering_mode(&with(&|a| a.cam_driver = Some(vec![3])), false, None), Some(Mode::Cam));
        assert_eq!(entering_mode(&with(&|a| a.cam_driver = Some(Vec::new())), false, None), None, "clearing the pick");
        for (id, mode) in [
            (ActionId::WrapChain, Mode::Chain),
            (ActionId::AddBand, Mode::Band),
            (ActionId::EditCurve, Mode::PointEdit),
            (ActionId::TurnPivot, Mode::Pivot),
            (ActionId::EditConnections, Mode::Links),
        ] {
            assert_eq!(entering_mode(&with(&|a| a.action = Some(id)), false, None), Some(mode));
        }
        assert_eq!(entering_mode(&UiActions::default(), true, None), None);
    }

    #[test]
    fn alt_x_in_a_g_or_r_leaves_the_axis_alone() {
        use super::TransformKey::Axis;
        assert_eq!(transform_keys_for_x(egui::Modifiers::NONE), [Axis(0, false)]);
        assert_eq!(transform_keys_for_x(egui::Modifiers::SHIFT), [Axis(0, true)]);
        assert_eq!(transform_keys_for_x(egui::Modifiers::ALT), []);
    }

    #[test]
    fn a_deep_recent_folder_is_shortened_from_the_front() {
        let sep = std::path::MAIN_SEPARATOR;
        assert_eq!(short_folder(Path::new("models"), 40), "models");
        let deep = ["C:", "Users", "someone", "Documents", "LEGO", "models", "Great Ball Contraptions", "2026", "lifts", "pictures"]
            .join(&sep.to_string());
        let s = short_folder(Path::new(&deep), 40);
        assert_eq!(s, format!("…{sep}2026{sep}lifts{sep}pictures"));
        assert!(s.chars().count() <= 40);
        // The last folder stays even when it alone is longer.
        let long = format!("C:{sep}{}", "x".repeat(50));
        assert_eq!(short_folder(Path::new(&long), 40), format!("…{sep}{}", "x".repeat(50)));
    }
}
