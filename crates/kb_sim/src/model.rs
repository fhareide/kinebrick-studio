//! The model and its simulation, with nothing drawn: the LDraw documents and their undo stack,
//! the flattened scene, connectivity, the mechanism and what runs on it (problems, collisions,
//! range of motion, the placement check, ball runs). Studio's `ModelView` draws one.

use crate::conn_view::ConnView;
use crate::interference::{Hit, Interference, LowMesh, Overlap, WorldInput};
use crate::loader::LoadedScene;
use crate::problems::Problem;
use crate::tracked::Tracked;
use glam::{DMat4, Vec3};
use kb_editor::curve::PieceMeshes;
use kb_ldraw::{ColorCode, EdgeColour, Library};
use kb_math::det::Det;
use kb_mech::{BodyId, Mechanism};
use kb_mesh::{BakeSettings, Lod, MeshKey, PartMesh};
use std::collections::BTreeSet;
use std::sync::Arc;
use std::sync::mpsc::{Receiver, channel};
use std::time::Instant;

pub struct Model {
    pub loaded: LoadedScene,
    pub spheres: Vec<Option<(Vec3, f32)>>,
    pub ready: Vec<[bool; 3]>,
    pub meshes_ready: [usize; 3],
    pub lod_times: Vec<(Lod, f64)>,
    /// A new model not saved yet: the first Save asks for a file name.
    pub untitled: bool,
    /// Made without the loader (a new or recovered model): its meshes bake on `mesh_job`.
    pub without_loader: bool,
    /// Resolved connector data per library part, for snapping.
    pub part_data: std::collections::HashMap<kb_ldraw::PartName, Arc<kb_partdata::ResolvedPart>>,
    /// Normal LOD bounds per mesh key (anti-studs for snapping).
    pub key_bounds: Vec<Option<(glam::DVec3, glam::DVec3)>>,
    pub triangles_normal: u64,
    pub conn: Option<ConnView>,
    /// How many times [`Model::set_conn`] has put connectivity in: what was read from the last one
    /// (the Connect tool's points) is out of date when this moved on.
    pub conn_count: u64,
    pub conn_ms: f64,
    /// The mechanism. While it plays on the worker this is the worker's latest copy; a change
    /// made to it here is noticed and kept ([`crate::tracked`]).
    pub mech: Option<Tracked<Mechanism>>,
    /// Playing steps on a worker ([`crate::play_run`]) rather than in [`Model::step`]: the
    /// window turns it on. Off, a call of `step` has taken its steps when it returns.
    pub worker: bool,
    run: Option<crate::play_run::PlayRun>,
    /// How often the worker was started (once a play, and again after each change made here).
    pub run_starts: usize,
    /// `KB_WORKER_LOG`: what playing has cost this thread since it began (ms, frames) and when
    /// and at what model time that was.
    play_cost: (f64, usize, Option<(Instant, f64)>),
    pub playing: bool,
    /// Playing: simulated time still owed (s; less than a step between frames).
    owed: f64,
    /// Playing: simulated seconds per real second (smoothed; below 1 when the steps a frame owes
    /// do not fit in its budget, and the model runs in slow motion).
    pub speed: f64,
    /// Playing: how much of a frame the steps may take before the rest is dropped (8 ms).
    pub step_budget: std::time::Duration,
    /// Playing on the worker: where it plays back (model seconds), the frame shown there and
    /// when the head last moved. It moves with the clock while what is computed lasts.
    play_head: f64,
    /// Playing on the worker for an agent's long run: the play head keeps up with what is
    /// computed instead of the clock, no further than this model time.
    pub rush: Option<f64>,
    /// The frames a rushed play head has passed over since they were last taken.
    pub rushed: Vec<(f64, Vec<f64>)>,
    shown_at: Option<f64>,
    head_clock: Option<Instant>,
    /// Playing on the worker: the play head waits for more to be computed ([`PLAY_STRETCH`]).
    pub play_waiting: bool,
    /// Playing on the worker: how far past the play head it has computed (model seconds).
    pub play_ahead: f64,
    /// Drive mode: the part being dragged, and whether the mechanism was playing before.
    pub drag: Option<(crate::drag::DriveDrag, bool)>,
    /// Let go after a drag with real springs: they move on (in Build, or paused) until they
    /// settle ([`Model::settle_springs`]).
    pub springing: bool,
    pub problems: Vec<Problem>,
    /// Island states when problems were last computed (refresh when a train binds mid-run).
    pub problem_states: Vec<kb_mech::IslandState>,
    /// Gears off their racks when problems were last computed (refresh when one rolls off or on).
    pub problem_off_racks: Vec<usize>,
    /// Springs overstretched when problems were last computed (refresh when a band goes past).
    pub problem_overstretched: usize,
    /// `!KINEBRICK` overrides in the model that could not be applied.
    pub override_warnings: Vec<String>,
    /// Low LOD triangles per mesh key, for the interference check.
    pub low: Vec<Option<Arc<LowMesh>>>,
    /// Graph part pairs the model's `CONTACT` lines name (they stop each other in the solver).
    pub contact_pairs: Vec<(u32, u32)>,
    /// The mechanism's cams have been looked for ([`Model::ensure_cams`], once the meshes are in).
    pub cams_found: bool,
    /// **Find cams** asked for: the next search looks at every candidate, not only the saved ones.
    pub find_all_cams: bool,
    /// What **Find cams** found (cam part, follower part), for the app to save as `CAM` lines.
    pub cams_to_save: Option<Vec<(u32, u32)>>,
    /// **Find range** asked for this body: measured on a worker once the collision world is in.
    range_pending: Option<kb_mech::BodyId>,
    range_job: Option<Receiver<Option<crate::range::Found>>>,
    /// What **Find range** measured, for the app to save as a `LIMIT` line.
    pub range_to_save: Option<crate::range::Found>,
    /// The ranges measured this session, kept to name what each end runs into (by moving part).
    pub ranges_found: Vec<crate::range::Found>,
    /// The joint the last drive-mode drag turned or slid, and where it was let go: what a limit
    /// set by dragging takes ([`LastDrag`]).
    pub last_drag: Option<LastDrag>,
    /// Drive mode's own undo: the mechanism before each drive ([`Model::undo_drive`]).
    pub drives: crate::drive_history::DriveHistory<Mechanism>,
    /// Driven parts lagging behind their speed while playing ([`crate::stuck`]).
    pub stuck: crate::stuck::Watch,
    /// The mechanism as the drag under way found it (a drive once it moves something).
    drive_before: Option<Mechanism>,
    /// Cams being found on a worker, and the flag that stops it (the mechanism changed).
    pub cams_job: Option<(Receiver<Vec<kb_mech::cam::Cam>>, Arc<std::sync::atomic::AtomicBool>)>,
    /// The collision world, built on first use (on a worker thread).
    pub interference: Option<Interference>,
    pub world_job: Option<Receiver<Interference>>,
    /// Parts that cut into each other where they are built (Build's overlap check), found on a
    /// worker once the collision world is ready ([`Model::overlaps`]).
    pub overlaps: Option<Arc<Vec<Overlap>>>,
    overlap_job: Option<Receiver<Vec<Overlap>>>,
    /// A sweep was asked for before the world was ready.
    pub sweep_pending: bool,
    /// Collisions found (first hit per part pair).
    pub hits: Vec<Hit>,
    /// Part pairs whose collisions the user chose to ignore (this session).
    pub ignored_hits: Vec<(u32, u32)>,
    /// Check for collisions while playing (10 times a second, on a worker thread).
    pub live_check: bool,
    /// A running check: its results, and whether it is a sweep (which replaces the hits).
    pub job: Option<(Receiver<Vec<Hit>>, bool)>,
    pub last_check: Instant,
    /// Index in `problems` of the first collision problem.
    pub hit_problems: usize,
    /// Range of every joint coordinate over the cycle, measured on a worker thread when first shown.
    pub motion: Option<crate::motion::Ranges>,
    pub motion_job: Option<Receiver<crate::motion::Ranges>>,
    /// Placement check (P4S T9): its rows, the user's choice for each, the focused row and
    /// whether the focused row is previewed after its move.
    pub snap: Option<crate::placement::Check>,
    /// What the simulation runs on, with where each item came from ([`crate::inferred`]): made
    /// with the problems, when the mechanism is.
    pub inferred: Vec<crate::inferred::Item>,
    pub snap_choice: Vec<SnapChoice>,
    pub snap_job: Option<Receiver<kb_connect::PlacementCheck>>,
    /// The model's documents and the one undo stack for every edit (fixes, connections, parts).
    pub editor: kb_editor::Editor,
    /// Counts the scene rebuilds after edits (views of the text follow it).
    pub revision: u64,
    /// What rode each chain link when connectivity was last up to date (used while it is being
    /// rebuilt, so a quick second edit still carries the fittings).
    pub riders_seen: Vec<crate::chain_riders::ChainRiders>,
    /// What rode the flexible axles when last found ([`crate::flex_riders`]).
    pub axle_riders_seen: Vec<crate::flex_riders::AxleRiders>,
    /// Shapes the next edit generates its curves along (Keep pose in Drive mode); used once.
    pub kept_shapes: kb_editor::curve::KeptShapes,
    /// Each scene instance's identity across edits (to carry selection and slots over).
    pub inst_keys: Vec<Option<kb_editor::InstKey>>,
    /// Meshes for parts an edit added, baking on a worker: (key, LOD, mesh).
    pub mesh_job: Option<Receiver<(u32, Lod, Arc<PartMesh>)>>,
    /// Connectivity being rebuilt after an edit (with its time in ms).
    pub conn_job: Option<Receiver<(ConnView, f64)>>,
    /// A ball run (P7a): while it runs, its worker moves the mechanism.
    pub balls: Option<crate::ball_run::BallRun>,
    /// *Real motors* (plan p6-dynamics): the motors' dynamics and electrics; `None` runs them at
    /// their set speed.
    pub real: Option<Tracked<crate::real_motors::RealMotors>>,
    /// How the current (or last) run was started.
    pub ball_start: BallStart,
    /// A run being prepared on a worker (bins, saved setup).
    pub ball_prep: Option<(Receiver<Result<crate::ball_run::Prepared, String>>, BallStart)>,
    /// Waiting for the user to click where to pour.
    pub pour: Option<Pour>,
    /// A note for the Balls section (a saved choice, an error).
    pub ball_note: Option<String>,
    /// The builder's ball settings, for the next ball run (the app keeps them in step).
    pub ball_physics: kb_physics::BallPhysics,
    /// An edit changed embedded MPD members (a helper's files): their meshes bake again.
    pub files_changed: bool,
    /// Build: the hanging part's body swinging on its pivot, and the loop its free end would close.
    pub swing: Option<kb_mech::BodyId>,
    pub closing: Option<crate::linkage::Closing>,
    /// The chain and tread families (`data/flex.ron`), for the helpers.
    pub flex: Option<Arc<kb_partdata::flex::FlexCatalogue>>,
    /// The path families' body pieces, baked, to bend them ([`ModelView::ensure_piece_meshes`]).
    pub piece_meshes: Option<kb_editor::curve::PieceMeshes>,
    /// The Simulate timeline (plan `sim-timeline`): read from the model with the mechanism; it
    /// sets the drivers' speeds as the mechanism runs.
    pub timeline: crate::timeline::Timeline,
    /// The battery boxes and speed regulators in the model and the motors wired to them (plan
    /// `play-controls.md` §2): read with the mechanism; their settings run the wired motors.
    pub controls: crate::controls::Controls,
    /// Poses on the way through the timeline (every [`SNAPSHOT_EVERY`] s from 0), for scrubbing;
    /// cleared when the mechanism, the timeline or the motor mode changes.
    pub snapshots: Vec<Snapshot>,
    /// The last scrub went through a linkage that binds: it was driven on a best fit (a note on
    /// the Timeline, not a problem to stop at).
    pub scrub_binds: bool,
    /// The programmable hubs (`PROGRAM` lines, [`crate::hubs`]), set up on the first step of a
    /// play, and the revision they were set up for.
    pub hubs: Option<crate::hubs::Hubs>,
    hubs_revision: Option<u64>,
    /// The slides the connections set by hand at the last build ([`Model::poll_conn`]); `None`
    /// before the first. A new one has its cams looked for: a part pushed as it slides (a step
    /// of a stepper) is a cam's follower only once it slides.
    slides_seen: Option<Vec<(u32, u32)>>,
    /// The library's colours, for what a hub's colour sensors see.
    pub colours: Arc<kb_ldraw::ColourTable>,
    /// What the hubs' programs printed and the problems setting them up, a line each (the app
    /// takes them).
    pub hub_lines: Vec<String>,
}

/// The simulation's step (s): 240 a second, as headless runs and ball runs take.
pub const STEP: f64 = 1.0 / 240.0;
/// How much of a frame playing may spend stepping.
const BUDGET: std::time::Duration = std::time::Duration::from_millis(8);
/// Playing on the worker, a model that computes slower than it runs: once the play head has
/// caught up with what is computed, it waits until it can play on this long (s) at real speed
/// before the head catches up again. One that computes as fast as it runs plays on at once.
pub const PLAY_STRETCH: f64 = 4.0;
/// Seconds between the poses kept for scrubbing.
pub const SNAPSHOT_EVERY: f64 = 0.25;

/// The mechanism (and *Real motors*) at a time on the way through the timeline.
#[derive(Debug, Clone)]
pub struct Snapshot {
    pub t: f64,
    pub mech: Mechanism,
    pub real: Option<crate::real_motors::RealMotors>,
}

/// The title of a collision problem (its focus banner offers to ignore it).
pub const COLLIDE_TITLE: &str = "Parts collide";

/// How a ball run is started.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BallStart {
    /// Balls reaching the sink go back to the input (30 in circulation).
    pub looped: bool,
    /// Pour this many balls every so many seconds into every input; `None` pours as each input
    /// says.
    pub feed: Option<crate::ball_run::Feed>,
    /// Ask where to pour even if a setup is saved.
    pub choose: bool,
    /// Balls in all, shared between the inputs (a mechanism tried with one ball first); `None`
    /// pours as the setup says.
    pub count: Option<usize>,
    /// Compute this many seconds ahead and play them back from the cache; `None` runs live.
    pub cache: Option<u32>,
}

/// A prepared run waiting for the user: first to pick where to pour (`draft` is `None`), then to
/// adjust the input and sink boxes before starting.
#[derive(Debug)]
pub struct Pour {
    pub prep: crate::ball_run::Prepared,
    pub start: BallStart,
    /// The setup being adjusted: `bins[0]` is the input box (balls drop from its top), `sinks[0]`
    /// the sink box.
    pub draft: Option<kb_physics::BallSetup>,
    /// The box the move gizmo is on: [`Pour::INPUT`] or [`Pour::SINK`].
    pub selected: usize,
}

impl Pour {
    pub const INPUT: usize = 0;
    pub const SINK: usize = 1;

    /// Bin detection found an input (Enter pours there).
    pub fn has_detected(&self) -> bool {
        self.prep.det.setup.is_some()
    }

    /// A setup is saved for the model (its lines or the sidecar).
    pub fn has_saved(&self) -> bool {
        self.prep.saved.is_some()
    }

    /// Box `which` of the draft.
    pub fn zone(&self, which: usize) -> Option<kb_physics::Zone> {
        let d = self.draft.as_ref()?;
        if which == Self::INPUT { d.bins.first().copied() } else { d.sinks.first().copied() }
    }

    /// Ball radius (LDU).
    pub fn radius(&self) -> f64 {
        self.prep.input.radius
    }
}

/// A setup made editable: an input box (around the first source, if it has none) and a sink box
/// (in line to the right of the input, if it has none), with the source on the input box.
pub fn editable(mut s: kb_physics::BallSetup, r: f64) -> kb_physics::BallSetup {
    let src =
        s.sources.first().cloned().unwrap_or(kb_physics::Source { at: [0.0, -100.0, 0.0], spread: r, rate: 1.0, count: None, batch: None });
    if s.bins.is_empty() {
        let half = (src.spread + r + 4.0).max(2.0 * r);
        s.bins.push(kb_physics::Zone {
            lo: [src.at[0] - half, src.at[1], src.at[2] - half],
            hi: [src.at[0] + half, src.at[1] + 6.0 * r, src.at[2] + half],
        });
    }
    if s.sinks.is_empty() {
        let b = s.bins[0];
        let [w, h, d] = kb_physics::standard_sink_size(&crate::balls::standard());
        let x = b.hi[0] + (b.hi[0] - b.lo[0]);
        let z = b.center()[2];
        s.sinks.push(kb_physics::Zone { lo: [x, b.hi[1] - h, z - d * 0.5], hi: [x + w, b.hi[1], z + d * 0.5] });
    }
    if s.sources.is_empty() {
        s.sources.push(src);
    }
    sync_source(&mut s, r);
    s
}

/// Puts the first source on the input box: balls drop from the middle of its top, spread over its
/// width.
pub fn sync_source(s: &mut kb_physics::BallSetup, r: f64) {
    let (Some(b), Some(src)) = (s.bins.first().copied(), s.sources.first_mut()) else { return };
    let c = b.center();
    src.at = [c[0], b.lo[1], c[2]];
    src.spread = ((b.hi[0] - b.lo[0]).min(b.hi[2] - b.lo[2]) * 0.5 - r - 4.0).max(0.0);
}

/// What the user decided for a placement proposal.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SnapChoice {
    #[default]
    Open,
    Accepted,
    /// Skipped and remembered: saving marks its lines `0 !KINEBRICK NOSNAP`.
    Skipped,
}

/// A ball's collider as a mesh: a sphere of radius `r` (LDU) around `c`, in the instance's colour,
/// with an equator and two meridians as edge lines so its rolling shows.
pub fn sphere_mesh(c: glam::DVec3, r: f64) -> PartMesh {
    use kb_mesh::{Vertex, vflags};
    const STACKS: usize = 16;
    const SLICES: usize = 24;
    let point = |i: usize, j: usize| {
        let (phi, theta) = (std::f64::consts::PI * i as f64 / STACKS as f64, std::f64::consts::TAU * j as f64 / SLICES as f64);
        glam::DVec3::new(phi.dsin() * theta.dcos(), phi.dcos(), phi.dsin() * theta.dsin())
    };
    let vertex =
        |n: glam::DVec3, flags: u32| Vertex { pos: (c + n * r).as_vec3().to_array(), normal: n.as_vec3().to_array(), color: 0, flags };
    let mut m = PartMesh::default();
    for i in 0..=STACKS {
        for j in 0..=SLICES {
            m.vertices.push(vertex(point(i, j), vflags::INHERIT_MAIN));
        }
    }
    // Counter-clockwise seen from outside (LDraw's front faces).
    for i in 0..STACKS {
        for j in 0..SLICES {
            let a = (i * (SLICES + 1) + j) as u32;
            let b = a + SLICES as u32 + 1;
            m.indices.extend([a, a + 1, b, a + 1, b + 1, b]);
        }
    }
    let mut edge = |p: glam::DVec3, q: glam::DVec3| m.edges.extend([vertex(p, vflags::INHERIT_EDGE), vertex(q, vflags::INHERIT_EDGE)]);
    for j in 0..SLICES {
        edge(point(STACKS / 2, j), point(STACKS / 2, j + 1));
    }
    for i in 0..STACKS {
        for j in [0, SLICES / 4] {
            edge(point(i, j), point(i + 1, j));
            edge(point(i, j + SLICES / 2), point(i + 1, j + SLICES / 2));
        }
    }
    let (lo, hi) = ((c - glam::DVec3::splat(r)).as_vec3(), (c + glam::DVec3::splat(r)).as_vec3());
    m.bounds_min = lo.to_array();
    m.bounds_max = hi.to_array();
    m.sphere = (c.as_vec3().to_array(), r as f32);
    m
}

/// Clean clashes first (parts apart in the model), then parts that already touch (often a
/// connection that was not recognized); each group by time.
pub fn sort_hits(hits: &mut [Hit]) {
    hits.sort_by(|a, b| a.close_at_rest.cmp(&b.close_at_rest).then(a.t.total_cmp(&b.t)));
}

/// The helper kinds the app knows (curves need the flex families to be drawn).
pub fn helper_kinds(
    flex: Option<Arc<kb_partdata::flex::FlexCatalogue>>,
    meshes: Option<kb_editor::curve::PieceMeshes>,
) -> kb_editor::helpers::Kinds {
    helper_kinds_keeping(flex, meshes, Arc::default())
}

/// The same, curves generated along their shapes in `kept` (Keep pose in Drive mode).
pub fn helper_kinds_keeping(
    flex: Option<Arc<kb_partdata::flex::FlexCatalogue>>,
    meshes: Option<kb_editor::curve::PieceMeshes>,
    kept: Arc<kb_editor::curve::KeptShapes>,
) -> kb_editor::helpers::Kinds {
    let kinds = kb_editor::helpers::Kinds::default()
        .with(kb_editor::chain::WORD, kb_editor::chain::parse)
        .with(kb_editor::band::WORD, kb_editor::band::parse)
        .with(kb_editor::string::WORD, kb_editor::string::parse)
        .with(kb_editor::shock::WORD, kb_editor::shock::parse)
        .with(kb_editor::ujoint::WORD, kb_editor::ujoint::parse);
    match flex {
        Some(cat) => kinds.with(kb_editor::curve::WORD, kb_editor::curve::parser_keeping(cat, meshes, kept)),
        None => kinds,
    }
}

/// Runs an edit, then regenerates the helpers whose anchors it moved, in the same undo entry.
/// Parts riding a chain's links (`riders`) move with the links that moved; parts riding a
/// flexible axle (`axles`) stay on it as it is laid out again.
pub fn follow(
    tx: &mut kb_editor::Tx,
    kinds: &kb_editor::helpers::Kinds,
    riders: &[crate::chain_riders::ChainRiders],
    axles: &[crate::flex_riders::AxleRiders],
    f: impl FnOnce(&mut kb_editor::Tx) -> Result<(), kb_editor::EditError>,
) -> Result<(), kb_editor::EditError> {
    let before = crate::chain_riders::link_poses(tx.doc(), riders);
    f(tx)?;
    let changes = tx.changes().clone();
    for d in 0..tx.doc().docs().len() as u32 {
        kb_editor::helpers::follow_anchors(tx, kinds, d, &changes)?;
    }
    crate::chain_riders::carry(tx, riders, &before, &changes.moved)?;
    crate::flex_riders::carry(tx, axles, &changes.moved)?;
    Ok(())
}

/// Helpers whose generated parts no longer match their stamp (edited in another tool): their
/// parts are plain parts until the helper regenerates them.
pub fn helper_warnings(doc: &kb_editor::EditDoc) -> Vec<String> {
    let mut out = Vec::new();
    for (d, document) in doc.docs().iter().enumerate() {
        for f in 0..document.files.len() as u32 {
            for b in kb_editor::helpers::blocks(doc, d as u32, f) {
                if b.intact(doc) {
                    continue;
                }
                let name = if b.word.is_empty() { "generated block".to_string() } else { format!("{} helper", b.word.to_lowercase()) };
                let id = b.id.as_ref().map(|i| format!(" {i}")).unwrap_or_default();
                let line = doc.entry((d as u32, f, b.begin)).map_or(0, |e| e.number);
                out.push(format!("The {name}{id} (line {line}) was changed outside Kinebrick Studio: its parts are plain parts now"));
            }
            for (l, what) in kb_editor::helpers::stray_markers(doc, d as u32, f) {
                let line = doc.entry((d as u32, f, l)).map_or(0, |e| e.number);
                out.push(format!(
                    "0 !KINEBRICK {what} (line {line}) has no matching line: another program may have dropped or moved lines. \
                     The parts around it are plain parts."
                ));
            }
        }
    }
    out
}

pub fn pack(c: [u8; 4]) -> u32 {
    u32::from_le_bytes(c)
}

/// Main and edge RGBA for an LDraw colour.
pub fn colours_of(lib: &Library, code: ColorCode) -> (u32, u32) {
    let t = lib.colours();
    let main = t.rgba(code).unwrap_or([255, 0, 255, 255]);
    let edge = match t.get(code).map(|d| d.edge) {
        Some(EdgeColour::Rgb([r, g, b])) => [r, g, b, 255],
        Some(EdgeColour::Code(e)) => t.rgba(ColorCode(e)).map_or([51, 51, 51, 255], |[r, g, b, _]| [r, g, b, 255]),
        None => [51, 51, 51, 255],
    };
    (pack(main), pack(edge))
}

/// A save in progress ([`ModelView::begin_save`]): where the model goes, the documents that were
/// edited, and the files with their bytes.
#[derive(Debug)]
pub struct SaveJob {
    pub to: std::path::PathBuf,
    pub edited: Vec<u32>,
    pub files: Vec<(std::path::PathBuf, Vec<u8>)>,
}

/// Every path family's pieces, baked once: its body piece to bend along a path
/// ([`kb_editor::curve::CurveHelper::meshes`]) and its end pieces, so a curve's live shape is
/// put together from them ([`kb_editor::curve::sweep`]). Our own donors are baked from their
/// lines; a member file still places those straight ([`kb_editor::curve::is_donor`]).
pub fn piece_meshes(lib: &Library, cat: &kb_partdata::flex::FlexCatalogue) -> PieceMeshes {
    let mut map = std::collections::HashMap::new();
    let settings = BakeSettings { lod: Lod::Normal, ..Default::default() };
    for p in cat.families.iter().filter_map(|f| f.path.as_ref()) {
        let (kb_partdata::flex::PathBody::Pitch { file, .. } | kb_partdata::flex::PathBody::Stretch { file, .. }) = &p.body;
        for file in std::iter::once(file).chain(p.start.iter().chain(&p.end).map(|e| &e.file)) {
            let key = file.to_ascii_lowercase();
            if map.contains_key(&key) {
                continue;
            }
            let mesh = match kb_editor::curve::donor(file) {
                Some(lines) => {
                    let text = format!("0 FILE {file}\n{}\n", lines.join("\n"));
                    let (doc, _) = kb_ldraw::parse_document(text.as_bytes());
                    doc.main().map(|f| kb_mesh::bake_file(lib, &doc, f, &settings))
                }
                None => kb_mesh::bake(lib, &kb_ldraw::PartName::new(file), &settings),
            };
            if let Some(m) = mesh
                && m.missing.is_empty()
            {
                map.insert(key, std::sync::Arc::new(m));
            }
        }
    }
    let map = std::sync::Arc::new(map);
    PieceMeshes(std::sync::Arc::new(move |f: &str| map.get(&f.to_ascii_lowercase()).cloned()))
}

impl std::fmt::Debug for Model {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Model").field("path", &self.loaded.path).field("revision", &self.revision).finish_non_exhaustive()
    }
}

/// The slides set by hand in `c`'s connections, each pair lowest part first.
fn slides_set(c: &crate::conn_view::ConnView) -> Vec<(u32, u32)> {
    c.overrides
        .joints
        .iter()
        .filter(|j| matches!(j.kind, kb_connect::ForcedJoint::Slide(_)))
        .map(|j| (j.a.min(j.b), j.a.max(j.b)))
        .collect()
}

impl Model {
    /// The mechanism or the Real motors' state was changed here since the worker's last copy
    /// was put in (or the motor model was switched): the worker's run is behind what the UI did.
    /// Playing on the worker, which computes ahead of the play head ([`crate::play_run`]):
    /// [`Model::speed`] is then how fast it computes, and the play head runs at real speed.
    pub fn computes_ahead(&self) -> bool {
        self.run.is_some()
    }

    /// Playing, the play head waiting for more to be computed: seconds ready past it, and the
    /// seconds it waits for before it plays on.
    pub fn play_wait(&self) -> Option<(f64, f64)> {
        let needed = (PLAY_STRETCH * (1.0 - self.speed).clamp(0.0, 1.0)).max(crate::play_run::FRAME_DT);
        (self.playing && self.run.is_some() && self.play_waiting).then_some((self.play_ahead.min(needed), needed))
    }

    fn changed_here(&self) -> bool {
        let real_now = self.real.is_some();
        self.mech.as_ref().is_none_or(Tracked::changed)
            || self.real.as_ref().is_some_and(Tracked::changed)
            || self.run.as_ref().is_some_and(|r| r.real != real_now)
    }

    /// Ends the worker's run. The mechanism is then as the worker left it, unless it was changed
    /// here meanwhile: then it stays as it is here (the worker's steps since its last copy, a
    /// frame's worth, are dropped).
    pub fn stop_run(&mut self) {
        let Some(run) = self.run.take() else { return };
        (self.head_clock, self.play_waiting, self.play_ahead) = (None, false, 0.0);
        let at = self.shown_at.take();
        if self.changed_here() {
            return;
        }
        // Where the window shows it: the worker has computed on past there.
        if let Some(s) = run.stop(at) {
            if std::env::var_os("KB_WORKER_LOG").is_some() {
                eprintln!("play worker: stopped at t = {:.3} s", s.mech.t);
            }
            self.mech = Some(Tracked::unchanged(s.mech));
            self.real = s.real.map(Tracked::unchanged);
            self.stuck = s.stuck;
        }
    }

    /// Playing on the worker: starts it where there is none (or the mechanism was changed here),
    /// passes on the timeline, and puts its newest copy in place. False where it cannot run (no
    /// mechanism, no thread to be had): the caller steps.
    fn play_on_worker(&mut self) -> bool {
        if self.run.is_some() && self.changed_here() {
            // `KB_WORKER_LOG`: says each time a change here starts the worker again.
            if std::env::var_os("KB_WORKER_LOG").is_some() {
                eprintln!("play worker: started again at t = {:.3} s after a change here", self.mech.as_ref().map_or(0.0, |m| m.t));
            }
            self.run = None;
        }
        if self.run.is_none() {
            let Some(m) = &mut self.mech else { return false };
            Tracked::settle(m);
            let mech = Mechanism::clone(m);
            if let Some(r) = &mut self.real {
                Tracked::settle(r);
            }
            let state =
                crate::play_run::State { mech, real: self.real.as_deref().cloned(), stuck: self.stuck.clone(), hubs: self.hubs.clone() };
            match crate::play_run::PlayRun::start(state, self.timeline.clone()) {
                Some(run) => {
                    if std::env::var_os("KB_WORKER_LOG").is_some() {
                        eprintln!("play worker: started at t = {:.3} s", self.mech.as_ref().map_or(0.0, |m| m.t));
                    }
                    self.play_head = self.mech.as_ref().map_or(0.0, |m| m.t);
                    (self.shown_at, self.head_clock, self.play_waiting, self.play_ahead) = (None, None, false, 0.0);
                    self.run = Some(run);
                    self.run_starts += 1;
                }
                None => {
                    self.worker = false;
                    return false;
                }
            }
        }
        let Some(run) = &mut self.run else { return false };
        run.set_timeline(&self.timeline);
        let newest = run.poll();
        // The play head moves with the clock while what is computed lasts; caught up, it waits
        // until it can play on for a stretch at real speed.
        let now = Instant::now();
        if let Some(c) = run.computed() {
            if let Some(until) = self.rush {
                let from = self.play_head;
                self.play_head = c.last.min(until).min(from + crate::play_run::RUSH_JUMP).max(from);
                self.rushed.extend(run.frames_between(from, self.play_head));
                self.play_waiting = false;
            } else if !self.play_waiting
                && let Some(last) = self.head_clock
            {
                self.play_head += now.duration_since(last).as_secs_f64();
            }
            self.play_head = self.play_head.max(c.first);
            if self.play_head >= c.last {
                self.play_head = c.last;
                self.play_waiting = !c.ended;
            }
            if self.play_waiting {
                // The lead that lasts a stretch while computing goes on at its speed.
                let lead = PLAY_STRETCH * (1.0 - self.speed).clamp(0.0, 1.0);
                if c.ended || c.last - self.play_head >= lead.max(crate::play_run::FRAME_DT) {
                    self.play_waiting = false;
                }
            }
            self.play_ahead = c.last - self.play_head;
            run.set_head(self.play_head);
        }
        self.head_clock = Some(now);
        let shown = run.frame_at(self.play_head);
        let at_end = run.computed().is_some_and(|c| c.ended && self.play_head >= c.last - 1e-9);
        let fresh = newest.is_some();
        if let Some(f) = newest {
            self.speed = f.speed.max(0.0);
            self.mech = Some(Tracked::unchanged(f.state.mech));
            self.real = f.state.real.map(Tracked::unchanged);
            self.stuck = f.state.stuck;
        }
        // The mechanism shows the frame at the play head (the copy is the worker's newest, which
        // is ahead of it).
        if let (Some((t, q)), Some(m)) = (shown, &mut self.mech)
            && (fresh || self.shown_at != Some(t))
            && m.q.len() == q.len()
        {
            m.q = q;
            m.t = t;
            m.update_poses();
            Tracked::settle(m);
            self.shown_at = Some(t);
        }
        // Played once through: stop at the end, once the play head has got there.
        if at_end {
            self.playing = false;
            self.stop_run();
        }
        true
    }

    pub fn new(loaded: LoadedScene) -> Self {
        let n = loaded.keys.len();
        let mut editor = kb_editor::Editor::new(kb_editor::EditDoc::new(loaded.scene.docs.clone()));
        // Ids put back on their parts when read: the file still has them wrong until saved.
        if !loaded.legacy.ids.is_empty() {
            editor.set_saved(0, Arc::from(&[][..]));
        }
        let inst_keys = kb_editor::instance_keys(&loaded.scene, editor.doc());
        Self {
            loaded,
            spheres: vec![None; n],
            ready: vec![[false; 3]; n],
            meshes_ready: [0; 3],
            lod_times: Vec::new(),
            revision: 0,
            riders_seen: Vec::new(),
            axle_riders_seen: Vec::new(),
            kept_shapes: Default::default(),
            untitled: false,
            without_loader: false,
            part_data: Default::default(),
            key_bounds: vec![None; n],
            triangles_normal: 0,
            conn: None,
            conn_count: 0,
            conn_ms: 0.0,
            mech: None,
            worker: false,
            run: None,
            run_starts: 0,
            play_cost: (0.0, 0, None),
            playing: false,
            owed: 0.0,
            speed: 1.0,
            step_budget: BUDGET,
            play_head: 0.0,
            rush: None,
            rushed: Vec::new(),
            shown_at: None,
            head_clock: None,
            play_waiting: false,
            play_ahead: 0.0,
            drag: None,
            springing: false,
            problems: Vec::new(),
            problem_states: Vec::new(),
            problem_off_racks: Vec::new(),
            problem_overstretched: 0,
            override_warnings: Vec::new(),
            low: vec![None; n],
            contact_pairs: Vec::new(),
            cams_found: false,
            find_all_cams: false,
            cams_to_save: None,
            range_pending: None,
            range_job: None,
            range_to_save: None,
            ranges_found: Vec::new(),
            last_drag: None,
            drives: Default::default(),
            stuck: Default::default(),
            drive_before: None,
            cams_job: None,
            interference: None,
            world_job: None,
            overlaps: None,
            overlap_job: None,
            sweep_pending: false,
            hits: Vec::new(),
            ignored_hits: Vec::new(),
            // On by default: cheap (0.2 ms a check on 30k parts, on a worker every 0.1 s), and
            // parts passing through each other while playing should be noticed.
            live_check: true,
            job: None,
            last_check: Instant::now(),
            hit_problems: 0,
            motion: None,
            motion_job: None,
            snap: None,
            inferred: Vec::new(),
            snap_choice: Vec::new(),
            snap_job: None,
            editor,
            inst_keys,
            mesh_job: None,
            conn_job: None,
            balls: None,
            real: None,
            ball_start: BallStart::default(),
            ball_prep: None,
            ball_physics: kb_physics::BallPhysics::default(),
            pour: None,
            ball_note: None,
            files_changed: false,
            flex: None,
            piece_meshes: None,
            timeline: crate::timeline::Timeline::default(),
            controls: crate::controls::Controls::default(),
            snapshots: Vec::new(),
            scrub_binds: false,
            hubs: None,
            hubs_revision: None,
            slides_seen: None,
            colours: Arc::default(),
            hub_lines: Vec::new(),
            swing: None,
            closing: None,
        }
    }

    /// The mechanism body of a graph part.
    pub fn body_of_part(&self, part: u32) -> Option<BodyId> {
        self.conn.as_ref()?.graph.cluster_of.get(part as usize).copied()
    }

    /// The mechanism body of a scene instance.
    pub fn body_of_instance(&self, inst: usize) -> Option<BodyId> {
        let c = self.conn.as_ref()?;
        let part = (*c.part_of.get(inst)?)?;
        Some(c.graph.cluster_of[part as usize])
    }

    /// Whether a run is being prepared (bins being looked for).
    pub fn balls_preparing(&self) -> bool {
        self.ball_prep.is_some()
    }

    /// Replaces box `which` of the draft ([`Pour::INPUT`] or [`Pour::SINK`]) and selects it.
    pub fn set_pour_zone(&mut self, which: usize, zone: kb_physics::Zone) {
        let Some(p) = &mut self.pour else { return };
        let r = p.radius();
        let Some(d) = &mut p.draft else { return };
        if which == Pour::INPUT {
            d.bins[0] = zone;
            sync_source(d, r);
        } else {
            d.sinks[0] = zone;
        }
        p.selected = which;
    }

    pub fn select_pour_zone(&mut self, which: usize) {
        if let Some(p) = &mut self.pour {
            p.selected = which;
        }
    }

    /// The model's box in model space from the parts' mesh bounds (instance positions where a
    /// mesh is not in yet). `None` for an empty model.
    pub fn model_box(&self) -> Option<(glam::DVec3, glam::DVec3)> {
        let mut lo = glam::DVec3::MAX;
        let mut hi = glam::DVec3::MIN;
        for (inst, &k) in self.loaded.scene.instances.iter().zip(&self.loaded.instance_key) {
            match self.key_bounds.get(k as usize).copied().flatten() {
                Some((a, b)) => {
                    for i in 0..8 {
                        let c = glam::DVec3::new(
                            if i & 1 == 0 { a.x } else { b.x },
                            if i & 2 == 0 { a.y } else { b.y },
                            if i & 4 == 0 { a.z } else { b.z },
                        );
                        let p = inst.xform.transform_point3(c);
                        lo = lo.min(p);
                        hi = hi.max(p);
                    }
                }
                None => {
                    lo = lo.min(inst.xform.translation);
                    hi = hi.max(inst.xform.translation);
                }
            }
        }
        (lo.x <= hi.x).then_some((lo, hi))
    }

    /// Bounding sphere of the model from instance positions and (when known) mesh spheres.
    pub fn bounds(&self) -> (Vec3, f32) {
        let mut lo = Vec3::splat(f32::MAX);
        let mut hi = Vec3::splat(f32::MIN);
        for (inst, &k) in self.loaded.scene.instances.iter().zip(&self.loaded.instance_key) {
            let m = DMat4::from(inst.xform).as_mat4();
            let (c, r) = self.spheres[k as usize].unwrap_or((Vec3::ZERO, 20.0));
            let c = m.transform_point3(c);
            lo = lo.min(c - Vec3::splat(r));
            hi = hi.max(c + Vec3::splat(r));
        }
        if lo.x > hi.x {
            return (Vec3::ZERO, 100.0);
        }
        ((lo + hi) * 0.5, (hi - lo).length() * 0.5)
    }

    /// A mechanism to run through its cycle: the current drive, or the motors if nothing is driven.
    pub fn cycle_snapshot(&self) -> Option<Mechanism> {
        let mut m = self.mech.as_deref().cloned()?;
        if m.drivers.is_empty() {
            m.run_motors();
        }
        Some(m)
    }

    /// Starts measuring the range of motion on a worker thread (once per mechanism).
    pub fn start_motion(&mut self) {
        if self.motion.is_some() || self.motion_job.is_some() {
            return;
        }
        let Some(m) = self.cycle_snapshot() else { return };
        let (tx, rx) = channel();
        std::thread::spawn(move || {
            let _ = tx.send(crate::motion::Ranges::measure(m, 360));
        });
        self.motion_job = Some(rx);
    }

    /// Measures the range of motion on this thread (headless).
    pub fn measure_motion_now(&mut self) {
        if self.motion.is_none() {
            self.motion = self.cycle_snapshot().map(|m| crate::motion::Ranges::measure(m, 360));
        }
    }

    pub fn motion_busy(&self) -> bool {
        self.motion_job.is_some()
    }

    /// Collects a finished range measurement. True when it arrived.
    pub fn poll_motion(&mut self) -> bool {
        let Some(rx) = &self.motion_job else { return false };
        let Ok(r) = rx.try_recv() else { return false };
        self.motion = Some(r);
        self.motion_job = None;
        true
    }

    /// Starts the placement check on a worker thread.
    pub fn start_snap_check(&mut self) {
        if self.snap_job.is_some() {
            return;
        }
        let Some(c) = &self.conn else { return };
        let (parts, graph) = (c.parts.clone(), c.graph.clone());
        let (tx, rx) = channel();
        std::thread::spawn(move || {
            let _ = tx.send(kb_connect::placement_check(&parts, &graph));
        });
        self.snap_job = Some(rx);
    }

    pub fn snap_busy(&self) -> bool {
        self.snap_job.is_some()
    }

    /// Accepts every open row that needs no care.
    pub fn accept_safe_snaps(&mut self) {
        let Some(c) = &self.snap else { return };
        for (choice, p) in self.snap_choice.iter_mut().zip(&c.proposals) {
            if *choice == SnapChoice::Open && !p.caution {
                *choice = SnapChoice::Accepted;
            }
        }
    }

    /// The edits the user's choices make: accepted rows move, skipped rows get `NOSNAP`.
    pub fn snap_pending(&self) -> kb_mesh::edit::PendingEdits {
        let mut pending = kb_mesh::edit::PendingEdits::default();
        let Some(c) = &self.snap else { return pending };
        let chosen = |want: SnapChoice| c.proposals.iter().zip(&self.snap_choice).filter(move |(_, ch)| **ch == want).map(|(p, _)| p);
        let accepted: Vec<&crate::placement::Proposal> = chosen(SnapChoice::Accepted).collect();
        pending.add(&crate::placement::accepted_edits(&self.loaded.scene, &accepted));
        for p in chosen(SnapChoice::Skipped) {
            pending.nosnap.extend(p.edits.iter().map(|e| e.origin));
        }
        pending
    }

    /// The edits that settle the given near misses connected for the simulation
    /// ([`ConnView::auto_connected`]) in the file: their moves, or with `apart` a `NOSNAP` mark
    /// on their lines, which keeps them unconnected.
    pub fn auto_connected_pending(&self, rows: &[usize], apart: bool) -> kb_mesh::edit::PendingEdits {
        let mut pending = kb_mesh::edit::PendingEdits::default();
        let Some(c) = &self.conn else { return pending };
        let chosen: Vec<&crate::placement::Proposal> = rows.iter().filter_map(|&k| c.auto_connected.get(k)).collect();
        if apart {
            pending.nosnap.extend(chosen.iter().flat_map(|p| p.edits.iter().map(|e| e.origin)));
        } else {
            pending.add(&crate::placement::accepted_edits(&self.loaded.scene, &chosen));
        }
        pending
    }

    /// Bounding sphere of the focused placement row's parts.
    pub fn snap_bounds(&self, row: usize) -> Option<(glam::Vec3, f32)> {
        let p = self.snap.as_ref()?.proposals.get(row)?;
        let pts: Vec<glam::DVec3> =
            p.insts().chain(p.onto.iter().copied()).map(|i| self.loaded.scene.instances[i].xform.translation).collect();
        if pts.is_empty() {
            return None;
        }
        let lo = pts.iter().fold(glam::DVec3::MAX, |a, &p| a.min(p));
        let hi = pts.iter().fold(glam::DVec3::MIN, |a, &p| a.max(p));
        Some((((lo + hi) * 0.5).as_vec3(), ((hi - lo).length() * 0.5 + 120.0) as f32))
    }

    /// The connection overrides in force (empty before connectivity is built).
    pub fn connections(&self) -> kb_connect::Overrides {
        self.conn.as_ref().map(|c| c.overrides.clone()).unwrap_or_default()
    }

    /// Documents that differ from their files (changed in memory since the model was opened or
    /// saved).
    pub fn edited(&self) -> &BTreeSet<u32> {
        self.editor.edited()
    }

    pub fn can_undo(&self) -> bool {
        self.editor.can_undo()
    }

    pub fn can_redo(&self) -> bool {
        self.editor.can_redo()
    }

    /// True when there is an edit to undo, not only hide steps.
    pub fn can_undo_edit(&self) -> bool {
        self.editor.can_undo_edit()
    }

    /// Writes the edited documents (the model to `to`, referenced files in place) and makes `to`
    /// the model's path. Returns the files written.
    pub fn save_edits(&mut self, to: &std::path::Path, in_place: bool, library: Option<&str>) -> Result<Vec<std::path::PathBuf>, String> {
        let job = self.begin_save(to, in_place, library)?;
        let written = kb_mesh::edit::write_files(&job.files);
        self.finish_save(&job, &written);
        written
    }

    /// Saving, the part on the UI thread: the files' bytes as the model is now, and the model
    /// counts as saved (edits made while the files are written count against this). The files
    /// are written elsewhere ([`kb_mesh::edit::write_files`]), then [`Self::finish_save`].
    /// `library`: the official library's release ([`kb_ldraw::Library::update`]), written into the
    /// files as [`kb_mesh::edit::for_saving`] prepares them.
    pub fn begin_save(&mut self, to: &std::path::Path, in_place: bool, library: Option<&str>) -> Result<SaveJob, String> {
        let scene = &self.loaded.scene;
        // Saved somewhere new, the main model is written even if it did not change.
        let mut which = self.editor.edited().clone();
        if self.untitled || to != self.loaded.path {
            which.insert(0);
        }
        // As written: unused ids left out, the format version where there are Kinebrick lines.
        let named = kb_mesh::edit::named_ids(scene.docs.iter().map(|d| &**d));
        let prepared: Vec<(u32, std::borrow::Cow<'_, kb_ldraw::Document>)> = which
            .iter()
            .filter_map(|&d| {
                let doc = &**scene.docs.get(d as usize)?;
                Some((d, kb_mesh::edit::for_saving(doc, &named, library).map_or(std::borrow::Cow::Borrowed(doc), std::borrow::Cow::Owned)))
            })
            .collect();
        let docs = prepared.iter().map(|(d, doc)| (*d, &**doc));
        let files = kb_mesh::edit::docs_to_write(scene, docs, to, in_place)?;
        let edited = self.editor.edited().iter().copied().collect();
        // The undo stack stays: undoing past the save makes the model edited again.
        self.editor.mark_saved();
        Ok(SaveJob { to: to.to_path_buf(), edited, files })
    }

    /// Writes the model as it is now to `to` (with the files it references that were edited),
    /// as a copy: the model keeps its own path, and what it has not saved stays unsaved.
    pub fn write_copy(&self, to: &std::path::Path) -> Result<Vec<std::path::PathBuf>, String> {
        let scene = &self.loaded.scene;
        let mut which = self.editor.edited().clone();
        which.insert(0);
        let named = kb_mesh::edit::named_ids(scene.docs.iter().map(|d| &**d));
        let prepared: Vec<(u32, std::borrow::Cow<'_, kb_ldraw::Document>)> = which
            .iter()
            .filter_map(|&d| {
                let doc = &**scene.docs.get(d as usize)?;
                Some((d, kb_mesh::edit::for_saving(doc, &named, None).map_or(std::borrow::Cow::Borrowed(doc), std::borrow::Cow::Owned)))
            })
            .collect();
        let docs = prepared.iter().map(|(d, doc)| (*d, &**doc));
        let files = kb_mesh::edit::docs_to_write(scene, docs, to, false)?;
        kb_mesh::edit::write_files(&files)
    }

    /// The files of `job` were written (or not): written, `to` is the model's path; not, the
    /// documents that were edited count as edited again (what their files hold now is unknown).
    pub fn finish_save(&mut self, job: &SaveJob, written: &Result<Vec<std::path::PathBuf>, String>) {
        if written.is_err() {
            for &d in &job.edited {
                self.editor.set_saved(d, Arc::from(&[][..]));
            }
            return;
        }
        self.loaded.path = job.to.clone();
        if let Some(p) = self.loaded.scene.paths.first_mut() {
            *p = Some(job.to.clone());
        }
        self.untitled = false;
    }

    /// Starts building connectivity on a worker ([`ModelView::poll_conn`] takes it in).
    pub fn start_conn(&mut self, lib: &Arc<Library>, cache: &Arc<kb_mesh::MeshCache>, store: &Arc<kb_partdata::PartDataStore>) {
        if self.flex.is_none() {
            self.flex = store.flex().cloned().map(Arc::new);
        }
        if self.colours.is_empty() {
            self.colours = Arc::new(lib.colours().clone());
        }
        let scene = crate::loader::conn_scene(&self.loaded.scene);
        let (lib, cache, store) = (lib.clone(), cache.clone(), store.clone());
        let (tx, rx) = channel();
        std::thread::spawn(move || {
            let t = Instant::now();
            let conn = crate::loader::build_connectivity(&lib, &cache, &store, &scene);
            let _ = tx.send((conn, t.elapsed().as_secs_f64() * 1e3));
        });
        self.conn_job = Some(rx);
    }

    /// For a view made without the loader (a new or recovered model): bakes every mesh and
    /// builds connectivity, both on workers.
    pub fn start_without_loader(&mut self, lib: &Arc<Library>, cache: &Arc<kb_mesh::MeshCache>, store: &Arc<kb_partdata::PartDataStore>) {
        self.without_loader = true;
        let keys: Vec<u32> = (0..self.loaded.keys.len() as u32).collect();
        if !keys.is_empty() {
            self.bake_new(lib, cache, keys);
        }
        self.start_conn(lib, cache, store);
    }

    /// The part data changed (saved in the connector editor): connections are found again.
    pub fn part_data_changed(&mut self, lib: &Arc<Library>, cache: &Arc<kb_mesh::MeshCache>, store: &Arc<kb_partdata::PartDataStore>) {
        self.part_data.clear();
        self.start_conn(lib, cache, store);
    }

    /// Meshes for added parts are still baking.
    pub fn meshes_pending(&self) -> bool {
        self.mesh_job.is_some()
    }

    /// Bakes meshes for new keys on a worker, every LOD; [`ModelView::poll_meshes`] takes them in.
    pub fn bake_new(&mut self, lib: &Arc<Library>, cache: &Arc<kb_mesh::MeshCache>, keys: Vec<u32>) {
        let names: Vec<MeshKey> = keys.iter().map(|&k| self.loaded.keys[k as usize].clone()).collect();
        let docs = kb_mesh::Scene { docs: self.loaded.scene.docs.clone(), ..Default::default() };
        let (lib, cache) = (lib.clone(), cache.clone());
        let (tx, rx) = channel();
        std::thread::spawn(move || {
            let cancel = std::sync::atomic::AtomicBool::new(false);
            let tx = std::sync::Mutex::new(tx);
            for lod in crate::loader::BAKE_ORDER {
                crate::loader::bake_all(&lib, &cache, &docs, &names, lod, &cancel, &|i, mesh| {
                    let _ = tx.lock().expect("sender poisoned").send((keys[i as usize], lod, mesh));
                });
            }
        });
        self.mesh_job = Some(rx);
    }

    /// Bakes the path families' body pieces once (they bend flexible parts' bodies).
    pub fn ensure_piece_meshes(&mut self, lib: &Library) {
        if self.piece_meshes.is_none()
            && let Some(cat) = self.flex.as_deref()
        {
            self.piece_meshes = Some(piece_meshes(lib, cat));
        }
    }

    /// Model-space transform of a scene instance in the current mechanism pose.
    pub fn instance_world(&self, inst: usize) -> glam::DAffine3 {
        let rest = self.loaded.scene.instances[inst].xform;
        match (self.body_of_instance(inst), &self.mech) {
            (Some(b), Some(m)) => m.poses[b as usize] * rest,
            _ => rest,
        }
    }

    /// The lines that would take the current pose: each moved part's outermost line (a whole
    /// submodel placement when everything in it moved together), with its new transform. A
    /// submodel whose parts moved apart takes the pose in its own lines when it is placed only
    /// once (and is the model's own); else it is returned with the placements that keep their
    /// pose as built. With `within` (an
    /// entered submodel placement), its parts take their lines one level below it instead, in its
    /// frame.
    pub fn pose_lines(&self, within: Option<u32>) -> (Vec<(kb_editor::At, glam::DAffine3)>, Vec<kb_editor::At>) {
        self.pose_lines_with(within, &[])
    }

    /// [`Model::pose_lines`], with instances in `own` posed on their own (moved within their body).
    pub fn pose_lines_with(
        &self,
        within: Option<u32>,
        own: &[(usize, glam::DAffine3)],
    ) -> (Vec<(kb_editor::At, glam::DAffine3)>, Vec<kb_editor::At>) {
        let scene = &self.loaded.scene;
        let poses: Vec<glam::DAffine3> = (0..scene.instances.len())
            .map(|i| match (own.iter().find(|o| o.0 == i), self.body_of_instance(i), &self.mech) {
                (Some(&(_, pose)), _, _) => pose,
                (None, Some(b), Some(m)) => m.poses[b as usize],
                _ => glam::DAffine3::IDENTITY,
            })
            .collect();
        // The entered submodel's parts take their lines in it, the rest the model's.
        let (inside, outside): (Vec<usize>, Vec<usize>) =
            (0..scene.instances.len()).partition(|&i| within.is_some() && kb_editor::ops::unit_line_in(scene, i, within).is_some());
        let mut out = Vec::new();
        let mut apart = Vec::new();
        let own_docs = self.editor.docs().len();
        let lines = PoseLines { scene, doc: self.editor.doc(), poses: &poses, own_docs };
        if !inside.is_empty() {
            lines.at(within, &inside, &mut out, &mut apart);
        }
        lines.at(None, &outside, &mut out, &mut apart);
        (out, apart)
    }

    /// The collision world once built. The first call (after every Low LOD mesh has arrived)
    /// starts building it on a worker thread; `wait` builds it here instead (headless).
    fn interference_world_with(&mut self, wait: bool) -> Option<Interference> {
        if let Some(rx) = &self.world_job
            && let Ok(ix) = rx.try_recv()
        {
            self.interference = Some(ix);
            self.world_job = None;
        }
        if self.interference.is_none() && self.world_job.is_none() {
            let c = self.conn.as_ref()?;
            if self.low.iter().any(Option::is_none) {
                return None;
            }
            let input = WorldInput::gather(&self.low, &self.loaded, c);
            if wait {
                self.interference = Some(input.build());
            } else {
                let (tx, rx) = channel();
                std::thread::spawn(move || {
                    let _ = tx.send(input.build());
                });
                self.world_job = Some(rx);
            }
        }
        self.interference.clone()
    }

    pub fn interference_world(&mut self) -> Option<Interference> {
        self.interference_world_with(false)
    }

    /// **Find range** for body `b`: how far it turns or slides each way before it runs into a
    /// part ([`crate::range`]), measured on a worker (after the collision world, if that is still
    /// being built). [`Model::poll_range`] hands it over as [`Model::range_to_save`].
    pub fn find_range(&mut self, b: kb_mech::BodyId) {
        self.range_job = None;
        self.range_to_save = None;
        self.range_pending = Some(b);
        self.poll_range();
    }

    /// True while **Find range** measures.
    pub fn finding_range(&self) -> bool {
        self.range_pending.is_some() || self.range_job.is_some()
    }

    /// Starts a **Find range** that waited for the collision world, and collects one that is done.
    pub fn poll_range(&mut self) {
        if let Some(b) = self.range_pending
            && let Some(ix) = self.interference_world()
        {
            self.range_pending = None;
            let Some(mech) = self.mech.as_deref().cloned() else { return };
            let (tx, rx) = channel();
            std::thread::spawn(move || {
                let _ = tx.send(crate::range::find(&mech, &ix, b));
            });
            self.range_job = Some(rx);
        }
        if let Some(rx) = &self.range_job {
            match rx.try_recv() {
                Ok(found) => {
                    self.range_job = None;
                    if let Some(f) = found {
                        self.ranges_found.retain(|x| x.moving != f.moving);
                        self.ranges_found.push(f.clone());
                        self.range_to_save = Some(f);
                    }
                }
                Err(std::sync::mpsc::TryRecvError::Disconnected) => self.range_job = None,
                Err(std::sync::mpsc::TryRecvError::Empty) => {}
            }
        }
    }

    /// The parts that cut into each other where they are built ([`Interference::overlaps`]):
    /// `None` until they are known. The first calls build the collision world and then look for
    /// them, each on a worker; the list is dropped when the model changes, and found again.
    pub fn overlaps(&mut self) -> Option<Arc<Vec<Overlap>>> {
        if let Some(rx) = &self.overlap_job
            && let Ok(found) = rx.try_recv()
        {
            self.overlaps = Some(Arc::new(found));
            self.overlap_job = None;
        }
        if self.overlaps.is_none() && self.overlap_job.is_none() {
            let ix = self.interference_world()?;
            let conn = self.conn.as_ref()?;
            let parts = conn.parts.clone();
            let joined: Vec<(u32, u32)> = conn.graph.joints.iter().map(|j| (j.a, j.b)).collect();
            let (tx, rx) = channel();
            std::thread::spawn(move || {
                let _ = tx.send(ix.overlaps(&parts, &joined));
            });
            self.overlap_job = Some(rx);
        }
        self.overlaps.clone()
    }

    /// [`Model::overlaps`], waiting for them (headless and tests).
    pub fn overlaps_now(&mut self) -> Option<Arc<Vec<Overlap>>> {
        let ix = self.interference_world_now()?;
        if self.overlaps.is_none() {
            self.overlap_job = None;
            let parts = self.conn.as_ref().map(|c| c.parts.as_slice()).unwrap_or_default();
            let joined: Vec<(u32, u32)> = self.conn.iter().flat_map(|c| c.graph.joints.iter().map(|j| (j.a, j.b))).collect();
            self.overlaps = Some(Arc::new(ix.overlaps(parts, &joined)));
        }
        self.overlaps.clone()
    }

    /// The collision world, waiting for it (on a worker already started, or built here). `None`
    /// while connectivity or the low meshes are not ready.
    pub fn interference_world_now(&mut self) -> Option<Interference> {
        if let Some(rx) = self.world_job.take()
            && let Ok(ix) = rx.recv()
        {
            self.interference = Some(ix);
        }
        self.interference_world_with(true)
    }

    /// Starts a sweep through the mechanism's cycle, driven by the first driver (the motors if
    /// nothing is driven). If the collision world is still being built, the sweep starts when it
    /// is ready.
    pub fn start_sweep(&mut self) {
        if self.job.is_some() {
            return;
        }
        let Some(ix) = self.interference_world() else {
            self.sweep_pending = true;
            return;
        };
        self.sweep_pending = false;
        self.ensure_cams();
        let Some(m) = &self.mech else { return };
        let mut snapshot = m.clone();
        // With something on the timeline driving, one loop of it; else the drivers' whole cycle.
        let timeline = self.timeline_drives().then(|| self.timeline.clone());
        if timeline.is_none() && snapshot.drivers.is_empty() {
            snapshot.run_motors();
        }
        let (tx, rx) = channel();
        std::thread::spawn(move || {
            let sweep = match &timeline {
                Some(tl) => ix.sweep_timeline(snapshot, tl, 0.02),
                None => ix.sweep(snapshot, 360),
            };
            let _ = tx.send(sweep.hits);
        });
        self.job = Some((rx, true));
    }

    /// True when a track on the timeline drives something (a motor or part track that is on).
    pub fn timeline_drives(&self) -> bool {
        self.timeline.tracks.iter().any(|t| t.on) || !self.timeline.wired.is_empty()
    }

    /// Number of parts in the collision world (0 before it is built).
    pub fn interference_parts(&self) -> usize {
        self.interference.as_ref().map_or(0, |i| i.world.len())
    }

    pub fn interference_busy(&self) -> bool {
        self.sweep_pending || self.job.as_ref().is_some_and(|(_, sweep)| *sweep)
    }

    /// Collects a finished check (and starts a sweep that waited for the world). True if the hits
    /// changed.
    pub fn poll_interference(&mut self) -> bool {
        // Cams found on their worker: their pairs touch by design.
        let had_cams = self.cams_job.is_some();
        self.ensure_cams();
        if had_cams && self.cams_job.is_none() {
            let before = self.hits.len();
            let hits = std::mem::take(&mut self.hits);
            self.hits = hits.into_iter().filter(|h| !self.is_ignored(h.a, h.b)).collect();
            if self.hits.len() != before {
                return true;
            }
        }
        if self.sweep_pending && self.interference_world().is_some() {
            self.start_sweep();
        }
        let Some((rx, sweep)) = &self.job else { return false };
        let Ok(mut found) = rx.try_recv() else { return false };
        let sweep = *sweep;
        self.job = None;
        found.retain(|h| !self.is_ignored(h.a, h.b));
        if sweep {
            self.hits = found;
            sort_hits(&mut self.hits);
            return true;
        }
        let before = self.hits.len();
        for h in found {
            if !self.hits.iter().any(|k| (k.a, k.b) == (h.a, h.b)) {
                self.hits.push(h);
            }
        }
        sort_hits(&mut self.hits);
        self.hits.len() != before
    }

    /// Whether collisions between parts `a` and `b` are ignored.
    /// A cam and its follower touch by design: never a collision.
    pub fn is_ignored(&self, a: u32, b: u32) -> bool {
        self.ignored_hits.iter().any(|&(x, y)| (x, y) == (a, b) || (x, y) == (b, a))
            || self
                .mech
                .as_ref()
                .zip(self.conn.as_ref())
                .is_some_and(|(m, c)| crate::cams::cam_of_parts(m, &c.graph.cluster_of, a, b).is_some())
    }

    /// Ignores collisions between parts `a` and `b` from now on (dropping those found).
    pub fn ignore_hit(&mut self, a: u32, b: u32) {
        if !self.is_ignored(a, b) {
            self.ignored_hits.push((a, b));
        }
        self.hits.retain(|h| !((h.a, h.b) == (a, b) || (h.a, h.b) == (b, a)));
    }

    /// Runs a sweep on this thread (headless).
    pub fn sweep_now(&mut self, steps: usize) -> Option<crate::interference::Sweep> {
        let ix = self.interference_world_with(true)?;
        self.ensure_cams_now();
        let mut snapshot = self.mech.as_deref().cloned()?;
        if snapshot.drivers.is_empty() {
            snapshot.run_motors();
        }
        let mut sweep = ix.sweep(snapshot, steps);
        sweep.hits.retain(|h| !self.is_ignored(h.a, h.b));
        sort_hits(&mut sweep.hits);
        self.hits = sweep.hits.clone();
        Some(sweep)
    }

    /// Checks the current pose on this thread (headless timing).
    pub fn check_now(&mut self) -> Option<Vec<Hit>> {
        let ix = self.interference_world_with(true)?;
        Some(ix.check(self.mech.as_ref()?))
    }

    /// Drive mode: grabs the part of instance `inst` under `pointer` (pixels). False when it
    /// cannot move.
    pub fn start_drag(&mut self, inst: usize, proj: &crate::drag::Projector, pointer: glam::DVec2) -> bool {
        self.end_drag();
        self.ensure_collider();
        self.ensure_cams();
        let Some(b) = self.body_of_instance(inst) else { return false };
        let (c, r) = self.spheres[self.loaded.instance_key[inst] as usize].unwrap_or((Vec3::ZERO, 20.0));
        let centre = self.instance_world(inst).transform_point3(c.as_dvec3());
        let Some(mech) = &mut self.mech else { return false };
        // A handle on a crank carries the crank round.
        let b = self.conn.as_ref().map_or(b, |c| crate::drag::handle_arm(mech, &c.parts, b));
        let before = mech.clone();
        let Some(d) = crate::drag::DriveDrag::grab(mech, b, centre, f64::from(r), proj, pointer) else { return false };
        self.drive_before = Some(before);
        self.drag = Some((d, self.playing));
        self.springing = false;
        self.playing = false;
        true
    }

    /// Drive mode: lets go, putting back the drivers and play state from before the drag.
    pub fn end_drag(&mut self) {
        if let (Some((d, playing)), Some(mech)) = (self.drag.take(), &mut self.mech) {
            self.last_drag = LastDrag::of(mech, d.body);
            d.release(mech);
            self.playing = playing;
            // Real springs it pushed push back.
            self.springing = mech.spring_physics.is_some() && !playing;
        }
        // A drag that moved something is one drive to undo.
        if let (Some(before), Some(mech)) = (self.drive_before.take(), &self.mech)
            && before.poses != mech.poses
        {
            self.drives.push(before);
        }
    }

    /// A drive made outside a drag (a scripted turn): `before` is the mechanism it started from.
    pub fn record_drive(&mut self, before: Mechanism) {
        self.drives.push(before);
    }

    /// Drive mode's undo: puts back the mechanism from before the last drive (a drag in progress
    /// is let go first). False with nothing driven to undo.
    pub fn undo_drive(&mut self) -> bool {
        self.end_drag();
        let Some(now) = self.mech.as_deref().cloned() else { return false };
        let Some(back) = self.drives.undo(now) else { return false };
        self.show_drive(back);
        true
    }

    /// Drive mode's redo: the drive last undone, again. False with nothing undone.
    pub fn redo_drive(&mut self) -> bool {
        self.end_drag();
        let Some(now) = self.mech.as_deref().cloned() else { return false };
        let Some(ahead) = self.drives.redo(now) else { return false };
        self.show_drive(ahead);
        true
    }

    fn show_drive(&mut self, mech: Mechanism) {
        self.mech = Some(mech.into());
        self.last_drag = None;
        self.springing = false;
    }

    /// While nothing plays: moves the real springs on by `dt` (motors stay off), until every part
    /// they move has settled. True while they still move.
    pub fn settle_springs(&mut self, dt: f64) -> bool {
        let Some(m) = self.mech.as_mut().filter(|_| self.springing && self.drag.is_none()) else {
            self.springing = false;
            return false;
        };
        let drivers = std::mem::take(&mut m.drivers);
        if !drivers.is_empty() {
            m.rebuild_islands();
        }
        // In short steps: a stiff spring on a light part swings fast.
        let n = (dt * 240.0).ceil().max(1.0) as usize;
        for _ in 0..n {
            m.step(dt / n as f64);
        }
        self.springing = m.islands.iter().any(|i| i.state == kb_mech::IslandState::Moving);
        if !drivers.is_empty() {
            m.drivers = drivers;
            m.rebuild_islands();
        }
        self.springing
    }

    /// True when an island got stuck (a linkage started binding, a train jammed), or a gear rolled
    /// off its rack or back on, since the last problem refresh.
    pub fn problems_stale(&self) -> bool {
        use kb_mech::IslandState::{AtLimit, Bound, Jammed};
        self.mech.as_ref().is_some_and(|m| {
            m.islands.len() == self.problem_states.len()
                && (m.islands.iter().zip(&self.problem_states).any(|(i, s)| matches!(i.state, Bound | Jammed | AtLimit) && i.state != *s)
                    || (!m.racks.is_empty() && m.off_racks() != self.problem_off_racks)
                    || m.overstretched.len() + m.rest_stopped() != self.problem_overstretched)
        })
    }

    /// Per body: does it move (or, before anything is driven, could it)?
    /// Each slip clutch: its clutch gear's graph part, and whether it is slipping now.
    pub fn clutches(&self) -> Vec<(u32, bool)> {
        let (Some(m), Some(c)) = (&self.mech, &self.conn) else { return Vec::new() };
        m.couplings
            .iter()
            .enumerate()
            .filter(|(_, k)| k.clutch)
            .filter_map(|(ci, k)| Some((c.graph.meshes.get(k.mesh)?.b.0, m.is_slipping(ci))))
            .collect()
    }

    pub fn moving_bodies(&self) -> Vec<bool> {
        let Some(m) = &self.mech else { return Vec::new() };
        let driven = !m.drivers.is_empty();
        m.bodies
            .iter()
            .enumerate()
            .map(|(b, body)| {
                if driven {
                    m.angular_velocity(b as BodyId).length() > 1e-9 || m.poses[b] != glam::DAffine3::IDENTITY
                } else {
                    // Could move: gear-train bodies, multi-part bodies on a joint, linkage bodies.
                    body.coord.is_some_and(|k| !m.islands[m.island_of[k]].couplings.is_empty() || body.parts.len() > 1 || m.in_loop[b])
                }
            })
            .collect()
    }

    /// Builds the mechanism once connectivity is known.
    pub fn build_mechanism(&mut self) {
        if let Some(c) = &self.conn {
            let mut m = Mechanism::build(&c.graph, &c.parts, None);
            self.override_warnings = c.override_warnings.clone();
            self.override_warnings.extend(crate::overrides::apply(&self.loaded.scene, c, &mut m));
            let (pairs, warnings) = crate::overrides::contacts(&self.loaded.scene, c);
            self.contact_pairs = pairs;
            self.override_warnings.extend(warnings);
            self.override_warnings.extend(helper_warnings(self.editor.doc()));
            let refs = crate::overrides::PartRefs { scene: &self.loaded.scene, part_of: &c.part_of, parts: &c.parts };
            let (timeline, warnings) = crate::timeline::read(&self.loaded.scene, &refs, &c.graph.cluster_of, &m);
            self.timeline = timeline;
            self.override_warnings.extend(warnings);
            // The controllers, and the motors wired to them: those run at their settings.
            if let Ok(d) = crate::real_motors::data() {
                let (mut controls, warnings) = crate::controls::find(&self.loaded.scene, c, &m, &d.power);
                // Settings are not saved, only kept while the model is open (they start off).
                for k in &mut controls.list {
                    if let Some(old) = self.controls.list.iter().find(|o| o.id == k.id) {
                        k.setting = k.clamp(old.setting);
                    }
                }
                self.controls = controls;
                self.override_warnings.extend(warnings);
            }
            self.timeline.wired = self.controls.wired();
            self.timeline.wired_free = self.controls.wired_free();
            // The programmable hubs (`PROGRAM` lines): their programs start when it plays.
            self.hubs = None;
            if let Some((hubs, warnings)) = crate::hubs::Hubs::new(&self.loaded.scene, c, &m, &self.loaded.path, &self.colours) {
                self.hubs = Some(hubs);
                self.override_warnings.extend(warnings);
            }
            self.hubs_revision = Some(self.revision);
            self.snapshots.clear();
            // The interference check runs while playing where the model says so.
            self.live_check = c.overrides.interference;
            self.mech = Some(m.into());
            self.cams_found = false;
            self.last_drag = None;
            self.drives.clear();
            if let Some((_, stop)) = self.cams_job.take() {
                stop.store(true, std::sync::atomic::Ordering::Relaxed);
            }
            self.motion = None;
            self.motion_job = None;
            // (A range measured on the mechanism before is for bodies that may have changed.)
            if self.range_job.take().is_some() {
                self.range_pending = None;
            }
        }
    }

    /// True once any body has left its rest pose.
    pub fn posed(&self) -> bool {
        self.mech.as_ref().is_some_and(|m| m.poses.iter().any(|p| *p != glam::DAffine3::IDENTITY))
    }

    /// Runs an edit as one undo entry; helpers whose anchors it moved regenerate in the same
    /// entry. The scene is not rebuilt here: [`Model::rescene`] does that for a change set that is
    /// not empty.
    pub fn run_edit(
        &mut self,
        lib: &Library,
        label: &str,
        f: impl FnOnce(&mut kb_editor::Tx) -> Result<(), kb_editor::EditError>,
    ) -> Result<kb_editor::ChangeSet, String> {
        self.ensure_piece_meshes(lib);
        let kept = Arc::new(std::mem::take(&mut self.kept_shapes));
        let kinds = helper_kinds_keeping(self.flex.clone(), self.piece_meshes.clone(), kept);
        let (riders, axles) = self.riders_now();
        let changes = self.editor.run(label, |tx| follow(tx, &kinds, &riders, &axles, f)).map_err(|e| e.to_string())?;
        self.files_changed |= changes.files;
        self.drives.clear();
        Ok(changes)
    }

    /// What rides the chains' links and the flexible axles before an edit: found again when
    /// connectivity is up to date, else as last found.
    fn riders_now(&mut self) -> (Vec<crate::chain_riders::ChainRiders>, Vec<crate::flex_riders::AxleRiders>) {
        if !self.conn_busy() && self.conn.is_some() {
            self.riders_seen = self.chain_riders();
            self.axle_riders_seen = self.axle_riders();
        }
        (self.riders_seen.clone(), self.axle_riders_seen.clone())
    }

    /// Like [`Model::run_edit`], but folds into the undo entry on top while it has the same `key`
    /// and is open (typing in a source view; [`kb_editor::Editor::seal`] ends it).
    pub fn run_edit_merged(
        &mut self,
        lib: &Library,
        label: &str,
        key: u64,
        f: impl FnOnce(&mut kb_editor::Tx) -> Result<(), kb_editor::EditError>,
    ) -> Result<kb_editor::ChangeSet, String> {
        self.ensure_piece_meshes(lib);
        let kept = Arc::new(std::mem::take(&mut self.kept_shapes));
        let kinds = helper_kinds_keeping(self.flex.clone(), self.piece_meshes.clone(), kept);
        let (riders, axles) = self.riders_now();
        let changes = self.editor.run_merged(label, key, |tx| follow(tx, &kinds, &riders, &axles, f)).map_err(|e| e.to_string())?;
        self.files_changed |= changes.files;
        self.drives.clear();
        Ok(changes)
    }

    /// After an edit to timeline lines only: flattens the documents again, keeping connectivity
    /// and the mechanism (the parts are where they were). False when the parts changed: rebuild
    /// with [`Model::rescene`] instead.
    pub fn refresh_docs(&mut self, lib: &Library, store: &kb_partdata::PartDataStore) -> bool {
        let scene = kb_mesh::reflatten_scene(lib, self.editor.docs().to_vec(), self.loaded.scene.paths.clone(), &|n| store.is_assembly(n));
        let same = !self.files_changed
            && scene.instances.len() == self.loaded.scene.instances.len()
            && scene
                .instances
                .iter()
                .zip(&self.loaded.scene.instances)
                .all(|(a, b)| a.mesh == b.mesh && a.color == b.color && a.xform == b.xform);
        if !same {
            return false;
        }
        self.revision += 1;
        self.inst_keys = kb_editor::instance_keys(&scene, self.editor.doc());
        self.loaded.scene = scene;
        true
    }

    /// Reads the timeline from the model again (after an undo of a timeline edit).
    pub fn reread_timeline(&mut self) {
        let (Some(c), Some(m)) = (&self.conn, &self.mech) else { return };
        let refs = crate::overrides::PartRefs { scene: &self.loaded.scene, part_of: &c.part_of, parts: &c.parts };
        let (timeline, _) = crate::timeline::read(&self.loaded.scene, &refs, &c.graph.cluster_of, m);
        self.set_timeline(timeline);
    }

    /// True when `before` and the documents now differ in no more than timeline lines.
    pub fn only_timeline_changed(&self, before: &[Arc<kb_ldraw::Document>]) -> bool {
        let now = self.editor.docs();
        if now.len() != before.len() {
            return false;
        }
        let lines = |d: &kb_ldraw::Document| -> Vec<Vec<kb_ldraw::Line>> {
            d.files
                .iter()
                .map(|f| f.lines.iter().map(|e| &e.line).filter(|l| !crate::timeline::is_timeline(l)).cloned().collect())
                .collect()
        };
        now.iter().zip(before).all(|(a, b)| Arc::ptr_eq(a, b) || (a.preamble == b.preamble && lines(a) == lines(b)))
    }

    /// Steps back the last edit (`None`: nothing to undo). Rebuild with [`Model::rescene`].
    pub fn undo_edit(&mut self) -> Option<kb_editor::ChangeSet> {
        let changes = self.editor.undo()?;
        self.files_changed |= changes.files;
        self.drives.clear();
        Some(changes)
    }

    /// Steps forward again (`None`: nothing to redo). Rebuild with [`Model::rescene`].
    pub fn redo_edit(&mut self) -> Option<kb_editor::ChangeSet> {
        let changes = self.editor.redo()?;
        self.files_changed |= changes.files;
        self.drives.clear();
        Some(changes)
    }

    /// Flattens the edited documents again (the parts at their new rest places) and drops what
    /// was built on the old scene: connectivity, the mechanism, problems, collisions, ranges and
    /// the placement check. Returns whether the instances are the same parts in the same colours
    /// as before (only their places changed), and each old instance's new index.
    pub fn rescene(&mut self, lib: &Library, store: &kb_partdata::PartDataStore) -> (bool, Vec<Option<usize>>) {
        self.revision += 1;
        let scene = kb_mesh::reflatten_scene(lib, self.editor.docs().to_vec(), self.loaded.scene.paths.clone(), &|n| store.is_assembly(n));
        let same = !self.files_changed
            && scene.instances.len() == self.loaded.scene.instances.len()
            && scene.instances.iter().zip(&self.loaded.scene.instances).all(|(a, b)| a.mesh == b.mesh && a.color == b.color);
        let keys = kb_editor::instance_keys(&scene, self.editor.doc());
        let map = kb_editor::remap(&self.inst_keys, &keys);
        self.inst_keys = keys;
        self.loaded.scene = scene;
        self.playing = false;
        // The slides set so far, for the next build to tell a new one ([`Model::poll_conn`]).
        if let Some(c) = &self.conn {
            self.slides_seen = Some(slides_set(c));
        }
        self.conn = None;
        self.mech = None;
        self.problems.clear();
        self.problem_states.clear();
        self.problem_off_racks.clear();
        self.problem_overstretched = 0;
        self.interference = None;
        self.world_job = None;
        self.overlaps = None;
        self.overlap_job = None;
        self.sweep_pending = false;
        self.hits.clear();
        self.job = None;
        self.hit_problems = 0;
        self.motion = None;
        self.motion_job = None;
        self.snap = None;
        self.snap_choice.clear();
        self.snap_job = None;
        (same, map)
    }

    /// After [`Model::rescene`] changed which parts there are: gives every instance its mesh key
    /// (a new key for a mesh not seen before) and returns the keys to bake: the new ones, every
    /// embedded member's when files changed (a helper regenerated them), and those an earlier bake
    /// had not finished (that job is replaced by [`Model::bake_new`]).
    pub fn rekey(&mut self) -> Vec<u32> {
        let mut index: std::collections::HashMap<MeshKey, u32> =
            self.loaded.keys.iter().enumerate().map(|(k, m)| (m.clone(), k as u32)).collect();
        let mut new_keys = Vec::new();
        let mut instance_key = Vec::with_capacity(self.loaded.scene.instances.len());
        for inst in &self.loaded.scene.instances {
            let k = *index.entry(inst.mesh.clone()).or_insert_with(|| {
                self.loaded.keys.push(inst.mesh.clone());
                self.spheres.push(None);
                self.key_bounds.push(None);
                self.ready.push([false; 3]);
                self.low.push(None);
                new_keys.push(self.loaded.keys.len() as u32 - 1);
                self.loaded.keys.len() as u32 - 1
            });
            instance_key.push(k);
        }
        self.loaded.instance_key = instance_key;
        if std::mem::take(&mut self.files_changed) {
            for (k, key) in self.loaded.keys.iter().enumerate() {
                if matches!(key, MeshKey::Doc { .. }) && !new_keys.contains(&(k as u32)) {
                    self.ready[k] = [false; 3];
                    new_keys.push(k as u32);
                }
            }
        }
        if self.mesh_job.is_some() {
            let unfinished: Vec<u32> = (0..self.loaded.keys.len() as u32)
                .filter(|k| !new_keys.contains(k) && self.ready[*k as usize].iter().any(|r| !r))
                .collect();
            new_keys.extend(unfinished);
        }
        new_keys
    }

    /// A mesh arrived for key `key` at `lod`: what the model keeps of it (bounds for snapping and
    /// framing, Low LOD triangles for collisions and balls, counts).
    pub fn on_mesh(&mut self, key: u32, lod: Lod, mesh: &PartMesh) {
        let k = key as usize;
        if !self.ready[k][lod as usize] {
            self.ready[k][lod as usize] = true;
            self.meshes_ready[lod as usize] += 1;
        }
        if lod == Lod::Low {
            self.low[k] = Some(Arc::new(LowMesh::from_mesh(mesh)));
        }
        if lod == Lod::Normal {
            self.spheres[k] = Some((Vec3::from(mesh.sphere.0), mesh.sphere.1));
            self.key_bounds[k] =
                Some((glam::DVec3::from(mesh.bounds_min.map(f64::from)), glam::DVec3::from(mesh.bounds_max.map(f64::from))));
            let count = self.loaded.instance_key.iter().filter(|&&x| x == key).count() as u64;
            self.triangles_normal += mesh.triangle_count() as u64 * count;
        }
    }

    /// Takes in meshes baked for parts an edit added ([`Model::on_mesh`] for each) and returns
    /// them, for a renderer to upload.
    pub fn poll_meshes(&mut self) -> Vec<(u32, Lod, Arc<PartMesh>)> {
        let Some(rx) = &self.mesh_job else { return Vec::new() };
        let mut got = Vec::new();
        let finished = loop {
            match rx.try_recv() {
                Ok(m) => got.push(m),
                Err(std::sync::mpsc::TryRecvError::Empty) => break false,
                // The worker is done (a part it could not bake stays without a mesh).
                Err(std::sync::mpsc::TryRecvError::Disconnected) => break true,
            }
        };
        for (k, lod, mesh) in &got {
            self.on_mesh(*k, *lod, mesh);
        }
        if finished {
            self.mesh_job = None;
        }
        got
    }

    /// Puts in connectivity built for the scene as it is now.
    pub fn set_conn(&mut self, conn: ConnView) {
        self.conn = Some(conn);
        self.conn_count += 1;
    }

    /// Collects rebuilt connectivity. True when it arrived (the mechanism is then built).
    pub fn poll_conn(&mut self) -> bool {
        let Some(rx) = &self.conn_job else { return false };
        let Ok((conn, ms)) = rx.try_recv() else { return false };
        self.conn_job = None;
        // Pieces the connectivity fitted (bent U-joint ends) rest where it put them.
        for &(i, x) in &conn.fitted {
            if let Some(inst) = self.loaded.scene.instances.get_mut(i as usize) {
                inst.xform = x;
            }
        }
        let slides = slides_set(&conn);
        let new_slide = self.slides_seen.as_ref().is_some_and(|seen| slides.iter().any(|s| !seen.contains(s)));
        self.slides_seen = Some(slides);
        self.set_conn(conn);
        self.conn_ms = ms;
        self.build_mechanism();
        if new_slide {
            self.find_cams();
        }
        true
    }

    /// The solver's contact stops, once the meshes are in: parts the model names in `CONTACT`
    /// lines and `COLLIDE` parts. A `COLLIDE` part that slides also gets the travel it has before
    /// it would run into another part (a drag drives it, and a stop in its way would give way).
    fn ensure_collider(&mut self) {
        // Live contacts where the model turns them on (they need gravity: what has weight stops).
        let live = self.conn.as_ref().is_some_and(|c| c.overrides.contacts_live)
            && self.mech.as_ref().and_then(|m| m.spring_physics.as_ref()).is_some_and(|p| p.gravity != glam::DVec3::ZERO);
        let teeth = self.conn.as_ref().is_some_and(|c| c.overrides.teeth);
        if (live || !self.contact_pairs.is_empty())
            && self.mech.as_ref().is_some_and(|m| m.collider.is_none())
            && self.low.iter().all(Option::is_some)
            && let Some(c) = &self.conn
        {
            // With real physics every part stops against what it runs into; else only the pairs
            // the model names.
            let mut collider = if live {
                crate::interference::collider_all(&self.low, &self.loaded, c, &self.contact_pairs)
            } else {
                crate::interference::collider_from(&self.low, &self.loaded, c, &self.contact_pairs)
            };
            if !teeth {
                collider.gears.clear();
            }
            if let Some(m) = &mut self.mech {
                crate::slide_along::set_travel(m, &collider.world, &collider.item_part, &c.overrides.collide);
                m.set_collider(Some(collider));
            }
        }
    }

    /// The hubs the model's `PROGRAM` lines set up, once per revision of the model; their output
    /// gathered into [`Model::hub_lines`] (and, with `KB_HUB_LOG`, printed).
    pub fn ensure_hubs(&mut self) {
        if self.hubs_revision != Some(self.revision) {
            self.stop_run();
            self.hubs_revision = Some(self.revision);
            self.hubs = None;
            if let (Some(conn), Some(mech)) = (&self.conn, &self.mech)
                && let Some((hubs, warnings)) = crate::hubs::Hubs::new(&self.loaded.scene, conn, mech, &self.loaded.path, &self.colours)
            {
                self.hubs = Some(hubs);
                self.override_warnings.extend(warnings);
            }
        }
        // What the hubs' sensors look through: every part, once the meshes are in.
        if let (Some(h), Some(conn)) = (&self.hubs, &self.conn)
            && h.needs_sight()
            && self.low.iter().all(Option::is_some)
        {
            h.set_sight(crate::interference::WorldInput::gather(&self.low, &self.loaded, conn).build());
        }
        if let Some(h) = &self.hubs {
            let lines = h.take_lines();
            if std::env::var_os("KB_HUB_LOG").is_some() {
                for l in &lines {
                    eprintln!("hub {l}");
                }
            }
            self.hub_lines.extend(lines);
            let extra = self.hub_lines.len().saturating_sub(500);
            self.hub_lines.drain(..extra);
        }
    }

    /// The mechanism's cams ([`crate::cams`]), once the meshes are in: found and measured once
    /// per mechanism on a worker (the mechanism runs without them until they arrive), less those
    /// the model switches off.
    pub fn ensure_cams(&mut self) {
        if let Some((rx, _)) = &self.cams_job {
            match rx.try_recv() {
                Ok(cams) => {
                    self.cams_job = None;
                    if std::mem::take(&mut self.find_all_cams) {
                        let mut pairs: Vec<(u32, u32)> = cams.iter().map(|k| k.parts).collect();
                        pairs.dedup();
                        self.cams_to_save = Some(pairs);
                    }
                    if std::env::var_os("KB_CAM_REPORT").is_some() {
                        eprintln!("cams: {} found on the worker", cams.len());
                    }
                    if let Some(m) = &mut self.mech
                        && (!cams.is_empty() || !m.cams.is_empty())
                    {
                        m.set_cams(cams);
                        self.snapshots.clear();
                    }
                }
                Err(std::sync::mpsc::TryRecvError::Disconnected) => self.cams_job = None,
                Err(std::sync::mpsc::TryRecvError::Empty) => {}
            }
            return;
        }
        if self.cams_found || self.low.iter().any(Option::is_none) {
            return;
        }
        let (Some(c), Some(m)) = (&self.conn, &self.mech) else { return };
        self.cams_found = true;
        let driven = self.timeline.part_bodies();
        // Only the cams the model saves are measured, unless **Find cams** asked for them all.
        let only = (!self.find_all_cams).then_some(&c.overrides.cams[..]);
        let Some(search) = crate::cams::Search::new(&self.low, &self.loaded, c, m, &driven, only) else {
            if std::mem::take(&mut self.find_all_cams) {
                self.cams_to_save = Some(Vec::new());
            }
            return;
        };
        let stop = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let (tx, rx) = channel();
        let flag = stop.clone();
        std::thread::spawn(move || {
            let _ = tx.send(search.run(&flag));
        });
        self.cams_job = Some((rx, stop));
    }

    /// **Find cams**: looks for every cam in the mechanism on a worker; what it finds lands in
    /// [`Model::cams_to_save`].
    pub fn find_cams(&mut self) {
        if let Some((_, stop)) = self.cams_job.take() {
            stop.store(true, std::sync::atomic::Ordering::Relaxed);
        }
        self.find_all_cams = true;
        self.cams_found = false;
        self.cams_to_save = None;
        self.ensure_cams();
    }

    /// **Find cams** is searching ([`Model::find_cams`]), its finds not in yet.
    pub fn finding_cams_all(&self) -> bool {
        self.find_all_cams
    }

    /// The cams are being measured on their worker ([`Model::ensure_cams`]): playing waits.
    pub fn finding_cams(&self) -> bool {
        // Also before the search can start: the app is still loading the low-detail shapes it
        // measures (the normal ones are in, the low ones not yet).
        let shapes_loading = self.lod_times.iter().any(|(l, _)| *l == Lod::Normal)
            && !self.lod_times.iter().any(|(l, _)| *l == Lod::Low)
            && self.low.iter().any(Option::is_none);
        let saved = self.conn.as_ref().is_some_and(|c| !c.overrides.cams.is_empty());
        // (**Find cams** runs beside the play: what it finds is saved and measured afresh.)
        (self.cams_job.is_some() && !self.find_all_cams) || (saved && !self.cams_found && self.mech.is_some() && shapes_loading)
    }

    /// Finds the cams on this thread (headless, and a sweep that must include them).
    pub fn ensure_cams_now(&mut self) {
        self.ensure_cams();
        if let Some((rx, _)) = self.cams_job.take()
            && let Ok(cams) = rx.recv()
            && let Some(m) = &mut self.mech
        {
            m.set_cams(cams);
            self.snapshots.clear();
        }
    }

    /// Connectivity is being rebuilt after an edit.
    pub fn conn_busy(&self) -> bool {
        self.conn_job.is_some()
    }

    /// Advances the mechanism `dt` seconds when playing: parts the model names in `CONTACT`
    /// lines stop each other (once their meshes are in), motors run real or ideal, and every
    /// 0.1 s the pose is checked for collisions on a worker (with `live_check`).
    ///
    /// Time passes in fixed steps of [`STEP`], whatever `dt` is (plan `sim-engine.md`, SE2b): a
    /// run is the same at any frame rate, and the same as a headless one. A frame takes as many
    /// steps as it owes and as fit in [`Model::step_budget`], always at least one. What does not fit is
    /// dropped: the model runs in slow motion ([`Model::speed`]) rather than in ever longer frames.
    pub fn step(&mut self, dt: f64) {
        let log = std::env::var_os("KB_WORKER_LOG").is_some();
        let began = Instant::now();
        self.step_inner(dt);
        if !log {
            return;
        }
        let t = self.mech.as_ref().map_or(0.0, |m| m.t);
        if self.playing {
            self.play_cost.0 += began.elapsed().as_secs_f64() * 1e3;
            self.play_cost.1 += 1;
            self.play_cost.2.get_or_insert((began, t));
        } else if let (ms, frames, Some((since, t0))) = std::mem::replace(&mut self.play_cost, (0.0, 0, None)) {
            let real = since.elapsed().as_secs_f64();
            eprintln!(
                "played {real:.1} s: {:.3} ms a frame on this thread, {:.0} frames a second, {:.2} of real time",
                ms / frames.max(1) as f64,
                frames as f64 / real,
                (t - t0) / real
            );
        }
    }

    fn step_inner(&mut self, dt: f64) {
        if !self.playing {
            self.stop_run();
            (self.owed, self.speed) = (0.0, 1.0);
            self.settle_springs(dt);
            return;
        }
        self.springing = false;
        self.ensure_collider();
        self.ensure_cams();
        self.ensure_hubs();
        // The cams are still being measured: the run waits for them rather than starting without
        // (a follower would pass through its lobe until they arrive).
        if self.finding_cams() {
            return;
        }
        // On the worker (SE2c), unless a part is being dragged (the drag drives the part itself,
        // from this thread) or a ball run poses the mechanism.
        let on_worker = self.worker && self.drag.is_none() && self.balls.is_none() && self.play_on_worker();
        if !on_worker {
            self.stop_run();
        }
        if on_worker {
            self.owed = 0.0;
        } else if let Some(m) = &mut self.mech {
            let start = Instant::now();
            self.owed += dt;
            let mut done = false;
            // (A hair under a step still counts as one: 4 × 1/240 is not quite 1/60.)
            while self.owed >= STEP - 1e-12 && (!done || start.elapsed() < self.step_budget) {
                crate::play_run::step(
                    m,
                    self.real.as_deref_mut(),
                    &mut self.stuck,
                    &self.timeline,
                    self.drag.is_none(),
                    self.hubs.as_ref(),
                );
                self.owed = (self.owed - STEP).max(0.0);
                done = true;
                // Played once through: stop at the end.
                if self.timeline.stops() && m.t >= self.timeline.length {
                    self.playing = false;
                    break;
                }
            }
            // Less than a step stays owed (the fraction left over); the rest is dropped.
            let dropped = (self.owed - STEP).max(0.0);
            self.owed -= dropped;
            if dt > 0.0 && self.playing {
                self.speed = 0.8 * self.speed + 0.2 * (1.0 - dropped / dt).clamp(0.0, 1.0);
            }
        }
        if self.live_check && self.job.is_none() && self.last_check.elapsed().as_secs_f64() >= 0.1 {
            self.last_check = Instant::now();
            if let (Some(ix), Some(m)) = (self.interference_world(), &self.mech) {
                let snapshot = m.clone();
                let (tx, rx) = channel();
                std::thread::spawn(move || {
                    let _ = tx.send(ix.check(&snapshot));
                });
                self.job = Some((rx, false));
            }
        }
    }

    /// If problem `i` is a collision: pauses with the mechanism posed where it happened. True if
    /// it was.
    pub fn pose_at_hit(&mut self, i: usize) -> bool {
        let Some(h) = i.checked_sub(self.hit_problems).and_then(|k| self.hits.get(k)).cloned() else { return false };
        let Some(m) = &mut self.mech else { return false };
        if m.q.len() != h.q.len() {
            return false;
        }
        m.q = h.q;
        m.update_poses();
        self.playing = false;
        true
    }

    /// Poses the mechanism at `t` on the timeline, as playing from 0 would (paused there): from the
    /// nearest kept pose before it, replaying the timeline in play's own steps and keeping poses on
    /// the way. Not while balls run (their worker moves the mechanism).
    ///
    /// The replay is play's: the same step, the contacts play has, and the user's own choice for
    /// linkages that bind. (Forcing them through on a best fit, as scrubbing once did, tore apart
    /// a loop that plays smoothly when another motor drives into it.)
    pub fn seek(&mut self, t: f64) {
        self.ensure_collider();
        let Some(m) = &mut self.mech else { return };
        let t = t.clamp(0.0, self.timeline.length.max(0.0));
        self.playing = false;
        match self.snapshots.iter().rev().find(|s| s.t <= t + 1e-9) {
            Some(s) => {
                **m = s.mech.clone();
                self.real = s.real.clone().map(Tracked::from);
            }
            None => {
                m.reset();
                if self.snapshots.is_empty() {
                    self.snapshots.push(Snapshot { t: 0.0, mech: m.clone(), real: self.real.as_deref().cloned() });
                }
            }
        }
        let mut binds = false;
        // Whole steps, as playing takes: the nearest step to `t`. (A last step cut short to land on
        // `t` exactly differs from play's by rounding, which a linkage can grow into a visible
        // difference a second later.)
        while m.t < t - STEP * 0.5 {
            let dt = STEP;
            let now = m.t;
            self.timeline.apply(m, self.real.as_deref_mut(), now);
            match &mut self.real {
                Some(r) => r.step(m, &[], dt),
                None => m.step(dt),
            }
            binds |= m.islands.iter().any(|i| !i.closures.is_empty() && i.loop_error > kb_mech::BINDING);
            let next = self.snapshots.last().map_or(0.0, |s| s.t) + SNAPSHOT_EVERY;
            if m.t >= next - 1e-9 && self.snapshots.last().is_some_and(|s| s.t < m.t - 1e-9) {
                self.snapshots.push(Snapshot { t: m.t, mech: m.clone(), real: self.real.as_deref().cloned() });
            }
        }
        // The pose at `t` with the timeline's speeds there (what the mechanism shows).
        let now = m.t;
        self.timeline.apply(m, self.real.as_deref_mut(), now);
        m.solve_velocities();
        binds |= m.islands.iter().any(|i| !i.closures.is_empty() && i.loop_error > kb_mech::BINDING);
        self.scrub_binds = binds;
    }

    /// Replaces the timeline (an edit): the poses kept for scrubbing go.
    pub fn set_timeline(&mut self, timeline: crate::timeline::Timeline) {
        self.timeline = timeline;
        self.snapshots.clear();
    }

    /// Puts the mechanism back at rest and stops playing.
    pub fn reset_mechanism(&mut self) {
        if let Some(m) = &mut self.mech {
            m.reset();
        }
        self.drives.clear();
        self.stuck.clear();
        self.playing = false;
        self.scrub_binds = false;
    }

    /// Recomputes the problem list (after the mechanism or its drivers change), collisions found
    /// last.
    pub fn refresh_problems(&mut self, name: &dyn Fn(u32) -> String) {
        let (Some(m), Some(c)) = (&self.mech, &self.conn) else { return };
        self.problems = crate::problems::find(m, c, name);
        crate::explain::refine_falls(&mut self.problems, &self.low, &self.loaded, c, m, name);
        self.inferred = crate::inferred::items(m, c, &self.loaded.scene, name);
        // What the file says that this build could not use.
        let file_problem = |title: &str, detail: &str| crate::problems::Problem {
            severity: crate::problems::Severity::Warning,
            title: title.into(),
            detail: detail.into(),
            culprits: Vec::new(),
            context: Vec::new(),
            fixes: Vec::new(),
            touching: Vec::new(),
            snaps: Vec::new(),
        };
        let version = self.loaded.scene.docs.first().map_or(1, |d| kb_mesh::edit::format_version(d));
        if version > kb_mesh::edit::FORMAT_VERSION {
            self.problems.push(file_problem(
                "Made with a newer Kinebrick Studio",
                &format!(
                    "The file says format {version}; this version reads {}. Lines and settings it does not know are kept when \
                     you save, but a joint, helper or other object you change is written the way this version writes it.",
                    kb_mesh::edit::FORMAT_VERSION
                ),
            ));
        }
        let legacy = &self.loaded.legacy;
        if legacy.lines > 0 {
            self.problems.push(crate::problems::Problem {
                severity: crate::problems::Severity::Info,
                ..file_problem(
                    "Saved with the old !GBCW lines",
                    &format!(
                        "{} line{} in the file use{} the prefix from before the rename to Kinebrick Studio (0 !GBCW). They were read \
                         as 0 !KINEBRICK lines, and saving writes them that way.",
                        legacy.lines,
                        if legacy.lines == 1 { "" } else { "s" },
                        if legacy.lines == 1 { "s" } else { "" }
                    ),
                )
            });
        }
        for r in &legacy.ids {
            let place = if r.file.is_empty() { String::new() } else { format!(" in {}", r.file) };
            self.problems.push(if r.moved {
                crate::problems::Problem {
                    severity: crate::problems::Severity::Info,
                    ..file_problem(
                        &format!("Put {} back on its part", r.id),
                        &format!(
                            "The line 0 !KINEBRICK ID {}{place} had ended up above another part, as happens when another LDraw \
                             program reorders the file. It is back above its {} where it was. Save to keep the fix.",
                            r.id, r.part
                        ),
                    )
                }
            } else {
                file_problem(
                    &format!("{} has no part any more", r.id),
                    &format!(
                        "The line 0 !KINEBRICK ID {}{place} stood on a {} that is not in the file now (deleted or moved by \
                         another LDraw program?). It was left out, so the joints, bands and tracks that named {} are not used.",
                        r.id, r.part, r.id
                    ),
                )
            });
        }
        for (old, new) in &legacy.renamed {
            self.problems.push(file_problem(
                &format!("Two parts had the id {old}"),
                &format!(
                    "An old 0 !GBCW ID line and a newer 0 !KINEBRICK ID line both name {old}. The newer part keeps {old}; the \
                     old one is now {new}, and the old lines that named it (joints, meshes, ground) name {new}."
                ),
            ));
        }
        for w in &self.override_warnings {
            self.problems.push(file_problem("A Kinebrick line in the file was not used", w));
        }
        self.hit_problems = self.problems.len();
        for h in &self.hits {
            let at = h.angle_deg.map_or_else(|| format!("{:.2} s", h.t), |a| format!("{a:.0}° of the driver ({:.2} s)", h.t));
            let body = |p: u32| m.bodies[c.graph.cluster_of[p as usize] as usize].parts.clone();
            let mut context = body(h.a);
            context.extend(body(h.b));
            self.problems.push(crate::problems::Problem {
                severity: crate::problems::Severity::Warning,
                title: COLLIDE_TITLE.into(),
                detail: format!(
                    "{} passes through {} at {at}. Click to see that pose.{}",
                    name(h.a),
                    name(h.b),
                    if h.close_at_rest {
                        " They already touch in the model: if they are meant to be connected (a pin in a hole, a part on studs), that connection was not recognized."
                    } else {
                        ""
                    }
                ),
                culprits: vec![h.a, h.b],
                context,
                // Touching at rest: the connection the geometry suggests between them.
                fixes: h
                    .close_at_rest
                    .then(|| crate::connect_to::propose(c, h.a, h.b))
                    .flatten()
                    .map(|(change, _, why)| crate::problems::Fix { label: format!("Connect them: {why}"), a: h.a, b: h.b, change })
                    .into_iter()
                    .collect(),
                touching: Vec::new(),
                snaps: Vec::new(),
            });
        }
        self.problem_states = m.islands.iter().map(|i| i.state).collect();
        self.problem_off_racks = m.off_racks();
        // (With the resting groups that were stopped: they are noted too.)
        self.problem_overstretched = m.overstretched.len() + m.rest_stopped();
    }

    /// Bounding sphere (model space, current pose) of a focused problem's parts.
    pub fn focus_bounds(&self, problem: usize) -> Option<(glam::Vec3, f32)> {
        let pr = self.problems.get(problem)?;
        let parts: Vec<u32> =
            pr.culprits.iter().chain(pr.culprits.is_empty().then_some(&pr.context).into_iter().flatten()).copied().collect();
        self.parts_bounds(&parts)
    }

    /// Bounding sphere (model space, current pose) of these graph parts, with room around them.
    pub fn parts_bounds(&self, parts: &[u32]) -> Option<(glam::Vec3, f32)> {
        let (conn, mech) = (self.conn.as_ref()?, self.mech.as_ref()?);
        let pts: Vec<glam::DVec3> = parts
            .iter()
            .map(|&p| {
                let body = conn.graph.cluster_of[p as usize] as usize;
                (mech.poses[body] * conn.parts[p as usize].xform).translation
            })
            .collect();
        if pts.is_empty() {
            return None;
        }
        let lo = pts.iter().fold(glam::DVec3::MAX, |a, &p| a.min(p));
        let hi = pts.iter().fold(glam::DVec3::MIN, |a, &p| a.max(p));
        Some((((lo + hi) * 0.5).as_vec3(), ((hi - lo).length() * 0.5 + 160.0) as f32))
    }

    /// Starts preparing a ball run from the current mechanism (its drivers, or the motors): a
    /// worker looks for the bins and the setup saved for the model ([`Model::ball_prep`]). Returns
    /// the ball part and its radius (LDU), for drawing; `None` when there is no mechanism.
    pub fn prepare_balls(
        &mut self,
        lib: &Library,
        cache: &kb_mesh::MeshCache,
        store: &kb_partdata::PartDataStore,
        start: BallStart,
    ) -> Option<(kb_ldraw::PartName, f64)> {
        let (input, part, radius) = self.ball_input(lib, cache, store)?;
        self.ball_prep = Some((crate::ball_run::Prepared::start(input), start));
        self.ball_note = None;
        self.playing = false;
        Some((part, radius))
    }

    /// What a ball run starts from, with the ball part and its radius (LDU); `None` when there is no
    /// mechanism.
    pub fn ball_input(
        &self,
        lib: &Library,
        cache: &kb_mesh::MeshCache,
        store: &kb_partdata::PartDataStore,
    ) -> Option<(crate::ball_run::RunInput, kb_ldraw::PartName, f64)> {
        let (Some(mech), Some(conn)) = (&self.mech, &self.conn) else { return None };
        // Each body's Low LOD triangles at rest.
        let mut meshes = vec![kb_physics::BodyMesh::default(); mech.bodies.len()];
        for (b, body) in mech.bodies.iter().enumerate() {
            let m = &mut meshes[b];
            for &p in &body.parts {
                let inst = conn.inst_of[p as usize] as usize;
                let Some(low) = &self.low[self.loaded.instance_key[inst] as usize] else { continue };
                let (pos, idx) = low.triangles();
                let xf = self.loaded.scene.instances[inst].xform;
                let base = m.vertices.len() as u32;
                m.vertices.extend(pos.iter().map(|v| xf.transform_point3(glam::DVec3::from(v.map(f64::from))).to_array()));
                m.indices.extend(idx.as_chunks::<3>().0.iter().map(|t| t.map(|i| base + i)));
            }
        }
        let (part, mass_g) = crate::balls::ball_part(store);
        let radius = crate::balls::ball_radius(lib, cache, &part);
        let mech = mech.clone();
        let model_setup = crate::balls::model_setup(&self.loaded.scene).0;
        let input = crate::ball_run::RunInput {
            mech,
            meshes,
            radius,
            mass_g,
            model_setup,
            path: self.loaded.path.clone(),
            real: self.real.as_deref().cloned(),
            level: crate::level::parse(&self.loaded.scene).0.is_some(),
            physics: self.ball_physics,
            model_key: self.files_key(),
        };
        Some((input, part, radius))
    }

    /// A hash of the model's files as they are now, edits and all (a ball run's cache key).
    fn files_key(&self) -> u64 {
        let mut k = crate::ball_cache::Key::default();
        for doc in &self.loaded.scene.docs {
            k.bytes(&kb_ldraw::write_document(doc));
        }
        k.0
    }

    /// Saves where to pour in the model's sidecar, with a note saying how it went.
    pub fn save_pour(&mut self, setup: &kb_physics::BallSetup) {
        self.ball_note = Some(match crate::balls::save_to_sidecar(&self.loaded.path, setup) {
            Ok(p) => format!(
                "Saved where to pour in {} (Choose input… changes it).",
                p.file_name().map(|f| f.to_string_lossy()).unwrap_or_default()
            ),
            Err(e) => format!("Could not save the choice: {e}"),
        });
    }

    /// Poses the mechanism as the ball run's latest frame has it.
    pub fn apply_ball_frame(&mut self) {
        let Some(f) = self.balls.as_ref().and_then(|r| r.frame.as_ref()) else { return };
        if let Some(m) = &mut self.mech
            && m.q.len() == f.q.len()
            && m.poses.len() == f.poses.len()
        {
            m.q.clone_from(&f.q);
            m.poses.clone_from(&f.poses);
            m.t = f.mech_t;
        }
    }
}

/// The joint a drive-mode drag moved, where it was let go: the body that turns or slides on it
/// (the dragged one, or the nearest above it that has a joint) and its parent, and its value
/// there (degrees turning, LDU sliding, from where it is built).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LastDrag {
    pub child: BodyId,
    pub parent: BodyId,
    pub value: f64,
    pub slide: bool,
}

impl LastDrag {
    fn of(mech: &Mechanism, mut b: BodyId) -> Option<Self> {
        loop {
            let body = &mech.bodies[b as usize];
            let parent = body.parent?;
            if let Some(k) = body.coord {
                // An arm on a pin turning in its hole: the arm's whole turn against the frame.
                if let Some((kp, kb, sign)) = mech.coaxial_with_parent(b) {
                    let grand = mech.bodies[parent as usize].parent?;
                    let value = (mech.q[kp] + f64::from(sign) * mech.q[kb]).to_degrees();
                    return Some(Self { child: b, parent: grand, value, slide: false });
                }
                let slide = body.axis.is_none();
                let value = if slide { mech.q[k] } else { mech.q[k].to_degrees() };
                return Some(Self { child: b, parent, value, slide });
            }
            b = parent;
        }
    }
}

/// [`Model::pose_lines_with`]'s walk: the instances of a level grouped by the line they edit as
/// there, each group that moved as one written on that line. A group whose parts moved apart is a
/// submodel placement: when it is the model's own and placed only once, its own lines take the
/// pose instead, one level down (a lifter built as a submodel, whose pins turn in it); else it
/// keeps its pose as built.
struct PoseLines<'a> {
    scene: &'a kb_mesh::Scene,
    doc: &'a kb_editor::EditDoc,
    poses: &'a [glam::DAffine3],
    own_docs: usize,
}

impl PoseLines<'_> {
    fn at(&self, level: Option<u32>, insts: &[usize], out: &mut Vec<(kb_editor::At, glam::DAffine3)>, apart: &mut Vec<kb_editor::At>) {
        let scene = self.scene;
        let frame = level.map_or(glam::DAffine3::IDENTITY, |p| scene.placements[p as usize].xform);
        let mut by_line: std::collections::BTreeMap<kb_editor::At, Vec<usize>> = Default::default();
        for &i in insts {
            if let Some(at) = kb_editor::ops::unit_line_in(scene, i, level) {
                by_line.entry(at).or_default().push(i);
            }
        }
        for (at, group) in by_line {
            let first = self.poses[group[0]];
            if group.iter().all(|&i| self.poses[i].abs_diff_eq(first, 1e-9)) {
                if !first.abs_diff_eq(glam::DAffine3::IDENTITY, 1e-9)
                    && let Ok(x) = kb_editor::lines::transform(self.doc, at)
                {
                    out.push((at, frame.inverse() * first * frame * x));
                }
                continue;
            }
            match kb_editor::ops::child_placement(scene, group[0], level).filter(|&q| self.once(q)) {
                Some(q) => self.at(Some(q), &group, out, apart),
                None => apart.push(at),
            }
        }
    }

    /// Whether placement `q`'s file is the model's own and placed nowhere else, so that its lines
    /// can change without moving another copy.
    fn once(&self, q: u32) -> bool {
        let file = self.scene.placements[q as usize].file;
        (file.0 as usize) < self.own_docs && self.scene.placements.iter().filter(|p| p.file == file).count() == 1
    }
}

#[cfg(test)]
mod pose_line_tests {
    use super::PoseLines;
    use glam::{DAffine3, DVec3};
    use kb_ldraw::{Library, LibraryConfig, LibraryRoot, RootKind, RootSource};
    use std::sync::Arc;

    /// A part, and a car (placed once, turned) with two copies of a wheel and a part of its own.
    const CAR: &str = "0 FILE main.ldr\r\n0 Main\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n1 16 100 0 0 0 0 1 0 1 0 -1 0 0 car.ldr\r\n0 NOFILE\r\n0 FILE car.ldr\r\n0 Car\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 wheel.ldr\r\n1 16 50 0 0 1 0 0 0 1 0 0 0 1 wheel.ldr\r\n1 4 20 0 0 1 0 0 0 1 0 0 0 1 b.dat\r\n0 NOFILE\r\n0 FILE wheel.ldr\r\n0 Wheel\r\n1 4 10 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n1 4 30 0 0 1 0 0 0 1 0 0 0 1 b.dat\r\n0 NOFILE\r\n";

    fn lib() -> (tempfile::TempDir, Library) {
        let dir = tempfile::tempdir().unwrap();
        let parts = dir.path().join("parts");
        std::fs::create_dir_all(&parts).unwrap();
        for p in ["a", "b"] {
            std::fs::write(parts.join(format!("{p}.dat")), format!("0 {p}\r\n0 !LDRAW_ORG Part\r\n3 16 0 0 0 1 0 0 0 1 0\r\n")).unwrap();
        }
        let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Dir(dir.path().into()), kind: RootKind::Official }] };
        (dir, Library::open(cfg, None).unwrap())
    }

    /// The lines `poses` (model space, by instance) write, written, and each instance's new
    /// place; and the placements kept as built.
    fn keep(l: &Library, poses: &dyn Fn(&kb_mesh::Scene, usize) -> DAffine3) -> (Vec<DVec3>, Vec<DVec3>, Vec<kb_editor::At>) {
        let doc = Arc::new(kb_ldraw::parse_document(CAR.as_bytes()).0);
        let mut ed = kb_editor::Editor::new(kb_editor::EditDoc::new(vec![doc]));
        let scene = kb_mesh::reflatten_scene(l, ed.docs().to_vec(), vec![None], &|_| false);
        let poses: Vec<DAffine3> = (0..scene.instances.len()).map(|i| poses(&scene, i)).collect();
        let want: Vec<DVec3> = (0..scene.instances.len()).map(|i| (poses[i] * scene.instances[i].xform).translation).collect();
        let (mut out, mut apart) = (Vec::new(), Vec::new());
        let all: Vec<usize> = (0..scene.instances.len()).collect();
        PoseLines { scene: &scene, doc: ed.doc(), poses: &poses, own_docs: 1 }.at(None, &all, &mut out, &mut apart);
        ed.run("Keep", |tx| {
            for &(at, x) in &out {
                let c = kb_editor::lines::set_transform(tx.doc(), at, x)?;
                tx.apply(c)?;
            }
            Ok(())
        })
        .unwrap();
        let after = kb_mesh::reflatten_scene(l, ed.docs().to_vec(), vec![None], &|_| false);
        (want, after.instances.iter().map(|i| i.xform.translation).collect(), apart)
    }

    #[test]
    fn a_submodel_placed_once_whose_parts_moved_apart_takes_the_pose_in_its_own_lines() {
        let (_d, l) = lib();
        let lift = DAffine3::from_translation(DVec3::new(0.0, -8.0, 3.0)) * DAffine3::from_rotation_y(0.3);
        // The car's first wheel moves; the rest of the car stays: the car's lines take it.
        let first_wheel = |s: &kb_mesh::Scene, i: usize| {
            let p = s.instances[i].parent;
            let wheel = p.filter(|&p| s.placements[p as usize].origin == (0, 1, 2));
            if wheel.is_some() { lift } else { DAffine3::IDENTITY }
        };
        let (want, got, apart) = keep(&l, &first_wheel);
        assert!(apart.is_empty(), "{apart:?}");
        for (w, g) in want.iter().zip(&got) {
            assert!(w.abs_diff_eq(*g, 1e-4), "every part where it was posed (lines keep 6 decimals): {want:?} {got:?}");
        }
        // One of that wheel's two parts moves: the wheel is placed twice, so it keeps its pose.
        let one_part = |s: &kb_mesh::Scene, i: usize| {
            let wheel = s.instances[i].parent.is_some_and(|p| s.placements[p as usize].origin == (0, 1, 2));
            if wheel && s.instances[i].origin == (0, 2, 2) { lift } else { DAffine3::IDENTITY }
        };
        let (_, got, apart) = keep(&l, &one_part);
        assert_eq!(apart, vec![(0, 1, 2)], "the wheel's placement in the car, kept as built");
        let (_, before, _) = keep(&l, &|_, _| DAffine3::IDENTITY);
        assert_eq!(got, before, "nothing else moved");
    }
}
