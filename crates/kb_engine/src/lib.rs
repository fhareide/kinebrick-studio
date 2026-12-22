//! The Kinebrick engine as one front end sees it: open the parts library, load or build a model,
//! edit it with undo, run its mechanism and balls at a fixed step, and read back meshes and poses.
//! A game (the puzzle game's `kb_godot` binding, in its own repo) drives the engine through this
//! crate; Studio is a power tool and uses `kb_sim` and the inner crates directly. See
//! `docs/plans/engine-split.md`.
//!
//! Everything here runs on the caller's thread: an edit rebuilds the scene, its meshes,
//! connectivity and mechanism before it returns, and [`World::step`] advances in whole 1/240 s
//! steps. Units are LDraw's: LDU, -Y up.

use glam::{DAffine3, DMat4, DVec2, DVec3};
use kb_editor::snap::{Moving, SnapOptions, SnapPart, SnapWorld};
use kb_ldraw::{ColorCode, Library, Line, PartName, format_line};
use kb_mesh::{Lod, MeshCache, MeshKey, PartMesh};
use kb_partdata::PartDataStore;
use kb_physics::{BallWorld, DT, Feeder};
use kb_sim::model::Model;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::AtomicBool;

pub use kb_physics::DT as STEP;
pub use kb_sim::level::{Level, LevelState, Rules};
pub use kb_sim::problems::Severity;

#[cfg(test)]
mod tests;

/// The parts library, part data and mesh cache, shared by every [`World`] opened from it.
#[derive(Debug, Clone)]
pub struct Engine {
    lib: Arc<Library>,
    store: Arc<PartDataStore>,
    cache: Arc<MeshCache>,
}

impl Engine {
    /// Opens the LDraw library (`library`: a folder or `complete.zip`; `None` finds the one
    /// installed on this machine), the part data and the mesh cache.
    pub fn open(library: Option<&Path>) -> Result<Self, String> {
        Self::open_in(library, None, None)
    }

    /// Like [`Engine::open`], with the folders an app gives (a game ships its own; a phone has
    /// no settings folder): the part data from `data` (a copy of Studio's `data/` folder) and the
    /// library index and baked meshes cached in `cache`. `None` finds them as Studio does.
    pub fn open_in(library: Option<&Path>, data: Option<&Path>, cache: Option<&Path>) -> Result<Self, String> {
        let cache = cache.map_or_else(kb_sim::cache_dir, Path::to_path_buf);
        let lib = kb_sim::open_library_in(library, &cache)?;
        let store = data.map_or_else(kb_sim::load_store, PartDataStore::load);
        Ok(Self::with(lib, Arc::new(store), Arc::new(MeshCache::new(Some(&cache)))))
    }

    /// An engine over a library, part data and cache the caller made (tests, a custom folder).
    pub fn with(lib: Arc<Library>, store: Arc<PartDataStore>, cache: Arc<MeshCache>) -> Self {
        Self { lib, store, cache }
    }

    pub fn library(&self) -> &Library {
        &self.lib
    }

    /// A library part's mesh (Normal LOD, part space), for a palette or a ghost before it is
    /// placed.
    pub fn part_mesh(&self, part: &str) -> Option<Arc<PartMesh>> {
        self.cache.get(&self.lib, &PartName::new(part), &kb_mesh::BakeSettings::default())
    }

    /// A library part's description (`Brick  2 x  4`).
    pub fn part_title(&self, part: &str) -> Option<String> {
        self.lib.entry(&PartName::new(part)).map(|e| e.description.to_string())
    }

    /// Loads a model or level (`.ldr`, `.mpd`).
    pub fn load(&self, path: &Path) -> Result<World, String> {
        let loaded = kb_sim::loader::load_scene(&self.lib, &self.store, path)?;
        Ok(World::new(self.clone(), loaded))
    }

    /// A model from its text; `path` is where it would live (its local files resolve next to it).
    pub fn from_text(&self, path: Option<&Path>, text: &[u8]) -> World {
        World::new(self.clone(), kb_sim::loader::scene_from_bytes(&self.lib, &self.store, path, text))
    }

    /// Builds the recording's model and runs its inputs at their steps: the same world, bit for bit
    /// in a `deterministic` build (compare [`World::state_hash`]).
    pub fn replay(&self, rec: &Recording) -> Result<World, String> {
        let mut w = self.from_text(rec.path.as_deref(), &rec.model);
        let mut inputs = rec.inputs.iter().peekable();
        for k in 0..=rec.steps {
            while let Some((_, i)) = inputs.next_if(|(at, _)| *at == k) {
                w.input(i.clone())?;
            }
            if k < rec.steps {
                w.tick();
            }
        }
        Ok(w)
    }

    /// A new, empty model.
    pub fn new_world(&self) -> World {
        let mut w = self.from_text(None, &kb_sim::loader::new_model_text());
        w.model.untitled = true;
        w
    }
}

/// A part in the model, as a renderer needs it.
#[derive(Debug, Clone)]
pub struct PartInstance {
    /// The part's file (`3001.dat`) or the model file it comes from.
    pub name: String,
    /// Index of its mesh ([`World::mesh`]); parts with the same mesh share it.
    pub mesh: u32,
    pub colour: ColorCode,
    /// Its fill colour, RGBA (magenta for a colour the library does not define).
    pub rgba: [u8; 4],
    /// Where it was built (the rest pose), model space.
    pub rest: DAffine3,
}

/// One problem with the model as built (a jammed gear train, a part that cannot turn).
#[derive(Debug, Clone)]
pub struct Problem {
    pub severity: Severity,
    pub title: String,
    pub detail: String,
    /// The parts at fault (indices into [`World::parts`]).
    pub parts: Vec<usize>,
}

/// Where a ray met a part ([`World::pick`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hit {
    /// The part (index into [`World::parts`]).
    pub part: usize,
    /// The point, model space.
    pub point: DVec3,
    /// The face's outward normal, model space (-Y is up).
    pub normal: DVec3,
    /// Distance along the ray, in lengths of its direction.
    pub distance: f64,
}

/// The game's camera, for snapping as Studio does: where model points land on screen.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Camera {
    /// Model space (LDU) to clip space, with OpenGL's depth (-1 near, 1 far), as Godot's
    /// `Projection` gives it.
    pub view_proj: DMat4,
    /// The viewport (pixels); pixel (0, 0) is its top left.
    pub size: DVec2,
    /// The camera's position, model space.
    pub eye: DVec3,
}

impl kb_editor::snap::View for Camera {
    fn screen(&self, p: DVec3) -> Option<DVec2> {
        let clip = self.view_proj * p.extend(1.0);
        if clip.w <= 1e-9 {
            return None;
        }
        let ndc = clip.truncate() / clip.w;
        Some(DVec2::new(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5) * self.size)
    }

    fn ray(&self, px: DVec2) -> (DVec3, DVec3) {
        let t = px / self.size.max(DVec2::ONE);
        let through = self.view_proj.inverse().project_point3(DVec3::new(t.x * 2.0 - 1.0, 1.0 - t.y * 2.0, 0.0));
        (self.eye, (through - self.eye).normalize_or(DVec3::NEG_Z))
    }
}

/// Where [`World::snap_placement`] puts a part.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Placement {
    pub xform: DAffine3,
    /// It connects (a pin in a hole, an axle through a gear, a stud in an anti-stud) rather than
    /// standing on the grid.
    pub snapped: bool,
    /// How many connections there are to choose from at this spot (0 on the grid); `choice` is
    /// taken modulo this.
    pub choices: usize,
}

/// Placement grid: across (LDU, one stud) and up (a plate).
const STUD: f64 = 20.0;
const GRID_UP: f64 = 8.0;
/// A stud's height and a little: hits this close under a part's top are on its studs.
const STUD_HEIGHT: f64 = 4.5;

/// What a frame shows: every part's pose and every ball.
#[derive(Debug, Clone, Default)]
pub struct Snapshot {
    /// Simulated seconds since the world was built or reset.
    pub time: f64,
    /// Each part's transform in the current pose (same order as [`World::parts`]).
    pub parts: Vec<DAffine3>,
    /// Ball centres, model space.
    pub balls: Vec<DVec3>,
    /// Per ball: it reached a sink. In a level, delivered balls stay in the goal.
    pub balls_delivered: Vec<bool>,
    pub ball_radius: f64,
    /// Balls that reached a sink, and balls lost off the model.
    pub delivered: usize,
    pub escaped: usize,
    /// In a level: where the run stands (`Running` until the balls start).
    pub level: Option<LevelState>,
}

/// Something the player does to a running world. [`World::input`] applies one; the public methods
/// ([`World::play`], [`World::drive`], …) are shorthands.
#[derive(Debug, Clone, PartialEq)]
pub enum Input {
    Play,
    Pause,
    Reset,
    /// Turn the body a part is on at this many rpm (0 lets it go).
    Drive {
        part: usize,
        rpm: f64,
    },
    MotorScale(f64),
    StartBalls,
    DropBall(DVec3),
}

/// A run since the model was last built (loaded or edited): the model's text and every input with
/// the step it came at. [`Engine::replay`] plays it back.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Recording {
    /// The main document's text, and where it lives (for its local files).
    pub model: Vec<u8>,
    pub path: Option<PathBuf>,
    pub inputs: Vec<(u64, Input)>,
    /// Steps taken.
    pub steps: u64,
}

/// Balls in a running world.
#[derive(Debug)]
struct Balls {
    world: BallWorld,
    /// The model's `BALLSOURCE`/`BALLSINK` lines, when it has them.
    feeder: Option<Feeder>,
    escaped: usize,
    /// In a level: balls the sources drop in all, the rules the model broke when the balls
    /// started, and the run's state once it is decided.
    total: Option<usize>,
    breaks: Vec<String>,
    decided: Option<LevelState>,
}

/// One model: its documents with undo, the mechanism built from it, and balls.
#[derive(Debug)]
pub struct World {
    engine: Engine,
    model: Model,
    /// Normal LOD mesh per mesh key.
    meshes: Vec<Option<Arc<PartMesh>>>,
    balls: Option<Balls>,
    /// Simulated time, and time asked for that is shorter than a step.
    time: f64,
    pending: f64,
    rec: Recording,
    /// Snapping: the fixed connectors (built after each edit), the part being placed and its
    /// connectors.
    snap_world: Option<SnapWorld>,
    snap_moving: Option<(String, Moving)>,
    /// The model's level (its `LEVEL` lines), and messages for level lines that could not be read.
    level: Option<Level>,
    level_warnings: Vec<String>,
}

impl World {
    fn new(engine: Engine, loaded: kb_sim::loader::LoadedScene) -> Self {
        let mut model = Model::new(loaded);
        model.live_check = false;
        let mut w = Self {
            engine,
            model,
            meshes: Vec::new(),
            balls: None,
            time: 0.0,
            pending: 0.0,
            rec: Recording::default(),
            snap_world: None,
            snap_moving: None,
            level: None,
            level_warnings: Vec::new(),
        };
        let keys = (0..w.model.loaded.keys.len() as u32).collect();
        w.bake(keys);
        w.connect();
        w
    }

    /// Bakes `keys` at Normal (for drawing and snapping) and Low (for balls and collisions).
    fn bake(&mut self, keys: Vec<u32>) {
        let e = &self.engine;
        let names: Vec<MeshKey> = keys.iter().map(|&k| self.model.loaded.keys[k as usize].clone()).collect();
        self.meshes.resize(self.model.loaded.keys.len(), None);
        for lod in [Lod::Normal, Lod::Low] {
            let got = std::sync::Mutex::new(Vec::new());
            kb_sim::loader::bake_all(&e.lib, &e.cache, &self.model.loaded.scene, &names, lod, &AtomicBool::new(false), &|i, m| {
                got.lock().expect("poisoned").push((keys[i as usize], m));
            });
            for (k, m) in got.into_inner().expect("poisoned") {
                self.model.on_mesh(k, lod, &m);
                if lod == Lod::Normal {
                    self.meshes[k as usize] = Some(m);
                }
            }
        }
    }

    /// Builds connectivity and the mechanism for the current scene.
    fn connect(&mut self) {
        let e = &self.engine;
        let conn = kb_sim::loader::build_connectivity(&e.lib, &e.cache, &e.store, &self.model.loaded.scene);
        // Pieces the connectivity fitted (bent U-joint ends) rest where it put them.
        for &(i, x) in &conn.fitted {
            if let Some(inst) = self.model.loaded.scene.instances.get_mut(i as usize) {
                inst.xform = x;
            }
        }
        self.model.conn = Some(conn);
        self.model.build_mechanism();
        // The cams now, on this thread: a run never starts without them.
        self.model.ensure_cams_now();
        self.snap_world = None;
        (self.level, self.level_warnings) = kb_sim::level::parse(&self.model.loaded.scene);
        self.balls = None;
        self.time = 0.0;
        self.pending = 0.0;
        let path = &self.model.loaded.path;
        self.rec = Recording {
            model: self.text(),
            path: (path.as_os_str() != kb_sim::loader::UNTITLED).then(|| path.clone()),
            ..Default::default()
        };
    }

    /// After an edit, undo or redo: the scene, new meshes, connectivity and mechanism again.
    fn rebuild(&mut self) {
        let e = self.engine.clone();
        self.model.rescene(&e.lib, &e.store);
        let keys = self.model.rekey();
        self.bake(keys);
        self.connect();
    }

    // ---- Parts and meshes ----

    /// Every part in the model. Indices change when parts are added or removed.
    pub fn parts(&self) -> Vec<PartInstance> {
        let l = &self.model.loaded;
        l.scene
            .instances
            .iter()
            .zip(&l.instance_key)
            .map(|(inst, &mesh)| PartInstance {
                name: match &inst.mesh {
                    MeshKey::Library(n) => n.as_str().to_string(),
                    MeshKey::Doc { doc, file } => {
                        l.scene.doc_file(*doc, *file).and_then(|(_, f)| f.name.as_ref()).map(|n| n.as_str().to_string()).unwrap_or_default()
                    }
                },
                mesh,
                colour: inst.color,
                rgba: self.engine.lib.colours().rgba(inst.color).unwrap_or([255, 0, 255, 255]),
                rest: inst.xform,
            })
            .collect()
    }

    /// Number of meshes ([`PartInstance::mesh`] is below it).
    pub fn mesh_count(&self) -> usize {
        self.meshes.len()
    }

    /// A mesh to upload once (model LDU, in the part's own frame); `None` if it could not be
    /// baked (a part missing from the library).
    pub fn mesh(&self, key: u32) -> Option<&Arc<PartMesh>> {
        self.meshes.get(key as usize)?.as_ref()
    }

    // ---- Building ----

    /// Adds a library part at `xform` (model space) to the main model as one undo step. Returns
    /// its index.
    pub fn add_part(&mut self, part: &str, colour: ColorCode, xform: DAffine3) -> Result<usize, String> {
        let name = PartName::new(part);
        if self.engine.lib.entry(&name).is_none() {
            return Err(format!("{part} is not in the parts library"));
        }
        if let Some(l) = &self.level
            && let Some(why) = {
                let scene = &self.model.loaded.scene;
                let this = l.player_counts(scene).into_iter().find(|(p, _)| p.eq_ignore_ascii_case(part)).map_or(0, |c| c.1);
                l.refuse_part(part, l.player_parts(scene).len(), this)
            }
        {
            return Err(why);
        }
        let line = format_line(&Line::Ref { color: colour, xform, file: name });
        let end = self.model.editor.doc().end_of(0, 0).ok_or("the model has no main file")?;
        let lib = self.engine.lib.clone();
        self.model.run_edit(&lib, "Add part", |tx| tx.insert((0, 0, end), [line]))?;
        self.rebuild();
        let at = (0, 0, end);
        self.model.loaded.scene.instances.iter().rposition(|i| i.origin == at).ok_or_else(|| format!("{part} was not added"))
    }

    /// Moves part `part` (with the submodel it is placed in, if any) so it sits at `xform`.
    pub fn move_part(&mut self, part: usize, xform: DAffine3) -> Result<(), String> {
        let scene = &self.model.loaded.scene;
        let rest = scene.instances.get(part).ok_or("no such part")?.xform;
        self.check_unlocked(part)?;
        let at = kb_editor::ops::unit_line(scene, part);
        if at.0 != 0 || at.1 != 0 {
            return Err("only parts of the main model can be moved".into());
        }
        let line = kb_editor::lines::transform(self.model.editor.doc(), at).map_err(|e| e.to_string())?;
        let moved = xform * rest.inverse() * line;
        let lib = self.engine.lib.clone();
        self.model.run_edit(&lib, "Move part", |tx| {
            let cmd = kb_editor::lines::set_transform(tx.doc(), at, moved)?;
            tx.apply(cmd)
        })?;
        self.rebuild();
        Ok(())
    }

    /// Removes part `part` (with the submodel placement it belongs to).
    pub fn remove_part(&mut self, part: usize) -> Result<(), String> {
        if part >= self.model.loaded.scene.instances.len() {
            return Err("no such part".into());
        }
        self.check_unlocked(part)?;
        let lines = kb_editor::ops::unit_lines(&self.model.loaded.scene, [part]);
        let lib = self.engine.lib.clone();
        self.model.run_edit(&lib, "Remove part", |tx| kb_editor::ops::delete(tx, &lines))?;
        self.rebuild();
        Ok(())
    }

    fn check_unlocked(&self, part: usize) -> Result<(), String> {
        match &self.level {
            Some(l) if l.is_locked(&self.model.loaded.scene, part) => Err("that part is part of the level and cannot be changed".into()),
            _ => Ok(()),
        }
    }

    /// Steps back the last edit. False when there is nothing to undo.
    pub fn undo(&mut self) -> bool {
        let done = self.model.undo_edit().is_some();
        if done {
            self.rebuild();
        }
        done
    }

    pub fn redo(&mut self) -> bool {
        let done = self.model.redo_edit().is_some();
        if done {
            self.rebuild();
        }
        done
    }

    pub fn can_undo(&self) -> bool {
        self.model.can_undo()
    }

    pub fn can_redo(&self) -> bool {
        self.model.can_redo()
    }

    /// Writes the model to `to` (with its edited submodel files beside it). Returns the files
    /// written.
    pub fn save(&mut self, to: &Path) -> Result<Vec<std::path::PathBuf>, String> {
        let written = self.model.save_edits(to, false, self.engine.lib.update().as_deref())?;
        self.model.untitled = false;
        Ok(written)
    }

    /// The model's text as it is now (the main document).
    pub fn text(&self) -> Vec<u8> {
        kb_ldraw::write_document(&self.model.editor.docs()[0])
    }

    // ---- Running ----

    /// Applies one input and records it (when it succeeds).
    pub fn input(&mut self, input: Input) -> Result<(), String> {
        self.apply(&input)?;
        self.rec.inputs.push((self.rec.steps, input));
        Ok(())
    }

    fn apply(&mut self, input: &Input) -> Result<(), String> {
        match *input {
            Input::Play => {
                if let Some(m) = &mut self.model.mech {
                    m.run_motors();
                }
                self.model.playing = true;
            }
            Input::Pause => self.model.playing = false,
            Input::Reset => {
                self.model.reset_mechanism();
                self.balls = None;
                self.time = 0.0;
                self.pending = 0.0;
            }
            Input::Drive { part, rpm } => {
                let body = self.model.body_of_instance(part).ok_or("that part is not in the mechanism")?;
                let m = self.model.mech.as_mut().ok_or("the model has no mechanism")?;
                if rpm == 0.0 {
                    m.remove_driver(body);
                } else if !m.set_driver(body, rpm * std::f64::consts::TAU / 60.0) {
                    return Err("that part cannot turn".into());
                }
            }
            Input::MotorScale(scale) => {
                if let Some(m) = &mut self.model.mech {
                    m.set_motor_scale(scale);
                }
            }
            Input::StartBalls => self.make_balls()?,
            Input::DropBall(at) => {
                if self.balls.is_none() {
                    self.make_balls()?;
                }
                if let Some(b) = &mut self.balls {
                    b.world.drop_ball(at.to_array());
                }
            }
        }
        Ok(())
    }

    /// Starts the motors and any [`World::drive`]n parts turning.
    pub fn play(&mut self) {
        let _ = self.input(Input::Play);
    }

    pub fn pause(&mut self) {
        let _ = self.input(Input::Pause);
    }

    pub fn playing(&self) -> bool {
        self.model.playing
    }

    /// Turns the body part `part` is on at `rpm` (a hand crank, a player's input); 0 lets it go.
    pub fn drive(&mut self, part: usize, rpm: f64) -> Result<(), String> {
        self.input(Input::Drive { part, rpm })
    }

    /// The motors' speed and direction (1: as built, -1: reversed, 0: stopped).
    pub fn set_motor_scale(&mut self, scale: f64) {
        let _ = self.input(Input::MotorScale(scale));
    }

    /// Puts the mechanism back at rest, removes the balls and sets the clock to 0.
    pub fn reset(&mut self) {
        let _ = self.input(Input::Reset);
    }

    /// Advances `dt` seconds in whole steps of [`STEP`] (the rest carries over to the next call).
    /// Returns the number of steps taken.
    pub fn step(&mut self, dt: f64) -> usize {
        self.pending += dt;
        let mut n = 0;
        while self.pending >= DT * (1.0 - 1e-9) {
            self.pending -= DT;
            self.tick();
            n += 1;
        }
        n
    }

    fn tick(&mut self) {
        self.model.step(DT);
        if let (Some(b), Some(m)) = (&mut self.balls, &mut self.model.mech) {
            let report = b.world.step(&kb_sim::balls::poses(m));
            // The balls push on parts with weight next step.
            m.ext_forces = kb_sim::balls::forces(&report.loads);
            b.escaped += report.escaped.len();
            if let Some(f) = &mut b.feeder {
                f.after_step(&mut b.world, &report);
                if let Some(l) = &self.level
                    && b.decided.is_none()
                {
                    let state = l.judge(b.world.time, &f.meters, b.total, &b.breaks);
                    b.decided = (state != LevelState::Running).then_some(state);
                }
            }
        }
        self.time += DT;
        self.rec.steps += 1;
    }

    /// Makes the ball world from the model as built (its moving parts follow the mechanism), with
    /// a table under the model. The model's `BALLSOURCE` lines then pour balls; [`World::drop_ball`]
    /// adds more. Replaces any balls already running.
    pub fn start_balls(&mut self) -> Result<(), String> {
        self.input(Input::StartBalls)
    }

    /// Drops a ball at `at` (model space), making the ball world first if there is none.
    pub fn drop_ball(&mut self, at: DVec3) -> Result<(), String> {
        self.input(Input::DropBall(at))
    }

    fn make_balls(&mut self) -> Result<(), String> {
        let e = &self.engine;
        let (Some(mech), Some(conn)) = (&self.model.mech, &self.model.conn) else { return Err("the model has no mechanism".into()) };
        let meshes = kb_sim::balls::body_meshes(&e.lib, &e.cache, &self.model.loaded.scene, conn, mech);
        let mut world = kb_sim::balls::world(&e.lib, &e.cache, &e.store, &meshes, mech);
        let bottom = meshes.iter().flat_map(|m| &m.vertices).fold(f64::MIN, |a, p| a.max(p[1]));
        if bottom > f64::MIN {
            world.add_table(bottom);
        }
        let feeder = kb_sim::balls::model_setup(&self.model.loaded.scene).0.map(|s| {
            let mut f = Feeder::new(s, false);
            f.keep_delivered = self.level.is_some();
            f
        });
        let total = feeder.as_ref().and_then(|f| kb_sim::level::total_balls(&f.setup));
        let breaks = self.rule_breaks();
        self.balls = Some(Balls { world, feeder, escaped: 0, total, breaks, decided: None });
        Ok(())
    }

    /// The run so far, to replay ([`Engine::replay`]) or save.
    pub fn recording(&self) -> &Recording {
        &self.rec
    }

    /// A hash of the simulation's state (clock, mechanism, balls): equal hashes mean the same
    /// bits. In a `deterministic` build a run hashes the same on every platform.
    pub fn state_hash(&self) -> u64 {
        let mut h = kb_math::det::StateHash::default();
        h.u64(self.rec.steps);
        h.f64(self.time);
        if let Some(m) = &self.model.mech {
            h.f64(m.t);
            h.f64s(&m.q);
            h.f64s(&m.qd);
            for p in &m.poses {
                h.affine(p);
            }
        }
        if let Some(b) = &self.balls {
            h.u64(b.escaped as u64);
            h.u64(b.feeder.as_ref().map_or(0, |f| f.meters.delivered_total()) as u64);
            // Only a decided level run adds to the hash, so other runs keep their golden hashes.
            match &b.decided {
                Some(LevelState::Solved { at }) => h.f64(*at),
                Some(LevelState::Failed(why)) => why.bytes().for_each(|c| h.u64(u64::from(c))),
                _ => {}
            }
            for (r, t) in b.world.ball_poses() {
                h.f64s(&r.concat());
                h.f64s(&t);
            }
        }
        h.finish()
    }

    /// The current frame: part poses and balls.
    pub fn snapshot(&self) -> Snapshot {
        let n = self.model.loaded.scene.instances.len();
        let mut s = Snapshot { time: self.time, parts: (0..n).map(|i| self.model.instance_world(i)).collect(), ..Default::default() };
        if let Some(b) = &self.balls {
            s.balls = b.world.ball_positions().map(DVec3::from).collect();
            s.balls_delivered = b.world.balls.iter().map(|ball| b.feeder.as_ref().is_some_and(|f| f.is_delivered(ball.handle))).collect();
            s.ball_radius = b.world.ball_radius_ldu();
            s.escaped = b.escaped;
            s.delivered = b.feeder.as_ref().map_or(0, |f| f.meters.delivered_total());
        }
        s.level = self.level_state();
        s
    }

    // ---- Levels ----

    /// The model's level, if its main file has a `LEVEL` line.
    pub fn level(&self) -> Option<&Level> {
        self.level.as_ref()
    }

    /// Level lines that could not be read.
    pub fn level_warnings(&self) -> &[String] {
        &self.level_warnings
    }

    /// The first part a ray meets (model space): its triangles, in its current pose.
    pub fn pick(&self, origin: DVec3, dir: DVec3) -> Option<Hit> {
        let mut best: Option<Hit> = None;
        for (i, p) in self.parts().iter().enumerate() {
            let Some(mesh) = self.mesh(p.mesh) else { continue };
            let pose = self.model.instance_world(i);
            let inv = pose.inverse();
            let (o, d) = (inv.transform_point3(origin), inv.transform_vector3(dir));
            let (lo, hi) = bounds(mesh);
            // Its box first: most parts are nowhere near the ray.
            match slab(o, d, lo, hi) {
                Some((t, _)) if best.is_none_or(|b| t < b.distance) => {}
                _ => continue,
            }
            let v = |k: u32| DVec3::from(mesh.vertices[k as usize].pos.map(f64::from));
            for t in mesh.indices.as_chunks::<3>().0 {
                let (a, b, c) = (v(t[0]), v(t[1]), v(t[2]));
                let Some(dist) = ray_triangle(o, d, a, b, c) else { continue };
                if best.is_some_and(|h| h.distance <= dist) {
                    continue;
                }
                // The face's normal, turned to face the ray.
                let mut n = (b - a).cross(c - a).normalize_or_zero();
                if n.dot(d) > 0.0 {
                    n = -n;
                }
                best = Some(Hit { part: i, point: origin + dir * dist, normal: (pose.matrix3 * n).normalize_or_zero(), distance: dist });
            }
        }
        best
    }

    /// A part's box: its pose and its mesh's bounds (part space), for drawing an outline.
    pub fn part_box(&self, part: usize) -> Option<(DAffine3, DVec3, DVec3)> {
        let mesh = self.mesh(self.parts().get(part)?.mesh)?;
        let (lo, hi) = bounds(mesh);
        Some((self.model.instance_world(part), lo, hi))
    }

    /// Where library part `part`, turned `quarter_turns` about the vertical, goes when placed at
    /// `hit`, moved in whole studs so its studs sit on the stud grid of the part it meets, as near
    /// the hit as that allows:
    ///
    /// - on a face that looks up, or on the studs: standing on it, on the next plate line under
    ///   the hit;
    /// - on a side: beside the part, touching that side and standing on what the part stands on.
    ///
    /// `None` on a bottom face, or for a part the library does not have.
    pub fn placement(&self, part: &str, hit: &Hit, quarter_turns: i32) -> Option<DAffine3> {
        let turn = quarter_turn(quarter_turns);
        let mesh = self.engine.part_mesh(part)?;
        let (min, max) = turned_bounds(&mesh, turn);
        let mid = (min + max) * 0.5;
        // The surface under studs: the next plate line down from the hit (+Y is down).
        let surface = (hit.point.y / GRID_UP - 1e-6).ceil() * GRID_UP;
        let y = surface - max.y;

        // The part it meets: its studs, in its own frame, are on a grid through its middle, half a
        // stud off where it is an even number of studs across.
        let base = self.parts().get(hit.part).and_then(|p| Some((self.mesh(p.mesh)?.clone(), self.model.instance_world(hit.part))));
        let upright = |m: glam::DMat3| (m.y_axis - DVec3::Y).length() < 1e-6;
        let Some((base_mesh, pose)) = base.filter(|(_, pose)| upright(pose.matrix3)) else {
            // On a tilted part there is no stud grid to follow: on top, whole studs in model space.
            if hit.normal.y > -0.5 {
                return None;
            }
            let snap = |v: f64| (v / STUD).round() * STUD;
            return Some(DAffine3 { matrix3: turn, translation: DVec3::new(snap(hit.point.x) - mid.x, y, snap(hit.point.z) - mid.z) });
        };
        let (blo, bhi) = bounds(&base_mesh);
        let bmid = (blo + bhi) * 0.5;
        // The new part in the base's frame, and its footprint there.
        let local_turn = pose.matrix3.transpose() * turn;
        let (lmin, lmax) = turned_bounds(&mesh, local_turn);
        let lmid = (lmin + lmax) * 0.5;
        let at = pose.inverse().transform_point3(hit.point);
        let normal = pose.matrix3.transpose() * hit.normal;
        let on_grid = |k: usize| {
            // Where the new part's middle may go: the base's studs, less the new part's own offset.
            let offset = bmid[k] + stud_phase(bhi[k] - blo[k]) - stud_phase(lmax[k] - lmin[k]);
            ((at[k] - offset) / STUD).round() * STUD + offset - lmid[k]
        };
        // A hit among the studs (their tops or sides) is a hit on the top.
        let on_studs = at.y < blo.y + STUD_HEIGHT;
        if normal.y < -0.5 || on_studs {
            let mut xf = pose * DAffine3 { matrix3: local_turn, translation: DVec3::new(on_grid(0), 0.0, on_grid(2)) };
            // On the studs, the surface is under the part's top, wherever among them the hit is.
            let top = pose.translation.y + blo.y;
            xf.translation.y = if on_studs { (top / GRID_UP - 1e-6).ceil() * GRID_UP - max.y } else { y };
            return Some(xf);
        }
        if normal.y.abs() > 0.5 {
            return None;
        }
        // Beside it: out along the side's axis until the boxes touch, along the side on the stud
        // grid, and bottom to bottom.
        let (k, j) = if normal.x.abs() > normal.z.abs() { (0, 2) } else { (2, 0) };
        let face = if normal[k] > 0.0 { bhi[k] } else { blo[k] };
        let mut local = DVec3::ZERO;
        local[k] = face + normal[k].signum() * (lmax[k] - lmin[k]) * 0.5 - lmid[k];
        local[j] = on_grid(j);
        local.y = bhi.y - lmax.y;
        Some(pose * DAffine3 { matrix3: local_turn, translation: local })
    }

    /// Whether library part `part` at `xform` would overlap a part already in the model. Parts'
    /// boxes are compared without their studs (they go into the part above) and a little
    /// smaller, so parts that touch do not overlap.
    pub fn overlaps(&self, part: &str, xform: DAffine3) -> bool {
        let Some(mesh) = self.engine.part_mesh(part) else { return false };
        let solid = |pose: DAffine3, (lo, hi): (DVec3, DVec3)| {
            let lo = DVec3::new(lo.x, (lo.y + STUD_HEIGHT).min(hi.y), lo.z);
            let corners = (0..8).map(|k| {
                pose.transform_point3(DVec3::new(
                    if k & 1 == 0 { lo.x } else { hi.x },
                    if k & 2 == 0 { lo.y } else { hi.y },
                    if k & 4 == 0 { lo.z } else { hi.z },
                ))
            });
            let (a, b) = corners.fold((DVec3::MAX, DVec3::MIN), |(a, b), c| (a.min(c), b.max(c)));
            (a + DVec3::splat(1.0), b - DVec3::splat(1.0))
        };
        let (a, b) = solid(xform, bounds(&mesh));
        (0..self.parts().len()).filter_map(|i| self.part_box(i)).any(|(pose, lo, hi)| {
            let (c, d) = solid(pose, (lo, hi));
            (0..3).all(|k| a[k] < d[k] && c[k] < b[k])
        })
    }

    /// Where library part `part`, turned `quarter_turns` about the vertical, goes with the cursor
    /// at pixel `cursor` of `camera`: connected to the model where one of its connectors meets a
    /// connector under the cursor, as LDCad snaps (the one nearest along the cursor's ray; the
    /// part turns to fit), else on the grid ([`World::placement`]).
    ///
    /// `choice` picks among the connections at that spot, best first (Studio's `Tab`: an axle at
    /// another depth, a pin from the other side); `roll` turns the part in quarter turns about the
    /// connection's axis (a liftarm pointing another way on its axle).
    pub fn snap_placement(
        &mut self,
        part: &str,
        quarter_turns: i32,
        camera: &Camera,
        cursor: DVec2,
        roll: i32,
        choice: usize,
    ) -> Option<Placement> {
        let (eye, dir) = kb_editor::snap::View::ray(camera, cursor);
        let hit = self.pick(eye, dir);
        let grid = hit.as_ref().and_then(|h| self.placement(part, h, quarter_turns));
        if self.snap_world.is_none() {
            let parts: Vec<Option<SnapPart>> = (0..self.parts().len()).map(|i| self.snap_part(i)).collect();
            self.snap_world = Some(SnapWorld::build(&parts));
        }
        if self.snap_moving.as_ref().is_none_or(|(name, _)| name != part) {
            let name = PartName::new(part);
            self.engine.lib.entry(&name)?;
            let bounds = self.engine.part_mesh(part).map(|m| bounds(&m));
            let data = self.engine.store.resolve(&self.engine.lib, &name);
            self.snap_moving = Some((part.to_string(), Moving::new(vec![SnapPart { xform: DAffine3::IDENTITY, data, bounds }])));
        }
        let (Some(world), Some((_, moving))) = (&mut self.snap_world, &self.snap_moving) else {
            return grid.map(|xform| Placement { xform, snapped: false, choices: 0 });
        };
        // The chosen orientation, where the grid would put it (or under the cursor).
        let at = grid.map_or_else(|| hit.map_or(eye + dir * 400.0, |h| h.point), |g| g.translation);
        let current = DAffine3 { matrix3: quarter_turn(quarter_turns), translation: at };
        // The part turns to fit the connector under the cursor.
        let opt = SnapOptions::default();
        let found = kb_editor::snap::candidates(world, moving, &current, cursor, camera, moving.default_port(), roll, opt);
        // KB_SNAP_DEBUG: what the search saw.
        if std::env::var_os("KB_SNAP_DEBUG").is_some() {
            eprintln!(
                "snap {part}: {} fixed connectors, {} moving, hit {:?}, at {at:?}, {} found",
                world.len(),
                moving.port_count(),
                hit.map(|h| (h.part, h.point)),
                found.len()
            );
        }
        match found.get(choice % found.len().max(1)) {
            Some(c) => Some(Placement { xform: c.pose, snapped: true, choices: found.len() }),
            None => grid.map(|xform| Placement { xform, snapped: false, choices: 0 }),
        }
    }

    /// The box (model space) a view of the model should frame: the parts (leaving out
    /// baseplates and others wider than 20 studs, which would only make it far away), the goal
    /// boxes and where the balls come in. `None` for an empty model.
    pub fn focus(&self) -> Option<(DVec3, DVec3)> {
        const WIDE: f64 = 400.0;
        let mut boxes: Vec<(DVec3, DVec3)> = (0..self.parts().len())
            .filter_map(|i| self.part_box(i))
            .map(|(pose, lo, hi)| {
                let corners = (0..8).map(|k| {
                    pose.transform_point3(DVec3::new(
                        if k & 1 == 0 { lo.x } else { hi.x },
                        if k & 2 == 0 { lo.y } else { hi.y },
                        if k & 4 == 0 { lo.z } else { hi.z },
                    ))
                });
                corners.fold((DVec3::MAX, DVec3::MIN), |(a, b), c| (a.min(c), b.max(c)))
            })
            .collect();
        let narrow: Vec<_> = boxes.iter().copied().filter(|(a, b)| b.x - a.x < WIDE && b.z - a.z < WIDE).collect();
        if !narrow.is_empty() {
            boxes = narrow;
        }
        boxes.extend(self.goal_walls());
        if let Some(setup) = kb_sim::balls::model_setup(&self.model.loaded.scene).0 {
            boxes.extend(setup.sources.iter().map(|s| {
                let at = DVec3::from(s.at);
                (at - DVec3::splat(s.spread), at + DVec3::splat(s.spread))
            }));
        }
        boxes.into_iter().reduce(|(a, b), (c, d)| (a.min(c), b.max(d)))
    }

    /// Part `i` for snapping onto (library parts, and bundled ones through the graph that worked
    /// them out).
    fn snap_part(&self, i: usize) -> Option<SnapPart> {
        let inst = self.model.loaded.scene.instances.get(i)?;
        let data = match &inst.mesh {
            MeshKey::Library(name) => self.engine.store.resolve(&self.engine.lib, name),
            MeshKey::Doc { .. } => {
                let c = self.model.conn.as_ref()?;
                c.parts.get(c.part_of.get(i).copied().flatten()? as usize)?.data.clone()
            }
        };
        let bounds = self.mesh(self.model.loaded.instance_key[i]).map(|m| bounds(m));
        Some(SnapPart { xform: inst.xform, data, bounds })
    }

    /// How many of each library part the player has placed (lower-case file names): in a level,
    /// the parts outside its `LOCKED` blocks.
    pub fn player_counts(&self) -> Vec<(String, usize)> {
        self.level.as_ref().map(|l| l.player_counts(&self.model.loaded.scene)).unwrap_or_default()
    }

    /// Parts the player has placed: in a level, the parts outside its `LOCKED` blocks; else all.
    pub fn player_part_count(&self) -> usize {
        match &self.level {
            Some(l) => l.player_parts(&self.model.loaded.scene).len(),
            None => self.model.loaded.scene.instances.len(),
        }
    }

    /// The level's goal boxes (its `BALLSINK` lines) as the walls and floors around them: each
    /// slab's (min, max) corners, model LDU. Balls that drop in stay in. Empty for a model that is
    /// not a level.
    pub fn goal_walls(&self) -> Vec<(DVec3, DVec3)> {
        if self.level.is_none() {
            return Vec::new();
        }
        let sinks = kb_sim::balls::model_setup(&self.model.loaded.scene).0.map(|s| s.sinks).unwrap_or_default();
        sinks.iter().flat_map(|z| kb_physics::box_slabs(z, kb_physics::SINK_WALL)).map(|(a, b)| (DVec3::from(a), DVec3::from(b))).collect()
    }

    /// Whether part `part` is the level's scenery (in a `LOCKED` block), which edits leave alone.
    pub fn is_locked(&self, part: usize) -> bool {
        self.level.as_ref().is_some_and(|l| l.is_locked(&self.model.loaded.scene, part))
    }

    /// How the model breaks the level's rules (empty: it keeps them, or it is not a level).
    pub fn rule_breaks(&self) -> Vec<String> {
        let (Some(l), Some(conn), Some(mech)) = (&self.level, &self.model.conn, &self.model.mech) else { return Vec::new() };
        l.rule_breaks(&self.model.loaded.scene, &kb_sim::level::motor_instances(conn, mech))
    }

    /// In a level: `Running` until the run is decided, then `Solved` or `Failed` (which stays
    /// until a reset or an edit). `None` for a model that is not a level.
    pub fn level_state(&self) -> Option<LevelState> {
        self.level.as_ref()?;
        Some(self.balls.as_ref().and_then(|b| b.decided.clone()).unwrap_or(LevelState::Running))
    }

    /// Plays the level: starts the balls and the motors and steps until the run is solved or
    /// failed (or `limit` seconds pass, if the level never decides). The inputs are recorded, so
    /// [`World::recording`] replays the run.
    pub fn play_level(&mut self, limit: f64) -> Result<LevelState, String> {
        let level = self.level.as_ref().ok_or("the model is not a level")?;
        let end = self.time + limit.min(level.time + 1.0);
        self.start_balls()?;
        self.play();
        while self.time < end {
            self.tick();
            if let Some(s) = self.balls.as_ref().and_then(|b| b.decided.clone()) {
                return Ok(s);
            }
        }
        Ok(self.level_state().unwrap_or(LevelState::Running))
    }

    /// What is wrong with the model as built (and collisions found so far).
    pub fn problems(&mut self) -> Vec<Problem> {
        let names: Vec<String> = self.parts().into_iter().map(|p| p.name).collect();
        let Some(inst_of) = self.model.conn.as_ref().map(|c| c.inst_of.clone()) else { return Vec::new() };
        let inst = |p: u32| inst_of.get(p as usize).map(|&i| i as usize);
        self.model.refresh_problems(&|p| inst(p).and_then(|i| names.get(i).cloned()).unwrap_or_default());
        self.model
            .problems
            .iter()
            .map(|p| Problem {
                severity: p.severity,
                title: p.title.clone(),
                detail: p.detail.clone(),
                parts: p.culprits.iter().filter_map(|&c| inst(c)).collect(),
            })
            .collect()
    }

    /// The mechanism's degrees of freedom left free (0: everything is fixed or driven).
    pub fn free_dof(&self) -> usize {
        self.model.mech.as_deref().map_or(0, |m| m.islands.iter().map(|i| i.free_dof).sum())
    }

    /// The engine model underneath, for what this facade does not cover yet.
    pub fn model(&self) -> &Model {
        &self.model
    }
}

/// Where a ray `o + t d` enters the box `lo..hi`: `t` (0 when it starts inside) and the axis of the
/// face it enters by.
fn slab(o: DVec3, d: DVec3, lo: DVec3, hi: DVec3) -> Option<(f64, usize)> {
    let (mut t0, mut t1, mut axis) = (0.0_f64, f64::MAX, 1);
    for k in 0..3 {
        if d[k].abs() < 1e-12 {
            if o[k] < lo[k] || o[k] > hi[k] {
                return None;
            }
            continue;
        }
        let (a, b) = ((lo[k] - o[k]) / d[k], (hi[k] - o[k]) / d[k]);
        let (near, far) = (a.min(b), a.max(b));
        if near > t0 {
            t0 = near;
            axis = k;
        }
        t1 = t1.min(far);
        if t0 > t1 {
            return None;
        }
    }
    Some((t0, axis))
}

/// A quarter turn about the vertical, exactly.
fn quarter_turn(quarter_turns: i32) -> glam::DMat3 {
    match quarter_turns.rem_euclid(4) {
        0 => glam::DMat3::IDENTITY,
        1 => glam::DMat3::from_cols(DVec3::NEG_Z, DVec3::Y, DVec3::X),
        2 => glam::DMat3::from_cols(DVec3::NEG_X, DVec3::Y, DVec3::NEG_Z),
        _ => glam::DMat3::from_cols(DVec3::Z, DVec3::Y, DVec3::NEG_X),
    }
}

/// A mesh's box turned by `turn`: (min, max).
fn turned_bounds(mesh: &PartMesh, turn: glam::DMat3) -> (DVec3, DVec3) {
    let (lo, hi) = (DVec3::from(mesh.bounds_min.map(f64::from)), DVec3::from(mesh.bounds_max.map(f64::from)));
    (0..8)
        .map(|k| {
            turn * DVec3::new(
                if k & 1 == 0 { lo.x } else { hi.x },
                if k & 2 == 0 { lo.y } else { hi.y },
                if k & 4 == 0 { lo.z } else { hi.z },
            )
        })
        .fold((DVec3::MAX, DVec3::MIN), |(a, b), c| (a.min(c), b.max(c)))
}

/// Where a part's studs sit across one axis, from its middle: half a stud off for an even number
/// of studs, on the middle for an odd one.
fn stud_phase(width: f64) -> f64 {
    if ((width / STUD).round() as i64) % 2 == 0 { STUD * 0.5 } else { 0.0 }
}

/// A mesh's box (part space).
fn bounds(mesh: &PartMesh) -> (DVec3, DVec3) {
    (DVec3::from(mesh.bounds_min.map(f64::from)), DVec3::from(mesh.bounds_max.map(f64::from)))
}

/// Where a ray `o + t d` meets triangle `a b c` (either side), as `t >= 0` (Möller-Trumbore).
fn ray_triangle(o: DVec3, d: DVec3, a: DVec3, b: DVec3, c: DVec3) -> Option<f64> {
    let (e1, e2) = (b - a, c - a);
    let p = d.cross(e2);
    let det = e1.dot(p);
    if det.abs() < 1e-12 {
        return None;
    }
    let inv = 1.0 / det;
    let s = o - a;
    let u = s.dot(p) * inv;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = d.dot(q) * inv;
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = e2.dot(q) * inv;
    (t >= 0.0).then_some(t)
}
