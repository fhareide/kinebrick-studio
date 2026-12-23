//! `--export-gltf`: write the model, posed by the mechanism, as a binary glTF (`.glb`) for
//! offline rendering (spike: `tools/render/render_gltf.py` renders it with Blender Cycles).
//!
//! - One glTF mesh per (part, instance colour), one primitive per colour inside the part.
//! - Materials are named `ld<code>|<finish>` (or `rgb<RRGGBBAA>|plain` for direct colours) so the
//!   renderer can pick a LEGO material by LDraw finish; baseColorFactor carries the linear colour.
//! - A root node turns LDraw space (LDU, -Y up) into glTF space (metres, +Y up).
//! - With `--anim S`, the mechanism keeps running for S seconds and every body that moves gets a
//!   parent node with translation/rotation keyframes at `--fps` (its parts hang under it at their
//!   rest transforms), so the renderer can make a video.

use crate::RunArgs;
use crate::loader::{bake_all, build_connectivity, load_scene};
use crate::model::Model;
use glam::{DAffine3, DQuat, DVec3};
use kb_ldraw::{ColorCode, Finish, Library};
use kb_math::det::Det;
use kb_mech::Mechanism;
use kb_mesh::{Lod, MeshCache, MeshKey, PartMesh, Scene, vflags};
use std::collections::{BTreeMap, HashMap};
use std::fmt::Write as _;
use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Instant;

/// 1 LDU = 0.4 mm.
const METRES_PER_LDU: f64 = 0.0004;

/// `--export-gltf`: loads and poses `args.model` and writes it to `out`, with `anim` seconds of
/// animation at `fps` (0: a still pose).
pub fn export_gltf(lib: &Library, args: &RunArgs, anim: f64, fps: f64, out: &Path) -> Result<(), String> {
    let t0 = Instant::now();
    let (model, cache) = load_posed(lib, args)?;
    let mut job = ExportJob::from_model(&model, anim, fps);
    if let Some(b) = args.balls {
        // Moved by the timeline, unless `--drive` says what turns it.
        if args.drive.is_none() {
            job.pose_by_timeline(&model.timeline);
        }
        job.run_balls(BallRunSpec::new(&model, lib, &cache, &crate::load_store(), b).ok_or("the model cannot run balls")?);
    }
    let glb = job.run(lib, &cache, &AtomicBool::new(false)).ok_or("cancelled")?;
    std::fs::write(out, &glb).map_err(|e| format!("{}: {e}", out.display()))?;
    println!(
        "exported {} instances to {} ({:.1} MB) in {:.0} ms",
        model.loaded.scene.instances.len(),
        out.display(),
        glb.len() as f64 / 1e6,
        t0.elapsed().as_secs_f64() * 1e3
    );
    Ok(())
}

/// Headless: loads `args.model` with its mechanism and poses it per `--drive`/`--sim-time`.
pub fn load_posed(lib: &Library, args: &RunArgs) -> Result<(Model, MeshCache), String> {
    let model = args.model.as_deref().ok_or("needs a model file")?;
    let store = crate::load_store();
    let loaded = load_scene(lib, &store, model)?;
    let cache = MeshCache::new(Some(&crate::cache_dir()));
    let mut model = Model::new(loaded);
    // The bounds (camera framing) come from the Normal meshes.
    let done = Mutex::new(Vec::new());
    bake_all(lib, &cache, &model.loaded.scene, &model.loaded.keys.clone(), Lod::Normal, &AtomicBool::new(false), &|k, m| {
        done.lock().expect("poisoned").push((k, m))
    });
    for (k, m) in done.into_inner().expect("poisoned") {
        model.on_mesh(k, Lod::Normal, &m);
    }
    if let Some(b) = args.balls {
        // What the balls run against.
        let done = Mutex::new(Vec::new());
        bake_all(lib, &cache, &model.loaded.scene, &model.loaded.keys.clone(), Lod::Low, &AtomicBool::new(false), &|k, m| {
            done.lock().expect("poisoned").push((k, m))
        });
        for (k, m) in done.into_inner().expect("poisoned") {
            model.on_mesh(k, Lod::Low, &m);
        }
        model.ball_physics = b.physics;
    }
    model.conn = Some(build_connectivity(lib, &cache, &store, &model.loaded.scene));
    model.build_mechanism();
    // Pose the mechanism like `--screenshot` does: run the motors, or drive the busiest gear train
    // (`auto`) or one instance's body, for --sim-time seconds.
    let explicit = args.drive.as_deref().and_then(|s| s.parse::<usize>().ok()).and_then(|i| model.body_of_instance(i));
    if let (Some(drive), Some(mech)) = (args.drive.as_deref(), &mut model.mech) {
        let target = match drive {
            "motors" => None,
            "auto" => mech.test_drive_body(),
            _ => explicit,
        };
        let driven = match target {
            Some(b) => usize::from(mech.set_driver(b, args.rpm * std::f64::consts::TAU / 60.0)),
            None => mech.run_motors(),
        };
        // A ball run steps it itself, the balls along with it.
        let time = if args.balls.is_some() { 0.0 } else { args.sim_time };
        for _ in 0..(time * 240.0).round() as usize {
            mech.step(1.0 / 240.0);
        }
        println!("posed: {driven} driver(s) ({drive}) run for {time:.2} s");
    }
    Ok((model, cache))
}

/// The balls an export runs through the model ([`ExportJob::run_balls`]).
#[derive(Debug)]
pub struct BallRunSpec {
    pub input: crate::ball_run::RunInput,
    /// The ball part, drawn where the library lacks the printed balls ([`BALL_LOOKS`]).
    pub part: kb_ldraw::PartName,
    pub looped: bool,
    pub feed: Option<crate::ball_run::Feed>,
    /// Balls in all (`None`: as the setup pours).
    pub count: Option<usize>,
    /// Seconds run before the first frame (all of a still's run).
    pub lead: f64,
}

impl BallRunSpec {
    /// The run `b` asks for, on `model` as it stands. `None` without a mechanism, or where some
    /// part's Low LOD mesh is not in yet.
    pub fn new(model: &Model, lib: &Library, cache: &MeshCache, store: &kb_partdata::PartDataStore, b: crate::BallArgs) -> Option<Self> {
        if !model.low.iter().all(Option::is_some) {
            return None;
        }
        let (input, part, _) = model.ball_input(lib, cache, store)?;
        Some(Self { input, part, looped: b.looped, feed: b.feed, count: b.count, lead: b.lead })
    }
}

/// One ball through an export: the first frame it is in, and where it is in each frame from there
/// until it is taken out.
#[derive(Debug, Default)]
struct BallTrack {
    first: usize,
    keys: Vec<([[f64; 3]; 3], [f64; 3])>,
}

/// Everything an export needs, copied out of a [`Model`] so it can run on a worker thread
/// while the app goes on (the in-app Render dialog) or headless (`--export-gltf`).
#[derive(Debug)]
pub struct ExportJob {
    scene: Scene,
    keys: Vec<MeshKey>,
    instance_key: Vec<u32>,
    /// The mechanism body each instance belongs to.
    body_of: Vec<Option<u32>>,
    /// The mechanism in its current pose, with its drivers; `None` for a model without one.
    mech: Option<Mechanism>,
    /// Seconds of animation to record (0 = a still pose) at `fps`.
    anim: f64,
    fps: f64,
    /// The timeline that drives the recording (from 0), if it plays one.
    timeline: Option<crate::timeline::Timeline>,
    /// What follows the mechanism outside it: flexible parts, shock springs and where those stand.
    curves: Vec<crate::flex_follow::LiveCurve>,
    shocks: Vec<crate::flex_follow::LiveShock>,
    springs: std::collections::HashMap<usize, glam::Mat4>,
    balls: Option<BallRunSpec>,
}

/// Where a picture's parts stand.
#[derive(Debug)]
pub struct Posed {
    pub models: Vec<glam::Mat4>,
    /// Flexible parts whose shape changed: the instance, and its bent mesh (`None`: back to its own).
    pub shapes: Vec<(usize, Option<PartMesh>)>,
}

impl ExportJob {
    pub fn from_model(view: &Model, anim: f64, fps: f64) -> Self {
        let n = view.loaded.scene.instances.len();
        Self {
            scene: view.loaded.scene.clone(),
            keys: view.loaded.keys.clone(),
            instance_key: view.loaded.instance_key.clone(),
            body_of: (0..n).map(|i| view.body_of_instance(i)).collect(),
            mech: view.mech.as_deref().cloned(),
            anim,
            fps,
            timeline: None,
            curves: Vec::new(),
            shocks: Vec::new(),
            springs: Default::default(),
            balls: None,
        }
    }

    /// Runs balls through the model in [`ExportJob::run`], where its input is saved or found.
    pub fn run_balls(&mut self, balls: BallRunSpec) {
        self.balls = Some(balls);
    }

    /// Has flexible parts and shock springs follow in [`ExportJob::play`] (`view` needs its piece
    /// meshes baked: [`Model::ensure_piece_meshes`]).
    pub fn follow_flex(&mut self, view: &Model) {
        self.curves = crate::flex_follow::find_curves(view);
        self.shocks = crate::flex_follow::find_shocks(view);
    }

    /// Records one loop of `timeline` from 0 s and the rest pose (a video of the timeline).
    pub fn play_timeline(&mut self, timeline: &crate::timeline::Timeline) {
        if let Some(m) = &mut self.mech {
            m.reset();
        }
        self.anim = timeline.length;
        self.timeline = Some(timeline.clone());
    }

    /// Has a ball run's still turned by `timeline`, from the rest pose.
    pub fn pose_by_timeline(&mut self, timeline: &crate::timeline::Timeline) {
        let anim = self.anim;
        self.play_timeline(timeline);
        self.anim = anim;
    }

    /// The camera for frame `frame` from the timeline's camera track, `camera` giving the field
    /// of view; `None` unless the recording plays a timeline that has camera keys.
    pub fn camera_at(&self, frame: usize, camera: &kb_math::camera::OrbitCamera) -> Option<kb_math::camera::OrbitCamera> {
        let tl = self.timeline.as_ref()?;
        tl.camera.at(tl.position(frame as f64 / self.fps.max(1.0)), camera)
    }

    /// Runs the motors when nothing drives the mechanism (so a video shows it working).
    pub fn run_motors_if_idle(&mut self) {
        if let Some(m) = &mut self.mech
            && m.drivers.is_empty()
        {
            m.run_motors();
        }
    }

    /// Where every instance stands with the mechanism's bodies at `poses`.
    pub fn models_at(&self, poses: &[glam::DAffine3]) -> Vec<glam::Mat4> {
        (0..self.scene.instances.len())
            .map(|i| {
                let rest = self.scene.instances[i].xform;
                let pose = self.body_of[i].and_then(|b| poses.get(b as usize)).map_or(rest, |p| *p * rest);
                glam::DMat4::from(pose).as_mat4()
            })
            .collect()
    }

    /// [`ExportJob::models_at`], with what follows the mechanism outside it. Call it in frame order: a
    /// shape is only sent when it changes.
    pub fn posed_at(&mut self, poses: &[glam::DAffine3], lib: &Library) -> Posed {
        let mut models = self.models_at(poses);
        let (scene, body_of) = (&self.scene, &self.body_of);
        let rest = |i: usize| scene.instances[i].xform;
        let world = |i: usize| body_of[i].and_then(|b| poses.get(b as usize)).map_or(rest(i), |p| *p * rest(i));
        for s in &mut self.shocks {
            for (inst, x) in s.update_at(rest, world).into_iter().flatten() {
                self.springs.insert(inst, glam::DMat4::from(x).as_mat4());
            }
        }
        for (&inst, &m) in &self.springs {
            models[inst] = m;
        }
        let mut shapes = Vec::new();
        for c in &mut self.curves {
            match c.update_at(rest, world, lib) {
                Some(crate::flex_follow::Shape::Saved) => shapes.push((c.member, None)),
                Some(crate::flex_follow::Shape::Bent(mesh)) => shapes.push((c.member, Some(mesh))),
                None => {}
            }
        }
        Posed { models, shapes }
    }

    /// Where every instance stands in each of `frames` frames, for drawing a video here. The mechanism
    /// steps as for a recording (a still job keeps its pose, a turntable say). Stops when `send` refuses.
    pub fn play(mut self, frames: usize, lib: &Library, cancel: &AtomicBool, mut send: impl FnMut(Posed) -> bool) {
        let substeps = (240.0 / self.fps.max(1.0)).ceil().max(1.0) as usize;
        for f in 0..frames {
            if f > 0
                && self.anim > 0.0
                && let Some(mech) = &mut self.mech
            {
                for _ in 0..substeps {
                    if let Some(tl) = &self.timeline {
                        tl.apply(mech, None, mech.t);
                    }
                    mech.step(1.0 / (self.fps * substeps as f64));
                }
            }
            let poses = self.mech.as_ref().map_or(Vec::new(), |m| m.poses.clone());
            let posed = self.posed_at(&poses, lib);
            if cancel.load(Ordering::Relaxed) || !send(posed) {
                return;
            }
        }
    }

    /// Bakes the meshes, records the animation and writes the `.glb` bytes. `None` if cancelled.
    pub fn run(mut self, lib: &Library, cache: &MeshCache, cancel: &AtomicBool) -> Option<Vec<u8>> {
        let meshes = Mutex::new(vec![None; self.keys.len()]);
        bake_all(lib, cache, &self.scene, &self.keys, Lod::High, cancel, &|k, m| meshes.lock().expect("poisoned")[k as usize] = Some(m));
        if cancel.load(Ordering::Relaxed) {
            return None;
        }
        let meshes = meshes.into_inner().expect("poisoned");

        // Body poses per frame; frame 0 is the still pose.
        let frames = if self.anim > 0.0 { (self.anim * self.fps).round() as usize + 1 } else { 1 };
        let substeps = (240.0 / self.fps).ceil().max(1.0) as usize;
        let mut poses = Vec::with_capacity(frames);
        let mut tracks: Vec<BallTrack> = Vec::new();
        let mut looks = Vec::new();
        if let Some(b) = self.balls.take() {
            looks = ball_looks(lib, cache, &b);
            let recording = crate::ball_run::Recording {
                looped: b.looped,
                feed: b.feed,
                count: b.count,
                timeline: self.timeline.clone(),
                lead: b.lead,
                frames,
                fps: self.fps,
            };
            let prep = crate::ball_run::Prepared::start(b.input).recv().ok().and_then(Result::ok);
            match prep.and_then(|p| p.saved.clone().or_else(|| p.det.setup.clone()).map(|s| (p, s))) {
                Some((prep, setup)) => crate::ball_run::record(prep, setup, recording, cancel, |m| {
                    let f = poses.len();
                    poses.push(m.poses);
                    for (id, at) in m.ids.into_iter().zip(m.balls) {
                        // One dropped and taken out between two frames leaves its number unused.
                        if tracks.len() <= id {
                            tracks.resize_with(id + 1, BallTrack::default);
                        }
                        let t = &mut tracks[id];
                        if t.keys.is_empty() {
                            t.first = f;
                        }
                        t.keys.push(at);
                    }
                    true
                }),
                None => eprintln!("no input for balls was found in the model, so there are none"),
            }
            if cancel.load(Ordering::Relaxed) {
                return None;
            }
        }
        if poses.is_empty()
            && let Some(mech) = &mut self.mech
        {
            for f in 0..frames {
                if f > 0 {
                    for _ in 0..substeps {
                        if let Some(tl) = &self.timeline {
                            tl.apply(mech, None, mech.t);
                        }
                        mech.step(1.0 / (self.fps * substeps as f64));
                    }
                }
                poses.push(mech.poses.clone());
            }
        }
        Some(build_glb(lib, &self, &meshes, &poses, (&looks, &tracks)))
    }
}

/// How a run's balls look, in turn ([`crate::balls::BALL_LOOKS`]): each mesh about the ball's
/// middle, and its colour.
fn ball_looks(lib: &Library, cache: &MeshCache, b: &BallRunSpec) -> Vec<(PartMesh, u32)> {
    let settings = kb_mesh::BakeSettings { lod: Lod::High, ..Default::default() };
    crate::balls::BALL_LOOKS
        .iter()
        .map(|&(name, colour)| {
            let mesh = cache.get(lib, &kb_ldraw::PartName::new(name), &settings).or_else(|| cache.get(lib, &b.part, &settings));
            let ball = match mesh {
                Some(m) => crate::balls::fit_ball(&m, DVec3::ZERO, b.input.radius),
                None => crate::model::sphere_mesh(DVec3::ZERO, b.input.radius),
            };
            (ball, colour)
        })
        .collect()
}

/// What a group of triangles is coloured by.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
enum Paint {
    Code(u32),
    Rgba(u32),
}

#[derive(Default)]
struct Glb {
    json_meshes: Vec<String>,
    accessors: Vec<String>,
    views: Vec<String>,
    bin: Vec<u8>,
    materials: BTreeMap<Paint, usize>,
}

impl Glb {
    fn push_view(&mut self, bytes: &[u8], target: u32) -> usize {
        while !self.bin.len().is_multiple_of(4) {
            self.bin.push(0);
        }
        // Target 0: animation data, which has no buffer target.
        let target = if target == 0 { String::new() } else { format!(r#","target":{target}"#) };
        self.views.push(format!(r#"{{"buffer":0,"byteOffset":{},"byteLength":{}{target}}}"#, self.bin.len(), bytes.len()));
        self.bin.extend_from_slice(bytes);
        self.views.len() - 1
    }

    fn push_vec3(&mut self, v: &[[f32; 3]], bounds: bool) -> usize {
        let view = self.push_view(bytemuck::cast_slice(v), 34962);
        let mut minmax = String::new();
        if bounds {
            let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
            for p in v {
                for i in 0..3 {
                    lo[i] = lo[i].min(p[i]);
                    hi[i] = hi[i].max(p[i]);
                }
            }
            minmax = format!(r#","min":[{},{},{}],"max":[{},{},{}]"#, lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
        }
        self.accessors.push(format!(r#"{{"bufferView":{view},"componentType":5126,"count":{},"type":"VEC3"{minmax}}}"#, v.len()));
        self.accessors.len() - 1
    }

    fn push_floats(&mut self, v: &[f32], kind: &str, bounds: bool) -> usize {
        let view = self.push_view(bytemuck::cast_slice(v), 0);
        let mut minmax = String::new();
        if bounds {
            let (lo, hi) = v.iter().fold((f32::MAX, f32::MIN), |(lo, hi), &x| (lo.min(x), hi.max(x)));
            minmax = format!(r#","min":[{lo}],"max":[{hi}]"#);
        }
        let comps = match kind {
            "VEC3" => 3,
            "VEC4" => 4,
            _ => 1,
        };
        self.accessors.push(format!(r#"{{"bufferView":{view},"componentType":5126,"count":{},"type":"{kind}"{minmax}}}"#, v.len() / comps));
        self.accessors.len() - 1
    }

    fn push_indices(&mut self, idx: &[u32]) -> usize {
        let view = self.push_view(bytemuck::cast_slice(idx), 34963);
        self.accessors.push(format!(r#"{{"bufferView":{view},"componentType":5125,"count":{},"type":"SCALAR"}}"#, idx.len()));
        self.accessors.len() - 1
    }

    fn material(&mut self, p: Paint) -> usize {
        let n = self.materials.len();
        *self.materials.entry(p).or_insert(n)
    }
}

/// One primitive being built: positions, normals, indices, and source vertex -> local index.
type Group = (Vec<[f32; 3]>, Vec<[f32; 3]>, Vec<u32>, HashMap<u32, u32>);

/// Splits `mesh` into one primitive per paint (inherit-main triangles take `main`).
fn push_mesh(g: &mut Glb, mesh: &PartMesh, main: Paint, name: &str) -> Option<usize> {
    let mut groups: BTreeMap<Paint, Group> = BTreeMap::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let v0 = &mesh.vertices[tri[0] as usize];
        let paint = if v0.flags & vflags::INHERIT_MAIN != 0 { main } else { Paint::Rgba(v0.color) };
        let (pos, nrm, idx, remap) = groups.entry(paint).or_default();
        for &i in tri {
            let j = *remap.entry(i).or_insert_with(|| {
                let v = &mesh.vertices[i as usize];
                pos.push(v.pos);
                nrm.push(v.normal);
                pos.len() as u32 - 1
            });
            idx.push(j);
        }
    }
    if groups.is_empty() {
        return None;
    }
    let mut prims = Vec::new();
    for (paint, (pos, nrm, idx, _)) in groups {
        let (p, n, i) = (g.push_vec3(&pos, true), g.push_vec3(&nrm, false), g.push_indices(&idx));
        let m = g.material(paint);
        prims.push(format!(r#"{{"attributes":{{"POSITION":{p},"NORMAL":{n}}},"indices":{i},"material":{m}}}"#));
    }
    g.json_meshes.push(format!(r#"{{"name":"{name}","primitives":[{}]}}"#, prims.join(",")));
    Some(g.json_meshes.len() - 1)
}

fn srgb_to_linear(c: u8) -> f64 {
    let c = f64::from(c) / 255.0;
    if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).dpowf(2.4) }
}

fn finish_name(f: &Finish) -> String {
    match f {
        Finish::Plain => "plain".into(),
        Finish::Chrome => "chrome".into(),
        Finish::Pearlescent => "pearl".into(),
        Finish::Rubber => "rubber".into(),
        Finish::MatteMetallic => "matte_metallic".into(),
        Finish::Metal => "metal".into(),
        Finish::Material(m) => m.split_whitespace().next().unwrap_or("plain").to_ascii_lowercase(),
    }
}

fn material_json(lib: &Library, p: Paint) -> String {
    let t = lib.colours();
    let (name, rgba) = match p {
        Paint::Code(c) => {
            let def = t.get(ColorCode(c));
            let finish = def.map_or("plain".into(), |d| finish_name(&d.finish));
            (format!("ld{c}|{finish}"), t.rgba(ColorCode(c)).unwrap_or([255, 0, 255, 255]))
        }
        Paint::Rgba(v) => {
            let rgba = v.to_le_bytes();
            // Prefer the LDraw colour this RGBA came from, so its finish survives.
            match t.iter().filter(|d| d.value == [rgba[0], rgba[1], rgba[2]] && d.alpha == rgba[3]).min_by_key(|d| d.code) {
                Some(d) => (format!("ld{}|{}", d.code, finish_name(&d.finish)), rgba),
                None => (format!("rgb{v:08X}|plain"), rgba),
            }
        }
    };
    let [r, g, b, a] = rgba;
    let blend = if a < 255 { r#","alphaMode":"BLEND""# } else { "" };
    format!(
        r#"{{"name":"{name}","pbrMetallicRoughness":{{"baseColorFactor":[{:.5},{:.5},{:.5},{:.4}],"metallicFactor":0,"roughnessFactor":0.3}}{blend}}}"#,
        srgb_to_linear(r),
        srgb_to_linear(g),
        srgb_to_linear(b),
        f64::from(a) / 255.0
    )
}

fn matrix_json(x: DAffine3) -> String {
    let (c, t) = (x.matrix3, x.translation);
    let m = [
        c.x_axis.x, c.x_axis.y, c.x_axis.z, 0.0, c.y_axis.x, c.y_axis.y, c.y_axis.z, 0.0, c.z_axis.x, c.z_axis.y, c.z_axis.z, 0.0, t.x,
        t.y, t.z, 1.0,
    ];
    m.iter().map(|v| v.to_string()).collect::<Vec<_>>().join(",")
}

/// A ball's pose from the run's: its rotation by rows, and its middle.
fn ball_pose((r, p): &([[f64; 3]; 3], [f64; 3])) -> DAffine3 {
    DAffine3::from_mat3_translation(glam::DMat3::from_cols_array_2d(r).transpose(), DVec3::from(*p))
}

/// Rotation (unit quaternion) and translation of a rigid pose.
fn rigid(x: DAffine3) -> (DQuat, DVec3) {
    (DQuat::from_mat3(&x.matrix3).normalize(), x.translation)
}

/// The size of a ball that is not in the model (yet, or any more): too small to see, but not
/// nothing, which a renderer could not turn round.
const GONE: f32 = 1e-4;

fn build_glb(
    lib: &Library,
    job: &ExportJob,
    meshes: &[Option<Arc<PartMesh>>],
    poses: &[Vec<DAffine3>],
    (looks, tracks): (&[(PartMesh, u32)], &[BallTrack]),
) -> Vec<u8> {
    let (scene, fps) = (&job.scene, job.fps);
    let mut g = Glb::default();
    // (key, main colour) -> glTF mesh, built on first use.
    let mut mesh_of: HashMap<(u32, u32), Option<usize>> = HashMap::new();
    // Node 0 is the root; `top` are its children. Bodies that move during the animation get a
    // keyframed node with their parts under it.
    let mut nodes = vec![String::new()];
    let mut top = Vec::new();
    let moves = |b: usize| poses.iter().any(|p| p[b] != poses[0][b]);
    let mut body_parts: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (i, inst) in scene.instances.iter().enumerate() {
        let key = job.instance_key[i];
        let Some(mesh) = &meshes[key as usize] else { continue };
        let main = match inst.color.direct_rgb() {
            Some([r, g, b]) => Paint::Rgba(u32::from_le_bytes([r, g, b, 255])),
            None => Paint::Code(inst.color.0),
        };
        let name = match &inst.mesh {
            kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
            kb_mesh::MeshKey::Doc { doc, file } => format!("doc{doc}_{file}"),
        };
        let m = *mesh_of.entry((key, inst.color.0)).or_insert_with(|| push_mesh(&mut g, mesh, main, &name));
        let Some(m) = m else { continue };
        let rest_body = job.body_of[i].map(|b| b as usize).filter(|_| !poses.is_empty());
        let body = rest_body.filter(|&b| moves(b));
        // A moving part hangs under its body's keyframed node; any other takes its still pose.
        let xform = match rest_body {
            Some(b) if body.is_none() => poses[0][b] * inst.xform,
            _ => inst.xform,
        };
        nodes.push(format!(r#"{{"name":"{name}#{i}","mesh":{m},"matrix":[{}]}}"#, matrix_json(xform)));
        match body {
            Some(b) => body_parts.entry(b).or_default().push(nodes.len() - 1),
            None => top.push(nodes.len() - 1),
        }
    }

    let ball_mesh: Vec<usize> = if tracks.is_empty() {
        Vec::new()
    } else {
        looks.iter().filter_map(|(mesh, colour)| push_mesh(&mut g, mesh, Paint::Code(*colour), "ball")).collect()
    };

    // Moving bodies: a node per body, keyframed at `fps`.
    let mut channels = Vec::new();
    let mut samplers = Vec::new();
    let still = poses.len() < 2;
    if !body_parts.is_empty() || (!tracks.is_empty() && !still) {
        let times: Vec<f32> = (0..poses.len()).map(|f| (f as f64 / fps) as f32).collect();
        let input = g.push_floats(&times, "SCALAR", true);
        for (&b, parts) in &body_parts {
            let (mut rot, mut pos) = (Vec::new(), Vec::new());
            let mut prev = DQuat::IDENTITY;
            for p in poses {
                let (mut q, t) = rigid(p[b]);
                if q.dot(prev) < 0.0 {
                    q = -q; // keep neighbouring keys on the same hemisphere
                }
                prev = q;
                rot.extend([q.x as f32, q.y as f32, q.z as f32, q.w as f32]);
                pos.extend([t.x as f32, t.y as f32, t.z as f32]);
            }
            let (q0, t0) = rigid(poses[0][b]);
            let kids: Vec<String> = parts.iter().map(usize::to_string).collect();
            nodes.push(format!(
                r#"{{"name":"body{b}","translation":[{},{},{}],"rotation":[{},{},{},{}],"children":[{}]}}"#,
                t0.x,
                t0.y,
                t0.z,
                q0.x,
                q0.y,
                q0.z,
                q0.w,
                kids.join(",")
            ));
            let node = nodes.len() - 1;
            top.push(node);
            for (path, data, kind) in [("translation", pos, "VEC3"), ("rotation", rot, "VEC4")] {
                let output = g.push_floats(&data, kind, false);
                samplers.push(format!(r#"{{"input":{input},"output":{output},"interpolation":"LINEAR"}}"#));
                channels.push(format!(r#"{{"sampler":{},"target":{{"node":{node},"path":"{path}"}}}}"#, samplers.len() - 1));
            }
        }
        // Each ball: a node that moves through every frame, and is hidden while it is not there.
        for (k, t) in tracks.iter().enumerate().filter(|(_, t)| !t.keys.is_empty()) {
            let Some(&m) = ball_mesh.get(k % ball_mesh.len().max(1)) else { continue };
            let (mut rot, mut pos, mut scale) = (Vec::new(), Vec::new(), Vec::new());
            let mut prev = DQuat::IDENTITY;
            for f in 0..poses.len() {
                let there = f >= t.first && f - t.first < t.keys.len();
                let (mut q, p) = rigid(ball_pose(&t.keys[f.saturating_sub(t.first).min(t.keys.len() - 1)]));
                if q.dot(prev) < 0.0 {
                    q = -q;
                }
                prev = q;
                rot.extend([q.x as f32, q.y as f32, q.z as f32, q.w as f32]);
                pos.extend([p.x as f32, p.y as f32, p.z as f32]);
                scale.extend([if there { 1.0 } else { GONE }; 3]);
            }
            nodes.push(format!(
                r#"{{"name":"ball{k}","mesh":{m},"translation":[{},{},{}],"rotation":[{},{},{},{}],"scale":[{},{},{}]}}"#,
                pos[0], pos[1], pos[2], rot[0], rot[1], rot[2], rot[3], scale[0], scale[1], scale[2]
            ));
            let node = nodes.len() - 1;
            top.push(node);
            for (path, data, kind, how) in
                [("translation", pos, "VEC3", "LINEAR"), ("rotation", rot, "VEC4", "LINEAR"), ("scale", scale, "VEC3", "STEP")]
            {
                let output = g.push_floats(&data, kind, false);
                samplers.push(format!(r#"{{"input":{input},"output":{output},"interpolation":"{how}"}}"#));
                channels.push(format!(r#"{{"sampler":{},"target":{{"node":{node},"path":"{path}"}}}}"#, samplers.len() - 1));
            }
        }
    }
    if still {
        for (k, t) in tracks.iter().enumerate() {
            let (Some(at), Some(m)) = (t.keys.first(), ball_mesh.get(k % ball_mesh.len().max(1))) else { continue };
            nodes.push(format!(r#"{{"name":"ball{k}","mesh":{m},"matrix":[{}]}}"#, matrix_json(ball_pose(at))));
            top.push(nodes.len() - 1);
        }
    }

    let s = METRES_PER_LDU;
    let children: Vec<String> = top.iter().map(usize::to_string).collect();
    // Rotate 180 degrees about X (LDraw -Y up -> glTF +Y up) and scale to metres.
    nodes[0] = format!(r#"{{"name":"model","matrix":[{s},0,0,0,0,{},0,0,0,0,{},0,0,0,0,1],"children":[{}]}}"#, -s, -s, children.join(","));
    let animations = if channels.is_empty() {
        String::new()
    } else {
        format!(r#","animations":[{{"name":"sim","channels":[{}],"samplers":[{}]}}]"#, channels.join(","), samplers.join(","))
    };
    let materials: Vec<String> = {
        let mut v: Vec<_> = g.materials.iter().map(|(&p, &i)| (i, p)).collect();
        v.sort();
        v.into_iter().map(|(_, p)| material_json(lib, p)).collect()
    };

    let mut json = String::new();
    let _ = write!(
        json,
        r#"{{"asset":{{"version":"2.0","generator":"Kinebrick Studio"}},"scene":0,"scenes":[{{"nodes":[0]}}],"nodes":[{}],"meshes":[{}],"materials":[{}],"accessors":[{}],"bufferViews":[{}],"buffers":[{{"byteLength":{}}}]{animations}}}"#,
        nodes.join(","),
        g.json_meshes.join(","),
        materials.join(","),
        g.accessors.join(","),
        g.views.join(","),
        g.bin.len()
    );
    while !json.len().is_multiple_of(4) {
        json.push(' ');
    }
    while !g.bin.len().is_multiple_of(4) {
        g.bin.push(0);
    }
    let total = 12 + 8 + json.len() + 8 + g.bin.len();
    let mut out = Vec::with_capacity(total);
    out.extend_from_slice(b"glTF");
    out.extend_from_slice(&2u32.to_le_bytes());
    out.extend_from_slice(&(total as u32).to_le_bytes());
    out.extend_from_slice(&(json.len() as u32).to_le_bytes());
    out.extend_from_slice(b"JSON");
    out.extend_from_slice(json.as_bytes());
    out.extend_from_slice(&(g.bin.len() as u32).to_le_bytes());
    out.extend_from_slice(b"BIN\0");
    out.extend_from_slice(&g.bin);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A ball run's export: a node for each ball, moved in every frame and hidden until it is
    /// dropped. `cargo test -p kb_sim --release an_export_has -- --ignored`.
    #[test]
    #[ignore = "needs the LDraw library"]
    fn an_export_has_the_balls_of_its_run() {
        let lib = crate::paths::open_library(None).unwrap();
        let dir = tempfile::tempdir().unwrap();
        let (path, out) = (dir.path().join("model.ldr"), dir.path().join("out.glb"));
        let model =
            std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/examples/Crank and rocker.ldr")).unwrap();
        std::fs::write(&path, format!("{}\n0 !KINEBRICK BALLSOURCE at=0,-300,0 count=2\n", model.trim_end())).unwrap();
        let export = |anim: f64, lead: f64, count: Option<usize>| {
            let balls = Some(crate::BallArgs { lead, count, ..Default::default() });
            export_gltf(&lib, &RunArgs { model: Some(path.clone()), balls, ..Default::default() }, anim, 10.0, &out).unwrap();
            let glb = std::fs::read(&out).unwrap();
            let n = u32::from_le_bytes(glb[12..16].try_into().unwrap()) as usize;
            let json: serde_json::Value = serde_json::from_slice(&glb[20..20 + n]).unwrap();
            let floats = |accessor: &serde_json::Value| -> Vec<f32> {
                let a = &json["accessors"][accessor.as_u64().unwrap() as usize];
                let v = &json["bufferViews"][a["bufferView"].as_u64().unwrap() as usize];
                let at = 28 + n + (v["byteOffset"].as_u64().unwrap_or(0) + a["byteOffset"].as_u64().unwrap_or(0)) as usize;
                let comps = if a["type"] == "VEC4" { 4 } else { 3 };
                let count = a["count"].as_u64().unwrap() as usize * comps;
                glb[at..at + count * 4].as_chunks::<4>().0.iter().map(|b| f32::from_le_bytes(*b)).collect()
            };
            let nodes = json["nodes"].as_array().unwrap();
            let balls: Vec<usize> =
                (0..nodes.len()).filter(|&i| nodes[i]["name"].as_str().is_some_and(|n| n.starts_with("ball"))).collect();
            let anim = &json["animations"][0];
            let of = |node: usize, path: &str| {
                let c = anim["channels"]
                    .as_array()
                    .into_iter()
                    .flatten()
                    .find(|c| c["target"]["node"] == node && c["target"]["path"] == path)?;
                let s = &anim["samplers"][c["sampler"].as_u64().unwrap() as usize];
                Some((s["interpolation"].as_str().unwrap().to_string(), floats(&s["output"])))
            };
            balls.iter().map(|&b| (of(b, "scale"), of(b, "translation"))).collect::<Vec<_>>()
        };
        // A video: 2 s from the start, 21 pictures.
        let moving = export(2.0, 0.0, None);
        assert_eq!(moving.len(), 2);
        let mut hidden = Vec::new();
        for (scale, at) in &moving {
            let (how, scale) = scale.as_ref().unwrap();
            assert_eq!((how.as_str(), scale.len()), ("STEP", 63));
            hidden.push(scale.iter().step_by(3).take_while(|s| **s < 0.5).count());
            let y: Vec<f32> = at.as_ref().unwrap().1.iter().skip(1).step_by(3).copied().collect();
            assert!(y.iter().any(|v| *v != y[0]), "it falls: {y:?}");
        }
        assert!(hidden[1] >= hidden[0] + 5, "the second comes in later: {hidden:?}");
        assert_eq!(export(2.0, 0.0, Some(1)).len(), 1, "no more than asked for");
        // A still has them where they are after half a second, with nothing to play.
        let still = export(0.0, 0.5, None);
        assert!(!still.is_empty() && still.iter().all(|b| b.0.is_none()), "{still:?}");
    }
}
