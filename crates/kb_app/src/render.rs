//! Photoreal stills and videos from the app: the Render dialog exports the model as it is now
//! (edits, pose, and for a video the mechanism running on) on a worker, then renders it with
//! Cycles and shows the progress. Cycles is the renderer shipped beside the app
//! (`tools/cycles`, `kinebrick-render`), or Blender through `tools/render/render_gltf.py`
//! (embedded here); both take the same arguments and print the same progress lines.
//! See `docs/research/photoreal-rendering.md`. The Fast engine (`crate::fast`) draws in the app instead.

use crate::export::ExportJob;
use glam::Vec3;
use kb_ldraw::Library;
use kb_mesh::MeshCache;
use kb_render::OrbitCamera;
use serde::{Deserialize, Serialize};
use std::io::{BufRead, BufReader};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// The Blender script, written next to the exported scene before each render.
const SCRIPT: &str = include_str!("../../../tools/render/render_gltf.py");

/// 1 LDU = 0.4 mm (as in the export).
const METRES_PER_LDU: f32 = 0.0004;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Output {
    #[default]
    Still,
    Video,
    /// The video's frames as numbered PNG images (`model_0000.png`, …), transparent if chosen.
    Sequence,
}

/// Who draws the picture.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Engine {
    /// The Rendered view's look, drawn by this app: seconds, no Blender.
    #[default]
    Fast,
    /// The Cycles path tracer (built in, or Blender's): the best picture, and minutes.
    Cycles,
}

/// Who runs Cycles.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Cycles {
    /// The renderer shipped beside the app (`render/kinebrick-render`).
    Builtin(PathBuf),
    /// Blender, with the embedded script.
    Blender(PathBuf),
}

impl Cycles {
    pub fn exe(&self) -> &Path {
        match self {
            Self::Builtin(p) | Self::Blender(p) => p,
        }
    }

    pub fn is_blender(&self) -> bool {
        matches!(self, Self::Blender(_))
    }

    /// The name in messages.
    fn name(&self) -> &'static str {
        if self.is_blender() { "Blender" } else { "the renderer" }
    }
}

/// Where the render camera stands.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum CameraView {
    /// Exactly what the 3D view shows.
    #[default]
    Current,
    ThreeQuarter,
    Front,
    Back,
    Left,
    Right,
    Top,
}

impl CameraView {
    pub const ALL: [CameraView; 7] = [Self::Current, Self::ThreeQuarter, Self::Front, Self::Back, Self::Left, Self::Right, Self::Top];

    pub fn label(self) -> &'static str {
        match self {
            Self::Current => "Current view",
            Self::ThreeQuarter => "Three-quarter",
            Self::Front => "Front",
            Self::Back => "Back",
            Self::Left => "Left side",
            Self::Right => "Right side",
            Self::Top => "Top",
        }
    }

    /// The (yaw, pitch) of an orbit camera looking from this side; `None` for the current view.
    /// LDraw models face −Z, so the front view looks from −Z (yaw π).
    pub fn yaw_pitch(self) -> Option<(f32, f32)> {
        use std::f32::consts::{FRAC_PI_2, PI};
        match self {
            Self::Current => None,
            Self::ThreeQuarter => Some((PI - 0.75, 0.5)),
            Self::Front => Some((PI, 0.1)),
            Self::Back => Some((0.0, 0.1)),
            Self::Left => Some((-FRAC_PI_2, 0.1)),
            Self::Right => Some((FRAC_PI_2, 0.1)),
            Self::Top => Some((PI, 1.5)),
        }
    }
}

/// What the mechanism does during a video.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Motion {
    /// Play one loop of the timeline from 0 s (its length is the video's).
    #[default]
    #[serde(alias = "RunMotors")]
    Timeline,
    /// Carry on as it runs in the app now.
    AsNow,
    /// Stand still (a turntable).
    Still,
}

/// Render settings, kept in the user settings between sessions.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RenderPrefs {
    pub engine: Engine,
    /// Fast: passes averaged for each picture.
    pub passes: u32,
    /// FFmpeg, if not found by itself.
    pub ffmpeg: Option<PathBuf>,
    /// A video runs balls through the mechanism, where the model takes them.
    pub balls: bool,
    pub output: Output,
    pub camera: CameraView,
    pub width: u32,
    pub height: u32,
    /// Cycles samples per pixel (denoised afterwards).
    pub samples: u32,
    /// A Blender studio light: studio, city, forest, ...
    pub lighting: String,
    /// Stills only: no backdrop, the floor only catches shadows (PNG with alpha). The default; a
    /// new name, so a choice saved before it was does not carry over.
    #[serde(rename = "transparent_background")]
    pub transparent: bool,
    pub gpu: bool,
    pub fps: u32,
    pub seconds: f64,
    pub motion: Motion,
    pub turntable: bool,
    /// The gap between parts (mm; real bricks are about 0.2 mm apart), and how round their edges
    /// look (LDU of rounding; 0 is LDraw's sharp edges).
    pub gap_mm: f64,
    pub round_ldu: f64,
    /// Surface imperfections, 0 (flawless, the default) to 1: gloss in patches and a faint grain.
    /// Saved under a new name, so a value saved while it defaulted to on does not carry over.
    #[serde(rename = "wear_amount")]
    pub wear: f64,
    /// Fingerprints, 0 (none, the default) to 1 (strong): smudges with whorls that dull the gloss.
    #[serde(rename = "fingerprint_strength")]
    pub fingerprints: f64,
    /// Blender, if not found by itself.
    pub blender: Option<PathBuf>,
    /// Cycles in Blender rather than the built-in renderer (which needs no Blender, and has no
    /// wear or fingerprints).
    pub use_blender: bool,
}

impl Default for RenderPrefs {
    fn default() -> Self {
        Self {
            engine: Engine::Fast,
            passes: 8,
            ffmpeg: None,
            balls: true,
            output: Output::Still,
            camera: CameraView::Current,
            width: 1920,
            height: 1080,
            samples: 128,
            lighting: "studio".into(),
            transparent: true,
            gpu: true,
            fps: 30,
            seconds: 6.0,
            motion: Motion::Timeline,
            turntable: false,
            gap_mm: 0.2,
            round_ldu: 0.5,
            wear: 0.0,
            fingerprints: 0.0,
            blender: None,
            use_blender: false,
        }
    }
}

const LIGHTING: [&str; 8] = ["studio", "city", "courtyard", "forest", "interior", "night", "sunrise", "sunset"];
const QUALITY: [(&str, u32); 4] = [("Draft", 16), ("Good", 64), ("High", 128), ("Final", 512)];
/// The Fast engine's quality, in passes.
const FAST_QUALITY: [(&str, u32); 3] = [("Draft", 1), ("Good", 8), ("High", 32)];
const SIZES: [(&str, u32, u32); 7] = [
    ("HD", 1280, 720),
    ("Full HD", 1920, 1080),
    ("QHD", 2560, 1440),
    ("4K", 3840, 2160),
    ("4:3", 1600, 1200),
    ("Square", 1080, 1080),
    ("Portrait", 1080, 1920),
];

impl RenderPrefs {
    /// Frames a video renders.
    pub fn frames(&self) -> u32 {
        (self.seconds * f64::from(self.fps)).round().max(1.0) as u32
    }

    /// The file extension of the output.
    pub fn extension(&self) -> &'static str {
        match self.output {
            Output::Still | Output::Sequence => "png",
            Output::Video => "mp4",
        }
    }

    /// A video or an image sequence: the mechanism (and the camera) move over the frames.
    pub fn animated(&self) -> bool {
        self.output != Output::Still
    }
}

/// An image sequence named `out` (`model.png`): its first frame, `model_0000.png`.
pub fn first_frame(out: &Path) -> PathBuf {
    let stem = out.file_stem().map_or_else(|| "frame".into(), |s| s.to_string_lossy().into_owned());
    out.with_file_name(format!("{stem}_0000.png"))
}

impl RenderPrefs {}

/// Blender: the chosen one if it exists, else `BLENDER`, the usual install folders (newest
/// version first) and `PATH`.
pub fn find_blender(chosen: Option<&Path>) -> Option<PathBuf> {
    if let Some(p) = chosen.filter(|p| p.is_file()) {
        return Some(p.to_path_buf());
    }
    if let Some(p) = std::env::var_os("BLENDER").map(PathBuf::from).filter(|p| p.is_file()) {
        return Some(p);
    }
    let mut found = Vec::new();
    if cfg!(windows) {
        for root in [std::env::var_os("ProgramFiles"), std::env::var_os("ProgramW6432")].into_iter().flatten() {
            let Ok(dirs) = std::fs::read_dir(PathBuf::from(root).join("Blender Foundation")) else { continue };
            for d in dirs.flatten() {
                let exe = d.path().join("blender.exe");
                if exe.is_file() {
                    found.push((version_of(&d.file_name().to_string_lossy()), exe));
                }
            }
        }
    } else if cfg!(target_os = "macos") {
        found.push(((0, 0), PathBuf::from("/Applications/Blender.app/Contents/MacOS/Blender")));
    }
    found.retain(|(_, p)| p.is_file());
    found.sort();
    if let Some((_, p)) = found.pop() {
        return Some(p);
    }
    let exe = if cfg!(windows) { "blender.exe" } else { "blender" };
    std::env::split_paths(&std::env::var_os("PATH")?).map(|d| d.join(exe)).find(|p| p.is_file())
}

/// The renderer the app ships (`render/kinebrick-render` beside it), or `KB_RENDER_EXE` (a
/// build of one's own, `tools/cycles`).
pub fn find_builtin() -> Option<PathBuf> {
    // Built for Apple silicon only (Cycles 5 has no libraries for Intel Macs): the universal
    // app's Intel half renders with Blender.
    if cfg!(all(target_os = "macos", target_arch = "x86_64")) {
        return None;
    }
    if let Some(p) = std::env::var_os("KB_RENDER_EXE") {
        let p = PathBuf::from(p);
        return p.is_file().then_some(p);
    }
    let file = format!("kinebrick-render{}", std::env::consts::EXE_SUFFIX);
    let exe = std::env::current_exe().ok()?;
    // Beside the app, or (tests: target/<profile>/deps) one folder up.
    exe.ancestors().skip(1).take(2).map(|d| d.join("render").join(&file)).find(|p| p.is_file())
}

/// Cycles as the settings ask: Blender when chosen, else the built-in renderer, else Blender (a
/// build without one).
pub fn find_cycles(p: &RenderPrefs) -> Option<Cycles> {
    let blender = || find_blender(p.blender.as_deref()).map(Cycles::Blender);
    if p.use_blender {
        return blender();
    }
    find_builtin().map(Cycles::Builtin).or_else(blender)
}

/// `Blender 4.2` → (4, 2).
fn version_of(folder: &str) -> (u32, u32) {
    let v = folder.rsplit(' ').next().unwrap_or("");
    let mut it = v.split('.').map(|x| x.parse().unwrap_or(0));
    (it.next().unwrap_or(0), it.next().unwrap_or(0))
}

/// Where the picture lies in the 3D view `view` for the current view: the largest rectangle of
/// the output's shape, centred. [`framed`] fits Blender's camera to it.
pub fn frame_in(view: egui::Rect, p: &RenderPrefs) -> egui::Rect {
    let aspect = p.width.max(1) as f32 / p.height.max(1) as f32;
    let size = if aspect >= view.width() / view.height().max(1.0) {
        egui::vec2(view.width(), view.width() / aspect)
    } else {
        egui::vec2(view.height() * aspect, view.height())
    };
    egui::Rect::from_center_size(view.center(), size)
}

/// The camera Blender takes for the current view of a view `view_aspect` wide: the view's own,
/// its vertical angle narrowed when the picture is wider than the view, so the render shows
/// what [`frame_in`] marks.
pub fn framed(camera: OrbitCamera, view_aspect: f32, p: &RenderPrefs) -> OrbitCamera {
    let aspect = p.width.max(1) as f32 / p.height.max(1) as f32;
    if aspect <= view_aspect {
        return camera;
    }
    let fov_y = 2.0 * ((camera.fov_y / 2.0).tan() * view_aspect / aspect).atan();
    OrbitCamera { fov_y, ..camera }
}

/// LDraw model space (LDU, −Y up) → Blender's space after the glTF import (metres, +Z up).
fn to_blender(v: Vec3, scale: f32) -> String {
    format!("{},{},{}", v.x * scale, v.z * scale, -v.y * scale)
}

/// The render's arguments (Blender's after `--`): numbered frames named after `out` when
/// `sequence`.
fn cycles_args(prefs: &RenderPrefs, camera: &OrbitCamera, scene: &Path, out: &Path, sequence: bool) -> Vec<String> {
    let mut a: Vec<String> = vec![scene.display().to_string()];
    a.push(out.display().to_string());
    a.extend(["--samples".into(), prefs.samples.to_string(), "--size".into(), format!("{}x{}", prefs.width, prefs.height)]);
    a.extend(["--hdri".into(), prefs.lighting.clone(), "--fps".into(), prefs.fps.to_string()]);
    a.extend(["--gap".into(), prefs.gap_mm.to_string(), "--round".into(), prefs.round_ldu.to_string()]);
    a.extend(["--wear".into(), prefs.wear.to_string(), "--prints".into(), prefs.fingerprints.to_string()]);
    match prefs.camera.yaw_pitch() {
        // `--opt=value`: a value starting with '-' would otherwise read as an option.
        None => {
            a.extend([
                format!("--eye={}", to_blender(camera.eye(), METRES_PER_LDU)),
                format!("--target={}", to_blender(camera.target, METRES_PER_LDU)),
            ]);
            a.extend(["--fov".into(), camera.fov_y.to_degrees().to_string()]);
        }
        Some((yaw, pitch)) => {
            let dir = OrbitCamera { target: Vec3::ZERO, yaw, pitch, distance: 1.0, ..*camera }.eye();
            a.push(format!("--view-dir={}", to_blender(dir, 1.0)));
        }
    }
    if sequence {
        a.push("--sequence".into());
    }
    if prefs.animated() {
        a.extend(["--seconds".into(), prefs.seconds.to_string()]);
        if prefs.turntable {
            a.push("--turntable".into());
        }
    }
    // PNGs keep alpha; a video has none.
    if prefs.transparent && prefs.output != Output::Video {
        a.push("--transparent".into());
    }
    if !prefs.gpu {
        a.push("--cpu".into());
    }
    a
}

/// The phase Cycles draws in, from the renderer's `[phase] render`.
const RENDERING: &str = "Rendering:";
/// Shown in its place while the GPU gets ready: Metal builds the kernels on a Mac's first render,
/// which takes minutes at sample 0 and looks stuck. Later renders find them cached.
const PREPARING: &str = "Preparing the renderer. The first render can take a few minutes…";
/// Sample 0 for this long means the kernels are being built (a cached start is quicker).
const PREPARING_AFTER: Duration = Duration::from_secs(5);

pub(crate) enum Update {
    Phase(&'static str),
    /// Frames done, frames, sample, samples (of the frame being rendered).
    Progress(u32, u32, u32, u32),
    Log(String),
    Done(Result<Option<egui::ColorImage>, String>),
}

/// A render running in the background: export, then Blender.
pub struct RenderJob {
    pub out: PathBuf,
    pub output: Output,
    rx: Receiver<Update>,
    cancel: Arc<AtomicBool>,
    child: Arc<Mutex<Option<Child>>>,
    pub phase: &'static str,
    phase_since: Instant,
    /// The first render builds GPU kernels: Metal's, or Blender's (the built-in renderer ships its
    /// CUDA and HIP kernels ready, or draws on the CPU).
    builds_kernels: bool,
    progress: (u32, u32, u32, u32),
    /// The last lines Blender printed (shown when it fails).
    pub log: Vec<String>,
    pub started: Instant,
    pub finished: Option<Duration>,
    /// `Ok(())` once the file is written.
    pub result: Option<Result<(), String>>,
    pub preview: Option<egui::TextureHandle>,
    preview_image: Option<egui::ColorImage>,
    /// The Fast engine's pictures, drawn by the frame loop.
    pub fast: Option<crate::fast::FastDraw>,
}

impl std::fmt::Debug for RenderJob {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RenderJob").field("out", &self.out).field("phase", &self.phase).finish_non_exhaustive()
    }
}

impl Drop for RenderJob {
    /// Closing the app stops Blender too.
    fn drop(&mut self) {
        if self.running() {
            self.cancel();
        }
    }
}

impl RenderJob {
    #[allow(clippy::too_many_arguments)]
    pub fn start(
        job: ExportJob,
        prefs: &RenderPrefs,
        camera: OrbitCamera,
        cycles: Cycles,
        ffmpeg: Option<PathBuf>,
        out: PathBuf,
        lib: Arc<Library>,
        cache: Arc<MeshCache>,
    ) -> Self {
        let (tx, rx) = channel();
        let cancel = Arc::new(AtomicBool::new(false));
        let child = Arc::new(Mutex::new(None));
        let (c, ch, p, o) = (cancel.clone(), child.clone(), prefs.clone(), out.clone());
        let builds_kernels = prefs.gpu && (cfg!(target_os = "macos") || cycles.is_blender());
        std::thread::spawn(move || {
            let r = run(job, &p, &camera, &cycles, ffmpeg.as_deref(), &o, &lib, &cache, &c, &ch, &tx);
            let _ = tx.send(Update::Done(r));
        });
        Self {
            // Open and Show in folder take a sequence's first frame.
            out: if prefs.output == Output::Sequence { first_frame(&out) } else { out },
            output: prefs.output,
            rx,
            cancel,
            child,
            phase: "Preparing the model…",
            phase_since: Instant::now(),
            builds_kernels,
            progress: (0, 0, 0, 0),
            log: Vec::new(),
            started: Instant::now(),
            finished: None,
            result: None,
            preview: None,
            preview_image: None,
            fast: None,
        }
    }

    /// The same for the Fast engine: `base` is the model's parts as they stand.
    #[allow(clippy::too_many_arguments)]
    pub fn start_fast(
        job: ExportJob,
        prefs: &RenderPrefs,
        camera: OrbitCamera,
        base: Vec<kb_render::Instance>,
        ffmpeg: Option<PathBuf>,
        balls: Option<(crate::fast::BallClip, crate::ball_run::Recording)>,
        lib: Arc<Library>,
        out: PathBuf,
    ) -> Self {
        let (tx, rx) = channel();
        let cancel = Arc::new(AtomicBool::new(false));
        let child = Arc::new(Mutex::new(None));
        let fast = crate::fast::start(job, prefs, camera, base, &out, ffmpeg, balls, lib, cancel.clone(), tx);
        Self {
            out: if prefs.output == Output::Sequence { first_frame(&out) } else { out },
            output: prefs.output,
            rx,
            cancel,
            child,
            phase: "Drawing:",
            phase_since: Instant::now(),
            builds_kernels: false,
            progress: (0, 0, 0, 0),
            log: Vec::new(),
            started: Instant::now(),
            finished: None,
            result: None,
            preview: None,
            preview_image: None,
            fast: Some(fast),
        }
    }

    /// Takes the worker's news. Returns a finished still's image once, for a preview texture.
    pub fn poll(&mut self) -> Option<egui::ColorImage> {
        while let Ok(u) = self.rx.try_recv() {
            match u {
                Update::Phase(p) => (self.phase, self.phase_since) = (p, Instant::now()),
                Update::Progress(a, b, c, d) => self.progress = (a, b, c, d),
                Update::Log(l) => {
                    self.log.push(l);
                    if self.log.len() > 40 {
                        self.log.remove(0);
                    }
                }
                Update::Done(r) => {
                    self.finished = Some(self.started.elapsed());
                    match r {
                        Ok(img) => {
                            self.result = Some(Ok(()));
                            self.preview_image = img;
                        }
                        Err(e) => self.result = Some(Err(e)),
                    }
                }
            }
        }
        self.preview_image.take()
    }

    pub fn running(&self) -> bool {
        self.result.is_none()
    }

    /// 0..1 across all frames.
    pub fn fraction(&self) -> f32 {
        let (done, frames, sample, samples) = self.progress;
        if frames == 0 {
            return 0.0;
        }
        let part = if samples > 0 { sample as f32 / samples as f32 } else { 0.0 };
        ((done as f32 + part) / frames as f32).min(1.0)
    }

    pub fn progress_text(&self) -> String {
        let (done, frames, sample, samples) = self.progress;
        if self.builds_kernels && self.running() && preparing(self.phase, self.phase_since.elapsed(), self.progress) {
            return PREPARING.to_string();
        }
        match (self.output, frames) {
            (_, 0) => self.phase.to_string(),
            (Output::Still, _) if samples > 0 => format!("{} sample {sample} of {samples}", self.phase),
            (Output::Video | Output::Sequence, _) => format!("{} frame {} of {frames}", self.phase, (done + 1).min(frames)),
            _ => self.phase.to_string(),
        }
    }

    pub fn cancel(&self) {
        self.cancel.store(true, Ordering::Relaxed);
        if let Some(c) = self.child.lock().expect("poisoned").as_mut() {
            let _ = c.kill();
        }
    }
}

/// Whether Cycles is still getting ready: long in its render phase without a sample of the first frame.
fn preparing(phase: &str, waited: Duration, (done, _, sample, _): (u32, u32, u32, u32)) -> bool {
    phase == RENDERING && done == 0 && sample == 0 && waited >= PREPARING_AFTER
}

#[allow(clippy::too_many_arguments)]
fn run(
    job: ExportJob,
    prefs: &RenderPrefs,
    camera: &OrbitCamera,
    cycles: &Cycles,
    ffmpeg: Option<&Path>,
    out: &Path,
    lib: &Library,
    cache: &MeshCache,
    cancel: &AtomicBool,
    child: &Mutex<Option<Child>>,
    tx: &Sender<Update>,
) -> Result<Option<egui::ColorImage>, String> {
    // The timeline's camera track: each frame's eye and target, for Blender to key (not with a
    // turntable, or a view from a side).
    let path: Vec<String> = if prefs.animated() && !prefs.turntable && prefs.camera.yaw_pitch().is_none() {
        (0..prefs.frames() as usize)
            .map_while(|f| job.camera_at(f, camera))
            .map(|c| format!("[{},{}]", to_blender(c.eye(), METRES_PER_LDU), to_blender(c.target, METRES_PER_LDU)))
            .collect()
    } else {
        Vec::new()
    };
    let glb = job.run(lib, cache, cancel).ok_or("Cancelled")?;
    let dir = crate::cache_dir().join("render");
    std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let camera_path = dir.join("camera_path.json");
    let _ = std::fs::remove_file(&camera_path);
    if !path.is_empty() {
        std::fs::write(&camera_path, format!("[{}]", path.join(","))).map_err(|e| format!("{}: {e}", camera_path.display()))?;
    }
    let scene = dir.join("scene.glb");
    std::fs::write(&scene, glb).map_err(|e| format!("{}: {e}", scene.display()))?;
    let _ = std::fs::remove_file(out);
    // The built-in renderer writes no video: it renders the frames, and FFmpeg makes the video.
    let frames_dir = dir.join("frames");
    let via_frames = !cycles.is_blender() && prefs.output == Output::Video;
    if via_frames {
        ffmpeg.ok_or("A video needs FFmpeg: install it in the Render window, or render an image sequence")?;
        let _ = std::fs::remove_dir_all(&frames_dir);
        std::fs::create_dir_all(&frames_dir).map_err(|e| format!("{}: {e}", frames_dir.display()))?;
    }
    let target = if via_frames { frames_dir.join("frame.png") } else { out.to_path_buf() };

    let _ = tx.send(Update::Phase(if cycles.is_blender() { "Starting Blender…" } else { "Starting Cycles…" }));
    let mut cmd = Command::new(cycles.exe());
    if cycles.is_blender() {
        let script = dir.join("render_gltf.py");
        std::fs::write(&script, SCRIPT).map_err(|e| format!("{}: {e}", script.display()))?;
        cmd.args(["-b", "--factory-startup", "-P"]).arg(&script).arg("--");
    }
    let sequence = prefs.output == Output::Sequence || via_frames;
    cmd.args(cycles_args(prefs, camera, &scene, &target, sequence)).stdin(Stdio::null()).stdout(Stdio::piped()).stderr(Stdio::piped());
    if !path.is_empty() {
        cmd.arg(format!("--camera-path={}", camera_path.display()));
    }
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        cmd.creation_flags(CREATE_NO_WINDOW);
    }
    let mut c = cmd.spawn().map_err(|e| format!("Could not start {} ({}): {e}", cycles.name(), cycles.exe().display()))?;
    let (stdout, stderr) = (c.stdout.take(), c.stderr.take());
    *child.lock().expect("poisoned") = Some(c);
    if cancel.load(Ordering::Relaxed)
        && let Some(c) = child.lock().expect("poisoned").as_mut()
    {
        let _ = c.kill();
    }
    let err_tx = tx.clone();
    let errors = std::thread::spawn(move || {
        for line in stderr.into_iter().flat_map(|e| BufReader::new(e).lines().map_while(Result::ok)) {
            let _ = err_tx.send(Update::Log(line));
        }
    });
    for line in stdout.into_iter().flat_map(|o| BufReader::new(o).lines().map_while(Result::ok)) {
        if let Some(rest) = line.strip_prefix("[progress] ") {
            let n: Vec<u32> = rest.split_whitespace().filter_map(|x| x.parse().ok()).collect();
            if let [a, b, c, d] = n[..] {
                let _ = tx.send(Update::Progress(a, b, c, d));
            }
        } else if line.starts_with("[render] imported") {
            let _ = tx.send(Update::Phase("Setting up the scene…"));
        } else if line.starts_with("[phase] render") {
            let _ = tx.send(Update::Phase(RENDERING));
        }
        let _ = tx.send(Update::Log(line));
    }
    let _ = errors.join();
    let status = child.lock().expect("poisoned").take().map(|mut c| c.wait());
    // A sequence names its frames after its file; the first one shows it was written.
    let written = if sequence { first_frame(&target) } else { target.clone() };
    if cancel.load(Ordering::Relaxed) {
        return Err("Cancelled".into());
    }
    let who = if cycles.is_blender() { "Blender" } else { "The renderer" };
    match status {
        Some(Ok(s)) if s.success() && written.is_file() => {}
        Some(Ok(s)) => return Err(format!("{who} stopped ({s}) without writing {}.", written.display())),
        Some(Err(e)) => return Err(e.to_string()),
        None => return Err(format!("{who} did not run.")),
    }
    if via_frames {
        let _ = tx.send(Update::Phase("Making the video…"));
        encode_frames(ffmpeg.ok_or("no FFmpeg")?, &frames_dir, prefs, out, cancel)?;
        let _ = std::fs::remove_dir_all(&frames_dir);
    }
    Ok(if prefs.output == Output::Video { None } else { load_png(&written) })
}

/// The built-in renderer's frames (`frame_0000.png`, …) as an H.264 video.
fn encode_frames(ffmpeg: &Path, dir: &Path, prefs: &RenderPrefs, out: &Path, cancel: &AtomicBool) -> Result<(), String> {
    let mut video = crate::fast::VideoOut::open(ffmpeg, (prefs.width, prefs.height), prefs.fps, out, None)?;
    let mut n = 0;
    loop {
        let f = dir.join(format!("frame_{n:04}.png"));
        if !f.is_file() {
            break;
        }
        if cancel.load(Ordering::Relaxed) {
            return Err("Cancelled".into());
        }
        let (w, h, rgba) = read_png(&f).ok_or_else(|| format!("Could not read {}", f.display()))?;
        if (w, h) != (prefs.width as usize, prefs.height as usize) {
            return Err(format!("{} is {w}×{h}, not {}×{}", f.display(), prefs.width, prefs.height));
        }
        video.write(&rgba)?;
        n += 1;
    }
    if n == 0 {
        return Err("The renderer wrote no frames.".into());
    }
    video.finish()
}

/// A PNG as RGBA: width, height, pixels.
fn read_png(path: &Path) -> Option<(usize, usize, Vec<u8>)> {
    let file = std::fs::File::open(path).ok()?;
    let mut dec = png::Decoder::new(std::io::BufReader::new(file));
    dec.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
    let mut reader = dec.read_info().ok()?;
    let mut buf = vec![0; reader.output_buffer_size()?];
    let info = reader.next_frame(&mut buf).ok()?;
    let (w, h) = (info.width as usize, info.height as usize);
    let px = &buf[..info.buffer_size()];
    let rgba: Vec<u8> = match info.color_type {
        png::ColorType::Rgba => px.to_vec(),
        png::ColorType::Rgb => px.as_chunks::<3>().0.iter().flat_map(|c| [c[0], c[1], c[2], 255]).collect(),
        _ => return None,
    };
    Some((w, h, rgba))
}

/// The finished still, scaled down for the preview.
pub(crate) fn load_png(path: &Path) -> Option<egui::ColorImage> {
    let (w, h, rgba) = read_png(path)?;
    // Every `step`-th pixel: about 480 px wide is plenty for the dialog.
    let step = (w / 480).max(1);
    let (pw, ph) = (w / step, h / step);
    let mut small = Vec::with_capacity(pw * ph * 4);
    for y in 0..ph {
        for x in 0..pw {
            let i = ((y * step) * w + x * step) * 4;
            small.extend_from_slice(&rgba[i..i + 4]);
        }
    }
    Some(egui::ColorImage::from_rgba_unmultiplied([pw, ph], &small))
}

/// `--render out.png|out.mp4`: the Render dialog's job without the window, with the saved render
/// settings (the output kind follows the extension) and the `--yaw`/`--pitch`/`--zoom` view.
pub fn render_headless(lib: &Arc<Library>, args: &crate::Args, out: &Path) -> Result<(), String> {
    let mut prefs = crate::settings::Settings::load().render;
    prefs.output = match out.extension().and_then(|e| e.to_str()).map(str::to_ascii_lowercase).as_deref() {
        Some("mp4" | "mkv" | "webm") => Output::Video,
        _ => Output::Still,
    };
    if prefs.output == Output::Video {
        (prefs.width, prefs.height) = (prefs.width & !1, prefs.height & !1);
    }
    let ffmpeg = crate::fast::find_ffmpeg(prefs.ffmpeg.as_deref());
    if args.fast {
        return crate::headless::render_fast(lib, args, prefs, ffmpeg, out);
    }
    let cycles = find_cycles(&prefs).ok_or(
        "Cycles not found: no built-in renderer and no Blender (install it, or set BLENDER; or --fast draws with the app's own renderer)",
    )?;
    let balls = args.render_balls(&prefs);
    let (view, cache) = crate::export::load_posed(lib, &kb_sim::RunArgs { balls, ..args.run_args() })?;
    let mut camera = OrbitCamera::default();
    let (c, r) = view.bounds();
    camera.frame(c, r);
    camera.distance *= args.zoom;
    camera.yaw = args.yaw.unwrap_or(camera.yaw);
    camera.pitch = args.pitch.unwrap_or(camera.pitch);
    let moving = prefs.animated() && prefs.motion != Motion::Still;
    if moving && prefs.motion == Motion::Timeline {
        prefs.seconds = view.timeline.length;
    }
    let mut job = ExportJob::from_model(&view, if moving { prefs.seconds } else { 0.0 }, f64::from(prefs.fps));
    if moving && prefs.motion == Motion::Timeline {
        job.play_timeline(&view.timeline);
    }
    if let Some(b) = balls {
        if !moving && args.drive.is_none() {
            job.pose_by_timeline(&view.timeline);
        }
        match kb_sim::export::BallRunSpec::new(&view, lib, &cache, &crate::load_store(), b) {
            Some(spec) => job.run_balls(spec),
            None if args.play_balls.is_some() => return Err("the model cannot run balls: it has no mechanism".into()),
            None => {}
        }
    }
    println!(
        "render: {:?} {}x{}, {} samples, camera {:?}, {}",
        prefs.output,
        prefs.width,
        prefs.height,
        prefs.samples,
        prefs.camera,
        cycles.exe().display()
    );
    let j = RenderJob::start(job, &prefs, camera, cycles, ffmpeg, out.to_path_buf(), lib.clone(), Arc::new(cache));
    see_through(j, out, |_| std::thread::sleep(Duration::from_millis(200)))
}

/// Prints how the job gets on until it ends, `wait`ing (or drawing) between looks.
pub fn see_through(mut j: RenderJob, out: &Path, mut wait: impl FnMut(&mut RenderJob)) -> Result<(), String> {
    let mut last = String::new();
    while j.running() {
        wait(&mut j);
        j.poll();
        let text = format!("{} ({:.0}%)", j.progress_text(), j.fraction() * 100.0);
        if text != last {
            println!("render: {text}");
            last = text;
        }
    }
    match j.result.take() {
        Some(Ok(())) => {
            println!("render: wrote {} in {}", out.display(), clock(j.finished.unwrap_or_default()));
            Ok(())
        }
        Some(Err(e)) => Err(format!("{e}\n{}", j.log.join("\n"))),
        None => Err("render stopped".into()),
    }
}

/// Opens a file with its usual app, or shows it in the file manager.
pub fn reveal(path: &Path, open: bool) {
    let r = if cfg!(windows) {
        if open {
            Command::new("explorer").arg(path).spawn()
        } else {
            Command::new("explorer").arg(format!("/select,{}", path.display())).spawn()
        }
    } else if cfg!(target_os = "macos") {
        let mut c = Command::new("open");
        if !open {
            c.arg("-R");
        }
        c.arg(path).spawn()
    } else {
        Command::new("xdg-open").arg(if open { path } else { path.parent().unwrap_or(path) }).spawn()
    };
    if let Err(e) = r {
        eprintln!("could not open {}: {e}", path.display());
    }
}

/// What the dialog asks the app to do.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RenderAction {
    Start,
    Cancel,
    /// Close the finished job's window.
    Dismiss,
    ChooseBlender,
    /// The renderer choice changed: look for it again.
    FindCycles,
    ChooseFfmpeg,
    InstallFfmpeg,
    CancelInstall,
    Open,
    ShowInFolder,
}

/// What the model offers a video.
#[derive(Debug, Clone, Copy)]
pub struct ModelInfo {
    pub loaded: bool,
    pub has_mechanism: bool,
    pub has_motors: bool,
    pub running: bool,
    /// The timeline's length (s), when there is a mechanism.
    pub timeline_length: Option<f64>,
}

/// The Render window. It does not block the 3D view, so the camera can be moved while it is open
/// (for "Current view").
#[allow(clippy::too_many_arguments)]
pub fn window(
    ctx: &egui::Context,
    open: &mut bool,
    p: &mut RenderPrefs,
    cycles: Option<&Cycles>,
    ffmpeg: Option<&Path>,
    install: Option<&crate::ffmpeg_install::Install>,
    model: ModelInfo,
    job: Option<&RenderJob>,
) -> Option<RenderAction> {
    let mut act = None;
    let busy = job.is_some_and(RenderJob::running);
    let right = ctx.content_rect().right();
    egui::Window::new("Render").frame(crate::kit::window_frame()).open(open).resizable(false).default_width(340.0).default_pos([right - 380.0, 80.0]).show(ctx, |ui| {
        ui.add_enabled_ui(!busy, |ui| {
            ui.horizontal(|ui| {
                ui.selectable_value(&mut p.output, Output::Still, "Still image");
                ui.selectable_value(&mut p.output, Output::Video, "Video");
                ui.selectable_value(&mut p.output, Output::Sequence, "Image sequence")
                    .on_hover_text("The video's frames as numbered PNG images (model_0000.png, …), transparent if chosen");
            });
            ui.horizontal(|ui| {
                ui.label("Engine");
                ui.selectable_value(&mut p.engine, Engine::Fast, "Fast")
                    .on_hover_text("The Rendered view's look, drawn by this app: seconds, and no Blender needed");
                ui.selectable_value(&mut p.engine, Engine::Cycles, "Cycles").on_hover_text("The Cycles path tracer: the best picture, and minutes");
            });
            let fast = p.engine == Engine::Fast;
            // Wear and fingerprints are the Blender script's.
            let blender_runs = cycles.is_some_and(Cycles::is_blender);
            if !fast {
                ui.horizontal(|ui| {
                    ui.label("Renderer");
                    let a = ui
                        .selectable_value(&mut p.use_blender, false, "Built in")
                        .on_hover_text("Cycles as it comes with this app: nothing else to install");
                    let b = ui
                        .selectable_value(&mut p.use_blender, true, "Blender")
                        .on_hover_text("Cycles in Blender, if you have it: adds wear and fingerprints, and OptiX on NVIDIA cards");
                    if a.changed() || b.changed() {
                        act = Some(RenderAction::FindCycles);
                    }
                });
            }
            ui.add_space(4.0);
            egui::Grid::new("render settings").num_columns(2).spacing([12.0, 6.0]).show(ui, |ui| {
                ui.label("Camera");
                egui::ComboBox::from_id_salt("render camera").selected_text(p.camera.label()).show_ui(ui, |ui| {
                    for v in CameraView::ALL {
                        ui.selectable_value(&mut p.camera, v, v.label());
                    }
                });
                ui.end_row();
                if p.camera == CameraView::Current {
                    ui.label("");
                    ui.weak("What the 3D view shows; move it with this window open.");
                    ui.end_row();
                }

                if p.animated() {
                    ui.label("Motion");
                    ui.add_enabled_ui(model.has_mechanism, |ui| {
                        let text = |m: Motion| match m {
                            Motion::Timeline => "The timeline",
                            Motion::AsNow => "As it runs now",
                            Motion::Still => "None",
                        };
                        egui::ComboBox::from_id_salt("render motion").selected_text(text(p.motion)).show_ui(ui, |ui| {
                            for m in [Motion::Timeline, Motion::AsNow, Motion::Still] {
                                ui.selectable_value(&mut p.motion, m, text(m));
                            }
                        });
                    });
                    ui.end_row();
                    if model.has_mechanism && p.motion == Motion::Timeline && !model.has_motors && !model.running {
                        ui.label("");
                        ui.colored_label(ui.visuals().warn_fg_color, "Nothing on the timeline drives it: add a track, or use a turntable.");
                        ui.end_row();
                    }
                    // A video of the timeline is one loop of it.
                    let timeline = model.timeline_length.filter(|_| model.has_mechanism && p.motion == Motion::Timeline);
                    if let Some(len) = timeline {
                        p.seconds = len;
                    }
                    if model.has_mechanism {
                        ui.label("Balls");
                        ui.add_enabled_ui(p.motion != Motion::Still, |ui| {
                            ui.checkbox(&mut p.balls, "Run balls through it").on_hover_text(
                                "Pours where you set under Simulate balls, from the start of the video, with its Loop, Batch and number of balls, and the ball settings",
                            );
                        });
                        ui.end_row();
                    }
                    ui.label("Turntable");
                    ui.checkbox(&mut p.turntable, "Orbit the camera once")
                        .on_hover_text("The camera circles the model over the video, so it loops");
                    ui.end_row();
                    ui.label("Length");
                    ui.horizontal(|ui| {
                        if timeline.is_some() {
                            ui.label(format!("{:.1} s", p.seconds)).on_hover_text("One loop of the timeline (set its length there)");
                        } else {
                            ui.add(egui::DragValue::new(&mut p.seconds).speed(0.1).range(0.5..=120.0).suffix(" s"));
                        }
                        egui::ComboBox::from_id_salt("render fps").selected_text(format!("{} fps", p.fps)).width(70.0).show_ui(ui, |ui| {
                            for f in [24, 25, 30, 50, 60] {
                                ui.selectable_value(&mut p.fps, f, format!("{f} fps"));
                            }
                        });
                    });
                    ui.end_row();
                }

                ui.label("Size");
                ui.horizontal(|ui| {
                    let name = SIZES.iter().find(|s| (s.1, s.2) == (p.width, p.height)).map_or("Custom", |s| s.0);
                    egui::ComboBox::from_id_salt("render size").selected_text(name).width(80.0).show_ui(ui, |ui| {
                        for (n, w, h) in SIZES {
                            if ui.selectable_label((w, h) == (p.width, p.height), format!("{n}  {w}×{h}")).clicked() {
                                (p.width, p.height) = (w, h);
                            }
                        }
                    });
                    ui.add(egui::DragValue::new(&mut p.width).range(16..=8192));
                    ui.label("×");
                    ui.add(egui::DragValue::new(&mut p.height).range(16..=8192));
                });
                ui.end_row();
                if p.output == Output::Video {
                    // H.264 wants even sizes.
                    p.width &= !1;
                    p.height &= !1;
                }

                if fast {
                    ui.label("Quality");
                    let name = FAST_QUALITY.iter().find(|q| q.1 == p.passes).map_or("Custom", |q| q.0);
                    egui::ComboBox::from_id_salt("render fast quality").selected_text(name).show_ui(ui, |ui| {
                        for (n, passes) in FAST_QUALITY {
                            ui.selectable_value(&mut p.passes, passes, format!("{n}  ({passes} passes)"));
                        }
                    });
                    ui.end_row();
                    ui.label("Lighting");
                    ui.weak("As in View › Rendered");
                    ui.end_row();
                }
                if !fast {
                ui.label("Quality");
                ui.horizontal(|ui| {
                    let name = QUALITY.iter().find(|q| q.1 == p.samples).map_or("Custom", |q| q.0);
                    egui::ComboBox::from_id_salt("render quality").selected_text(name).width(80.0).show_ui(ui, |ui| {
                        for (n, s) in QUALITY {
                            ui.selectable_value(&mut p.samples, s, format!("{n}  ({s} samples)"));
                        }
                    });
                    ui.add(egui::DragValue::new(&mut p.samples).range(1..=16384).suffix(" samples"))
                        .on_hover_text("Rays per pixel. More is cleaner and slower; the result is denoised either way.");
                });
                ui.end_row();

                ui.label("Lighting");
                egui::ComboBox::from_id_salt("render light").selected_text(capitalise(&p.lighting)).show_ui(ui, |ui| {
                    for l in LIGHTING {
                        ui.selectable_value(&mut p.lighting, l.to_string(), capitalise(l));
                    }
                });
                ui.end_row();
                }
                ui.label("Gaps");
                ui.add(egui::DragValue::new(&mut p.gap_mm).range(0.0..=1.0).speed(0.01).suffix(" mm")).on_hover_text(
                    "Each part a little smaller, so a fine line shows where parts meet, as between real bricks (about 0.2 mm). 0: no gaps.",
                );
                ui.end_row();
                ui.label("Rounded edges");
                ui.add(egui::DragValue::new(&mut p.round_ldu).range(0.0..=3.0).speed(0.05).suffix(" LDU"))
                    .on_hover_text("How round the edges look in the light (0.5 LDU is 0.2 mm). 0: the sharp edges of the LDraw parts.");
                ui.end_row();
                if !fast {
                ui.label("Wear");
                ui.add_enabled(blender_runs, egui::Slider::new(&mut p.wear, 0.0..=1.0).custom_formatter(off_or_amount))
                    .on_hover_text("Real parts are not flawless: the gloss varies in patches and the surface has a faint grain. Off: factory new.")
                    .on_disabled_hover_text("With Blender as the renderer");
                ui.end_row();
                ui.label("Fingerprints");
                ui.add_enabled(blender_runs, egui::Slider::new(&mut p.fingerprints, 0.0..=1.0).custom_formatter(off_or_amount))
                    .on_hover_text("How strong the smudged fingerprints on some parts are. They lie flat on each face and dull the gloss where they are. Off: none.")
                    .on_disabled_hover_text("With Blender as the renderer");
                ui.end_row();
                ui.label("Background");
                ui.add_enabled_ui(p.output != Output::Video, |ui| {
                    ui.checkbox(&mut p.transparent, "Transparent").on_hover_text("PNG with alpha; the floor only keeps the shadows");
                });
                ui.end_row();
                ui.label("Device");
                ui.checkbox(&mut p.gpu, "Use the GPU").on_hover_text("CUDA, HIP or Metal when available (OptiX too in Blender); otherwise the CPU");
                ui.end_row();
                }
            });
        });

        ui.separator();
        let fast = p.engine == Engine::Fast;
        // The Fast engine and the built-in renderer hand their frames to FFmpeg.
        let needs_ffmpeg = p.output == Output::Video && (fast || !cycles.is_some_and(Cycles::is_blender));
        if needs_ffmpeg {
            ui.horizontal(|ui| match ffmpeg {
                Some(f) => {
                    ui.weak(format!("FFmpeg: {}", f.display()));
                }
                None => {
                    ui.colored_label(ui.visuals().warn_fg_color, "A video needs FFmpeg; an image sequence doesn't.");
                }
            });
            use crate::ffmpeg_install::{BUILD, Stage};
            let stage = install.map(crate::ffmpeg_install::Install::stage);
            match &stage {
                Some(Stage::Downloading(done)) => {
                    let size = BUILD.map_or(1, |b| b.size);
                    ui.add(egui::ProgressBar::new(*done as f32 / size as f32).text(format!("Downloading FFmpeg: {} of {} MB", done / 1_000_000, size / 1_000_000)));
                }
                Some(Stage::Unpacking) => {
                    ui.add(egui::ProgressBar::new(1.0).text("Unpacking FFmpeg…"));
                }
                Some(Stage::Failed(e)) if e != "Cancelled" => {
                    ui.colored_label(ui.visuals().warn_fg_color, e);
                }
                _ => {}
            }
            ui.horizontal(|ui| {
                if install.is_some_and(crate::ffmpeg_install::Install::running) {
                    if ui.small_button("Cancel").clicked() {
                        act = Some(RenderAction::CancelInstall);
                    }
                } else if ffmpeg.is_none() {
                    if let Some(build) = BUILD {
                        let label = format!("Install FFmpeg ({} MB)", build.size / 1_000_000);
                        if ui
                            .add_enabled(!busy, egui::Button::new(label))
                            .on_hover_text("Downloads an LGPL build of FFmpeg, checks it, and keeps it with the app's own files")
                            .clicked()
                        {
                            act = Some(RenderAction::InstallFfmpeg);
                        }
                    } else {
                        ui.hyperlink_to("Get FFmpeg", "https://ffmpeg.org/download.html");
                    }
                }
                if ui.add_enabled(!busy, egui::Button::new("Choose FFmpeg…").small()).clicked() {
                    act = Some(RenderAction::ChooseFfmpeg);
                }
            });
        }
        if !fast {
        ui.horizontal(|ui| match cycles {
            Some(Cycles::Builtin(_)) => {
                ui.weak("Cycles 5.3, built in").on_hover_text("Cycles, the open-source path tracer from Blender, does the rendering");
            }
            Some(Cycles::Blender(b)) => {
                let text = if p.use_blender { format!("Blender: {}", b.display()) } else { format!("Built-in renderer missing; Blender: {}", b.display()) };
                ui.weak(text).on_hover_text("Cycles, the open-source path tracer in Blender, does the rendering");
            }
            None => {
                ui.colored_label(ui.visuals().warn_fg_color, if p.use_blender { "Blender not found." } else { "No renderer: this build has none, and Blender is not found." });
                ui.hyperlink_to("Get Blender", "https://www.blender.org/download/");
            }
        });
        if (p.use_blender || cycles.is_none()) && ui.add_enabled(!busy, egui::Button::new("Choose Blender…").small()).clicked() {
            act = Some(RenderAction::ChooseBlender);
        }
        }
        ui.add_space(4.0);

        let ready = (fast || cycles.is_some()) && (!needs_ffmpeg || ffmpeg.is_some());
        let can = model.loaded && ready && !busy;
        let label = match p.output {
            Output::Still => "Render image…".to_string(),
            Output::Video => format!("Render video ({} frames)…", p.frames()),
            Output::Sequence => format!("Render {} frames…", p.frames()),
        };
        if ui
            .add_enabled(can, egui::Button::new(egui::RichText::new(label).strong()))
            .on_disabled_hover_text(if cycles.is_some() || fast { "Open a model first; a video needs FFmpeg too" } else { "Open a model and install Blender first" })
            .clicked()
        {
            act = Some(RenderAction::Start);
        }

        if let Some(j) = job {
            ui.separator();
            job_ui(ui, j, &mut act);
        }
    });
    act
}

fn job_ui(ui: &mut egui::Ui, j: &RenderJob, act: &mut Option<RenderAction>) {
    let name = j.out.file_name().map_or_else(String::new, |n| n.to_string_lossy().into_owned());
    match &j.result {
        None => {
            ui.label(format!("Rendering {name}"));
            ui.add(egui::ProgressBar::new(j.fraction()).show_percentage());
            ui.horizontal(|ui| {
                ui.weak(format!("{}  ·  {}", j.progress_text(), clock(j.started.elapsed())));
                if ui.button("Cancel").clicked() {
                    *act = Some(RenderAction::Cancel);
                }
            });
        }
        Some(Ok(())) => {
            ui.label(format!("Done: {name} in {}", clock(j.finished.unwrap_or_default())));
            if let Some(t) = &j.preview {
                let w = ui.available_width().min(t.size_vec2().x);
                ui.add(egui::Image::new(t).max_width(w).corner_radius(4.0));
            }
            ui.horizontal(|ui| {
                if ui.button("Open").clicked() {
                    *act = Some(RenderAction::Open);
                }
                if ui.button("Show in folder").clicked() {
                    *act = Some(RenderAction::ShowInFolder);
                }
                if ui.button("Clear").clicked() {
                    *act = Some(RenderAction::Dismiss);
                }
            });
        }
        Some(Err(e)) => {
            ui.colored_label(ui.visuals().error_fg_color, e);
            if !j.log.is_empty() {
                egui::CollapsingHeader::new("Renderer output").show(ui, |ui| {
                    egui::ScrollArea::vertical().max_height(160.0).show(ui, |ui| {
                        ui.monospace(j.log.join("\n"));
                    });
                });
            }
            if ui.button("Clear").clicked() {
                *act = Some(RenderAction::Dismiss);
            }
        }
    }
}

/// A 0–1 slider's value as shown: "Off" at 0.
fn off_or_amount(v: f64, _: std::ops::RangeInclusive<usize>) -> String {
    if v == 0.0 { "Off".into() } else { format!("{v:.2}") }
}

fn capitalise(s: &str) -> String {
    let mut c = s.chars();
    c.next().map_or_else(String::new, |f| f.to_uppercase().chain(c).collect())
}

fn clock(d: Duration) -> String {
    let s = d.as_secs();
    format!("{}:{:02}", s / 60, s % 60)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn camera_maps_into_blender_space() {
        // LDraw −Y (up) is Blender +Z; LDraw −Z (the model's front) is Blender −Y.
        assert_eq!(to_blender(Vec3::new(1.0, -2.0, -3.0), 1.0), "1,-3,2");
        let front = OrbitCamera { target: Vec3::ZERO, yaw: std::f32::consts::PI, pitch: 0.0, distance: 1.0, ..Default::default() }.eye();
        assert!(front.z < -0.99, "the front view looks from −Z");
    }

    #[test]
    fn prefs_round_trip_and_fill_defaults() {
        let p = RenderPrefs { output: Output::Video, camera: CameraView::Top, samples: 32, ..Default::default() };
        let text = ron::to_string(&p).unwrap();
        assert_eq!(ron::from_str::<RenderPrefs>(&text).unwrap(), p);
        assert_eq!(ron::from_str::<RenderPrefs>("()").unwrap(), RenderPrefs::default());
    }

    #[test]
    fn the_frame_fits_the_view_and_the_camera_follows_it() {
        let view = egui::Rect::from_min_size(egui::Pos2::ZERO, egui::vec2(1000.0, 500.0));
        let wide = RenderPrefs { width: 4000, height: 1000, ..Default::default() };
        assert_eq!(frame_in(view, &wide).size(), egui::vec2(1000.0, 250.0));
        let tall = RenderPrefs { width: 1000, height: 1000, ..Default::default() };
        assert_eq!(frame_in(view, &tall).size(), egui::vec2(500.0, 500.0));
        let cam = OrbitCamera::default();
        assert_eq!(framed(cam, 2.0, &tall).fov_y, cam.fov_y, "narrower than the view: the view's angle");
        // A frame half the view's height sees half as far up and down.
        let f = framed(cam, 2.0, &wide).fov_y;
        assert!(((f / 2.0).tan() - (cam.fov_y / 2.0).tan() / 2.0).abs() < 1e-5);
    }

    #[test]
    fn a_sequence_is_animated_png_frames_named_after_the_output() {
        let p = RenderPrefs { output: Output::Sequence, transparent: true, ..Default::default() };
        let a = cycles_args(&p, &OrbitCamera::default(), Path::new("m.glb"), Path::new("o.png"), true);
        assert!(["--sequence", "--seconds", "--transparent"].iter().all(|f| a.iter().any(|x| x == f)), "{a:?}");
        let v = RenderPrefs { output: Output::Video, transparent: true, ..Default::default() };
        let a = cycles_args(&v, &OrbitCamera::default(), Path::new("m.glb"), Path::new("o.mp4"), false);
        assert!(!a.iter().any(|x| x == "--transparent" || x == "--sequence"), "a video has no alpha: {a:?}");
        assert_eq!(first_frame(Path::new("out/arm.png")), Path::new("out/arm_0000.png"));
    }

    #[test]
    fn a_long_wait_for_the_first_sample_says_the_renderer_is_getting_ready() {
        let long = PREPARING_AFTER;
        assert!(preparing(RENDERING, long, (0, 1, 0, 128)));
        assert!(preparing(RENDERING, long, (0, 0, 0, 0)), "before the renderer's first progress line");
        assert!(!preparing(RENDERING, Duration::from_secs(1), (0, 1, 0, 128)), "a cached start");
        assert!(!preparing(RENDERING, long, (0, 1, 1, 128)), "drawing");
        assert!(!preparing(RENDERING, long, (1, 60, 0, 128)), "between a video's frames");
        assert!(!preparing("Setting up the scene…", long, (0, 0, 0, 0)));
    }

    #[test]
    fn finds_versions_in_folder_names() {
        assert_eq!(version_of("Blender 4.2"), (4, 2));
        assert_eq!(version_of("Blender 5.10"), (5, 10));
        assert!(version_of("Blender 4.5") > version_of("Blender 4.2"));
    }

    #[test]
    fn command_line_carries_the_view() {
        let p = RenderPrefs::default();
        let cam = OrbitCamera::default();
        let a = cycles_args(&p, &cam, Path::new("m.glb"), Path::new("o.png"), false);
        assert!(a.iter().any(|x| x.starts_with("--eye=")) && a.iter().any(|x| x == "--fov"));
        let p = RenderPrefs { camera: CameraView::Front, output: Output::Video, turntable: true, ..Default::default() };
        let a = cycles_args(&p, &cam, Path::new("m.glb"), Path::new("o.mp4"), false);
        assert!(
            a.iter().any(|x| x.starts_with("--view-dir=-")) && a.iter().any(|x| x == "--turntable") && a.iter().any(|x| x == "--seconds")
        );
    }
}
