//! The help clips, recorded by the app itself (`data/help/clips.ron`).
//!
//! `--record-clip <id>` opens the clip's model from `data/help/models/` in a window, waits for it
//! to settle, runs its UI actions (`--ui-actions`, plus `wait:S`, `caption:text`,
//! `camera:yaw;pitch;zoom` and `point:x;y`, a pointer resting at that share of the recorded cut)
//! and captures the view as it goes: a 16:9 cut from the bottom of the
//! viewport (its banners and shortcut bar in), scaled to [`WIDTH`], at [`FPS`]. It runs on for the recipe's `tail` after the last
//! action, then writes `data/help/clips/<id>.gif` and exits. `--record-clips all` (or `a,b`) runs
//! each recipe in its own process, so every clip starts from a fresh window.
//!
//! With `KB_CLIP_FRAMES=<dir>` every 10th frame is also saved there as PNG, to look at.
//!
//! `--record-tutorial <id>` records a tutorial (`data/tutorials/<id>.ron`, [`crate::tutorial`])
//! the same way, with three differences: the whole window is recorded, each frame goes straight
//! to FFmpeg as an MP4 (`<out>/<id>/video.mp4`), and time is the **recorded clock**: every frame
//! is one frame of the video ([`TUTORIAL_FPS`]), and the simulation, `wait:` and egui's
//! animations all step by it, so a slow frame makes a slow recording, not a jerky video. Each
//! step's start and end go to `<out>/<id>/timing.ron` for the chapters and subtitles.
//!
//! The written tutorial comes from the same run: the last frame of each step is its still
//! (`img/NN.png`), and the step the recipe names (default the last) gets one more frame with the
//! title drawn over the view, which becomes `thumbnail.png` (1280 x 720) and is left out of the
//! video. With the video: `title.txt` and `description.txt` for YouTube, and `tutorial.md`.
//! Then `subtitles.vtt` (each step's text over its span) and the MP4's own chapters, one per
//! step, added by FFmpeg after the video is written.

use kb_render::wgpu;
use std::path::{Path, PathBuf};
use std::time::Instant;

/// The clip's width (pixels); the height follows (16:9).
const WIDTH: u32 = 560;
/// Frames a second captured.
const FPS: f64 = 12.5;
/// Frames the model rests after loading before the actions start.
const SETTLE: u32 = 45;
/// The longest a clip runs (seconds), whatever its actions.
const MAX_SECS: f64 = 30.0;
/// A tutorial's frames a second.
pub const TUTORIAL_FPS: u32 = 30;
/// The longest a tutorial runs (recorded seconds).
const TUTORIAL_MAX_SECS: f64 = 20.0 * 60.0;
/// Recorded seconds after a tutorial's last action.
const TUTORIAL_TAIL: f64 = 1.5;
/// A YouTube thumbnail's size.
const THUMB_SIZE: (u32, u32) = (1280, 720);

/// Runs `--record-clip` for each recipe named (`all`: every one), one process each.
pub fn record_all(which: &str, library: Option<&Path>) -> Result<(), String> {
    let specs = crate::help::clip_specs()?;
    let exe = std::env::current_exe().map_err(|e| e.to_string())?;
    let mut failed = Vec::new();
    for s in specs.iter().filter(|s| which == "all" || which.split(',').any(|w| w.trim() == s.id)) {
        println!("recording {}…", s.id);
        let mut cmd = std::process::Command::new(&exe);
        cmd.args(["--record-clip", &s.id]);
        if let Some(l) = library {
            cmd.arg("--library").arg(l);
        }
        match cmd.status() {
            Ok(st) if st.success() => {}
            _ => failed.push(s.id.clone()),
        }
    }
    if failed.is_empty() { Ok(()) } else { Err(format!("failed: {}", failed.join(", "))) }
}

/// One clip being recorded.
pub struct Recorder {
    pub spec: crate::help::ClipSpec,
    out: PathBuf,
    /// Frames the model has been ready.
    ready_frames: u32,
    started: Option<Instant>,
    /// When the actions ran out (seconds, [`Self::now`]).
    finished: Option<f64>,
    /// Holding the queue (`wait:`) until then (seconds, [`Self::now`]).
    wait_until: Option<f64>,
    /// Recording a tutorial: the video and its clock.
    tutorial: Option<Tutorial>,
    caption: Option<String>,
    /// Where the pointer rests (shares of the cut), and the cut (physical pixels).
    pointer: Option<(f32, f32)>,
    cut: Option<(u32, u32, u32, u32)>,
    view: Option<kb_render::Viewport>,
    last: Option<Instant>,
    pending: Option<Pending>,
    frames: Vec<(Instant, Vec<u8>)>,
    size: (u32, u32),
    dump: Option<PathBuf>,
    /// `camera-to:` or `orbit:` under way.
    camera_move: Option<CameraMove>,
}

/// The camera travelling between two views over `secs` (recorded seconds from `start`); the
/// queue goes on meanwhile, so the model can play as the camera moves.
#[derive(Clone, Copy)]
struct CameraMove {
    from: kb_render::OrbitCamera,
    to: kb_render::OrbitCamera,
    start: f64,
    secs: f64,
    /// Eased in and out (else at one speed, for a turntable).
    smooth: bool,
}

/// `camera-to:yaw;pitch;zoom;secs` or `orbit:degrees;secs[;smooth]`: the move's seconds and
/// whether it eases; `None`: not a move.
pub fn camera_move_secs(a: &str) -> Option<(f64, bool)> {
    let num = |s: &str| s.trim().parse::<f64>().ok();
    if let Some(spec) = a.strip_prefix("camera-to:") {
        let v: Vec<&str> = spec.split(';').collect();
        return match v[..] {
            [y, p, z, s] if [y, p, z].iter().all(|x| num(x).is_some()) => num(s).map(|s| (s, true)),
            _ => None,
        };
    }
    let spec = a.strip_prefix("orbit:")?;
    match spec.split(';').collect::<Vec<_>>()[..] {
        [d, s] if num(d).is_some() => num(s).map(|s| (s, false)),
        [d, s, "smooth"] if num(d).is_some() => num(s).map(|s| (s, true)),
        _ => None,
    }
}

/// A tutorial being recorded.
struct Tutorial {
    ffmpeg: PathBuf,
    /// `<out>/<id>`.
    dir: PathBuf,
    /// The video's size; the window's frames are fitted into it.
    size: (u32, u32),
    /// Opened with the first frame, when its size is known.
    video: Option<crate::fast::VideoOut>,
    /// Frames drawn since the window opened, and when the recording started (in frames).
    ticks: u64,
    start_tick: u64,
    /// Frames written to the video.
    written: u64,
    /// Each step's title and start (recorded seconds).
    titles: Vec<String>,
    starts: Vec<(usize, f64)>,
    /// Each step's end (recorded seconds).
    ends: Vec<(usize, f64)>,
    /// What went wrong writing the video, reported at the end.
    error: Option<String>,
    /// The cursor, keycaps, caption and cards drawn over the app.
    overlay: crate::tutorial_overlay::Overlay,
    /// The action the cursor last travelled for, and the last one whose keys were shown.
    travelled: Option<String>,
    noted: Option<String>,
    /// Points per pixel of the last frame.
    ppp: f32,
    recipe: crate::tutorial::Recipe,
    /// The step under way, and the last frame written (for its still).
    current: Option<usize>,
    last: Option<((u32, u32), Vec<u8>)>,
    /// Each step's still, relative to `dir` (`img/01.png`).
    stills: Vec<Option<String>>,
    /// The step whose end is the thumbnail; the queue held while its frame is drawn and taken.
    thumb_step: usize,
    thumb: Thumb,
    /// Frames drawn but left out of the video (the thumbnail's): the clock skips them.
    skipped: u64,
    /// `--no-captions`: no caption, title card or end card.
    plain: bool,
    /// `--no-cursor`: no cursor, clicks or keys (a showcase shot: only the model moving).
    no_cursor: bool,
}

/// The thumbnail's frame: not yet, being drawn this frame, done.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Thumb {
    Waiting,
    Due,
    Drawn,
    Taken,
}

/// `timing.ron`: when each step runs in the video.
#[derive(serde::Serialize)]
struct Timing {
    duration: f64,
    fps: u32,
    steps: Vec<StepTime>,
}

#[derive(serde::Serialize)]
struct StepTime {
    title: String,
    start: f64,
    end: f64,
}

/// A frame copied off the GPU, to be read after the submit.
struct Pending {
    buf: wgpu::Buffer,
    row: u32,
    size: (u32, u32),
}

impl Recorder {
    /// The recipe `id`; the model path to open is `spec.model` under `data/help/models/`.
    pub fn new(id: &str) -> Result<(Self, PathBuf), String> {
        let spec = crate::help::clip_specs()?.into_iter().find(|s| s.id == id).ok_or_else(|| format!("no clip recipe {id}"))?;
        let dir = crate::help::dir().ok_or("no data folder")?;
        let model = dir.join("models").join(&spec.model);
        let out = dir.join("clips").join(format!("{id}.gif"));
        let mut r = Self::with_spec(spec, out);
        r.dump = std::env::var_os("KB_CLIP_FRAMES").map(PathBuf::from);
        Ok((r, model))
    }

    fn with_spec(spec: crate::help::ClipSpec, out: PathBuf) -> Self {
        Self {
            spec,
            out,
            ready_frames: 0,
            started: None,
            finished: None,
            wait_until: None,
            tutorial: None,
            caption: None,
            pointer: None,
            cut: None,
            view: None,
            last: None,
            pending: None,
            frames: Vec::new(),
            size: (0, 0),
            dump: None,
            camera_move: None,
        }
    }

    /// The recipe moves the camera itself (`camera-to:`, `orbit:`): the model's camera track is
    /// not followed.
    pub fn moves_camera(&self) -> bool {
        self.spec.actions.iter().any(|a| camera_move_secs(a).is_some())
    }

    /// Starts the camera moving from `from` to `to` over `secs`.
    pub fn move_camera(&mut self, from: kb_render::OrbitCamera, to: kb_render::OrbitCamera, secs: f64, smooth: bool) {
        self.camera_move = Some(CameraMove { from, to, start: self.now(), secs: secs.max(0.0), smooth });
    }

    /// The camera where a move under way has it now (nothing when none is).
    pub fn step_camera(&mut self, camera: &mut kb_render::OrbitCamera) {
        let Some(mv) = self.camera_move else { return };
        let k = if mv.secs <= 0.0 { 1.0 } else { ((self.now() - mv.start) / mv.secs).clamp(0.0, 1.0) };
        let e = if mv.smooth { k * k * (3.0 - 2.0 * k) } else { k } as f32;
        let lerp = |a: f32, b: f32| a + (b - a) * e;
        camera.target = mv.from.target + (mv.to.target - mv.from.target) * e;
        camera.yaw = lerp(mv.from.yaw, mv.to.yaw);
        camera.pitch = lerp(mv.from.pitch, mv.to.pitch);
        // Zoom evenly: the same share closer each frame, not the same distance.
        camera.distance = mv.from.distance * (mv.to.distance / mv.from.distance.max(1e-6)).powf(e);
        if k >= 1.0 {
            self.camera_move = None;
        }
    }

    /// The tutorial `id`, recorded into `<out>/<id>/` at `size`; the model path to open.
    /// `which` is a tutorial's id, or a recipe file kept elsewhere (`docs/video/0.3.0/01-build.ron`:
    /// its id is the file's name, its model under its own folder or `data/help/models/`). `plain`
    /// leaves out the caption and the title and end cards (a video narrated over), keeping the
    /// cursor and the keys; `no_cursor` leaves those out too.
    pub fn tutorial(which: &str, out: &Path, size: (u32, u32), plain: bool, no_cursor: bool) -> Result<(Self, PathBuf), String> {
        let (path, id) = crate::tutorial::recipe_path(which)?;
        let id = id.as_str();
        let recipe = crate::tutorial::load(&path)?;
        let models = crate::tutorial::models_for(&path, &recipe)?;
        let problems = recipe.problems(&models);
        if !problems.is_empty() {
            return Err(format!("{}: {}", path.display(), problems.join("; ")));
        }
        let ffmpeg = crate::fast::find_ffmpeg(None).ok_or("FFmpeg was not found (install it from the Render window, or set FFMPEG)")?;
        let spec = crate::help::ClipSpec {
            id: id.to_string(),
            model: recipe.model.clone(),
            actions: crate::tutorial::actions(&recipe)?,
            tail: TUTORIAL_TAIL,
            simulate: recipe.simulate,
        };
        let out_dir = out.join(id);
        let model = models.join(&spec.model);
        let mut r = Self::with_spec(spec, out_dir.join("video.mp4"));
        r.tutorial = Some(Tutorial {
            ffmpeg,
            dir: out_dir,
            size,
            video: None,
            ticks: 0,
            start_tick: 0,
            written: 0,
            titles: recipe.steps.iter().map(|s| s.title.clone()).collect(),
            starts: Vec::new(),
            ends: Vec::new(),
            error: None,
            overlay: crate::tutorial_overlay::Overlay::new(&recipe.title, &recipe.summary).without_cursor(no_cursor),
            travelled: None,
            noted: None,
            ppp: 1.0,
            current: None,
            last: None,
            stills: vec![None; recipe.steps.len()],
            thumb_step: recipe.thumbnail.map_or(recipe.steps.len().saturating_sub(1), |n| n - 1),
            thumb: Thumb::Waiting,
            skipped: 0,
            plain,
            no_cursor,
            recipe,
        });
        Ok((r, model))
    }

    /// A tutorial: the recorded clock steps one frame. Returns the frame's length (seconds) for
    /// the simulation; `None` for a clip, which runs on the wall clock.
    pub fn tick(&mut self) -> Option<f64> {
        let t = self.tutorial.as_mut()?;
        t.ticks += 1;
        Some(1.0 / f64::from(TUTORIAL_FPS))
    }

    /// A tutorial: the time egui is told (seconds since the window opened, on the recorded clock).
    pub fn egui_time(&self) -> Option<f64> {
        self.tutorial.as_ref().map(|t| t.ticks as f64 / f64::from(TUTORIAL_FPS))
    }

    /// Seconds since the recording started: the recorded clock for a tutorial, the wall clock
    /// for a clip.
    fn now(&self) -> f64 {
        match (&self.tutorial, self.started) {
            (Some(t), Some(_)) => (t.ticks - t.start_tick - t.skipped) as f64 / f64::from(TUTORIAL_FPS),
            (None, Some(s)) => s.elapsed().as_secs_f64(),
            (_, None) => 0.0,
        }
    }

    /// `wait:S`: hold the queue that long.
    pub fn wait(&mut self, secs: f64) {
        self.wait_until = Some(self.now() + secs.max(0.0));
    }

    /// `card:start` / `card:end`: a tutorial's title or end card, the queue held while it shows.
    pub fn show_card(&mut self, card: crate::tutorial_overlay::Card) {
        let now = self.now();
        if let Some(t) = self.tutorial.as_mut().filter(|t| !t.plain) {
            t.overlay.card(card, now);
            self.wait(crate::tutorial_overlay::CARD_SECS);
        }
    }

    pub fn is_tutorial(&self) -> bool {
        self.tutorial.is_some()
    }

    /// A tutorial: the viewport in points (the cursor's and the overlay's space).
    pub fn view_points(&self) -> Option<egui::Rect> {
        let (vp, ppp) = (self.view?, self.tutorial.as_ref()?.ppp);
        Some(egui::Rect::from_min_size(egui::pos2(vp.x / ppp, vp.y / ppp), egui::vec2(vp.w / ppp, vp.h / ppp)))
    }

    /// Points per pixel of the last frame.
    pub fn ppp(&self) -> f32 {
        self.tutorial.as_ref().map_or(1.0, |t| t.ppp)
    }

    /// A tutorial: a labelled control's middle (points) in the last frame, for `ui:`.
    pub fn widget(&self, label: &str) -> Option<egui::Pos2> {
        self.tutorial.as_ref()?.overlay.widget(label)
    }

    /// A tutorial: the labelled controls of the frame just drawn.
    pub fn read_widgets(&mut self, out: &egui::PlatformOutput) {
        if let Some(t) = &mut self.tutorial {
            t.overlay.read_widgets(out);
        }
    }

    /// A recorder step went by: the next action's keys show again.
    pub fn clear_noted(&mut self) {
        if let Some(t) = &mut self.tutorial {
            t.noted = None;
        }
    }

    /// A tutorial, before an action of the app runs: the cursor first travels to what it points
    /// at (`target`, points), holding the queue; once there the action clicks and shows its keys
    /// and goes through. True: hold the action this frame.
    pub fn hold_for(&mut self, action: &str, target: Option<egui::Pos2>) -> bool {
        let now = self.now();
        let view = self.view_points();
        let Some(t) = self.tutorial.as_mut().filter(|t| !t.no_cursor) else { return false };
        if t.noted.as_deref() == Some(action) {
            return false;
        }
        if let (Some(to), Some(view)) = (target, view)
            && t.travelled.as_deref() != Some(action)
        {
            let len = t.overlay.travel_to(to, now, view);
            if len > 0.0 {
                t.travelled = Some(action.to_string());
                // A short rest on arrival, as a hand would, before the click.
                self.wait_until = Some(now + len + 0.12);
                return true;
            }
        }
        t.travelled = None;
        t.noted = Some(action.to_string());
        t.overlay.click(crate::tutorial_overlay::click_of(action), now);
        for k in crate::tutorial_overlay::keys_of(action) {
            t.overlay.key(k, now);
        }
        false
    }

    /// `step:N`: a tutorial's step N (from 0) starts now, and the one before has ended.
    pub fn begin_step(&mut self, n: usize) {
        self.end_step();
        let now = self.now();
        if let Some(t) = &mut self.tutorial {
            t.starts.push((n, now));
            t.current = Some(n);
        }
    }

    /// `step:end` (or the next `step:`): the step under way has ended. Its last frame is its
    /// still; at the thumbnail's step the queue holds while the thumbnail's frame is drawn.
    pub fn end_step(&mut self) {
        let now = self.now();
        let Some(t) = &mut self.tutorial else { return };
        let Some(i) = t.current.take() else { return };
        t.ends.push((i, now));
        if t.recipe.steps.get(i).is_some_and(|s| s.still)
            && let Some(((w, h), rgba)) = &t.last
        {
            let rel = format!("img/{:02}.png", i + 1);
            let path = t.dir.join(&rel);
            match path
                .parent()
                .map(std::fs::create_dir_all)
                .unwrap_or(Ok(()))
                .map_err(|e| e.to_string())
                .and_then(|()| save_png(&path, *w, *h, rgba))
            {
                Ok(()) => t.stills[i] = Some(rel),
                Err(e) => eprintln!("tutorial: still {}: {e}", path.display()),
            }
        }
        if i == t.thumb_step && t.thumb == Thumb::Waiting {
            t.thumb = Thumb::Due;
        }
    }

    /// Counts a frame the model is ready; true once, when the actions should start.
    pub fn tick_ready(&mut self) -> bool {
        if self.started.is_some() {
            return false;
        }
        self.ready_frames += 1;
        if self.ready_frames >= SETTLE {
            self.started = Some(Instant::now());
            if let Some(t) = &mut self.tutorial {
                t.start_tick = t.ticks;
            }
            return true;
        }
        false
    }

    pub fn recording(&self) -> bool {
        self.started.is_some()
    }

    /// The view this frame, for `point:`.
    pub fn set_view(&mut self, vp: kb_render::Viewport, frame: (u32, u32)) {
        self.cut = Some(self.cut_of(vp, frame));
        self.view = Some(vp);
    }

    /// How far below the view's middle the cut's middle is, and the view's height (physical
    /// pixels): the camera pans by it so a framed model sits in the middle of the clip.
    pub fn centre_offset(&self) -> Option<(f32, f32)> {
        if self.tutorial.is_some() {
            return None;
        }
        let ((_, y, _, h), vp) = (self.cut?, self.view?);
        Some((y as f32 + h as f32 * 0.5 - (vp.y + vp.h * 0.5), vp.h))
    }

    /// `point:x;y`: the pointer rests there from now on.
    pub fn set_pointer(&mut self, at: &str) {
        let v: Vec<f32> = at.split(';').filter_map(|x| x.trim().parse().ok()).collect();
        self.pointer = if let [x, y] = v[..] { Some((x, y)) } else { None };
    }

    /// The resting pointer in physical pixels, as `--ui-actions hover:` takes it.
    pub fn pointer_px(&self) -> Option<(f32, f32)> {
        let ((fx, fy), (x, y, w, h)) = (self.pointer?, self.cut?);
        Some((x as f32 + fx * w as f32, y as f32 + fy * h as f32))
    }

    pub fn set_caption(&mut self, text: &str) {
        let caption = (!text.trim().is_empty()).then(|| text.trim().to_string());
        match &mut self.tutorial {
            Some(t) => t.overlay.caption = caption.filter(|_| !t.plain),
            None => self.caption = caption,
        }
    }

    /// Whether the queue is held by a `wait:`.
    pub fn waiting(&mut self) -> bool {
        // The thumbnail's frame is drawn before anything else happens.
        if self.tutorial.as_ref().is_some_and(|t| matches!(t.thumb, Thumb::Due | Thumb::Drawn)) {
            return true;
        }
        match self.wait_until {
            Some(t) if self.now() < t => true,
            _ => {
                self.wait_until = None;
                false
            }
        }
    }

    /// The part of the viewport a clip's pointer and caption are placed in: the 16:9 cut, or a
    /// tutorial's whole viewport (its whole window is recorded).
    fn cut_of(&self, vp: kb_render::Viewport, frame: (u32, u32)) -> (u32, u32, u32, u32) {
        if self.tutorial.is_some() {
            let (x, y) = (vp.x.max(0.0) as u32, vp.y.max(0.0) as u32);
            return (x, y, (vp.w as u32).min(frame.0.saturating_sub(x)), (vp.h as u32).min(frame.1.saturating_sub(y)));
        }
        Self::cut(vp, frame)
    }

    /// The part of the viewport recorded (physical pixels, x y w h): 16:9, across its middle and
    /// down to its bottom edge.
    pub fn cut(vp: kb_render::Viewport, frame: (u32, u32)) -> (u32, u32, u32, u32) {
        let (mut w, mut h) = (vp.w, vp.h);
        if h > w * 9.0 / 16.0 {
            h = w * 9.0 / 16.0;
        } else {
            w = h * 16.0 / 9.0;
        }
        let x = (vp.x + (vp.w - w) * 0.5).max(0.0) as u32;
        let y = (vp.y + vp.h - h).max(0.0) as u32;
        let w = (w as u32).min(frame.0.saturating_sub(x));
        let h = (h as u32).min(frame.1.saturating_sub(y));
        (x, y, w, h)
    }

    /// The caption at the top right of the recorded cut, clear of the tool strip on the left and
    /// the banners at the bottom (`ppp`: physical pixels per point).
    pub fn overlay(&mut self, ctx: &egui::Context, vp: Option<kb_render::Viewport>, frame: (u32, u32), ppp: f32) {
        let now = self.now();
        if let Some(t) = &mut self.tutorial {
            // The controls' labels and places, for `ui:` (read back from the frame's output).
            ctx.enable_accesskit();
            t.ppp = ppp;
            if let Some(vp) = vp {
                let view = egui::Rect::from_min_size(egui::pos2(vp.x / ppp, vp.y / ppp), egui::vec2(vp.w / ppp, vp.h / ppp));
                if t.thumb == Thumb::Due {
                    t.overlay.draw_thumbnail(ctx, view);
                    t.thumb = Thumb::Drawn;
                } else {
                    t.overlay.draw(ctx, view, now);
                }
            }
            return;
        }
        let (Some(text), Some(vp)) = (&self.caption, vp) else { return };
        let (x, y, w, _) = self.cut_of(vp, frame);
        let corner = egui::pos2((x + w) as f32 / ppp - 12.0, y as f32 / ppp + 48.0);
        egui::Area::new(egui::Id::unique("clip caption"))
            .order(egui::Order::Tooltip)
            .pivot(egui::Align2::RIGHT_TOP)
            .fixed_pos(corner)
            .show(ctx, |ui| {
                egui::Frame::new().fill(crate::theme::P.overlay_bg).corner_radius(6.0).inner_margin(egui::Margin::symmetric(12, 6)).show(
                    ui,
                    |ui| {
                        let text = egui::RichText::new(text).size(17.0).family(crate::theme::strong()).color(crate::theme::P.overlay_label);
                        ui.add(egui::Label::new(text).extend());
                    },
                );
            });
    }

    /// Copies the cut out of the finished frame when the next capture is due.
    pub fn copy(&mut self, device: &wgpu::Device, enc: &mut wgpu::CommandEncoder, texture: &wgpu::Texture, vp: kb_render::Viewport) {
        let Some(_) = self.started else { return };
        // A tutorial takes every frame (each one is a frame of the video) and the whole window.
        let full = self.tutorial.is_some();
        if !full && self.last.is_some_and(|l| l.elapsed().as_secs_f64() < 1.0 / FPS) {
            return;
        }
        let (x, y, w, h) =
            if full { (0, 0, texture.width(), texture.height()) } else { Self::cut(vp, (texture.width(), texture.height())) };
        if w < 16 || h < 16 {
            return;
        }
        self.last = Some(Instant::now());
        let row = (w * 4).div_ceil(256) * 256;
        let buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("clip frame"),
            size: u64::from(row * h),
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        enc.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo { texture, mip_level: 0, origin: wgpu::Origin3d { x, y, z: 0 }, aspect: wgpu::TextureAspect::All },
            wgpu::TexelCopyBufferInfo {
                buffer: &buf,
                layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: Some(h) },
            },
            wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
        );
        self.pending = Some(Pending { buf, row, size: (w, h) });
    }

    /// Reads the frame copied this frame (after the submit), scaled to the clip's size.
    pub fn collect(&mut self, device: &wgpu::Device, bgra: bool) {
        let Some(p) = self.pending.take() else { return };
        p.buf.map_async(wgpu::MapMode::Read, .., |_| {});
        if device.poll(wgpu::PollType::Wait { submission_index: None, timeout: None }).is_err() {
            return;
        }
        let Ok(data) = p.buf.get_mapped_range(..) else { return };
        let (w, h) = p.size;
        if self.tutorial.is_some() {
            let rgba = unpad(&data, p.row, (w, h), bgra);
            drop(data);
            if self.tutorial.as_ref().is_some_and(|t| t.thumb == Thumb::Drawn) {
                self.save_thumbnail((w, h), &rgba);
                return;
            }
            self.write_video((w, h), &rgba);
            if let Some(t) = &mut self.tutorial {
                t.last = Some(((w, h), rgba));
            }
            return;
        }
        let (ow, oh) = (WIDTH.min(w), (WIDTH.min(w) * h + w / 2) / w);
        if self.frames.is_empty() {
            self.size = (ow, oh);
        }
        if (ow, oh) != self.size {
            return;
        }
        let mut out = vec![0u8; (ow * oh * 4) as usize];
        // Box filter: each output pixel averages the source pixels under it.
        for oy in 0..oh {
            let (y0, y1) = (oy * h / oh, ((oy + 1) * h / oh).max(oy * h / oh + 1));
            for ox in 0..ow {
                let (x0, x1) = (ox * w / ow, ((ox + 1) * w / ow).max(ox * w / ow + 1));
                let mut sum = [0u32; 3];
                for y in y0..y1 {
                    let line = (y * p.row) as usize;
                    for x in x0..x1 {
                        let i = line + (x * 4) as usize;
                        for (c, s) in sum.iter_mut().enumerate() {
                            *s += u32::from(data[i + c]);
                        }
                    }
                }
                let n = (y1 - y0) * (x1 - x0);
                let o = ((oy * ow + ox) * 4) as usize;
                let rgb = if bgra { [sum[2], sum[1], sum[0]] } else { sum };
                for c in 0..3 {
                    out[o + c] = (rgb[c] / n) as u8;
                }
                out[o + 3] = 255;
            }
        }
        drop(data);
        if let Some(dir) = &self.dump
            && self.frames.len().is_multiple_of(10)
        {
            let _ = std::fs::create_dir_all(dir);
            let _ = save_png(&dir.join(format!("{}-{:03}.png", self.spec.id, self.frames.len())), ow, oh, &out);
        }
        self.frames.push((Instant::now(), out));
    }

    /// Notes whether the actions are done; true once the clip has run its tail (or too long).
    pub fn due(&mut self, actions_done: bool) -> bool {
        if self.started.is_none() {
            return false;
        }
        let now = self.now();
        if now > if self.tutorial.is_some() { TUTORIAL_MAX_SECS } else { MAX_SECS } {
            return true;
        }
        if self.tutorial.as_ref().is_some_and(|t| t.error.is_some()) {
            return true;
        }
        match (actions_done, self.finished) {
            (true, None) => self.finished = Some(now),
            (false, _) => self.finished = None,
            _ => {}
        }
        self.finished.is_some_and(|f| now - f >= self.spec.tail)
    }

    /// A tutorial's frame to the video (opened with the first one).
    fn write_video(&mut self, size: (u32, u32), rgba: &[u8]) {
        let Some(t) = &mut self.tutorial else { return };
        if t.error.is_some() {
            return;
        }
        if t.video.is_none() {
            if let Err(e) = std::fs::create_dir_all(&t.dir) {
                t.error = Some(format!("{}: {e}", t.dir.display()));
                return;
            }
            if size != t.size {
                eprintln!("tutorial: the window is {}x{}, fitted into {}x{}", size.0, size.1, t.size.0, t.size.1);
            }
            match crate::fast::VideoOut::open(&t.ffmpeg, size, TUTORIAL_FPS, &self.out, Some(t.size)) {
                Ok(v) => {
                    t.video = Some(v);
                    self.size = size;
                }
                Err(e) => {
                    t.error = Some(e);
                    return;
                }
            }
        }
        if size != self.size {
            t.error = Some(format!("the window changed size while recording ({}x{} to {}x{})", self.size.0, self.size.1, size.0, size.1));
            return;
        }
        if let Some(v) = &mut t.video {
            match v.write(rgba) {
                Ok(()) => t.written += 1,
                Err(e) => t.error = Some(e),
            }
        }
    }

    /// The thumbnail's frame: the view cut to 16:9 and scaled to 1280 x 720; the frame is left
    /// out of the video.
    fn save_thumbnail(&mut self, size: (u32, u32), rgba: &[u8]) {
        let view = self.view;
        let Some(t) = &mut self.tutorial else { return };
        t.thumb = Thumb::Taken;
        t.skipped += 1;
        let (x, y, w, h) = match view {
            Some(vp) => {
                let (x, y) = (vp.x.max(0.0) as u32, vp.y.max(0.0) as u32);
                (x, y, (vp.w as u32).min(size.0.saturating_sub(x)), (vp.h as u32).min(size.1.saturating_sub(y)))
            }
            None => (0, 0, size.0, size.1),
        };
        let (cw, ch) = if w * 9 > h * 16 { (h * 16 / 9, h) } else { (w, w * 9 / 16) };
        let crop = (x + (w - cw) / 2, y + (h - ch) / 2, cw, ch);
        let out = resample(rgba, size, crop, THUMB_SIZE);
        let path = t.dir.join("thumbnail.png");
        let r = std::fs::create_dir_all(&t.dir).map_err(|e| e.to_string()).and_then(|()| save_png(&path, THUMB_SIZE.0, THUMB_SIZE.1, &out));
        if let Err(e) = r {
            eprintln!("tutorial: thumbnail {}: {e}", path.display());
        }
    }

    /// A tutorial: ends the video and writes `timing.ron` beside it.
    fn save_tutorial(&mut self) -> Result<PathBuf, String> {
        let Some(t) = &mut self.tutorial else { return Err("not a tutorial".into()) };
        let video = t.video.take();
        if let Some(e) = t.error.take() {
            if let Some(v) = video {
                let _ = v.finish();
            }
            return Err(e);
        }
        video.ok_or("no frames captured")?.finish()?;
        let duration = t.written as f64 / f64::from(TUTORIAL_FPS);
        // Each step's start and end in the video (a step that never ran: none).
        let span = |n: usize| {
            let start = t.starts.iter().find(|s| s.0 == n)?.1;
            Some((start, t.ends.iter().find(|e| e.0 == n).map_or(duration, |e| e.1)))
        };
        let spans: Vec<(f64, f64)> = (0..t.recipe.steps.len()).map_while(span).collect();
        let steps = spans.iter().zip(&t.titles).map(|(&(start, end), title)| StepTime { title: title.clone(), start, end }).collect();
        let timing = Timing { duration, fps: TUTORIAL_FPS, steps };
        let text = ron::ser::to_string_pretty(&timing, ron::ser::PrettyConfig::default()).map_err(|e| e.to_string())?;
        let path = t.dir.join("timing.ron");
        std::fs::write(&path, text).map_err(|e| format!("{}: {e}", path.display()))?;
        println!("{} frames, {duration:.1} s", t.written);
        if spans.len() < t.recipe.steps.len() {
            eprintln!("tutorial: only {} of {} steps ran", spans.len(), t.recipe.steps.len());
        }
        // The written tutorial and the subtitles, at the steps' times in the video.
        let w = crate::tutorial::written(&t.recipe, &spans, &t.stills)?;
        let vtt = crate::tutorial::subtitles(&t.recipe, &spans)?;
        let meta = crate::tutorial::ffmetadata(&t.recipe, &spans, duration);
        for (name, text) in [
            ("title.txt", &w.title),
            ("description.txt", &w.description),
            ("tutorial.md", &w.markdown),
            ("subtitles.vtt", &vtt),
            ("chapters.ffmeta", &meta),
        ] {
            let path = t.dir.join(name);
            std::fs::write(&path, text).map_err(|e| format!("{}: {e}", path.display()))?;
        }
        // The MP4's own chapters, so a player can jump to a step.
        crate::fast::add_chapters(&t.ffmpeg, &self.out, &t.dir.join("chapters.ffmeta"))?;
        for warning in &w.warnings {
            println!("note: {warning}");
        }
        if !w.problems.is_empty() {
            return Err(format!("written, but YouTube would refuse it: {}", w.problems.join("; ")));
        }
        Ok(self.out.clone())
    }

    /// Writes the GIF, or ends a tutorial's video.
    pub fn save(&mut self) -> Result<PathBuf, String> {
        if self.tutorial.is_some() {
            return self.save_tutorial();
        }
        if self.frames.is_empty() {
            return Err("no frames captured".into());
        }
        if let Some(d) = self.out.parent() {
            std::fs::create_dir_all(d).map_err(|e| e.to_string())?;
        }
        let (w, h) = self.size;
        let file = std::fs::File::create(&self.out).map_err(|e| format!("{}: {e}", self.out.display()))?;
        let mut enc = gif::Encoder::new(std::io::BufWriter::new(file), w as u16, h as u16, &[]).map_err(|e| e.to_string())?;
        enc.set_repeat(gif::Repeat::Infinite).map_err(|e| e.to_string())?;
        let n = self.frames.len();
        for i in 0..n {
            let delay = match self.frames.get(i + 1) {
                Some((next, _)) => next.duration_since(self.frames[i].0).as_secs_f64(),
                None => 1.0,
            };
            let mut f = gif::Frame::from_rgba_speed(w as u16, h as u16, &mut self.frames[i].1, 10);
            f.delay = (delay * 100.0).round().clamp(2.0, 500.0) as u16;
            enc.write_frame(&f).map_err(|e| e.to_string())?;
        }
        Ok(self.out.clone())
    }
}

/// A frame read off the GPU (`row` bytes a line, BGRA or RGBA) as tight RGBA.
fn unpad(data: &[u8], row: u32, (w, h): (u32, u32), bgra: bool) -> Vec<u8> {
    let mut out = Vec::with_capacity((w * h * 4) as usize);
    for y in 0..h as usize {
        let line = &data[y * row as usize..][..(w * 4) as usize];
        for px in line.as_chunks::<4>().0 {
            let rgb = if bgra { [px[2], px[1], px[0]] } else { [px[0], px[1], px[2]] };
            out.extend_from_slice(&[rgb[0], rgb[1], rgb[2], 255]);
        }
    }
    out
}

/// `--record-tutorial all` (or `a,b`, or a folder of recipes): each tutorial in its own process,
/// so each starts from a fresh window.
pub fn record_tutorials(
    which: &str,
    out: &Path,
    size: (u32, u32),
    plain: bool,
    no_cursor: bool,
    library: Option<&Path>,
) -> Result<(), String> {
    let folder = Path::new(which);
    let ids: Vec<String> = if folder.is_dir() {
        // A folder of recipes kept outside data/tutorials (a video's chapters): each by its path.
        let mut files: Vec<PathBuf> = std::fs::read_dir(folder)
            .map_err(|e| format!("{which}: {e}"))?
            .filter_map(|e| e.ok().map(|e| e.path()))
            .filter(|p| p.extension().is_some_and(|x| x == "ron"))
            .collect();
        files.sort();
        files.iter().map(|p| p.to_string_lossy().into_owned()).collect()
    } else {
        let dir = crate::tutorial::dir().ok_or("no data folder")?;
        crate::tutorial::load_all(&dir)
            .into_iter()
            .map(|(id, _)| id)
            .filter(|id| which == "all" || which.split(',').any(|w| w.trim() == id))
            .collect()
    };
    if ids.is_empty() {
        return Err(format!("no tutorial {which}"));
    }
    let exe = std::env::current_exe().map_err(|e| e.to_string())?;
    let mut failed = Vec::new();
    for id in &ids {
        println!("recording {id}…");
        let mut cmd = std::process::Command::new(&exe);
        cmd.args(["--record-tutorial", id, "--size", &format!("{}x{}", size.0, size.1)]).arg("--out").arg(out);
        if plain {
            cmd.arg("--no-captions");
        }
        if no_cursor {
            cmd.arg("--no-cursor");
        }
        if let Some(l) = library {
            cmd.arg("--library").arg(l);
        }
        match cmd.status() {
            Ok(st) if st.success() => {}
            _ => failed.push(id.clone()),
        }
    }
    if failed.is_empty() { Ok(()) } else { Err(format!("failed: {}", failed.join(", "))) }
}

/// Where tutorials are recorded unless `--out` says: `target/tutorials` beside the data folder.
pub fn default_tutorial_out() -> PathBuf {
    crate::tutorial::dir()
        .and_then(|d| Some(d.parent()?.parent()?.join("target").join("tutorials")))
        .unwrap_or_else(|| PathBuf::from("tutorials"))
}

/// `rect` (x y w h) of an RGBA image of `size`, scaled to `out` (bilinear; area-averaged when
/// it shrinks by more than half, so fine lines don't shimmer).
fn resample(rgba: &[u8], size: (u32, u32), (rx, ry, rw, rh): (u32, u32, u32, u32), out: (u32, u32)) -> Vec<u8> {
    let px = |x: u32, y: u32| {
        let i = ((y.min(size.1 - 1) * size.0 + x.min(size.0 - 1)) * 4) as usize;
        [f32::from(rgba[i]), f32::from(rgba[i + 1]), f32::from(rgba[i + 2])]
    };
    let (sx, sy) = (rw as f32 / out.0 as f32, rh as f32 / out.1 as f32);
    let taps = (sx.max(sy) / 2.0).ceil().max(1.0) as u32;
    let mut v = Vec::with_capacity((out.0 * out.1 * 4) as usize);
    for oy in 0..out.1 {
        for ox in 0..out.0 {
            let mut sum = [0.0f32; 3];
            for ty in 0..taps {
                for tx in 0..taps {
                    let fx = rx as f32 + (ox as f32 + (tx as f32 + 0.5) / taps as f32) * sx - 0.5;
                    let fy = ry as f32 + (oy as f32 + (ty as f32 + 0.5) / taps as f32) * sy - 0.5;
                    let (x0, y0) = (fx.max(0.0).floor() as u32, fy.max(0.0).floor() as u32);
                    let (ax, ay) = (fx.max(0.0).fract(), fy.max(0.0).fract());
                    let (a, b, c, d) = (px(x0, y0), px(x0 + 1, y0), px(x0, y0 + 1), px(x0 + 1, y0 + 1));
                    for k in 0..3 {
                        sum[k] += (a[k] * (1.0 - ax) + b[k] * ax) * (1.0 - ay) + (c[k] * (1.0 - ax) + d[k] * ax) * ay;
                    }
                }
            }
            let n = (taps * taps) as f32;
            v.extend_from_slice(&[(sum[0] / n).round() as u8, (sum[1] / n).round() as u8, (sum[2] / n).round() as u8, 255]);
        }
    }
    v
}

fn save_png(path: &Path, w: u32, h: u32, rgba: &[u8]) -> Result<(), String> {
    let file = std::fs::File::create(path).map_err(|e| e.to_string())?;
    let mut enc = png::Encoder::new(std::io::BufWriter::new(file), w, h);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    enc.write_header().and_then(|mut wr| wr.write_image_data(rgba)).map_err(|e| e.to_string())
}
