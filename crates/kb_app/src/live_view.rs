//! The builder's view for agents: the window's camera, the parts hidden in it, and a finished
//! render of the open model. The camera is the builder's own and no undo step; hiding is one
//! undo step, as the builder's own **Hide**; a render writes a file beside the saved model.

use crate::App;
use crate::render::{self, Engine, Output, RenderPrefs};
use glam::DVec3;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::collections::BTreeSet;

/// What an agent asks of the window's camera.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct CameraRequest {
    /// A side, as `live_render` takes them; left out: the side it looks from now.
    pub view: Option<String>,
    /// Parts to frame (handles); `all` frames the whole model.
    pub focus: Vec<String>,
}

/// What to hide or show.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct HideRequest {
    pub parts: Vec<String>,
    /// `hide`, `show`, `only` (every other part hidden) or `show_all`.
    pub how: String,
}

/// A finished render: `None` fields keep the builder's own render settings.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct RenderRequest {
    /// A file name beside the saved model; left out, the answer is how the last render stands.
    pub file: Option<String>,
    pub replace: bool,
    pub engine: Option<String>,
    pub output: Option<String>,
    pub view: Option<String>,
    pub width: Option<u32>,
    pub height: Option<u32>,
    /// Fast: passes; Cycles: samples.
    pub quality: Option<u32>,
    pub seconds: Option<f64>,
    pub transparent: Option<bool>,
    pub cancel: bool,
}

/// The largest side of a render.
const MAX_RENDER_SIDE: u32 = 7680;
/// The longest video an agent asks for.
const MAX_SECONDS: f64 = 120.0;

fn camera_json(c: &kb_render::OrbitCamera) -> Value {
    let r = |x: f32| (f64::from(x) * 10.0).round() / 10.0 + 0.0;
    json!({
        "yaw_degrees": r(c.yaw.to_degrees()),
        "pitch_degrees": r(c.pitch.to_degrees()),
        "target": [r(c.target.x), r(c.target.y), r(c.target.z)],
        "distance": r(c.distance),
    })
}

impl App {
    /// Switches the window to Build or Simulate, or stops what plays there, as the builder's
    /// Space, Esc and mode buttons do. Not an undo step; the model is not changed.
    pub(crate) fn live_mode(&mut self, mode: &str) -> Result<Value, String> {
        let g = self.gfx.as_mut().ok_or("the window is not drawing")?;
        let m = self.model.as_mut().ok_or("no model is open")?;
        if let Some(t) = m.tool_in_progress() {
            return Err(format!("the builder is in the middle of a {t}: ask them to finish or cancel it (Enter or Esc) first"));
        }
        if m.model.drag.is_some() {
            return Err("the builder is dragging a part; try again when they let go".into());
        }
        let mut stopped = Vec::new();
        if m.model.playing {
            stopped.push("the play");
        }
        if m.build_play {
            stopped.push("the play in Build");
        }
        if m.model.balls.is_some() || m.model.ball_prep.is_some() {
            stopped.push("the ball run");
        }
        let mode = mode.trim().to_ascii_lowercase();
        let build = match mode.as_str() {
            "build" => Some(true),
            "simulate" => Some(false),
            "stop" => None,
            k => return Err(format!("unknown mode {k:?}: build, simulate or stop")),
        };
        m.stop_build_play(&mut g.renderer);
        m.stop_balls(&mut g.renderer);
        m.model.playing = false;
        if let Some(b) = build {
            m.set_build(&mut g.renderer, b);
            if b {
                self.drive_mode = false;
            }
        }
        let now = if m.build { "build" } else { "simulate" };
        Ok(json!({
            "mode": now,
            "stopped": stopped,
            "note": if stopped.is_empty() { "nothing was playing" } else { "stopped; in Build every part is back where it is built" },
        }))
    }

    /// Turns the window's camera to a side and frames parts on it.
    pub(crate) fn live_camera(&mut self, q: &CameraRequest) -> Result<Value, String> {
        let side = match q.view.as_deref() {
            None => None,
            Some(s) => Some(crate::live_picture::side(s)?.ok_or("`current` is where it looks now: leave view out")?),
        };
        if side.is_none() && q.focus.is_empty() {
            return Ok(json!({"camera": camera_json(&self.camera)}));
        }
        let m = self.model.as_ref().ok_or("no model is open")?;
        if !m.all_ready() || m.model.conn_busy() {
            return Err("the model is still loading or being rebuilt; ask again in a moment".into());
        }
        let h = kb_sim::handles::Handles::new(&m.model);
        let boxes = crate::live_picture::instance_boxes(&m.model);
        let all = q.focus.is_empty() || q.focus.iter().any(|s| s.trim().eq_ignore_ascii_case("all"));
        let set: Vec<usize> = if all { (0..boxes.len()).collect() } else { crate::live_picture::resolve_all(&h, &q.focus)? };
        let (mut lo, mut hi) = (DVec3::MAX, DVec3::MIN);
        for &i in &set {
            lo = lo.min(boxes[i].0);
            hi = hi.max(boxes[i].1);
        }
        let mut cam = self.camera;
        if let Some((yaw, pitch)) = side {
            (cam.yaw, cam.pitch) = (yaw, pitch);
        }
        if lo.x <= hi.x {
            crate::live_picture::fit(&mut cam, (lo, hi), self.view_aspect);
        }
        self.camera = cam;
        Ok(json!({
            "did": if all { "the window's view frames the whole model".to_string() } else { format!("the window's view frames {}", q.focus.join(", ")) },
            "camera": camera_json(&cam),
            "note": "the builder's own view: no undo step, and they can turn it back",
        }))
    }

    /// Hides parts in the builder's view or shows them: one undo step.
    pub(crate) fn live_hide(&mut self, q: &HideRequest) -> Result<Value, String> {
        self.edit_blocked()?;
        let g = self.gfx.as_mut().ok_or("the window is not drawing")?;
        let m = self.model.as_mut().ok_or("no model is open")?;
        let h = kb_sim::handles::Handles::new(&m.model);
        let parts: BTreeSet<usize> = crate::live_picture::resolve_all(&h, &q.parts)?.into_iter().collect();
        let n = m.model.loaded.scene.instances.len();
        let how = q.how.trim().to_ascii_lowercase();
        let (hidden, label): (BTreeSet<usize>, String) = match how.as_str() {
            "show_all" => (BTreeSet::new(), "show hidden".into()),
            _ if parts.is_empty() => return Err("name the parts (or `how: show_all`)".into()),
            "hide" => (m.hidden.union(&parts).copied().collect(), format!("hide {}", q.parts.join(", "))),
            "show" => (m.hidden.difference(&parts).copied().collect(), format!("show {}", q.parts.join(", "))),
            "only" => ((0..n).filter(|i| !parts.contains(i)).collect(), format!("show only {}", q.parts.join(", "))),
            k => return Err(format!("unknown how {k:?}: hide, show, only or show_all")),
        };
        if hidden == m.hidden {
            return Err(match how.as_str() {
                "show_all" | "show" => "those parts are not hidden".into(),
                _ => "nothing changes: those parts are hidden already".to_string(),
            });
        }
        let label = format!("Agent: {label}");
        m.set_hidden_as(&mut g.renderer, hidden, &label);
        let names: Vec<&str> = m.hidden.iter().filter_map(|&i| h.get(i)).take(crate::live_edit::SELECTION_LISTED).collect();
        Ok(json!({
            "did": label.trim_start_matches("Agent: "),
            "undo_label": label,
            "hidden_count": m.hidden.len(),
            "hidden": names,
            "note": "only the view: hidden parts still simulate, and live_render pictures leave them out",
        }))
    }

    /// Starts a finished render of the open model, or says how the last one stands.
    pub(crate) fn live_render_final(&mut self, q: &RenderRequest) -> Result<Value, String> {
        if q.cancel {
            let j = self.render_job.as_ref().filter(|j| j.running()).ok_or("no render is running")?;
            j.cancel();
            return Ok(json!({"did": "cancelled the render"}));
        }
        let Some(file) = &q.file else { return self.render_status() };
        if self.render_job.as_ref().is_some_and(render::RenderJob::running) {
            return Err("a render is running: wait for it (render_final with no file says how far it is), or cancel it".into());
        }
        let m = self.model.as_ref().ok_or("no model is open")?;
        if !m.all_ready() || m.model.conn_busy() {
            return Err("the model is still loading or being rebuilt; ask again in a moment".into());
        }
        if m.model.untitled {
            return Err("the render is written beside the model: save the model first (save_model, once the builder agrees)".into());
        }
        let mut p: RenderPrefs = self.settings.render.clone();
        if let Some(e) = &q.engine {
            p.engine = match e.to_ascii_lowercase().as_str() {
                "fast" => Engine::Fast,
                "cycles" | "blender" => Engine::Cycles,
                k => return Err(format!("unknown engine {k:?}: fast or cycles")),
            };
        }
        if let Some(o) = &q.output {
            p.output = match o.to_ascii_lowercase().as_str() {
                "still" | "picture" => Output::Still,
                "video" => Output::Video,
                "sequence" | "frames" => Output::Sequence,
                k => return Err(format!("unknown output {k:?}: still, video or sequence")),
            };
        }
        if let Some(v) = &q.view {
            p.camera = match v.to_ascii_lowercase().as_str() {
                "current" => render::CameraView::Current,
                "three-quarter" | "threequarter" | "3/4" | "iso" => render::CameraView::ThreeQuarter,
                "front" => render::CameraView::Front,
                "back" => render::CameraView::Back,
                "left" => render::CameraView::Left,
                "right" => render::CameraView::Right,
                "top" => render::CameraView::Top,
                k => return Err(format!("unknown view {k:?}: current, three-quarter, front, back, left, right or top")),
            };
        }
        if let Some(w) = q.width {
            p.width = w;
        }
        if let Some(h) = q.height {
            p.height = h;
        }
        if !(16..=MAX_RENDER_SIDE).contains(&p.width) || !(16..=MAX_RENDER_SIDE).contains(&p.height) {
            return Err(format!("width and height are 16 to {MAX_RENDER_SIDE} pixels"));
        }
        if let Some(k) = q.quality {
            match p.engine {
                Engine::Fast if (1..=256).contains(&k) => p.passes = k,
                Engine::Cycles if (1..=4096).contains(&k) => p.samples = k,
                Engine::Fast => return Err("the Fast engine's quality is 1 to 256 passes".into()),
                Engine::Cycles => return Err("Cycles' quality is 1 to 4096 samples".into()),
            }
        }
        if let Some(s) = q.seconds {
            if !(0.1..=MAX_SECONDS).contains(&s) {
                return Err(format!("seconds is 0.1 to {MAX_SECONDS}"));
            }
            p.seconds = s;
        }
        if let Some(t) = q.transparent {
            p.transparent = t;
        }
        let name = file.trim();
        if name.is_empty() || name.contains(['/', '\\', ':']) || name.starts_with('.') {
            return Err("file is a name for a file beside the model, without a folder".into());
        }
        let ext = std::path::Path::new(name).extension().map(|e| e.to_string_lossy().to_ascii_lowercase());
        if ext.as_deref() != Some(p.extension()) {
            return Err(format!("this output is a .{} file", p.extension()));
        }
        let dir = m.model.loaded.path.parent().ok_or("the model has no folder")?;
        let out = dir.join(name);
        let first = if p.output == Output::Sequence { render::first_frame(&out) } else { out.clone() };
        if first.exists() && !q.replace {
            return Err(format!("{} is there already: `replace: true` writes over it", first.display()));
        }
        if p.engine == Engine::Cycles {
            self.cycles = render::find_cycles(&self.settings.render);
            if self.cycles.is_none() {
                return Err("Cycles is not found: this build has no renderer of its own and there is no Blender; the builder installs Blender or chooses it in the Render window".into());
            }
        }
        // The Fast engine and the built-in renderer hand a video's frames to FFmpeg.
        if p.output == Output::Video && !(p.engine == Engine::Cycles && self.cycles.as_ref().is_some_and(render::Cycles::is_blender)) {
            self.ffmpeg = crate::fast::find_ffmpeg(self.settings.render.ffmpeg.as_deref());
            if self.ffmpeg.is_none() {
                return Err("a video needs FFmpeg, which is not found: the Render window installs it".into());
            }
        }
        self.render_with(p.clone(), out);
        if self.render_job.is_none() {
            return Err("the render could not start".into());
        }
        // The builder sees it go.
        self.render_open = true;
        Ok(json!({
            "did": format!("started a {} render to {}", if p.engine == Engine::Fast { "Fast" } else { "Cycles" }, first.display()),
            "file": first,
            "note": "it runs in the background: render_final with no file says how far it is",
        }))
    }

    fn render_status(&self) -> Result<Value, String> {
        let j = self.render_job.as_ref().ok_or("no render since the app started")?;
        let mut v = json!({
            "file": j.out,
            "running": j.running(),
            "progress": j.progress_text(),
            "fraction": (f64::from(j.fraction()) * 100.0).round() / 100.0,
            "seconds": j.finished.unwrap_or_else(|| j.started.elapsed()).as_secs(),
        });
        match &j.result {
            Some(Ok(())) => v["done"] = json!(true),
            Some(Err(e)) => v["error"] = json!(e),
            None => {}
        }
        Ok(v)
    }
}
