//! The Fast engine of the Render window: stills and videos drawn by the app itself, with no
//! Blender. A worker steps the mechanism, the frame loop draws one picture a frame (so the app
//! stays usable), and another worker writes PNGs or feeds FFmpeg.

use crate::ball_run::{Moment, Prepared, Recording, RunInput, record};
use crate::render::{Output, RenderPrefs, Update, first_frame};
use glam::DVec3;
use kb_ldraw::Library;
use kb_render::{Instance, LookOptions, OrbitCamera, Renderer, SlotId, wgpu};
use kb_sim::export::Posed;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, Sender, SyncSender, TryRecvError, sync_channel};

/// H.264 encoders, best first: hardware, then OpenH264 and x264 in software.
const ENCODERS: [&str; 6] = ["h264_nvenc", "h264_amf", "h264_qsv", "h264_videotoolbox", "libopenh264", "libx264"];

/// FFmpeg: the chosen one if it exists, else `FFMPEG`, the app's cache, `PATH` and Homebrew's
/// folders, which a Mac app started from the Finder doesn't have on its `PATH`.
pub fn find_ffmpeg(chosen: Option<&Path>) -> Option<PathBuf> {
    let exe = if cfg!(windows) { "ffmpeg.exe" } else { "ffmpeg" };
    chosen
        .filter(|p| p.is_file())
        .map(Path::to_path_buf)
        .or_else(|| std::env::var_os("FFMPEG").map(PathBuf::from).filter(|p| p.is_file()))
        .or_else(|| Some(crate::cache_dir().join("ffmpeg").join(exe)).filter(|p| p.is_file()))
        .or_else(|| std::env::split_paths(&std::env::var_os("PATH")?).map(|d| d.join(exe)).find(|p| p.is_file()))
        .or_else(|| ["/opt/homebrew/bin/ffmpeg", "/usr/local/bin/ffmpeg"].map(PathBuf::from).into_iter().find(|p| p.is_file()))
}

fn hidden(exe: &Path) -> Command {
    #[cfg_attr(not(windows), allow(unused_mut))]
    let mut cmd = Command::new(exe);
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        cmd.creation_flags(CREATE_NO_WINDOW);
    }
    cmd
}

/// The best encoder this FFmpeg can actually open: one may be listed with no GPU or driver behind it.
fn encoder(ffmpeg: &Path) -> Option<&'static str> {
    let listed = hidden(ffmpeg).args(["-hide_banner", "-encoders"]).stdin(Stdio::null()).output().ok()?;
    let listed = String::from_utf8_lossy(&listed.stdout).into_owned();
    ENCODERS.into_iter().filter(|e| listed.contains(e)).find(|e| {
        let probe = ["-hide_banner", "-f", "lavfi", "-i", "color=c=black:s=256x256:d=0.1", "-frames:v", "1", "-c:v", e, "-f", "null", "-"];
        hidden(ffmpeg).args(probe).stdin(Stdio::null()).stdout(Stdio::null()).stderr(Stdio::null()).status().is_ok_and(|s| s.success())
    })
}

/// The bitrate asked of an encoder: 10 Mbit/s for 1080p at 30 fps, which keeps fine studs and dark
/// colours, and in step for other sizes.
fn bitrate_kbit(width: u32, height: u32, fps: u32) -> u64 {
    (u64::from(width) * u64::from(height) * u64::from(fps) / 6220).max(1500)
}

/// Adds chapters to a finished MP4 from an FFmpeg metadata file (`;FFMETADATA1`), without
/// encoding it again: copied into a new file beside it, which then takes its place.
pub fn add_chapters(ffmpeg: &Path, video: &Path, meta: &Path) -> Result<(), String> {
    let tmp = video.with_extension("chapters.mp4");
    let status = hidden(ffmpeg)
        .args(["-y", "-hide_banner", "-loglevel", "error", "-i"])
        .arg(video)
        .arg("-i")
        .arg(meta)
        .args(["-map", "0", "-map_metadata", "1", "-map_chapters", "1", "-c", "copy", "-movflags", "+faststart"])
        .arg(&tmp)
        .stdin(Stdio::null())
        .status()
        .map_err(|e| format!("Could not start FFmpeg ({}): {e}", ffmpeg.display()))?;
    if !status.success() {
        let _ = std::fs::remove_file(&tmp);
        return Err(format!("FFmpeg could not add the chapters ({status})."));
    }
    std::fs::rename(&tmp, video).map_err(|e| format!("{}: {e}", video.display()))
}

/// Where finished pictures go.
enum Sink {
    Png { out: PathBuf, numbered: bool },
    Video(VideoOut),
}

/// An H.264 video FFmpeg writes as RGBA frames are handed to it (the Fast engine's videos and
/// the tutorials, `crate::clip_record`).
pub struct VideoOut {
    child: Child,
    stdin: ChildStdin,
}

impl VideoOut {
    /// Frames of `size` at `fps`, written to `out`; with `scale_to`, fitted into that size (black
    /// bars where the shape differs), so a window that opened a little smaller still gives it.
    pub fn open(ffmpeg: &Path, size: (u32, u32), fps: u32, out: &Path, scale_to: Option<(u32, u32)>) -> Result<Self, String> {
        let encoder = encoder(ffmpeg).ok_or("This FFmpeg has no H.264 encoder that works here.")?;
        let (input, rate_fps) = (format!("{}x{}", size.0, size.1), fps.to_string());
        let mut cmd = hidden(ffmpeg);
        cmd.args([
            "-y",
            "-hide_banner",
            "-loglevel",
            "error",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgba",
            "-s",
            &input,
            "-r",
            &rate_fps,
            "-i",
            "-",
        ]);
        let (w, h) = scale_to.unwrap_or(size);
        if let Some((w, h)) = scale_to.filter(|s| *s != size) {
            cmd.args(["-vf", &format!("scale={w}:{h}:force_original_aspect_ratio=decrease,pad={w}:{h}:(ow-iw)/2:(oh-ih)/2")]);
        }
        cmd.args(["-c:v", encoder, "-pix_fmt", "yuv420p", "-movflags", "+faststart"]);
        let rate = format!("{}k", bitrate_kbit(w, h, fps));
        cmd.args(["-b:v", &rate]);
        cmd.arg(out).stdin(Stdio::piped()).stdout(Stdio::null()).stderr(Stdio::null());
        let mut child = cmd.spawn().map_err(|e| format!("Could not start FFmpeg ({}): {e}", ffmpeg.display()))?;
        let stdin = child.stdin.take().ok_or("FFmpeg took no input.")?;
        Ok(Self { child, stdin })
    }

    pub fn write(&mut self, rgba: &[u8]) -> Result<(), String> {
        self.stdin.write_all(rgba).map_err(|e| format!("FFmpeg stopped taking frames: {e}"))
    }

    /// Ends the video and waits for FFmpeg to finish writing it.
    pub fn finish(self) -> Result<(), String> {
        let Self { mut child, stdin } = self;
        drop(stdin);
        let status = child.wait().map_err(|e| e.to_string())?;
        if !status.success() {
            return Err(format!("FFmpeg stopped ({status})."));
        }
        Ok(())
    }
}

impl Sink {
    fn open(p: &RenderPrefs, out: &Path, ffmpeg: Option<&Path>) -> Result<Self, String> {
        if p.output != Output::Video {
            return Ok(Self::Png { out: out.to_path_buf(), numbered: p.output == Output::Sequence });
        }
        let ffmpeg = ffmpeg.ok_or("FFmpeg was not found.")?;
        Ok(Self::Video(VideoOut::open(ffmpeg, (p.width, p.height), p.fps, out, None)?))
    }

    fn write(&mut self, index: u32, size: (u32, u32), rgba: &[u8]) -> Result<(), String> {
        match self {
            Self::Png { out, numbered } => {
                let path = if *numbered { numbered_frame(out, index) } else { out.clone() };
                write_png(&path, size, rgba)
            }
            Self::Video(v) => v.write(rgba),
        }
    }

    fn finish(self) -> Result<(), String> {
        match self {
            Self::Video(v) => v.finish(),
            Self::Png { .. } => Ok(()),
        }
    }
}

/// `model.png` → `model_0012.png`.
fn numbered_frame(out: &Path, index: u32) -> PathBuf {
    let stem = out.file_stem().map_or_else(|| "frame".into(), |s| s.to_string_lossy().into_owned());
    out.with_file_name(format!("{stem}_{index:04}.png"))
}

fn write_png(path: &Path, (w, h): (u32, u32), rgba: &[u8]) -> Result<(), String> {
    let file = std::fs::File::create(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut enc = png::Encoder::new(std::io::BufWriter::new(file), w, h);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    enc.set_compression(png::Compression::Fast);
    enc.write_header().and_then(|mut wr| wr.write_image_data(rgba)).map_err(|e| format!("{}: {e}", path.display()))
}

/// What a video needs to run its own balls and draw them.
#[derive(Debug)]
pub struct BallClip {
    pub input: RunInput,
    /// Each kind of ball: its slot and main and edge colours, taken in turn.
    pub kinds: Vec<(SlotId, u32, u32)>,
    pub center: DVec3,
    /// A level's balls once delivered.
    pub delivered: (u32, u32),
    pub cap: usize,
}

impl BallClip {
    /// The moment's balls, each keeping its colours while others are taken out.
    pub fn instances(&self, m: &Moment) -> Vec<Instance> {
        let n = m.balls.len().min(self.cap);
        m.balls[..n]
            .iter()
            .enumerate()
            .map(|(k, (r, p))| {
                let delivered = m.delivered.get(k).copied().unwrap_or(false);
                let (slot, color, edge) = self.kinds[m.ids.get(k).copied().unwrap_or(k) % self.kinds.len()];
                let (color, edge) = if m.level && delivered { self.delivered } else { (color, edge) };
                let model = crate::view::ball_model(r, p, self.center);
                Instance { slot, model, color, edge, pick: 0, flags: 0 }
            })
            .collect()
    }
}

/// One picture to draw: where each of the model's parts stands, and the balls.
struct Picture {
    posed: Posed,
    balls: Vec<Instance>,
}

/// The frame loop's part of a Fast render: a picture a frame, in turn.
pub struct FastDraw {
    pictures: Receiver<Picture>,
    /// To the writer; dropped when the last picture has gone.
    frames: Option<SyncSender<Vec<u8>>>,
    /// The model's parts as they stand, the poses replacing where each is.
    base: Vec<Instance>,
    camera: OrbitCamera,
    turntable: Option<f32>,
    /// Each frame's camera, from the timeline's camera track (else the camera stands, or turns).
    cameras: Vec<OrbitCamera>,
    size: (u32, u32),
    passes: u32,
    options: LookOptions,
    /// Flexible parts bent away from their own mesh: each has a slot of its own, so the shape
    /// never reaches the model on screen.
    bent: std::collections::HashMap<usize, SlotId>,
    drawn: u32,
    count: u32,
    target: Option<(wgpu::Texture, wgpu::Buffer, u32)>,
}

impl FastDraw {
    /// Pictures drawn so far.
    pub fn drawn(&self) -> u32 {
        self.drawn
    }

    /// Draws the next picture if one is ready. False once there is nothing left to draw.
    pub fn step(&mut self, r: &mut Renderer, device: &wgpu::Device, queue: &wgpu::Queue, format: wgpu::TextureFormat) -> bool {
        let picture = match self.pictures.try_recv() {
            Ok(m) => m,
            Err(TryRecvError::Empty) => return true,
            Err(TryRecvError::Disconnected) => {
                self.frames = None;
                return false;
            }
        };
        let (w, h) = self.size;
        let (tex, buf, row) = self.target.get_or_insert_with(|| {
            let tex = device.create_texture(&wgpu::TextureDescriptor {
                label: Some("fast render"),
                size: wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
                view_formats: &[],
            });
            let row = (w * 4).div_ceil(256) * 256;
            let buf = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("fast render readback"),
                size: u64::from(row * h),
                usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
            (tex, buf, row)
        });
        let mut camera = self.cameras.get(self.drawn as usize).copied().unwrap_or(self.camera);
        if let Some(start) = self.turntable {
            camera.yaw = start + std::f32::consts::TAU * self.drawn as f32 / self.count.max(1) as f32;
        }
        for (inst, shape) in &picture.posed.shapes {
            match shape {
                Some(mesh) => {
                    let slot = *self.bent.entry(*inst).or_insert_with(|| r.create_slot());
                    r.set_dynamic(slot, mesh);
                }
                None => {
                    self.bent.remove(inst);
                }
            }
        }
        let mut list: Vec<Instance> = self.base.iter().zip(&picture.posed.models).map(|(i, &model)| Instance { model, ..*i }).collect();
        for (&inst, &slot) in &self.bent {
            list[inst].slot = slot;
        }
        list.extend(picture.balls);
        r.render_export(&tex.create_view(&Default::default()), self.size, &camera, self.passes, &self.options, &list, self.drawn == 0);
        let mut enc = device.create_command_encoder(&Default::default());
        enc.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo { texture: tex, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
            wgpu::TexelCopyBufferInfo {
                buffer: buf,
                layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(*row), rows_per_image: Some(h) },
            },
            wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
        );
        queue.submit([enc.finish()]);
        let slice = buf.slice(..);
        slice.map_async(wgpu::MapMode::Read, |_| {});
        let _ = device.poll(wgpu::PollType::Wait { submission_index: None, timeout: None });
        let mut rgba = Vec::with_capacity((w * h * 4) as usize);
        {
            let data = slice.get_mapped_range().expect("mapped above");
            let bgra = matches!(format, wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Bgra8UnormSrgb);
            for y in 0..h as usize {
                let (line, _) = data[y * *row as usize..][..w as usize * 4].as_chunks::<4>();
                rgba.extend(line.iter().flat_map(|&[a, g, b, _]| if bgra { [b, g, a, 255] } else { [a, g, b, 255] }));
            }
        }
        buf.unmap();
        self.drawn += 1;
        if let Some(tx) = &self.frames {
            let _ = tx.send(rgba);
        }
        true
    }
}

/// Starts the two workers, and returns the frame loop's part.
#[allow(clippy::too_many_arguments)]
pub fn start(
    job: kb_sim::export::ExportJob,
    prefs: &RenderPrefs,
    camera: OrbitCamera,
    base: Vec<Instance>,
    out: &Path,
    ffmpeg: Option<PathBuf>,
    balls: Option<(BallClip, Recording)>,
    lib: Arc<Library>,
    cancel: Arc<AtomicBool>,
    tx: Sender<Update>,
) -> FastDraw {
    let count = if prefs.animated() { prefs.frames() } else { 1 };
    // The timeline's camera track moves the camera over a video of the timeline, unless the
    // camera turns round (a turntable) or looks from a side.
    let cameras: Vec<OrbitCamera> = if prefs.animated() && !prefs.turntable && prefs.camera.yaw_pitch().is_none() {
        (0..count as usize).map_while(|f| job.camera_at(f, &camera)).collect()
    } else {
        Vec::new()
    };
    let (picture_tx, pictures) = sync_channel(2);
    let (c, note) = (cancel.clone(), tx.clone());
    std::thread::spawn(move || {
        if let Some((clip, recording)) = balls {
            let _ = note.send(Update::Phase("Finding where the balls go in…"));
            if let Ok(Ok(prep)) = Prepared::start(clip.input.clone()).recv()
                && let Some(setup) = prep.saved.clone().or_else(|| prep.det.setup.clone())
            {
                let _ = note.send(Update::Phase("Drawing:"));
                let mut job = job;
                record(prep, setup, recording, &c, |m| {
                    let picture = Picture { posed: job.posed_at(&m.poses, &lib), balls: clip.instances(&m) };
                    picture_tx.send(picture).is_ok()
                });
                return;
            }
            let _ = note.send(Update::Log("No input for balls was found, so the video has none.".into()));
            let _ = note.send(Update::Phase("Drawing:"));
        }
        job.play(count as usize, &lib, &c, |posed| picture_tx.send(Picture { posed, balls: Vec::new() }).is_ok());
    });
    let (frame_tx, frame_rx) = sync_channel::<Vec<u8>>(4);
    let (p, o, size) = (prefs.clone(), out.to_path_buf(), (prefs.width, prefs.height));
    std::thread::spawn(move || {
        let run = || {
            let mut sink = Sink::open(&p, &o, ffmpeg.as_deref())?;
            let mut done = 0;
            for rgba in &frame_rx {
                sink.write(done, size, &rgba)?;
                done += 1;
                let _ = tx.send(Update::Progress(done, count, 0, 0));
                if cancel.load(Ordering::Relaxed) {
                    return Err("Cancelled".to_string());
                }
            }
            sink.finish()?;
            if cancel.load(Ordering::Relaxed) || done < count {
                return Err("Cancelled".to_string());
            }
            let written = if p.output == Output::Sequence { first_frame(&o) } else { o.clone() };
            Ok(if p.output == Output::Video { None } else { crate::render::load_png(&written) })
        };
        let result = run();
        let _ = tx.send(Update::Done(result));
    });
    let turntable = (prefs.animated() && prefs.turntable).then_some(camera.yaw);
    let options = LookOptions { gap_ldu: prefs.gap_mm as f32 / 0.4, round_ldu: prefs.round_ldu as f32, ..Default::default() };
    FastDraw {
        pictures,
        frames: Some(frame_tx),
        base,
        camera,
        turntable,
        cameras,
        size,
        passes: prefs.passes.max(1),
        options,
        bent: Default::default(),
        drawn: 0,
        count,
        target: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bitrates_suit_the_picture() {
        assert_eq!(bitrate_kbit(1920, 1080, 30) / 1000, 10);
        assert_eq!(bitrate_kbit(1920, 1080, 60) / 1000, 20);
        assert_eq!(bitrate_kbit(16, 16, 24), 1500);
    }

    #[test]
    fn frames_are_numbered_after_the_output() {
        assert_eq!(numbered_frame(Path::new("a/model.png"), 12), Path::new("a/model_0012.png"));
    }

    #[test]
    fn a_png_comes_out_as_it_went_in() {
        let path = std::env::temp_dir().join(format!("kb-fast-{}.png", std::process::id()));
        let rgba: Vec<u8> = (0..16u8).collect();
        write_png(&path, (2, 2), &rgba).expect("written");
        let dec = png::Decoder::new(std::io::BufReader::new(std::fs::File::open(&path).expect("there")));
        let mut reader = dec.read_info().expect("a PNG");
        let mut back = vec![0; reader.output_buffer_size().expect("sized")];
        reader.next_frame(&mut back).expect("a frame");
        std::fs::remove_file(&path).ok();
        assert_eq!(back, rgba);
    }
}
