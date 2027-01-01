//! Pictures for agents (`docs/plans/agent-tools.md`, phase 2): the window's own view drawn
//! offscreen, so selection, hiding, ghosts and overlays show as on screen, from chosen sides,
//! framed on chosen parts, with their handles written beside them. What the agent asks for is
//! set for the picture only: the user's view, flags and overlays come back after it.

use crate::App;
use base64::Engine;
use glam::{DVec3, Vec3};
use kb_render::{OrbitCamera, wgpu};
use kb_sim::handles::Handles;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

/// The most pictures one call returns.
pub const MAX_VIEWS: usize = 6;
/// The most labels one picture carries.
const MAX_LABELS: usize = 40;

/// What an agent asks to see.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Picture {
    pub width: u32,
    pub height: u32,
    /// `current`, `front`, `back`, `left`, `right`, `top`, `three-quarter`, or `yaw,pitch` in
    /// degrees; one picture each. Empty: the current view.
    #[serde(default)]
    pub views: Vec<String>,
    /// Frame these parts (handles).
    #[serde(default)]
    pub focus: Vec<String>,
    /// Draw these as selected.
    #[serde(default)]
    pub highlight: Vec<String>,
    /// Show only these parts; `moving` shows only parts that move.
    #[serde(default)]
    pub isolate: Vec<String>,
    /// Ghost the rest instead of hiding it.
    #[serde(default)]
    pub ghost: bool,
    /// `connectors`, `joints`, `gears`, `bodies` (each body in its own colour), `missing`.
    #[serde(default)]
    pub overlays: Vec<String>,
    /// Write handles beside these parts; `focus` and `highlight` are labelled anyway when this is
    /// true and names nothing.
    #[serde(default)]
    pub labels: Vec<String>,
    #[serde(default)]
    pub label: bool,
}

/// A side to look from: (yaw, pitch) in radians, or `None` for the window's own camera.
pub(crate) fn side(s: &str) -> Result<Option<(f32, f32)>, String> {
    use crate::render::CameraView as V;
    let v = match s.trim().to_ascii_lowercase().as_str() {
        "" | "current" => V::Current,
        "front" => V::Front,
        "back" => V::Back,
        "left" => V::Left,
        "right" => V::Right,
        "top" => V::Top,
        "three-quarter" | "threequarter" | "3/4" | "iso" => V::ThreeQuarter,
        other => {
            let n: Vec<f32> = other.split(',').filter_map(|x| x.trim().parse().ok()).collect();
            let [yaw, pitch] = n[..] else {
                return Err(format!("view `{s}`: use current, front, back, left, right, top, three-quarter or `yaw,pitch` in degrees"));
            };
            return Ok(Some((yaw.to_radians(), pitch.clamp(-89.0, 89.0).to_radians())));
        }
    };
    Ok(v.yaw_pitch())
}

/// World box of each scene instance, as it stands (posed in Simulate).
pub(crate) fn instance_boxes(m: &kb_sim::model::Model) -> Vec<(DVec3, DVec3)> {
    let scene = &m.loaded.scene;
    scene
        .instances
        .iter()
        .enumerate()
        .map(|(i, inst)| {
            let mut xf = inst.xform;
            let mut local = None;
            if let Some(c) = &m.conn
                && let Some(Some(p)) = c.part_of.get(i)
            {
                let part = &c.parts[*p as usize];
                local = part.bounds;
                let body = c.graph.cluster_of[*p as usize] as usize;
                if let Some(pose) = m.mech.as_ref().and_then(|mech| mech.poses.get(body)) {
                    xf = *pose * part.xform;
                } else {
                    xf = part.xform;
                }
            }
            // Without part data (a helper's bent piece), the mesh's own box where it is placed.
            if local.is_none() {
                let key = m.loaded.instance_key.get(i).copied().unwrap_or(u32::MAX);
                if let Some(b) = m.key_bounds.get(key as usize).copied().flatten() {
                    (local, xf) = (Some(b), inst.xform);
                }
            }
            let (lo, hi) = local.unwrap_or((DVec3::splat(-10.0), DVec3::splat(10.0)));
            let mut a = DVec3::MAX;
            let mut b = DVec3::MIN;
            for k in 0..8 {
                let c = DVec3::new(
                    if k & 1 == 0 { lo.x } else { hi.x },
                    if k & 2 == 0 { lo.y } else { hi.y },
                    if k & 4 == 0 { lo.z } else { hi.z },
                );
                let w = xf.transform_point3(c);
                a = a.min(w);
                b = b.max(w);
            }
            (a, b)
        })
        .collect()
}

pub(crate) fn resolve_all(h: &Handles, list: &[String]) -> Result<Vec<usize>, String> {
    let mut v = Vec::new();
    for s in list {
        v.extend(h.resolve(s)?);
    }
    v.sort_unstable();
    v.dedup();
    Ok(v)
}

impl App {
    /// The pictures `p` asks for, as PNGs in base64, drawn now on the UI thread.
    pub(crate) fn live_picture(&mut self, p: &Picture) -> Result<Value, String> {
        if !crate::mcp::SIZES.contains(&p.width) || !crate::mcp::SIZES.contains(&p.height) {
            return Err(format!("width and height must be from {} to {}", crate::mcp::SIZES.start(), crate::mcp::SIZES.end()));
        }
        let sides: Vec<Option<(f32, f32)>> =
            if p.views.is_empty() { vec![None] } else { p.views.iter().map(|s| side(s)).collect::<Result<_, _>>()? };
        if sides.len() > MAX_VIEWS {
            return Err(format!("at most {MAX_VIEWS} views in one call"));
        }
        let m = self.model.as_ref().ok_or("no model is open")?;
        if !m.all_ready() || m.model.conn_busy() {
            return Err("the model is still loading or being rebuilt; ask again in a moment".into());
        }
        let h = Handles::new(&m.model);
        let focus = resolve_all(&h, &p.focus)?;
        let highlight = resolve_all(&h, &p.highlight)?;
        let moving_only = p.isolate.iter().any(|s| s.trim().eq_ignore_ascii_case("moving"));
        let named: Vec<String> = p.isolate.iter().filter(|s| !s.trim().eq_ignore_ascii_case("moving")).cloned().collect();
        let mut shown = resolve_all(&h, &named)?;
        if moving_only {
            let mech = m.model.mech.as_ref().ok_or("the mechanism is not built yet")?;
            shown.extend((0..m.model.loaded.scene.instances.len()).filter(|&i| {
                m.model
                    .body_of_instance(i)
                    .and_then(|b| mech.bodies.get(b as usize))
                    .is_some_and(|b| b.coord.is_some() || b.slide_coord.is_some())
            }));
        }
        let labelled = if !p.labels.is_empty() {
            resolve_all(&h, &p.labels)?
        } else if p.label {
            let mut v = [focus.clone(), highlight.clone()].concat();
            v.sort_unstable();
            v.dedup();
            v
        } else {
            Vec::new()
        };
        let overlays = kb_sim::conn_view::OverlayOptions::parse(&p.overlays.join(",").replace("bodies", "clusters"));
        let boxes = instance_boxes(&m.model);
        let union = |set: &[usize]| {
            let (mut lo, mut hi) = (DVec3::MAX, DVec3::MIN);
            for &i in set {
                lo = lo.min(boxes[i].0);
                hi = hi.max(boxes[i].1);
            }
            (lo.x <= hi.x).then_some((lo, hi))
        };
        let framing = if !focus.is_empty() {
            union(&focus)
        } else if !shown.is_empty() {
            union(&shown)
        } else {
            // The parts themselves: `Model::bounds` leaves room for the floor around them.
            union(&(0..boxes.len()).collect::<Vec<_>>())
        };
        let mut labels: Vec<(String, Vec3)> = Vec::new();
        for &i in labelled.iter().take(MAX_LABELS) {
            if let Some(name) = h.get(i) {
                let (lo, hi) = boxes[i];
                labels.push((name.to_string(), ((lo + hi) * 0.5).as_vec3()));
            }
        }
        labels.dedup_by(|a, b| a.0 == b.0);

        let base = self.camera;
        // The user's overlays, as the frame loop chooses them (none but bodies while posed).
        let users = {
            let mode = self.overlay.for_mode(m.build);
            if m.model.posed() {
                kb_sim::conn_view::OverlayOptions { clusters: mode.clusters, settings: mode.settings, ..Default::default() }
            } else {
                mode
            }
        };
        let g = self.gfx.as_mut().ok_or("the window is not drawing")?;
        let m = self.model.as_ref().ok_or("no model is open")?;
        let n = m.model.loaded.scene.instances.len().min(g.renderer.instance_count());
        let saved: Vec<u32> = (0..n).map(|i| g.renderer.instance_flags(i)).collect();
        use kb_render::{INST_GHOST, INST_HIDDEN, INST_HOVERED, INST_SELECTED};
        let ours = !highlight.is_empty() || !shown.is_empty() || !focus.is_empty();
        for (i, &f) in saved.iter().enumerate() {
            let mut f = if ours { f & !(INST_SELECTED | INST_HOVERED) } else { f & !INST_HOVERED };
            if highlight.binary_search(&i).is_ok() {
                f |= INST_SELECTED;
            }
            if !shown.is_empty() && !shown.contains(&i) {
                f |= if p.ghost { INST_GHOST } else { INST_HIDDEN };
            } else if !shown.is_empty() {
                f &= !(INST_GHOST | INST_HIDDEN);
            }
            g.renderer.set_instance_flags(i, f);
        }
        let changed_overlays = !p.overlays.is_empty();
        if changed_overlays {
            m.apply_overlays(&mut g.renderer, overlays);
        }
        let mut pictures = Vec::new();
        let mut result = Ok(());
        for s in &sides {
            let mut cam = base;
            if let Some((yaw, pitch)) = s {
                (cam.yaw, cam.pitch) = (*yaw, *pitch);
            }
            // Another side, or chosen parts: framed on them; the current view stays as it is.
            if (s.is_some() || !focus.is_empty() || !shown.is_empty())
                && let Some(b) = framing
            {
                fit(&mut cam, b, p.width as f32 / p.height as f32);
            }
            match draw(g, (p.width, p.height), &cam) {
                Ok(mut px) => {
                    write_labels(&mut px, (p.width, p.height), &cam, &labels);
                    pictures.push(png(&px, (p.width, p.height))?);
                }
                Err(e) => {
                    result = Err(e);
                    break;
                }
            }
        }
        for (i, &f) in saved.iter().enumerate() {
            g.renderer.set_instance_flags(i, f);
        }
        if changed_overlays {
            // The user's overlays come back now (the next request may come before a frame), and
            // the tints that ride on them on the next frame.
            m.apply_overlays(&mut g.renderer, users);
            self.applied_overlay = None;
        }
        result?;
        Ok(json!({
            "pngs": pictures,
            "views": if p.views.is_empty() { vec!["current".to_string()] } else { p.views.clone() },
            "labelled": labels.iter().map(|l| l.0.clone()).collect::<Vec<_>>(),
        }))
    }
}

/// Aims `cam` (keeping its sides) at the middle of the box and moves it back until every corner
/// is inside the picture, with a margin.
pub(crate) fn fit(cam: &mut OrbitCamera, (lo, hi): (DVec3, DVec3), aspect: f32) {
    // Small parts are framed with some of what is around them.
    let grow = (DVec3::splat(24.0) - (hi - lo)).max(DVec3::ZERO) * 0.5;
    let (lo, hi) = ((lo - grow).as_vec3(), (hi + grow).as_vec3());
    let c = (lo + hi) * 0.5;
    cam.target = c;
    cam.distance = 1.0;
    let e = (cam.eye() - c).normalize();
    let right = e.cross(kb_render::UP).normalize_or(Vec3::X);
    let up = right.cross(e);
    let tv = (cam.fov_y * 0.5).tan() * 0.88;
    let th = tv * aspect;
    let mut d: f32 = 1.0;
    for k in 0..8 {
        let corner =
            Vec3::new(if k & 1 == 0 { lo.x } else { hi.x }, if k & 2 == 0 { lo.y } else { hi.y }, if k & 4 == 0 { lo.z } else { hi.z }) - c;
        let along = corner.dot(e);
        d = d.max(along + corner.dot(right).abs() / th).max(along + corner.dot(up).abs() / tv);
    }
    cam.distance = d;
}

/// The renderer's view from `cam` into RGBA pixels.
fn draw(g: &mut crate::Gfx, (w, h): (u32, u32), cam: &OrbitCamera) -> Result<Vec<u8>, String> {
    let format = g.gpu.config.format;
    let tex = g.gpu.device.create_texture(&wgpu::TextureDescriptor {
        label: Some("agent picture"),
        size: wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    let row = (w * 4).div_ceil(256) * 256;
    let buf = g.gpu.device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("agent picture readback"),
        size: u64::from(row * h),
        usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let mut enc = g.gpu.device.create_command_encoder(&Default::default());
    let vp = kb_render::Viewport { x: 0.0, y: 0.0, w: w as f32, h: h as f32 };
    g.renderer.render(&mut enc, &tex.create_view(&Default::default()), (w, h), vp, cam);
    enc.copy_texture_to_buffer(
        wgpu::TexelCopyTextureInfo { texture: &tex, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
        wgpu::TexelCopyBufferInfo {
            buffer: &buf,
            layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: Some(h) },
        },
        wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
    );
    g.gpu.queue.submit([enc.finish()]);
    g.renderer.after_submit();
    buf.map_async(wgpu::MapMode::Read, .., |_| {});
    g.gpu.device.poll(wgpu::PollType::Wait { submission_index: None, timeout: None }).map_err(|e| e.to_string())?;
    let data = buf.get_mapped_range(..).map_err(|e| e.to_string())?;
    let mut px = Vec::with_capacity((w * h * 4) as usize);
    for y in 0..h {
        let start = (y * row) as usize;
        px.extend_from_slice(&data[start..start + (w * 4) as usize]);
    }
    drop(data);
    buf.unmap();
    if matches!(format, wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Bgra8UnormSrgb) {
        for c in px.as_chunks_mut::<4>().0 {
            c.swap(0, 2);
        }
    }
    for c in px.as_chunks_mut::<4>().0 {
        c[3] = 255;
    }
    Ok(px)
}

fn png(px: &[u8], (w, h): (u32, u32)) -> Result<String, String> {
    let mut out = Vec::new();
    let mut enc = png::Encoder::new(&mut out, w, h);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    enc.write_header().and_then(|mut wr| wr.write_image_data(px)).map_err(|e| e.to_string())?;
    Ok(base64::engine::general_purpose::STANDARD.encode(out))
}

/// Writes each label at its part, in a dark box with a dot on the part, moving a label down past
/// one already written.
fn write_labels(px: &mut [u8], (w, h): (u32, u32), cam: &OrbitCamera, labels: &[(String, Vec3)]) {
    use ab_glyph::{Font, FontRef, PxScale, ScaleFont};
    if labels.is_empty() {
        return;
    }
    let Ok(font) = FontRef::try_from_slice(include_bytes!("../assets/fonts/Inter-SemiBold.ttf")) else { return };
    let size = (h as f32 / 50.0).clamp(12.0, 22.0);
    let sf = font.as_scaled(PxScale::from(size));
    let vp = cam.view_proj(w as f32 / h as f32);
    let mut placed: Vec<[f32; 4]> = Vec::new();
    let mut blend = |x: i32, y: i32, c: [u8; 3], a: f32| {
        if x < 0 || y < 0 || x >= w as i32 || y >= h as i32 || a <= 0.0 {
            return;
        }
        let k = ((y as u32 * w + x as u32) * 4) as usize;
        for j in 0..3 {
            px[k + j] = (f32::from(px[k + j]) * (1.0 - a) + f32::from(c[j]) * a) as u8;
        }
    };
    // Every part's point on the picture first, so a label keeps off the other parts' dots too.
    let points: Vec<Option<(f32, f32)>> = labels
        .iter()
        .map(|(_, at)| {
            let clip = vp * at.extend(1.0);
            (clip.w > 0.0).then(|| ((clip.x / clip.w * 0.5 + 0.5) * w as f32, (0.5 - clip.y / clip.w * 0.5) * h as f32))
        })
        .collect();
    for ((text, _), point) in labels.iter().zip(&points) {
        let Some((sx, sy)) = *point else { continue };
        let tw: f32 = text.chars().map(|c| sf.h_advance(sf.glyph_id(c))).sum();
        let (pad, th) = (size * 0.3, sf.ascent() - sf.descent());
        let (bw, bh) = (tw + 2.0 * pad, th + pad);
        let free = |x0: f32, y0: f32| {
            let r = [x0 - 2.0, y0 - 2.0, x0 + bw + 2.0, y0 + bh + 2.0];
            x0 >= 1.0
                && y0 >= 1.0
                && x0 + bw < w as f32 - 1.0
                && y0 + bh < h as f32 - 1.0
                && !placed.iter().any(|p| r[0] < p[2] && r[2] > p[0] && r[1] < p[3] && r[3] > p[1])
                && !points.iter().flatten().any(|&(px, py)| px > r[0] - 5.0 && px < r[2] + 5.0 && py > r[1] - 5.0 && py < r[3] + 5.0)
        };
        // Beside the dot first, then further out all round it.
        let gap = size * 0.6;
        let spots = |k: f32| {
            let (d, e) = (k * (bh + 6.0), k * (bh + 6.0));
            [
                (sx + gap + d, sy - bh * 0.5),
                (sx - gap - bw - d, sy - bh * 0.5),
                (sx - bw * 0.5, sy - gap - bh - e),
                (sx - bw * 0.5, sy + gap + e),
                (sx + gap + d, sy - gap - bh - e),
                (sx + gap + d, sy + gap + e),
                (sx - gap - bw - d, sy - gap - bh - e),
                (sx - gap - bw - d, sy + gap + e),
            ]
        };
        let (x0, y0) = (0..8)
            .flat_map(|k| spots(k as f32))
            .find(|&(x, y)| free(x, y))
            .unwrap_or(((sx + gap).clamp(1.0, w as f32 - bw - 1.0), (sy - bh * 0.5).clamp(1.0, h as f32 - bh - 1.0)));
        placed.push([x0, y0, x0 + bw, y0 + bh]);
        // A label moved off its part gets a line back to it, to the box's nearest point.
        let (ex, ey) = (sx.clamp(x0, x0 + bw), sy.clamp(y0, y0 + bh));
        if (ey - sy).abs() > 4.0 || (ex - sx).abs() > gap + 2.0 {
            let steps = (ex - sx).abs().max((ey - sy).abs()).ceil() as i32;
            for k in 0..=steps {
                let t = k as f32 / steps.max(1) as f32;
                let (x, y) = (sx + (ex - sx) * t, sy + (ey - sy) * t);
                blend(x as i32, y as i32, [255, 255, 255], 0.9);
                blend(x as i32 + 1, y as i32, [20, 20, 28], 0.6);
            }
        }
        // The dot on the part, and the box.
        for dy in -4..=4 {
            for dx in -4..=4 {
                let d = ((dx * dx + dy * dy) as f32).sqrt();
                if d <= 4.5 {
                    blend(sx as i32 + dx, sy as i32 + dy, if d > 3.0 { [255, 255, 255] } else { [20, 20, 28] }, 1.0);
                }
            }
        }
        for y in y0 as i32..(y0 + bh) as i32 {
            for x in x0 as i32..(x0 + bw) as i32 {
                blend(x, y, [20, 20, 28], 0.82);
            }
        }
        let mut caret = x0 + pad;
        let base = y0 + pad * 0.5 + sf.ascent();
        for ch in text.chars() {
            let id = sf.glyph_id(ch);
            let glyph = id.with_scale_and_position(PxScale::from(size), ab_glyph::point(caret, base));
            caret += sf.h_advance(id);
            if let Some(o) = font.outline_glyph(glyph) {
                let b = o.px_bounds();
                o.draw(|gx, gy, cov| blend(b.min.x as i32 + gx as i32, b.min.y as i32 + gy as i32, [255, 255, 255], cov));
            }
        }
    }
}
