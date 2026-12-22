//! The raster "Rendered" look, under the overlays of [`Renderer::render`] (see
//! `docs/research/raster-look-spike.md`). A deferred path drawing the same meshes: shadow maps, a
//! G-buffer, full-screen lighting, sorted translucent parts, and passes averaged in linear light
//! and tone mapped at the end.

use crate::{DEPTH_FORMAT, INSTANCE_ATTRS, InstanceRaw, Lod, MESH_ATTRS, OrbitCamera, Renderer, Viewport};
use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3, Vec4};
use kb_mesh::Vertex;

const HDR: wgpu::TextureFormat = wgpu::TextureFormat::Rgba16Float;
const ALBEDO: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;
const ID: wgpu::TextureFormat = wgpu::TextureFormat::R32Uint;
const SHADOW: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
/// The colour translucent parts leave in each shadow map's light, at most this size (it is soft).
const TINT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;
const TINT_SIZE: u32 = 512;
/// Passes added once the view stops moving.
const STILL_PASSES: u32 = 32;
/// Frames without a change before a view counts as still: a simulation steps slower than the view
/// draws, and the frames between its steps must not start refining.
const REST_FRAMES: u32 = 6;
/// Shadow maps from points on the key light, and from directions of the sky.
const KEY_MAPS: usize = 8;
const SKY_MAPS: usize = 8;
const MAPS: usize = KEY_MAPS + SKY_MAPS;
/// Sky directions to draw from: each map keeps to its own share of the sky's light, so swapping
/// one for the next softens the shadows without changing how bright anything is.
const SKY_SET: u32 = 64;
/// Parts whose whole set of shadow maps can be redrawn every frame while they move; more than this
/// and fewer maps follow each frame, so the shadows trail a little instead of the frame rate falling.
const CHANGING_CASTERS: usize = 2000;
/// A map's matrix in `Look::map_buf`: a dynamic offset must be this aligned.
const MAP_STRIDE: u64 = 256;
/// A map's light as the shader takes it: its matrix, then its layer and the tint map's scale.
const MAP_LIGHT_SIZE: u64 = 80;

/// How the look is lit. The key and the floor's bounce are the best of a sweep against Cycles.
#[derive(Debug, Clone, Copy)]
pub struct LookOptions {
    pub round_ldu: f32,
    pub gap_ldu: f32,
    pub key: f32,
    pub env_strength: f32,
    pub exposure: f32,
    pub shadow_size: u32,
    /// How far a key map is blurred, as a share of the gap between maps, and a sky map, in texels.
    pub key_soft: f32,
    pub sky_blur: f32,
    pub ao_radius: f32,
    /// How much of the floor's bounce reaches the parts.
    pub bounce: f32,
    /// The floor's colour and what the camera sees behind the model, linear RGB. The floor's
    /// colour also tints the light it sends back up onto the parts.
    pub floor: [f32; 3],
    pub backdrop: [f32; 3],
    /// Behind the model the light's own map shows instead of the backdrop colour.
    pub backdrop_map: bool,
    /// The floor only catches the model's shadows: elsewhere the backdrop shows through it.
    pub shadow_catcher: bool,
}

/// The floor's colour unless chosen: the Blender script's light grey (linear).
pub const FLOOR: [f32; 3] = [0.8; 3];
/// The backdrop unless chosen: plain studio grey (linear).
pub const BACKDROP: [f32; 3] = [0.42; 3];

impl Default for LookOptions {
    fn default() -> Self {
        Self {
            round_ldu: 0.5,
            gap_ldu: 0.5,
            key: 17.0,
            env_strength: 0.5,
            exposure: -0.8,
            shadow_size: 2048,
            key_soft: 0.5,
            sky_blur: 2.0,
            ao_radius: 24.0,
            bounce: 0.7,
            floor: FLOOR,
            backdrop: BACKDROP,
            backdrop_map: false,
            shadow_catcher: false,
        }
    }
}

/// A world map: `w` × `h` linear RGBA, the top row first.
#[derive(Debug, Clone)]
pub struct EnvMap {
    pub w: usize,
    pub h: usize,
    pub pixels: Vec<[f32; 4]>,
}

impl EnvMap {
    /// Halved until it is at most `max_w` wide: a large photo's map stays within what a GPU
    /// takes, and the lighting is the same.
    pub fn fit(mut self, max_w: usize) -> Self {
        while self.w > max_w {
            (self.w, self.h, self.pixels) = halve(self.w, self.h, &self.pixels);
        }
        self
    }

    /// Reads a Radiance `.hdr`: RGBE, flat or run-length coded by scanline, top row first.
    #[allow(clippy::needless_range_loop)] // A channel of each pixel in turn.
    pub fn from_hdr(bytes: &[u8]) -> Result<Self, String> {
        let mut at = 0;
        let mut line = || {
            let start = at;
            let end = bytes[start..].iter().position(|&b| b == b'\n').map(|n| start + n)?;
            at = end + 1;
            Some(&bytes[start..end])
        };
        let head = line().ok_or("not a Radiance file")?;
        if !head.starts_with(b"#?") {
            return Err("not a Radiance file".into());
        }
        while !line().ok_or("no end to the header")?.is_empty() {}
        let size = String::from_utf8_lossy(line().ok_or("no size")?).into_owned();
        let f: Vec<&str> = size.split_whitespace().collect();
        let [ydir, h, xdir, w] = f[..] else { return Err(format!("odd size: {size}")) };
        if ydir != "-Y" || xdir != "+X" {
            return Err(format!("unsupported orientation: {size}"));
        }
        let (w, h): (usize, usize) = (w.parse().map_err(|_| "bad width")?, h.parse().map_err(|_| "bad height")?);
        let mut pixels = Vec::with_capacity(w * h);
        let mut row = vec![[0u8; 4]; w];
        for _ in 0..h {
            let Some(&[a, b, c, d]) = bytes.get(at..at + 4).and_then(|s| <&[u8; 4]>::try_from(s).ok()) else {
                return Err("cut short".into());
            };
            if a == 2 && b == 2 && usize::from(c) << 8 | usize::from(d) == w {
                at += 4;
                for channel in 0..4 {
                    let mut x = 0;
                    while x < w {
                        let n = *bytes.get(at).ok_or("cut short")?;
                        at += 1;
                        let run = n > 128;
                        let count = usize::from(if run { n - 128 } else { n });
                        if count == 0 || x + count > w {
                            return Err("bad scanline".into());
                        }
                        for i in 0..count {
                            row[x + i][channel] = *bytes.get(at + if run { 0 } else { i }).ok_or("cut short")?;
                        }
                        at += if run { 1 } else { count };
                        x += count;
                    }
                }
            } else {
                for p in &mut row {
                    let s = bytes.get(at..at + 4).ok_or("cut short")?;
                    p.copy_from_slice(s);
                    at += 4;
                }
            }
            pixels.extend(row.iter().map(|&[r, g, b, e]| {
                let scale = if e == 0 { 0.0 } else { 2f32.powi(i32::from(e) - 136) };
                [f32::from(r) * scale, f32::from(g) * scale, f32::from(b) * scale, 1.0]
            }));
        }
        Ok(Self { w, h, pixels })
    }
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
struct Globals {
    view_proj: [[f32; 4]; 4],
    inv_view_proj: [[f32; 4]; 4],
    maps: [[[f32; 4]; 4]; MAPS],
    sky_dir: [[f32; 4]; SKY_MAPS],
    sky_weight: [[f32; 4]; SKY_MAPS],
    eye: [f32; 4],
    key_pos: [f32; 4],
    key_axis: [f32; 4],
    res: [f32; 4],
    look: [f32; 4],
    misc: [f32; 4],
    res2: [f32; 4],
    backdrop: [f32; 4],
    stage: [f32; 4],
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
struct LookRaw {
    base: InstanceRaw,
    center: [f32; 3],
    scale: [f32; 3],
}

const EXTRA_ATTRS: [wgpu::VertexAttribute; 10] = {
    let a = INSTANCE_ATTRS;
    let offset = std::mem::size_of::<InstanceRaw>() as u64;
    [
        a[0],
        a[1],
        a[2],
        a[3],
        a[4],
        a[5],
        a[6],
        a[7],
        wgpu::VertexAttribute { format: wgpu::VertexFormat::Float32x3, offset, shader_location: 12 },
        wgpu::VertexAttribute { format: wgpu::VertexFormat::Float32x3, offset: offset + 12, shader_location: 13 },
    ]
};

struct Frame {
    size: (u32, u32),
    albedo: wgpu::TextureView,
    normal: wgpu::TextureView,
    id: wgpu::TextureView,
    depth: wgpu::TextureView,
    light: wgpu::TextureView,
    light_tex: wgpu::Texture,
    /// The lit opaque scene, copied before translucent parts go on top: refraction reads it.
    behind_tex: wgpu::Texture,
    /// Per pixel, how far the translucent walls in front shift what is seen behind them (xyz, LDU),
    /// and the nearest wall's distance from what is behind (w).
    bend: wgpu::TextureView,
    refract: wgpu::BindGroup,
    /// The running mean of the passes since anything moved.
    accum: wgpu::TextureView,
    accum_tex: wgpu::Texture,
    /// A copy of it, to read while parts move.
    history_tex: wgpu::Texture,
    blend: wgpu::BindGroup,
    gbuffer: wgpu::BindGroup,
    copy: wgpu::BindGroup,
    tone: wgpu::BindGroup,
}

pub(crate) struct Look {
    globals: wgpu::Buffer,
    map_buf: wgpu::Buffer,
    map_group: wgpu::BindGroup,
    resolve_buf: wgpu::Buffer,
    main_group: wgpu::BindGroup,
    world_layout: wgpu::BindGroupLayout,
    gbuffer_layout: wgpu::BindGroupLayout,
    resolve_layout: wgpu::BindGroupLayout,
    world: Option<wgpu::BindGroup>,
    env: wgpu::TextureView,
    irr: wgpu::TextureView,
    linear: wgpu::Sampler,
    compare: wgpu::Sampler,
    /// The shadow maps, all fixed to the model: a moving camera redraws none of them.
    maps: wgpu::TextureView,
    map_layers: Vec<wgpu::TextureView>,
    /// Each map's tint: what colour translucent parts in front of its nearest opaque surface leave
    /// in the light (white where there are none), and the depth maps as the tint pass reads them.
    tints: wgpu::TextureView,
    tint_layers: Vec<wgpu::TextureView>,
    tint_read: wgpu::BindGroup,
    /// Depth-map texels per tint-map texel.
    tint_ratio: f32,
    /// Each map's light, its turn in the set, the sky it holds and what it was drawn for.
    map_vp: [Mat4; MAPS],
    map_turn: [u32; MAPS],
    map_sky: [SkySample; SKY_MAPS],
    map_print: u64,
    /// What casts shadows, at a level of detail that doesn't follow the camera: (mesh, instances)
    /// in a buffer of its own, touched only when the model changes.
    casters: Vec<(u32, std::ops::Range<u32>)>,
    /// The translucent parts, after the opaque ones in the same buffer: they tint the light.
    tint_casters: Vec<(u32, std::ops::Range<u32>)>,
    cast_buf: wgpu::Buffer,
    cast_cap: u64,
    /// Maps still showing the model as it was, and the next to redraw.
    stale: usize,
    next_map: usize,
    /// The whole set is due at once: a model seen for the first time.
    fill: bool,
    /// Shadow maps drawn so far.
    maps_drawn: u32,
    /// The light stands by the model's size, which is held and only grows while parts move: a light
    /// following a moving part's bounds would change how bright everything is, frame by frame.
    lo: Vec3,
    hi: Vec3,
    bounds_of: usize,
    /// A render's light stays where its first picture put it, however far parts swing later; the
    /// shadow maps cover this much more than that picture, for them.
    held_bounds: bool,
    map_reach: f32,
    frame: Option<Frame>,
    sky: Vec<SkySample>,
    /// What the images hold, and how many passes went into the running mean.
    print: u64,
    still: u32,
    /// Frames since anything changed.
    rest: u32,
    /// What the camera was, and the frames blended under it while parts moved.
    view_print: u64,
    blended: u32,
    inst_buf: wgpu::Buffer,
    inst_cap: u64,
    shadow: wgpu::RenderPipeline,
    shadow_tint: wgpu::RenderPipeline,
    gbuffer: [wgpu::RenderPipeline; 2],
    floor: wgpu::RenderPipeline,
    light: wgpu::RenderPipeline,
    /// Translucent parts, both sides of each face: multiplying and adding, the order of the faces
    /// within a part doesn't matter.
    tint: wgpu::RenderPipeline,
    spec: wgpu::RenderPipeline,
    /// Refraction, as Eevee does it in screen space: the walls' shifts added up, then the scene
    /// behind redrawn from where each pixel's light really comes from.
    bend: wgpu::RenderPipeline,
    refract: wgpu::RenderPipeline,
    refract_layout: wgpu::BindGroupLayout,
    copy: wgpu::RenderPipeline,
    blend: wgpu::RenderPipeline,
    blend_layout: wgpu::BindGroupLayout,
    tone: wgpu::RenderPipeline,
    /// The tone pass into the scene pass's multisampled colour, for its sample count: the lines
    /// drawn over the look are then anti-aliased like the build view's.
    tone_ms: Option<(u32, wgpu::RenderPipeline)>,
    shader: wgpu::ShaderModule,
    resolve: wgpu::PipelineLayout,
    target: wgpu::TextureFormat,
}

/// The tone pass's pipeline into `format` at `samples` per pixel: a full-screen triangle writes
/// every sample of a pixel alike.
fn tone_pipeline(
    device: &wgpu::Device,
    shader: &wgpu::ShaderModule,
    layout: &wgpu::PipelineLayout,
    format: wgpu::TextureFormat,
    samples: u32,
) -> wgpu::RenderPipeline {
    device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("look tone"),
        layout: Some(layout),
        vertex: wgpu::VertexState { module: shader, entry_point: Some("vs_full"), compilation_options: Default::default(), buffers: &[] },
        primitive: Default::default(),
        depth_stencil: None,
        multisample: wgpu::MultisampleState { count: samples, ..Default::default() },
        fragment: Some(wgpu::FragmentState {
            module: shader,
            entry_point: Some("fs_tone"),
            compilation_options: Default::default(),
            targets: &[Some(wgpu::ColorTargetState { format, blend: None, write_mask: wgpu::ColorWrites::ALL })],
        }),
        multiview_mask: None,
        cache: None,
    })
}

fn f16(v: f32) -> u16 {
    let bits = v.clamp(0.0, 60000.0).to_bits();
    let exp = ((bits >> 23) & 0xff) as i32 - 127 + 15;
    if exp <= 0 {
        return 0;
    }
    ((exp as u32) << 10 | ((bits >> 13) & 0x3ff)) as u16
}

/// Width, height and pixels of one level.
type Mip = (usize, usize, Vec<[f32; 4]>);

fn texture_2d(device: &wgpu::Device, queue: &wgpu::Queue, mips: &[Mip]) -> wgpu::TextureView {
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("look world"),
        size: wgpu::Extent3d { width: mips[0].0 as u32, height: mips[0].1 as u32, depth_or_array_layers: 1 },
        mip_level_count: mips.len() as u32,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: HDR,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
    });
    for (level, (w, h, px)) in mips.iter().enumerate() {
        let half: Vec<u16> = px.iter().flat_map(|p| p.map(f16)).collect();
        queue.write_texture(
            wgpu::TexelCopyTextureInfo {
                texture: &tex,
                mip_level: level as u32,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            bytemuck::cast_slice(&half),
            wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(*w as u32 * 8), rows_per_image: Some(*h as u32) },
            wgpu::Extent3d { width: *w as u32, height: *h as u32, depth_or_array_layers: 1 },
        );
    }
    tex.create_view(&Default::default())
}

fn dir_of(u: f32, v: f32) -> Vec3 {
    let (phi, theta) = (u * std::f32::consts::TAU, v * std::f32::consts::PI);
    Vec3::new(phi.cos() * theta.sin(), theta.cos(), phi.sin() * theta.sin())
}

fn uv_of(d: Vec3) -> (f32, f32) {
    (d.z.atan2(d.x).rem_euclid(std::f32::consts::TAU) / std::f32::consts::TAU, d.y.clamp(-1.0, 1.0).acos() / std::f32::consts::PI)
}

fn fetch(w: usize, h: usize, px: &[[f32; 4]], d: Vec3) -> Vec3 {
    let (u, v) = uv_of(d);
    let x = ((u * w as f32) as usize).min(w - 1);
    let y = ((v * h as f32) as usize).min(h - 1);
    let p = px[y * w + x];
    Vec3::new(p[0], p[1], p[2])
}

fn halve(w: usize, h: usize, px: &[[f32; 4]]) -> (usize, usize, Vec<[f32; 4]>) {
    let (nw, nh) = ((w / 2).max(1), (h / 2).max(1));
    let mut out = vec![[0.0; 4]; nw * nh];
    for y in 0..h {
        for x in 0..w {
            let o = &mut out[(y * nh / h) * nw + x * nw / w];
            for c in 0..4 {
                o[c] += px[y * w + x][c] / ((w / nw) * (h / nh)) as f32;
            }
        }
    }
    (nw, nh, out)
}

fn frame_about(n: Vec3) -> (Vec3, Vec3) {
    let t = (if n.x.abs() > 0.8 { Vec3::Z } else { Vec3::X }).cross(n).normalize();
    (t, n.cross(t))
}

fn parallel(w: usize, h: usize, f: impl Fn(usize, usize) -> [f32; 4] + Sync) -> Vec<[f32; 4]> {
    let threads = std::thread::available_parallelism().map_or(8, usize::from);
    let mut out = vec![[0.0; 4]; w * h];
    std::thread::scope(|s| {
        for (band, rows) in out.chunks_mut(w * (h / threads).max(1)).enumerate() {
            let f = &f;
            let first = band * (h / threads).max(1);
            s.spawn(move || {
                for (i, p) in rows.iter_mut().enumerate() {
                    *p = f(i % w, first + i / w);
                }
            });
        }
    });
    out
}

/// The world map filtered for each roughness (the mip level is `sqrt(rough) * 6`), and the
/// irradiance. Slow-ish, on the CPU.
fn prefilter(env: &EnvMap) -> (Vec<Mip>, Vec<Mip>) {
    // Sources for sampling: smaller for rougher lobes, or a sharp lamp makes fireflies.
    let mut chain = vec![(env.w, env.h, env.pixels.clone())];
    while chain.last().expect("one").0 > 16 {
        let (w, h, p) = chain.last().expect("one");
        chain.push(halve(*w, *h, p));
    }
    let mut mips = vec![chain[0].clone()];
    let (mut w, mut h) = (env.w, env.h);
    for level in 1..=6usize {
        // A tiny map runs out of levels: the last stands in for the rougher ones.
        if w < 2 || h < 2 {
            break;
        }
        (w, h) = (w / 2, h / 2);
        let rough = (level as f32 / 6.0).powi(2);
        let (sw, sh, src) = &chain[(level.saturating_sub(1)).min(chain.len() - 1)];
        let a = rough * rough;
        let px = parallel(w, h, |x, y| {
            let n = dir_of((x as f32 + 0.5) / w as f32, (y as f32 + 0.5) / h as f32);
            let (t, b) = frame_about(n);
            let (mut sum, mut weight) = (Vec3::ZERO, 0.0);
            // Tiny bright lamps: a small texel of a rough level has to find them all.
            const SAMPLES: u32 = 2048;
            for i in 0..SAMPLES >> (6 - level).min(4) {
                let count = SAMPLES >> (6 - level).min(4);
                let (u, v) = ((i as f32 + 0.5) / count as f32, (i as f32 * 0.618_034).fract());
                let cos = ((1.0 - u) / (1.0 + (a * a - 1.0) * u)).sqrt();
                let sin = (1.0 - cos * cos).max(0.0).sqrt();
                let phi = v * std::f32::consts::TAU;
                let h_ = t * (phi.cos() * sin) + b * (phi.sin() * sin) + n * cos;
                let l = h_ * (2.0 * n.dot(h_)) - n;
                let nl = n.dot(l);
                if nl > 0.0 {
                    sum += fetch(*sw, *sh, src, l) * nl;
                    weight += nl;
                }
            }
            let c = sum / f32::max(weight, 1e-4);
            [c.x, c.y, c.z, 1.0]
        });
        mips.push((w, h, px));
    }
    let (sw, sh, src) = chain.get(3).unwrap_or(&chain[0]);
    let (iw, ih) = (64, 32);
    let irr = parallel(iw, ih, |x, y| {
        let n = dir_of((x as f32 + 0.5) / iw as f32, (y as f32 + 0.5) / ih as f32);
        let (t, b) = frame_about(n);
        let mut sum = Vec3::ZERO;
        const SAMPLES: u32 = 512;
        for i in 0..SAMPLES {
            let (u, v) = ((i as f32 + 0.5) / SAMPLES as f32, (i as f32 * 0.618_034).fract());
            let (r, phi) = (u.sqrt(), v * std::f32::consts::TAU);
            let l = t * (r * phi.cos()) + b * (r * phi.sin()) + n * (1.0 - u).sqrt();
            sum += fetch(*sw, *sh, src, l);
        }
        // Cosine-weighted, so the mean is E / pi.
        let c = sum / SAMPLES as f32 * std::f32::consts::PI;
        [c.x, c.y, c.z, 1.0]
    });
    (mips, vec![(iw, ih, irr)])
}

/// A direction of the world (LDraw axes) and its radiance over its probability.
#[derive(Debug, Clone, Copy)]
struct SkySample {
    dir: Vec3,
    weight: Vec3,
}

/// `count` directions of the upper half of the world, picked by how much light each brings,
/// evenly through the distribution. The map's lamps are far smaller and brighter than anything
/// sampled evenly would hit.
fn sky_samples(env: &EnvMap, count: u32) -> Vec<SkySample> {
    let mut chain = (env.w, env.h, env.pixels.clone());
    while chain.0 > 256 {
        chain = halve(chain.0, chain.1, &chain.2);
    }
    let (w, h, px) = chain;
    let solid = |y: usize| {
        let elev = (0.5 - (y as f32 + 0.5) / h as f32) * std::f32::consts::PI;
        elev.cos() * (std::f32::consts::PI / h as f32) * (std::f32::consts::TAU / w as f32)
    };
    let lum = |p: [f32; 4]| 0.2126 * p[0] + 0.7152 * p[1] + 0.0722 * p[2];
    let mut cdf = Vec::with_capacity(w * h / 2);
    let mut total = 0.0;
    for y in 0..h / 2 {
        for x in 0..w {
            total += lum(px[y * w + x]) * solid(y);
            cdf.push(total);
        }
    }
    (0..count)
        .map(|i| {
            let target = halton(i, 2) * total;
            let at = cdf.partition_point(|&c| c < target).min(cdf.len() - 1);
            let (x, y) = (at % w, at / w);
            let (u, v) = ((x as f32 + 0.5) / w as f32, (y as f32 + 0.5) / h as f32);
            let elev = (0.5 - v) * std::f32::consts::PI;
            let phi = -(u - 0.5) * std::f32::consts::TAU;
            let b = Vec3::new(elev.cos() * phi.cos(), elev.cos() * phi.sin(), elev.sin());
            let p = px[y * w + x];
            let pdf = (lum(p) * solid(y) / total) / solid(y);
            SkySample { dir: Vec3::new(b.x, -b.z, b.y), weight: Vec3::new(p[0], p[1], p[2]) / pdf.max(1e-6) }
        })
        .collect()
}

fn depth_maps(device: &wgpu::Device, size: u32) -> (wgpu::TextureView, Vec<wgpu::TextureView>) {
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("look shadow"),
        size: wgpu::Extent3d { width: size, height: size, depth_or_array_layers: MAPS as u32 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: SHADOW,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
        view_formats: &[],
    });
    let all = tex.create_view(&wgpu::TextureViewDescriptor { dimension: Some(wgpu::TextureViewDimension::D2Array), ..Default::default() });
    let layers = (0..MAPS as u32)
        .map(|l| {
            tex.create_view(&wgpu::TextureViewDescriptor {
                dimension: Some(wgpu::TextureViewDimension::D2),
                base_array_layer: l,
                array_layer_count: Some(1),
                ..Default::default()
            })
        })
        .collect();
    (all, layers)
}

/// The shadow maps' tints, one layer each, white until drawn.
fn tint_maps(device: &wgpu::Device, size: u32) -> (wgpu::TextureView, Vec<wgpu::TextureView>) {
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("look shadow tint"),
        size: wgpu::Extent3d { width: size, height: size, depth_or_array_layers: MAPS as u32 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: TINT,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
        view_formats: &[],
    });
    let all = tex.create_view(&wgpu::TextureViewDescriptor { dimension: Some(wgpu::TextureViewDimension::D2Array), ..Default::default() });
    let layers = (0..MAPS as u32)
        .map(|l| {
            tex.create_view(&wgpu::TextureViewDescriptor {
                dimension: Some(wgpu::TextureViewDimension::D2),
                base_array_layer: l,
                array_layer_count: Some(1),
                ..Default::default()
            })
        })
        .collect();
    (all, layers)
}

/// The key light's middle, from the model's: Blender's key stands at (-1, -0.6, 1.4), and LDraw
/// (x, y, z) is Blender (x, z, -y).
fn key_axis() -> Vec3 {
    Vec3::new(-1.0, -1.4, -0.6).normalize()
}

impl Look {
    fn new(device: &wgpu::Device, queue: &wgpu::Queue, env: &EnvMap, target: wgpu::TextureFormat, shadow_size: u32) -> Self {
        let (mips, irr) = prefilter(env);
        let env_view = texture_2d(device, queue, &mips);
        let irr_view = texture_2d(device, queue, &irr);
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("look"),
            source: wgpu::ShaderSource::Wgsl(include_str!("look.wgsl").into()),
        });
        let uniform = || {
            device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("look globals"),
                size: std::mem::size_of::<Globals>() as u64,
                usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            })
        };
        let globals = uniform();
        let resolve_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("look resolve"),
            size: 32,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let vf = wgpu::ShaderStages::VERTEX_FRAGMENT;
        let entry = |binding, ty| wgpu::BindGroupLayoutEntry { binding, visibility: vf, ty, count: None };
        let buffer = wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None };
        let tex =
            |sample_type| wgpu::BindingType::Texture { sample_type, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false };
        let float = tex(wgpu::TextureSampleType::Float { filterable: true });
        let unfiltered = tex(wgpu::TextureSampleType::Float { filterable: false });
        let depth = tex(wgpu::TextureSampleType::Depth);
        let layout_of = |entries: &[wgpu::BindGroupLayoutEntry]| {
            device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("look"), entries })
        };
        let globals_layout = layout_of(&[entry(0, buffer)]);
        let map_layout = layout_of(&[entry(
            0,
            wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: true, min_binding_size: None },
        )]);
        let world_layout = layout_of(&[
            entry(0, float),
            entry(1, float),
            entry(2, wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering)),
            entry(
                3,
                wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Depth,
                    view_dimension: wgpu::TextureViewDimension::D2Array,
                    multisampled: false,
                },
            ),
            entry(5, wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Comparison)),
            entry(
                6,
                wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::D2Array,
                    multisampled: false,
                },
            ),
        ]);
        // The tint pass reads the depth maps only.
        let tint_read_layout = layout_of(&[entry(
            3,
            wgpu::BindingType::Texture {
                sample_type: wgpu::TextureSampleType::Depth,
                view_dimension: wgpu::TextureViewDimension::D2Array,
                multisampled: false,
            },
        )]);
        let gbuffer_layout =
            layout_of(&[entry(0, unfiltered), entry(1, unfiltered), entry(2, tex(wgpu::TextureSampleType::Uint)), entry(3, depth)]);
        let resolve_layout =
            layout_of(&[entry(0, buffer), entry(1, float), entry(2, wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering))]);
        let group = |b: &wgpu::Buffer| {
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("look globals"),
                layout: &globals_layout,
                entries: &[wgpu::BindGroupEntry { binding: 0, resource: b.as_entire_binding() }],
            })
        };
        let main_group = group(&globals);
        let pipe_layout = |groups: &[&wgpu::BindGroupLayout]| {
            let list: Vec<Option<&wgpu::BindGroupLayout>> = groups.iter().map(|g| Some(*g)).collect();
            device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
                label: Some("look"),
                bind_group_layouts: &list,
                immediate_size: 0,
            })
        };
        let only_globals = pipe_layout(&[&globals_layout]);
        let map_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("look maps"),
            size: MAPS as u64 * MAP_STRIDE,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let map_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("look maps"),
            layout: &map_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: &map_buf,
                    offset: 0,
                    size: wgpu::BufferSize::new(MAP_LIGHT_SIZE),
                }),
            }],
        });
        let blend_layout = layout_of(&[entry(1, unfiltered), entry(2, unfiltered)]);
        let blending = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("look blend"),
            bind_group_layouts: &[None, None, None, Some(&blend_layout)],
            immediate_size: 0,
        });
        let only_maps = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("look maps"),
            bind_group_layouts: &[None, None, None, Some(&map_layout)],
            immediate_size: 0,
        });
        let forward = pipe_layout(&[&globals_layout, &world_layout]);
        let deferred = pipe_layout(&[&globals_layout, &world_layout, &gbuffer_layout]);
        let resolve = pipe_layout(&[&resolve_layout]);
        let refract_layout = layout_of(&[entry(3, float), entry(4, unfiltered)]);
        let refracting = pipe_layout(&[&globals_layout, &world_layout, &gbuffer_layout, &refract_layout]);

        let mesh_vb = wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<Vertex>() as u64,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &MESH_ATTRS,
        };
        let inst_vb = wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<LookRaw>() as u64,
            step_mode: wgpu::VertexStepMode::Instance,
            attributes: &EXTRA_ATTRS,
        };
        let meshes = [Some(mesh_vb), Some(inst_vb)];
        let full = |label, layout: &wgpu::PipelineLayout, fs, format, blend| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(layout),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_full"),
                    compilation_options: Default::default(),
                    buffers: &[],
                },
                primitive: Default::default(),
                depth_stencil: None,
                multisample: Default::default(),
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some(fs),
                    compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState { format, blend, write_mask: wgpu::ColorWrites::ALL })],
                }),
                multiview_mask: None,
                cache: None,
            })
        };
        let g_targets = [
            Some(wgpu::ColorTargetState { format: ALBEDO, blend: None, write_mask: wgpu::ColorWrites::ALL }),
            Some(wgpu::ColorTargetState { format: HDR, blend: None, write_mask: wgpu::ColorWrites::ALL }),
            Some(wgpu::ColorTargetState { format: ID, blend: None, write_mask: wgpu::ColorWrites::ALL }),
        ];
        let reverse_z = |write| wgpu::DepthStencilState {
            format: DEPTH_FORMAT,
            depth_write_enabled: Some(write),
            depth_compare: Some(wgpu::CompareFunction::GreaterEqual),
            stencil: Default::default(),
            bias: Default::default(),
        };
        let gbuffer = |front| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("look gbuffer"),
                layout: Some(&only_globals),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_mesh"),
                    compilation_options: Default::default(),
                    buffers: &meshes,
                },
                primitive: wgpu::PrimitiveState { front_face: front, cull_mode: Some(wgpu::Face::Back), ..Default::default() },
                depth_stencil: Some(reverse_z(true)),
                multisample: Default::default(),
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some("fs_gbuffer"),
                    compilation_options: Default::default(),
                    targets: &g_targets,
                }),
                multiview_mask: None,
                cache: None,
            })
        };
        let floor = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("look floor"),
            layout: Some(&only_globals),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_floor"),
                compilation_options: Default::default(),
                buffers: &[],
            },
            primitive: Default::default(),
            depth_stencil: Some(reverse_z(true)),
            multisample: Default::default(),
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_floor"),
                compilation_options: Default::default(),
                targets: &g_targets,
            }),
            multiview_mask: None,
            cache: None,
        });
        let shadow = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("look shadow"),
            layout: Some(&only_maps),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_shadow"),
                compilation_options: Default::default(),
                buffers: &meshes,
            },
            primitive: Default::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: SHADOW,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::Less),
                stencil: Default::default(),
                bias: wgpu::DepthBiasState { constant: 2, slope_scale: 2.0, clamp: 0.0 },
            }),
            multisample: Default::default(),
            fragment: None,
            multiview_mask: None,
            cache: None,
        });
        let multiply = wgpu::BlendState {
            color: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::Zero,
                dst_factor: wgpu::BlendFactor::Src,
                operation: wgpu::BlendOperation::Add,
            },
            alpha: wgpu::BlendComponent::OVER,
        };
        let add = wgpu::BlendState {
            color: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::One,
                dst_factor: wgpu::BlendFactor::One,
                operation: wgpu::BlendOperation::Add,
            },
            alpha: wgpu::BlendComponent::OVER,
        };
        let trans = |fs, blend| {
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("look translucent"),
                layout: Some(&forward),
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: Some("vs_mesh"),
                    compilation_options: Default::default(),
                    buffers: &meshes,
                },
                primitive: wgpu::PrimitiveState { cull_mode: None, ..Default::default() },
                depth_stencil: Some(reverse_z(false)),
                multisample: Default::default(),
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: Some(fs),
                    compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState { format: HDR, blend: Some(blend), write_mask: wgpu::ColorWrites::ALL })],
                }),
                multiview_mask: None,
                cache: None,
            })
        };
        // Each face adds its shift (rgb) and keeps the nearest one's distance (a).
        let sum_min = wgpu::BlendState {
            color: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::One,
                dst_factor: wgpu::BlendFactor::One,
                operation: wgpu::BlendOperation::Add,
            },
            alpha: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::One,
                dst_factor: wgpu::BlendFactor::One,
                operation: wgpu::BlendOperation::Min,
            },
        };
        // The opaque depth is read, not tested: the pass has no depth attachment.
        let bend = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("look bend"),
            layout: Some(&deferred),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_mesh"),
                compilation_options: Default::default(),
                buffers: &meshes,
            },
            primitive: wgpu::PrimitiveState { cull_mode: None, ..Default::default() },
            depth_stencil: None,
            multisample: Default::default(),
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_trans_bend"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState { format: HDR, blend: Some(sum_min), write_mask: wgpu::ColorWrites::ALL })],
            }),
            multiview_mask: None,
            cache: None,
        });
        // Translucent parts into a map's tint: both faces (the light goes in and out again), each
        // multiplying in its colour.
        let tint_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("look shadow tint"),
            bind_group_layouts: &[None, Some(&tint_read_layout), None, Some(&map_layout)],
            immediate_size: 0,
        });
        let shadow_tint = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("look shadow tint"),
            layout: Some(&tint_layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: Some("vs_shadow_tint"),
                compilation_options: Default::default(),
                buffers: &meshes,
            },
            primitive: wgpu::PrimitiveState { cull_mode: None, ..Default::default() },
            depth_stencil: None,
            multisample: Default::default(),
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_shadow_tint"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState { format: TINT, blend: Some(multiply), write_mask: wgpu::ColorWrites::ALL })],
            }),
            multiview_mask: None,
            cache: None,
        });
        use wgpu::FrontFace::{Ccw, Cw};
        let running_mean = wgpu::BlendState {
            color: wgpu::BlendComponent {
                src_factor: wgpu::BlendFactor::Constant,
                dst_factor: wgpu::BlendFactor::OneMinusConstant,
                operation: wgpu::BlendOperation::Add,
            },
            alpha: wgpu::BlendComponent::REPLACE,
        };
        let (maps, map_layers) = depth_maps(device, shadow_size);
        let tint_size = shadow_size.min(TINT_SIZE);
        let (tints, tint_layers) = tint_maps(device, tint_size);
        let tint_read = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("look shadow tint"),
            layout: &tint_read_layout,
            entries: &[wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(&maps) }],
        });
        let sky = sky_samples(env, SKY_SET);
        let inst_cap = 1 << 20;
        Self {
            light: full("look light", &deferred, "fs_light", HDR, None),
            copy: full("look accumulate", &resolve, "fs_copy", HDR, Some(running_mean)),
            blend: full("look blend", &blending, "fs_blend", HDR, None),
            blend_layout,
            tone: tone_pipeline(device, &shader, &resolve, target, 1),
            tone_ms: None,
            gbuffer: [gbuffer(Ccw), gbuffer(Cw)],
            tint: trans("fs_trans_tint", multiply),
            spec: trans("fs_trans_spec", add),
            bend,
            refract: full("look refract", &refracting, "fs_refract", HDR, None),
            refract_layout,
            floor,
            shadow,
            shadow_tint,
            globals,
            map_buf,
            map_group,
            resolve_buf,
            main_group,
            world_layout,
            gbuffer_layout,
            resolve_layout,
            world: None,
            env: env_view,
            irr: irr_view,
            linear: device.create_sampler(&wgpu::SamplerDescriptor {
                label: Some("look linear"),
                address_mode_u: wgpu::AddressMode::Repeat,
                address_mode_v: wgpu::AddressMode::ClampToEdge,
                mag_filter: wgpu::FilterMode::Linear,
                min_filter: wgpu::FilterMode::Linear,
                mipmap_filter: wgpu::MipmapFilterMode::Linear,
                ..Default::default()
            }),
            compare: device.create_sampler(&wgpu::SamplerDescriptor {
                label: Some("look compare"),
                mag_filter: wgpu::FilterMode::Linear,
                min_filter: wgpu::FilterMode::Linear,
                compare: Some(wgpu::CompareFunction::LessEqual),
                ..Default::default()
            }),
            maps,
            map_layers,
            tints,
            tint_layers,
            tint_read,
            tint_ratio: shadow_size as f32 / tint_size as f32,
            map_vp: [Mat4::IDENTITY; MAPS],
            map_turn: [0; MAPS],
            map_sky: std::array::from_fn(|k| sky[k]),
            map_print: 0,
            stale: MAPS,
            next_map: 0,
            fill: false,
            maps_drawn: 0,
            lo: Vec3::splat(f32::MAX),
            hi: Vec3::splat(f32::MIN),
            bounds_of: 0,
            held_bounds: false,
            map_reach: 1.0,
            casters: Vec::new(),
            tint_casters: Vec::new(),
            cast_buf: device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("look casters"),
                size: inst_cap,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            }),
            cast_cap: inst_cap,
            frame: None,
            sky,
            print: 0,
            still: 0,
            rest: 0,
            view_print: 0,
            blended: 0,
            inst_buf: device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("look instances"),
                size: inst_cap,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            }),
            inst_cap,
            shader,
            resolve,
            target,
        }
    }

    fn ensure_frame(&mut self, device: &wgpu::Device, size: (u32, u32)) {
        if self.world.is_none() {
            self.world = Some(device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("look world"),
                layout: &self.world_layout,
                entries: &[
                    wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&self.env) },
                    wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(&self.irr) },
                    wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::Sampler(&self.linear) },
                    wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(&self.maps) },
                    wgpu::BindGroupEntry { binding: 5, resource: wgpu::BindingResource::Sampler(&self.compare) },
                    wgpu::BindGroupEntry { binding: 6, resource: wgpu::BindingResource::TextureView(&self.tints) },
                ],
            }));
        }
        if self.frame.as_ref().is_some_and(|f| f.size == size) {
            return;
        }
        let target = |label, format, extra| {
            device
                .create_texture(&wgpu::TextureDescriptor {
                    label: Some(label),
                    size: wgpu::Extent3d { width: size.0, height: size.1, depth_or_array_layers: 1 },
                    mip_level_count: 1,
                    sample_count: 1,
                    dimension: wgpu::TextureDimension::D2,
                    format,
                    usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING | extra,
                    view_formats: &[],
                })
                .create_view(&Default::default())
        };
        let none = wgpu::TextureUsages::empty();
        let albedo = target("look albedo", ALBEDO, none);
        let normal = target("look normal", HDR, none);
        let id = target("look id", ID, none);
        let depth = target("look depth", DEPTH_FORMAT, none);
        let image = |label| {
            device.create_texture(&wgpu::TextureDescriptor {
                label: Some(label),
                size: wgpu::Extent3d { width: size.0, height: size.1, depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format: HDR,
                usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                    | wgpu::TextureUsages::TEXTURE_BINDING
                    | wgpu::TextureUsages::COPY_SRC
                    | wgpu::TextureUsages::COPY_DST,
                view_formats: &[],
            })
        };
        let (accum_tex, history_tex) = (image("look accum"), image("look history"));
        let (light_tex, behind_tex) = (image("look light"), image("look behind"));
        let light = light_tex.create_view(&Default::default());
        let bend = target("look bend", HDR, none);
        let refract = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("look refract"),
            layout: &self.refract_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: wgpu::BindingResource::TextureView(&behind_tex.create_view(&Default::default())),
                },
                wgpu::BindGroupEntry { binding: 4, resource: wgpu::BindingResource::TextureView(&bend) },
            ],
        });
        let accum = accum_tex.create_view(&Default::default());
        let blend = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("look blend"),
            layout: &self.blend_layout,
            entries: &[
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(&light) },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: wgpu::BindingResource::TextureView(&history_tex.create_view(&Default::default())),
                },
            ],
        });
        let gbuffer = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("look gbuffer"),
            layout: &self.gbuffer_layout,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&albedo) },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(&normal) },
                wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::TextureView(&id) },
                wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(&depth) },
            ],
        });
        let resolve_group = |src: &wgpu::TextureView| {
            device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("look resolve"),
                layout: &self.resolve_layout,
                entries: &[
                    wgpu::BindGroupEntry { binding: 0, resource: self.resolve_buf.as_entire_binding() },
                    wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(src) },
                    wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::Sampler(&self.linear) },
                ],
            })
        };
        let copy = resolve_group(&light);
        let tone = resolve_group(&accum);
        self.frame = Some(Frame {
            size,
            albedo,
            normal,
            id,
            depth,
            light,
            light_tex,
            behind_tex,
            bend,
            refract,
            accum,
            accum_tex,
            history_tex,
            blend,
            gbuffer,
            copy,
            tone,
        });
        // New images: start again.
        self.print = 0;
        self.still = 0;
    }
}

/// Low-discrepancy points in 0..1.
fn halton(i: u32, base: u32) -> f32 {
    let (mut f, mut r, mut i) = (1.0, 0.0, i + 1);
    while i > 0 {
        f /= base as f32;
        r += f * (i % base) as f32;
        i /= base;
    }
    r
}

fn light_matrix(dir: Vec3, center: Vec3, r: f32) -> Mat4 {
    let up = if dir.y.abs() > 0.95 { Vec3::X } else { Vec3::Y };
    let (eye, f) = (center + dir * r * 2.0, -dir);
    let s = f.cross(up).normalize();
    let u = s.cross(f);
    let view = Mat4::from_cols(
        Vec4::new(s.x, u.x, -f.x, 0.0),
        Vec4::new(s.y, u.y, -f.y, 0.0),
        Vec4::new(s.z, u.z, -f.z, 0.0),
        Vec4::new(-s.dot(eye), -u.dot(eye), f.dot(eye), 1.0),
    );
    // Right-handed, depth 0 at the eye and 1 at 4r.
    let ortho = Mat4::from_cols(
        Vec4::new(1.0 / r, 0.0, 0.0, 0.0),
        Vec4::new(0.0, 1.0 / r, 0.0, 0.0),
        Vec4::new(0.0, 0.0, -1.0 / (r * 4.0), 0.0),
        Vec4::W,
    );
    ortho * view
}

fn color_attachment(view: &wgpu::TextureView, load: wgpu::LoadOp<wgpu::Color>) -> Option<wgpu::RenderPassColorAttachment<'_>> {
    Some(wgpu::RenderPassColorAttachment {
        view,
        depth_slice: None,
        resolve_target: None,
        ops: wgpu::Operations { load, store: wgpu::StoreOp::Store },
    })
}

/// One frame's parts, ready to draw.
struct Scene {
    /// (mirrored, mesh, instances): opaque.
    draws: Vec<(usize, u32, std::ops::Range<u32>)>,
    /// Translucent meshes, back to front, after the opaque instances.
    trans: Vec<u32>,
    first_trans: u32,
    lo: Vec3,
    hi: Vec3,
    /// Changes when anything drawn does.
    print: u64,
}

fn fingerprint(mut h: u64, bytes: &[u8]) -> u64 {
    for w in bytes.chunks(8) {
        let mut b = [0; 8];
        b[..w.len()].copy_from_slice(w);
        h = (h ^ u64::from_le_bytes(b)).wrapping_mul(0x0100_0000_01b3).rotate_left(5);
    }
    h
}

impl Renderer {
    /// The world map Rendered mode lights with. It is filtered on the next frame that needs it.
    pub fn set_world(&mut self, env: EnvMap) {
        self.look_env = Some(env);
        self.look = None;
        self.export_look = None;
    }

    /// Whether a world map is set: without one, Rendered mode draws the build view.
    pub fn has_world(&self) -> bool {
        self.look_env.is_some()
    }

    /// Each colour's finish (see `finish_params` in `look.wgsl`), by [`Instance::color`].
    /// Whether [`Self::set_finishes`] has been given any.
    pub fn has_finishes(&self) -> bool {
        !self.finishes.is_empty()
    }

    pub fn set_finishes(&mut self, finishes: std::collections::HashMap<u32, u32>) {
        self.finishes = finishes;
    }

    /// The height of the Rendered view's floor (`None`: just under the model).
    pub fn set_floor(&mut self, y: Option<f32>) {
        self.floor_y = y;
    }

    /// Rendered mode is still adding passes to a view that has stopped moving: draw again soon.
    pub fn refining(&self) -> bool {
        self.settings.rendered && self.look.as_ref().is_some_and(|l| l.still < STILL_PASSES || l.stale > 0)
    }

    /// Shadow maps drawn so far: moving the camera must not add to this.
    pub fn shadow_maps_drawn(&self) -> u32 {
        self.look.as_ref().map_or(0, |l| l.maps_drawn)
    }

    fn look_ready(&mut self) -> Option<Look> {
        if self.look.is_none() {
            let env = self.look_env.as_ref()?;
            self.look = Some(Look::new(&self.device, &self.queue, env, self.color_format, self.look_options.shadow_size));
        }
        self.look.take()
    }

    /// The mesh a part casts its shadow with.
    fn caster(s: &crate::Slot) -> Option<u32> {
        s.lods[Lod::Normal as usize].or(s.lods[Lod::High as usize]).or(s.lods[Lod::Low as usize])
    }

    /// Every part as it casts a shadow, by mesh: the opaque ones, then the translucent ones, which
    /// tint the light instead.
    fn upload_casters(&self, look: &mut Look, gap: f32) {
        let mut casters: Vec<(bool, u32, LookRaw)> = Vec::with_capacity(self.instances.len());
        for p in &self.instances {
            if p.inst.flags & (crate::INST_HIDDEN | crate::INST_GHOST) != 0 || p.radius <= 0.0 {
                continue;
            }
            let s = &self.slots[p.inst.slot.0 as usize];
            let Some(mesh) = Self::caster(s) else { continue };
            let i = p.inst;
            let (mid, extent) = ((s.lo + s.hi) * 0.5, s.hi - s.lo);
            let scale = extent.map(|e| if e > 4.0 * gap { 1.0 - gap / e } else { 1.0 });
            let base = InstanceRaw { model: i.model.to_cols_array_2d(), color: i.color, edge: i.edge, pick: i.pick, flags: i.flags };
            casters.push((p.translucent, mesh, LookRaw { base, center: mid.into(), scale: scale.into() }));
        }
        casters.sort_unstable_by_key(|c| (c.0, c.1));
        let raw: Vec<LookRaw> = casters.iter().map(|c| c.2).collect();
        let bytes = std::mem::size_of_val(raw.as_slice()) as u64;
        if bytes > look.cast_cap {
            look.cast_cap = bytes.next_power_of_two();
            look.cast_buf = self.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("look casters"),
                size: look.cast_cap,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
        }
        self.queue.write_buffer(&look.cast_buf, 0, bytemuck::cast_slice(&raw));
        look.casters.clear();
        look.tint_casters.clear();
        let mut start = 0;
        for i in 1..=casters.len() {
            if i == casters.len() || (casters[i].0, casters[i].1) != (casters[start].0, casters[start].1) {
                let list = if casters[start].0 { &mut look.tint_casters } else { &mut look.casters };
                list.push((casters[start].1, start as u32..i as u32));
                start = i;
            }
        }
    }

    /// What is drawn: opaque by mesh and translucent back to front. `best` takes every part's
    /// best level of detail; otherwise the viewport's, by size. Ghosts stay with the build pass.
    fn gather(&mut self, look: &mut Look, camera: &OrbitCamera, size: (u32, u32), best: bool) -> Scene {
        let eye = camera.eye();
        let gap = self.look_options.gap_ldu;
        let px_scale = size.1 as f32 * 0.5 / (camera.fov_y * 0.5).tan() * self.settings.lod_bias;
        let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
        let mut opaque: Vec<(u64, LookRaw)> = Vec::with_capacity(self.instances.len());
        let mut trans: Vec<(f32, u32, LookRaw)> = Vec::new();
        // A flexible part changes shape with the same mesh id.
        let mut cast_print = 0x1234_5678u64 ^ self.shapes_written.wrapping_mul(0x9e37_79b9_7f4a_7c15);
        let mut parts = 0;
        for p in &self.instances {
            if p.inst.flags & (crate::INST_HIDDEN | crate::INST_GHOST) != 0 || p.radius <= 0.0 {
                continue;
            }
            let s = &self.slots[p.inst.slot.0 as usize];
            let px = p.radius / (p.center - eye).length().max(1e-3) * px_scale;
            let chosen = if best { None } else { self.choose_lod(s, px).map(|c| c.1) };
            let Some(mesh) = chosen.or(s.lods[Lod::High as usize]).or(s.lods[Lod::Normal as usize]).or(s.lods[Lod::Low as usize]) else {
                continue;
            };
            let i = p.inst;
            // The light stands by the model: balls come, go and fly, and pick nothing.
            if i.pick != 0 {
                parts += 1;
                for c in 0..8 {
                    let pick = |bit: u32, a: f32, b: f32| if c >> bit & 1 == 0 { a } else { b };
                    let corner =
                        i.model.transform_point3(Vec3::new(pick(0, s.lo.x, s.hi.x), pick(1, s.lo.y, s.hi.y), pick(2, s.lo.z, s.hi.z)));
                    lo = lo.min(corner);
                    hi = hi.max(corner);
                }
            }
            let (mid, extent) = ((s.lo + s.hi) * 0.5, s.hi - s.lo);
            // Thin parts are not squeezed to nothing.
            let scale = extent.map(|e| if e > 4.0 * gap { 1.0 - gap / e } else { 1.0 });
            let finish = self.finishes.get(&i.color).copied().unwrap_or(0);
            let raw = LookRaw {
                base: InstanceRaw {
                    model: i.model.to_cols_array_2d(),
                    color: i.color,
                    edge: i.edge,
                    pick: i.pick,
                    flags: (i.flags & 0xffff) | (finish << 16),
                },
                center: mid.into(),
                scale: scale.into(),
            };
            if p.translucent {
                if let Some(c) = Self::caster(s) {
                    cast_print = fingerprint(cast_print ^ u64::from(c) ^ 0x7f, bytemuck::bytes_of(&raw.base.model));
                }
                trans.push(((p.center - eye).length_squared(), mesh, raw));
            } else {
                if let Some(c) = Self::caster(s) {
                    cast_print = fingerprint(cast_print ^ u64::from(c), bytemuck::bytes_of(&raw.base.model));
                }
                opaque.push(((u64::from(p.mirrored) << 32) | u64::from(mesh), raw));
                if let Some(tail) = self.meshes[mesh as usize].tail {
                    trans.push(((p.center - eye).length_squared(), tail, raw));
                }
            }
        }
        // Nothing to draw: the floor and the sky still need a place to be.
        if lo.x > hi.x {
            (lo, hi) = (Vec3::ZERO, Vec3::ZERO);
        }
        if !look.held_bounds {
            if look.bounds_of != parts {
                look.bounds_of = parts;
                (look.lo, look.hi) = (lo, hi);
            }
            (look.lo, look.hi) = (look.lo.min(lo), look.hi.max(hi));
        }
        opaque.sort_unstable_by_key(|(k, _)| *k);
        trans.sort_unstable_by(|a, b| b.0.total_cmp(&a.0));
        let raw: Vec<LookRaw> = opaque.iter().map(|o| o.1).chain(trans.iter().map(|t| t.2)).collect();
        let bytes = std::mem::size_of_val(raw.as_slice()) as u64;
        if bytes > look.inst_cap {
            look.inst_cap = bytes.next_power_of_two();
            look.inst_buf = self.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("look instances"),
                size: look.inst_cap,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
        }
        self.queue.write_buffer(&look.inst_buf, 0, bytemuck::cast_slice(&raw));
        let mut draws: Vec<(usize, u32, std::ops::Range<u32>)> = Vec::new();
        let mut start = 0;
        for i in 1..=opaque.len() {
            if i == opaque.len() || opaque[i].0 != opaque[start].0 {
                let k = opaque[start].0;
                draws.push(((k >> 32) as usize, k as u32, start as u32..i as u32));
                start = i;
            }
        }
        if cast_print != look.map_print {
            self.upload_casters(look, gap);
            // The first time shows finished shadows at once; after, the model is on the move.
            look.stale = if look.map_print == 0 { 0 } else { MAPS };
            let first = look.map_print == 0;
            look.map_print = cast_print;
            look.fill = first;
        }
        Scene {
            draws,
            trans: trans.iter().map(|t| t.1).collect(),
            first_trans: opaque.len() as u32,
            lo: look.lo,
            hi: look.hi,
            print: fingerprint(0xcbf2_9ce4_8422_2325 ^ self.shapes_written, bytemuck::cast_slice(&raw)),
        }
    }

    /// Redraws these maps. With `fresh`, each from the next point of its share of the light, which
    /// softens a still view as the passes average it; otherwise from where it was, as swapping
    /// lights under a single frame would show as blinking.
    fn draw_maps(&self, look: &mut Look, scene: &Scene, maps: &[usize], fresh: bool) {
        let center = (scene.lo + scene.hi) * 0.5;
        let radius = (scene.hi - scene.lo).length() * 0.5 * look.map_reach + 1.0;
        let axis = key_axis();
        let (kt, kb) = frame_about(axis);
        let mut enc = self.device.create_command_encoder(&Default::default());
        for &map in maps {
            // Counting in steps of the set keeps the map in its share: `halton` base 2 of a number
            // starts with that number's low bits.
            let turn = look.map_turn[map];
            look.map_turn[map] += u32::from(fresh);
            look.maps_drawn += 1;
            let dir = if map < KEY_MAPS {
                let i = map as u32 + turn * KEY_MAPS as u32;
                let (a, r) = (halton(i, 2) * std::f32::consts::TAU, halton(i, 3).sqrt() * 0.27);
                (axis + kt * (a.cos() * r) + kb * (a.sin() * r)).normalize()
            } else {
                let k = map - KEY_MAPS;
                let s = look.sky[(k as u32 + turn * SKY_MAPS as u32) as usize % look.sky.len()];
                look.map_sky[k] = s;
                s.dir
            };
            let vp = light_matrix(dir, center, radius);
            look.map_vp[map] = vp;
            let offset = map as u64 * MAP_STRIDE;
            self.queue.write_buffer(&look.map_buf, offset, bytemuck::bytes_of(&vp.to_cols_array_2d()));
            self.queue.write_buffer(&look.map_buf, offset + 64, bytemuck::bytes_of(&[map as f32, look.tint_ratio, 0.0, 0.0]));
            let mut rp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("look shadow"),
                color_attachments: &[],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &look.map_layers[map],
                    depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Store }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            rp.set_pipeline(&look.shadow);
            rp.set_bind_group(3, &look.map_group, &[offset as u32]);
            rp.set_vertex_buffer(0, self.tri_vb.buffer().slice(..));
            rp.set_vertex_buffer(1, look.cast_buf.slice(..));
            rp.set_index_buffer(self.ib.buffer().slice(..), wgpu::IndexFormat::Uint32);
            for (mesh, range) in &look.casters {
                let m = &self.meshes[*mesh as usize];
                rp.draw_indexed(m.first_index..m.first_index + m.opaque_count, m.base_vertex, range.clone());
            }
            drop(rp);
            // Then the colour translucent parts in front of what it sees leave in its light.
            let mut rp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("look shadow tint"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &look.tint_layers[map],
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::WHITE), store: wgpu::StoreOp::Store },
                })],
                depth_stencil_attachment: None,
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            if !look.tint_casters.is_empty() {
                rp.set_pipeline(&look.shadow_tint);
                rp.set_bind_group(1, &look.tint_read, &[]);
                rp.set_bind_group(3, &look.map_group, &[offset as u32]);
                rp.set_vertex_buffer(0, self.tri_vb.buffer().slice(..));
                rp.set_vertex_buffer(1, look.cast_buf.slice(..));
                rp.set_index_buffer(self.ib.buffer().slice(..), wgpu::IndexFormat::Uint32);
                for (mesh, range) in &look.tint_casters {
                    let m = &self.meshes[*mesh as usize];
                    rp.draw_indexed(m.first_index..m.first_index + m.opaque_count, m.base_vertex, range.clone());
                }
            }
        }
        self.queue.submit([enc.finish()]);
    }

    /// The next `pairs` of maps, a key and a sky each.
    fn next_maps(&self, look: &mut Look, scene: &Scene, pairs: usize, fresh: bool) {
        let maps: Vec<usize> = (0..pairs)
            .flat_map(|i| {
                let k = (look.next_map + i) % KEY_MAPS;
                [k, KEY_MAPS + k % SKY_MAPS]
            })
            .collect();
        look.next_map = (look.next_map + pairs) % KEY_MAPS;
        self.draw_maps(look, scene, &maps, fresh);
    }

    /// Pass `pass` of the running mean. The first is the view as it stands; the others move the
    /// camera under a pixel, for smooth edges and cleaner AO.
    /// `weight` is its share of the running mean, all of it starting the mean again. Without one, it
    /// blends over what was there as far as this frame allows (`fs_blend`), for parts in motion.
    fn draw_pass(&self, look: &Look, scene: &Scene, camera: &OrbitCamera, size: (u32, u32), pass: u32, weight: Option<f64>) {
        let f = look.frame.as_ref().expect("ensure_frame came first");
        let o = &self.look_options;
        let eye = camera.eye();
        let center = (scene.lo + scene.hi) * 0.5;
        // The ground stays put while balls fall; only a lone image takes the model's lowest point.
        let floor_y = self.floor_y.unwrap_or(scene.hi.y + 0.25);
        let vp = camera.view_proj(size.0 as f32 / size.1.max(1) as f32);
        let axis = key_axis();
        let px_per_unit = size.1 as f32 * 0.5 / (camera.fov_y * 0.5).tan();
        let extent = (scene.hi - scene.lo).length();
        let mut vp_j = vp;
        if pass > 0 {
            let j = (halton(pass, 2) - 0.5, halton(pass, 3) - 0.5);
            vp_j = Mat4::from_translation(Vec3::new(2.0 * j.0 / size.0 as f32, 2.0 * j.1 / size.1 as f32, 0.0)) * vp;
        }
        let globals = Globals {
            view_proj: vp_j.to_cols_array_2d(),
            inv_view_proj: vp_j.inverse().to_cols_array_2d(),
            maps: look.map_vp.map(|m| m.to_cols_array_2d()),
            sky_dir: look.map_sky.map(|s| s.dir.extend(0.0).into()),
            sky_weight: look.map_sky.map(|s| (s.weight * o.env_strength).extend(0.0).into()),
            eye: eye.extend(1.0).into(),
            key_pos: (center + axis * extent * 1.82).extend(o.key).into(),
            key_axis: (-axis).extend(extent * 1.82).into(),
            res: [size.0 as f32, size.1 as f32, px_per_unit, pass as f32],
            look: [o.round_ldu, o.ao_radius, 2f32.powf(o.exposure), o.env_strength],
            // The light's width over the maps' spacing, depth (4r) over a texel (2r / size).
            misc: [
                floor_y,
                o.bounce,
                o.key_soft * 0.27 * 2.0 / (KEY_MAPS as f32).sqrt() * 2.0 * o.shadow_size as f32,
                o.shadow_size as f32,
            ],
            res2: [o.sky_blur, o.floor[0], o.floor[1], o.floor[2]],
            backdrop: [o.backdrop[0], o.backdrop[1], o.backdrop[2], f32::from(u8::from(o.backdrop_map))],
            stage: [f32::from(u8::from(o.shadow_catcher)), 0.0, 0.0, 0.0],
        };
        self.queue.write_buffer(&look.globals, 0, bytemuck::bytes_of(&globals));

        let mut enc = self.device.create_command_encoder(&Default::default());
        {
            let clear = wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT);
            let mut rp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("look gbuffer"),
                color_attachments: &[
                    color_attachment(&f.albedo, clear),
                    color_attachment(&f.normal, clear),
                    color_attachment(&f.id, clear),
                ],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &f.depth,
                    depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(0.0), store: wgpu::StoreOp::Store }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            rp.set_bind_group(0, &look.main_group, &[]);
            rp.set_vertex_buffer(0, self.tri_vb.buffer().slice(..));
            rp.set_vertex_buffer(1, look.inst_buf.slice(..));
            rp.set_index_buffer(self.ib.buffer().slice(..), wgpu::IndexFormat::Uint32);
            for (mirrored, mesh, range) in &scene.draws {
                let m = &self.meshes[*mesh as usize];
                rp.set_pipeline(&look.gbuffer[*mirrored]);
                rp.draw_indexed(m.first_index..m.first_index + m.opaque_count, m.base_vertex, range.clone());
            }
            // From under the floor the model stays in view.
            if eye.y < floor_y {
                rp.set_pipeline(&look.floor);
                rp.draw(0..6, 0..1);
            }
        }
        let world = look.world.as_ref().expect("made in ensure_frame");
        {
            let black = wgpu::LoadOp::Clear(wgpu::Color::BLACK);
            let mut rp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("look light"),
                color_attachments: &[color_attachment(&f.light, black)],
                depth_stencil_attachment: None,
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            rp.set_pipeline(&look.light);
            rp.set_bind_group(0, &look.main_group, &[]);
            rp.set_bind_group(1, world, &[]);
            rp.set_bind_group(2, &f.gbuffer, &[]);
            rp.draw(0..3, 0..1);
        }
        if !scene.trans.is_empty() {
            let extent = wgpu::Extent3d { width: size.0, height: size.1, depth_or_array_layers: 1 };
            enc.copy_texture_to_texture(f.light_tex.as_image_copy(), f.behind_tex.as_image_copy(), extent);
            {
                // Nothing in front yet: no shift, the nearest wall far away.
                let far = wgpu::LoadOp::Clear(wgpu::Color { r: 0.0, g: 0.0, b: 0.0, a: 60000.0 });
                let mut rp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("look bend"),
                    color_attachments: &[color_attachment(&f.bend, far)],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                    multiview_mask: None,
                });
                rp.set_pipeline(&look.bend);
                rp.set_bind_group(0, &look.main_group, &[]);
                rp.set_bind_group(1, world, &[]);
                rp.set_bind_group(2, &f.gbuffer, &[]);
                rp.set_vertex_buffer(0, self.tri_vb.buffer().slice(..));
                rp.set_vertex_buffer(1, look.inst_buf.slice(..));
                rp.set_index_buffer(self.ib.buffer().slice(..), wgpu::IndexFormat::Uint32);
                for (k, mesh) in scene.trans.iter().enumerate() {
                    let m = &self.meshes[*mesh as usize];
                    let at = scene.first_trans + k as u32;
                    rp.draw_indexed(m.first_index..m.first_index + m.index_count, m.base_vertex, at..at + 1);
                }
            }
            {
                let mut rp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("look refract"),
                    color_attachments: &[color_attachment(&f.light, wgpu::LoadOp::Load)],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                    multiview_mask: None,
                });
                rp.set_pipeline(&look.refract);
                rp.set_bind_group(0, &look.main_group, &[]);
                rp.set_bind_group(1, world, &[]);
                rp.set_bind_group(2, &f.gbuffer, &[]);
                rp.set_bind_group(3, &f.refract, &[]);
                rp.draw(0..3, 0..1);
            }
            let mut rp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("look translucent"),
                color_attachments: &[color_attachment(&f.light, wgpu::LoadOp::Load)],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &f.depth,
                    depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Load, store: wgpu::StoreOp::Store }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            rp.set_bind_group(0, &look.main_group, &[]);
            rp.set_bind_group(1, world, &[]);
            rp.set_vertex_buffer(0, self.tri_vb.buffer().slice(..));
            rp.set_vertex_buffer(1, look.inst_buf.slice(..));
            rp.set_index_buffer(self.ib.buffer().slice(..), wgpu::IndexFormat::Uint32);
            for (k, mesh) in scene.trans.iter().enumerate() {
                let m = &self.meshes[*mesh as usize];
                let at = scene.first_trans + k as u32;
                for pipe in [&look.tint, &look.spec] {
                    rp.set_pipeline(pipe);
                    rp.draw_indexed(m.first_index..m.first_index + m.index_count, m.base_vertex, at..at + 1);
                }
            }
        }
        match weight {
            Some(weight) => {
                // Clear on the first pass, then a running mean in linear light.
                let load = if weight >= 1.0 { wgpu::LoadOp::Clear(wgpu::Color::BLACK) } else { wgpu::LoadOp::Load };
                let mut rp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("look accumulate"),
                    color_attachments: &[color_attachment(&f.accum, load)],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                    multiview_mask: None,
                });
                rp.set_pipeline(&look.copy);
                rp.set_blend_constant(wgpu::Color { r: weight, g: weight, b: weight, a: weight });
                rp.set_bind_group(0, &f.copy, &[]);
                rp.draw(0..3, 0..1);
            }
            None => {
                enc.copy_texture_to_texture(
                    f.accum_tex.as_image_copy(),
                    f.history_tex.as_image_copy(),
                    wgpu::Extent3d { width: size.0, height: size.1, depth_or_array_layers: 1 },
                );
                let mut rp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                    label: Some("look blend"),
                    color_attachments: &[color_attachment(&f.accum, wgpu::LoadOp::Load)],
                    depth_stencil_attachment: None,
                    timestamp_writes: None,
                    occlusion_query_set: None,
                    multiview_mask: None,
                });
                rp.set_pipeline(&look.blend);
                rp.set_bind_group(3, &f.blend, &[]);
                rp.draw(0..3, 0..1);
            }
        }
        self.queue.submit([enc.finish()]);
    }

    /// Tone maps an image into `viewport` of `target` (`samples` per pixel), clearing the rest.
    fn tone(&self, look: &mut Look, target: &wgpu::TextureView, samples: u32, viewport: Viewport) {
        if samples > 1 && look.tone_ms.as_ref().is_none_or(|t| t.0 != samples) {
            look.tone_ms = Some((samples, tone_pipeline(&self.device, &look.shader, &look.resolve, look.target, samples)));
        }
        let look = &*look;
        let group = &look.frame.as_ref().expect("made before toning").tone;
        let exposure = 2f32.powf(self.look_options.exposure);
        let encode = f32::from(u8::from(!self.color_format.is_srgb()));
        let resolve = [viewport.w, viewport.h, exposure, encode, viewport.x, viewport.y, 0.0, 0.0];
        self.queue.write_buffer(&look.resolve_buf, 0, bytemuck::cast_slice(&resolve));
        let mut enc = self.device.create_command_encoder(&Default::default());
        {
            let bg = self.settings.background.map(f64::from);
            let clear = wgpu::Color { r: bg[0], g: bg[1], b: bg[2], a: 1.0 };
            let mut rp = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("look tone"),
                color_attachments: &[color_attachment(target, wgpu::LoadOp::Clear(clear))],
                depth_stencil_attachment: None,
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            rp.set_viewport(viewport.x, viewport.y, viewport.w.max(1.0), viewport.h.max(1.0), 0.0, 1.0);
            rp.set_pipeline(match &look.tone_ms {
                Some((n, pipe)) if *n == samples => pipe,
                _ => &look.tone,
            });
            rp.set_bind_group(0, group, &[]);
            rp.draw(0..3, 0..1);
        }
        self.queue.submit([enc.finish()]);
    }

    /// Rendered mode's frame, under the overlays. The shadow maps belong to the model, so moving
    /// the camera redraws none of them and the shadows hold still; a view that stops gains passes
    /// for smooth edges, and fresh maps for softer shadows. Returns false without a world map, and
    /// the build view draws instead.
    pub(crate) fn look_frame(&mut self, target: &wgpu::TextureView, samples: u32, viewport: Viewport, camera: &OrbitCamera) -> bool {
        let Some(mut look) = self.look_ready() else { return false };
        let size = (viewport.w.round().max(1.0) as u32, viewport.h.round().max(1.0) as u32);
        look.ensure_frame(&self.device, size);
        let scene = self.gather(&mut look, camera, size, false);
        if std::mem::take(&mut look.fill) {
            self.next_maps(&mut look, &scene, KEY_MAPS, true);
        }
        let vp = camera.view_proj(size.0 as f32 / size.1.max(1) as f32).to_cols_array();
        // A new floor or backdrop colour starts the passes again, as a new view does.
        let o = &self.look_options;
        let mut print_of = vp.to_vec();
        print_of.extend(o.floor.iter().chain(&o.backdrop));
        print_of.extend([f32::from(u8::from(o.backdrop_map)), f32::from(u8::from(o.shadow_catcher))]);
        let view_print = fingerprint(u64::from(size.0) << 32 ^ u64::from(size.1), bytemuck::cast_slice(&print_of));
        let print = scene.print ^ view_print;
        if look.stale > 0 {
            let casters = look.casters.iter().map(|c| c.1.len()).sum::<usize>().max(1);
            let pairs = (KEY_MAPS * CHANGING_CASTERS / casters).clamp(1, KEY_MAPS);
            self.next_maps(&mut look, &scene, pairs, false);
            look.stale = look.stale.saturating_sub(pairs * 2);
        }
        if print != look.print {
            look.print = print;
            look.still = 0;
            look.rest = 0;
            if view_print == look.view_print {
                // Only parts moved. Passes of the sub-pixel sequence keep the edges smooth.
                look.blended = look.blended % (STILL_PASSES - 1) + 1;
                self.draw_pass(&look, &scene, camera, size, look.blended, None);
            } else {
                look.view_print = view_print;
                self.draw_pass(&look, &scene, camera, size, 0, Some(1.0));
            }
        } else if look.rest < REST_FRAMES {
            look.rest += 1;
        } else if look.still < STILL_PASSES {
            look.still += 1;
            if look.stale == 0 {
                self.next_maps(&mut look, &scene, 1, true);
            }
            // What the mean holds so far counts as the first pass.
            self.draw_pass(&look, &scene, camera, size, look.still, Some(1.0 / f64::from(look.still + 1)));
        }
        self.tone(&mut look, target, samples, viewport);
        self.look = Some(look);
        true
    }

    /// One picture of a video or a still, drawn with its own instances and its own images, so the
    /// view on screen is left as it was. Every picture takes the same lights in the same order, or a
    /// video would flicker from one frame to the next.
    #[allow(clippy::too_many_arguments)]
    pub fn render_export(
        &mut self,
        target: &wgpu::TextureView,
        size: (u32, u32),
        camera: &OrbitCamera,
        passes: u32,
        options: &LookOptions,
        list: &[crate::Instance],
        first: bool,
    ) {
        let slots = self.slots.len() as u32;
        let list: Vec<crate::Instance> = list.iter().copied().filter(|i| i.slot.0 < slots).collect();
        let (instances, by_slot) = (std::mem::take(&mut self.instances), std::mem::take(&mut self.slot_instances));
        // The view's maps, floor and backdrop: a render looks like the Rendered view.
        let LookOptions { shadow_size, floor, backdrop, backdrop_map, shadow_catcher, .. } = self.look_options;
        let view_options = std::mem::replace(
            &mut self.look_options,
            LookOptions { shadow_size, floor, backdrop, backdrop_map, shadow_catcher, ..*options },
        );
        std::mem::swap(&mut self.look, &mut self.export_look);
        self.set_instances(&list);
        if let Some(look) = &mut self.look {
            look.map_turn = [0; MAPS];
            look.next_map = 0;
            look.stale = MAPS;
            look.map_reach = 1.5;
            if first {
                look.held_bounds = false;
                look.bounds_of = usize::MAX;
            }
        }
        self.render_still(target, size, camera, passes, true);
        if let Some(look) = &mut self.look {
            look.held_bounds = true;
            look.map_reach = 1.5;
        }
        std::mem::swap(&mut self.look, &mut self.export_look);
        self.look_options = view_options;
        (self.instances, self.slot_instances) = (instances, by_slot);
    }

    /// A finished image: every pass now, nothing on top. `best` takes every part's best level of
    /// detail, for export; otherwise the view's. One pass is what the view shows at once.
    pub fn render_still(&mut self, target: &wgpu::TextureView, size: (u32, u32), camera: &OrbitCamera, passes: u32, best: bool) {
        let Some(mut look) = self.look_ready() else { return };
        look.ensure_frame(&self.device, size);
        let scene = self.gather(&mut look, camera, size, best);
        if std::mem::take(&mut look.fill) || look.stale > 0 {
            self.next_maps(&mut look, &scene, KEY_MAPS, true);
            look.stale = 0;
        }
        for pass in 0..passes {
            if pass > 0 {
                self.next_maps(&mut look, &scene, 1, true);
            }
            self.draw_pass(&look, &scene, camera, size, pass, Some(1.0 / f64::from(pass + 1)));
        }
        let viewport = Viewport { x: 0.0, y: 0.0, w: size.0 as f32, h: size.1 as f32 };
        self.tone(&mut look, target, 1, viewport);
        self.look = Some(look);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One flat RLE scanline of a Radiance file: 8 by 1, half of it pure white.
    #[test]
    fn reads_a_radiance_file() {
        let mut file = b"#?RADIANCE\nFORMAT=32-bit_rle_rgbe\n\n-Y 1 +X 8\n".to_vec();
        file.extend([2, 2, 0, 8]);
        for channel in [128u8, 128, 128, 129] {
            file.extend([0x80 + 4, channel, 0x80 + 4, 0]);
        }
        let env = EnvMap::from_hdr(&file).expect("reads");
        assert_eq!((env.w, env.h), (8, 1));
        assert!((env.pixels[0][0] - 1.0).abs() < 0.01, "{:?}", env.pixels[0]);
        assert_eq!(env.pixels[7][0], 0.0);
    }

    #[test]
    fn refuses_what_is_not_radiance() {
        assert!(EnvMap::from_hdr(b"not an image").is_err());
    }
}
