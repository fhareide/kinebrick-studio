//! Part thumbnails for the palette (editor plan decision 13): each part's High LOD mesh rendered
//! offscreen in the colour it shows in, and kept as small PNGs in `cache_dir()/thumbs` so they are
//! drawn at once next time (and in later runs).
//!
//! All of it happens on a worker, with a second renderer sharing the window's device, so the UI
//! never waits on a tile: the tiles on screen first (and each part's connectors looked up, for the
//! *no connectors* badge), then, while nothing else waits, every part the palette lists, so that
//! browsing finds its tiles made.
//! As built, a tile is rendered in its colour rather than tinted when drawn: tinting would also
//! tint the edges and the shading.
//!
//! Like Studio's part thumbnails: each part may be turned by its own angle (set in the palette),
//! and the camera is fitted to what is drawn, so every part fills its tile whatever its shape.

use glam::DVec3;
use kb_ldraw::{ColorCode, Library, PartName};
use kb_mesh::{BakeSettings, Lod, MeshCache, PartMesh};
use kb_partdata::PartDataStore;
use kb_render::{Instance, OrbitCamera, Renderer, SlotId, Viewport, wgpu};
use std::collections::{HashSet, VecDeque};
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::mpsc::{Receiver, Sender, channel};

/// A tile's side in pixels (rendered at twice this, multisampled where the device can, and
/// averaged down).
pub const TILE: u32 = 64;
const RENDER: u32 = TILE * 2;
/// The tile render's colour format.
const FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;
/// Mesh bytes a tile renderer holds before it is made anew.
const MESH_BUDGET: u64 = 64 << 20;
/// Alpha from which a rendered pixel counts as drawn (glass is at least a quarter, so 64).
const DRAWN: u8 = 6;

/// A part's thumbnail angle: turns about X, Y and Z in degrees (applied in that order), on top of
/// the default view.
pub type Angle = [i16; 3];

/// A thumbnail: a part in a colour, at an angle.
pub type ThumbKey = (PartName, ColorCode, Angle);

/// How much of the tile the fitted part fills.
const FILL: f32 = 0.9;

/// What the palette asks the worker.
enum Ask {
    /// The tiles on screen without a texture, in drawing order (replaces the last list).
    Want(Vec<ThumbKey>),
    /// Every tile the palette can show, rendered into the disk cache while nothing else waits
    /// (replaces the last list).
    Background(Vec<ThumbKey>),
}

/// What the worker sends back.
enum Done {
    /// A part's badges: it has no connectors, its connectors were worked out.
    Badges(PartName, bool, bool),
    Tile(ThumbKey, egui::ColorImage),
    /// The background pass: tiles in the disk cache, of all it covers.
    Progress(usize, usize),
}

/// What the palette marks on a part's tile.
#[derive(Debug, Default)]
pub struct Badges {
    /// Parts without connectors or anti-studs (they can't snap).
    pub no_connectors: HashSet<PartName>,
    /// Parts LDCad has no data for: their connectors were worked out and may be wrong.
    pub automatic: HashSet<PartName>,
}

/// The palette's side of the thumbnail worker. Tiles are read from the disk cache or rendered on
/// the worker (with a renderer of its own on the window's device), so the UI never waits for one:
/// first the tiles on screen, then, while nothing else waits, every tile the palette can show, so
/// browsing finds them made.
pub struct Thumbs {
    to_worker: Sender<Ask>,
    from_worker: Receiver<Done>,
    /// The tiles last asked for.
    want: Vec<ThumbKey>,
    pub badges: Badges,
    /// The background pass: tiles made of all it covers (none before it starts).
    pub progress: Option<(usize, usize)>,
}

impl std::fmt::Debug for Thumbs {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Thumbs").field("want", &self.want.len()).field("progress", &self.progress).finish()
    }
}

/// Where a tile is cached: per library file (name and size, so an updated part renders again),
/// colour and angle. `fb` marks fitted, multisampled High LOD tiles with see-through glass (older ones are
/// not read: they were sphere-framed, their glass was tinted by the background they were rendered
/// on, or they were jagged Low LOD renders).
fn cache_name(lib: &Library, (name, colour, angle): &ThumbKey) -> String {
    let size = lib.entry(name).map_or(0, |e| e.size);
    let angle = if *angle == [0; 3] { String::new() } else { format!("-r{}_{}_{}", angle[0], angle[1], angle[2]) };
    format!("{}-{size}-{}{angle}-fb.png", name.stem().replace(['/', '\\'], "_"), colour.0)
}

/// The part's turn for an angle.
pub fn rotation(angle: Angle) -> glam::Mat4 {
    let r = angle.map(|d| f32::from(d).to_radians());
    glam::Mat4::from_euler(glam::EulerRot::XYZ, r[0], r[1], r[2])
}

impl Thumbs {
    /// `samples`: the multisampling the device supports for the window (1 for none).
    pub fn new(
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        samples: u32,
        lib: Arc<Library>,
        cache: Arc<MeshCache>,
        store: Arc<PartDataStore>,
    ) -> Self {
        let (to_worker, rx) = channel::<Ask>();
        let (tx, from_worker) = channel();
        let (device, queue) = (device.clone(), queue.clone());
        std::thread::Builder::new()
            .name("thumbnails".into())
            .spawn(move || {
                let painter = Painter::new(device, queue, samples);
                Worker {
                    painter,
                    lib,
                    cache,
                    store,
                    dir: crate::cache_dir().join("thumbs"),
                    rx,
                    tx,
                    want: VecDeque::new(),
                    badged: HashSet::new(),
                    sent: HashSet::new(),
                    background: Vec::new(),
                    next: 0,
                    on_disk: HashSet::new(),
                    ready: 0,
                }
                .run();
            })
            .expect("spawn thumbnail thread");
        Self { to_worker, from_worker, want: Vec::new(), badges: Badges::default(), progress: None }
    }

    /// The tiles on screen without a texture, in drawing order: they come first (from the disk
    /// cache, or rendered), each part's badges with them. Tiles no longer listed are dropped.
    pub fn want(&mut self, keys: Vec<ThumbKey>) {
        if keys != self.want {
            self.want = keys.clone();
            let _ = self.to_worker.send(Ask::Want(keys));
        }
    }

    /// Every tile the palette can show (in its colour and angle), made in the background into the
    /// disk cache. Replaces the last list (the colour or the sorting changed).
    pub fn background(&mut self, keys: Vec<ThumbKey>) {
        let _ = self.to_worker.send(Ask::Background(keys));
    }

    /// The tiles made since the last call; badges and progress are taken in too.
    pub fn pump(&mut self) -> Vec<(ThumbKey, egui::ColorImage)> {
        let mut out = Vec::new();
        for done in self.from_worker.try_iter() {
            match done {
                Done::Badges(name, no_conns, automatic) => {
                    if no_conns {
                        self.badges.no_connectors.insert(name.clone());
                    }
                    if automatic {
                        self.badges.automatic.insert(name);
                    }
                }
                Done::Tile(key, img) => out.push((key, img)),
                Done::Progress(ready, total) => self.progress = Some((ready, total)),
            }
        }
        out
    }

    /// The background pass is still making tiles.
    pub fn busy(&self) -> bool {
        self.progress.is_some_and(|(ready, total)| ready < total)
    }
}

/// The thumbnail thread: tiles on screen first, then the background pass,
/// one tile at a time so a new list is taken in at once.
struct Worker {
    painter: Painter,
    lib: Arc<Library>,
    cache: Arc<MeshCache>,
    store: Arc<PartDataStore>,
    dir: PathBuf,
    rx: Receiver<Ask>,
    tx: Sender<Done>,
    want: VecDeque<ThumbKey>,
    /// Parts whose badges were sent.
    badged: HashSet<PartName>,
    /// Tiles sent (the palette keeps their textures).
    sent: HashSet<ThumbKey>,
    background: Vec<ThumbKey>,
    /// The next background tile to look at.
    next: usize,
    /// The disk cache's file names.
    on_disk: HashSet<String>,
    /// Background tiles in the disk cache.
    ready: usize,
}

/// A pause after each background tile, so the pass leaves the GPU and a core mostly to the app.
const BACKGROUND_PAUSE: std::time::Duration = std::time::Duration::from_millis(2);

impl Worker {
    fn run(mut self) {
        loop {
            let idle = self.want.is_empty() && self.next >= self.background.len();
            if idle {
                match self.rx.recv() {
                    Ok(a) => self.take(a),
                    Err(_) => return,
                }
            }
            loop {
                match self.rx.try_recv() {
                    Ok(a) => self.take(a),
                    Err(std::sync::mpsc::TryRecvError::Empty) => break,
                    Err(std::sync::mpsc::TryRecvError::Disconnected) => return,
                }
            }
            if self.step().is_err() {
                return;
            }
        }
    }

    fn take(&mut self, ask: Ask) {
        match ask {
            Ask::Want(keys) => self.want = keys.into_iter().filter(|k| !self.sent.contains(k)).collect(),
            Ask::Background(keys) => {
                self.on_disk = std::fs::read_dir(&self.dir)
                    .map(|d| d.filter_map(|e| e.ok()?.file_name().into_string().ok()).collect())
                    .unwrap_or_default();
                self.ready = keys.iter().filter(|k| self.on_disk.contains(&cache_name(&self.lib, k))).count();
                self.background = keys;
                self.next = 0;
                let _ = self.tx.send(Done::Progress(self.ready, self.background.len()));
            }
        }
    }

    /// Does one thing. Err: the palette is gone, or the graphics device (the app starts another thread
    /// on the new one).
    fn step(&mut self) -> Result<(), ()> {
        let settings = BakeSettings { lod: Lod::High, ..Default::default() };
        if let Some(key) = self.want.pop_front() {
            let name = cache_name(&self.lib, &key);
            let img = match std::fs::read(self.dir.join(&name)).ok().and_then(|b| decode_png(&b)) {
                Some(img) => {
                    if !self.badged.contains(&key.0) {
                        let mesh = self.cache.get(&self.lib, &key.0, &settings);
                        self.badge(&key.0, mesh.as_deref())?;
                    }
                    img
                }
                None => {
                    let mesh = self.cache.get(&self.lib, &key.0, &settings);
                    self.badge(&key.0, mesh.as_deref())?;
                    let img = self.paint(mesh.as_deref(), &key).ok_or(())?;
                    self.write(&name, &img);
                    img
                }
            };
            self.sent.insert(key.clone());
            return self.tx.send(Done::Tile(key, img)).map_err(drop);
        }
        while self.next < self.background.len() {
            let key = self.background[self.next].clone();
            self.next += 1;
            let name = cache_name(&self.lib, &key);
            if self.on_disk.contains(&name) {
                continue;
            }
            // Kept neither in memory nor in the mesh cache: these meshes are used once.
            let mesh = self.cache.get_transient(&self.lib, &key.0, &settings);
            let img = self.paint(mesh.as_deref(), &key).ok_or(())?;
            self.write(&name, &img);
            self.on_disk.insert(name);
            self.ready += 1;
            self.tx.send(Done::Progress(self.ready, self.background.len())).map_err(drop)?;
            std::thread::sleep(BACKGROUND_PAUSE);
            return Ok(());
        }
        Ok(())
    }

    fn badge(&mut self, name: &PartName, mesh: Option<&PartMesh>) -> Result<(), ()> {
        if !self.badged.insert(name.clone()) {
            return Ok(());
        }
        let data = self.store.resolve(&self.lib, name);
        let conns = !data.conns.is_empty();
        let bounds = mesh.map(|m| (DVec3::from(m.bounds_min.map(f64::from)), DVec3::from(m.bounds_max.map(f64::from))));
        let automatic = crate::worked_out(&self.store, name, &data, bounds);
        // A part with anti-studs only (a tile, a curved brick) snaps and joins: not without data.
        let takes_studs = bounds.is_some_and(|b| kb_editor::snap::has_anti_studs(&data, b));
        let none = !conns && !takes_studs && !automatic;
        self.tx.send(Done::Badges(name.clone(), none, automatic)).map_err(drop)
    }

    /// A part without a mesh gives an empty tile. `None`: the graphics device is gone.
    fn paint(&mut self, mesh: Option<&PartMesh>, key: &ThumbKey) -> Option<egui::ColorImage> {
        match mesh {
            Some(m) => self.painter.render(&self.lib, m, key.1, key.2),
            None => Some(egui::ColorImage::filled([TILE as usize; 2], egui::Color32::TRANSPARENT)),
        }
    }

    fn write(&self, name: &str, img: &egui::ColorImage) {
        if let Some(png) = encode_png(img) {
            let _ = std::fs::create_dir_all(&self.dir);
            let _ = std::fs::write(self.dir.join(name), png);
        }
    }
}

/// Renders tiles offscreen: a renderer of its own, a render target and its readback buffer.
struct Painter {
    device: wgpu::Device,
    queue: wgpu::Queue,
    samples: u32,
    renderer: Renderer,
    slot: SlotId,
    tex: wgpu::Texture,
    buf: wgpu::Buffer,
    row: u32,
}

impl Painter {
    /// A renderer for tiles, with the one slot each tile's part is drawn in.
    fn renderer(device: &wgpu::Device, queue: &wgpu::Queue, samples: u32) -> (Renderer, SlotId) {
        let mut renderer = Renderer::new(device, queue, FORMAT);
        renderer.keep_no_copy();
        // Smooth edge lines: the samples resolve into the 2× render, which is averaged down again.
        renderer.settings.samples = samples;
        renderer.settings.background = [0.0; 3];
        renderer.settings.background_alpha = 0.0;
        renderer.settings.forced_lod = Some(Lod::High);
        renderer.settings.edge_min_px = 0.0;
        renderer.settings.cond_min_px = 0.0;
        let slot = renderer.create_slot();
        (renderer, slot)
    }

    fn new(device: wgpu::Device, queue: wgpu::Queue, samples: u32) -> Self {
        let _turn = crate::gpu::turn();
        let format = FORMAT;
        let (renderer, slot) = Self::renderer(&device, &queue, samples);
        let tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("thumbnail"),
            size: wgpu::Extent3d { width: RENDER, height: RENDER, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        let row = (RENDER * 4).div_ceil(256) * 256;
        let buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("thumbnail readback"),
            size: u64::from(row * RENDER),
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        Self { device, queue, samples, renderer, slot, tex, buf, row }
    }

    /// Renders a tile: once framed on the part's bounding sphere, then again with the camera
    /// panned and zoomed so what was drawn fills the tile (the trim, without losing resolution).
    fn render(&mut self, lib: &Library, mesh: &PartMesh, colour: ColorCode, angle: Angle) -> Option<egui::ColorImage> {
        let turn = crate::gpu::turn();
        // Every tile's mesh is added to the renderer's buffers: a fresh renderer once they are
        // full, or a run through the whole library would outgrow the device's largest buffer.
        if self.renderer.mesh_bytes() > MESH_BUDGET {
            (self.renderer, self.slot) = Self::renderer(&self.device, &self.queue, self.samples);
        }
        self.renderer.set_slot_lod(self.slot, Lod::High, mesh);
        let (color, edge) = crate::view::colours_of(lib, colour);
        let model = rotation(angle);
        self.renderer.set_instances(&[Instance { slot: self.slot, model, color, edge, pick: 0, flags: 0 }]);
        drop(turn);
        let mut cam = OrbitCamera::default();
        let (c, r) = mesh.sphere;
        cam.frame(model.transform_point3(glam::Vec3::from(c)), r);
        let first = self.render_raw(&cam)?;
        if let Some(fit) = fit(&first, self.row as usize) {
            fit.apply(&mut cam);
            return Some(downsample(&self.render_raw(&cam)?, self.row as usize));
        }
        Some(downsample(&first, self.row as usize))
    }

    /// One render at twice the tile size, read back (rows `self.row` bytes apart).
    fn render_raw(&mut self, cam: &OrbitCamera) -> Option<Vec<u8>> {
        let turn = crate::gpu::turn();
        let mut enc = self.device.create_command_encoder(&Default::default());
        let view = self.tex.create_view(&Default::default());
        let vp = Viewport { x: 0.0, y: 0.0, w: RENDER as f32, h: RENDER as f32 };
        self.renderer.render(&mut enc, &view, (RENDER, RENDER), vp, cam);
        enc.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo { texture: &self.tex, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
            wgpu::TexelCopyBufferInfo {
                buffer: &self.buf,
                layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(self.row), rows_per_image: Some(RENDER) },
            },
            wgpu::Extent3d { width: RENDER, height: RENDER, depth_or_array_layers: 1 },
        );
        let index = self.queue.submit([enc.finish()]);
        self.renderer.after_submit();
        drop(turn);
        self.buf.map_async(wgpu::MapMode::Read, .., |_| {});
        // Waits for this tile's work only (the window's frames go on meanwhile).
        let _ = self.device.poll(wgpu::PollType::Wait { submission_index: Some(index), timeout: None });
        let data = self.buf.get_mapped_range(..).ok()?.to_vec();
        self.buf.unmap();
        Some(data)
    }
}

/// How to move the camera so a render's drawn pixels fill the tile.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Fit {
    /// Screen pixels (of the render) to pan by, and the factor to scale the distance by.
    pan: (f32, f32),
    scale: f32,
}

impl Fit {
    fn apply(self, cam: &mut OrbitCamera) {
        cam.pan(self.pan.0, self.pan.1, RENDER as f32);
        cam.distance *= self.scale;
    }
}

/// The fit for a render (rows `row` bytes apart): its drawn pixels' box centred and grown to
/// [`FILL`] of the tile. `None` when nothing was drawn.
fn fit(data: &[u8], row: usize) -> Option<Fit> {
    let n = RENDER as usize;
    let (mut lo, mut hi) = ([usize::MAX; 2], [0usize; 2]);
    for y in 0..n {
        for x in 0..n {
            if data[y * row + x * 4 + 3] < DRAWN {
                continue;
            }
            lo = [lo[0].min(x), lo[1].min(y)];
            hi = [hi[0].max(x), hi[1].max(y)];
        }
    }
    if lo[0] > hi[0] {
        return None;
    }
    let size = ((hi[0] - lo[0] + 1).max(hi[1] - lo[1] + 1)) as f32;
    let centre = ((lo[0] + hi[0] + 1) as f32 * 0.5, (lo[1] + hi[1] + 1) as f32 * 0.5);
    let half = RENDER as f32 * 0.5;
    Some(Fit { pan: (half - centre.0, half - centre.1), scale: size / (RENDER as f32 * FILL) })
}

/// The 2× render averaged down to a tile. The render is premultiplied over nothing, so glass and
/// the part's outline blend with whatever the tile is drawn on.
fn downsample(data: &[u8], row: usize) -> egui::ColorImage {
    let n = TILE as usize;
    let mut pixels = Vec::with_capacity(n * n);
    for y in 0..n {
        for x in 0..n {
            let samples = [(2 * x, 2 * y), (2 * x + 1, 2 * y), (2 * x, 2 * y + 1), (2 * x + 1, 2 * y + 1)];
            let c = |k: usize| (samples.iter().map(|(x, y)| u32::from(data[y * row + x * 4 + k])).sum::<u32>() / 4) as u8;
            pixels.push(egui::Color32::from_rgba_premultiplied(c(0), c(1), c(2), c(3)));
        }
    }
    egui::ColorImage::new([n, n], pixels)
}

fn encode_png(img: &egui::ColorImage) -> Option<Vec<u8>> {
    let mut out = Vec::new();
    let mut enc = png::Encoder::new(&mut out, img.size[0] as u32, img.size[1] as u32);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    let mut w = enc.write_header().ok()?;
    let bytes: Vec<u8> = img.pixels.iter().flat_map(|p| p.to_srgba_unmultiplied()).collect();
    w.write_image_data(&bytes).ok()?;
    w.finish().ok()?;
    Some(out)
}

fn decode_png(bytes: &[u8]) -> Option<egui::ColorImage> {
    let dec = png::Decoder::new(std::io::Cursor::new(bytes));
    let mut r = dec.read_info().ok()?;
    let mut buf = vec![0; r.output_buffer_size()?];
    let info = r.next_frame(&mut buf).ok()?;
    if info.color_type != png::ColorType::Rgba || info.bit_depth != png::BitDepth::Eight {
        return None;
    }
    Some(egui::ColorImage::from_rgba_unmultiplied([info.width as usize, info.height as usize], &buf[..info.buffer_size()]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_tile_round_trips_through_its_png() {
        let mut img = egui::ColorImage::filled([TILE as usize; 2], egui::Color32::TRANSPARENT);
        img.pixels[5] = egui::Color32::from_rgba_unmultiplied(200, 30, 40, 255);
        img.pixels[6] = egui::Color32::from_rgba_unmultiplied(200, 30, 40, 128);
        let back = decode_png(&encode_png(&img).unwrap()).unwrap();
        assert_eq!(back.size, img.size);
        assert_eq!(back.pixels[5], img.pixels[5]);
        assert_eq!(back.pixels[0], egui::Color32::TRANSPARENT);
    }

    #[test]
    fn a_small_off_centre_part_is_fitted_to_the_tile() {
        let row = RENDER as usize * 4;
        let mut data = vec![0u8; row * RENDER as usize];
        // A 20 × 10 pixel part with its top-left corner at (10, 30).
        for y in 30..40 {
            for x in 10..30 {
                data[y * row + x * 4..y * row + x * 4 + 4].copy_from_slice(&[50, 50, 50, 255]);
            }
        }
        let f = fit(&data, row).unwrap();
        assert_eq!(f.pan, (64.0 - 20.0, 64.0 - 35.0));
        assert!((f.scale - 20.0 / (128.0 * FILL)).abs() < 1e-6);
        // Nothing drawn: nothing to fit.
        assert_eq!(fit(&vec![0u8; row * RENDER as usize], row), None);
    }

    #[test]
    fn glass_counts_as_drawn_and_stays_see_through() {
        let row = RENDER as usize * 4;
        let mut data = vec![0u8; row * RENDER as usize];
        // Premultiplied glass, as dim as the shader writes it, over all of the first tile pixel.
        for (x, y) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
            data[y * row + x * 4..y * row + x * 4 + 4].copy_from_slice(&[32, 40, 48, 64]);
        }
        assert!(fit(&data, row).is_some());
        assert_eq!(downsample(&data, row).pixels[0], egui::Color32::from_rgba_premultiplied(32, 40, 48, 64));
    }

    #[test]
    fn angles_change_the_cache_name() {
        use kb_ldraw::{LibraryConfig, LibraryRoot, RootKind, RootSource};
        let dir = tempfile::tempdir().unwrap();
        std::fs::create_dir_all(dir.path().join("parts")).unwrap();
        std::fs::write(
            dir.path().join("parts/3001.dat"),
            "0 Brick  2 x  4
0 Name: 3001.dat
",
        )
        .unwrap();
        let root = LibraryRoot { source: RootSource::Dir(dir.path().into()), kind: RootKind::Official };
        let lib = kb_ldraw::Library::open(LibraryConfig { roots: vec![root] }, None).unwrap();
        let a = cache_name(&lib, &(PartName::new("3001.dat"), ColorCode(4), [0; 3]));
        let b = cache_name(&lib, &(PartName::new("3001.dat"), ColorCode(4), [0, 90, 0]));
        assert_ne!(a, b);
        assert!(a.ends_with("-fb.png") && b.contains("r0_90_0"));
    }

    #[test]
    fn an_undrawn_background_stays_transparent_and_edges_blend() {
        let row = RENDER as usize * 4;
        let mut data = vec![0u8; row * RENDER as usize];
        // One covered sample of four in the first tile pixel.
        data[..4].copy_from_slice(&[10, 200, 10, 255]);
        let img = downsample(&data, row);
        let p = img.pixels[0].to_srgba_unmultiplied();
        // Colour32 is premultiplied: the colour comes back within rounding.
        assert_eq!(p[3], 63);
        assert!(p[0].abs_diff(10) <= 3 && p[1].abs_diff(200) <= 3, "{p:?}");
        assert_eq!(img.pixels[1], egui::Color32::TRANSPARENT);
    }
}
