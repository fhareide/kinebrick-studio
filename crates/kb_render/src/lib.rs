//! wgpu renderer for Kinebrick Studio (spec: `docs/specs/S11-renderer.md`).
//!
//! The scene is a list of instances that reference *mesh slots*; each slot holds up to three LOD
//! meshes uploaded into shared vertex/index arenas. Every frame the CPU culls instances against
//! the view frustum, picks a LOD from projected size, and buckets them by (pass, mesh) so the
//! whole scene draws in one instanced call per visible mesh.

mod arena;
mod look;

pub use kb_math::camera::{Frustum, OrbitCamera, UP};
pub use kb_mesh::Lod;

use arena::Arena;
use bytemuck::{Pod, Zeroable};
use glam::{Mat4, Vec3};
use kb_mesh::{CondVertex, PartMesh, Vertex};
pub use look::{BACKDROP, EnvMap, FLOOR, LookOptions};
use std::sync::{Arc, Mutex};

pub use wgpu;

pub const DEPTH_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
pub const PICK_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::R32Uint;

/// Instance flag: selected (outlined like [`INST_OUTLINE`]; its colours stay as they are).
pub const INST_SELECTED: u32 = 1;
/// Instance flag: hovered (light tint).
pub const INST_HOVERED: u32 = 2;
/// Instance flag: not drawn.
pub const INST_HIDDEN: u32 = 4;
/// Instance flag: drawn as a faint see-through ghost without edges (context in focus views).
pub const INST_GHOST: u32 = 8;
/// Instance flag: highlighted as a problem (pulsing red).
pub const INST_PROBLEM: u32 = 16;
/// Instance flag: colours washed out to grey (context around a highlighted problem).
pub const INST_MUTED: u32 = 32;
/// Instance flag, with [`INST_GHOST`]: the ghost takes the instance's main colour and alpha
/// instead of the neutral grey (diff views: removed parts in red, old places of moved parts).
pub const INST_GHOST_TINT: u32 = 64;
/// Instance flag: outlined along the silhouette of every outlined part together, in
/// [`Renderer::outline_colour`], without being selected (the helper being built). Selected
/// parts are outlined with them.
pub const INST_OUTLINE: u32 = 128;
/// Instance flag: drawn solid even in x-ray (what a focus view is about).
pub const INST_SOLID: u32 = 256;
/// Instance flag: a part a problem's fix links (its After preview), tinted green.
pub const INST_FIXED: u32 = 512;
/// Instance flag: drawn as glass in its own colour with faint lines, as X-ray draws parts with
/// nothing selected, whether X-ray is on or not (a part that cuts into another in Build). A
/// selected one is drawn solid.
pub const INST_GLASS: u32 = 1024;

/// Bucket pass for edge lines (`| 1` when conditional lines are drawn too).
const PASS_EDGES: u64 = 4;
/// X-ray: parts again after the see-through pass, writing only depth and pick ids, so the
/// nearest part under the pointer is still picked and outlined.
const PASS_PICK: u64 = 8;
/// As [`PASS_PICK`], for a see-through part that is outlined: its outline shows through the
/// see-through parts in front of it.
const PASS_PICK_MARKED: u64 = 16;
/// X-ray around a selection: the see-through parts' lines, blended, apart from the solid parts'.
const PASS_GHOST_EDGES: u64 = 32;

/// X-ray with nothing selected: how opaque the nearest parts' faces are (of 255), in their own
/// colour.
const XRAY_ALPHA: u32 = 0x48;
/// X-ray with nothing selected: every part's lines again, drawn through the parts, much
/// fainter than the nearest ones.
const XRAY_LINE_HIDDEN: u32 = 0x20c0_b8b0;
/// Bucket pass for [`XRAY_LINE_HIDDEN`]'s lines.
const PASS_GHOST_EDGES_HIDDEN: u64 = 64;
/// A transparent part (trans-clear, trans-red) in the pick pass only: the scene pass blends it,
/// and the pick pass draws only solid faces, so without this a click went through it.
const PASS_PICK_CLEAR: u64 = 128;
/// X-ray around a selection: the other parts' faces, one grey glass whatever their colour, so
/// the selection is the only colour in the view.
const XRAY_GLASS: u32 = 0x30a6_a09a;
/// X-ray around a selection: the other parts' lines, faint.
const XRAY_LINE: u32 = 0x66c0_b8b0;

#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
struct Globals {
    view_proj: [[f32; 4]; 4],
    eye: [f32; 4],
    light_dir: [f32; 4],
    params: [f32; 4],
    /// The viewport in pixels and the part edges' width in pixels (see `shader.wgsl`).
    viewport: [f32; 4],
}

#[repr(C)]
#[derive(Debug, Clone, Copy, Pod, Zeroable)]
struct InstanceRaw {
    model: [[f32; 4]; 4],
    color: u32,
    edge: u32,
    pick: u32,
    flags: u32,
}

/// A part instance as the app describes it.
#[derive(Debug, Clone, Copy)]
pub struct Instance {
    pub slot: SlotId,
    /// Model-space transform (LDU). May mirror.
    pub model: Mat4,
    /// Packed RGBA8 sRGB main colour.
    pub color: u32,
    /// Packed RGBA8 sRGB edge colour.
    pub edge: u32,
    /// Value written to the pick buffer (0 = nothing).
    pub pick: u32,
    pub flags: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct SlotId(pub u32);

/// A dynamic slot's mesh ([`Renderer::set_dynamic`]) and the room it was given in the buffers
/// (vertices, indices, edge and conditional edge vertices): a later shape that fits is written
/// over it in place, so a hose bent anew each frame doesn't grow them.
#[derive(Debug, Clone, Copy)]
struct DynMesh {
    id: u32,
    room: [u32; 4],
}

/// Room for a dynamic mesh of `n` items: half as much again, so a shape that grows a little still
/// fits.
fn room_for(n: usize) -> u32 {
    // Even, so the line arenas' segments start on an even vertex (the wide line shaders count on it).
    ((n + n / 2 + 16) as u32 + 1) & !1
}

#[derive(Debug, Clone, Copy)]
struct GpuMesh {
    base_vertex: i32,
    first_index: u32,
    index_count: u32,
    edge_first: u32,
    edge_count: u32,
    cond_first: u32,
    cond_count: u32,
    /// Indices drawn by the opaque pass; the rest are faces in a translucent fixed colour.
    opaque_count: u32,
    /// Those translucent faces as a mesh of their own, for the translucent pass.
    tail: Option<u32>,
}

#[derive(Debug, Clone, Copy, Default)]
struct Slot {
    lods: [Option<u32>; 3],
    center: Vec3,
    radius: f32,
    /// The mesh's box.
    lo: Vec3,
    hi: Vec3,
}

#[derive(Debug, Clone, Copy)]
struct PreparedInstance {
    inst: Instance,
    center: Vec3,
    radius: f32,
    mirrored: bool,
    translucent: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RenderSettings {
    pub edges: bool,
    pub cond_lines: bool,
    /// Forces one LOD instead of choosing by projected size.
    pub forced_lod: Option<Lod>,
    /// Multiplies projected size before LOD selection (>1 = more detail).
    pub lod_bias: f32,
    /// With no detail forced, a part this many pixels in radius or more is drawn in high detail.
    pub high_lod_px: f32,
    /// Edge lines are drawn only for parts at least this many pixels in radius.
    pub edge_min_px: f32,
    /// Conditional lines are drawn only for parts at least this many pixels in radius.
    pub cond_min_px: f32,
    pub background: [f32; 3],
    /// The background's alpha. 0 with a black background leaves a premultiplied image of the
    /// scene alone, for drawing over something else (the build view only).
    pub background_alpha: f32,
    /// Draw the ground grid (see [`Renderer::set_ground`]).
    pub ground: bool,
    /// Draw debug overlay lines through geometry.
    pub debug_xray: bool,
    /// X-ray: the selection solid and every other part faint grey glass with faint lines, so the
    /// selection shows through whatever covers it. With nothing selected the nearest parts are
    /// glass in their own colour and every part's lines show through, the hidden ones fainter. Parts are still picked, nearest first; overlay lines and
    /// outlines draw through parts.
    pub xray: bool,
    /// The Rendered look under the overlays (needs [`Renderer::set_world`]; X-ray keeps the build
    /// view, as glass and lighting can't show what it is for).
    pub rendered: bool,
    /// Edge lines and the ground grid in Rendered mode, each with its own switch.
    pub rendered_edges: bool,
    pub rendered_ground: bool,
    /// The part edges' width in pixels, in the build view and in Rendered mode. 1 draws hardware
    /// lines; wider, each segment is a screen-facing quad.
    pub edge_width: f32,
    pub rendered_edge_width: f32,
    /// Samples per pixel of the scene (1: no anti-aliasing). The device must support the count
    /// for the colour format and [`DEPTH_FORMAT`]; picks are not touched by it.
    pub samples: u32,
}

impl Default for RenderSettings {
    fn default() -> Self {
        Self {
            edges: true,
            cond_lines: true,
            forced_lod: None,
            lod_bias: 1.0,
            high_lod_px: 200.0,
            edge_min_px: 12.0,
            cond_min_px: 40.0,
            background: [0.16, 0.17, 0.19],
            background_alpha: 1.0,
            ground: true,
            debug_xray: true,
            xray: false,
            rendered: false,
            rendered_edges: false,
            rendered_ground: false,
            edge_width: 1.0,
            rendered_edge_width: 1.0,
            samples: 1,
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct FrameStats {
    pub instances: usize,
    pub visible: usize,
    pub draw_calls: usize,
    pub triangles: u64,
    pub lines: u64,
    pub per_lod: [usize; 3],
    pub cpu_ms: f32,
}

/// Viewport rectangle in target pixels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Viewport {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}

struct Targets {
    size: (u32, u32),
    samples: u32,
    /// The scene's multisampled colour (`None` at one sample: it draws straight into the output).
    color: Option<wgpu::TextureView>,
    scene_depth: wgpu::TextureView,
    /// The pick pass's depth and ids: always one sample, as an id can't be averaged.
    depth_tex: wgpu::Texture,
    depth: wgpu::TextureView,
    pick_tex: wgpu::Texture,
    pick: wgpu::TextureView,
}

/// A region of the last frame's pick ids and depths (reverse-Z: 1 at the near plane, 0 for
/// nothing drawn), read back for visibility tests. Row-major, `w` × `h`, from target pixel (x, y).
#[derive(Debug, Clone, Default)]
pub struct ViewMap {
    pub x: u32,
    pub y: u32,
    pub w: u32,
    pub h: u32,
    pub pick: Vec<u32>,
    pub depth: Vec<f32>,
}

impl ViewMap {
    /// The pick id and depth at target pixel (x, y), if inside the region.
    pub fn at(&self, x: i64, y: i64) -> Option<(u32, f32)> {
        let (lx, ly) = (x - i64::from(self.x), y - i64::from(self.y));
        if lx < 0 || ly < 0 || lx >= i64::from(self.w) || ly >= i64::from(self.h) {
            return None;
        }
        let i = ly as usize * self.w as usize + lx as usize;
        Some((self.pick[i], self.depth[i]))
    }
}

/// A view map being read back: the region, its two buffers (pick, depth) and their padded row.
#[derive(Debug)]
enum ViewMapState {
    Idle,
    Requested([u32; 4]),
    Copied([u32; 4], u32, wgpu::Buffer, wgpu::Buffer),
    Mapping([u32; 4], u32, wgpu::Buffer, wgpu::Buffer, Arc<Mutex<(Option<bool>, Option<bool>)>>),
}

#[derive(Debug, Default)]
enum PickState {
    #[default]
    Idle,
    Requested(u32, u32),
    Copied,
    Mapping(Arc<Mutex<Option<bool>>>),
}

/// One pixel's pick id read back from a frame: requested, copied in the frame, mapped after
/// submit, then taken.
struct PickSlot {
    buf: wgpu::Buffer,
    state: PickState,
    result: Option<u32>,
}

impl PickSlot {
    fn new(device: &wgpu::Device, label: &str) -> Self {
        let buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some(label),
            size: 256,
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        Self { buf, state: PickState::Idle, result: None }
    }

    fn request(&mut self, x: u32, y: u32) {
        if matches!(self.state, PickState::Idle) {
            self.state = PickState::Requested(x, y);
        }
    }

    /// This frame has to read the pick ids.
    fn wanted(&self) -> bool {
        matches!(self.state, PickState::Requested(..))
    }

    fn take(&mut self, device: &wgpu::Device) -> Option<u32> {
        if let PickState::Mapping(done) = &self.state {
            let _ = device.poll(wgpu::PollType::Poll);
            let state = *done.lock().expect("pick flag poisoned");
            match state {
                Some(true) => {
                    let id = {
                        let view = self.buf.get_mapped_range(..4).expect("pick buffer mapped");
                        u32::from_le_bytes([view[0], view[1], view[2], view[3]])
                    };
                    self.buf.unmap();
                    self.state = PickState::Idle;
                    self.result = Some(id);
                }
                Some(false) => self.state = PickState::Idle,
                None => {}
            }
        }
        self.result.take()
    }

    fn copy(&mut self, encoder: &mut wgpu::CommandEncoder, tex: &wgpu::Texture, (w, h): (u32, u32)) {
        let PickState::Requested(x, y) = self.state else { return };
        encoder.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: tex,
                mip_level: 0,
                origin: wgpu::Origin3d { x: x.min(w - 1), y: y.min(h - 1), z: 0 },
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &self.buf,
                layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(256), rows_per_image: Some(1) },
            },
            wgpu::Extent3d { width: 1, height: 1, depth_or_array_layers: 1 },
        );
        self.state = PickState::Copied;
    }

    fn after_submit(&mut self) {
        if matches!(self.state, PickState::Copied) {
            let done = Arc::new(Mutex::new(None));
            let flag = done.clone();
            self.buf.map_async(wgpu::MapMode::Read, .., move |r| {
                *flag.lock().expect("pick flag poisoned") = Some(r.is_ok());
            });
            self.state = PickState::Mapping(done);
        }
    }
}

/// A vertex buffer holding `data` (not empty). wgpu's own way of making one ends the app when the
/// device is lost: this leaves a buffer that draws nothing.
fn buffer_with(device: &wgpu::Device, label: &str, data: &[u8]) -> wgpu::Buffer {
    let size = (data.len() as u64).next_multiple_of(wgpu::COPY_BUFFER_ALIGNMENT);
    let buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some(label),
        size,
        usage: wgpu::BufferUsages::VERTEX,
        mapped_at_creation: true,
    });
    if let Ok(mut to) = buf.get_mapped_range_mut(..) {
        to.slice(..data.len()).copy_from_slice(data);
        drop(to);
        buf.unmap();
    }
    buf
}

/// Lines or triangles in model space, kept for a new device too ([`Renderer::move_to`]).
struct VertexList {
    label: &'static str,
    buf: wgpu::Buffer,
    verts: Vec<Vertex>,
}

impl VertexList {
    /// `None` for no vertices.
    fn new(device: &wgpu::Device, label: &'static str, verts: Vec<Vertex>) -> Option<Self> {
        (!verts.is_empty()).then(|| Self { label, buf: buffer_with(device, label, bytemuck::cast_slice(&verts)), verts })
    }
}

fn line_vertices(lines: &[(Vec3, Vec3, u32)]) -> Vec<Vertex> {
    lines.iter().flat_map(|&(a, b, color)| [a, b].map(|p| Vertex { pos: p.into(), normal: [0.0; 3], color, flags: 0 })).collect()
}

/// The scene pass's pipelines, for one sample count.
struct Pipelines {
    samples: u32,
    opaque: [wgpu::RenderPipeline; 2],
    trans: [wgpu::RenderPipeline; 2],
    /// X-ray: depth only, no colour.
    depth_only: [wgpu::RenderPipeline; 2],
    /// X-ray: the see-through parts' lines, blended by their colour's alpha.
    ghost_line: wgpu::RenderPipeline,
    /// As `ghost_line`, drawn whatever is in front.
    ghost_line_through: wgpu::RenderPipeline,
    line: wgpu::RenderPipeline,
    /// Lines drawn on top of everything (debug overlays in x-ray mode).
    line_xray: wgpu::RenderPipeline,
    cond: wgpu::RenderPipeline,
    /// Part edges and conditional lines wider than a pixel, as quads (group 1: the edge arenas).
    line_wide: wgpu::RenderPipeline,
    cond_wide: wgpu::RenderPipeline,
    /// Unlit see-through triangles (range-of-motion fans), depth tested but not written.
    overlay: wgpu::RenderPipeline,
}

pub struct Renderer {
    device: wgpu::Device,
    queue: wgpu::Queue,
    globals: wgpu::Buffer,
    bind_group: wgpu::BindGroup,
    shader: wgpu::ShaderModule,
    layout: wgpu::PipelineLayout,
    /// Group 1 of the wide line pipelines: the edge and conditional line arenas as storage.
    wide_bgl: wgpu::BindGroupLayout,
    wide_layout: wgpu::PipelineLayout,
    color_format: wgpu::TextureFormat,
    pipes: Pipelines,
    /// The pick pass: ids and depth of what the scene pass draws opaque.
    pick_pipes: [wgpu::RenderPipeline; 2],
    tri_vb: Arena,
    edge_vb: Arena,
    cond_vb: Arena,
    ib: Arena,
    inst_buf: wgpu::Buffer,
    inst_cap: u64,
    meshes: Vec<GpuMesh>,
    /// Slots drawn with a shape that changes every frame ([`Renderer::set_dynamic`]): the LODs
    /// they had before (meshes baked meanwhile go there), and the mesh rewritten in place.
    dynamic: std::collections::HashMap<u32, ([Option<u32>; 3], DynMesh)>,
    /// A slot's dynamic mesh once its shape ended: the next shape it is drawn with reuses it.
    spare: std::collections::HashMap<u32, DynMesh>,
    /// Dynamic slots kept until their next bake is in ([`Renderer::hold_dynamic`]).
    held: std::collections::HashSet<u32>,
    /// Counts dynamic shapes written: a shape rewritten in place keeps its mesh id.
    shapes_written: u64,
    slots: Vec<Slot>,
    instances: Vec<PreparedInstance>,
    /// For each slot, the indices of instances that use it.
    slot_instances: Vec<Vec<u32>>,
    targets: Option<Targets>,
    /// A click's pick, and the pointer's (hover) pick: apart, so hovering never takes a click's.
    pick: PickSlot,
    hover: PickSlot,
    view_map: ViewMapState,
    pub settings: RenderSettings,
    stats: FrameStats,
    frame: u64,
    /// Per frame: (distance from the eye, pass and mesh, instance).
    scratch: Vec<(f32, u64, InstanceRaw)>,
    /// Debug overlay lines (model space) and their vertex count.
    debug_vb: Option<VertexList>,
    /// A single identity instance used to draw debug lines.
    debug_inst: wgpu::Buffer,
    /// Overlay triangles and outline lines (model space) and their vertex counts.
    overlay_vb: Option<VertexList>,
    overlay_lines_vb: Option<VertexList>,
    /// Marker lines (model space): ball bins, sources and sinks, kept apart from the debug
    /// overlay so the two do not replace each other.
    marker_vb: Option<VertexList>,
    ground_vb: Option<VertexList>,
    outline: Outline,
    /// The colour of [`INST_OUTLINE`] lines (sRGB, alpha unused).
    pub outline_colour: [f32; 4],
    look: Option<look::Look>,
    /// The Render window's own images and shadow maps, so a render leaves the view alone.
    export_look: Option<look::Look>,
    look_env: Option<EnvMap>,
    /// How the Rendered look is lit.
    pub look_options: LookOptions,
    finishes: std::collections::HashMap<u32, u32>,
    floor_y: Option<f32>,
}

/// The outline pass: a full-screen triangle reading the pick ids.
struct Outline {
    pipe: wgpu::RenderPipeline,
    layout: wgpu::BindGroupLayout,
    params: wgpu::Buffer,
    /// One bit per pick id.
    bits: wgpu::Buffer,
    bits_cap: u64,
    /// Made again when the pick target or the bits buffer is replaced.
    group: Option<wgpu::BindGroup>,
}

impl Outline {
    fn new(device: &wgpu::Device, color_format: wgpu::TextureFormat) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("outline"),
            source: wgpu::ShaderSource::Wgsl(include_str!("outline.wgsl").into()),
        });
        let entry = |binding, ty| wgpu::BindGroupLayoutEntry { binding, visibility: wgpu::ShaderStages::FRAGMENT, ty, count: None };
        let buffer = |ty| wgpu::BindingType::Buffer { ty, has_dynamic_offset: false, min_binding_size: None };
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("outline"),
            entries: &[
                entry(
                    0,
                    wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Uint,
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                ),
                entry(1, buffer(wgpu::BufferBindingType::Storage { read_only: true })),
                entry(2, buffer(wgpu::BufferBindingType::Uniform)),
            ],
        });
        let pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("outline"),
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let pipe = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("outline"),
            layout: Some(&pl),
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
                entry_point: Some("fs_outline"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: color_format,
                    blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            multiview_mask: None,
            cache: None,
        });
        let params = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("outline params"),
            size: 32,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bits_cap = 1024;
        let bits = Self::bits_buffer(device, bits_cap);
        Outline { pipe, layout, params, bits, bits_cap, group: None }
    }

    fn bits_buffer(device: &wgpu::Device, size: u64) -> wgpu::Buffer {
        device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("outline bits"),
            size,
            usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        })
    }
}

impl std::fmt::Debug for Renderer {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Renderer").field("meshes", &self.meshes.len()).field("instances", &self.instances.len()).finish()
    }
}

const INSTANCE_ATTRS: [wgpu::VertexAttribute; 8] = wgpu::vertex_attr_array![
    4 => Float32x4, 5 => Float32x4, 6 => Float32x4, 7 => Float32x4,
    8 => Uint32, 9 => Uint32, 10 => Uint32, 11 => Uint32
];
const MESH_ATTRS: [wgpu::VertexAttribute; 4] = wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Uint32, 3 => Uint32];
const COND_ATTRS: [wgpu::VertexAttribute; 6] =
    wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3, 2 => Float32x3, 3 => Float32x3, 12 => Uint32, 13 => Uint32];

fn instance_layout() -> wgpu::VertexBufferLayout<'static> {
    wgpu::VertexBufferLayout {
        array_stride: std::mem::size_of::<InstanceRaw>() as u64,
        step_mode: wgpu::VertexStepMode::Instance,
        attributes: &INSTANCE_ATTRS,
    }
}

impl Pipelines {
    fn new(
        device: &wgpu::Device,
        shader: &wgpu::ShaderModule,
        layout: &wgpu::PipelineLayout,
        wide_layout: &wgpu::PipelineLayout,
        color_format: wgpu::TextureFormat,
        samples: u32,
    ) -> Self {
        let mesh_vb = wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<Vertex>() as u64,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &MESH_ATTRS,
        };
        let cond_vb = wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<CondVertex>() as u64,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &COND_ATTRS,
        };
        let make_in = |layout: &wgpu::PipelineLayout,
                       label: &str,
                       vs: &str,
                       fs: &str,
                       vb: Option<&wgpu::VertexBufferLayout<'_>>,
                       topology: wgpu::PrimitiveTopology,
                       front: wgpu::FrontFace,
                       blend: Option<wgpu::BlendState>,
                       depth_write: bool,
                       always: bool,
                       colour: bool| {
            // Wide lines' quads face either way.
            let cull = (topology == wgpu::PrimitiveTopology::TriangleList && vb.is_some()).then_some(wgpu::Face::Back);
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some(label),
                layout: Some(layout),
                vertex: wgpu::VertexState {
                    module: shader,
                    entry_point: Some(vs),
                    compilation_options: Default::default(),
                    buffers: &[vb.cloned(), Some(instance_layout())],
                },
                primitive: wgpu::PrimitiveState { topology, front_face: front, cull_mode: cull, ..Default::default() },
                depth_stencil: Some(wgpu::DepthStencilState {
                    format: DEPTH_FORMAT,
                    depth_write_enabled: Some(depth_write),
                    depth_compare: Some(if always { wgpu::CompareFunction::Always } else { wgpu::CompareFunction::GreaterEqual }),
                    stencil: Default::default(),
                    bias: Default::default(),
                }),
                multisample: wgpu::MultisampleState { count: samples, ..Default::default() },
                fragment: Some(wgpu::FragmentState {
                    module: shader,
                    entry_point: Some(fs),
                    compilation_options: Default::default(),
                    targets: &[Some(wgpu::ColorTargetState {
                        format: color_format,
                        blend,
                        write_mask: if colour { wgpu::ColorWrites::ALL } else { wgpu::ColorWrites::empty() },
                    })],
                }),
                multiview_mask: None,
                cache: None,
            })
        };
        let make =
            |label: &str,
             vs: &str,
             fs: &str,
             vb: &wgpu::VertexBufferLayout<'_>,
             topology: wgpu::PrimitiveTopology,
             front: wgpu::FrontFace,
             blend: Option<wgpu::BlendState>,
             depth_write: bool,
             always: bool,
             colour: bool| { make_in(layout, label, vs, fs, Some(vb), topology, front, blend, depth_write, always, colour) };
        use wgpu::{FrontFace::*, PrimitiveTopology::*};
        let premul = Some(wgpu::BlendState::PREMULTIPLIED_ALPHA_BLENDING);
        Self {
            samples,
            ghost_line: make("ghost lines", "vs_line", "fs_overlay", &mesh_vb, LineList, Ccw, premul, false, false, true),
            ghost_line_through: make("ghost lines through", "vs_line", "fs_overlay", &mesh_vb, LineList, Ccw, premul, false, true, true),
            opaque: [
                make("opaque ccw", "vs_mesh", "fs_mesh", &mesh_vb, TriangleList, Ccw, None, true, false, true),
                make("opaque cw", "vs_mesh", "fs_mesh", &mesh_vb, TriangleList, Cw, None, true, false, true),
            ],
            trans: [
                make("trans ccw", "vs_mesh", "fs_mesh_trans", &mesh_vb, TriangleList, Ccw, premul, false, false, true),
                make("trans cw", "vs_mesh", "fs_mesh_trans", &mesh_vb, TriangleList, Cw, premul, false, false, true),
            ],
            depth_only: [
                make("depth ccw", "vs_mesh", "fs_mesh", &mesh_vb, TriangleList, Ccw, None, true, false, false),
                make("depth cw", "vs_mesh", "fs_mesh", &mesh_vb, TriangleList, Cw, None, true, false, false),
            ],
            line: make("lines", "vs_line", "fs_line", &mesh_vb, LineList, Ccw, None, false, false, true),
            line_xray: make("lines x-ray", "vs_line", "fs_line", &mesh_vb, LineList, Ccw, None, false, true, true),
            cond: make("cond lines", "vs_cond", "fs_line", &cond_vb, LineList, Ccw, None, false, false, true),
            line_wide: make_in(wide_layout, "wide lines", "vs_line_wide", "fs_line", None, TriangleList, Ccw, None, false, false, true),
            cond_wide: make_in(wide_layout, "wide cond", "vs_cond_wide", "fs_line", None, TriangleList, Ccw, None, false, false, true),
            overlay: make("overlay", "vs_line", "fs_overlay", &mesh_vb, TriangleList, Ccw, premul, false, false, true),
        }
    }
}

/// The pick pass's pipelines (front faces counter-clockwise, clockwise).
fn pick_pipelines(device: &wgpu::Device, shader: &wgpu::ShaderModule, layout: &wgpu::PipelineLayout) -> [wgpu::RenderPipeline; 2] {
    let mesh_vb = wgpu::VertexBufferLayout {
        array_stride: std::mem::size_of::<Vertex>() as u64,
        step_mode: wgpu::VertexStepMode::Vertex,
        attributes: &MESH_ATTRS,
    };
    [wgpu::FrontFace::Ccw, wgpu::FrontFace::Cw].map(|front_face| {
        device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("pick"),
            layout: Some(layout),
            vertex: wgpu::VertexState {
                module: shader,
                entry_point: Some("vs_mesh"),
                compilation_options: Default::default(),
                buffers: &[Some(mesh_vb.clone()), Some(instance_layout())],
            },
            primitive: wgpu::PrimitiveState { front_face, cull_mode: Some(wgpu::Face::Back), ..Default::default() },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH_FORMAT,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::GreaterEqual),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: Default::default(),
            fragment: Some(wgpu::FragmentState {
                module: shader,
                entry_point: Some("fs_pick"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState { format: PICK_FORMAT, blend: None, write_mask: wgpu::ColorWrites::ALL })],
            }),
            multiview_mask: None,
            cache: None,
        })
    })
}

impl Renderer {
    /// `color_format` is the format of the targets [`Renderer::render`] draws into.
    pub fn new(device: &wgpu::Device, queue: &wgpu::Queue, color_format: wgpu::TextureFormat) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("scene"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shader.wgsl").into()),
        });
        let globals = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("globals"),
            size: std::mem::size_of::<Globals>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("globals"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None },
                count: None,
            }],
        });
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("globals"),
            layout: &bgl,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: globals.as_entire_binding() }],
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("scene"),
            bind_group_layouts: &[Some(&bgl)],
            immediate_size: 0,
        });
        let wide_bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("wide lines"),
            entries: &[0, 1].map(|binding| wgpu::BindGroupLayoutEntry {
                binding,
                visibility: wgpu::ShaderStages::VERTEX,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Storage { read_only: true },
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }),
        });
        let wide_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("wide lines"),
            bind_group_layouts: &[Some(&bgl), Some(&wide_bgl)],
            immediate_size: 0,
        });
        let pipes = Pipelines::new(device, &shader, &layout, &wide_layout, color_format, 1);
        let pick_pipes = pick_pipelines(device, &shader, &layout);

        let vb_usage = wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::COPY_SRC;
        let inst_cap = 1024 * std::mem::size_of::<InstanceRaw>() as u64;
        Self {
            device: device.clone(),
            queue: queue.clone(),
            globals,
            bind_group,
            shader,
            layout,
            wide_bgl,
            wide_layout,
            color_format,
            pipes,
            pick_pipes,
            tri_vb: Arena::new(device, "tri vertices", vb_usage, 4 << 20),
            // Also read as storage by the wide line shaders.
            edge_vb: Arena::new(device, "edge vertices", vb_usage | wgpu::BufferUsages::STORAGE, 1 << 20),
            cond_vb: Arena::new(device, "cond vertices", vb_usage | wgpu::BufferUsages::STORAGE, 1 << 20),
            ib: Arena::new(
                device,
                "indices",
                wgpu::BufferUsages::INDEX | wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::COPY_SRC,
                4 << 20,
            ),
            inst_buf: device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("instances"),
                size: inst_cap,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            }),
            inst_cap,
            meshes: Vec::new(),
            dynamic: Default::default(),
            spare: Default::default(),
            held: Default::default(),
            shapes_written: 0,
            slots: Vec::new(),
            instances: Vec::new(),
            slot_instances: Vec::new(),
            targets: None,
            pick: PickSlot::new(device, "pick readback"),
            hover: PickSlot::new(device, "hover pick readback"),
            view_map: ViewMapState::Idle,
            settings: RenderSettings::default(),
            stats: FrameStats::default(),
            frame: 0,
            scratch: Vec::new(),
            debug_vb: None,
            overlay_vb: None,
            overlay_lines_vb: None,
            marker_vb: None,
            ground_vb: None,
            outline: Outline::new(device, color_format),
            outline_colour: [1.0, 0.55, 0.1, 1.0],
            look: None,
            export_look: None,
            look_env: None,
            look_options: Default::default(),
            finishes: Default::default(),
            floor_y: None,
            debug_inst: buffer_with(
                device,
                "debug instance",
                bytemuck::bytes_of(&InstanceRaw { model: Mat4::IDENTITY.to_cols_array_2d(), color: 0, edge: 0, pick: 0, flags: 0 }),
            ),
        }
    }

    /// Keeps no copy of the meshes in memory: for a renderer that is made anew when its device is lost,
    /// not moved ([`Renderer::move_to`]).
    pub fn keep_no_copy(&mut self) {
        for a in [&mut self.tri_vb, &mut self.edge_vb, &mut self.cond_vb, &mut self.ib] {
            a.keep_none();
        }
    }

    /// Goes on with another device, the first one lost: the same meshes, parts, lines and settings.
    /// What a pick or a readback was waiting for is not coming.
    pub fn move_to(&mut self, device: &wgpu::Device, queue: &wgpu::Queue, color_format: wgpu::TextureFormat) {
        let old = std::mem::replace(self, Self::new(device, queue, color_format));
        let arena = |mut a: Arena| {
            a.move_to(device, queue);
            a
        };
        let list = |l: Option<VertexList>| l.and_then(|l| VertexList::new(device, l.label, l.verts));
        self.tri_vb = arena(old.tri_vb);
        self.edge_vb = arena(old.edge_vb);
        self.cond_vb = arena(old.cond_vb);
        self.ib = arena(old.ib);
        self.meshes = old.meshes;
        (self.dynamic, self.spare, self.held, self.shapes_written) = (old.dynamic, old.spare, old.held, old.shapes_written);
        (self.slots, self.instances, self.slot_instances) = (old.slots, old.instances, old.slot_instances);
        (self.settings, self.stats, self.frame) = (old.settings, old.stats, old.frame);
        self.debug_vb = list(old.debug_vb);
        self.overlay_vb = list(old.overlay_vb);
        self.overlay_lines_vb = list(old.overlay_lines_vb);
        self.marker_vb = list(old.marker_vb);
        self.ground_vb = list(old.ground_vb);
        self.outline_colour = old.outline_colour;
        (self.look_env, self.look_options, self.finishes, self.floor_y) = (old.look_env, old.look_options, old.finishes, old.floor_y);
    }

    /// Replaces the debug overlay: line segments in model space with packed sRGB RGBA colours.
    pub fn set_debug_lines(&mut self, lines: &[(Vec3, Vec3, u32)]) {
        self.debug_vb = VertexList::new(&self.device, "debug lines", line_vertices(lines));
    }

    /// Replaces the marker lines: segments in model space with packed sRGB RGBA colours.
    pub fn set_marker_lines(&mut self, lines: &[(Vec3, Vec3, u32)]) {
        self.marker_vb = VertexList::new(&self.device, "marker lines", line_vertices(lines));
    }

    /// Replaces the ground grid: segments in model space with packed sRGB RGBA colours, drawn
    /// behind parts (never through them) while `settings.ground` is on.
    pub fn set_ground(&mut self, lines: &[(Vec3, Vec3, u32)]) {
        self.ground_vb = VertexList::new(&self.device, "ground grid", line_vertices(lines));
    }

    /// Number of instances in the list.
    pub fn instance_count(&self) -> usize {
        self.instances.len()
    }

    /// Replaces the see-through overlay: triangles (three vertices each, both sides drawn) and
    /// outline segments in model space, with packed sRGB RGBA colours (alpha used by triangles).
    pub fn set_overlay(&mut self, tris: &[[(Vec3, u32); 3]], lines: &[(Vec3, Vec3, u32)]) {
        let vert = |(p, color): (Vec3, u32)| Vertex { pos: p.into(), normal: [0.0; 3], color, flags: 0 };
        // Back faces are culled, so each triangle goes in with both windings.
        let tri_verts: Vec<Vertex> = tris.iter().flat_map(|&[a, b, c]| [a, b, c, a, c, b].map(vert)).collect();
        self.overlay_vb = VertexList::new(&self.device, "overlay triangles", tri_verts);
        self.overlay_lines_vb = VertexList::new(&self.device, "overlay lines", line_vertices(lines));
    }

    /// Moves an instance (e.g. a part on a moving body) and refreshes its culling bounds.
    pub fn set_instance_model(&mut self, index: usize, model: Mat4) {
        let Some(p) = self.instances.get_mut(index) else { return };
        p.inst.model = model;
        if let Some(s) = self.slots.get(p.inst.slot.0 as usize) {
            p.center = model.transform_point3(s.center);
            // The scale may change too (a part shown again after being scaled to nothing).
            let scale = model.x_axis.truncate().length().max(model.y_axis.truncate().length()).max(model.z_axis.truncate().length());
            p.radius = s.radius * scale;
        }
    }

    /// Draws an instance with another slot's mesh (a battery box with its switch slid over).
    pub fn set_instance_slot(&mut self, index: usize, slot: SlotId) {
        let Some(p) = self.instances.get_mut(index) else { return };
        let old = p.inst.slot;
        if old == slot {
            return;
        }
        p.inst.slot = slot;
        let model = p.inst.model;
        if let Some(v) = self.slot_instances.get_mut(old.0 as usize) {
            v.retain(|&i| i != index as u32);
        }
        if self.slot_instances.len() < self.slots.len() {
            self.slot_instances.resize(self.slots.len(), Vec::new());
        }
        self.slot_instances[slot.0 as usize].push(index as u32);
        self.set_instance_model(index, model);
        self.refresh_bounds(old);
        self.refresh_bounds(slot);
    }

    /// Overrides an instance's main and edge colours (e.g. colour-by-cluster views).
    pub fn set_instance_colors(&mut self, index: usize, color: u32, edge: u32) {
        if let Some(p) = self.instances.get_mut(index) {
            p.inst.color = color;
            p.inst.edge = edge;
        }
    }

    pub fn create_slot(&mut self) -> SlotId {
        self.slots.push(Slot::default());
        SlotId(self.slots.len() as u32 - 1)
    }

    /// Uploads a baked mesh as one LOD of a slot. The slot's bounds come from the first upload.
    pub fn set_slot_lod(&mut self, slot: SlotId, lod: Lod, mesh: &PartMesh) {
        let id = self.upload(mesh);
        // A slot drawn with a dynamic shape keeps it: the mesh is its own for when that ends
        // (held: once the Normal LOD is baked anew, that is now; the others follow into place).
        if let Some((prev, _)) = self.dynamic.get_mut(&slot.0) {
            prev[lod as usize] = Some(id);
            if lod == Lod::Normal && self.held.contains(&slot.0) {
                self.end_dynamic(slot);
            }
            return;
        }
        let s = &mut self.slots[slot.0 as usize];
        if s.lods.iter().all(Option::is_none) {
            s.center = Vec3::from(mesh.sphere.0);
            s.radius = mesh.sphere.1;
            s.lo = mesh.vertices.iter().fold(Vec3::splat(f32::MAX), |a, v| a.min(Vec3::from(v.pos)));
            s.hi = mesh.vertices.iter().fold(Vec3::splat(f32::MIN), |a, v| a.max(Vec3::from(v.pos)));
        }
        s.lods[lod as usize] = Some(id);
        self.refresh_bounds(slot);
    }

    /// Draws `slot` with `mesh` for now, every LOD, as for a shape that changes every frame (a hose
    /// on a moving arm). Called again with a mesh of the same size, it writes over the last one
    /// in place, so the buffers do not grow; [`Renderer::end_dynamic`] puts the slot's own
    /// meshes back.
    pub fn set_dynamic(&mut self, slot: SlotId, mesh: &PartMesh) {
        self.shapes_written += 1;
        let (prev, old) = match self.dynamic.get(&slot.0).copied() {
            Some((prev, d)) => (prev, Some(d)),
            None => (self.slots[slot.0 as usize].lods, self.spare.remove(&slot.0)),
        };
        let d = match old {
            Some(d) if self.rewrite(d, mesh) => d,
            _ => self.upload_dynamic(mesh),
        };
        self.dynamic.insert(slot.0, (prev, d));
        self.slots[slot.0 as usize].lods = [Some(d.id); 3];
        self.set_slot_sphere(slot, mesh);
    }

    /// Uploads `m` with room to spare ([`room_for`]), for a dynamic slot.
    fn upload_dynamic(&mut self, m: &PartMesh) -> DynMesh {
        if m.translucent_indices != 0 {
            // Its translucent faces are a mesh of their own: no room kept (rare for a hose).
            let id = self.upload(m);
            return DynMesh {
                id,
                room: [m.vertices.len() as u32, m.indices.len() as u32, m.edges.len() as u32, m.cond_edges.len() as u32],
            };
        }
        let room = [room_for(m.vertices.len()), room_for(m.indices.len()), room_for(m.edges.len()), room_for(m.cond_edges.len())];
        let padded = |data: &[u8], items: u32, size: usize| {
            let mut v = data.to_vec();
            v.resize(items as usize * size, 0);
            v
        };
        let vsz = std::mem::size_of::<Vertex>();
        let csz = std::mem::size_of::<CondVertex>();
        let mut enc = self.device.create_command_encoder(&Default::default());
        let v_off = self.tri_vb.push(&self.device, &self.queue, &mut enc, &padded(bytemuck::cast_slice(&m.vertices), room[0], vsz));
        let i_off = self.ib.push(&self.device, &self.queue, &mut enc, &padded(bytemuck::cast_slice(&m.indices), room[1], 4));
        let e_off = self.edge_vb.push(&self.device, &self.queue, &mut enc, &padded(bytemuck::cast_slice(&m.edges), room[2], vsz));
        let c_off = self.cond_vb.push(&self.device, &self.queue, &mut enc, &padded(bytemuck::cast_slice(&m.cond_edges), room[3], csz));
        self.queue.submit([enc.finish()]);
        let index_count = m.indices.len() as u32;
        self.meshes.push(GpuMesh {
            base_vertex: (v_off / vsz as u64) as i32,
            first_index: (i_off / 4) as u32,
            index_count,
            edge_first: (e_off / vsz as u64) as u32,
            edge_count: m.edges.len() as u32,
            cond_first: (c_off / csz as u64) as u32,
            cond_count: m.cond_edges.len() as u32,
            opaque_count: index_count,
            tail: None,
        });
        DynMesh { id: self.meshes.len() as u32 - 1, room }
    }

    /// Keeps a dynamic slot's shape until the slot's own meshes are baked again (an edit wrote the
    /// shape it shows), then puts them back: no flash of the old shape meanwhile.
    pub fn hold_dynamic(&mut self, slot: SlotId) {
        if self.dynamic.contains_key(&slot.0) {
            self.held.insert(slot.0);
        }
    }

    /// Puts back what [`Renderer::set_dynamic`] replaced.
    pub fn end_dynamic(&mut self, slot: SlotId) {
        self.shapes_written += 1;
        self.held.remove(&slot.0);
        if let Some((prev, d)) = self.dynamic.remove(&slot.0) {
            self.slots[slot.0 as usize].lods = prev;
            self.spare.insert(slot.0, d);
        }
    }

    fn set_slot_sphere(&mut self, slot: SlotId, mesh: &PartMesh) {
        let s = &mut self.slots[slot.0 as usize];
        s.center = Vec3::from(mesh.sphere.0);
        s.radius = mesh.sphere.1;
        self.refresh_bounds(slot);
    }

    /// Writes `m` over dynamic mesh `d` when it fits in its room (and has no translucent faces).
    fn rewrite(&mut self, d: DynMesh, m: &PartMesh) -> bool {
        let g = self.meshes[d.id as usize];
        let counts = [m.vertices.len(), m.indices.len(), m.edges.len(), m.cond_edges.len()];
        let fits = counts.iter().zip(d.room).all(|(&n, r)| n <= r as usize) && g.tail.is_none() && m.translucent_indices == 0;
        if !fits {
            return false;
        }
        let index_count = m.indices.len() as u32;
        self.meshes[d.id as usize] = GpuMesh {
            index_count,
            edge_count: m.edges.len() as u32,
            cond_count: m.cond_edges.len() as u32,
            opaque_count: index_count,
            ..g
        };
        let vsz = std::mem::size_of::<Vertex>() as u64;
        let csz = std::mem::size_of::<CondVertex>() as u64;
        self.tri_vb.write(&self.queue, g.base_vertex as u64 * vsz, bytemuck::cast_slice(&m.vertices));
        self.ib.write(&self.queue, u64::from(g.first_index) * 4, bytemuck::cast_slice(&m.indices));
        self.edge_vb.write(&self.queue, u64::from(g.edge_first) * vsz, bytemuck::cast_slice(&m.edges));
        self.cond_vb.write(&self.queue, u64::from(g.cond_first) * csz, bytemuck::cast_slice(&m.cond_edges));
        true
    }

    fn refresh_bounds(&mut self, slot: SlotId) {
        let s = self.slots[slot.0 as usize];
        let Some(list) = self.slot_instances.get(slot.0 as usize) else { return };
        for &i in list {
            let p = &mut self.instances[i as usize];
            let m = p.inst.model;
            p.center = m.transform_point3(s.center);
            let scale = m.x_axis.truncate().length().max(m.y_axis.truncate().length()).max(m.z_axis.truncate().length());
            p.radius = s.radius * scale;
        }
    }

    fn upload(&mut self, m: &PartMesh) -> u32 {
        let mut enc = self.device.create_command_encoder(&Default::default());
        let vsz = std::mem::size_of::<Vertex>() as u64;
        let csz = std::mem::size_of::<CondVertex>() as u64;
        let v_off = self.tri_vb.push(&self.device, &self.queue, &mut enc, bytemuck::cast_slice(&m.vertices));
        let i_off = self.ib.push(&self.device, &self.queue, &mut enc, bytemuck::cast_slice(&m.indices));
        let e_off = self.edge_vb.push(&self.device, &self.queue, &mut enc, bytemuck::cast_slice(&m.edges));
        let c_off = self.cond_vb.push(&self.device, &self.queue, &mut enc, bytemuck::cast_slice(&m.cond_edges));
        self.queue.submit([enc.finish()]);
        let index_count = m.indices.len() as u32;
        let opaque_count = index_count - m.translucent_indices;
        let mesh = GpuMesh {
            base_vertex: (v_off / vsz) as i32,
            first_index: (i_off / 4) as u32,
            index_count,
            edge_first: (e_off / vsz) as u32,
            edge_count: m.edges.len() as u32,
            cond_first: (c_off / csz) as u32,
            cond_count: m.cond_edges.len() as u32,
            opaque_count,
            tail: None,
        };
        let tail = m.has_translucent_fixed().then(|| {
            self.meshes.push(GpuMesh {
                first_index: mesh.first_index + opaque_count,
                index_count: m.translucent_indices,
                edge_count: 0,
                cond_count: 0,
                opaque_count: 0,
                ..mesh
            });
            self.meshes.len() as u32 - 1
        });
        self.meshes.push(GpuMesh { tail, ..mesh });
        self.meshes.len() as u32 - 1
    }

    /// Replaces the instance list.
    pub fn set_instances(&mut self, list: &[Instance]) {
        self.instances = list
            .iter()
            .map(|&inst| PreparedInstance {
                inst,
                center: Vec3::ZERO,
                radius: 0.0,
                mirrored: inst.model.determinant() < 0.0,
                translucent: (inst.color >> 24) < 255,
            })
            .collect();
        self.slot_instances = vec![Vec::new(); self.slots.len()];
        for (i, p) in self.instances.iter().enumerate() {
            if let Some(v) = self.slot_instances.get_mut(p.inst.slot.0 as usize) {
                v.push(i as u32);
            }
        }
        for i in 0..self.slots.len() {
            self.refresh_bounds(SlotId(i as u32));
        }
    }

    /// Updates per-instance flags (selection, hover, hidden) without rebuilding.
    pub fn set_instance_flags(&mut self, index: usize, flags: u32) {
        if let Some(p) = self.instances.get_mut(index) {
            p.inst.flags = flags;
        }
    }

    pub fn instance_flags(&self, index: usize) -> u32 {
        self.instances.get(index).map_or(0, |p| p.inst.flags)
    }

    pub fn stats(&self) -> FrameStats {
        self.stats
    }

    /// GPU memory used by mesh arenas, in bytes.
    pub fn mesh_bytes(&self) -> u64 {
        self.tri_vb.len() + self.edge_vb.len() + self.cond_vb.len() + self.ib.len()
    }

    /// Asks for the pick id under target pixel (x, y); see [`Renderer::take_pick`].
    pub fn request_pick(&mut self, x: u32, y: u32) {
        self.pick.request(x, y);
    }

    /// Returns `Some(id)` once a requested pick has been read back (0 = background).
    pub fn take_pick(&mut self) -> Option<u32> {
        self.pick.take(&self.device)
    }

    /// Like [`Renderer::request_pick`], for what is under the pointer: read back apart from
    /// clicks. A request while one is under way is dropped.
    pub fn request_hover_pick(&mut self, x: u32, y: u32) {
        self.hover.request(x, y);
    }

    /// The hover pick once read back (0 = background); see [`Renderer::request_hover_pick`].
    pub fn take_hover_pick(&mut self) -> Option<u32> {
        self.hover.take(&self.device)
    }

    /// Asks for the pick ids and depths of a target region from the next frame; see
    /// [`Renderer::take_view_map`]. A request while one is under way is dropped.
    pub fn request_view_map(&mut self, x: u32, y: u32, w: u32, h: u32) {
        if matches!(self.view_map, ViewMapState::Idle) && w > 0 && h > 0 {
            self.view_map = ViewMapState::Requested([x, y, w, h]);
        }
    }

    /// Whether a view map is asked for or being read back.
    pub fn view_map_pending(&self) -> bool {
        !matches!(self.view_map, ViewMapState::Idle)
    }

    /// Returns the view map once a requested one has been read back.
    pub fn take_view_map(&mut self) -> Option<ViewMap> {
        let ViewMapState::Mapping(_, _, _, _, done) = &self.view_map else { return None };
        let _ = self.device.poll(wgpu::PollType::Poll);
        let state = *done.lock().expect("view map flag poisoned");
        match state {
            (Some(true), Some(true)) => {}
            (Some(false), _) | (_, Some(false)) => {
                self.view_map = ViewMapState::Idle;
                return None;
            }
            _ => return None,
        }
        let ViewMapState::Mapping([x, y, w, h], row, pick_buf, depth_buf, _) = std::mem::replace(&mut self.view_map, ViewMapState::Idle)
        else {
            return None;
        };
        let rows = |buf: &wgpu::Buffer| -> Vec<[u8; 4]> {
            let data = buf.get_mapped_range(..).expect("view map buffer mapped");
            (0..h as usize)
                .flat_map(|r| {
                    let start = (y as usize + r) * row as usize + x as usize * 4;
                    data[start..start + w as usize * 4].as_chunks::<4>().0.to_vec()
                })
                .collect()
        };
        let pick = rows(&pick_buf).into_iter().map(u32::from_le_bytes).collect();
        let depth = rows(&depth_buf).into_iter().map(f32::from_le_bytes).collect();
        pick_buf.unmap();
        depth_buf.unmap();
        Some(ViewMap { x, y, w, h, pick, depth })
    }

    /// Call after submitting the encoder passed to [`Renderer::render`].
    pub fn after_submit(&mut self) {
        if matches!(self.view_map, ViewMapState::Copied(..)) {
            let ViewMapState::Copied(rect, row, pick_buf, depth_buf) = std::mem::replace(&mut self.view_map, ViewMapState::Idle) else {
                unreachable!()
            };
            let done = Arc::new(Mutex::new((None, None)));
            let (a, b) = (done.clone(), done.clone());
            pick_buf.map_async(wgpu::MapMode::Read, .., move |r| a.lock().expect("view map flag poisoned").0 = Some(r.is_ok()));
            depth_buf.map_async(wgpu::MapMode::Read, .., move |r| b.lock().expect("view map flag poisoned").1 = Some(r.is_ok()));
            self.view_map = ViewMapState::Mapping(rect, row, pick_buf, depth_buf, done);
        }
        self.pick.after_submit();
        self.hover.after_submit();
    }

    /// The wide line pipelines' bind group over the edge arenas as they are now, or None (hardware
    /// lines then) while an arena is past what one storage binding may hold.
    fn wide_lines(&self) -> Option<wgpu::BindGroup> {
        fn binding(a: &Arena, limit: u64) -> Option<wgpu::BindingResource<'_>> {
            let size = std::num::NonZeroU64::new(a.len().max(4))?;
            (size.get() <= limit.min(a.buffer().size()))
                .then(|| wgpu::BindingResource::Buffer(wgpu::BufferBinding { buffer: a.buffer(), offset: 0, size: Some(size) }))
        }
        let limit = self.device.limits().max_storage_buffer_binding_size;
        let (edges, conds) = (binding(&self.edge_vb, limit)?, binding(&self.cond_vb, limit)?);
        Some(self.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("wide lines"),
            layout: &self.wide_bgl,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: edges }, wgpu::BindGroupEntry { binding: 1, resource: conds }],
        }))
    }

    /// Samples of the scene pass. Rendered tone maps the look into its multisampled colour first,
    /// so the lines and overlays drawn over it are smoothed too.
    fn scene_samples(&self) -> u32 {
        self.settings.samples
    }

    fn ensure_targets(&mut self, size: (u32, u32)) {
        let samples = self.scene_samples();
        if self.targets.as_ref().is_some_and(|t| t.size == size && t.samples == samples) {
            return;
        }
        let tex = |label, format, usage, sample_count| {
            self.device.create_texture(&wgpu::TextureDescriptor {
                label: Some(label),
                size: wgpu::Extent3d { width: size.0.max(1), height: size.1.max(1), depth_or_array_layers: 1 },
                mip_level_count: 1,
                sample_count,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage,
                view_formats: &[],
            })
        };
        let attachment = wgpu::TextureUsages::RENDER_ATTACHMENT;
        let color = (samples > 1).then(|| tex("scene colour", self.color_format, attachment, samples).create_view(&Default::default()));
        let scene_depth = tex("scene depth", DEPTH_FORMAT, attachment, samples).create_view(&Default::default());
        let depth_tex = tex("depth", DEPTH_FORMAT, attachment | wgpu::TextureUsages::COPY_SRC, 1);
        let depth = depth_tex.create_view(&Default::default());
        let pick_usage = wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC | wgpu::TextureUsages::TEXTURE_BINDING;
        let pick_tex = tex("pick", PICK_FORMAT, pick_usage, 1);
        self.outline.group = None;
        let pick = pick_tex.create_view(&Default::default());
        self.targets = Some(Targets { size, samples, color, scene_depth, depth_tex, depth, pick_tex, pick });
    }

    fn choose_lod(&self, slot: &Slot, px: f32) -> Option<(Lod, u32)> {
        let want = match self.settings.forced_lod {
            Some(l) => l,
            None if px > self.settings.high_lod_px => Lod::High,
            None if px > 40.0 => Lod::Normal,
            None => Lod::Low,
        };
        let order: [Lod; 3] = match want {
            Lod::High => [Lod::High, Lod::Normal, Lod::Low],
            Lod::Normal => [Lod::Normal, Lod::High, Lod::Low],
            Lod::Low => [Lod::Low, Lod::Normal, Lod::High],
        };
        order.into_iter().find_map(|l| slot.lods[l as usize].map(|m| (l, m)))
    }

    /// One bit per pick id of the instances to outline ([`INST_OUTLINE`], [`INST_SELECTED`]).
    fn outline_bits(&self) -> Vec<u32> {
        let mut bits: Vec<u32> = Vec::new();
        for p in &self.instances {
            if p.inst.flags & (INST_OUTLINE | INST_SELECTED) != 0 && p.inst.flags & INST_HIDDEN == 0 && p.inst.pick > 0 {
                let w = (p.inst.pick >> 5) as usize;
                if bits.len() <= w {
                    bits.resize(w + 1, 0);
                }
                bits[w] |= 1 << (p.inst.pick & 31);
            }
        }
        bits
    }

    /// The pick ids and depth of the frame, one sample each: what the scene pass draws opaque (and
    /// x-ray's hidden faces), and nothing else. Only frames that read them need this.
    ///
    /// `through` leaves out x-ray's see-through parts that are not outlined, so the outline made
    /// from these ids shows the whole of a part behind them.
    fn draw_pick(&self, encoder: &mut wgpu::CommandEncoder, viewport: Viewport, draws: &[(u64, u32, std::ops::Range<u32>)], through: bool) {
        let hidden = if through { PASS_PICK_MARKED } else { PASS_PICK };
        let Some(targets) = self.targets.as_ref() else { return };
        let mut rp = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("pick"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &targets.pick,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT), store: wgpu::StoreOp::Store },
            })],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &targets.depth,
                depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(0.0), store: wgpu::StoreOp::Store }),
                stencil_ops: None,
            }),
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        rp.set_viewport(viewport.x, viewport.y, viewport.w.max(1.0), viewport.h.max(1.0), 0.0, 1.0);
        rp.set_bind_group(0, &self.bind_group, &[]);
        rp.set_index_buffer(self.ib.buffer().slice(..), wgpu::IndexFormat::Uint32);
        rp.set_vertex_buffer(0, self.tri_vb.buffer().slice(..));
        rp.set_vertex_buffer(1, self.inst_buf.slice(..));
        let clear = |p: u64| p & !1 == PASS_PICK_CLEAR;
        for (pass, mesh, range) in draws.iter().filter(|d| d.0 < 2 || (hidden..PASS_GHOST_EDGES).contains(&d.0) || clear(d.0)) {
            let m = &self.meshes[*mesh as usize];
            let count = if *pass < 2 { m.opaque_count } else { m.index_count };
            if count > 0 {
                rp.set_pipeline(&self.pick_pipes[(*pass & 1) as usize]);
                rp.draw_indexed(m.first_index..m.first_index + count, m.base_vertex, range.clone());
            }
        }
    }

    /// The outline of the instances in `bits`, over what the scene pass drew.
    fn draw_outline(&mut self, encoder: &mut wgpu::CommandEncoder, target: &wgpu::TextureView, viewport: Viewport, mut bits: Vec<u32>) {
        if bits.is_empty() {
            return;
        }
        let bytes = (bits.len() * 4) as u64;
        if bytes > self.outline.bits_cap {
            self.outline.bits_cap = bytes.next_power_of_two();
            self.outline.bits = Outline::bits_buffer(&self.device, self.outline.bits_cap);
            self.outline.group = None;
        }
        // The whole buffer each time: words past the set ones would keep old bits.
        bits.resize((self.outline.bits_cap / 4) as usize, 0);
        self.queue.write_buffer(&self.outline.bits, 0, bytemuck::cast_slice(&bits));
        let c = self.outline_colour;
        let params = [c[0], c[1], c[2], 1.0, viewport.x, viewport.y, viewport.x + viewport.w, viewport.y + viewport.h];
        self.queue.write_buffer(&self.outline.params, 0, bytemuck::cast_slice(&params));
        let Some(targets) = self.targets.as_ref() else { return };
        if self.outline.group.is_none() {
            self.outline.group = Some(self.device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("outline"),
                layout: &self.outline.layout,
                entries: &[
                    wgpu::BindGroupEntry { binding: 0, resource: wgpu::BindingResource::TextureView(&targets.pick) },
                    wgpu::BindGroupEntry { binding: 1, resource: self.outline.bits.as_entire_binding() },
                    wgpu::BindGroupEntry { binding: 2, resource: self.outline.params.as_entire_binding() },
                ],
            }));
        }
        let mut rp = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("outline"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: target,
                depth_slice: None,
                resolve_target: None,
                ops: wgpu::Operations { load: wgpu::LoadOp::Load, store: wgpu::StoreOp::Store },
            })],
            depth_stencil_attachment: None,
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        rp.set_viewport(viewport.x, viewport.y, viewport.w.max(1.0), viewport.h.max(1.0), 0.0, 1.0);
        rp.set_pipeline(&self.outline.pipe);
        rp.set_bind_group(0, self.outline.group.as_ref(), &[]);
        rp.draw(0..3, 0..1);
    }

    /// Draws the scene into `target` (size `target_size`), restricted to `viewport`.
    pub fn render(
        &mut self,
        encoder: &mut wgpu::CommandEncoder,
        target: &wgpu::TextureView,
        target_size: (u32, u32),
        viewport: Viewport,
        camera: &OrbitCamera,
    ) {
        let t0 = std::time::Instant::now();
        self.frame += 1;
        if self.pipes.samples != self.scene_samples() {
            self.pipes =
                Pipelines::new(&self.device, &self.shader, &self.layout, &self.wide_layout, self.color_format, self.scene_samples());
        }
        self.ensure_targets(target_size);
        // Rendered: the look first, then this pass over it for picking, depth and the overlays.
        let (tone_target, samples) = match &self.targets {
            Some(Targets { color: Some(c), samples, .. }) => (c.clone(), *samples),
            _ => (target.clone(), 1),
        };
        let rendered = self.settings.rendered && !self.settings.xray && self.look_frame(&tone_target, samples, viewport, camera);
        let edges_on = if rendered { self.settings.rendered_edges } else { self.settings.edges };
        let ground_on = if rendered { self.settings.rendered_ground } else { self.settings.ground };
        let edge_width = if rendered { self.settings.rendered_edge_width } else { self.settings.edge_width };
        let aspect = viewport.w / viewport.h.max(1.0);
        let vp = camera.view_proj(aspect);
        let eye = camera.eye();
        let light = (camera.view().inverse().transform_vector3(Vec3::new(-0.4, -0.6, -1.0))).normalize();
        let pulse = ((self.frame as f32) * 0.08).sin() * 0.5 + 0.5;
        let globals = Globals {
            view_proj: vp.to_cols_array_2d(),
            eye: eye.extend(1.0).into(),
            light_dir: light.extend(0.0).into(),
            params: [4e-4, pulse, 0.0, 0.0],
            viewport: [viewport.w, viewport.h, edge_width, 0.0],
        };
        self.queue.write_buffer(&self.globals, 0, bytemuck::bytes_of(&globals));

        // Cull, choose LOD, bucket by (pass, mesh).
        let frustum = Frustum::from_view_proj(&vp);
        let px_scale = viewport.h * 0.5 / (camera.fov_y * 0.5).tan() * self.settings.lod_bias;
        let mut stats = FrameStats { instances: self.instances.len(), ..Default::default() };
        let mut scratch = std::mem::take(&mut self.scratch);
        scratch.clear();
        // X-ray around a selection: the selection stays solid, the rest turns to grey glass.
        let selected = |f: u32| f & INST_SELECTED != 0 && f & INST_HIDDEN == 0;
        let xray_sel = self.settings.xray && self.instances.iter().any(|p| selected(p.inst.flags));
        for p in &self.instances {
            if p.inst.flags & INST_HIDDEN != 0 || p.radius <= 0.0 || !frustum.sphere_visible(p.center, p.radius) {
                continue;
            }
            let dist = (p.center - eye).length().max(1e-3);
            let px = p.radius / dist * px_scale;
            if px < 0.5 {
                continue;
            }
            let Some((lod, mesh)) = self.choose_lod(&self.slots[p.inst.slot.0 as usize], px) else { continue };
            stats.per_lod[lod as usize] += 1;
            stats.visible += 1;
            let glass = p.inst.flags & INST_GLASS != 0;
            let xray = (self.settings.xray || glass) && p.inst.flags & (INST_GHOST | INST_SOLID) == 0 && !selected(p.inst.flags);
            let ghost = p.inst.flags & INST_GHOST != 0 || xray;
            let see_through = p.translucent || ghost;
            // In the look already, so nothing to blend here (ghosts stay, on top).
            let in_look = rendered && !ghost;
            let pass = u64::from(p.mirrored) | (u64::from(see_through) << 1);
            let i = p.inst;
            // The colour's finish rides in the top bits: rubber and fabric shade matte.
            let finish = self.finishes.get(&i.color).copied().unwrap_or(0);
            let flags = (i.flags & 0xffff) | (finish << 16);
            let raw = InstanceRaw { model: i.model.to_cols_array_2d(), color: i.color, edge: i.edge, pick: i.pick, flags };
            if xray {
                // See-through (grey glass around a selection, else its own colour), then depth
                // and pick only (after all colour).
                let color = if xray_sel && !glass { XRAY_GLASS } else { (i.color & 0x00ff_ffff) | (XRAY_ALPHA << 24) };
                let faint = InstanceRaw { color, flags: i.flags | INST_GHOST | INST_GHOST_TINT, ..raw };
                scratch.push((dist, (pass << 32) | u64::from(mesh), faint));
                if edges_on && px >= self.settings.edge_min_px {
                    // Faint, and no conditional lines: the glass is there to be looked past.
                    let edge = InstanceRaw { color: XRAY_LINE, edge: XRAY_LINE, ..raw };
                    scratch.push((dist, (PASS_GHOST_EDGES << 32) | u64::from(mesh), edge));
                    if !xray_sel || glass {
                        // No selection to keep clear, so the hidden lines show too.
                        let edge = InstanceRaw { color: XRAY_LINE_HIDDEN, edge: XRAY_LINE_HIDDEN, ..raw };
                        scratch.push((dist, (PASS_GHOST_EDGES_HIDDEN << 32) | u64::from(mesh), edge));
                    }
                }
                let pick = if i.flags & INST_OUTLINE != 0 { PASS_PICK_MARKED } else { PASS_PICK };
                scratch.push((dist, ((pick | u64::from(p.mirrored)) << 32) | u64::from(mesh), raw));
                continue;
            }
            if !(in_look && p.translucent) {
                scratch.push((dist, (pass << 32) | u64::from(mesh), raw));
            }
            if p.translucent && !ghost {
                scratch.push((dist, ((PASS_PICK_CLEAR | u64::from(p.mirrored)) << 32) | u64::from(mesh), raw));
            }
            // An opaque part's translucent faces (a window, a screen) still blend, after the rest.
            if let Some(tail) = self.meshes[mesh as usize].tail.filter(|_| !see_through && !in_look) {
                scratch.push((dist, ((pass | 2) << 32) | u64::from(tail), raw));
            }
            // Lines get their own buckets so small, distant parts can skip them.
            if edges_on && !ghost && px >= self.settings.edge_min_px {
                let cond = self.settings.cond_lines && px >= self.settings.cond_min_px;
                scratch.push((dist, ((PASS_EDGES | u64::from(cond)) << 32) | u64::from(mesh), raw));
            }
        }
        scratch.sort_unstable_by_key(|(_, k, _)| *k);
        // See-through faces blend without writing depth, so their order is what shows: back to
        // front, ties by pick id. Left in mesh batches, the order of equal keys shifted between
        // frames as parts moved, and overlapping see-through parts blinked.
        let trans = scratch.partition_point(|e| e.1 < 2 << 32)..scratch.partition_point(|e| e.1 < PASS_EDGES << 32);
        scratch[trans].sort_unstable_by(|a, b| b.0.total_cmp(&a.0).then(a.2.pick.cmp(&b.2.pick)).then(a.1.cmp(&b.1)));

        let bytes = (scratch.len() * std::mem::size_of::<InstanceRaw>()) as u64;
        if bytes > self.inst_cap {
            self.inst_cap = bytes.next_power_of_two();
            self.inst_buf = self.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("instances"),
                size: self.inst_cap,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            });
        }
        if !scratch.is_empty() {
            let raw: Vec<InstanceRaw> = scratch.iter().map(|(_, _, r)| *r).collect();
            self.queue.write_buffer(&self.inst_buf, 0, bytemuck::cast_slice(&raw));
        }
        // Runs of equal keys become draws.
        let mut draws: Vec<(u64, u32, std::ops::Range<u32>)> = Vec::new();
        let mut start = 0;
        for i in 1..=scratch.len() {
            if i == scratch.len() || scratch[i].1 != scratch[start].1 {
                let key = scratch[start].1;
                draws.push((key >> 32, key as u32, start as u32..i as u32));
                start = i;
            }
        }
        self.scratch = scratch;

        let wide = (edges_on && edge_width > 1.0).then(|| self.wide_lines()).flatten();
        let targets = self.targets.as_ref().expect("targets created above");
        let (bg, bg_alpha) = (self.settings.background, self.settings.background_alpha);
        // Multisampled, the output takes the resolved image and the samples are dropped.
        let (color, resolve_target, store) = match &targets.color {
            Some(c) => (c, Some(target), wgpu::StoreOp::Discard),
            None => (target, None, wgpu::StoreOp::Store),
        };
        {
            let mut rp = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("scene"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: color,
                    depth_slice: None,
                    resolve_target,
                    ops: wgpu::Operations {
                        load: if rendered {
                            wgpu::LoadOp::Load
                        } else {
                            let [r, g, b] = bg.map(f64::from);
                            wgpu::LoadOp::Clear(wgpu::Color { r, g, b, a: f64::from(bg_alpha) })
                        },
                        store,
                    },
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &targets.scene_depth,
                    depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(0.0), store: wgpu::StoreOp::Discard }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            rp.set_viewport(viewport.x, viewport.y, viewport.w.max(1.0), viewport.h.max(1.0), 0.0, 1.0);
            rp.set_bind_group(0, &self.bind_group, &[]);
            rp.set_vertex_buffer(1, self.inst_buf.slice(..));

            // Opaque triangles, then their edges, then conditional lines, then translucent.
            rp.set_index_buffer(self.ib.buffer().slice(..), wgpu::IndexFormat::Uint32);
            rp.set_vertex_buffer(0, self.tri_vb.buffer().slice(..));
            for (pass, mesh, range) in draws.iter().filter(|d| d.0 < 2) {
                let m = &self.meshes[*mesh as usize];
                if m.opaque_count == 0 {
                    continue;
                }
                rp.set_pipeline(if rendered { &self.pipes.depth_only[*pass as usize] } else { &self.pipes.opaque[*pass as usize] });
                rp.draw_indexed(m.first_index..m.first_index + m.opaque_count, m.base_vertex, range.clone());
                stats.draw_calls += 1;
                stats.triangles += u64::from(m.opaque_count / 3) * u64::from(range.end - range.start);
            }
            let line_draws = || draws.iter().filter(|d| (PASS_EDGES..PASS_PICK).contains(&d.0));
            if edges_on {
                // Wide: six vertices a segment (three for each of its two), read from the arenas.
                let k = if wide.is_some() { 3 } else { 1 };
                if let Some(bg) = &wide {
                    rp.set_pipeline(&self.pipes.line_wide);
                    rp.set_bind_group(1, bg, &[]);
                } else {
                    rp.set_pipeline(&self.pipes.line);
                    rp.set_vertex_buffer(0, self.edge_vb.buffer().slice(..));
                }
                for (_, mesh, range) in line_draws() {
                    let m = &self.meshes[*mesh as usize];
                    if m.edge_count > 0 {
                        rp.draw(m.edge_first * k..(m.edge_first + m.edge_count) * k, range.clone());
                        stats.draw_calls += 1;
                        stats.lines += u64::from(m.edge_count / 2) * u64::from(range.end - range.start);
                    }
                }
                if self.settings.cond_lines {
                    if wide.is_some() {
                        rp.set_pipeline(&self.pipes.cond_wide);
                    } else {
                        rp.set_pipeline(&self.pipes.cond);
                        rp.set_vertex_buffer(0, self.cond_vb.buffer().slice(..));
                    }
                    for (_, mesh, range) in line_draws().filter(|d| d.0 & 1 == 1) {
                        let m = &self.meshes[*mesh as usize];
                        if m.cond_count > 0 {
                            rp.draw(m.cond_first * k..(m.cond_first + m.cond_count) * k, range.clone());
                            stats.draw_calls += 1;
                        }
                    }
                }
            }
            // X-ray's depth first, so only the nearest layer of glass draws, over the solid parts.
            for (pass, mesh, range) in draws.iter().filter(|d| (PASS_PICK..PASS_GHOST_EDGES).contains(&d.0)) {
                let m = &self.meshes[*mesh as usize];
                if m.index_count > 0 {
                    rp.set_pipeline(&self.pipes.depth_only[(*pass & 1) as usize]);
                    rp.draw_indexed(m.first_index..m.first_index + m.index_count, m.base_vertex, range.clone());
                    stats.draw_calls += 1;
                }
            }
            // Its lines: the nearest ones, and with nothing selected every line through the
            // parts before that, as there is no selection to keep clear.
            rp.set_vertex_buffer(0, self.edge_vb.buffer().slice(..));
            for through in [true, false] {
                rp.set_pipeline(if through { &self.pipes.ghost_line_through } else { &self.pipes.ghost_line });
                for (_, mesh, range) in draws
                    .iter()
                    .filter(|d| (PASS_GHOST_EDGES..PASS_PICK_CLEAR).contains(&d.0) && (d.0 >= PASS_GHOST_EDGES_HIDDEN) == through)
                {
                    let m = &self.meshes[*mesh as usize];
                    if m.edge_count > 0 {
                        rp.draw(m.edge_first..m.edge_first + m.edge_count, range.clone());
                        stats.draw_calls += 1;
                        stats.lines += u64::from(m.edge_count / 2) * u64::from(range.end - range.start);
                    }
                }
            }
            // The ground before the see-through faces, so they tint and dim it as they do the
            // parts behind them (drawn after, it showed through them at full strength).
            if let Some(VertexList { buf, verts, .. }) = self.ground_vb.as_ref().filter(|_| ground_on) {
                rp.set_pipeline(&self.pipes.line);
                rp.set_vertex_buffer(0, buf.slice(..));
                rp.set_vertex_buffer(1, self.debug_inst.slice(..));
                rp.draw(0..verts.len() as u32, 0..1);
                stats.draw_calls += 1;
            }
            // The see-through faces.
            rp.set_vertex_buffer(0, self.tri_vb.buffer().slice(..));
            rp.set_vertex_buffer(1, self.inst_buf.slice(..));
            for (pass, mesh, range) in draws.iter().filter(|d| (2..PASS_EDGES).contains(&d.0)) {
                let m = &self.meshes[*mesh as usize];
                if m.index_count == 0 {
                    continue;
                }
                rp.set_pipeline(&self.pipes.trans[(*pass & 1) as usize]);
                rp.draw_indexed(m.first_index..m.first_index + m.index_count, m.base_vertex, range.clone());
                stats.draw_calls += 1;
                stats.triangles += u64::from(m.index_count / 3) * u64::from(range.end - range.start);
            }
            if let Some(VertexList { buf, verts, .. }) = &self.overlay_vb {
                rp.set_pipeline(&self.pipes.overlay);
                rp.set_vertex_buffer(0, buf.slice(..));
                rp.set_vertex_buffer(1, self.debug_inst.slice(..));
                rp.draw(0..verts.len() as u32, 0..1);
                stats.draw_calls += 1;
            }
            for VertexList { buf, verts, .. } in [&self.overlay_lines_vb, &self.debug_vb, &self.marker_vb].into_iter().flatten() {
                rp.set_pipeline(if self.settings.debug_xray || self.settings.xray { &self.pipes.line_xray } else { &self.pipes.line });
                rp.set_vertex_buffer(0, buf.slice(..));
                rp.set_vertex_buffer(1, self.debug_inst.slice(..));
                rp.draw(0..verts.len() as u32, 0..1);
                stats.draw_calls += 1;
            }
        }

        let bits = self.outline_bits();
        let read = self.pick.wanted() || self.hover.wanted() || matches!(self.view_map, ViewMapState::Requested(..));
        // X-ray outlines through the see-through parts, from ids drawn without them; what is
        // read back (a click, the hover) still wants the nearest part, so the ids again.
        let through = self.settings.xray && !bits.is_empty();
        if !bits.is_empty() || read {
            self.draw_pick(encoder, viewport, &draws, through);
        }
        self.draw_outline(encoder, target, viewport, bits);
        if through && read {
            self.draw_pick(encoder, viewport, &draws, false);
        }

        let targets = self.targets.as_ref().expect("targets created above");
        if let ViewMapState::Requested([x, y, w, h]) = self.view_map {
            // Clipped to the target. A depth texture copies only whole, so both are copied whole
            // (rows padded to the copy alignment) and the region is cut out when read.
            let (tw, th) = targets.size;
            let (x, y) = (x.min(tw - 1), y.min(th - 1));
            let (w, h) = (w.min(tw - x), h.min(th - y));
            let row = (tw * 4).div_ceil(256) * 256;
            let buffer = |label| {
                self.device.create_buffer(&wgpu::BufferDescriptor {
                    label: Some(label),
                    size: u64::from(row * th),
                    usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
                    mapped_at_creation: false,
                })
            };
            let (pick_buf, depth_buf) = (buffer("view map pick"), buffer("view map depth"));
            for (texture, aspect, buf) in
                [(&targets.pick_tex, wgpu::TextureAspect::All, &pick_buf), (&targets.depth_tex, wgpu::TextureAspect::DepthOnly, &depth_buf)]
            {
                encoder.copy_texture_to_buffer(
                    wgpu::TexelCopyTextureInfo { texture, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect },
                    wgpu::TexelCopyBufferInfo {
                        buffer: buf,
                        layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: Some(th) },
                    },
                    wgpu::Extent3d { width: tw, height: th, depth_or_array_layers: 1 },
                );
            }
            self.view_map = ViewMapState::Copied([x, y, w, h], row, pick_buf, depth_buf);
        }
        self.pick.copy(encoder, &targets.pick_tex, targets.size);
        self.hover.copy(encoder, &targets.pick_tex, targets.size);
        stats.cpu_ms = t0.elapsed().as_secs_f32() * 1e3;
        self.stats = stats;
    }
}
