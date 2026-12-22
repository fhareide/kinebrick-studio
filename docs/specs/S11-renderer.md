# S11 — Renderer (`kb_render`)

## Purpose

Draw 20k+ parts, thousands of chain links and 500 balls at 60 fps or better, with clear
depth cues (Technic models are dense), engineering overlays, and pixel-exact picking. The renderer
uses wgpu across Vulkan, Metal and DX12, and WebGPU later.

## 1. Frame structure

```
cull (CPU, per body + per part bounding sphere, or GPU compute when > 10k instances)
  → depth prepass (opaque)
  → opaque pass: instanced draws grouped by (mesh, LOD), colour from instance
  → edge pass: type-2 lines + conditional lines (optional; toggle; GPU-evaluated)
  → SSAO (half-res) for depth perception
  → transparent pass: weighted blended OIT (trans-clear parts, windows)
  → overlay pass: connectors, joint axes, rotation arrows, labels, gizmos, selection outline
  → egui pass
```

## 2. Instancing and the body model

- A **mesh registry** holds one GPU mesh per (part, LOD), stored in **mega-buffers** (one vertex
  buffer and one index buffer with sub-allocations). Draw calls use `draw_indexed_indirect` with a
  per-(mesh, LOD) command, so the whole scene takes a handful of multi-draw calls.
  - Where `multi_draw_indirect` is unavailable (some web backends), fall back to one indirect draw
    per mesh.
- **Instance data**, in a storage buffer: `part_offset_in_body (mat3x4)`, `body_id (u32)`,
  `color (u32)`, `flags (selected/ghost/highlight/hidden)`, `pick_id (u32)`.
- **Body transforms**, in a separate storage buffer, updated from the S10 snapshot each frame
  (≈ 1500 matrices). The vertex shader computes `world = body[body_id] × part_offset`. Animating a
  20k-part model therefore uploads about 100 KB per frame.
- Static ground merges (S02 §6) are used when the ground cluster has more than 2k parts.

## 3. Lines and conditional lines

- Edge lines are rendered as screen-space quads (consistent width), instanced per edge segment.
- **Conditional lines**: evaluate the LDraw control-point test in the vertex shader. Project both
  control points, and kill the segment if they lie on different sides of the line. This is cheap
  and exact.
- Lines can be toggled globally. During simulation they are off by default on large models, for
  speed.

## 4. LOD

- The LOD is chosen per instance from the projected bounding-sphere radius in pixels: LOD0 above 400
  px, LOD1 above 40 px, LOD2 above 6 px, otherwise an impostor or a skipped draw. Hysteresis
  prevents popping.
- The meshes come from S02 (the primitive-resolution swap, an idea Studio also uses) and load
  asynchronously.

## 5. Picking

- A GPU id buffer (`R32Uint`) written in the opaque pass. A one-pixel readback on click, in a 3×3
  neighbourhood for thin parts. It is asynchronous, with one frame of latency, which is acceptable.
- For snapping, the CPU-side BVH of part bounds plus the connector spatial index handles hover
  queries without GPU readback (S12 §5).

## 6. Overlays (engineering views)

| Overlay | Shows |
|---|---|
| Connectors | Glyphs by kind and gender: pin hole ring, axle-hole cross, axle, stud, ball. Unmatched connectors are dimmed. The author view shows ids |
| Joints | Revolute axis arrows, prismatic arrows, spherical dots, coloured by kind. Friction joints are hatched |
| Clusters | False-colour per rigid cluster (the "what moves together" view) |
| Drivetrain | Animated rotation-direction arrows on every rotating cluster, with rpm labels, and the gear ratio relative to a selected reference axle |
| Load heat-map | Mesh torque or joint reaction magnitude as a colour ramp (S06 §8) |
| Diagnostics | Red pulsing on jammed loops, free-DOF assemblies, interference pairs and chain errors |
| Balls | Trails and jam heat spots (S08 §6) |
| Ghost | Non-selected parts at 15% alpha, for working inside dense models |

The overlays draw from a shared `OverlayList` built by the editor and sim each frame, so they need
no extra scene traversal.

## 7. Look

- Physically based shading with a simple metal/roughness model per LDraw `MATERIAL`, plus a hemi +
  directional light rig. **No shadows in v1**: SSAO gives enough depth for building. A soft shadow
  for the ground plane is optional.
- Background gradient, ground grid with stud spacing, and an axis triad.

## As built (P1)

- **Culling and LOD on the CPU.** Each frame, every instance's world bounding sphere is tested
  against the frustum. The LOD is picked from its projected radius: High above 400 px, Normal above
  40 px, Low otherwise, and parts under 0.5 px are skipped.
- **Buckets and draws.** Instances are bucketed by (pass, mesh), sorted, and written into one
  instance vertex buffer. Each bucket is one `draw_indexed` with an instance range. This is not yet
  GPU-driven indirect drawing, and there is no body-transform buffer: the CPU writes final matrices.
  That is fine for viewing, but will be revisited for the simulation in P3S.
  - Measured CPU cost: 1.75 ms for 20k instances, 3.9 ms for 46k.
- **Passes.**
  - Opaque, split into counter-clockwise and clockwise-front pipelines (for mirrored instances).
  - Edges, then conditional lines (the visibility test runs in the vertex shader). Each gets its own
    instance buckets, so they draw only for parts at least 12 px (edges) or 40 px (conditional
    lines) in radius. Lines are pulled 0.04% towards the camera in reverse-Z depth.
  - Translucent: premultiplied alpha, no depth write, ordered only by bucket. **Order-independent
    transparency is not implemented yet.**
- **Depth and colour.** Reverse-Z with an infinite far plane and `Depth32Float`. The output target
  is non-sRGB, since egui shares it. The shader decodes the LDraw sRGB colours, lights in linear
  space (hemisphere light, a key light following the camera, fill, specular) and re-encodes.
- **Anti-aliasing.** MSAA, 4× by default (`RenderSettings::samples`; View › Anti-aliasing). The
  scene's colour and depth are multisampled and resolved into the output. Thumbnails stay at one
  sample, as they key out their background colour, and so does `--screenshot`.
- **Not built yet:** SSAO and shadows.
- **Picking.** An `R32Uint` id target with its own depth, drawn in a separate one-sample pass, as
  ids can't be resolved: the draw list's opaque faces and x-ray's hidden faces, with a single-pixel
  asynchronous readback (one frame of latency). The pass runs only in frames that read the ids:
  a pick, a view map, or an outline. In x-ray the outline is made from ids drawn without the
  see-through parts, so it shows through them, and the ids are drawn again when they are read.
- **X-ray.** With a selection, the selected parts draw solid and the rest as one layer of grey
  glass with faint lines: their depth goes down first, so only the nearest glass draws. With
  nothing selected the nearest glass is in each part's own colour, and every part's lines are
  drawn through it as well, much fainter than the nearest ones.
- **Testing.** An offscreen test checks colour and pick results on a real GPU, and is skipped when
  no adapter is available. `kinebrick-studio --screenshot` renders headless for visual checks.

## 8. API

```rust
pub struct Renderer { /* device, queue, pipelines, registries */ }
impl Renderer {
    pub fn new(ctx: &GpuContext, cfg: RenderConfig) -> Self;
    pub fn sync_scene(&mut self, scene: &SceneDesc);           // parts→bodies mapping, meshes (on topology change)
    pub fn update(&mut self, snap: &Snapshot, overlays: &OverlayList);
    pub fn render(&mut self, target: &wgpu::TextureView, cam: &Camera, egui: &EguiPaint);
    pub fn pick(&mut self, px: UVec2) -> PickFuture;
    pub fn capture(&mut self, size: UVec2) -> ImageFuture;     // screenshots / video frames (S14)
}
```

## Performance budget (reference GPU: GTX 1660 / Apple M1)

| Scene | Target |
|---|---|
| 20k parts LOD1, lines off | ≥ 60 fps at 1440p |
| 20k parts, lines on | ≥ 45 fps |
| Body update per frame | < 0.3 ms CPU |
| First frame after open (5k parts) | < 2 s, including the async mesh load with placeholders |

## Tests

- Headless wgpu rendering of fixed scenes, compared against reference images with a tolerance
  (per-platform references).
- A stress scene generator (`xtask gen-stress --parts 20000`) plus a frame-time benchmark in CI on
  available runners. Software rendering is tracked only for regressions.
