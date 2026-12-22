# S02 — Mesh baking and collision proxies (`kb_mesh`)

## Purpose

Turn LDraw parts (trees of type-1 references with tris, quads and lines) into GPU-ready meshes
and physics-ready collision shapes. These are cached on disk and shared by every instance of a part.

## 1. Flattening

- Walk the part's reference tree, accumulating transforms. Resolve colour 16 and 24 relative to the
  parent. Faces keep `ColorCode` or "inherit".
- **BFC** (back-face culling): track `CERTIFY CCW/CW`, `INVERTNEXT` and the matrix determinant
  sign. Produce consistent CCW winding. Faces from uncertified files are flagged `two_sided`.
- Output **per-part mesh** (one per part, colour-agnostic):
  - `positions: Vec<[f32;3]>` (LDU), `normals: Vec<[f32;3]>`
  - `indices: Vec<u32>` grouped into **colour slots**: `Inherit` (filled by the instance colour)
    and `Fixed(ColorCode)` (printed/multi-colour parts).
  - `edges: Vec<[u32;2]>` from type-2 lines, and `cond_edges` from type-5 lines (the two control
    points packed), for GPU conditional-line evaluation (S11 §3).
  - `bounds: Aabb`, `sphere: (center, r)`.

## 2. Normals and smoothing

- Weld vertices by quantized position (1/1000 LDU grid).
- Smooth normals with crease detection: an edge is **hard** if a type-2 line lies on it, or if
  the dihedral angle is above 60° (configurable). Use angle-weighted vertex normals per smoothing
  group. Type-5 lines are treated as soft.
- T-junction fixing is optional (LDraw has many). Do a cheap pass: snap vertices onto edges within
  1e-3 LDU, but only for LOD0.

## 3. LOD

| LOD | Source | Use |
|---|---|---|
| LOD0 | Hi-res primitives (`p/48/` where referenced), full studs, logos on studs (optional setting) | Close-up |
| LOD1 | Normal primitives, studs without logos | Default |
| LOD2 | `p/8/` low-res primitives, studs as 8-sided cylinders, internal geometry dropped (faces whose normals point into a closed hull: optional heuristic) | Far away, and the base for collision |
| Impostor | Bounding box or convex hull | Very far, or while dragging huge selections |

Pick the LOD from the projected sphere size (S11 §4).

## 4. Cache

- `rkyv` archive per part per LOD at `cache/<lib-hash>/mesh/`. The archive holds positions as
  `f32`, normals packed (oct-encoded `u16x2`), and `u32` indices (`u16` when possible).
- Bake jobs run on rayon. The renderer shows a bounding-box placeholder until the bake is ready.
- Invalidation: the library hash plus a bake-settings hash.

### As built (P1)

- **BFC.** Each file's winding is local to that file. The effective winding is that file's
  winding, XOR the accumulated `INVERTNEXT` flags, XOR whether the accumulated matrix mirrors.
  Faces in uncertified files (or under `NOCLIP`) are emitted twice, once with each winding.
- **Colours.** Each vertex has `INHERIT_MAIN` / `INHERIT_EDGE` flags, or a fixed sRGB RGBA.
  `24` inside a fixed-colour reference resolves to that colour's edge colour.
- **Smoothing.** Positions are welded at 1/1000 LDU. Faces that share an edge are joined into a
  smoothing group unless the edge carries a type-2 line or the faces meet at more than 60°. Normals
  are angle-weighted per group. The implementation uses FxHash and a compressed adjacency list
  (about 0.5 µs per triangle on one thread).
- **LOD.** Primitives are swapped for their `48/` or `8/` variants when they exist. Low LOD drops
  conditional lines. Impostors are not implemented yet.
- **Cache.** One file per part per LOD, at `<cache>/mesh/<library key>/<settings tag>/<part>.bin`.
  It is written with postcard, with the vertex arrays as raw bytes, and saved atomically
  (write-then-rename).
- **Not built in P1:** T-junction fixing, the static merge in §6, collision proxies and mass
  properties (§5, which land with P6/P7).
- `flatten_scene` expands submodels (MPD-embedded files, local files, library models) into part
  instances. Files that contain geometry themselves become their own meshes.

## 5. Collision proxies (for S08)

Each part gets up to three proxy kinds. They are built lazily and cached at `cache/<lib-hash>/coll/`:

| Proxy | Built from | Used for |
|---|---|---|
| `TriMesh` | LOD2 mesh, simplified (QEM decimation to ≤ 2k tris/part, keeping features ≥ 1 LDU) | Static frame and **kinematic** drivetrain bodies colliding with balls (sphere-vs-trimesh is robust in Rapier) |
| `ConvexDecomp` | Parry VHACD on LOD2, ≤ 16 hulls, ≤ 64 verts each | Dynamic non-ball parts: loose parts, flex links if needed |
| `Analytic` | From S03 metadata `collision` overrides (box, cylinder, capsule, sphere) | Balls (an exact sphere), simple parts where the author knows better, axles (capsule chain) |

Precedence: an `Analytic` override from metadata, then `ConvexDecomp`/`TriMesh` depending on the
body's role.

**Mass properties** per part, used by S06:

- If metadata provides `mass_g`, use it, and scale the inertia tensor computed from the closed LOD2
  mesh to match.
- Otherwise use mesh volume × ABS density (1.05 g/cm³) × a shell factor (default 0.35, since LEGO
  parts are hollow), with an inertia tensor from the same mesh. For non-closed meshes, fall back to
  the convex hull.
- Rubber, metal and other materials come from the S03 `material` field (`data/materials.ron`).

## 6. Instance-level baking (merged static batches)

For a frame that never moves (the ground cluster), optionally merge all its instances into **one
static mesh per material**, built in a worker. This reduces draw calls for 10k+-part bases. The
merge is rebuilt in a background job when the cluster changes.

## API

```rust
pub fn bake(lib: &Library, part: &PartName, lod: Lod, s: &BakeSettings) -> Result<Arc<PartMesh>>;
pub fn proxy(lib: &Library, part: &PartName, kind: ProxyKind) -> Result<Arc<CollisionProxy>>;
pub fn mass_props(lib: &Library, meta: &ResolvedPartData, part: &PartName) -> MassProps; // SI
pub struct MeshStore { /* async, cached, Arc-shared */ }
```

## Performance budget

| Op | Budget |
|---|---|
| Bake an average Technic part LOD1 | < 2 ms |
| Warm load (mmap) | < 50 µs per part |
| TriMesh proxy build | < 20 ms per part |
| VHACD build | < 500 ms per part (background, cached forever) |

## Tests

- Watertightness and winding checks on 50 sample parts (snapshot of a mesh stats table).
- A visual regression of rendered turntables (S11 harness) for normals and creases.
- Mass sanity: the 2x4 brick mass estimate is within ±30% of the real 2.3 g, and the 1x15 Technic
  beam is within ±30%.
