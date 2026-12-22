# 01 — Architecture

## Workspace layout

```
kinebrick-studio/
├─ Cargo.toml                 # [workspace], shared lints, profile settings
├─ crates/
│  ├─ kb_math/                # glam re-exports, Frame/Pose types, fixed-point LDU, units, orbit camera
│  ├─ kb_ldraw/               # S01  parser, library index, colours, MPD, meta passthrough
│  ├─ kb_mesh/                # S02  flatten/bake parts, normals, LOD, collision proxies, caches
│  ├─ kb_partdata/            # S03  metadata schema, loader, inheritance resolution, validator
│  ├─ kb_connect/             # S04  connector instances, spatial index, matching, joints, clusters, gear meshes
│  ├─ kb_collide/             # mesh-vs-mesh contact for the solver (parry)
│  ├─ kb_mech/                # S05/S06 mechanism build, DOF analysis, kinematics, dynamics
│  ├─ kb_electric/            # S07  motors, batteries, controllers, wiring, controls
│  ├─ kb_physics/             # S08  Rapier world, colliders, balls, sources/sinks, coupling
│  ├─ kb_editor/              # S12  line commands on the LDraw documents, one undo stack, snapping, palette index (no UI)
│  ├─ kb_sim/                 # the engine: a Model (documents, scene, connectivity, mechanism) and what runs on it
│  ├─ kb_engine/              # the engine's facade for other front ends (a game): load, edit, step, poses
│  ├─ kb_render/              # S11  wgpu renderer, instancing, picking, overlays (Studio's)
│  ├─ kb_console/             # Windows console attach for the release binary
│  └─ kb_app/                 # S14  Kinebrick Studio: winit + egui shell, panels, settings, drawing the Model
├─ data/
│  ├─ parts/                  # our per-part metadata (RON), keyed by LDraw filename
│  ├─ p/                      # metadata for LDraw primitives (connhole, axlehole, stud, ...)
│  ├─ motors.ron              # motor catalogue (S07)
│  ├─ power.ron               # batteries, hubs, receivers, remotes (S07)
│  ├─ flex.ron                # chain/tread/band/string/hose families (S09)
│  └─ materials.ron           # ABS/rubber/etc. friction, restitution, density
├─ tests/models/              # benchmark and regression models (authored by us, CC BY 4.0)
├─ xtask/                     # cargo xtask: data validation, benches, model regression, packaging
└─ docs/
```

**Dependency direction** (each crate may only depend on crates above it):

```
kb_math
  └─ kb_ldraw
       ├─ kb_mesh ── kb_render (wgpu; reads meshes and instance transforms only)
       └─ kb_partdata
            └─ kb_connect
                 ├─ kb_mech (+ kb_collide) ── kb_electric
                 ├─ kb_physics
                 └─ kb_editor (the document model: S12 §1, amended)
                      └─ kb_sim (the engine's Model and runs)
                           ├─ kb_engine (the facade a game uses)
                           │    └─ (the game repo, kinebrick-puzzle: kb_godot, a Godot 4 GDExtension)
                           └─ kb_app (Studio)
```

Rules:

- Everything except `kb_render` and `kb_app` is **headless**: no GPU and no window. The engine
  (`kb_math` … `kb_sim`, `kb_engine`) is usable from tests, the CLI, Studio and other front ends
  (a game, a wasm viewer). See [plans/engine-split.md](plans/engine-split.md).
- `kb_sim::model::Model` is the engine's state. `kb_engine::World` wraps one for a game: synchronous
  edits with undo, fixed 1/240 s steps, balls, meshes and poses. Studio is a power tool and uses
  `kb_sim` and the inner crates directly; its `ModelView` holds a `Model` and adds only what
  drawing needs (renderer slots, colours, flags, selection, the tools in progress).
- The engine (`kb_math` … `kb_engine`) must compile for `wasm32-unknown-unknown`, which CI checks for
  every engine crate. It compiles, but threads and file access are not gated yet: a browser build
  would first put them behind features (engine-split D11). Threading uses `rayon` and falls back
  to a single thread.
- No crate depends on `kb_app`. UI state never leaks into the model.

## Key third-party crates

| Need | Crate | Why |
|---|---|---|
| Math | `glam` (f32 render, f64 solver via `DVec3/DMat3`) | Fast, SIMD, wasm-friendly |
| Sparse linear algebra | `faer` | Pure-Rust sparse LU/Cholesky/QR, fast |
| Physics | `rapier3d` (+ `parry3d`) | Pure Rust, deterministic feature, trimesh + CCD, VHACD in parry |
| GPU | `wgpu` | Vulkan/Metal/DX12/WebGPU |
| Window/input | `winit` | Cross-platform |
| UI | `egui` + `egui-wgpu` + `egui-winit` (no eframe; we own the loop) | Immediate mode, fast to iterate, sits inside our render loop |
| Serialization | `serde` + `ron` (authored data), `rkyv` (caches, zero-copy mmap) | Readable data, instant cache loads |
| Parallelism | `rayon` | Data-parallel loading, baking, per-island solving |
| Errors/log | `thiserror`, `anyhow` (app only), `tracing` | |
| Profiling | `puffin` (+ `puffin_egui`), optional `tracy` | In-app frame profiler |
| File watch | `notify` | Hot-reload of `data/` while authoring metadata |
| Zip | `zip` | `.io` import, library download |
| Testing | `insta` (snapshots), `proptest`, `criterion` | |

Versions are pinned in the workspace `Cargo.toml` at phase P0 to the latest stable releases.

## Units and coordinate systems

| Domain | Unit | Notes |
|---|---|---|
| LDraw/model | **LDU**, right-handed, **−Y up** (LDraw convention) | 1 stud = 20 LDU = 8 mm, 1 LDU = 0.4 mm, plate = 8 LDU, brick = 24 LDU |
| Connector math | **Fixed-point 1/100 LDU (`i64`)** for positions in matching/snapping, `f64` for directions | No drift, exact hashing (idea from LDCad) |
| Mechanism solver | **SI**: metres, kg, s, N, N·m, rad, f64 | Converted at the `kb_mech` boundary |
| Rapier | **SI**, f32, **+Y up** | `kb_physics` owns the LDraw→Rapier transform (flip Y, scale 0.0004) |
| Electrics | V, A, Ω, W, f64 | |
| UI display | User choice: rpm/rad·s⁻¹, N·cm/N·m, studs/mm/LDU | |

`kb_math` defines `Ldu(f64)`, `Fx100(i64)`, `Pose { rot: DQuat, pos: DVec3 }`, `Frame` (a pose
with a semantic axis) and conversion helpers. Raw `f32` positions never cross crate boundaries.

## Core data flow

```
 LDraw library ──S01──► PartIndex + parsed Part ASTs ──S02──► baked meshes (render + collision), cached
        │                                    │
        │                         S03 metadata overlay (data/) resolved through the type-1 tree
        ▼                                    ▼
   Document (S12) ── part instances (id, part, colour, pose) ──S04──► ConnectorInstances
        │                                                       │ spatial match
        │                                                       ▼
        │                                         ConnectivityGraph: joints + clusters + gear meshes
        │                                                       │
        │                                    S05 build Mechanism (bodies, tree, couplings, drivers)
        │                                                       │
        ▼                                                       ▼
  !KINEBRICK intent (ground, wiring, controls, flex points) ──► S10 Sim: per step
                                                          S07 electrics → motor torques
                                                          S06 dynamics → joint accelerations/velocities
                                                          S05 position projection (loop closure, phase)
                                                          S09 flex XPBD
                                                          S08 Rapier (balls ↔ kinematic bodies)
                                                          contact wrenches → S06 next step
                                                                      │
                                                         Snapshot (body poses, flex geometry, balls, telemetry)
                                                                      │
                                                          S11 Renderer + S14 overlays/telemetry
```

## Threads

| Thread | Work | Talks via |
|---|---|---|
| **Main/UI** | winit events, egui, editor tools, document mutations, render submission | owns `Document` |
| **Sim** | fixed-step loop at 240 Hz (configurable), real time or faster/slower | receives `SimCommand` (play/pause/control input/edit invalidation) over a channel; publishes `Snapshot` through a **triple buffer** (latest wins, no locks on the render path) |
| **Worker pool** (rayon) | library indexing, part parse/bake, collider building, connectivity rebuild, per-island solves | futures/handles polled by the UI |
| **IO** | downloads, file watching | channels |

Editing **while** simulating: a document edit sends `Invalidate { parts }` to the sim. The sim
rebuilds only the affected connectivity and mechanism islands (S10 §Incremental) and keeps running
the rest.

## Caching

- `cache/<library-hash>/index.rkyv`: the part index (name → path, description, category, keywords),
  validated by directory mtimes and a sizes hash.
- `cache/<library-hash>/mesh/<part>.rkyv`: baked meshes (LOD0/LOD1, edges), memory-mapped.
- `cache/<library-hash>/coll/<part>.rkyv`: collision proxies (S02).
- `cache/<library-hash>/conn/<part>.rkyv`: resolved connector + mechanical feature lists for the
  part (S03), invalidated by a `data/` hash.

All caches are rebuildable and safe to delete. A cache is keyed by (library version hash, our data
hash, cache schema version).

## Error philosophy

- Parsing is **lenient**. Unknown lines and metas are kept verbatim and round-tripped. A missing
  subfile becomes a placeholder box with a warning and never fails the whole load.
- The simulation never panics on bad mechanics. It reports *diagnostics* (jammed loop, free DOF
  without driver, unsupported mesh geometry, over-length chain) attached to parts, which the UI
  shows.
