# 02 — Roadmap

There are two tracks from day one (decision D2), and they share the connectivity graph:

- **Editor track (E)**: build and edit models.
- **Simulator track (S)**: make them move.

Each phase is sized as one implementation brief (roughly 2–4 weeks of focused work) and ends with a
**demo** plus **acceptance tests** that must pass in CI, and with the **user docs** up to date.

**User docs are part of done.** A change that adds or changes something users see (a tool, a
pane, a key, a menu entry, a setting, how a feature behaves) is not finished until the in-app help
says so. The same check is made before every release (a `v*` tag). That means:
- its manual page in `data/help/help.ron`: added or rewritten, with `summary`, `needs`, `keys`
  and `related` still true;
- its controls carry the topic (`.help("id")`, `crate::help::HelpExt`), so hover and F1 find it;
- its clip recorded again if what it shows changed (`--record-clips <id>`), or a recipe added
  in `data/help/clips.ron` for a new feature worth showing;
- the README and the plan or spec it came from, where they describe it.

Before a release, read the manual's pages against the app, and record every clip again
(`--record-clips all`) so none shows an old UI.

**Releases have plain version numbers**: `v0.2.0`, `v0.3.0`, `v0.2.1` for a fix. There are no more
`-beta` tags or pre-releases, as a 0.x number already says things can change, and each release is
the Latest one. Before tagging, set `version` in the root `Cargo.toml` to match the tag. The next
release is `v0.3.0`: there was no plain `v0.2.0`, only `v0.2.0-beta.1`.

**Release notes** are `docs/releases/<tag>.md`, committed before tagging. Pushing the tag
starts the release workflow, which publishes that file as the release's text, so keep its `## Downloads`
section; without the file the release says only what to download.

```
P0 Foundations ─► P1 Viewer ─► P2 Part data + connectivity ─┬─► P3E Editor core ──► P5E Editor Technic tools ─┐
                                                             └─► P3S Drivetrain kin. ─► P4S Linkages ─────────┤
                                                                                                             ▼
                                                     P6 Dynamics + motors + electrics ─► P7 GBC physics ─► P8 Flex ─► P9 Scale + polish ─► v1.0
```

P3E and P3S can run in parallel. P5E can overlap P4S.

---

## P0 — Foundations *(built 2026-10-24)*

- Cargo workspace, lints (`clippy::pedantic` subset), rustfmt, CI on Windows/macOS/Linux, plus a
  `wasm32` check for the core crates.
- `kb_math` types and unit conversions ([01-architecture.md](01-architecture.md) §Units).
- `kb_ldraw` parser and library index (S01), including finding the existing install at
  `C:\Program Files (x86)\LDraw` and an option to download `complete.zip` from ldraw.org.
- `xtask` skeleton: `cargo xtask validate-data`, `cargo xtask bench`.

**Acceptance:** the whole official library parses with 0 hard errors. The index builds in under 3 s
cold and under 100 ms warm.

## P1 — Viewer *(built 2026-10-24; see perf-log)*

- `kb_mesh` baking with BFC, smooth normals, LOD and edges (S02 §1–§4).
- `kb_render` instanced renderer, orbit/pan/zoom camera, picking (S11 §1–§5).
- `kb_app` shell: open `.ldr`/`.mpd`, a part list, and frame stats.

**Demo:** open a 5k-part Technic model and orbit it smoothly.
**Acceptance:** loads in under 2 s warm. 20k-part stress model at 60 fps or better on the reference
GPU (GTX 1660 / M1 class).

## P2 — Part data + connectivity *(built 2026-10-24; metadata authoring UI still to do)*

- `kb_partdata` schema, loader, inheritance through the type-1 tree, validator and hot-reload (S03).
- Authored metadata for the **core Technic set**: about 40 primitives, plus the top 300 Technic
  parts by usage (beams, liftarms, pins, axles, bushes, connectors, all gears, turntables,
  differentials, motors, battery boxes, hubs).
- `kb_connect`: connector instancing, matching, joint inference, rigid clusters, gear mesh
  detection (S04).
- Debug overlays: connector glyphs, joint axes, cluster colouring (S11 §6).
- **Metadata authoring mode** in the app (S03 §7).

**Acceptance:** golden connectivity snapshots for `tests/models/conn/*.ldr` (insta). On the
benchmark models, at least 98% of connections are detected with no false rigid merges.

## P3E — Editor core

- Document model, commands/undo/redo, selection, transform gizmo, copy/paste, submodels (S12 §1–§4).
- Part bin with search and Technic categories (S12 §6).
- Connection-first snapping (S12 §5).
- Save as LDraw + `!KINEBRICK` metas, lossless round-trip (S13).

**Demo:** build a 3-axle gearbox from scratch in under 2 minutes using only the keyboard and mouse.

## P3S — Drivetrain kinematics *(built 2026-10-24)*

- Mechanism build: bodies, spanning tree, revolute/prismatic/rigid joints, gear, chain and
  differential couplings (S05 §1–§5).
- An **ideal driver** ("turn this axle at N rpm") as a debug driver. Real motors arrive in P6.
- DOF analysis and diagnostics: free, driven, jammed, redundant (S05 §6).
- Rotation playback in the viewer, plus RPM and ratio overlays.

**Benchmarks:** spur gearbox, worm drive, differential, turntable, clutch gear (kinematic: no slip).

## P4S — Linkages *(loop closure and crank-sliders built 2026-10-24; see S05 "As built (P4S)")*

- Loop-closure solving (Newton projection), spherical joints, U-joints, cylindrical joints (S05 §7).
  Built: revolute, slide and cylindrical loop joints; U-joints (as couplings); binding detection
  with the conflicting constraints named. Built since: one-piece assemblies split for simulation
  and exact Cardan U-joints (T1, T2); joint limits with automatic slide travel, `JointLimit` data
  and `!KINEBRICK LIMIT` overrides (T3); the interference check (`kb_collide`, sweep and live
  modes, T6); the placement check and snap (T9: finds parts placed 0.5–3 LDU off a connection,
  previews the move and writes the changed lines back, every other byte kept). Still to do: see
  [P4S part 2](plans/p4s-part2.md)
  (one-piece assemblies, exact U-joints, joint limits, part-data slides, ball joints,
  interference, optional slots).
- Joint limits from metadata.
- Interference check while animating (S08 §8, offline mode).
- Built 2026-10-25: swing-arm gears (one-way drives and reversers, exact while engaged), and the
  *gear mesh on moving axes* diagnostic (S05 *As built: swing gears*,
  [plan](plans/swing-gears.md)).
- Built 2026-11-06: gears pressed into mesh (`kb_mech::press`): spur gears modelled up to 40 LDU
  apart on bodies that can move together get a one-sided limit at the mesh distance and their
  Willis row while touching (a tensioner arm, a gear dropped in by its weight). Example: *Gear
  tensioner*.

**Benchmarks:** crank-slider, Technic piston engine (V-twin + inline 4), 4-bar, Klann/Jansen-style
walker leg, double U-joint shaft. Passing so far: 4-bar and crank-slider (closed form, unit tests)
and Akiyuki's Hockey Stick Lift (the corrected copy with the motor connected).

## P5E — Technic editor tools

- Tab-cycle pivots through connectors, slide stepping along axles, Pythagorean rotation steps
  (`asin 0.8`), a triangle helper for closing linkages, "select attached assembly", "select
  rotating train", templates (gear pairs, differentials, motor+battery+switch) (S12 §7).
- "Make it move" pose editing: drag a gear or crank in the editor and the mechanism follows through
  the kinematic solver, so edits land on valid poses.

## P6 — Dynamics, motors, electrics *(built 2026-10-27, partly; see [plan](plans/p6-dynamics.md) §6)*

Built: motor-coordinate dynamics on the kinematic solver (`kb_mech::dynamics`: inertia, gravity,
mesh losses, worm self-locking, joint drag, shock springs, ball loads), the DC fit of every
catalogue motor, power units (`data/power.ron`) and `kb_electric` (PF steps, Powered Up percent
with cut-outs, 9V dial, SPIKE/EV3 speed regulation, `!KINEBRICK POWER` lines), *Real motors* in
Simulate and ball runs with a controls panel and motor labels, `--dynamics` and
`cargo xtask test-pass --dynamics`. Both benchmarks pass (1:25 stall within ±3%; fighting motors
at stall current within 1–2%). Not built: S06's full generalized-coordinate solver (a second
engine, plan P6.10), free-body dynamics (P6.9), clutch slip (P6.11), the schematic wiring panel
and cables as wires, battery drain, verified part masses.


- Generalized-coordinate dynamics with inertia, gravity, mesh/bushing friction and worm self-locking
  (S06).
- Motor catalogue, DC motor model, batteries, controllers (PF IR + switch, PUp hubs, 9V
  controllers, Spike/EV3 speed regulation), wiring UI and a live controls panel (S07).
- Telemetry: rpm, torque, current, battery voltage, efficiency, stall warnings.

**Benchmarks:** a PF M motor lifting a weight through a 1:25 reduction must stall at the predicted
load (±10% of the analytical value). Two motors fighting through gears stall and draw current
correctly.

## P7 — GBC physics

- Rapier world, ball part, colliders from LOD meshes, kinematic coupling, contact loads fed back
  into S06 (S08).
- Ball source/sink, throughput and jam metrics, the GBC standard interface helper (S08 §6).

**Benchmarks:** ball pump (piston pushes balls up a tube), stair/step lifter, Archimedes screw,
plus a 3-module loop for 10 simulated minutes without balls escaping or tunnelling.

## P8 — Flexible parts

- Path editing (control points, wrap circles), chains and treads coupled to sprockets, a chain
  lifter with ball cups, rubber bands with slip, strings with winches, hoses/cables as XPBD rods,
  springs and shock absorbers (S09).
- Generated LDraw fallback geometry in the file.
- Built 2026-11-06: bands and chains round the parts of one submodel go into that submodel (every
  copy gets them), and twisted bands between two pulleys that aren't parallel (a quarter-turn
  drive, as in 8094), coupled about each pulley's own axle.

**Benchmarks:** chain lifter module, rubber-band drive that slips when overloaded, a winch lifting a
load, a shock-absorber suspension bounce.

## P9 — Scale + polish → v1.0

- 20k parts + 500 balls at 60 fps / 240 Hz (S10 §Performance), LOD and culling tuning.
- Studio `.io` import (S13), recording to video/GIF, glTF export.
- Metadata coverage drive: top 1000 Technic parts, with a coverage report in the app.
- Docs, installer/packaging, first community release.

---

## Benchmarks

The models live in `tests/models/bench/`. They are authored by us, CC BY 4.0, and each has a
`.expect.ron` with numeric expectations (ratios, rpm at a given load, throughput, positions at
t = 1 s).

| Id | Mechanism | Checks |
|---|---|---|
| `gbc_ball_pump` | Crankshaft-driven piston pushing balls up a vertical tube | balls/min within ±10% of expected, motor current, no escapes over 10 min |
| `gbc_stair_lifter` | Offset step plates (the classic "stairs" module) | phase relationships, throughput |
| `gbc_chain_lifter` | Chain/tread loop with ball cups | chain link count valid, cup pickup/drop, motor load from balls |
| `gbc_archimedes` | Screw lifter made from helical parts | balls advance one pitch per revolution |
| `gbc_loop_3` | Three modules plus standard bins | 10 min stable, total throughput, determinism hash |
| `link_crank_slider` | Crank + rod + slider | slider position vs analytic formula, error < 0.01 LDU |
| `link_piston_v2` / `link_piston_i4` | Technic engine blocks | piston phases |
| `link_4bar` | Grashof crank-rocker | rocker angle vs analytic |
| `link_walker` | Jansen-style leg | foot path matches the reference curve |
| `link_ujoint` | Double U-joint at an angle | constant-velocity output when phased correctly, fluctuation when not |
