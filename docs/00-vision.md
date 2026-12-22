# 00 — Vision and decisions

## The pitch

Existing LDraw editors are excellent at **placing** parts and poor at **motion**:

- LDCad snaps parts, but it forgets the connections afterwards. Every gear ratio in an animation is
  hand-written Lua (`-angle*24/8`).
- BrickLink Studio has hinge and flex tools but no drivetrain.

Kinebrick Studio treats a model as a **machine**. Every connection becomes a joint and every gear mesh
becomes a constraint. Every motor is a real DC motor with a speed-vs-load curve, powered by a real
battery box through a real controller. A GBC module can be built, driven and tested for throughput
before a single brick is bought.

## Goals

1. **Build** Technic and GBC models with connection-first, Technic-aware snapping (pin to hole,
   axle to axle hole, gear to gear).
2. **Automatic mechanics.** No scripting. Parts are connected, so they move together. Gears mesh, so
   they turn at the right ratio and in the right direction. A linkage closes a loop, so it is solved.
   Jams and over-constraints are detected and shown.
3. **Real motors.** Speed-vs-load curves, stall, current draw, battery sag, PWM speed steps, servo
   and speed-regulated motors. Families: Power Functions, Powered Up/Control+, Spike/EV3/NXT,
   9V/4.5V/12V.
4. **GBC physics.** Balls are real rigid bodies that are lifted, pushed, rolled and dumped, and they
   load the motors back. Ball sources and sinks measure throughput.
5. **Flexible parts**, all simulated: chains, treads, rubber bands, strings, hoses, cables, and
   springs/shock absorbers.
6. **Fast.** Benchmark scale: 20k parts and 500 balls at 60 fps rendering, a 240 Hz simulation and
   under 2 s to load a 5k-part model with a warm cache, on a mid-range GPU.
7. **Interop.** Files are plain LDraw (`.ldr`/`.mpd`) that open unchanged in LDCad, Studio and
   LDView. Studio `.io` files can be imported.

## Non-goals (for now)

- Programmable hubs: Powered Up/Spike scripting and sensors such as colour, distance and rotation.
  The electric model leaves room for them (S07 §8).
- Pneumatics: pumps, cylinders and switches. These are later and would plug in as a fluid domain
  next to the electric domain.
- Building instructions, step editing beyond "steps exist in the file", rendering for print, price
  lookups.
- Part *authoring* (new LDraw geometry). We author **metadata** about parts, never their meshes.
- Structural stress or breakage. A Technic frame is a rigid body.

## Settled decisions (from the design interview, 2026-10-24)

| # | Decision | Choice | Notes |
|---|---|---|---|
| D1 | Name | **Kinebrick Studio** (renamed from GBC Workshop before any release) | Rust crates `kb_*`, LDraw meta prefix `0 !KINEBRICK`, env vars `KB_*`, generated parts `kb-*.dat`. No old-name compatibility |
| D2 | v1 scope | **Editor and simulator from day one** | Two tracks in the roadmap that share the connectivity graph |
| D3 | Simulation fidelity | **Hybrid** | Our own reduced-coordinate mechanism solver for drivetrains and linkages. Rapier for balls and contacts. Our own XPBD for flex parts |
| D4 | Motor realism | **Real speed-vs-load from v1** | DC motor model with internal gearbox, efficiency and current limits |
| D5 | Motor families | **All four**: PF, PUp/Control+, Spike/EV3/NXT, 9V/4.5V/12V | Data-driven catalogue (S07) |
| D6 | Load model | **Inertia + friction + physics loads** | Mesh efficiency, bushing friction, friction pins, worm self-locking, contact loads from Rapier fed back |
| D7 | Electrics | **Power + simple controls** | Batteries, hubs, ports, cables, voltage, PWM. Remotes, dials and switches usable live. No programmable hubs |
| D8 | Platforms | **Windows, macOS and Linux desktop** | No Windows-only deps. Keep `wasm32` compiling for core crates so a web viewer stays possible |
| D9 | Language / stack | **Pure Rust: wgpu + egui, own core** | No game engine |
| D10 | Connectivity data | **Auto-detect + our own metadata files** | Inferred from LDraw primitives, plus authored data for gears, motors and special parts |
| D11 | File format | **LDraw + `0 !KINEBRICK` meta lines** | Generated fallback geometry for flex parts |
| D12 | Flex parts | **All flex in v1** | Chains, treads, bands, strings, hoses, cables, springs |
| D13 | Physics engine | **Rapier + own XPBD** | Rapier `enhanced-determinism` |
| D14 | License | **MIT OR Apache-2.0** code, CC BY 4.0 data | LDraw library downloaded on first run, or an existing install is used |
| D15 | Who builds | **Claude builds it; the user steers and tests** | Specs are written so each phase is a self-contained implementation brief |
| D16 | Audience | **Author first, community second** | Power-user and keyboard-driven features before onboarding polish |
| D17 | Editing UX | **Connection-first snapping** | Grid as fallback; Tab cycles candidates and pivots |
| D18 | Perf target | **GBC loop scale** | See goal 6 |
| D19 | Benchmarks | **Classic GBC modules + linkages** | See [02-roadmap.md](02-roadmap.md) §Benchmarks |

## Principles

- **No code from LDCad or Studio.** We studied their shipped data files and manuals for ideas only
  ([research/](research/)). Our own metadata is authored from scratch, from LDraw geometry and
  measurements.
- **LDCad's shadow library is our main connector source; our hand fixes sit on top** (changed
  2026-10-26; it used to be a fallback only for parts we gave no connectors). A copy lives in
  `data/ldcad-shadow`, pinned to a commit and refreshed by hand before a release
  (`cargo xtask update-shadow`). It keeps its own licence, CC BY-SA 4.0, separate from our CC BY
  4.0 data. Order: a part whose `data/parts` file sets its connectors uses ours, plus LDCad's that
  ours neither covers nor overlaps on the same line; otherwise a part LDCad has a file for uses
  LDCad's; the rest use our primitives. Features LDCad has no notion of
  (gear teeth, motors, pulleys, flex) are always ours. Hand fixes that LDCad lacks are offered
  back (`cargo xtask shadow-giveback`, or the part editor's export button).
- **LDraw stays the source of truth for geometry.** Our metadata is an overlay keyed by LDraw file
  name, mostly attached to primitives, so it is inherited automatically (an idea we liked from
  LDCad).
- **Derived, never stored, where possible.** Joints, rigid clusters and gear meshes are recomputed
  from part poses and metadata and cached. The file stores only intent: which part is ground, the
  motor wiring, control settings, flex control points, and joint overrides.
- **Deterministic simulation.** Fixed timestep, stable ordering, and record/replay that reproduces
  bit-for-bit on one machine.
- **Explain the machine.** Every derived fact can be inspected: why two parts are rigid, why a train
  is jammed, what ratio and torque each axle has.

## Lessons from prior art (including the author's own projects)

- `gears_auto_animation` (a Blender addon) detected meshing by **bounding-box overlap** and
  propagated drivers **recursively** from a name-suffix teeth lookup. It is fragile. Bounding boxes
  overlap for gears that don't mesh, and a recursive walk can't express loops, conflicts or
  differentials. Kinebrick Studio uses axis and pitch-circle geometry plus a global constraint solve
  instead (S04, S05).
- LDCad: connectivity as a primitive-level overlay plus profile-based cylinder connectors is a good
  idea. Not persisting a joint graph, and having no gear data, is the gap we fill
  ([research/ldcad.md](research/ldcad.md)).
- BrickLink Studio builds and renders models but doesn't move them.
  - The hinge tool is a one-off rotation, flex parts keep the shape they were given, and nothing
    propagates motion through gears or motors.
  - Good ideas worth borrowing:
    - layered libraries with a prebuilt index;
    - a part-origin migration table;
    - "detached sections" and stability checks;
    - "find compatible";
    - linked submodels;
    - LOD by swapping primitive resolution.
