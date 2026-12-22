# S08 — Physics world: balls and contact (`kb_physics`)

## Purpose

This is the free-moving world (decision D3, the hybrid model): **GBC balls** and loose parts as
real rigid bodies in Rapier, colliding with the frame and the moving drivetrain. Contact loads are
fed back to the mechanism (S06 §6).

## 1. World setup

- `rapier3d`, f32, with the `enhanced-determinism` and `simd-stable` features chosen via cargo
  features. SI units with +Y up. The transform from LDraw coordinates is owned here.
- Timestep: the same as the sim (1/240 s), with Rapier `num_solver_iterations` = 4 and additional
  friction iterations = 4.
- **CCD** on balls (fast drops). Balls are about 14 mm across against walls 1.6–8 mm thick.
- Gravity −9.81 m/s². The air drag on balls is a tiny linear damping (0.01), tunable.

## 2. Bodies and colliders

| Mechanism role | Rapier body | Collider |
|---|---|---|
| Ground cluster | `Fixed` | One compound of TriMesh proxies (S02 §5), split into spatial chunks (≈ 30×30 studs) for broadphase efficiency |
| Moving cluster (drivetrain, linkages) | `KinematicPositionBased`; its next pose comes from S05/S06 each step | TriMesh proxies of its parts, compound per body |
| Ball | `Dynamic` | An exact `Ball(r)` from the part metadata `collision: Sphere` |
| Loose part (not connected to ground) | `Dynamic` | ConvexDecomp proxies |
| Flex links that need contact (chain cups, tread plates) | Kinematic, following the flex path (S09) | Per-link proxy |

Collider filtering:

- Kinematic and fixed bodies never collide with each other (the mechanism's own interference is
  handled by §8).
- Balls collide with everything.
- Collision groups: `FRAME`, `MECH`, `BALL`, `LOOSE`, `FLEX`.

Materials come from `data/materials.ron`. ABS on ABS: friction ≈ 0.35, restitution ≈ 0.4. Rubber
(tyres, bands): friction ≈ 0.9. All values are tunable per GBC benchmark and must be calibrated
against video of real modules (open task).

**Ball part.** The common GBC ball is the LEGO soccer-ball/basketball sphere part family. The
diameter comes from the part mesh (≈ 14 mm), and the mass from metadata. The default is 1.5 g,
verified by weighing (open task). Several ball parts are supported, and any part can be flagged
`ball: true`.

## 3. Coupling with the mechanism (per step, order defined in S10)

1. S05/S06 produce body poses at `t+dt`, which become `set_next_kinematic_position` for every
   kinematic body. Rapier derives the body velocities, so balls get correctly pushed and flung.
2. Step Rapier.
3. For each kinematic body: sum the contact impulses from the contact graph (normal + friction,
   over all manifolds with dynamic bodies), divided by dt, to get a **wrench** about the body
   origin. This is passed to S06 as `ext_wrench` for the next step.

Large or teleporting kinematic jumps (edits during sim, or a jam release) are clamped. If a body
moves more than 1 ball radius in one step, use `set_position` with zero velocity and wake the
nearby balls, to avoid the flinging artefact.

## 4. Performance strategy

- Sleeping: balls at rest in a bin sleep with Rapier's default thresholds.
- **Static chunk colliders**: the fixed world is chunked, so broadphase pairs stay local.
- Kinematic bodies with **no ball within their AABB + margin** skip collider updates; an
  `active_set` is computed per step from ball positions with a coarse grid.
- Collider simplification: TriMesh proxies ≤ 2k tris/part. Interior faces are culled during proxy
  build (S02 §5).
- Target: 500 balls + 20k-part world ≤ 3 ms per step on 8 threads (Rapier parallel feature).

## 5. Tunnelling and robustness

- CCD on balls, plus a maximum ball speed clamp (3 m/s, configurable) to avoid explosions from
  kinematic hits.
- Thin parts (tiles, plates used as ramps) get a `contact_skin` of 0.2 mm.
- A ball escape detector: a ball outside the model AABB + 20 studs is removed and counted as
  "escaped", with its position logged. The UI marks its exit point.

## 6. GBC helpers

| Concept | Implementation |
|---|---|
| **Ball source** | A virtual part (`!KINEBRICK BALLSOURCE`) with a rate (balls/s), total count, spawn volume and initial velocity. In loop mode, it recycles balls that reach a sink |
| **Ball sink** | A volume (`!KINEBRICK BALLSINK`) that counts and removes or recycles balls |
| **GBC standard interface** | A preset: input and output bins at the standard positions and sizes, and the standard rate. The parameters live in `data/gbc_standard.ron`, entered from the published GBC standard document (to collect) |
| **Throughput meter** | Balls/min at each sink, with a rolling 60 s window |
| **Jam detector** | A ball whose speed stays below 1 mm/s for 5 s outside a bin is flagged, and a heat spot is drawn there |
| **Trace** | Optional ball trails: the last N positions, rendered as lines |

## 7. Loose parts

Parts not connected to ground (S05 §2 virtual floating roots) become `Dynamic` with ConvexDecomp
colliders. This lets a dropped beam fall, or lets "fragile" assemblies that are attached only by
gravity work. It is off for parts marked `!KINEBRICK FREEZE`.

## 8. Interference check (mechanism self-collision, diagnostic only)

- On demand, or continuously at a low rate (10 Hz) during sim, run parry `intersection_test`
  between the TriMesh proxies of *moving* bodies and their neighbours, using an AABB broadphase.
  Skip pairs joined by a joint (they touch by design), and allow a penetration tolerance of 0.5 LDU.
- Mark interfering part pairs in red, with the time of the first hit. An editor mode sweeps a
  driver through one full revolution and lists all collisions: "this crank hits the frame at 140°".

### As built (P4S part 2, T6)

**Crate:** `crates/kb_collide`, on `parry3d-f64` 0.31. parry uses glam 0.33 internally, so values
cross over as plain numbers.

**Proxies.** Each unique part mesh gets a parry `TriMesh` from its baked Low LOD mesh, with every
vertex moved 0.5 LDU inwards along its normal (normals are smoothed over coincident positions
first). Parts that merely touch never count; a real overlap of about 1 LDU does. Mirrored or
scaled placements get a model-space proxy of their own.

**Pairs.** A pair is tested only if all of these hold:
- the parts are in different bodies;
- they are not joined by a contact, not a gear mesh, and not a universal joint's cross with its
  ends;
- their relative pose changed since rest;
- they did not already intersect at rest. This baseline is found lazily, the first time a pair is
  a candidate.

**Broadphase:** a grid (80 LDU cells) of rest AABBs, plus a grid of the moving parts per check.
**Narrow phase:** parry's TriMesh–TriMesh intersection test, in parallel.

**Modes (app):**
- *Sweep:* "Check interference (one turn)" drives a copy of the mechanism from rest through one
  turn of its first driver (or the motors) in 1° steps, on a worker thread. It records the first
  hit of every pair with the driver angle and the coordinates at the hit.
- *Live:* "while playing" checks the current pose 10 times a second on a worker thread.
- The collision world is built on a worker thread the first time either mode is used.
- Each hit is a **Warning** problem: "A passes through B at 140° of the driver". Focusing it
  pauses the simulation and poses the mechanism where the hit happened. Hits between parts that
  already touch in the model are listed after the clean ones, with a hint that a connection (a
  pin in a hole, a part on studs) may not have been recognized.
- Headless: `--interference` prints the sweep, its timing and a single-check timing.

**Measurements:**

| Model | Proxies | World build | Sweep (360 steps) | One check | Pairs (apart / touching at rest) |
|---|---|---|---|---|---|
| Hockey Stick Lift | 1278 | 9 ms | 0.4 s | 0.7 ms | 0 / 6 |
| ZigZagFlag v2 | 570 | — | 1.2 s | 1.3 ms | 0 / 0 |
| CardanLift | 859 | — | 1.4 s | 3.1 ms | 0 / 4 |
| TRON-Steppers | 29520 | — | 6.0 s (27 motors) | 13.5 ms | 6 |
| GBC-Tower-II | 45943 | 0.5 s | 4.7 s | 0.3–4.9 ms | 39 / 23 |

TriMesh proxies are fast enough, so the convex-decomposition fallback was not needed.

**What the hits found so far.** Most hits between parts that already touch are connection gaps:
- a pin near, but not exactly in, a hole (model rounding);
- 32530 Technic tiles that sit on studs but were not taken as stud receivers;
- turntable teeth and clutch halves, which are not modelled as couplings yet.

A `takes_studs` part-data flag (S03) can make a part take studs. It is **not** set for 32530 yet:
doing so fixes the tiles in CardanLift, but then the motor no longer drives its lift. The real
drive path is not recognized and needs a look with the model's author.

## 9. API

```rust
pub struct PhysicsWorld { /* rapier sets, pipelines, maps BodyId/ClusterId <-> RigidBodyHandle */ }
impl PhysicsWorld {
    pub fn build(mech: &Mechanism, graph: &ConnectivityGraph, mesh: &MeshStore, gbc: &GbcSetup) -> Self;
    pub fn set_kinematic_targets(&mut self, poses: &[(BodyId, Pose)]);
    pub fn step(&mut self, dt: f64) -> PhysicsReport;            // includes contact wrenches per kinematic body
    pub fn balls(&self) -> impl Iterator<Item = BallState>;
    pub fn interference(&self, mode: InterferenceMode) -> Vec<Interference>;
}
```

## 10. First version before P6 (P7a, in progress: B0 and B1 built)

Plan: [P7a balls](../plans/p7a-balls.md) (§6 has the status and measurements). It builds §1–§6 with these differences, until P6:

- **One-way coupling.** §3 steps 1 and 2 only: kinematic poses come from the kinematic mechanism
  (P3S/P4S). No contact wrench is fed back (step 3), so motors keep their speed under load and a
  jammed module keeps turning; the jam detector flags it.
  *Since P6.5 (2026-10-27):* `StepReport::loads` gives the balls' normal contact forces per
  mechanism body, for the motor dynamics (`kb_mech::dynamics`) to apply the next step; with
  *Real motors* a loaded module slows and can stall (plan p6-dynamics §2.6).
- **Precision** (proposed): `rapier3d-f64`, sharing `parry3d-f64` 0.31 shapes with the
  interference check, instead of the f32 build §1 names.
- **Units:** LDraw `(x, y, z)` LDU maps to `(x, −y, −z) × 0.0004` m (a half turn about X keeps the
  frame right-handed, with +Y up).
- **Colliders:** the Low LOD TriMesh proxies the interference check builds (inset 0.5 LDU = 0.2 mm),
  one compound per moving body and per ground chunk.
- **Balls in the library:** `43702` (Minifig Basketball) and `72824` (Minifig Soccer Ball), 35.5 LDU
  (14.2 mm) across. Part data: `ball: Some((mass_g: 1.5))`.
- **The GBC standard** (rules from the author, into `data/gbc_standard.ron`): the input bin is
  10 × 10 studs outside with an 8 × 8 stud opening and 10 bricks tall, on the left of the module
  (LDraw front is −Z, so left is −X); balls flow left to right into the next module's input,
  directly in line; its front is at most 32 studs from the module's back; a module accepts an
  average of 1 ball/s, continuously or in batches of at most 30.
- **Setups found, not marked:** bin detection finds the input (an open 8 × 8 stud basin, walls up
  to about 10 bricks) on a top-down height map of the frame. The leftmost bin is the input; a bin
  at the right end is the next module's input and the sink, otherwise a standard bin is placed in
  line to the right. The user confirms or corrects it.
- **Setups outside the model:** besides `!KINEBRICK BALLSOURCE` / `BALLSINK` lines, a sidecar
  (`bench/ball-setups.ron`, model path → sources and sinks) lets the test pass run balls through
  the author's models without editing them.
- **Loose parts** (§7) stay static.

## Tests

- A ball dropped from 10 cm onto a 1x8 plate bounces to the expected height, ±10% (restitution
  model).
- A ball on a 1:4 slope reaches the expected speed, ±10%.
- No tunnelling: 1000 balls dropped from 50 cm into a bin, none escape.
- Coupling: a ball sitting in a cup on a lifting arm adds `m g r` torque to the arm's joint,
  within ±2%.
- Determinism hash after 10 min on `gbc_loop_3`, across two runs on the same machine.
