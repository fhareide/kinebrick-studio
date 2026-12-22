# S10 — Simulation orchestrator (`kb_sim`)

## Purpose

Run all the domains together in a fixed, deterministic order, on a dedicated thread:

- mechanism (S05/S06)
- electrics (S07)
- physics (S08)
- flex (S09)

It publishes snapshots to the renderer and UI, accepts live inputs, and survives edits made during
a run.

**As built for plain play (2026-11-11; plan `sim-engine.md`, SE2c).** In the window, a playing
model steps on a worker (`kb_sim::play_run`): it owns the mechanism, the Real motors' state and
the stuck-parts watch, takes steps of 1/240 s following the clock (in slow motion when it cannot
keep up), and hands the UI a whole copy each time the UI has taken the last one. The UI's
`model.mech` is that copy, so everything that reads it works as before. The copy sits in a
`kb_sim::tracked::Tracked`, which marks itself when it is borrowed to change or replaced; where
the mark is set, `Model::step` keeps the UI's mechanism and starts the worker again from it. The
timeline goes to the worker as it changes. A drag in drive mode, headless runs, the engine's
`World`, and recordings step on the calling thread (`Model::worker` is off); a ball run has its own
worker (`kb_sim::ball_run`). A run is the same either way: the same steps in the same order.
`KB_NO_WORKER` turns the worker off in the window; `KB_WORKER_LOG` prints when it starts and stops.

## 1. Step order (dt = 1/240 s by default)

```
for each step:
  1. inputs      ← drain SimCommand queue (control events, schedule entries due, edit invalidations)
  2. electrics   ← linearize motors at current ω                                    (S07 §3)
  3. mechanism   ← dyn_step(q, v; motor linearization, ext wrenches from step k−1)   (S06)
                   (kinematic mode: kin_step with ideal drivers instead)            (S05 §7)
  4. electrics   ← commit currents, SoC, telemetry using the new ω
  5. flex        ← step with new body poses/velocities → chain coords, band slip, string/rope wrenches (S09)
  6. physics     ← set kinematic targets (bodies + flex attachments), step Rapier, collect contact wrenches (S08)
  7. gather      ← ext wrenches (physics + flex) for step k+1
  8. publish     ← every N steps (to match display rate), or on demand: Snapshot → triple buffer
```

The order is fixed and documented, and tests rely on it. Each domain owns its own state, and the
domains talk only through the typed buffers the orchestrator passes between them.

## 2. Modes

| Mode | What runs |
|---|---|
| `Edit` | Nothing steps. Kinematic posing on demand (S12 §7) |
| `Kinematic` | Ideal drivers + kin_step; physics and flex optional (debugging mechanisms quickly) |
| `Dynamic` | Full pipeline |
| `Replay` | Reads a recording and publishes snapshots only |

Time control: play, pause, single step, speed ×0.1…×4. At high speed, more steps run per frame, and
if the CPU can't keep up the sim time drifts behind wall time; this is shown in the UI. The
"fast-forward until t" mode runs headless at full CPU speed.

## 3. Islands and parallelism

Islands are independent mechanism components (S05 §6). Two islands are **merged** for the step if
they interact this step through:

- a ball touching both of them (physics contacts, via a union-find over contact pairs), or
- a flex path anchored on both.

The mechanism stage runs islands in parallel with rayon. Physics runs as one Rapier world, which is
parallel internally. Ordering inside a stage is deterministic: sort by island id, and reduce in a
fixed order.

## 4. Snapshots

```rust
pub struct Snapshot {
    pub t: f64, pub step: u64,
    pub body_poses: Arc<[Pose32]>,        // f32, model space, indexed by BodyId; parts render as body pose × part-in-body pose
    pub flex: FlexGeometry,               // link poses + deformed vertex streams
    pub balls: Arc<[BallState32]>,
    pub telemetry: Telemetry,             // motor/battery/mesh/joint values, throughput, diagnostics changes
}
```

- **Triple buffer**: the sim writes into a free buffer and swaps; the renderer reads the latest. No
  locks on the hot path.
- Parts are never moved individually. A part's world pose = body pose × the part's fixed offset in
  the body. The renderer keeps per-body instance ranges, so a body update is one matrix per body;
  the per-part matrices are computed on the GPU (S11 §2).

## 5. Incremental rebuild (editing during simulation)

When the user edits while the sim is playing, an `Invalidate { parts }` command arrives:

1. The S04 graph updates incrementally, giving a `GraphDelta` (affected clusters, joints, couplings).
2. Mark the affected islands **dirty**, and pause only those. Rebuild their mechanism: keep the `q`
   values of unchanged joints, and initialize new joints at their current pose.
3. Update the physics colliders of the affected bodies. Update the flex paths that reference the
   affected features.
4. Resume. Other islands never stop.

Rebuild budget: < 16 ms for a single-part edit, so it is invisible.

## 6. Recording and replay

- Record the **inputs** (control events plus edits) together with the initial state hash, which
  gives deterministic replay on the same build and machine. Optionally record snapshots (poses
  only, at 60 Hz, zstd-compressed) for exact cross-machine playback and for video export.
- Determinism hash per second: a hash of `q`, the ball states and the flex states. Two runs must
  match bitwise on the same machine and build. This is CI-tested.

## 7. Diagnostics stream

- Domain diagnostics (jams, stalls, escapes, interference, chain won't close, free DOF) are
  de-duplicated by (kind, subject).
- Each has a first-seen timestamp. The stream goes to the UI with severity levels and "jump to"
  targets (part, time).

## Performance budget (whole step, 8-core desktop)

| Scenario | Budget per step | Real-time headroom at 240 Hz |
|---|---|---|
| Single GBC module (1–2k parts, 50 balls) | < 0.5 ms | 8× |
| GBC loop (20k parts, 40 motors, 500 balls) | < 3.5 ms | 1.2× |

Profiling scopes (puffin) wrap every stage. The UI shows a per-stage timing bar.

## Tests

- Stage-order contract tests: mock domains record their call order.
- Edit-during-run: move a gear out of mesh mid-sim. Its train stops and the rest continues.
  Determinism stays intact for the unaffected islands.
- Replay equality: record, then replay, gives identical hash sequences.
