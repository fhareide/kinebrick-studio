# Plan: first ball simulation before P6 (P7a)

Status: **plan, for review.** Spec: [S08](../specs/S08-physics-world.md) §10 (added with this plan).

## 0. Why now, and what is left out

The roadmap puts balls (P7) after dynamics (P6). Most of P7 does not need P6: the mechanism is
already solved kinematically every step (P3S/P4S), and balls only need the moving bodies' poses.
The one part that needs P6 is the **load feedback** (S08 §3 step 3): balls pushing back on the
mechanism, so a motor slows or stalls. P7a leaves it out:

- Motors keep their speed whatever the balls do. For GBC this is close: a few 1.5 g balls barely
  load a geared-down motor.
- A jammed module keeps turning in the simulation instead of stalling. The jam detector flags it.
- Loose parts stay where they are (S08 §7 is out of scope). Making them dynamic would drop every
  floating part the test pass lists.

When P6 lands, the contact wrenches are added on top; nothing here is rebuilt.

## 1. Facts this plan rests on (surveyed 2026-10-25)

- **Balls:** the LDraw library has the GBC balls as `43702` *Minifig Basketball* and `72824`
  *Minifig Soccer Ball*, both 35.5 LDU across (14.2 mm), as S08 assumes.
- **Balls in models:** only 4 of the author's 199 LDraw models contain a ball. Where balls enter and
  leave must be marked; it cannot be read from the models.
- **Rapier:** `rapier3d` and `rapier3d-f64` 0.36.1 are current. `kb_collide` already uses
  `parry3d-f64` 0.31.1 (Rapier's collision library), so the f64 build may share proxy shapes with
  the interference check (to confirm in B0).
- **Proxies:** the interference check already builds TriMesh proxies from the Low LOD meshes, inset
  by 0.5 LDU (0.2 mm). Two touching parts then leave a 0.4 mm seam, far below a 14 mm ball.

## 1b. The GBC standard (from the author, 2026-10-25)

The published rules, which go into `data/gbc_standard.ron` (S08 §6, "to collect"):

1. Each module has an input, and moves balls to the next module's input, which is directly in
   line.
2. The input is 10 × 10 studs outside (200 × 200 LDU) with an 8 × 8 stud opening (160 × 160 LDU),
   10 bricks tall (240 LDU).
3. The front of the input is at most 32 studs (640 LDU) from the back of the module (not always
   enforced).
4. The input is on the left of the module, the output on the right: balls flow left to right.
5. No other size limits.
6. A module accepts an average of 1 ball per second, passed continuously or in batches of at most
   30 balls.

**What this gives the plan:**
- **The input bin can be found, not marked.** Most GBC modules carry their input bin, so a
  detector looks for it in the model (§2, *Finding the bins*). Hand-made setups are only the
  fallback.
- **The sink is where the next module's input would stand:** a standard bin directly in line, to
  the right of the module. Many model files include that next bin as a reference; when they do,
  it is the sink.
- **A pass mark:** a module meets the standard if it delivers an average of at least 1 ball/s in
  steady feed, and also copes with a batch of 30 balls dropped at once (no escapes, no jams).

## 2. Design

**World** (`kb_physics`, new crate): built from the mechanism and the scene.
- Units: metres, +Y up. LDraw `(x, y, z)` LDU becomes `(x, −y, −z) × 0.0004` m (a half turn about
  X, so the frame stays right-handed).
- The ground body: `Fixed`, one compound of part proxies per spatial chunk (about 30 × 30 studs).
- Every other mechanism body: `KinematicPositionBased`, one compound of its parts' proxies. Bodies
  that never move (idle islands) can be fixed too.
- Balls: `Dynamic`, an exact ball collider, CCD on, linear damping 0.01, speed clamp 3 m/s.
- Collision groups as S08 §2: frame and mechanism never collide with each other; balls collide
  with everything (each other included).
- Materials: one default (ABS: friction 0.35, restitution 0.4) from `data/materials.ron`.

**One-way coupling, per step** (1/240 s, after the mechanism step):
1. Each kinematic body's next pose from `Mechanism::poses` → `set_next_kinematic_position`.
   Rapier derives its velocity, so lifts push and flick balls. A body that jumps more than one ball
   radius in a step (reset, jam release) is teleported instead, and the balls near it are woken.
2. Step Rapier.
3. Ball bookkeeping: escapes (outside the model box + 20 studs), sinks, jam timers, trails.

**Ball part data** (S03): `ball: Some((mass_g: 1.5))` on `43702` and `72824`; any part can be
flagged. The radius comes from the mesh bounds.

**Sources and sinks** (S08 §6):
- In the model: `0 !KINEBRICK BALLSOURCE x=… y=… z=… rate=1 count=50 [part=43702] [spread=10]` and
  `0 !KINEBRICK BALLSINK x=… y=… z=… size=W,H,D`, positions in model LDU.
- **Loop mode**: a ball reaching a sink is recycled at the source (a GBC module on a test bench).
- For the author's models, which must not be edited, the same setups can live in a sidecar,
  `bench/ball-setups.ron` (model path → sources and sinks), read by the test pass (decision B).

**Finding the bins** (GBC standard, §1b):
- A top-down height map of the frame (ray casts on the fixed proxies, one per stud column): the
  floor height and the wall tops over a stud grid.
- A **bin** is an open basin about 8 × 8 studs (allowing a stud of play for wall thickness and
  slop), with walls on all four sides reaching up to about 10 bricks, and a floor (any tilt).
- **Left and right:** LDraw models face −Z (the front), so *left* is −X seen from the front. Of
  the bins found, the leftmost is the input. If there is a second bin at the right end, it is the
  next module's input: the sink. If not, the sink is a standard bin placed in line to the right
  of the module's right edge, its front aligned with the input's.
- **The source** drops balls into the input opening from just above the wall tops, 1 ball/s
  (steady feed), or 30 at once (batch).
- The result is shown before running: the bins outlined in the viewer, with *flip* (input on the
  right) and *move* when the detection is wrong; corrections are saved like any setup. The test
  pass records whether a setup was detected, corrected or hand-made, and lists the models where
  no input was found.

**Meters:** balls spawned, in the model, delivered per sink (balls/min over 60 s), escaped (with
exit points), jammed (speed below 1 mm/s for 5 s outside a bin, with positions).

**UI:** a Balls section in the side panel.
- Sources and sinks listed. *Add source* / *Add sink*: click a part, and the source goes just
  above its top (or the sink around it); a size and rate field each.
- *Play with balls* (the mechanism runs and balls drop), *Clear balls*, *Loop mode*.
- Live meters as above; escaped and jammed balls listed, click to frame them; optional trails.
- Saving puts the setup into the model as `!KINEBRICK` lines (a copy for a Studio `.io`), using the
  T9 line writer.
- Rendering: balls as instances of the ball part's mesh in a dynamic instance buffer (the renderer
  holds a fixed instance list today; B3 adds a small dynamic set).

**Headless and the test pass:**
- `kinebrick-studio <model> --report out.json --balls 60` runs 60 s of balls when the model (or the
  sidecar) has a setup, and adds a `balls` block to the record: spawned, delivered per sink,
  balls/min, escaped, jammed, physics time per step.
- `cargo xtask test-pass --balls 60` passes it on. A model with no setup gets one from bin
  detection. New verdicts: **meets the standard** (≥ 1 ball/s steady, and the 30-ball batch
  passes), **lifts balls** (slower, or the batch fails without spilling), **spills** (escapes),
  **jams** (stuck balls), **no input found**. The report gains a balls table.

## 3. Performance

S08 §4 targets 500 balls in a 20k-part world at 3 ms a step on 8 threads. P7a starts simpler and
measures:
- Low LOD proxies shared with the interference check (already about 10 ms to build for Hockey
  Stick Lift, 0.5 s for the tower).
- Moving bodies with no ball near them still get their target pose (cheap); collider culling by
  ball distance (S08 §4) only if the measurements ask for it.
- Balls sleep in bins (Rapier's defaults).

## 4. Decisions for the author

- **A. Precision:** `rapier3d-f64`, sharing `parry3d-f64` 0.31 shapes with `kb_collide`, instead
  of the f32 build S08 names. *Recommended*: f64 (one geometry type end to end; balls are few, so
  the cost is small). B0 confirms the versions fit.
- **B. Where ball setups live:** `!KINEBRICK` lines in the model when the author saves one, plus
  `bench/ball-setups.ron` for the test pass, so the originals stay untouched. *Recommended.*
- **C. Colliders:** the 0.5 LDU inset Low LOD proxies from the interference check. *Recommended*;
  full-size proxies only if balls snag on seams.
- **D. Out of scope until P6:** load feedback, motor stalls from balls, dynamic loose parts.
  *Recommended.*
- **E. Calibration:** friction and restitution stay at S08's defaults until they can be compared
  with video of a real module. *Recommended*; the author may have footage of Hockey Stick Lift or
  Zig Zag Stairs to compare with later.
- **F. Setups by default come from bin detection** (GBC standard), shown for confirmation, with
  `!KINEBRICK` lines and the sidecar as overrides. *Recommended.*

## 5. Tasks

| Id | Task | Depends on | Done when |
|---|---|---|---|
| B0 | Spike: add `rapier3d-f64`, check it shares `parry3d-f64` 0.31 and glam with `kb_collide`; unit and axis transform; a ball dropped on a plate | — | the S08 bounce test passes (±10%); versions build together |
| B1 | `kb_physics`: world from mechanism + scene (fixed chunks, kinematic bodies, proxies), balls with CCD and speed clamp, the one-way coupling step, escape detector | B0 | a ball dropped onto Zig Zag Stairs `fix1` rides a step up; 1000 balls into a bin, none escape (S08 test) |
| B2 | Ball part data (`ball`), `data/gbc_standard.ron`, bin detection (input, next input or a placed sink), `!KINEBRICK BALLSOURCE` / `BALLSINK` and the sidecar as overrides, loop and batch modes, meters (throughput, escapes, jams) | B1 | bins are found on Hockey Stick Lift `fix5` and Zig Zag Stairs `fix1` (checked by eye in a screenshot); balls fed at its input reach the sink in loop mode; meters report them |
| B3 | UI: Balls section; starting a ball run asks *where to pour the balls* (one click on the model; the detected input is pre-selected, so confirming is one click), and the sink follows from the standard (the bin in line, or a placed one in the flow direction); add source/sink by clicking, play/clear/loop, live meters, escaped/jammed lists, trails, dynamic ball rendering, save setup as `!KINEBRICK` lines | B2 | the author can set up and watch a module lifting balls; `--ui-screenshot` capture |
| B4 | Headless `--balls S` in the report, test-pass `--balls`, ball verdicts and table, `bench/ball-setups.ron` for the benchmark models | B2 | a test pass with balls ranks the set-up models; Hockey Stick Lift `fix5` and Zig Zag Stairs `fix1` show as **lifts balls** with no escapes over 60 s |
| B5 | S08 tests: slope speed, no tunnelling, determinism across two runs; performance numbers in the perf log | B1–B4 | tests pass; ball cost per step logged for a small model and the tower |

**Suggested order:** B0 → B1 → B2 → B4 (headless first: easier to check) → B3 → B5.

## 6. Status

**B0 done (2026-10-25).** `rapier3d-f64` 0.36.1 builds with `parry3d-f64` 0.31.1 (one copy) and
glam 0.33. Tests in `crates/kb_physics/src/tests.rs`: axes and poses, the bounce (0.16 of the
drop height, ±10%), a rising platform lifts a ball.

**B1 done (2026-10-25).** `kb_physics::BallWorld`: the frame is cut into 600 LDU chunks of
trimesh on one fixed body; each moving body is one kinematic trimesh; balls get CCD, damping,
the 3 m/s clamp, and the escape box (model box + 20 studs, grown to take in drop points). The
colliders are the Low LOD meshes at full size, not the interference check's 0.5 LDU inset
proxies: the inset only matters for part-on-part overlap. App glue is in
`crates/kb_sim/src/balls.rs`.

- Headless: `kinebrick-studio <model> --ball-test list` lists the moving bodies and a point above
  each; `--ball-test "x,y,z;x,y,z" --sim-time S` drops balls there and prints where they go.
  Set `KB_BALL_CSV=<file>` to write every ball's track (1/40 s).
- **Zig Zag Stairs `fix1`:** four balls on the steps ride them. One sits on a step going up and
  down 23 LDU for 6 s and is then passed on. All of them move along −Z in 40 LDU stages
  (z −140 → −200 → −240 → −280), climbing about 30 LDU. Two leave the end of the stairs at
  z ≈ −300 within 10 s and fall below the model's bottom (y = 0, the table: the model has no
  base). They count as escaped. That is the module's output with nothing to catch it, not
  tunnelling. B2's sink (or a table plane at the model's bottom) will catch them.
- **Bin:** 1000 balls poured from 50 cm into a 20 × 20 stud bin: none escape
  (`a_thousand_balls_poured_into_a_bin_stay_in_it`, `#[ignore]`: run with
  `cargo test --release -p kb_physics -- --ignored`).
- **Cost:**
  - Zig Zag Stairs, 4 balls: 6.0–6.5 ms per step, mechanism included. World build 175–230 ms
    warm, 800 ms cold.
  - The 1000-ball bin: 212 s for 5000 steps, about 42 ms per step when the pile is full.
  - That is far above S08's target of 500 balls in 3 ms or less, so B5 needs work on it:
    - Rapier's `parallel` feature
    - sleeping in the pile
    - box colliders instead of trimesh for the test bin
    - the doubled windings in the test meshes

**B2 (2026-10-25).**
- **Part data:** `ball: Some((mass_g: 1.5))` in the S03 schema, set on `43702` and `72824`
  (`data/parts`); the world drops the basketball, or the first ball part with data.
- **The standard:** `data/gbc_standard.ron`, read by `kb_physics::GbcStandard`.
- **Setups** (`kb_physics::setup`): sources (point, spread, rate, count, batch), sinks (boxes),
  input bins (where waiting balls are not jams). Chosen in this order:
  1. `0 !KINEBRICK BALLSOURCE x= y= z= [rate=] [count=] [batch=] [spread=]` and
     `0 !KINEBRICK BALLSINK x= y= z= size=W,H,D` in the main file of the opened model;
  2. the sidecar `bench/ball-setups.ron` (`KB_BALL_SETUPS` to point elsewhere), keyed by the
     end of the model path;
  3. bin detection.
- **Bin detection** (`kb_physics::bins`), as built after trying it on the two models:
  - The height map is made from every body that **does not move** in 2 s of running the motors,
    not only the ground body. The frames of both models are split over many bodies.
  - **Empty cells are the table.** Zig Zag Stairs has a bin with no floor of its own: the stand-in
    for the next module's input. A table now stands under the model in the world (at its lowest
    point); a ball resting on it outside a bin counts as escaped (spilled).
  - Walls at least 1.5 bricks above the floor. Input bins often have a raised, sloped floor:
    Zig Zag Stairs' floor is at 8 of its 10 bricks.
  - Openings from 7 studs up to 3 studs longer than the standard one way (Zig Zag Stairs: 8 × 10.5).
  - An opening more than half covered by moving parts is not a bin (the stairs' pit).
  - **Input and sink:** two bins in line along X follow the standard (input on the left). Along Z
    (Zig Zag Stairs runs along −Z) the bin with its own floor is the input and the one on the
    table the sink. A lone bin gets a standard sink placed right of the model.
  - Found: Zig Zag Stairs, input = the raised back basin, sink = the front bin. Hockey Stick
    Lift, input = the basin at the left end (11 × 8 studs, 5-brick walls), sink placed right of
    the model. Checked on a top-down height map (`KB_BIN_MAP=<png>` with `--ball-test bins`;
    it also writes the heights as CSV).
- **Feeder and meters** (`kb_physics::feed`):
  - Steady feed at the source's rate, spread over the opening.
  - Batches stacked on a grid in layers.
  - Loop mode hands delivered balls back to the source.
  - Meters: spawned, delivered per sink (balls/min over 60 s), escaped (out of the world or
    spilled on the table), jammed (still for 5 s outside a bin).
- **Headless:**
  - `--ball-test bins` shows the detection and the chosen setup.
  - `--ball-test run[:batch][:loop] --sim-time S` runs it with the meters.
- **First runs (60 s, steady 1 ball/s, detected setups):**
  - Zig Zag Stairs: the first ball arrives after 18 s, then about 20 balls/min (15 in 60 s), with
    no escapes and no jams. The module takes balls in faster than it passes them on, so 46 balls
    were in it at the end.
  - Zig Zag Stairs from a sidecar setup, batches of 10 in loop mode (30 balls), 30 s: none
    delivered yet, 1 spilled over the side at (278, −17, −368).
  - **Cost: about 119 ms per step with 30–45 balls in Zig Zag Stairs** (two runs sharing the
    machine; 4 balls cost 6 ms). A 60 s run takes half an hour. The cost of balls against the
    moving trimeshes has to come down before B4's test pass with balls; B5's performance work
    moves up to come right after B2.
- **Not yet:** the `part=` choice per source (every ball is the default part), a sink placed in
  the flow direction for a model turned along Z (it is placed to the right), sources and sinks
  in submodels.

**B3, first slice (2026-10-25).**
- A Balls section in the side panel:
  - *Play with balls* (options: *Loop*, *Batches of 30*), *Pause* (Space) and *Stop and clear*.
  - Live meters: time, speed against real time, cost of a step, dropped, in the model, waiting,
    delivered a minute against the standard's 60, escaped, jammed.
- **Worker thread:** the run (`ball_run.rs`) owns a copy of the mechanism and the ball world and
  finds the setup there. The UI shows its latest frame: the mechanism's pose, balls drawn as the
  ball part in mixed colours from a pool of 400 instances, and outlines of the bins (yellow), the
  input (green), the sink (blue) and the drop area (red), drawn by a new marker-line buffer in the
  renderer.
- **Show colliders:** every part drawn at Low LOD (exactly the triangles the balls collide with),
  coloured by body.
- `--play-balls steady|loop|batch[,colliders]` starts a run in the window. With `--ui-screenshot`
  the capture waits for `--sim-time`.
- **Where to pour** (2026-10-25):
  - *Play with balls* first prepares the run on a worker: bin detection, plus the setup saved for
    the model (its `!KINEBRICK` lines, else the sidecar).
  - With a saved setup it runs at once. Without one (or with *Choose input…*) a banner asks
    "Where do the balls go in?", with the detected bins outlined.
  - A click casts a ray from the camera onto the top-down height map of the parts that stay put:
    - Inside a found bin, that bin is the input.
    - Elsewhere, balls drop right above the spot.
    - The sink is a found bin in line with the input (the deepest), else a standard bin right of
      the model.
  - Enter takes the green (detected) input; Esc cancels.
  - The choice is saved in `bench/ball-setups.ron` under the model's last three path components,
    so it is asked once per model.
- **Box editor** (2026-10-25): picking no longer starts the run. The click (or Enter for the
  detected input, or *Edit the saved one*) gives a draft with an **input box** (green) and a
  **sink box** (blue).
  - **Face dots:** each box has a dot on every face; dragging one moves that face along its axis.
    The drag on screen is turned into LDU along the axis as projected at the dot.
  - **Move gizmo:** the selected box has arrows along X (red), up (green) and Z (blue), 70 px long,
    that move the whole box.
  - **Source:** balls drop from the middle of the input box's top, spread over its width less a
    ball.
  - **Banner:** shows each box's size in studs and bricks, with *Start* (Enter, saves to the
    sidecar), *Pick again* and *Cancel*.
  - `--play-balls steady,adjust` opens the editor on the detected input (for screenshots).
  - The drag itself is not covered by a test; it was only seen drawn.
- **Hockey Stick Lift:** the picker view shows the lift starting low at the +X end. The detected
  "input" at −X is probably where balls come out, which is why the headless run delivered
  nothing. Pick the low end of the lift.
- **Motor speed and direction** (2026-10-25): `Mechanism::motor_scale` (1 = rated speed,
  negative = backwards), set with `set_motor_scale`, which changes running motors at once.
  - In the panel: *Forward* / *Reverse* and a slider of 0–200 % of the rated speed, showing the
    rpm, under *Run motors*.
  - A running ball run follows the setting (sent to its worker).
- **Not yet:** adding sinks by clicking, saving the setup as `!KINEBRICK` lines, trails, and the
  escaped/jammed lists with framing.
- **Seen:** Zig Zag Stairs runs at 0.08–0.27× real time (16–50 ms a step). Hockey Stick Lift
  delivered nothing in 35 s headless: the balls wait in the input.

**Acceptance for P7a:** on Hockey Stick Lift `fix5` and Zig Zag Stairs `fix1`, bin detection
finds the input (and the sink) without hand-made setups, and the modules lift balls for 60 s in
steady feed with no escapes and no jams, with the throughput reported in balls/min against the
standard's 1 ball/s. The test pass with balls also lists how many of the author's modules had
their input found.
