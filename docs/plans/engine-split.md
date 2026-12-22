# Plan: Kinebrick Engine, and a puzzle game on it

Status: **E1 built** 2026-10-28 (§8), **E4 CI check added** (§9), **E2 built, narrowed** (§10), **E3 built**,
same hashes on Windows and Linux (§11), **E5 built** (§12), **E6 built** (§13), a first building demo for E7 (§14), the game in its own repo (§15), running on Android (§16), Technic snapping in the game (§17), `kb_godot` moved to the game repo (§18). Decisions in §3 (grilling session 2026-10-27).

## 0. What and why

Kinebrick Studio is two things in one binary: an **engine** (LDraw loading, connection-aware
building, kinematics, motors, Rapier dynamics) and a **UI** (egui panels, wgpu viewport). Splitting
them makes the engine reusable. The first planned user besides Studio is a **puzzle game**: the
player builds a LEGO Technic mechanism from the full LDraw library to get a ball from a start to a
goal, using the same snapping, gears, motors and physics as Studio.

**Verdict: feasible, and most of the split already exists.** The work is in moving code that grew
inside `kb_app` back out, then adding a facade, a determinism mode and a Godot binding.

## 1. Facts this plan rests on (surveyed 2026-10-27)

- **The headless crates already exist** and none depends on `kb_app`: `kb_math`, `kb_ldraw`,
  `kb_mesh`, `kb_partdata`, `kb_connect`, `kb_mech`, `kb_collide`, `kb_physics`, `kb_electric`,
  `kb_editor` (about 31k lines). `kb_render` (1.6k, wgpu) is also UI-free but is Studio's renderer.
- **`kb_app` is 28.5k lines, and a large part of it is engine code with no egui in it:**
  `view.rs` (2 683 lines, the model view the simulation runs on), `headless.rs` (1 418),
  `problems.rs` (817), `overrides.rs` (687), `drag.rs` (626), `report.rs` (550), `balls.rs`,
  `ball_run.rs`, `interference.rs`, `pivot.rs`, `conn_view.rs`, `model_lines.rs`, `motion.rs`,
  `linkage.rs`, `stall.rs`, `real_motors.rs`, `curve_sim.rs`, `shock_sim.rs`, `loader.rs`.
- **`kb_sim` was planned and never created.** [01-architecture.md](../01-architecture.md) lists it
  as the fixed-step orchestrator (islands, snapshots, record/replay); that job is being done inside
  `kb_app` today.
- **wasm:** the architecture says core crates compile for `wasm32-unknown-unknown`; CI checks
  `kb_math`, `kb_ldraw`, `kb_mesh`, `kb_partdata`, `kb_connect` and `kb_mech`, not the rest.
- **Ball sinks exist** in `kb_physics` (`bins.rs`: input and sink bins for GBC modules). A goal
  zone extends this.

## 2. Target shape

```
headless crates (kb_math … kb_editor, unchanged)
  └─ kb_sim       egui-free code moved out of kb_app: model view, loader, stepping, balls,
       │          problems, motors
       ├─ kb_engine    the facade for a game: Engine/World (see §4), record/replay, deterministic
       │    └─ (separate repo) the Godot game: kb_godot (gdext GDExtension: Godot nodes over
       │                       kb_engine), scenes, art, levels, GDScript
       └─ kb_app      Studio: egui + kb_render, on kb_sim and the inner crates (E2 narrowed, §10)
```

`kb_render` stays Studio-only. Godot draws the game from meshes and poses the engine gives it.

## 3. Decisions (as answered)

| # | Decision | Answer |
|---|---|---|
| D1 | Game host | **Godot 4 via godot-rust gdext** (a GDExtension, no C ABI) |
| D2 | Rendering | Engine bakes **meshes once** (kb_mesh) and gives **per-frame poses**; Godot draws them with MultiMesh instancing. kb_render is not part of the engine |
| D3 | Simulation | **Full dynamics**: kinematics, motors and Rapier balls |
| D4 | Determinism | **Cross-platform bit-exact in game mode**: fixed step, single-threaded solve, Rapier `enhanced-determinism`. Studio keeps the fast parallel mode by default, with a toggle |
| D5 | Parts | **Full LDraw library**, so players build freely (downloaded as Studio does). Puzzles constrain with rules, not a curated palette |
| D6 | Building | **Engine does placing, snapping, connections and undo** (kb_editor + kb_connect). Godot does input, camera and gizmos only |
| D7 | Level format | **LDraw `.mpd` + `!KINEBRICK` meta**: locked scenery, ball spawn, goal zone, rules (allowed parts, budget, motors). Studio is the level editor; a solution is a plain model |
| D8 | Win logic | **In the engine (Rust)**, inside the deterministic sim. Solutions can be verified headless, and Studio can play-test levels |
| D9 | Repo layout | The engine in **this workspace**; the **Godot game in its own repo**, with `kb_godot` (moved there 2026-10-28, §18) |
| D10 | Ordering | **Extract first with Studio as the only user**, with existing tests as the safety net. The game starts on a clean API |
| D11 | wasm | **Keep it cheap**: CI checks every engine crate for wasm32 (file I/O and threads behind features). No browser build yet, but itch.io web stays possible |
| D12 | Release | **Free / hobby first.** Never "LEGO" in the name; LDraw parts credited (CC BY 2.0) |

## 4. The kb_engine API (first sketch)

One owner type for a game (kb_godot). Studio uses `kb_sim` and the inner crates directly (§10).

- **Setup:** open the LDraw library and part data; load a model or level (`.ldr`/`.mpd`); read its
  level rules.
- **Building:** place, move or remove a part; snap candidates for a part near a point; undo/redo;
  save. All are kb_editor commands, so Studio and the game share one set of rules.
- **Simulation:** `step(dt)` at a fixed rate; set motor and controller inputs; reset; mode
  `Fast | Deterministic`.
- **Snapshot (read-only, per frame):** body poses, part→body map, ball positions, motor telemetry,
  problems (jams, over-constraints), level state (`Running | Solved | Failed`).
- **Meshes:** a baked mesh per part and colour, by id, for the renderer to upload once.
- **Replay:** record inputs and verify a solution headless (the same code a level checker or CI
  would run).

## 5. Phases

| Phase | Work | Done when |
|---|---|---|
| E1 | Create `kb_sim`; move the egui-free files out of `kb_app` (§1), one module at a time | `kb_app` holds only UI; all tests pass; Studio behaves the same |
| E2 | Create `kb_engine` with the §4 facade for a game; Studio stops reaching the engine through `Deref` (narrowed 2026-10-28, §10) | The facade's tests build, edit, run and replay a model headless |
| E3 | Deterministic mode: fixed step, single-threaded, Rapier `enhanced-determinism`; a record/replay test that replays a ball run and compares a hash of the final state | Same hash on Windows and Linux CI |
| E4 | wasm CI check for every engine crate; file I/O and rayon behind features | CI green |
| E5 | Level meta: `!KINEBRICK` lines for spawn, goal zone, locked parts, rules; goal check in the sim; Studio shows level state | A test level is solved and failed headless, and play-tested in Studio |
| E6 | `kb_godot`: gdext crate with an Engine node, mesh upload to MultiMesh, pose sync, input calls | A Godot scene loads a Studio level, a ball rolls into the goal and Godot shows "Solved" |
| E7 | Game repo: building UI in Godot over the engine's snapping and undo | A player builds a solution from scratch in Godot |

E1–E4 are pure Studio refactors and are worth doing even if the game never ships. E6 is the first
real test of the idea and should come before any game art.

## 6. Risks

- **E1 is the bulk of the work.** `main.rs` is 6 100 lines, and the engine code in `kb_app` is
  probably tangled with app state (settings, selection, undo). Expect to find types that need
  splitting into a model half and a UI half.
- **Determinism versus Studio performance.** `enhanced-determinism` and single-threaded solving
  are slower. The 240 Hz / 500-ball goal applies to Studio's fast mode; puzzle levels must stay
  small enough for deterministic mode.
- **Kinematic solver determinism.** Rapier's mode does not cover `kb_mech` (least squares, active
  set, `close_loops`). Floating-point order and any HashMap iteration there must be made stable too.
  E3's cross-platform hash test is what finds this.
- **Building in a game is hard UX.** Technic-aware snapping with the full library is powerful, but
  a game player is not a Studio user. Level rules (allowed parts, budget) are the main tool to keep
  puzzles approachable.
- **LDraw library download** for a game: first launch needs the library (as in Studio). Fine for
  desktop; for a later web build it means a large download into browser storage.
- **Godot web export with a GDExtension** is still experimental in gdext; desktop first.
- **Trademark:** no "LEGO" in the name, store page or logo; describe it as compatible with brick
  parts and credit LDraw.

## 7. Not decided yet

- The game's name, art direction and level progression.
- ~~Whether a player's solution is checked against a part budget, a time limit, or both.~~ Both,
  each optional (E5, §12).
- Leaderboards or shared solutions (possible because of D4 and D8, not planned).

## 8. E1 as built (2026-10-28)

**`kb_sim`** (about 8 200 lines) is the engine layer over the headless crates:

| Module | What |
|---|---|
| `model` | `Model`: the documents and their undo stack, the flattened scene and mesh keys, connectivity, the mechanism, problems, collisions, motion ranges, the placement check, ball runs. Edits (`run_edit`, `undo_edit`, `redo_edit`), rebuilds (`rescene`, `rekey`), worker results (`on_mesh`, `poll_meshes`, `poll_conn`), stepping (`step`), saving |
| `paths` | config and cache folders, part data, LDraw library lookup |
| `loader`, `conn_view`, `overrides`, `placement`, `problems`, `connect_to` | loading, connectivity and its overrides, the placement check, problems and the *Connect to…* proposals |
| `real_motors`, `stall`, `motion`, `linkage`, `pivot`, `drag` | motors, ranges of motion, closing loops, turning on a pivot, drive drags |
| `balls`, `ball_run`, `interference` | ball runs and collisions |
| `flex_follow` | curves and shock springs following the mechanism |
| `report`, `export`, `model_lines` | headless report, posed glTF export (no GPU now), model text helpers |

**Studio (`kb_app`, 28 500 → 22 300 lines)** keeps drawing and interaction. `ModelView` holds a
`Model` plus renderer slots, colours, instance flags, selection, the diff view, the ball drawing
pool and the tools in progress (placing, transform, chain, band, curve, shock, pivot).
`OrbitCamera` moved to `kb_math` so engine tests need no GPU.

**Verified:** unit tests, and `cargo xtask regress` plus `--report` runs on the regression models
built before (`d881a2c`) and after: the same checks pass and fail (6 and 6; the 6 failures exist
before the split too), and the reports and console output match apart from timings.

**Left for E2** (the facade will settle these):

- `ModelView` derefs to `Model`, so Studio code still reads `m.mech`, `m.conn`, … through it. E2
  replaces that with the facade's API; `Model`'s fields are all `pub` until then.
- `paths` names the app folder `Kinebrick Studio`; a game needs its own.
- The ball pour flow (pick where to pour, adjust the boxes) and the tool sessions (`chain_ui`,
  `band_ui`, `curve_ui`, `shock_ui`, `view/place.rs`, `view/transform.rs`) still mix model work
  with drawing. The geometry they use is in `kb_editor` already; the game needs the placing
  (`view/place.rs`) part first.
- `headless.rs` (Studio's CLI with screenshots) and `edit_script.rs` stay in Studio; they drive a
  `ModelView`.

## 9. E4 as built (2026-10-28)

Every engine crate already compiled for `wasm32-unknown-unknown`; CI now checks `kb_collide`,
`kb_physics`, `kb_electric`, `kb_editor` and `kb_sim` too. Not done, because no browser build is
planned yet (D11): putting `std::thread` workers and file access behind features. They compile for
wasm32 but fail at run time there (a thread spawn panics), so a web build starts with that.

## 10. E2 as built (2026-10-28), narrowed

**Scope change:** Studio keeps using `kb_sim` and the inner crates directly. It is a power tool
(islands, joints, solver state, every editing helper), and pushing all of that through a facade
shaped for a game would be a large rewrite for little gain. `kb_engine` is the game's API.

- **`ModelView` no longer derefs to `Model`.** Studio code says `view.model.mech` and so on; the
  compiler found every use (about 400, rewritten mechanically). `Model`'s fields stay `pub` because
  Studio reads them.
- **`kb_engine`** (`Engine`, `World`), all on the caller's thread, with no workers:
  - *Setup:* `Engine::open` (library, part data, mesh cache), `load`, `from_text`, `new_world`.
  - *Parts and meshes:* `parts()` (name, mesh index, colour as RGBA, rest pose), `mesh(key)`
    (Normal LOD, baked once).
  - *Building:* `add_part`, `move_part`, `remove_part`, `undo`, `redo`, `save`, `text`; each edit
    rebuilds the scene, new meshes, connectivity and mechanism before it returns.
  - *Running:* `play`, `pause`, `drive(part, rpm)`, `set_motor_scale`, `reset`, `step(dt)` in whole
    1/240 s steps (the remainder carries over), `start_balls` (the model's `BALLSOURCE`/`BALLSINK`
    lines), `drop_ball`, `snapshot()` (time, part poses, balls, delivered, escaped), `problems()`,
    `free_dof()`.
  - `model()` gives the `kb_sim::Model` underneath for anything the facade does not cover yet.
- **Tests:** a temporary library (box, floor, ramp, tray) covers load, edits with undo/redo,
  missing parts, stepping and balls. An ignored test on the real library checks that a driven
  24-tooth gear turns an 8-tooth gear three times as far.
- **Not in the facade yet:** snapping candidates (D6). `kb_editor::snap` works in screen space
  with a `View`, and the game's building UI (E7) will decide the shape of that call. Also not yet
  in it: *Real motors* (the facade runs motors at their set speed), the placement check, and
  helpers (chains, bands, curves).
- Regression runs (`cargo xtask regress`) after the change: the same 6 pass and 6 fail as before E1.

## 11. E3 as built (2026-10-28)

- **`deterministic` feature**, on by default in `kb_engine`:
  - `kb_math/deterministic`: `kb_math::det::Det` (`x.dsin()`, `dcos`, `datan2`, …) uses `libm`,
    and glam's `libm` feature is on.
  - `kb_physics/deterministic`: Rapier's `enhanced-determinism`.
  - Engine crates (`kb_mech`, `kb_connect`, `kb_mesh`, `kb_partdata`, `kb_sim`, `kb_editor`) call
    `Det` instead of `f64::sin` and friends; without the feature it is the platform's function, as
    before. `sqrt` and arithmetic are exact in IEEE 754 and need nothing. Rust does not fuse
    multiply-adds unless asked, so optimisation level does not change the bits (checked: debug and
    release give the same hashes).
- **Studio** builds with `cargo build -p kb_app`, which leaves the feature off (the release workflow
  builds that way). Building the whole workspace turns it on for everything, because Cargo merges
  features across the build. `cargo test --workspace` relies on that.
- Rapier runs single-threaded (its `parallel` feature is off). In the step path, the hash maps in
  `kb_mech` and `kb_physics` are only looked up, never iterated, so their random order does not
  matter.
- **Record and replay:** `World::input(Input)` applies and records `Play`, `Pause`, `Reset`,
  `Drive`, `MotorScale`, `StartBalls` and `DropBall` with the step they came at. The public
  shorthands go through it. `World::recording()` holds the model's text since it was last built
  and the inputs. `Engine::replay` plays one back. `World::state_hash()` is FNV-1a over the bits of
  the clock, the mechanism (`t`, `q`, `qd`, poses) and the balls (poses, delivered, escaped).
- **Golden hashes** (only checked when the feature is on):
  - `kb_mech`: a four-bar and a gear train, 2 s.
  - `kb_engine`: 12 balls down a ramp into a tray, 3 s, and its replay.

  On Windows they are stable across runs, in debug and in release.
- **Cross-platform check (E3's done-when), 2026-10-28:** Windows 11 and Ubuntu (WSL 2, x86_64,
  Rust 1.99.1) give the same two hashes, at commit 7cd28af. CI no longer runs in this repo, so the
  check is by hand, on Linux:

  ```
  cargo test --locked -p kb_mech -p kb_engine
  ```

  Naming `kb_engine` turns the `deterministic` feature on; `-p kb_mech` alone leaves it off and
  skips the hash checks. If a platform gives other hashes, look first at the `kb_mech` test
  (solver maths), then `kb_engine`'s (Rapier).
- **Not done yet:** macOS (and ARM) and wasm32 runs, and hashes for a real-library model.

## 12. E5 as built (2026-10-28)

**Level lines**, in the level's main file (the help topic `levels` has the same):

```
0 !KINEBRICK LEVEL name="Over the wall" balls=3 time=30
0 !KINEBRICK BALLSOURCE x=-200 y=-160 z=0 count=3          (spawn: the existing ball lines)
0 !KINEBRICK BALLSINK x=200 y=-20 z=0 size=60,40,60        (goal zone)
0 !KINEBRICK RULE parts=3001.dat,3647.dat budget=12 motors=0
0 !KINEBRICK LOCKED BEGIN
(scenery)
0 !KINEBRICK LOCKED END
```

- **Spawn and goal reuse `BALLSOURCE` and `BALLSINK`**, so a level is a ball run with a goal, and
  Studio's ball tools (pick, adjust, colliders) work on levels unchanged.
- **The player's parts** are every part outside `LOCKED` blocks (a submodel placed inside one is
  locked whole). A solution is the level file with the player's lines added: a plain model.
- `balls` defaults to 1 and `time` to 60 s; each rule left out is no limit. `RULE` and `LOCKED`
  without a `LEVEL` line, and unknown keys, are warnings.

**`kb_sim::level`**: `parse(scene)`, `Level::{is_locked, player_parts, refuse_part, rule_breaks,
judge}`, `total_balls`, `motor_instances`. `judge(t, meters, total, breaks)` is a pure function of
the feeder's meters:

- **Solved** when the `balls`-th delivery time is within `time` (`Solved { at }`).
- **Failed** when the model breaks a rule, when time runs out, or when the sources' `count` minus
  the balls lost (off the model, or spilled onto the table outside a bin) is below `balls`.
- **Running** otherwise.

**`kb_engine`**: the goal check runs in `tick()`, inside the deterministic step, and latches once
decided. `level()`, `level_warnings()`, `is_locked()`, `rule_breaks()`, `level_state()`
(also in `Snapshot::level`) and `play_level(limit)`, which starts the balls and motors and steps
until the run is decided. Edits respect the level: `add_part` refuses parts the rules do not allow
and parts over the budget; `move_part` and `remove_part` refuse locked parts. A decided run adds
to `state_hash` (an undecided one adds nothing, so the E3 golden hashes stand).

**Studio** is the level editor: locked parts stay editable. The Balls panel shows the level's
name, goal, locked parts and rules, any rule broken, and while the balls run *Running*, *Solved
in N s* or *Failed: why* (full text on hover). Loop and batch runs are not judged.

**Delivered balls stay in the goal** (added after E6): with `Feeder::keep_delivered` a ball that
reaches a sink is counted once and left where it is; the jam, spill and escape checks skip it.
Levels turn it on (not in loop mode). `kb_engine`'s `Snapshot::balls_delivered` and the ball
run's `Frame::delivered` flag them: Studio draws a level's balls orange and delivered ones bright
green, and Godot the same.

**Kept sinks are boxes, and settled balls are frozen.** With `keep_delivered` each sink gets a
floor and four walls (`kb_physics::box_slabs`, 4 LDU thick, outside the zone, open at the top),
so a level's goal is a box to drop balls into, not a zone to roll through. A delivered ball is
damped hard (6/s) and, once slower than 0.01 m/s for 0.25 s, turned into a fixed body: it costs
nothing to simulate and others can rest on it. `World::goal_walls()` gives the slabs; Godot draws
them see-through green. `first_slope.ldr` changed to suit: a locked pillar under the drop, the
slope goes on top of it, and the balls roll off its low end into the goal box.

**Tests:** `kb_engine` has a level on the temporary library (a locked tray, a ramp allowed):
read with its rules, locked parts refused, fails when the balls are lost or time is up, a hand
edit that breaks the rules fails, and with the ramp it is solved and its replay agrees. An ignored
test on the real library checks `tests/models/levels/first_slope.ldr` (a baseplate; place the 10°
slope brick 4515 under the drop): it fails as shipped and is solved with the slope.
`first_slope_solved.ldr` is that solution, for play-testing.

**Play-tested in Studio** with
`kinebrick-studio tests/models/levels/first_slope_solved.ldr --simulate --play-balls steady`:
*Solved in 2.23 s*; the unsolved level shows *Failed: Time is up: 0 of 3 balls arrived in 6 s*.

**Not done yet:** a help clip for `levels`; Studio does not draw locked parts differently; the
game will want a part count and motor count per rule as it builds (the facade gives
`rule_breaks()` after each edit).

## 13. E6 as built (2026-10-28)

**`kb_godot`** (`crates/kb_godot`): a `cdylib` on gdext (`godot` 0.5.5, `api-4-7`, so Godot 4.7 or
later). One class, **`KinebrickWorld`** (a `Node3D`):

- **Exports:** `level` (a model or level; `res://` paths work, including ones outside the
  project), `library` (empty: the installed one), `metres_per_ldu` (0.01), `speed`, `autoplay`
  (start the balls and motors once open).
- **Drawing (D2):** each engine mesh becomes one `ArrayMesh` in a `MultiMesh` with an instance per
  part that uses it. A small spatial shader picks each vertex's fixed colour, or the part's colour
  (instance custom data) where LDraw says to inherit it. A child `LDraw` node turns LDraw space
  (LDU, -Y up) into Godot's (a half turn about X and the scale), so poses go in unconverted. Front
  faces are turned over for Godot's winding. Balls are one more `MultiMesh` of spheres.
- **Running:** `_physics_process` steps the engine by `delta * speed` and sets every part's pose
  and the balls. Functions for GDScript: `open`, `play`, `pause`, `is_playing`, `reset`,
  `start_balls`, `drop_ball`, `drive`, `set_motor_scale`, `time`, `delivered`; building:
  `add_part`, `remove_part`, `undo`, `redo`, `part_count`, `is_locked` (an edit redraws the model);
  the level: `level_name`, `level_state` (`running`, `solved`, `failed`), `level_detail`,
  `rule_breaks`, and the signal `level_state_changed(state, detail)`.
- **Not in it yet:** snapping (E7 decides its shape), translucent faces (drawn opaque), edges, and
  redrawing only what an edit changed.

**Demo project** (`crates/kb_godot/demo`): a camera, a sun, the world opening
`tests/models/levels/first_slope_solved.ldr` with `autoplay`, and a label with the level's state.
`main.gd` takes `--level=`, `--shot=<png>` (when decided: print the result, save the view and quit,
exit code 0 if solved) and `--shot-at=<s>`. The `.gdextension` loads the workspace's release build
for both editor and export (the engine is too slow unoptimised).

```powershell
cargo build -p kb_godot --release
& "C:\Program Files\Godot\Godot_v4.7.2-stable_win64.exe" --path crates\kb_godot\demo --import   # once
& "C:\Program Files\Godot\Godot_v4.7.2-stable_win64.exe" --path crates\kb_godot\demo
```

**Done-when, checked 2026-10-28** (Godot 4.7.2, Windows, Vulkan): the scene loads the Studio level,
the balls roll down the slope into the goal, and Godot shows *Solved! Solved in 2.23 s*, the same
time Studio and the headless test give. With `--level=` set to the unsolved level, it shows
*Failed: Time is up: 0 of 3 balls arrived in 6 s*.

## 14. First building demo (2026-10-28), towards E7

(The building scene has since moved to the game repo, §15; the engine's demo is the E6 scene
again.) The demo project's main scene was **`build.tscn`**: the level `tests/models/levels/stairway.ldr`
(balls drop on a locked tower; the goal box is across the baseplate; slope bricks and bricks,
budget 10), and a building UI in GDScript (`build.gd`):

- A palette of the level's allowed parts (with their library titles; keys 1-9), the budget used,
  the rules broken, and the run's state.
- The chosen part follows the mouse as a ghost: blue where it can go, red where it cannot, with
  the reason (budget used up, it would go into another part). Left click places it; Q/E turn it.
- The part under the mouse is outlined: orange if the player placed it (right click, X or Delete
  removes it), faint white if it is the level's. Clear removes all the player's parts; Ctrl+Z/Y
  undo and redo; Space runs or stops (stop resets the balls and the mechanism).
- Right drag (or middle drag) orbits, W A S D or the arrows pan, the wheel zooms, F resets the
  view.
- `--preview=<png>` builds the solution plus a brick in the open, points the mouse at that
  brick's side and saves the view (the outline and the ghost beside it).

**Placement is in the engine** (`kb_engine::World::pick`, `placement`, `overlaps`, `part_box`), so
it can be tested headless. A ray meets the first part's triangles (its box first, to skip it
fast). A part goes on a face that looks up, or on the studs (a hit on a stud's side counts as the
top), on the next plate line (8 LDU) under the hit; or, on a side face, beside the part, touching
that side and standing on what the part stands on. It turns in quarter turns and moves in whole
studs so its studs sit on the stud grid of the part it meets. `overlaps` compares boxes without
the studs and 1 LDU smaller, so touching parts and studs going into the part above are fine. That works in the base part's own frame (so
it follows turned parts too): a part an even number of studs across has its studs half a stud off
its middle, an odd one on it, and the new part's middle goes where the two grids agree, nearest
the hit. This is a stand-in for D6's connection-aware snapping, which E7
still has to bring to the game.

**Physics fix found on the way:** balls rolling on a flat slope drifted sideways about 10°,
knocked by the edges between a surface's triangles. Ball-world trimeshes now use parry's
`FIX_INTERNAL_EDGES_TWO_SIDED`; the balls roll straight. The E3 golden hashes did not change.

**Checked:** `godot --path crates/kb_godot/demo -- --auto-build --shot=out.png` places the Stairway
solution by pointing straight down at six spots a few LDU off on purpose (the same placement as a
click; the parts snap onto the studs, it stacks the
bricks and puts the slopes on top), runs it and prints *Solved in 2.53 s*. An ignored real-library
test in `kb_engine` checks the level fails as shipped and is solved by the same parts.

`main.tscn` (the E6 autoplay scene) still runs with `godot --path crates/kb_godot/demo res://main.tscn`.

## 15. The game in its own repo (D9, 2026-10-28)

**`kinebrick-puzzle`** (working name; local only for now, no GitHub repo yet) is the game:
Godot 4.7 project, GDScript and levels. It uses this workspace only through `kb_godot`:

- `tools/build-extension.ps1` builds `kb_godot` here in release, copies the library to the game's
  `bin/` and this workspace's `data/` (without `help/` and `examples/`, about 6 MB) to `bin/data`,
  and writes the engine commit to `engine.txt` (committed there; `bin/` is not).
- `KinebrickWorld.data` (default `res://bin/data`) points the engine at that copy
  (`Engine::open_with_data`), so the game does not depend on finding this checkout.
- Levels are read with `KinebrickWorld.open_text` (from `FileAccess`), which also works for files
  packed into an export. `LEVEL hint="…"` gives the player a line; `level_goal()` gives name,
  hint, balls and time.
- Scenes: a level menu (best times from `user://progress.cfg`) and the level scene (the building
  UI of §14, moved there and made level-agnostic; Esc goes back). `levels/` holds the levels,
  `solutions/` a solution for each; `tools/check-levels.ps1` plays every solution and fails if one
  no longer solves its level.
- Checked: both solutions solve (*Solved in 2.28 s*, *2.53 s*); the unsolved levels fail.

The engine's own demo (`crates/kb_godot/demo`) is back to the E6 scene (`main.tscn`): it is the
extension's smoke test, not the game.

## 16. Android (2026-10-28)

`kb_godot` builds for Android unchanged: `cargo ndk -t arm64-v8a -t x86_64 -P 24 build -p kb_godot
--release` (NDK r27c, the Rust targets `aarch64-linux-android` and `x86_64-linux-android`). The
libraries are about 130 MB with the release profile's debug info and 13 MB stripped
(`llvm-strip --strip-debug`, done by the game's `tools/build-extension.ps1 -Android`).

The engine needed one change: **`Engine::open_in(library, data, cache)`**, so an app gives it its
own folders (a phone has no settings folder, and a game ships its own parts and part data);
`kb_godot` has `library`, `data` and `cache` (default `user://cache`). The game bundles the LDraw
files its levels use (about 300 KB) and copies them and the part data to `user://` on start.

Checked on the Android emulator (Pixel 8, API 35, x86_64): the menu, a level loaded from the
bundled parts, tapping to place a part on the tower, and a run of the balls. Android uses Godot's
Compatibility renderer (the emulator's Vulkan does not present frames). Not checked yet: a real
phone (arm64), and the E3 hashes on ARM.

## 17. Technic snapping in the game (2026-10-28), D6

The game now snaps as Studio does: **`World::snap_placement(part, quarter_turns, camera, cursor)`**
runs `kb_editor::snap::candidates` (Studio's connection-first snapping) with a
**`kb_engine::Camera`** (the game's view-projection in LDraw space, viewport size and eye) as its
`View`. Pins go into holes, axles through holes and into motors, gears onto axles, studs onto
anti-studs; with nothing in reach the part goes on the grid (§14).

- The fixed connectors (`SnapWorld`) are built once per edit; the part being placed and the
  connector it last snapped to are kept, so an axle slides in its hole as in Studio.
- Hidden connectors: there is no depth buffer, so connectors more than 15 LDU behind the surface
  under the cursor are hidden (pointing at a brick leaves out the baseplate's studs under it).
- Orientation: unlike Studio's hover (`keep_orientation`), parts turn to fit, since the game
  only has quarter turns about the vertical. Studs still need the part to face the right way.
- `kb_godot::snap_placement(part, turns, camera, cursor)` builds the camera from the `Camera3D`
  (with `get_camera_transform`, which includes `h_offset`). Overlaps are only checked when the
  part does not connect (an axle through a beam is meant to overlap it).

Fixed on the way:

- **Motor outputs** (connectors that spin) were left out of snapping, so nothing could be put in a
  motor, in Studio either. They count now.
- **Moving bodies passed through balls** since the internal-edge fix (§14): on kinematic
  trimeshes it lost their contacts. It now applies only to the fixed frame.

**The Paddle level** (`tests/models/levels/paddle.ldr`, the game's `03-paddle.ldr`): balls land in
a trough beside a PF M motor and stay; an axle in the motor and a thin liftarm on the axle sweep
them out into the goal. A real-library test builds that solution through `snap_placement`
(pointing at the motor's output, then at the axle) and checks it is solved; the game's
`--point-at=x,y,z --choose=N` shows the ghost snapping at a point.

**Building controls (added after):** `snap_placement` takes `roll` (quarter turns about the
connection, Studio's roll) and `choice` (which of the fits at that spot, best first, Studio's
`Tab`) and reports `choices`. `World::focus()` is the box a view should frame: the parts but the
baseplate (and anything wider than 20 studs), the goal boxes and the ball sources. The game:
Tab / Shift+Tab cycle the fits (back to the best when the pointer moves on), R rolls, G or a left
drag from a placed part picks it up to move it (it is out of the model while carried; Esc puts it
back), each level opens framed on its focus (F returns there), and touch has Roll, Next fit and
Move buttons.

**Not done yet:** Studio's `Shift+Tab` (the part's other connector) and tipping parts over;
motors other than the PF M are untested in the game.

**Part counts and the game's look (added after):** `RULE parts=` takes a count per part
(`parts=4515.dat:3,3001.dat:4`, a part without one has no limit of its own); `Level::limit`,
`Level::player_counts` and the engine's `add_part` and `rule_breaks` enforce them, and Studio's
level panel shows them. The levels use counts instead of a budget. `kb_godot` has
`part_limits()`, `player_counts()` and `part_preview(part, colour)` (a part on its own, centred,
for a picture). The game's level screen is now a goal card, a status card with a round play /
stop button, and a tray of part cards (a picture rendered once per part in its own SubViewport,
the name, how many are left) with the tools beside it; the controls are behind `?`.

## 18. kb_godot moves to the game repo (2026-10-28)

`kb_godot` and its demo project left this workspace for the game repo (`kinebrick-puzzle/kb_godot`),
before the engine work merged into `main`. The engine stays free of any game engine: `kb_engine` is
the boundary, and each front end brings its own binding (a Bevy or web game would write one the
same way). Godot and gdext updates (gdext follows Godot's API version) then touch only the game,
not Studio's CI or lock file.

- The crate depends on `kb_engine`, `kb_ldraw` and `kb_mesh` by path (`../../gbc-workshop`), is
  its own workspace with this workspace's profiles, and started from this workspace's
  `Cargo.lock`, so the engine's dependencies (Rapier above all, for the state hashes) are the same
  versions. Update the two together.
- The game's `tools/build-extension.ps1` builds it there (desktop and `-Android`) and still stamps
  `engine.txt` with this workspace's commit.
- The E6 demo project is gone; the game replaces it. §13–§17 describe paths as they were.
- The level models in `tests/models/levels` stay: they are `kb_engine`'s real-library test
  fixtures (the game's `levels/` are its own copies).
