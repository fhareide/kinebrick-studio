# Plan: swing-arm gears (one-way drives and reversers)

Status: **built** 2026-10-25 (see §6). Spec: [S05](../specs/S05-mechanism-solver.md) §4, *Non-fixed axes*
(a section *As built: swing gears* is added with this plan).

## 0. What and why

A **swing gear** is a gear on an arm that pivots freely on the shaft that drives it. Turning the
shaft drags the arm round with it, until the gear on the arm meets a gear in the frame and drives
it. Turned the other way, the arm swings out and the frame gear stops. GBC modules use this as
**reverse-polarity protection**: a motor connected backwards cannot drive the module backwards.
With a gear on each side of the arm it becomes a **reverser**: the output turns the same way
whichever way the motor turns.

The solver cannot run any of this today. Trevor Popiel's *Pacer 2.2* (`pacer_version_2.2_new_steps.io`,
custom group *Flip Clutch*) shows both failures:

1. **The arm is modelled off mesh.** Studio has the arm at exactly 45°. The 20T on the arm is then
   42.5 LDU from the gearbox 12T, and a mesh needs 40 (the mesh test allows 1 LDU,
   `kb_connect/src/gears.rs`). Nothing meshes, and the motor turns only its own 12T and the 20T.
   The arm's axle is also 2 LDU off its holes; the placement check already proposes that snap.
2. **In mesh, the arm spins.** With the arm turned 3.6° into mesh and the snap accepted (a scratch
   copy), the gearbox joins the motor's train. But at 30 rpm on the motor shaft, the arm turns at
   −19 rpm and the gearbox output at about 1.5 rpm. The planet-to-gearbox mesh has no body in which
   both axes stand still, so `find_carrier` falls back to the common ancestor (ground). That row
   leaves the arm free, and least motion (S05, *As built: least motion*) prefers to move the light
   arm over the heavy gearbox.

The real arm is held by tooth contact: the centre distance fixes its angle while it drives. That
constraint is one-sided (the teeth can only push the gears apart) and depends on the direction of
drive. That is what this plan adds, for the swing-arm case only. General gears on moving axes (two
linkage arms) stay out of scope, apart from the diagnostic in §2.5.

## 1. Facts this plan rests on (surveyed 2026-10-25)

- **Pacer 2.2:** M-motor output at (y −94, z −145.3), axis X. Its 12T double bevel (32270) is the
  **sun**; two 1×3 thin liftarms (32523) pivot on the same axle and are the **arm**; a 20T double
  bevel (32269) on a 3L axle in the arm is the **planet** (arm length 40 LDU). The **target** is
  the 12T on *Gearbox Axle 3* at (y −94, z −85.3), 59.7 LDU from the sun. The mesh angle is 41.4°
  above the sun–target line, against 45° in the model.
- **Why the arm turns with the shaft:** the sun's tooth force on the planet acts along the sun's
  surface direction at the contact, so its moment about the pivot turns the arm the same way as the
  sun (plus pivot friction, same sign). So the arm swings in the sun's direction, relative to the
  arm's parent.
- **The pieces are already there:** couplings carry their carrier; drivers prescribe a coordinate's
  speed (`driver_rows`); islands are rebuilt by `rebuild_islands`; `Origin` names a conflicting
  constraint. The headless `KB_GEAR_REPORT` prints near pairs with their centre distances.

## 2. Design

### 2.1 Detection (at `Mechanism::build`)

A coupling S–P is a **swing candidate** when all of these hold:

1. Its carrier is a body A (the arm) with a revolute coordinate, whose axis is the sun's axis
   (`same_as`, 0.5 LDU), and the planet's axis stands still in A.
2. Nothing else holds A: no other coupling, loop closure, driver or motor touches A, apart from
   bodies rigid with or turning on A (the planet and its axle). An arm on a linkage is not a swing.
3. There is at least one **target**: a spur-capable gear on a body B (not S, P or A) whose axis is
   parallel to the pivot, overlaps the planet's face width axially, and stands still in A's parent.
   The planet centre runs on a circle of radius R about the pivot. The target angles θ are where
   `|c_P(θ) − c_T| = r_P + r_T`: zero, one or two per target gear.
4. A target angle counts only within the **reach** of the modelled pose: |θ| ≤ 40° by default.

Each target angle gets an **engage direction**: the sign of arm rotation that closes the gap at
that angle (minus the sign of d|c_P − c_T|/dθ). There is at most one target per direction, the
nearest. One target makes a **one-way swing**, and one in each direction makes a **reverser**.

If connectivity already found a mesh between P and a target (an arm modelled exactly in mesh),
that coupling is handed over to the swing and left out of the ordinary rows.

Gear features in world space: make `kb_connect`'s world-gear pass public (a small `world_gears`)
so the mechanism doesn't repeat the transforms.

### 2.2 State and rows (per step, before `solve_velocities`)

```
SwingGear { arm, sun_coupling, targets: [Option<Target>; 2] (by direction),
            state: Held | Swinging { to } | Engaged(dir) | Clear(dir),
            q_clear: [f64; 2] }
Target    { body, gear: (part, feat), angle: q_arm, ratio, carrier }
```

- **Sun speed relative to the arm's parent**, about the pivot: ω_rel. While |ω_rel| is below a small
  threshold, the state stays as it is. At load the state is `Held`, and the arm stays where it was
  modelled.
- **Target direction** d = sign(ω_rel). If there is a target in direction d, the arm swings to it
  (`Swinging`) and then `Engaged`. If not, it swings to its **clear angle** in that direction and
  waits there (`Clear`). The clear angle is where the planet's tips clear the other target by one
  tooth depth (centre distance r_P + r_T + 6 LDU), or 15° from the modelled pose if there is no
  target on that side.
- **Arm rows:** the arm's coordinate is prescribed in every state, so it never shows up as free
  freedom again. `Swinging` moves it at |ω_rel| (the arm keeps pace with the sun) until it reaches
  the angle. `Engaged` and `Clear` pin it there, with a position term like a driver's.
- **Mesh row:** only while `Engaged`: the ordinary Willis row between P and the target, with
  carrier = A's parent. That row is exact, because A is pinned.
- **Islands:** a state change adds or drops a mesh row, so it calls `rebuild_islands`. That happens
  rarely (on direction changes), not every step.
- **Reversal while engaged:** ω_rel flips, the mesh row drops in the same step, and the arm swings
  away. Kinematically the output stops dead, which is the protection.

### 2.3 Diagnostics and reports

- `Origin::Swing(i)` for a conflicting swing row (an engaged train that jams names the swing).
- A problem of severity info: *Swing gear: drives `<target>` when `<sun>` turns ±*. It gets a
  caution when the modelled pose is more than 1 LDU off mesh ("closed by the solver, 2.5 LDU").
- The test pass record and table get `swing_gears` (count) and the verdict note `one-way` when a
  motor ran the wrong way for an engaged swing.
- Headless: `KB_SWING_REPORT` prints each swing (arm, sun, targets, angles, state over time).
  Add `--reverse` to `--drive motors` to run the motors backwards.

### 2.4 UI

Nothing new to build: the arm visibly swings and the train runs. The problems list shows the info
line, and focusing it highlights arm, planet and target.

### 2.5 The general case: a diagnostic only

When `find_carrier` falls back to the common ancestor without both axes standing still in it (the
root cause of the −19 rpm arm), the coupling is now marked `carrier_exact: false`. If such a
coupling is not taken over by a swing, the problems list gets the S05 warning *Gear mesh on moving
axes: approximate*. No solver change for those.

## 3. Tests

Synthetic fixtures in `crates/kb_mech/src/tests.rs`, built through the real connectivity pipeline
like the existing ones: a frame, a sun shaft, an arm turning on the sun shaft (round holes), a
planet shaft in the arm, and target shafts in the frame.

- `swing_gear_drives_forward`: target modelled 2.5 LDU off mesh. Sun at +30 rpm, then the target
  turns at −30·T_S/T_T rpm (sign through the planet). The arm settles at the mesh angle (centre
  distance r_P + r_T ± 0.1) and stays there.
- `swing_gear_stops_in_reverse`: sun at −30 rpm. The target stays still, and the arm goes to its
  clear angle and stays.
- `swing_gear_reversal_mid_run`: +30 for 1 s, then −30 for 1 s, then +30. Engaged, clear, engaged,
  with the target phase continuous (no jump on re-engagement beyond one tooth).
- `swing_gear_modelled_in_mesh`: the same results when the arm is modelled exactly in mesh (the
  connectivity mesh is handed over, not doubled).
- `swing_reverser_keeps_direction`: two targets that drive a common output. The output turns the
  same way for +30 and −30.
- `arm_on_a_linkage_is_not_a_swing`: the arm is also pinned to a link. No swing, same rows as
  today.
- The existing planetary and differential tests stay green (a driven carrier is not a swing).
- **Pacer 2.2 check** (headless, by hand, recorded in the status below): forward, the gearbox
  output turns at motor speed times its ratio and the arm holds its angle; with `--reverse` the
  gearbox is still.

## 4. Decisions (recommendations marked)

- **A. Where detection lives:** in `kb_mech` at build, using gear features from a public
  `kb_connect::world_gears`. *Recommended*: whether something is a swing depends on the body tree
  (pivot, carrier, what else holds the arm), which only the mechanism knows. The alternative is a
  wider tolerance in `kb_connect`'s mesh test. That would mesh the Pacer but bring back the
  spinning arm, and it would add false meshes elsewhere.
- **B. Swing speed:** the arm keeps pace with the sun (|ω_rel|). *Recommended*: the visual is right
  and it needs no tuning. Dynamics (S06) can replace it with friction torque later.
- **C. Start state:** `Held` at the modelled pose until the sun first turns. *Recommended*: loading
  never moves parts.
- **D. Reach:** 40° from the modelled pose. *Recommended*: wide enough for a sloppy Studio pose and
  narrow enough not to grab a gear on the far side of the arm. It can become a setting if a model
  needs more.
- **E. Out of scope:** gravity on a stopped arm (it stays where it was last), collisions while
  swinging (interference check, not the solver), gears on two moving arms (only the diagnostic in
  §2.5), and clutch slip (S06).

## 5. Tasks

| Id | Task | Depends on | Done when |
|---|---|---|---|
| SG0 | `kb_connect::world_gears` made public; `Coupling.carrier_exact`; the *moving axes* problem (§2.5) | — | the Pacer as loaded lists the warning on the planet–gearbox pair; no other test-pass changes |
| SG1 | Swing detection (§2.1): `Mechanism.swings`, targets with angles and directions, connectivity meshes handed over; `KB_SWING_REPORT` | SG0 | the Pacer reports one one-way swing with its target at 41.4° (±0.5°); the fixtures detect one swing, or two targets for the reverser, or none for the linkage arm |
| SG2 | States and rows (§2.2): prescribed arm rows, the engaged mesh row, state changes with island rebuild, `Origin::Swing` | SG1 | the §3 fixture tests pass; existing `kb_mech` tests pass |
| SG3 | Headless `--reverse`; problems info and caution lines; report record and test-pass column | SG2 | Pacer: forward drives the gearbox, reverse leaves it still (recorded below); a test-pass rerun shows no regressions except intended changes |
| SG4 | S05 section *As built: swing gears*; the roadmap line | SG3 | docs match the code |

**Suggested order:** SG0 → SG1 → SG2 → SG3 → SG4.

## 6. Status

Check copies of the Pacer (scratch, not in the repo): as loaded, the arm's 3L axle is 2 LDU off its
holes, so the 20T floats and is turned about its own axis; nothing can be a swing until that snap
(placement check proposal 0) is accepted. The checks below use `--snap-all` of the model
(*snapped*: arm at 45°, 2.5 LDU off mesh) and that copy with the arm, axle and 20T turned 3.6° into
mesh (*in mesh*). Baseline, *in mesh*, motor shaft at 30 rpm: arm −19.31 rpm (relative to the
shaft, on which it pivots), gearbox output +1.51 rpm. *Snapped*: the motor shaft turns alone, and
the arm, an undriven island whose coordinate is relative to the shaft, turns with it.

- **SG0 done.** `kb_connect::world_gears` (and `WorldGear`) public; `Coupling.carrier_exact`;
  warning *Gear mesh on moving axes: approximate*. *In mesh*: the warning names the 20T and the
  gearbox 12T; *snapped* and as loaded: no warning.
- **SG1 done.** `kb_mech::swing` (`Mechanism.swings`, `SwingGear`, `SwingTarget`); connectivity
  meshes between a planet and its targets are handed over; `KB_SWING_REPORT` lists the swings.
  *Snapped*: one one-way swing, target the 12T on *Gearbox Axle 3*, at +3.60° from the model and
  41.40° from the sun–target line, 2.50 LDU off mesh as modelled, engaged when the motor shaft turns
  forward (+); clear angle −5.02°. *In mesh*: the same swing at −0.01°, its mesh handed over. As
  loaded (axle not snapped): no swing. Fixtures: one swing (one-way), two targets (reverser), none
  (arm tied to the frame by a link).
  - Differs from the plan: the Pacer's arm is two 1×3 beams, each its own body on the motor axle,
    tied by the planet's axle (a loop joint). The second beam is a *partner* that swings with the
    arm (loop joints from the arm to a body turning on the pivot are allowed). The arm's parent is
    the motor shaft, not the frame, so angles and the mesh row's carrier are taken relative to the
    *base*: the first ancestor past bodies turning about the pivot.
- **SG2 done.** `SwingState` per swing; `swing_rows` (the arm row in every state, the mesh row
  only while engaged), part of island linking, rank, the velocity solve, the loop projection and
  `conflicting_constraints` (`Origin::Swing`). Each step: solve, update the states from the sun's
  speed relative to the base (rebuilding islands on a change, so a reversal drops the mesh row in
  the same step), integrate, pin arms that reached their goal (the projection puts them exactly on
  it), rebuild. `reset` holds the arms again. The §3 fixture tests pass, and the existing ones.
  *Snapped*, motor shaft driven at 30 rpm: the target 12T turns at +30.00 rpm, the gearbox train
  with it (*Gearbox Axle 1* −1.11 rpm), and the arm at −30.00 rpm relative to the shaft, i.e. still
  in the frame. *In mesh*: the same numbers.
  - Differs from the plan: the swinging row is `θ̇_arm = sign(goal − θ)·|θ̇_sun|`, linear because
    the state's direction is the sun's, so the arm keeps pace exactly without a lag of one step.
    The mesh row's carrier is the base (see SG1). A driven arm (a user driver) has no swing rows.
  - Fix found in SG3: an arm turning on the sun shaft keeps pace with a row that names only its own
    coordinate, so arm and planet split off as a *locked* island while swinging and the arm was
    put on its angle one step late. The swing now always links the sun's coordinates into its
    island (test: no locked island while swinging, the arm on its angle in the step it engages).
- **SG3 done.** Headless `--drive motors --reverse` (`Mechanism::reverse_drivers`);
  `KB_SWING_REPORT` also logs state changes while stepping and each swing's state, arm angle and
  target speed at the end. Problems: info *Swing gear: drives `<target>` when the motor runs
  forwards* (or `<sun>` turns ±), with the caution *modelled 2.5 LDU off mesh; closed by the
  solver*; new severity `Info`. Report: `swing_gears`, `swings_clear`; test pass: a *Swing gears*
  column and the verdict note *one-way*.
  - Pacer, motor at its no-load 220 rpm, 2 s. *Snapped*, forward: engaged in the first step, the
    arm at +3.60° from the model, 41.40° from the sun–target line, still in the world; the target
    12T at +220.00 rpm, the gearbox output (*Gearbox Axle 1*) at −1/27 of it (−8.15 rpm; at 30 rpm
    on the motor shaft: target +30.00, output −1.11). `--reverse`: clear in the first step at
    −5.02°, target +0.00 rpm, the gearbox train an idle island. *In mesh*: the same, the arm at
    −0.01° forward and −8.63° (clear) in reverse. Before (baseline, *in mesh*, 30 rpm): arm −19.31
    rpm relative to the shaft, output +1.51. As loaded: no swing (the axle snap is needed), the
    motor shaft turns only its 12T and the 20T, as before.
  - Test pass (324 models): verdicts unchanged except *GBC-PassCircle*, *runs with gaps → timed
    out*: it needs ~180 s in both builds (the baseline exe alone took 181 s, the limit is 180 s;
    1 s runs of both builds are within noise of each other). No model in the corpus has a swing.
  - Differs from the plan: the *moving axes* warning (§2.5) is shown only while a gear axis
    actually moves relative to the fallback carrier (`Mechanism::coupling_axes_move`, from the
    solved velocities). Flagging every inexact carrier listed it in ~100 models, mostly loose
    frame pieces that never move. Even so, 40 models get it (no verdict changes): their gears sit
    on holders hanging from one pin (Hockey Stick Lift's bevel holders, ZigZagFlag, BasketBall
    Shooter, CardanLift…) that the solver turns while the gears drive, a real approximation
    worth seeing. The problem list's caution is part of the info line's detail, not a line of its
    own.
- **SG4 done.** S05 *As built: swing gears* (and a note under §4 *Non-fixed axes*); the roadmap
  line under P4S.
