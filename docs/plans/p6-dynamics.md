# Plan: P6 dynamics, motors and electrics

Status: **built** 2026-10-27, phases P6.1–P6.7 (§6); later phases P6.9–P6.11 not started. Decisions in §4, as answered. Roadmap: [P6](../02-roadmap.md#p6--dynamics-motors-electrics).
Specs: [S06](../specs/S06-dynamics.md) (dynamics and loads), [S07](../specs/S07-motors-electrics.md)
(motors, power, controls). Runs after work that went ahead of it: the kinematic solver (P3S/P4S,
swing gears, driving rings, chains, contact stops), the [static torque readout](static-torque.md),
the motor catalogue (`data/motors.ron`), the [ball world](p7a-balls.md) and the shocks of
[build helpers](build-helpers.md) B2.

## 0. What and why

Today every motor is an **ideal driver**: its output turns at the catalogue's no-load speed times
the speed slider, whatever it drives. A motor never slows, never stalls, draws no current, and
balls lifted by a chain weigh nothing. P6 makes motors real:

- a motor is a **torque source** whose torque falls with speed (the DC model, S07 §1);
- what it drives has **inertia**, **gravity**, **friction and mesh losses**, a **worm** that will
  not be driven backwards, and later **ball loads** (S06);
- motors are **powered** by a supply through a controller (S07 §2–§3), and the user drives them
  live (S07 §5);
- the app shows **telemetry**: rpm, torque, current, voltage, power, stall warnings.

The roadmap's benchmarks are the target: a PF Medium motor through a 1:25 reduction stalls at the
predicted load (±10% of the analytic value; S06 asks ±5%), and two motors fighting through gears
stall and draw the right current.

## 1. Facts this plan rests on (surveyed 2026-10-27)

**The kinematic solver (`kb_mech`, about 6 900 lines).**
- Bodies are connectivity clusters; a spanning tree gives each moving body one coordinate (a turn,
  or a slide). `q`, `qd` per coordinate; `poses` per body.
- Constraints are **velocity rows** `Σ coef·q̇ = rhs`: gear (Willis), rack, chain, worm holds,
  driving-ring locks, swing-gear rows, closure rows (linkage loops), drivers. Rows are grouped into
  **islands**; `solve_velocities` solves each driven island by least squares with a least-motion
  choice for what the rows leave free, then an **active set** for limits and contact stops
  (`solve.rs` 648–787). After the position update, `close_loops` projects linkages closed.
- An island is `Idle`, `Moving`, `Locked`, `Jammed`, `Bound` or `AtLimit`. Jammed and AtLimit are
  where a real motor would stall.
- The solution is **linear in the drivers' speeds** (rows are linear, rhs is the driver speed),
  apart from the active set and spring rows. So the velocity of every body for unit speed on each
  driver (a *sensitivity*) is one extra solve per driver.
- Motors: `MotorInfo { part, model, housing, output, axis, rpm }`, found where a revolute joint
  passes through a `Motor` feature's output point. `run_motors` puts a driver on each output
  (relative to the housing when the housing is held). `motor_scale` scales all of them.
  `unconnected_motors` lists outputs with no joint ("Motor … turns nothing").
- `Spring` (shocks, B2): a soft row pulling a distance back to rest, kinematic, "real stiffness and
  damping come with S06".
- `hang_free_parts`: undriven free joints (a hanging step) are given speeds that turn their bodies
  least, weighted by part count "like inertia".

**The static torque readout (`kb_mech::torque`, `data/torque.ron`).** Virtual work over a solved
mechanism: per shaft `T_b = T_m·ω_m·Πη/ω_b`, breadth-first from each motor, mesh efficiencies
(spur 0.95, bevel 0.90, worm 0.40 forward and self-locking back, U-joint 0.97, chain 0.85, belt
0.85), part limits (24T clutch gear 2.5–5 N·cm, 8T 15–40, 12T bevel 6–15), friction-pin drag 0.5
N·cm. The app's *Torque* overlay shows it at stall and at a "working" load. Its §7 lists what P6
replaces: real per-branch torques, the DC operating point, joint reactions.

**The motor catalogue (`data/motors.ron`, `kb_partdata::motors`).** 24 motors from Philo's
measurements at 9 V: no-load rpm and current, stall torque and current, loaded points at 3–12 V,
weight. No R, k_v, i0, gearbox efficiency or rotor inertia yet (S07: "a P6 task"). A hand fit for
the PF Medium motor: R = 9/0.85 = 10.6 Ω, k_v = (9 − 0.065·10.6)/42.4 rad/s = 0.196 V·s/rad,
η = 0.11/(0.196·0.785) = 0.715. It predicts Philo's 9 V loaded point (3.63 N·cm) as 0.32 A and
271 rpm against the measured 0.31 A and 275 rpm.

**Motor controls (commit 3ad27a2).** Forward/Reverse and a speed slider set `motor_scale` for all
motors at once (also in the ball run's worker). No per-motor or per-channel control, no supply.

**The ball world (`kb_physics`).** Rapier, metres, +Y up, 240 Hz. Every moving mechanism body is
a kinematic Rapier body posed from `Mechanism::poses` each step; balls are dynamic. One-way: "Nothing
pushes back yet". Ball mass 1.5 g from part data. Load feedback (S08 §3 step 3) was left for P6.

**Masses.** No part has a mass except the balls (`BallData::mass_g`). Motors have a catalogue
weight. Meshes (`kb_mesh`, Low LOD used for ball colliders) are available to the app and the
headless runner, not to `kb_mech`.

**The test pass** (`docs/test-pass.md`, 338 models): 39 blocked, 132 no drive. Of the blocked, many
are "Motor 58120 … turns nothing": the motor's output point has no revolute joint (placement slop,
or an output our part data does not reach). That is a connectivity question, not a dynamics one:
P6 attaches motors exactly where `MotorInfo` does, so it neither fixes nor worsens those models
(see §7, follow-ups).

**Out of bounds for this work.** A parallel session is finishing editor stage E4 in `kb_editor`
and the app's view and placement code (`view/`, `view.rs`, `placement.rs`, gizmo, keymap). New UI
goes in new app files with small hooks in `main.rs`.

## 2. Design

### 2.1 Motor-coordinate dynamics on the kinematic solver

S06 as written is a full generalized-coordinate solver (CRBA mass matrix, KKT system, PGS
friction). Building that would mean re-doing every row type the kinematic solver has grown since
(swing gears, driving rings, chains, racks, contact stops, limits, `force`), and the island and
diagnostic logic around them. Instead, P6 keeps the kinematic solver as the **constraint engine**
and adds dynamics on the coordinates the motors drive:

1. **Drive coordinates.** Per island, the motors are sorted into **leads** and **followers**. A
   motor is a lead when its speed is not decided by the leads before it (checked once per island
   rebuild: drive the leads at independent test speeds; the motor is a follower when its output
   speed comes out determined). Usually one motor per island is the lead; two motors on one train
   are a lead and a follower (the fighting-motors case); a differential with a motor on each input
   has two leads. Each lead `k` has a speed `u_k` (rad/s), which becomes its ideal driver's speed.
2. **Sensitivities.** For unit speed on each lead (the others 0), one velocity solve gives `S_k`:
   every coordinate's speed, so every body's angular and linear velocity, and every follower
   motor's speed. Islands whose rows are constant (fixed-axis trains with no loop, rack, stop,
   swing or chain) keep `S` until the next rebuild; others recompute it each step (n extra solves).
3. **Reduced equation.** With body masses (§2.3), per lead pair
   `M_kl = Σ_b (m_b v_bk·v_bl + ω_bkᵀ I_b ω_bl) + Σ_motors J_rotor ω_mk ω_ml`
   and per lead the generalized force
   `Q_k = Σ_motors τ_m(ω_m)·ω_mk + Σ_b m_b g·v_bk + Σ_ext F·v_k(x) + Q_spring,k − Q_loss,k`.
   The motor torques are linear in speed (`τ = τ0 − c·ω`, from S07 via §2.4), so their slope goes
   into the matrix and the step is **implicit** in the motors (S06 §2's `M̃ = M + dt·K`):
   `(M + dt·C) u⁺ = M u + dt·Q(u)`. The velocity-dependent terms are what makes a stiff motor on a
   light train stable at 240 Hz. Gyroscopic terms (`h`) are dropped: S06 calls them negligible at
   LEGO speeds.
4. **Then the kinematic step runs as now**, with each lead driver at `u_k⁺`. Swing gears, driving
   rings, limits, contact stops, chains and loop projection all work unchanged.
5. **Stall.** When the kinematic solve says the island cannot move (Jammed, AtLimit with the drive
   pushing into the limit, Bound), `u = 0` and the motors sit at stall: full stall current, stall
   torque reported against the limit. A motor whose load needs more torque than stall stalls by
   the equation itself (`u` falls to 0 and stays there while `Q ≤ 0` with static friction, §2.2).

Islands with no motor (undriven parts, free shocks, hanging steps) stay kinematic as now: idle,
least motion, spring return. So do islands driven by an ideal driver the user set (the debug
"turn this axle"), which keep their exact speed.

### 2.2 Losses and friction

From `data/torque.ron` (no new numbers), as **Coulomb** terms on the lead coordinates:
- **Mesh losses.** Each body's power path from its lead motor already has an efficiency `η_b`
  (`torque::analyse`'s breadth-first search, reused). A load on body `b` that the motor drives
  costs `Q_b/η_b` at the motor; one that drives the motor (a weight being lowered) gives
  `Q_b·η_b`. So the loss is `(1/η_b − 1)·|Q_b|` while the motor drives and `(1 − η_b)·|Q_b|` while
  the load does, opposing motion.
- **Worm self-locking.** A load whose path from the motor crosses a worm from the wheel side has
  `η = 0` backwards: it cannot drive the motor. The kinematic solver already holds undriven worms;
  in dynamics a load that would back-drive through a worm is held (the lead stays at rest unless the
  motor itself turns it).
- **Friction joints.** Turning friction pins and axle-pins add their drag (0.5 N·cm) as Coulomb
  torque on their joint's speed, projected to the lead.
- **Bushing friction** (`τ = μ_b r |F_radial| + τ0`) needs joint reactions, which this formulation
  does not compute; P6 uses a constant `τ0` per turning joint (0.02 N·cm, S06's figure) and leaves
  the radial term for later.
- **Static friction** at `u = 0`: the lead stays at rest while `|Q_drive| ≤ Q_coulomb`, the
  standard stick test, per lead (or jointly for several leads, a small box-constrained solve).

### 2.3 Masses and inertia

`kb_mech` gets `Mechanism::set_masses(Vec<BodyMass>)` with `BodyMass { mass_kg, com (LDU, rest),
inertia (kg·m² about the com, rest axes) }`; the default is no mass (then only motor rotors and
explicit loads count, which is what the benchmark tests use). The caller estimates them:
- **Parts:** the baked Low LOD mesh's enclosed volume (divergence theorem over its triangles) ×
  ABS density 1.05 g/cm³, capped by the mesh's box volume; inertia from the same integral
  (Mirtich's polyhedral mass properties). Open meshes give rough volumes; that is acceptable for
  gravity on arms, which is what masses are for here.
- **Motors** use their catalogue weight. **Balls** are not bodies of the mechanism.
- A `mass_g` override in part data for parts whose estimate is badly off (none authored up front).

### 2.4 The DC motor model and power (`kb_electric`)

**Fit** (`kb_partdata::motors::DcParams::fit`), at the output shaft, from each motor's 9 V
measurements: `R = V/i_stall`, `k_v = (V − i0·R)/ω0`, `η = τ_stall/(k_v·(i_stall − i0))`. It
reproduces no-load speed and stall torque exactly; the test checks it against every loaded point
(and reports how far off each is). Motors without a stall measurement are fitted from a loaded
point instead. **Rotor inertia** reflected to the output is not published anywhere; it is
estimated from a 20 ms mechanical time constant, `J = 0.02·η·k_v²/R`, flagged `estimate` (D8).

**New crate `kb_electric`** (S07's name), depending on `kb_partdata` only:
- `data/power.ron` + `kb_partdata::power`: supplies with open-circuit voltage, internal
  resistance, optional current limit and cut-out, and a source per number (estimates flagged):
  lab supply (ideal, 9 V by default), PF AA box (6 × AA alkaline), PF rechargeable box, 9V train
  speed regulator, Powered Up hubs (AA), Technic hub, SPIKE hub.
- Devices: supply, PF IR receiver (two outputs, 7 PWM steps, float or brake), PF polarity switch,
  PUp hub port (−100…100 %, per-port limit with a cut-out), 9V controller (steps), and a
  speed-regulated port (PI on the motor's speed, clamped by the bus: SPIKE, EV3, PUp tacho motors).
- Per step: `linearize(ω) → (τ0, c)` per motor before the mechanism step (bus voltage from the
  previous currents, then `V_eff = duty·V_bus·polarity`, `τ0 = η k_v (V_eff/R − i0)`,
  `c = η k_v²/R`), `commit(ω)` after it (currents, bus sag, limits, telemetry). The supply's sag
  lags one step, which is stable for any LEGO supply's resistance.
- **Wiring.** Models carry no wires. Every motor gets its own output on the model's selected power
  unit (D5; a 9 V lab supply until one is picked). `0 !KINEBRICK POWER` lines (S13) group motors on a named supply and controller output:
  `0 !KINEBRICK POWER pf_aa_box A 1R <motor part line>`; the Electrics panel writes them. The
  schematic editor of S07 §4 (drag wires between devices) and cables as flex parts wait for P8/S14.

### 2.5 Live controls and telemetry (app)

- **Controls panel** (new file `controls_ui.rs`): a row per controller output (by default per
  motor): direction, speed step (PF ±7, PUp −100…100 %, 9V steps), the supply, and a *Brake/Float*
  choice. Keyboard keys per row (`!KINEBRICK KEYMAP` later; P6 uses a fixed 1–8 / Shift scheme).
  The existing Forward/Reverse and speed slider stay as "all motors" shortcuts.
- **Mode:** *Ideal speed* (today's drivers, the default, D7) or *Real motors* (dynamics) in the
  Simulate toolbar. Ball runs use the same mode.
- **Power unit** (D5): a picker in the controls panel lists `power.ron`'s units; until one is
  picked, a 9 V lab supply. Each motor sits on its own output of the model's unit unless moved.
- **Telemetry:** per motor rpm, torque, current, V_eff, power, and a stall flag; per supply
  voltage, current. Shown in the controls panel, as labels at each motor (an overlay row next to
  *Torque*, drawn from a new file, not `view.rs`), and in the problems list as a caution
  ("Motor 58120 stalls: needs 14 N·cm, gives 11").
- The *Torque* overlay shows **real** torques in *Real motors* mode (the shaft's share of the
  operating torque, not the stall bound), the static bound otherwise.
- **Headless:** `--dynamics` runs the report's simulation in *Real motors* mode and adds a motor
  record (rpm, current, stalled) to `--report` JSON and the test pass (§2.7).

### 2.6 Ball loads (S08 §3 step 3)

`kb_physics::World::step` collects, per kinematic mechanism body, the contact impulses balls put
on it during the step (Rapier's contact pairs' `total_impulse` at their contact points), as a
force and moment about the body's origin in model units. The next mechanism step applies them as
`τ_ext` (one-step lag, S06 §6). A cup of ten balls on a chain lifter then slows the motor. The
ball run worker in the app passes them through.

### 2.7 Springs (S06 §7)

A shock whose spring sits in a motor-driven island (a motor compressing a suspension) adds
`−k(s − s0) − c·ṡ` to the lead's generalized force; `k` and `c` per shock part in part data
(estimated, `estimate`), stroke ends stay joint limits. Free shocks (no motor) keep the kinematic
spring return of B2: a real bounce needs the free coordinates integrated (D2), which is P8's
shock-absorber benchmark.

### 2.8 What the user sees change

In *Real motors* mode a module with a light load runs a little below the catalogue speed (the
operating point on the motor's line), a heavy lift runs slower, and an overloaded train stops with
a stall caution instead of turning at full speed. Jammed trains read "stalled" with the stall
current, not just "jammed". Nothing changes in *Ideal speed* mode.

## 3. Tests

In `kb_mech` (synthetic mechanisms, as the existing tests build them) and `kb_electric`:

1. **Stall, 1:25** (roadmap benchmark). A PF Medium motor → 8T:40T → 8T:40T → a winch drum of
   radius r = 1 stud on the last axle, a mass hanging from it (a vertical force at the drum's rim).
   Analytic stall mass `m = τ_stall·G·η/(g·r)`, G = 25, η = 0.95² (two spur meshes). Below 0.98 m
   the mass rises; at 1.02 m it holds (or sinks no faster than backdriving allows). Stall within
   ±5% (S06's figure; the roadmap's ±10% is met with margin).
2. **Operating point.** The same train at 50% of the stall load turns at the speed the DC line
   predicts (±2%), drawing the predicted current.
3. **Fighting motors** (roadmap benchmark). Two PF Medium motors on 24T:24T, wired the same way
   round on the bench (so they turn against each other): the train stands still, each draws its
   stall current at 9 V (±2%), and with a shared PF AA box the voltage sags by `R_int·2·i_stall`.
   Wired to help each other they run at no-load speed with no-load current.
4. **Spin-up.** A flywheel of known inertia on a motor reaches 63% of no-load speed at
   `t = J_total·ω0/τ_stall` (±5%).
5. **Worm backdrive.** A weight on the wheel of a worm drive with the motor off: the worm does not
   turn (speed < 1e-6 rad/s).
6. **Energy balance.** Motor work in = kinetic + potential energy gained + losses, within 1% over
   10 s, on test 2's train.
7. **DC fit.** Every catalogue motor reproduces its no-load rpm and stall torque within 2%; the
   loaded points are reported (and the PF Medium's 9 V point predicted within 5%).
8. **Electrics.** Two motors on one PF IR channel draw twice the current and sag the supply by
   `R_int·I`; a PUp hub port trips its cut-out at stall; a SPIKE motor at 50% holds its speed
   until its load reaches the torque limit.
9. **Ball load.** A ball resting in a cup on a driven arm gives the arm's motor the torque of its
   weight at the cup (±10%).
10. **Regressions.** Every existing `kb_mech` test still passes in *Ideal speed* mode; a test-pass
    rerun in *Real motors* mode keeps every verdict except where a motor now stalls, and each such
    stall is explained in the report.

## 4. Decisions (recommendations marked)

| # | Question | Options | Recommendation |
|---|---|---|---|
| D1 | How dynamics is formulated | (a) **motor-coordinate dynamics on the kinematic solver** (§2.1): one equation per lead motor, the kinematic solver keeps every constraint; (b) S06's full generalized-coordinate solver (CRBA, KKT, PGS), replacing the velocity solve | **(a), approved.** The dynamics sits behind an engine seam (`dynamics::Engine`) so a second engine, S06's full solver (b), can be tried later beside it (phase P6.10) |
| D2 | Parts no motor drives (hanging steps, free shocks, pendulums) | (a) **stay kinematic** (least motion, spring return); (b) integrate them too (they swing and bounce) | **(a) for P6, approved; (b) planned as phase P6.9** after P6 |
| D3 | Where masses come from | (a) **Low LOD mesh volume × ABS density**, motors by catalogue weight, part-data override; (b) bounding box × fill factor; (c) none (motor rotors only) | **(a)**, with (c) as the fallback when meshes are not baked |
| D4 | Friction in P6 | (a) **mesh efficiencies, worm lock and friction-pin drag from `torque.ron`, constant bushing drag**; (b) also bushing friction from joint reactions | **(a).** (b) needs joint reactions, which (D1 a) does not compute |
| D5 | Power when the model says nothing | (a) every motor on its own output of a 9 V lab supply (matches the catalogue and today's speeds); (b) all motors on one PF AA battery box | **Answered: a selectable power unit.** The controls panel picks the model's power unit from `power.ron` (lab supply 9 V until one is picked), each motor on its own output of it; a motor can be moved to another unit or output; `!KINEBRICK POWER` lines save the choice |
| D6 | Wiring UI in P6 | (a) **controls panel + `!KINEBRICK POWER` lines** grouping motors on supplies and outputs; (b) also S07 §4's schematic Electrics panel | **(a)**; the schematic and cable-as-wire wait for P8/S14 |
| D7 | Default mode in Simulate | (a) Real motors by default, *Ideal speed* a toggle; (b) Ideal speed by default | **Answered: (b) Ideal speed by default**; *Real motors* is the toggle; the test pass reports both |
| D8 | Rotor inertia (not published) | (a) **estimate from a 20 ms time constant, flagged**; (b) measure later and leave 0 now | **(a)**: without it a motor on a light train has no inertia and the implicit step decides its speed alone |
| D9 | Clutch gear slip (S06 §3) | (a) **later** (it needs the clutch gear split from its axle as its own joint); (b) in P6 | **(a), approved; planned as phase P6.11** after P6 |
| D10 | Ball loads in P6 | (a) **yes** (§2.6, phase P6.5); (b) leave for P7 | **(a)**: P7a's balls are waiting on it |

## 5. Tasks

| Id | Task | Depends on | Done when |
|---|---|---|---|
| P6.0 | This plan | — | approved |
| P6.1 | DC fit and rotor inertia (`kb_partdata::motors::DcParams`), `data/power.ron` + `kb_partdata::power` with sources | P6.0 | test 7 passes; `validate-data` checks `power.ron`; S07 §1 *As built* |
| P6.2 | Dynamics core (`kb_mech::dynamics`): leads and followers, sensitivities (cached for constant islands), `BodyMass`, the implicit reduced step, gravity, external forces, motor torque lines, stall from the kinematic states; `DynReport` (per motor ω, τ, per mesh transmitted torque, energy) | P6.1 | tests 1, 2, 4, 6 pass; all existing `kb_mech` tests pass |
| P6.3 | Losses (§2.2): path efficiencies from `torque.ron`, worm back-drive lock, friction-pin and bushing drag, static friction | P6.2 | tests 1 (with η), 5 pass; the energy balance still holds with losses counted |
| P6.4 | `kb_electric`: supplies, PF receiver and switch, PUp port with cut-out, 9V controller, speed-regulated PI, `linearize`/`commit`, telemetry, default wiring, `!KINEBRICK POWER` parse and write | P6.1 | tests 3, 8 pass |
| P6.5 | Ball loads: contact impulses per kinematic body from `kb_physics`, applied with one step lag | P6.2 | test 9 passes; a ball run on a chain lifter shows the motor slowing as cups fill |
| P6.6 | Masses from meshes (§2.3) in the app and headless runner; springs in driven islands (§2.7) | P6.2 | a 1×15 liftarm and a PF M motor get masses within 25% of their known weights; a motor-compressed shock loads its motor by `k·Δs` |
| P6.7 | App: *Real motors* / *Ideal speed* mode, controls panel, telemetry labels, stall cautions, *Torque* overlay with real torques; headless `--dynamics` and a test-pass column | P6.3, P6.4 | the app runs a model in both modes; a test-pass rerun (test 10) is recorded in `docs/test-pass.md` |
| P6.8 | Docs: *As built* sections in S06 and S07, this plan's §6, the roadmap's P6 line | each phase | docs match the code |

**Later phases (after P6, from the review):**

| Id | Task | Depends on | Done when |
|---|---|---|---|
| P6.9 | Free-body dynamics (D2 b): undriven coordinates integrated with the full mass matrix, so hanging steps swing, pendulums settle and free shocks bounce | P6.2 | a pendulum's period within 2% of `2π√(I/mgd)`; a dropped shock settles at its loaded length; P8's shock bounce benchmark |
| P6.10 | Second engine (D1 b): S06's generalized-coordinate solver (CRBA, KKT, PGS friction) behind the same `dynamics::Engine` seam, selectable, compared with the first on the §3 tests | P6.2, P6.9 | both engines pass §3; a side-by-side timing and accuracy table in this plan |
| P6.11 | Clutch gear slip (D9 a): a clutch gear becomes its own joint on its axle, locked until the torque through it passes its slip limit, then slipping at 0.9 of it | P6.3 | S06's clutch test: a locked output slips at the configured torque ±5% |

Each phase ends with `cargo test`, `cargo clippy` and `cargo fmt` clean and a commit on this branch.

## 6. As built

- **P6.1 (2026-10-27).** `DcParams::fit` and `data/power.ron`; see S07 *As built: the DC fit* and
  *power units*. At 9 V the fit predicts Philo's loaded points within about 15% on speed for most
  motors (PF Medium −1%); at 4.5 V it is up to 50% off (the no-load current is taken as constant).
- **P6.2 (2026-10-27).** `kb_mech::dynamics`: `Engine` (the seam for P6.10), `MotorDynamics`,
  `BodyMass`, `MotorDrive`, `ExtForce`, `DynInputs`, `DynReport`; S06 *As built (P6.2)*.
  - `solve.rs`: `solve_velocities` became `solve_islands(only)`: with a list it solves those
    islands alone and leaves stops and free parts be (the sensitivity solves).
    `Mechanism::motor_driver(i, speed)` is `run_motors`' driver for one motor.
  - `MotorDrive` has a Coulomb `friction` (the no-load current's torque, `η·k_v·i0`) apart from
    its line: taken into the line by the sign of ω, as S07 §3 sketched, it chattered at stall.
    The leads' Coulomb terms are solved by projected Gauss–Seidel (S06 §3's approach).
  - Tests (`dynamics_tests.rs`, PF Medium fitted from the catalogue): the 1:25 winch lifts at 97%
    of the analytic stall load and holds at 103% (±3%, inside S06's ±5% and the roadmap's ±10%);
    half the stall load runs at the DC operating point (±2% speed, torque, current); a flywheel
    reaches 63% speed at `J·ω0/τ_stall` (±5%); two motors through 24T:24T fight to a standstill at
    stall current (±2%) and, reversed, help each other to no-load speed and current; motor work
    and the load's work balance the kinetic energy within 1% over 10 s.
  - Not yet: masses from meshes (P6.6). Chain links' masses are not counted (they move by the
    chain, not the tree).
- **P6.3 (2026-10-27).** `dynamics::Losses` (`from_table(graph, table)`): mesh efficiency per graph
  mesh, friction joints with their drag, a bushing drag for every other turning joint (new
  `bushing_ncm` in `data/torque.ron`, 0.02 N·cm, S06's estimate).
  - Per lead, a breadth-first search over the active meshes (couplings and engaged swing gears)
    from the lead's motor gives each body a forward and a back efficiency; bodies on no mesh take
    their tree parent's. Through a worm from its wheel the back efficiency is 0.
  - Each load (gravity on a body, an external force, another motor's torque) adds a Coulomb term
    that depends on the direction of motion: working against the motion it costs `|q|/η_fwd`, the
    excess being lost; helping it, it gives `|q|·η_back`. Joint drags are symmetric. The projected
    Gauss–Seidel takes a forward and a backward friction per lead. `DynReport::loss` is the work
    lost in meshes and joints (the motors' own friction is inside their torque).
  - Tests: the winch's stall load drops to `η² = 0.9025` of the lossless one (lifts at 97%, holds
    at 103%); with spur losses and bushing drag the energy balance holds within 1% over 10 s, about
    10% of the motor's work going to the meshes; a weight on a worm wheel does not turn the
    unpowered worm (speed < 1e-6; without losses it runs back), and powered the motor lifts it one
    way and lowers it the other, lowering faster.
  - Inertial torques pass the meshes without loss (the usual simplification). Per-mesh transmitted
    torque is not in `DynReport`: `torque::analyse` gives it from the operating torque when the app
    needs it (P6.7).
- **P6.4 (2026-10-27).** New crate `kb_electric` (it depends on `kb_mech` as well as
  `kb_partdata`, to hand the dynamics `MotorDrive`s directly); S07 *As built (P6.4)*.
  - `Electrics { supplies, ports }`: `new(dc models, unit)` puts every motor on its own output of
    one supply; `add_supply`, `assign`, `set(Command::Run(−1…1) | Float | Brake)`.
  - `linearize(ω, dt)` → `MotorDrive` per motor: PF 7 steps, Powered Up percent, a 9V dial's
    voltages (scaled by the sag), full voltage for `Direct`, and a PI speed loop for SPIKE and
    EV3 whose gain goes into the motor's slope (implicit). `commit(ω, τ, dt)`: currents, supply
    current (PWM duty share), sag `R_int·I` for the next step, soft current limits, cut-outs after
    0.5 s over the limit (a start's inrush passes), telemetry.
  - `!KINEBRICK POWER` lines: `PowerLine::parse`/`format`, `electrics(..)` builds supplies from them
    (model unit, per-motor unit, supply number, output), reporting unknown units and parts.
  - Tests: PF step 4 gives 4/7 of the bus; two motors on one PF output draw twice one motor's
    current and the box sags by exactly `R_int·I`; a stalled PUp Large motor trips a Technic hub
    after 0.5 s and a new command resets it; a SPIKE Medium at 50% holds its speed within 2% up to
    40% of stall torque and slows at 80%. End to end (`tests/fighting_motors.rs`): two PF Medium
    motors fighting through 24T:24T on one PF AA box stall, each drawing `9/(R + 2·R_int)` within
    1% with the box at `9 − R_int·2i`; reversed they run at no-load speed and current.
- **P6.5 (2026-10-27).** `kb_physics::StepReport::loads`: after each Rapier step, every contact
  between a ball and a moving mechanism body gives a `BodyLoad { body, point, force }` (the
  normal impulse over the step, model units; friction along the surface is left out). The
  caller passes them to the dynamics as `ExtForce`s the next step (one step lag, S06 §6); the app's
  ball run does so with P6.7.
  - Test: a ball resting 50 LDU off the middle of a plate that is a mechanism body weighs on it:
    1.5 g × g within 10%, at the ball (±2 LDU), on the plate's top.
- **P6.6 (2026-10-27).** `kb_physics::mass_properties(&BodyMesh)`: mass, centre of mass and
  inertia of a mesh of solid ABS (1050 kg/m³) by signed tetrahedra from its centroid, the volume
  capped by its bounding box. A 2 × 1 × 1 stud block gives the box formulas exactly. The app fills
  `BodyMass` per body from the ball world's Low LOD body meshes, motors by catalogue weight
  (P6.7).
  - Springs: `Losses::springs` (`(k, c)`, from the new `shock` entry in `data/torque.ron`:
    0.5 N/mm and 1 N·s/m, estimates) adds each spring's pull `−k·(L − rest)` to the leads'
    generalized forces and its damping to the matrix; its energy is in `DynReport::potential`.
    Springs in islands no motor drives keep the kinematic return to rest (D2). Test: a motor at
    3 V winding a 4 N/mm spring on a 20 LDU arm stops where the spring's torque equals its own,
    within its friction.
  - **Masses against BrickLink's catalogue weights** (read 2026-10-27, `KB_MASS_REPORT=parts` on
    a scratch model of single parts): each part is now computed on its own (capped by its own
    bounding box) and the parts summed per body by parallel axes; motors take their catalogue
    weight, spread as their shape (mesh volume gave a PF Medium 22 g, it weighs 31).

    | Part | Estimate | BrickLink |
    |---|---|---|
    | 32278 Liftarm thick 1 × 15 | 3.96 g | 4 g |
    | 41239 Liftarm thick 1 × 13 | 3.42 g | 3.3 g |
    | 32524 Liftarm thick 1 × 7 | 1.78 g | 1.74 g |
    | 32523 Liftarm thick 1 × 3 | 0.70 g | 0.7 g |
    | 64179 Frame 5 × 7 open centre | 5.77 g | 5.3 g |
    | 3894 Technic brick 1 × 6 | 2.33 g | 2.2 g |
    | 3001 Brick 2 × 4 | 2.71 g | 2.32 g |
    | 3649 Gear 40T | 3.57 g | 3.76 g |
    | 3647 Gear 8T | 0.21 g | 0.16 g |
    | 3705 Axle 4L | 0.40 g | 0.59 g |
    | 3713 Bush | 0.12 g | 0.14 g |
    | 2780 Friction pin | 0.18 g | 0.15–0.2 g |

    Beams, frames and bricks are within 10% (the 2 × 4 brick +17%); small parts are off by up to
    a third either way (axles light, the 8T heavy). Good enough for gravity on arms.
- **P6.7 (2026-10-27).** The app and the test pass.
  - `kb_app::real_motors`: `RealMotors { dynamics, electrics, report }` built from the mechanism,
    the graph's losses, masses (`masses(body_meshes)`) and the model's `POWER` lines
    (`overrides::power`); `step(mech, ball loads, dt)`; telemetry per motor and supply.
  - Simulate: *Ideal speed* (default, D7) / *Real motors* buttons under the motor controls; with
    Real motors a power unit picker (all of `power.ron`), a row per motor (a step slider in the
    unit's steps, its rpm, N·cm, A, V; red when stalled or cut out), the supplies' voltage and
    current, and a label at each motor in the view. The ideal speed slider hides in Real motors
    mode. `ModelView::sim_step` runs real motors at 240 Hz substeps; ball runs carry them to the
    worker, feed them the balls' loads each step and publish their telemetry with the frame.
    The *Torque* overlay uses each motor's actual torque as the working torque. UI action
    `realmotors` for scripted runs.
  - Headless: `--dynamics` (and `--power <unit>`) run the report's simulation with Real motors and
    add `dynamics { unit, motors, stalled, warnings, lines }` to the record; `KB_MASS_REPORT`
    prints the heaviest moving bodies, `KB_NO_MASS` runs without masses.
  - `cargo xtask test-pass --dynamics` writes `bench/test-pass-dynamics.json` and
    `docs/test-pass-dynamics.md` (a Motors column; a *stalls* note on the verdict), leaving the
    kinematic reports alone.
  - A held lead (blocked by a jam, a binding linkage or a limit) keeps its driver pushing at
    1e-3 rad/s, so the solver goes on reporting why it is held. Without that, the first test-pass
    run turned 5 blocked models into "runs (stalls)".
  - **Test pass (338 models, 5 s, 9 V lab supply):** every verdict matches the kinematic pass
    (39 blocked, 132 no drive, 135 runs with gaps, 32 runs); 6 models carry a *stalls* note, all
    of them blocked kinematically too (jammed or locked trains: Rollercoaster ×2, RobotDreams,
    Archimedes Screw ×2, NoodleDPoodle). 176 motors run; *Real motors* costs about 3× the
    kinematic step (1 ms against 0.35 ms per step on the Workshop Module, debug build).
  - **Fixed after the first pass:** the two *BasketBall Shooter* models stalled on joint drag, with
    or without masses, and GBC Tower II had 28 of 32 motors stalled. The sensitivity solves
    re-solve only the leads' islands, so other coordinates kept the last step's speeds: free
    friction pins in a turning beam, hung level by the kinematic solver, turned against the beam
    at 7.3 rad/s per rad/s of the motor, and eight of them reflected 29 N·cm of drag onto an
    11 N·cm motor. Coordinates outside the leads' islands are now still per unit lead speed (a
    free pin's friction carries it round with its holder). The friction-pin estimate (0.5 N·cm)
    was not the cause and is unchanged. Test: a free friction pin in a motor-driven shaft leaves
    the motor at no-load speed (it fell to a third before the fix).
  - Checked by screenshots (`--ui-actions realmotors --ui-screenshot`) on *PKH2022 Workshop
    Module*: the PF Medium runs at 328 rpm, 2.1 N·cm, 0.21 A (catalogue no-load 405 rpm); a ball
    run with Real motors runs.
  - Not built: a stall caution in the Problems list (the panel and labels show it), keyboard
    keys per motor row, `POWER` lines written back from the panel (the picker is per session),
    per-motor supply moves in the UI.

## 7. Follow-ups (not P6)

- **Bake (precache) runs**, as Houdini does: simulate in the background into a pose cache, then
  play back and scrub at 60 FPS. For models too heavy to simulate live (the live view drops to
  slow motion beyond an 8 ms budget per frame), ball runs, and video export. A plan of its own
  (decided 2026-10-27).

- **"Motor … turns nothing"** (most of the test pass's blocked models): the output point has no
  revolute joint. Worth a look at whether the placement check's reach (T9) should offer a snap for
  a motor output with an axle end within a few LDU.
- Bushing friction from joint reactions (D4, with P6.10), the schematic Electrics panel and cables as wires (D6), sensors and programmable hubs
  (S07 §8).
