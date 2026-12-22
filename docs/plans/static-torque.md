# Plan: static torque readout (ahead of P6 dynamics)

Status: **prototype built** 2026-10-25 (headless, and the app's *Torque* overlay; see §6). Spec it runs ahead of: [S06](../specs/S06-dynamics.md) (full
dynamics, per-mesh transmitted torque and loss, stress heat map; roadmap P6).

## 0. What and why

The user asked whether the app can show torque, torque loss or strain along a drivetrain. It
cannot: `kb_mech` is kinematic only (gear meshes, linkages and swing gears give velocity
constraints; there are no forces, inertia or friction). S06 specifies the real answer. This is a
cheap first step that needs nothing the solver lacks:

- **Ideal torque by virtual work.** In a quasi-static train, power in equals power out:
  `T_b · ω_b = T_m · ω_m`. The kinematic solve already gives every body's speed `ω_b` for the
  motor's speed `ω_m`, so the torque on every shaft is `T_m · ω_m / ω_b`, with `T_m` the motor's
  stall torque or a working torque from `data/motors.ron`.
- **Loss** by a per-mesh efficiency `η` (spur, bevel, worm, U-joint, chain or belt): along the
  power path from the motor, `T_b = T_m · ω_m · Π η / ω_b`.
- **Strain** by comparing each shaft's torque with a limit for the parts on it (clutch gear slip,
  small gears), and friction joints on turning shafts as a drag estimate.

## 1. What the numbers mean (and do not)

- **Upper bound per shaft.** With branches the motor's power splits between them in a way only
  loads decide. The readout gives each shaft the motor's **whole** output, which is exactly what it
  carries when everything past it jams. That is the right number for strain ("can this clutch gear
  slip?") and an over-estimate for any one branch of a branching train.
- **Stall** is the worst case (the motor pushing as hard as it can); **working** uses the motor's
  9 V loaded point (Philo's lifting test). That load is heavy for a GBC module (a PF Medium motor
  at 3.6 N·cm, a third of its stall), so read it as "hard working", not a typical GBC load. Both
  scale linearly, so the report prints both.
- **Slip clutches cap what passes.** A 24T clutch gear passes at most its high limit (5 N·cm);
  shafts past it carry that, geared, not the motor's whole output. Strain is judged on the torque
  *arriving* at a shaft, before its own clutch.
- **No motor** (the test pass's automatic 30 rpm driver): torques are per 1 N·cm at the driven
  shaft, a pure ratio readout.
- **Not covered:** linkages (their torque varies with angle: a P6 job), loads (balls, lifts) and
  inertia, planetary sets on moving carriers (speeds are world speeds; the bound still holds for
  shafts on the frame), several motors on one train (powers are summed, a rough guess).

## 2. Data: `data/torque.ron`

Read by `kb_partdata::torque` (like `motors.rs`). Every number names a source key; estimates say
so (`estimate`):

| Mesh | η | Basis |
|---|---|---|
| Spur | 0.95 | Roymech: 98–99 % for cut steel spur gears; LEGO's moulded plastic, loose fits and axle rubbing make it lower (estimate). |
| Bevel | 0.90 | Estimate: bevels mesh less precisely than spurs in LEGO. |
| Worm (driven by the worm) | 0.40 | Roymech: 20–98 % by lead angle; a single-start, self-locking worm is below 50 %. Driven from the wheel it self-locks: reported, not passed. |
| U-joint | 0.97 | Estimate. |
| Chain or tread loop | 0.85 | Estimate. |
| Ratio coupling (belt, rubber band) | 0.85 | Estimate. |

Part limits (N·cm, on the shaft carrying the part):

| Part | Limit | Basis |
|---|---|---|
| 24T clutch gear (`60c01.dat`) | slips 2.5–5 | Stamped on the gear; LUGNET (Munafo, 1999): never slips below 2.5, always above 5. |
| 24T clutch gear (`76019`, `76244`) | as above | Same gear, newer centre colours. |
| 8T gear (`3647.dat`, `10928.dat`) | 15–40 (break) | Estimate: GBC modules run 8T gears on a PF Medium motor (11 N·cm stall) routinely; broken 8T teeth are reported with XL and Buggy motors. |
| 12T bevel (`6589.dat`) | 6–15 (skip) | Estimate: the old thin bevel skips on a frame that flexes. |

A turning joint on a friction pin or axle (`JointKind::Revolute { friction: true }`) adds an
estimated **0.5 N·cm** drag (estimate).

## 3. Code

1. `kb_partdata::torque` — `TorqueTable` (schema, sources, efficiencies by mesh kind, part
   limits, friction drag), `load`, `check` (sources listed, `0 < η ≤ 1`).
2. `kb_mech::torque` — pure arithmetic over a solved mechanism:
   - `ideal_torque(t_in, w_in, w_out)` and `through(t, w_in, w_out, eta)`: the two formulas,
     unit-tested.
   - `analyse(mech, graph, parts, table, sources)` → `TorqueReport { shafts, meshes }`.
     Breadth-first from each source body over the couplings gives each body its path efficiency
     (fewest meshes) and each mesh its driving side; the power passed on is capped at each slip
     clutch. Worms driven from the wheel are flagged and not passed. Per shaft: speed (rpm),
     ideal and lossy torque, the torque arriving, the clutch that caps it, limit and strain at
     stall and at working torque. Per mesh: kind, teeth, driving → driven, η, torque in and out,
     loss. Turning friction joints: drag, and its cost at the source.
3. `kb_app` — `--torque` (alone: prints the lines; with `--report out.json`: also adds them to
   the record as `torque`), after the report's simulation (`report::torque_lines`).

## 4. Done

- This plan; a headless report on a test model (scratch copy); unit tests for the ratio and loss
  arithmetic, worm self-locking and the clutch-gear flag.

## 5. Not done yet

- **Strain heat map on the parts.** The overlay colours its labels, not the parts; tinting the
  bodies by strain would be the first cut of S06's heat map.
- **Per-mesh losses in the view.** Only the shaft torques are drawn; mesh losses are in the
  headless readout and the hover text's efficiency.

## 6. As built (2026-10-25)

- `data/torque.ron`, `kb_partdata::torque` (load, check, lookup by stem; test reads the table).
- `kb_mech::torque` (`analyse`, `TorqueReport::lines`); tests: the ratio and loss arithmetic,
  8T→24T torque and loss, a clutch gear that slips and caps, a worm that passes from the worm
  and self-locks from the wheel.
- `kinebrick-studio --torque [--report out.json] model`. On scratch copies of the user's models:
  - *PKH2022 Workshop Module*: PF M → 8T→24T **clutch gear** (31 N·cm arrives at stall, 10 at
    working: it slips either way and caps the rest of the train at 5 N·cm on its shaft) → 8T→40T
    → 8T→40T (113 N·cm at 5.4 rpm) → 40T→8T; one friction joint, 0.03 N·cm at the motor.
  - *TinyStepper*: PF M → 8T→24T → 12T→36T bevel → two 16T: 85 N·cm on the 36T shaft at stall,
    η 0.85 after a spur and a bevel.
  - *Brickworld 2017 XL*: PF M → 20T→40T → 8T→40T: 99 N·cm at 40.5 rpm at stall.

- **App: *Torque* overlay** (*Show:* row, `--overlay torque`). While driving, each turning shaft's
  rpm label adds its torque: `+67 rpm · 26.5 N·cm (80)` is the working-load torque with the stall
  torque in brackets (driven without a motor: `×2.00 torque`, per 1 N·cm put in). Amber where
  the stall (or working) torque is near or over a part limit on the shaft, red where the working
  torque is over it; hover for rpm, mesh count, efficiency, the limit and a slip clutch. Labels
  that would overlap step down. The rpm labels have their own toggle (*rpm*, off by default; `--overlay rpm` shows them), so torque can be shown alone. `report::torque_report` is shared with `--torque`; the data
  files are read once.

## 7. Later (P6)

Loads from balls and lifts give real (not bound) torques per branch; the DC motor model (R, k_v,
i0) gives the operating point instead of stall or a fixed load; S06's joint reactions give the
stress heat map, of which this strain flag is the first colour.
