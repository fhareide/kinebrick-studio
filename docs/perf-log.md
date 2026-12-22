# Performance log

Measurements against the spec budgets, recorded per phase. Machine: the author's Windows 11
desktop, release build.

## P0: 2026-10-24

| Measurement | Result | Budget |
|---|---|---|
| Index cold, folder root, 36,971 files (OS file cache warm) | 661 ms | < 3 s |
| Index cold, `complete.zip` root, 36,970 files | 546–591 ms | < 3 s |
| Index cold, folder root, first run after boot (disk cold) | 35 s | — (dominated by disk/antivirus; not counted against the budget) |
| Index warm (cache hit) | 21–36 ms | < 100 ms |
| Parse + byte-identical round-trip of every library file (505 MB) | 0.59–0.95 s, 0 diagnostics, 0 mismatches | — |
| First search (builds search text for 37k entries) | ~100 ms | — |

## P1: 2026-10-24

GPU: NVIDIA GeForce RTX 3070. This is faster than the spec's reference GPU (GTX 1660 / M1 class),
so the frame-time results are not yet proof against that budget. Window 1440×900, vsync off.

| Measurement | Result | Budget |
|---|---|---|
| Stress model, 20,000 Technic parts (`gen-stress`) | avg 6.6 ms (152 fps), p95 7.3 ms; 36.9 M tris; 29 draws; CPU cull 1.75 ms | ≥ 60 fps |
| GBC-Tower-II.ldr (real model), 45,945 parts, 536 unique meshes | avg 7.1 ms (140 fps), p95 8.4 ms; 39.3 M tris; 593 draws; CPU cull 3.9 ms | ≥ 60 fps (20k-part target) |
| TRON-Steppers.ldr, 29,516 parts: load to all three LODs ready (warm mesh cache) | 418 ms (parse + flatten 53 ms) | < 2 s (5k parts) |
| GBC-Tower-II: load to all LODs, warm / cold mesh cache | 466 ms / 6.3 s | < 2 s warm |
| Stress 5k: load to all LODs, warm | 316 ms | < 2 s |
| Parse + flatten GBC-Tower-II (7.7 MB, 46k references) | 83 ms (was 1.3 s before memoizing local-file lookups) | — |
| Bake, single thread, Normal LOD: 3648b / 32278 / 2780 / 3001 / 32526 | 1.5 / 3.7 / 0.95 / 0.36 / 1.97 ms | < 2 ms average |
| Bake, single thread, first 3,000 library parts | 1.27 ms/part average | < 2 ms |
| Bake every library part (25,396) at all LODs | 0 failures, 5 empty, 20 with missing subfiles; the tail is dominated by a few huge printed parts | — |

## P2: 2026-10-24

| Measurement | Result | Budget |
|---|---|---|
| Connectivity build, TRON-Steppers (29.5k parts, 114k connectors, 89k contacts, 42k joints, 232 gear meshes) | 250 ms (151 ms in the app) | < 300 ms (20k parts) |
| Connectivity build, GBC-Tower-II (46k parts, 202k connectors, 150k contacts) | 532 ms | — |
| Resolve + bounds for GBC-Tower-II (first time, mesh cache warm) | 1.25 s | — |
| Connector coverage over 4 GBC models (77k instances) | 87% (gaps: tiles and slopes, which receive studs) | — |
| Golden connectivity tests (real library) | 6/6 pass | — |

## P3S: 2026-10-24

| Measurement | Result |
|---|---|
| Mechanism build + island analysis, TRON-Steppers (7.1k bodies, 5.8k coordinates, 67 gear trains) | included in the < 1 s connectivity stage; stepping all 27 motors at 60 fps is not measurable in the frame time |
| Motors run on TRON / GBC-Tower-II | 26 / 27 trains turning, 0 jammed |
| 8T/24T golden pair | 24T at 60 rpm drives 8T at -180 rpm; teeth stay interleaved after 1.5 teeth of travel (rendered) |

## P4S: 2026-10-24

| Measurement | Result |
|---|---|
| Hockey Stick Lift (fix3 copy): 361 bodies, driven island of 31 coordinates, 17 meshes, 11 loops | 2,400 steps (10 s at 240 Hz) in about 210 ms, about 0.09 ms per step; no binding |
| 4-bar crank-rocker, full crank turn | matches the closed form within 1e-4 LDU; loops closed within 1e-6 LDU |
| Crank-slider (r 20, rod 90), full crank turn | slider matches the closed form within 1e-4 LDU and stays on its rails |
| TRON-Steppers, motors 10 s | 27 trains turning, 0 binding |
| CardanLift, motors 5 s | one driven train with all 7 meshes (was 3 trains, 2 idle: the 32209 axle read as a hole); 0 joints apart |
| ZigZagFlag v1/v2, motors 5 s | turning through 9 loops, U-joint shaft included, all 14 flags ride their staircases; 0 joints apart |
| Cardan joints (unit tests) | 30° joint ripple between cos β and 1/cos β within 1e-3; straight 1:1 within 1e-9; double Cardan constant within 1e-6 |
| TRON-Steppers after T1/T2 | the two 61903s split into separate end bodies (3 more loops); 27 trains turning, 0 joints apart |
| Joint limits (T3), motors 10 s | 8 / 11 / 21 / 119 limits on CardanLift / ZigZag / Hockey Stick Lift / GBC-Tower-II, none tripped; TRON none |
| Interference (T6): world build / 360-step sweep / one check | Hockey Stick Lift 9 ms / 0.4 s / 0.7 ms; TRON — / 6.0 s / 13.5 ms; GBC-Tower-II 0.5 s / 4.7 s / ≤ 4.9 ms |
| ZigZagStairs (corrected copy fix1), motors 5 s | one driven island, 15 coordinates, 4 loops, all 4 steps lifting; full-turn sweep: 0 collisions. The original binds nothing but its steps do not lift (hangers 0.8–2 LDU off) |
| Interference sweep over the whole cycle (12 s budget) | Hockey Stick Lift fix4 15 turns, full cycle, 10 s, 4 contacts < 1 LDU; ZigZagStairs fix1 4 turns, full, 1.1 s, 0; ZigZagFlag v2 13 turns, not closed, 11.5 s, 0; CardanLift 7 turns, not closed, 10.7 s; TRON 1 turn, 8.4 s |
| Placement check (T9): near misses / proposals / time | ZigZagStairs 8 / 5 / 3 ms (accept all = fix1, one coordinate 0.002 LDU apart); Hockey Stick Lift fix5 3 / 3 / 7 ms; CardanLift 57 / 12 / 6 ms; TRON 520 / 243 / 4.4 s (was 135 s before indexing by body); GBC-Tower-II 999 / 326 / 9 s |
| Model diff: changes / match time | ZigZagStairs vs fix1 6 moved (2 parts at 2 LDU, 4 submodels at 0.8–1 LDU) / 0.8 ms; Hockey Stick Lift 1 (MPD, 1736 parts) vs fix5 (flat, 1278) 881 unchanged, 7 moved, 32 recoloured, 186 added, 12 removed / 5 ms; fix4 vs fix5 1 moved |
| After the stair fixes, motors 5 s | TRON-Steppers 6 loops, 5 s wall; GBC-Tower-II 108 loops, 0 binding, 23 s; CardanLift 9 loops; Hockey Stick Lift 16 loops; 0 joints apart |
| GBC-Tower-II, motors 2 s | 26 turning (2 through linkages), 9 locked (as in P3S), 1 binding (later fixed by cylindrical joints; not a slot) |

## Simulation step: 2026-11-09

First measurement for [plans/sim-engine.md](plans/sim-engine.md) (SE1), on the working tree after
a50fbb5. `cargo xtask sim-bench`: 5 s simulated at 240 Hz, release build, one model at a time.
*Speed* is against real time (1× is 4.17 ms a step). Stage columns are each stage's own share of
the stepping time (`kb_mech::timing`: what its scopes took less the stages inside them), so a row
adds up to 100 %. *decompose* is every SVD, eigen and rank call, wherever it is made.

| Model | Mode | Parts | Coords | Largest island | ms/step | p95 | max | Speed | velocity | sensitivity | contacts | loops | stops | poses | rebuild | decompose | other |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A18021_HockeyStickLift_fix5.ldr | kinematic | 1277 | 350 | 50 | 1.235 | 1.310 | 2.03 | 3.37× | 7% | 0% | 0% | 10% | 0% | 4% | 0% | 78% | 1% |
| A18021_HockeyStickLift_fix5.ldr | Real motors | 1277 | 350 | 50 | 4.914 | 5.431 | 8.16 | 0.85× | 2% | 10% | 0% | 3% | 0% | 1% | 0% | 83% | 2% |
| CatchAndSpin.ldr | kinematic | 1197 | 430 | 80 | 3.180 | 3.589 | 5.76 | 1.31× | 9% | 0% | 0% | 2% | 0% | 1% | 0% | 87% | 0% |
| CatchAndSpin.ldr | Real motors | 1197 | 430 | 80 | 7.133 | 10.464 | 15.55 | 0.58× | 5% | 4% | 0% | 2% | 0% | 1% | 0% | 87% | 1% |
| GBC-Tower-II.ldr | kinematic | 45945 | 11369 | 34 | 6.526 | 7.218 | 11.46 | 0.64× | 33% | 0% | 0% | 6% | 0% | 29% | 0% | 30% | 2% |
| GBC-Tower-II.ldr | Real motors | – | – | – | timed out after 900 s |

What it says:
- **Decompositions are 78–87 % of a step** on the two ordinary models, in both modes. Real motors
  cost 2–4× the kinematic step, and almost all of that is more decompositions (the sensitivity
  solves), not their own bookkeeping.
- **Neither ordinary model holds real time with Real motors** (0.85× and 0.58×): the D7 target
  (the median model with a drive, about 860 parts) is missed today by models of that size.
- **GBC-Tower-II is a different problem.** Its largest island has 34 coordinates, so no solve is
  big; with 11,369 coordinates the time is spread over decompositions (30 %), the velocity
  solve's own row building and lookups (33 %) and posing every body (29 %).
- **GBC-Tower-II with Real motors did not finish in 15 minutes.** Not yet known where (before the
  first step or in it): the report writes nothing until the end.
- Contacts, contact stops and `rebuild_islands` take under 1 % on these models, so they say
  nothing yet about a model with many live contacts.

## Simulation step after SE3a: 2026-11-09

Same bench, with two more stage columns (*assemble*: building constraint rows and their dense
matrices; *hang*: choosing the speeds of joints nothing constrains) and the cost of one copy of
the mechanism. After: loop closure poses only the bodies of the islands it closes, and the
slip-clutch check makes its gripping solve once per motor instead of once per clutch. Both test
passes over all models (kinematic, 349; Real motors, 348) end at the same coordinates as before,
bit for bit.

| Model | Mode | Parts | Coords | Largest island | ms/step | p95 | max | Speed | Snapshot ms | velocity | sensitivity | contacts | loops | stops | poses | rebuild | decompose | assemble | hang | other |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A18021_HockeyStickLift_fix5.ldr | kinematic | 1277 | 350 | 50 | 1.228 | 1.309 | 2.52 | 3.39× | 0.062 | 3% | 0% | 0% | 4% | 0% | 2% | 0% | 79% | 10% | 1% | 1% |
| A18021_HockeyStickLift_fix5.ldr | Real motors | 1277 | 350 | 50 | 4.327 | 4.530 | 6.90 | 0.96× | 0.070 | 1% | 4% | 0% | 1% | 0% | 1% | 0% | 83% | 8% | 0% | 1% |
| CatchAndSpin.ldr | kinematic | 1197 | 430 | 80 | 3.136 | 3.541 | 5.49 | 1.33× | 0.073 | 4% | 0% | 0% | 1% | 0% | 1% | 0% | 87% | 6% | 1% | 0% |
| CatchAndSpin.ldr | Real motors | 1197 | 430 | 80 | 6.911 | 10.139 | 14.07 | 0.60× | 0.072 | 2% | 2% | 0% | 1% | 0% | 0% | 0% | 87% | 6% | 1% | 1% |
| GBC-Tower-II.ldr | kinematic | 45945 | 11369 | 34 | 5.408 | 6.009 | 10.52 | 0.77× | 4.098 | 7% | 0% | 0% | 4% | 0% | 14% | 0% | 35% | 24% | 13% | 3% |
| GBC-Tower-II.ldr | Real motors | – | – | – | timed out after 240 s |

- GBC-Tower-II kinematic: 6.5 to 5.4 ms a step (posing 29 % to 14 %). The ordinary models are
  unchanged within noise: their time is decompositions.
- **GBC-Tower-II with Real motors does not hang: a step takes about 1 s** (three steps measured:
  0.97 s each after the change, 2.4 s before, the earlier figure taken while another run used
  the machine). 32 motors and about 11 slip clutches make 431 sensitivity solves a step, each
  over every motor's island; before the change 761.

## Simulation step after SE3b: 2026-11-10

After: exact rows that tie one coordinate to a multiple of another (gear meshes on fixed axes)
are solved by union-find instead of being decomposed; null spaces come from the symmetric eigen
decomposition alone; one free joint (a loose pin, a part hanging on one joint) is solved in closed
form.

| Model | Mode | Parts | Coords | Largest island | ms/step | p95 | max | Speed | Snapshot ms | velocity | sensitivity | contacts | loops | stops | poses | rebuild | decompose | assemble | hang | other |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A18021_HockeyStickLift_fix5.ldr | kinematic | 1277 | 350 | 50 | 1.068 | 1.152 | 1.90 | 3.90× | 0.064 | 4% | 0% | 0% | 7% | 0% | 2% | 0% | 75% | 10% | 1% | 1% |
| A18021_HockeyStickLift_fix5.ldr | Real motors | 1277 | 350 | 50 | 3.844 | 4.089 | 6.07 | 1.08× | 0.068 | 1% | 6% | 0% | 2% | 0% | 1% | 0% | 79% | 9% | 0% | 2% |
| CatchAndSpin.ldr | kinematic | 1197 | 430 | 80 | 2.110 | 2.424 | 3.73 | 1.97× | 0.074 | 7% | 0% | 0% | 3% | 0% | 1% | 0% | 81% | 7% | 1% | 1% |
| CatchAndSpin.ldr | Real motors | 1197 | 430 | 80 | 4.674 | 6.639 | 9.98 | 0.89× | 0.071 | 3% | 4% | 0% | 2% | 0% | 1% | 0% | 81% | 7% | 1% | 1% |
| GBC-Tower-II.ldr | kinematic | 45945 | 11369 | 34 | 3.132 | 3.597 | 5.38 | 1.33× | 4.120 | 12% | 0% | 0% | 7% | 0% | 24% | 0% | 19% | 14% | 19% | 5% |
| GBC-Tower-II.ldr | Real motors | – | – | – | timed out after 300 s |

- Against SE3a: Hockey Stick Lift 1.23 to 1.07 ms, CatchAndSpin 3.14 to 2.11 (Real motors 6.91 to
  4.67), GBC-Tower-II 5.41 to 3.13, now faster than real time with ideal motors.
- Decompositions are still 75–81 % of a step on the ordinary models, far above the third that
  D1 sets: `faer` and QR are next (SE3c).
- Same results (D6), against the baselines taken before SE3a: no verdict changed in either pass.
  Coordinates after 5 s are within 1e-6 on all but 4 of 349 models kinematic (Ball Factory V3
  3.1e-4 rad, GBC-Tower-II 3.2e-5, BasketBall shooter 1.1e-5, GBC-PassCircle 2.9e-6) and 3 of 348
  with Real motors (Ball Factory V3 1.3e-3, GBC-PassCircle 7.9e-6, BasketBall shooter 1.8e-6).
  Three models count one or two more *turning* islands. Each of the three changes alone moves the
  same models by as much, the change of null-space basis included, which is the same mathematics:
  these models amplify the last bit (plan sim-engine.md, M10).

## Simulation step after SE3c: 2026-11-10

After: every solve decomposes its matrix once, by a rank-revealing QR (complete orthogonal
decomposition, `kb_mech::cod`), for the solution, the rank and the freedom left. Before, each
took an SVD for the solution and an eigen decomposition of `AᵀA` for the freedom. The freedom all
of an island's rows leave is no longer decomposed on its own (80 × 80 on CatchAndSpin): it is what
the fit rows leave within what the exact rows leave, which solving them already gives.

| Model | Mode | Parts | Coords | Largest island | ms/step | p95 | max | Speed | Snapshot ms | velocity | sensitivity | contacts | loops | stops | poses | rebuild | decompose | assemble | hang | other |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A18021_HockeyStickLift_fix5.ldr | kinematic | 1277 | 350 | 50 | 0.509 | 0.698 | 0.93 | 8.18× | 0.065 | 16% | 0% | 0% | 28% | 0% | 5% | 0% | 27% | 22% | 1% | 2% |
| A18021_HockeyStickLift_fix5.ldr | Real motors | 1277 | 350 | 50 | 1.474 | 1.619 | 3.50 | 2.83× | 0.068 | 5% | 29% | 0% | 9% | 0% | 2% | 0% | 28% | 22% | 1% | 4% |
| CatchAndSpin.ldr | kinematic | 1197 | 430 | 80 | 0.909 | 1.117 | 1.56 | 4.59× | 0.076 | 32% | 0% | 0% | 11% | 0% | 3% | 0% | 35% | 16% | 2% | 1% |
| CatchAndSpin.ldr | Real motors | 1197 | 430 | 80 | 2.060 | 3.240 | 4.31 | 2.02× | 0.075 | 14% | 18% | 0% | 9% | 0% | 2% | 0% | 35% | 17% | 1% | 3% |
| GBC-Tower-II.ldr | kinematic | 45945 | 11369 | 34 | 2.922 | 4.289 | 7.09 | 1.43× | 4.628 | 15% | 0% | 0% | 9% | 0% | 28% | 0% | 3% | 15% | 24% | 6% |
| GBC-Tower-II.ldr | Real motors | – | – | – | timed out after 300 s |

- Against SE3b: Hockey Stick Lift 1.07 to 0.51 ms (Real motors 3.84 to 1.47), CatchAndSpin 2.11
  to 0.91 (Real motors 4.67 to 2.06), GBC-Tower-II 3.13 to 2.92. Both ordinary models now hold
  240 Hz with Real motors at twice real time or better (D7's kind of model).
- Decompositions are down from 75–81 % to 27–35 % of a step, about D1's third. What is left is
  spread: matrix products in the velocity solve, assembling rows, loop closure.
- D1: the QR is written out in `kb_mech` (150 lines), not taken from `faer`. nalgebra's pivoted
  QR pivots on the largest entry and does not reveal rank, so it could not be used; `faer` was
  not tried. At these sizes (80 columns at most) the gain was expected from the algorithm, and
  plain loops give the same bits on every processor, which D6-style comparisons need.
- Same results (D6), against the baselines taken before SE3a: no verdict changed in either pass
  and motor telemetry is within 1e-11. Coordinates after 5 s within 1e-6 on all but 5 of 349
  models kinematic and 4 of 348 with Real motors: the four of M10 (Ball Factory V3 3.7e-4 rad,
  1.3e-3 with Real motors; BasketBall shooter V0.76 1.2e-5; GBC-Tower-II 2.3e-6; GBC-PassCircle
  1.4e-6) and MB_Vertical, whose drive reaches a dead point (*Linkage binds*, before and after):
  its driven shaft ends 3.3 rad from the baseline's after 156 rad, 2.4 rad with Real motors.
- The *turning* count fell on five models (TRON-Steppers 197 to 180, BasketBall shooter 31 to 9,
  TwinLifters 13 to 2) with their coordinates unchanged: free parts that the old decompositions
  left at rounding-level speeds now stand exactly still.

## Simulation step with still pins: 2026-11-11

After: a body that is only a pin or a bare axle, off every linkage loop, has no coordinate
(`kb_mech::still_pins`; plan `sim-engine.md`, M17). Before, each had a turning joint of its own.

| Model | Mode | Parts | Coords | Largest island | ms/step | p95 | max | Speed | Snapshot ms | velocity | sensitivity | contacts | loops | stops | poses | rebuild | decompose | assemble | hang | other |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A18021_HockeyStickLift_fix5.ldr | kinematic | 1277 | 89 | 50 | 0.475 | 0.541 | 0.87 | 8.78× | 0.035 | 16% | 0% | 0% | 29% | 0% | 4% | 0% | 28% | 22% | 0% | 2% |
| CatchAndSpin.ldr | kinematic | 1197 | 148 | 66 | 0.546 | 0.608 | 0.83 | 7.63× | 0.042 | 16% | 0% | 3% | 11% | 0% | 3% | 0% | 40% | 23% | 1% | 2% |
| GBC-Tower-II.ldr | kinematic | 45945 | 1551 | 34 | 1.584 | 1.835 | 2.86 | 2.63× | 2.186 | 14% | 0% | 0% | 13% | 0% | 29% | 0% | 6% | 23% | 10% | 6% |

- Against the same day's build without it (kinematic): Hockey Stick Lift 0.495 to 0.475 ms,
  CatchAndSpin 0.942 to 0.546, GBC-Tower-II 2.805 to 1.584. Coordinates: 352 to 89, 430 to 148,
  11,524 to 1,551. GBC-Tower-II's free-hanging joints go from 25 % of a step to 10 %.
- Real motors was not measured.
- Not the same results: see M17 for what moved.

## Simulation step with loop pins still: 2026-11-11

After: pins and bare axles on linkage loops have no coordinate either (plan `sim-engine.md`, M18).

| Model | Mode | Parts | Coords | Largest island | ms/step | p95 | max | Speed | Snapshot ms | velocity | sensitivity | contacts | loops | stops | poses | rebuild | decompose | assemble | hang | other |
| A18021_HockeyStickLift_fix5.ldr | kinematic | 1277 | 68 | 39 | 0.280 | 0.339 | 0.54 | 14.87× | 0.034 | 11% | 0% | 0% | 28% | 0% | 5% | 0% | 28% | 25% | 0% | 3% |
| A18021_HockeyStickLift_fix5.ldr | Real motors | 1277 | 68 | 39 | 0.811 | 0.992 | 1.45 | 5.14× | 0.033 | 4% | 23% | 0% | 10% | 0% | 2% | 0% | 28% | 26% | 0% | 6% |
| CatchAndSpin.ldr | kinematic | 1197 | 124 | 58 | 0.420 | 0.617 | 0.79 | 9.92× | 0.039 | 16% | 0% | 2% | 14% | 0% | 3% | 0% | 33% | 27% | 2% | 3% |
| CatchAndSpin.ldr | Real motors | 1197 | 124 | 58 | 0.905 | 1.461 | 2.04 | 4.60× | 0.038 | 7% | 10% | 2% | 11% | 0% | 2% | 0% | 31% | 28% | 1% | 7% |
| GBC-Tower-II.ldr | kinematic | 45945 | 1367 | 32 | 1.405 | 1.931 | 2.88 | 2.97× | 2.141 | 13% | 0% | 0% | 12% | 0% | 32% | 0% | 5% | 22% | 8% | 7% |
| GBC-Tower-II.ldr | Real motors | 45945 | 1367 | 32 | 309.545 | 330.244 | 481.28 | 0.01× | 2.098 | 0% | 20% | 0% | 0% | 0% | 0% | 0% | 6% | 24% | 0% | 50% |

- Against the table above (kinematic): Hockey Stick Lift 0.48 to 0.28 ms, CatchAndSpin 0.55 to 0.42, GBC-Tower-II 1.58 to 1.41. Coordinates: 89 to 68, 148 to 124, 1,551 to 1,367.
- Real motors, not measured for the table above: GBC-Tower-II now finishes (it timed out after
  300 s in the earlier tables), at 310 ms a step.
- Not the same results: see M18 for what moved.

## Play on a worker: the spike, 2026-11-11

Throwaway code (branch `spike/se2c-worker`; plan `sim-engine.md`, M20). The window at 1920 × 1080,
vsync at 60 frames a second, each model played for 9 s; *UI* is what `Model::step` takes of a
frame on the UI thread, *speed* is simulated seconds a real second.

| Model | Motors | UI ms/frame, no worker | speed | UI ms/frame, worker | speed | copy ms |
|---|---|---|---|---|---|---|
| Hockey Stick Lift | ideal | 1.3 | 1.00 | 0.04 | 1.00 | 0.07 |
| CatchAndSpin | ideal | 1.7–3.3 | 1.00 | 0.05 | 1.00 | 0.06 |
| GBC-Tower-II | ideal | 9.1 | 0.65 | 0.9 | 1.00 | 1.9 |
| Hockey Stick Lift | real | 5.5–6.9 | 1.00 | 0.06 | 1.00 | 0.08 |
| CatchAndSpin | real | 5.5 | 1.00 | 0.05 | 1.00 | 0.05 |
| GBC-Tower-II | real | 315–355 (3 frames a second) | 0.01 | 0.05 (60 frames a second) | 0.01 | 2.1 |

- The copy is made on the worker; the UI's share with the worker is taking it and freeing the
  one before.
- A step measured on the worker in the window costs more than in `sim-bench` (CatchAndSpin 0.44–0.6
  ms against 0.42, Hockey Stick Lift 0.41–0.52 against 0.28; with Real motors 1.3–1.6 and 1.8 against
  0.9 and 0.8). Not looked into: the worker's figure includes the timeline and the loop around the
  step, and the UI and render threads run beside it.

## Play on a worker: built, 2026-11-11

Plan `sim-engine.md`, M21. The window at 1920 × 1080, vsync at 60 frames a second, each model
played 8 s; *UI* is what `Model::step` takes of a frame on the UI thread (`KB_WORKER_LOG`), *speed*
is simulated seconds a real second. Without the worker: `KB_NO_WORKER`.

| Model | Motors | UI ms/frame, no worker | speed | UI ms/frame, worker | speed |
|---|---|---|---|---|---|
| Hockey Stick Lift | ideal | 1.22 | 1.00 | 0.03 | 1.00 |
| CatchAndSpin | ideal | 2.05 | 1.00 | 0.07 | 1.00 |
| GBC-Tower-II | ideal | 9.0 | 0.65 | 0.92 | 1.00 |
| Hockey Stick Lift | real | 6.15 (57 frames a second) | 0.86 | 0.07 | 1.00 |
| CatchAndSpin | real | 4.15 | 1.00 | 0.04 | 1.00 |
| GBC-Tower-II | real | 198–363 (3–5 frames a second) | 0.01–0.03 | 0.14 (57 frames a second) | 0.01 |

- The Real motors rows switch the motor model on a second into the run, so they include one
  restart of the worker.
- One first run of GBC-Tower-II after other work measured 0.72 and 0.20 of real time with and
  without the worker; two repeats each gave the figures above.

Commands:

```
cargo xtask sim-bench [--no-build] [--sim-time S] [--models <file>] [--kinematic | --dynamics] [--timeout S] [--log]   # bench/sim-bench.txt; --log adds a section here
cargo xtask library-check [--root <dir|complete.zip>] [--rebuild]
cargo xtask index-bench   [--root <dir|complete.zip>]
cargo xtask search <text>
cargo xtask gen-stress --parts 20000 [--out <file>]
cargo xtask bake-check [--quick] [--limit N] [--normal-only]
cargo xtask validate-data
cargo xtask gen-gears [--dry-run]
cargo xtask conn-dump <part>...
cargo xtask coverage <model>...
cargo xtask conn-report <model>... [--detail]
cargo xtask usage <model>... [--top N]
cargo xtask data-report [<model>...] [--out <file>]     # writes docs/part-data.md
cargo xtask floating [<model>...] [--out <file>]        # writes docs/floating-parts.md
cargo xtask test-pass [--root <dir>] [--jobs N] [--sim-time S] [--timeout S] [--filter <text>] [--no-build]   # writes docs/test-pass.md, bench/test-pass.json
target/release/kinebrick-studio <model.ldr|.mpd|.io> --report out.json [--sim-time S]   # one model, no GPU: the test pass record
target/release/kinebrick-studio <model> --bench [--frames N]
target/release/kinebrick-studio <model> --screenshot out.png [--size WxH] [--yaw R] [--pitch R] [--zoom F] [--overlay ...]
target/release/kinebrick-studio <model> --drive <instance|auto|motors> [--rpm R] [--sim-time S] [--interference] [--focus N] [--screenshot out.png | --ui-screenshot out.png]
target/release/kinebrick-studio <model> --screenshot x.png --placement-check [--snap-all out.ldr]   # list snap proposals; accept all safe ones into a copy
target/release/kinebrick-studio <model> --placement-check --snap-focus N --ui-screenshot out.png   # window with placement row N focused
target/release/kinebrick-studio <before> --diff <after> [--diff-max-move LDU]   # list moved / recoloured / swapped / added / removed parts, by line
target/release/kinebrick-studio <before> --diff-view <after> [--diff-focus N[:before]] --ui-screenshot out.png   # window comparing the two, row N focused
Diagnostics (env vars on a headless run): KB_MECH_REPORT, KB_ISLAND_REPORT, KB_CONFLICT_REPORT,
KB_PART_REPORT=<part|@name,...>, KB_BODY_REPORT=<body,...>, KB_FLOAT_REPORT, KB_JOINT_CHECK, KB_IMPLIED_REPORT, KB_GEAR_REPORT, KB_COUPLING_REPORT, KB_LINE_REPORT,
KB_SWEEP_REPORT=<body,...> [KB_SWEEP_TURNS=N], KB_SNAP_REPORT (every near miss, fixed or not)
```
