# P4S part 2: finishing linkages (plan, for review)

**Status:** approved 2026-10-24 with the recommended decisions. T0–T3 and T6 are built (see the
task table). It refines the open P4S items in
[02-roadmap.md](../02-roadmap.md). Each section says which spec it extends (S03 part data, S04
connectivity, S05 mechanism, S08 physics/interference). Once a section is built, its text moves
into that spec's "As built" part.

## 0. Findings that reshape the roadmap item

Before planning, I surveyed the LDraw library and the author's models (about 400 `.ldr`/`.mpd`
files):

| Roadmap item | What the models actually use | Consequence |
|---|---|---|
| Pins in slots | Almost nothing. The library has one slotted Technic beam (41665). The GBC-Tower-II train blamed on a "slotted 32065" earlier was wrong: 32065 is a plain 7 × 0.5 liftarm (S05/perf-log notes are corrected in this pass). | Slots move to the end, as an optional item (§7). |
| U-joints | **61903 Universal Joint 3L (Complete)** in about 20 models (TRON, Hockey Stick Lift, Sawblades, the workshop modules, ...). It is *one part* made of two 62520 ends and a 62519 centre. The current U-joint coupling only works with separate end parts. | One-piece assemblies must be split into moving pieces (§1). U-joints need the exact motion, not a 1:1 ratio (§2). |
| Slides | Shock absorbers (2909 + 2910 in CardanLift, BasketShooter, GBC-Tower-II), engine pistons (2850/2851/2852/2853 in 4243, the 8265 front loader, Ball Factory). Linear actuators and pneumatic cylinders are "complete" one-piece parts too. | Part-data slides (§4), built on the same split (§1). |
| Ball joints | Towball pins and ball joints (6628 ×18, 53585 ×36, 2736 in GBC-Tower-II and the workshop modules; 32474, 92911 elsewhere). | Ball/socket data and spherical joints (§5). |
| Joint limits | Not authored anywhere yet. The pressing case is that P4S slides have no end stops: least squares could let a part slide off its axle. | Automatic slide limits from axle engagement, plus authored limits (§3). |

## 1. Moving assemblies: split "complete" parts (S01/S03/S04)

**Problem.** LDraw ships multi-piece mechanisms as single parts that reference their pieces:

| Example | Pieces |
|---|---|
| 61903 | two 62520 ends and a 62519 centre |
| 3712c01–c03, 575c01 | two U-joint 4L ends and a 3326 centre |
| 73129, 41838 | shock absorber cylinder, rod and spring |
| 61927-f1/-f2, 40918-f1/-f2 | linear actuator body, piston and mount |
| 92693c01-f1/-f2 | small linear actuator body and piston |
| 127c01-f1/-f2, 74981-f1/-f2 | pneumatic cylinder body and rod |

The resolver flattens all connectors into one rigid part, which welds the shafts together.

**Design.**
- Part data gets `assembly: true` (S03), set on these parts in `data/parts/`.
- When the scene is flattened (`kb_mesh::flatten_scene`), an instance of an assembly part expands
  into one instance per referenced *part*, exactly like a submodel. Each piece gets its own mesh,
  connectors and connectivity node, so the pieces can move apart.
- The file and the editor still see one part. Each expanded instance keeps a back-reference
  (`assembly_of: Option<InstanceId>`) for picking, labels and save (S13).
- Primitives and non-part subfiles of an assembly (decorations, springs drawn as geometry) stay
  with the first piece, its body.
- `-f1/-f2` "formed" variants (contracted/extended) are assemblies too. Their rest pose is just
  where the pieces are in the file.

**Done when:** 61903 in the Hockey Stick Lift, TRON and Sawblades splits into three pieces whose
ends turn about their own shafts, and the joint report shows two separate end bodies.

## 2. Exact universal joints (S03, S04, S05)

**Today:** a `UJoint` coupling with ratio −1. That is right only on average; S05's tests ask for
`tan θ₂ = tan θ₁ / cos β`.

**Design: model the cross, not a ratio.** A Cardan joint is fully described by one scalar
constraint: the two fork pin axes stay perpendicular (the cross holds them at 90°), with the cross
centre shared (the shafts' bearings already fix that).

- The `UJoint` feature gains `yoke: [f64; 3]`, the direction of the fork's pin axis, perpendicular
  to `axis`. It is measured from the 62520/3712/575 geometry: task T2.1 checks each by rendering
  the fork.
- S04 pairs ends as now: centres within 2 LDU, shafts within 45° of straight. The pair becomes a
  `MeshKind::UJoint` relation that carries both yokes.
- S05 turns it into a closure of a new kind, `ClosureKind::Cardan`, with one row:
  - `g = u_A · u_B`, where `u_A = R_A·yoke_A` and `u_B = R_B·yoke_B` in the world;
  - `ġ = (ω_A − ω_B) · (u_A × u_B)`, linear in the coordinates through `path_axes`.
- The existing Newton projection closes it every step, so phase never drifts.
- **Rest check:** if `|u_A·u_B| > 0.02` at rest (yokes not at 90°), the model's two ends are
  inconsistent. Report it as a warning and fall back to the 1:1 coupling.
- Double Cardan shafts and the 62519 centre come for free: the centre needs no body.

**Tests:**
- single joint at β = 30°: output angle matches `tan θ₂ = tan θ₁ / cos β` within 1e-6 rad over
  two turns;
- double Cardan in Z arrangement: output speed constant within 1e-9;
- straight shaft: exactly 1:1.

## 3. Joint limits (S03, S04 §7, S05 §8)

**Sources, in priority order:**
1. **User overrides:** `0 !KINEBRICK LIMIT <instance> <min> <max>` (S04 §7 overrides, S13 meta).
   Degrees for revolute joints, LDU for slides.
2. **Authored `JointLimit` features** (S03 §2.1) for parts with built-in stops: clicking rotation
   joints, the turntable stop variants, and actuator and shock strokes (filled in by §4).
3. **Automatic slide limits from engagement.** For a cylindrical or prismatic slide made of
   axles in round holes, the travel interval is where every contact still has
   `overlap ≥ MIN_OVERLAP` (the same test S04 uses to find the contact). This stops parts sliding
   off their axles, the main P4S risk. A bush or another part on the same axle is not a stop yet;
   the interference check (§6) will flag that kind of clash.

**Solver (S05 §8, kinematic mode).** Each limited coordinate has `[lo, hi]`.
1. After the velocity solve, any coordinate at a bound whose velocity points outward gets an
   extra row `q̇_k = 0`. Solve again (active set, at most 3 passes).
2. After the Newton projection, clamp any coordinate past its bound and add a position row
   `Δq_k = bound − q_k` to the next projection pass.
3. A driven island blocked by a limit becomes a new state, **`AtLimit`**. Its Problems entry reads:
   "3705 cannot slide further: end of its axle at +12 LDU". In kinematic mode the island stops;
   in dynamics (P6) the motor stalls against it.
4. Undriven coordinates sitting at a limit are fine (Idle).

**Tests:**
- a sleeve pushed by a crank past the end of its axle stops at the end (AtLimit) and the problem
  names it;
- a limited revolute rocker driven into its stop reports AtLimit;
- limits never trigger on the existing benchmarks (Hockey Stick Lift, ZigZag, CardanLift, tower).

## 4. Slides from part data: pistons, shock absorbers, actuators, cylinders (S03, S04)

**Design.**
- A cylinder connector may declare `slide: true` (S03). A contact where either side has it slides
  along the axis even if neither side is an axle:
  - round in round → cylindrical (a piston also turns in its bore);
  - axle in axle → **prismatic** (the actuator rod is keyed) — a new `ContactKind::Slide` that is
    locked in rotation and free along the axis.
- Strokes come from the data as `JointLimit` (§3), e.g. 2909/2910 travel, 61927 stroke.
- **Springs** (`Feature::Spring`, S03/S06 §7): in kinematic mode a sprung slide holds its model
  length unless a loop forces it (the current locked-off-loop rule). Spring force arrives in P6.
- **Data to author:**
  - engine: 2850a/b cylinder bore, 2851 piston, 2852 connecting rod, 2853a/b crankshaft
    (2853 throw radius measured);
  - shock absorber 2909/2910 and the complete 73129, 41838, 41475, 74741 (via §1);
  - linear actuators 61927, 40918, 92693;
  - pneumatic cylinders 127c01, 74981, 19475.
- Each data file states its provenance. Where geometry is unclear, render the part and check
  (task T4.1).

**Tests:**
- a single engine cylinder (crank, rod, piston) follows the crank-slider closed form;
- a V-twin from the 8265 front loader's engine and an inline-4 run without binding;
- the shock absorber in CardanLift either stays at its length or moves within its stroke.

## 5. Ball joints (S03, S04, S05)

**Data.** `Shape::Ball { radius }` exists in the schema (male ball). The work is to add a female
**socket** and to author data for:
- balls: 2736 axle towball, 6628 pin towball, 32474 and 53585 ball joints, 3184, 3731, 6572 and
  6574 towballs;
- sockets: 92911, 32172, 6571, 3613, 3730, 3491, 3779, the 47326 family.

The 53585/6628 pairing in GBC-Tower-II decides which side is which; verify by rendering
(task T5.1).

**Matching (S04).** A ball centre within 1 LDU of a socket centre with matching radius (±0.6)
gives a **spherical** contact, so the pair becomes `JointKind::Spherical { center }`. A spherical
joint plus any other joint on the same pair combines as usual: with a revolute through the same
centre it stays revolute; otherwise it is rigid.

**Mechanism (S05).**
- **As a loop joint:** the centre point coincides on both bodies (3 rows, the first half of today's
  revolute rows).
- **As a tree joint:** the body gets 3 velocity coordinates (angular velocity about its parent's
  axes) and a stored orientation `R`. Integration is `R ← exp([ω] dt)·R`; Newton corrections apply
  the same way.
  - Point Jacobian: `e_i × (x − c)` for the three parent axes `e_i`.
  - Gear rows ignore spherical coordinates unless the gear sits on the ball body.
- The tree takes spherical joints after revolute and sliding ones, so they become loop joints
  wherever possible.
- A link with balls at both ends has a free spin about its own axis. Least squares keeps it still,
  as with the free pins today.

**Tests:**
- a steering linkage (two towballs and a link) follows a closed-form planar position;
- a spatial 4-bar (RSSR) matches its closed form;
- GBC-Tower-II ball links stop being rigid where they should move.

## 6. Interference check (S08 §8)

**Purpose:** a diagnostic, not physics. Find moving parts that pass through other parts, e.g.
"crank 60483 hits frame 32278 at 140°".

**Design.**
- **New crate `kb_collide`**, depending on `parry3d-f64` (MIT/Apache, from the Rapier stack the
  physics world will use in P7, so S08 reuses it).
- **Proxies:** per unique part mesh, a parry `TriMesh` built from the baked **Low LOD** mesh
  (S02), cached by mesh key and placed per instance. If TriMesh–TriMesh queries are too slow on
  the tower, fall back to a convex decomposition (parry VHACD), cached on disk like the mesh cache
  (decided in T6.2 by measurement).
- **Pairs to test:** parts in different bodies that are not joined by a contact or joint, with at
  least one of the two bodies moving. Broadphase is per-part world AABBs (parry BVH), rebuilt for
  moving parts only.
- **Rest baseline.** LDraw models often overlap slightly where parts touch. At t = 0, record each
  candidate pair's penetration depth. Report a pair only when its depth exceeds the baseline by
  more than **0.5 LDU**. This keeps built-in touching parts from being flagged.
- **Modes:**
  - *Live:* while playing, a worker thread checks the current poses at 10 Hz and reports the first
    hit time per pair, without blocking frames.
  - *Sweep:* "Check interference" drives the selected island (or the motors) through one full
    turn of its driver in 1° steps and lists every collision with the driver angle. Headless:
    `--interference [--sweep]` prints the list.
- **UI:** each hit becomes a Problem (severity Warning; the enum gains it again). Focusing it paints
  both parts red at the pose where they hit, with the driver angle in the detail.

**Performance target:** a sweep of the Hockey Stick Lift's island (360 steps) under 2 s. Live
mode on TRON (7k bodies) under 20 ms per check on the worker thread.

**Tests:**
- two cranks built to collide at 90° are reported at 90° ± 1°;
- touching beams at rest are not reported;
- the Hockey Stick Lift, ZigZag and CardanLift sweep clean (or any hits are explained and checked
  by eye).

## 7. Pins in slots (optional, last; S03, S04, S05)

**Data:** `Shape::Slot { length, width }` (female) on 41665, and on System parts with grooves if a
model needs it.

**Joint:** a pin in a slot turns about its own axis and slides along the slot. As a loop joint it
keeps two points of the pin axis on the slot's mid-line plane and the pin centre on the mid-line:
4 rows, with the same `w·(x_b − x_a)` machinery as the cylindrical joint. Slot ends are §3 limits.

**Build only if** a model in the benchmark set needs it.

## 7b. Placement check and snap (T9; S04, S13; proposed by the author)

**Why.** Real models are often placed a little off: Akiyuki's Zig Zag Stairs hangs its steps
0.8–1 LDU off the crank's holes, and one crank throw sits 2 LDU off the rest. Contacts need axes
within 0.5 LDU, so such parts silently stay unjoined. Accepting slop automatically was tried and
removed:
- a 1 LDU tolerance bound CardanLift;
- a 2.5 LDU second pass for unattached parts took TRON-Steppers from 6 to 126 loops.

Slop is for the user to fix, once, with the app showing what it would do.

**Design.**
1. **Detect** (S04). The contact search reports *near misses* instead of attaching them:
   - male/female cylinder pairs that are parallel (within 2°), overlap along the axis and fit in
     profile, but whose axes are 0.5–3 LDU apart;
   - studs that almost seat (centre within 1.5 LDU of a stud position).

   This is the former loose second pass, turned into a detector feeding a list.
2. **Propose.** For each part with near misses, the smallest rigid move (translation, plus a
   small rotation when needed) that makes its near-miss axes coincide.
   - All of the part's near misses are fitted together (least squares).
   - The side moved is the less attached one (fewer exact contacts), e.g. the step, not the frame.
   - A proposal that would break one of the part's exact contacts is dropped. When the part is
     placed by a submodel line, the proposal moves that line (as the step submodels in
     ZigZagStairs).
3. **Show.** A "Placement check" list next to Problems: "Step (submodel group 12) is 0.8 LDU off
   the 44809 hole: move 0.8 LDU up".
   - Focusing one highlights the pair and shows a ghost of the part at its snapped position, with
     a before/after toggle.
   - Accept or skip each, or accept all. Skips are remembered with `0 !KINEBRICK NOSNAP <id>`.
4. **Apply.** Accepted moves change the placement line, and connectivity and the mechanism are
   rebuilt immediately: "2 parts attached, 1 loop added, the train now drives 4 steps".
5. **Save** (the S13 piece pulled forward). Rewrite only the changed type-1 lines and keep every
   other byte (the parser already round-trips byte for byte). Writing goes to the same file
   (asking first), or "save as" a copy.
   - A line inside a submodel used more than once is flagged: moving it moves every copy.
   - This is the line-rewrite subset of S13, not the full editor save (P3E).

## 8. Task list

Each task ends with fmt, clippy `-D warnings`, the tests and the model regression run (the joint
check plus turning/binding counts on the six benchmark models). Docs move into the specs as each
task lands.

| # | Task | Depends on | Done when |
|---|---|---|---|
| T0 ✅ | Correct the 32065 "slot" notes (S05 as built, perf log) and link this plan from the roadmap | — | Docs say what is true |
| T1.1 ✅ | `assembly: true` in the S03 schema and validation; data files for the parts in §1 | — | `validate-data` passes |
| T1.2 ✅ | Expand assembly instances in `flatten_scene`, with `assembly_of` back-references; picking and labels use the assembly | T1.1 | 61903 shows three pieces in the joint report; clicking a piece selects 61903 |
| T2.1 ✅ | Measure and author `yoke` for 62520, 3712, 575; render to check | T1.2 | Yokes at 90° in 61903 at rest |
| T2.2 ✅ | `ClosureKind::Cardan` (row, projection, rest check, fallback); replace the ratio coupling | T2.1 | Closed-form U-joint tests pass; double Cardan constant |
| T3.1 ✅ | Limits in S05: `[lo, hi]` per coordinate, active-set velocity pass, position clamp, `AtLimit` state and Problems entry | — | Limit tests pass |
| T3.2 ✅ | Automatic slide limits from axle engagement | T3.1 | The sleeve-off-axle test stops at the axle end |
| T3.3 ✅ | `JointLimit` feature and `!KINEBRICK LIMIT` override parsing | T3.1 | An override limits a hinge in a test model |
| T4.1 | `slide: true` connectors and `ContactKind::Slide` (prismatic keyed) | — | Graph tests for piston-in-bore and keyed rod |
| T4.2 | Engine, shock absorber, linear actuator and pneumatic cylinder data (with T1 assemblies and T3 strokes) | T1.2, T3.3, T4.1 | Single-cylinder engine closed form; V-twin and inline-4 run |
| T5.1 | Ball and socket data (inventory of the parts above, verified by rendering) | — | `conn-dump` shows ball/socket pairs in GBC-Tower-II |
| T5.2 | Spherical matching (S04) and combining with other contacts | T5.1 | Graph test: towball in socket gives Spherical |
| T5.3 | Spherical loop joint and spherical tree joint (orientation state, exp-map integration) | T5.2 | Steering and RSSR closed-form tests |
| T6.1 ✅ | `kb_collide` crate: proxies from the Low LOD meshes, cache, broadphase, pair filter, rest baseline | — | Unit test: touching beams not reported, crossing cranks reported |
| T6.2 ✅ | Measure TriMesh vs convex decomposition on GBC-Tower-II; pick one | T6.1 | Numbers in the perf log |
| T6.3 ✅ | Sweep mode and `--interference` headless flag | T6.2 | Hockey Stick Lift sweep under 2 s, hits listed with angles |
| T6.4 ✅ | Live mode on a worker thread, Problems entries (Warning) and focus | T6.3 | TRON check under 20 ms |
| T7 | Pins in slots (optional) | T3.1 | Only if needed |
| T9.1 ✅ | S13 line rewrite, pulled forward: change type-1 lines in place and save (same file after asking, or a copy), every other byte unchanged; flag submodels used more than once | — | Round-trip test: one moved line, the rest of the file byte-identical |
| T9.2 ✅ | Near-miss detector in S04 (cylinders 0.5–3 LDU, studs within 1.5 LDU) and snap proposals (least-squares rigid fit per part, the less attached side, exact contacts kept) | — | ZigZagStairs: proposals for the four steps (0.8–1 LDU) and the x = +20 crank throw (2 LDU), and nothing on TRON/tower beyond a reviewed short list |
| T9.3 ✅ | Placement check UI: list, ghost preview with before/after, accept/skip/accept all, `NOSNAP`, rebuild with a summary of what changed, save | T9.1, T9.2 | Accepting all on ZigZagStairs gives the same placements as `ZigZagStairs_fix1.ldr`, and it runs |
| T8 | Benchmarks and wrap-up: piston engines, double U-joint, a Klann leg test model; S03/S04/S05/S08 "As built", roadmap, perf log, README | all | Roadmap P4S marked built |

**Suggested order:** T0 → T1 → T2 (the U-joints in about 20 models) → T3 (stops slides
running away) → T6 (the most useful diagnostic) → **T9** (fix slop in the user's models) → T4 →
T5 → T8, with T7 only on demand.

**Notes from T1/T2:**
- Only the universal joints are marked `assembly` so far. Splitting shock absorbers, actuators
  and pneumatic cylinders waits for T4, because without slide data their pieces would come apart.
- Clicking a piece selects all pieces of its assembly; the info panel shows "61903 › 62520".
- Loose centre crosses (62519/3326 placed as their own parts) ride with a U-joint end via the new
  `UJointCross` feature.

**Notes from T3:**
- Limits also cover the slide inside slide and cylindrical *loop* joints, not only coordinates,
  because the spanning tree puts most sliding joints into loops.
- `JointLimit` data bounds engagement depth (it suits strokes and guides). Revolute stops in part
  data are deferred; the `LIMIT` override covers any tree joint.
- The `!KINEBRICK ID`/`LIMIT` parser lives in `kb_app::overrides` until the model crate (S13) exists.

**Notes from the Zig Zag Stairs fixes** (between T6 and T9):
- Hole data for Technic plates (3709b, 32001, 3738) and the round 2 × 2 tile with hole (15535):
  the steps' guide axles run through them.
- A broadphase fix for connectors lying exactly on a hash-cell boundary.
- The least-motion choice for free joints (S05).
- A loose second pass for unattached parts was built and removed again (TRON 6 → 126 loops). T9
  replaces it with a detector and the user's confirmation.

**Notes from T9 (placement check and snap):**
- *Line rewrite* (`kb_mesh::edit`): a rigid move becomes rewritten type-1 lines, each in its
  own file's frame (`L' = L · W⁻¹ · delta · W`). A submodel that moves whole is moved by its own
  line. Lines inside a submodel used several times are keyed per copy; identical fixes in every
  copy become one edit, otherwise the row is marked ⚠. A rewritten line keeps its colour, file
  name and the file's number style (`20.000000`); every other byte is copied.
  `0 !KINEBRICK NOSNAP` marks a skipped line. The scene now records each submodel placement and each
  document's path. Saving a copy refuses edits in referenced files; saving in place writes them.
- *Detector* (`kb_connect::placement_check`): cylinder near misses only (parallel within 2°,
  axes 0.5–3 LDU apart, overlapping and fitting). **Studs are not covered yet.** Proposals are
  translations only (no rotation). A unit is one body that keeps its exact contacts, or a whole
  group of joined bodies not reaching the frame. Greedily, the move that closes the most near
  misses goes first, and later moves keep earlier ones closed, so cascades resolve: on
  ZigZagStairs the crank throw (axle + cross block) moves 2 LDU onto its four liftarms, then the
  step on that throw follows. Moves are rounded to 0.001 LDU.
- *Result:* accepting all on the original ZigZagStairs reproduces `ZigZagStairs_fix1` byte for
  byte except one coordinate (step 15: 0.0005 vs 0.0025, the check centres the axle exactly), and
  it runs identically (7 loops, 0 apart, no collisions, no near misses left).
- *Not a short list on TRON and the tower:* TRON 243 proposals (520 near misses, 4.4 s),
  GBC-Tower-II 326 (999, 9 s); CardanLift 12, Hockey Stick Lift fix5 3, ZigZagFlag 0. Sampled
  rows are consistent 0.9–1 LDU offsets (long pins in Technic brick holes, 10L axles in 1 × 1
  axle-hole bricks), real slop from building in Studio, matching the loose parts in
  `docs/floating-parts.md`. They need review in the app, not a tighter detector.
- *UI:* Placement check section in the side panel: run on a worker, rows with ✔/✖/⚠, focus
  ghosts the model and previews the move (Before/After), Accept / Skip / Undo, Accept all safe,
  Save copy… (dialog, `<name>_snap.ldr`) and Save… (asks first). Saving reopens the model and
  the next check reports near misses, joints and linkage loops before → after. Headless:
  `--placement-check` lists rows; `--snap-all out.ldr` accepts every safe row and saves.

**Notes from the Hockey Stick Lift fixes** (before T9):
- Bar data for the hockey stick (93559, a 78 LDU shaft), the antenna (3957a), the thick C-clip
  tile (15712) and clip6. A bar in an axle hole now connects (friction revolute): the antenna
  through the half liftarm.
- The sweep covered one motor turn, but the lift's cycle is 15 (5:1 to the cranks, 1/3 turn
  more for one train). It now runs until the whole mechanism is back at rest, within a 12 s
  budget, and reports whether the cycle closed. Most clashes were outside the first turn.
- The corrected copy `A18021_HockeyStickLift_fix4.ldr` turns all 12 sticks 90° about their
  shafts (the blades pointed along the axles, not in the wheel plane as in Akiyuki's hooks) and
  slides the middle-right pair 6 LDU back in its clips. What remains are four contacts under
  1 LDU at the ends of the rocker swings.
- The ball feeder at the bottom did not move: its 7L link sat 0.52 LDU off the crank's axle pin
  (just over the 0.5 LDU tolerance), so its slide was in no loop and stayed locked. The copy
  `A18021_HockeyStickLift_fix5.ldr` puts the link exactly between its two pins; the feeder now
  slides 80 LDU per cycle. Two data fixes let its antennas ride along: an alias part (`3957`,
  "Moved to 3957a") now inherits `takes_studs` from its target, and the open stud of 85861 takes
  a bar.
- **Range of motion** (Show → Range of motion, `--overlay motion`): each joint coordinate's
  extent over the same cycle, drawn as see-through fans for parts that swing back and forth and
  bands for slides. Joints that turn all the way round (gears, shafts, cranks) are left out
  (they had a thin green ring until 2026-10-26). Everything rides on the parents' current poses. Hockey Stick Lift: 21 swinging and 19
  full-turn coordinates.

**Notes from T6:**
- TriMesh proxies won: the tower's world builds in 0.5 s (on a worker thread), and a check takes
  at most 13.5 ms (TRON). No convex decomposition needed.
- The rest baseline is per pair and lazy, so only pairs near moving parts are ever tested at rest.
- Most hits so far are connection gaps rather than real clashes; the problem text says so for
  parts that already touch. The 32530 tile question (S08) is open.

## 9. Decisions (approved)

1. **Split assemblies for simulation only** (the file and the editor keep the one-piece part), as
   in §1. *Recommended.* The alternative, rewriting the file into pieces, loses the part identity.
2. **Interference proxies:** start with Low LOD TriMesh and measure, falling back to a convex
   decomposition (§6). *Recommended.*
3. **Limit behaviour in kinematic mode:** stop the island and report `AtLimit` (§3).
   *Recommended*, rather than silently clamping only the limited part.
4. **Slots deferred** to the end, built only on demand (§7).
5. **Dependency:** add `parry3d-f64` now, for the interference check, ahead of P7 physics.
