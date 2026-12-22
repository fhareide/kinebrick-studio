# S04 — Connectivity graph (`kb_connect`)

## Purpose

From part instances (part, pose) plus resolved metadata (S03), derive **which parts are connected
and how**:

- **joints**: rigid, revolute, prismatic, cylindrical, spherical;
- **rigid clusters**: sets of parts that move as one body;
- **couplings**: gear meshes, rack/pinion, worm, chain/belt (via S09), turntable gear.

The graph is the shared foundation of the editor (snapping, "select attached") and the simulator.

Key difference from LDCad and Studio: the graph is **persistent and incremental**. They snap only at
placement time.

## 1. Inputs and outputs

```rust
pub struct ConnInput<'a> { pub parts: &'a [PartInst], pub data: &'a PartDataStore, pub overrides: &'a [JointOverride] }
pub struct PartInst { pub id: PartId, pub part: PartName, pub pose: Pose /* LDU, model space, flattened through submodels */ }

pub struct ConnectivityGraph {
    pub conns: Vec<ConnInst>,                   // world-space connector instances
    pub contacts: Vec<ConnContact>,             // matched connector pairs (raw)
    pub joints: Vec<Joint>,                     // merged per part pair
    pub clusters: Vec<Cluster>,                 // rigid bodies (sets of PartId)
    pub cluster_of: HashMap<PartId, ClusterId>,
    pub couplings: Vec<Coupling>,               // gear meshes etc. between clusters
    pub diagnostics: Vec<Diagnostic>,
}
pub enum JointKind {
    Rigid,
    Revolute    { axis: Line3 },                // pin in hole, axle in round hole, hinge, turntable
    Prismatic   { axis: DVec3 },                // explicit slide (rack guides, actuators)
    Cylindrical { axis: Line3 },                // revolute + slide (only when explicitly allowed)
    Spherical   { center: DVec3 },              // ball joint
    Friction    { inner: Box<JointKind>, holding_torque_ncm: f64 }, // friction pins/axles
}
pub struct Joint { pub a: PartId, pub b: PartId, pub kind: JointKind, pub evidence: SmallVec<[ContactId; 4]>, pub source: JointSource /* Inferred | Override */ }
pub enum Coupling {
    GearMesh   { a: (ClusterId, FeatRef), b: (ClusterId, FeatRef), ratio: f64, sign: i8, kind: MeshKind, phase: f64 },
    RackPinion { pinion: (ClusterId, FeatRef), rack: (ClusterId, FeatRef), lead_ldu_per_rad: f64 },
    WormWheel  { worm: (ClusterId, FeatRef), wheel: (ClusterId, FeatRef), ratio: f64, eff_fwd: f64, eff_back: f64 },
    Chain      { flex: FlexId, members: Vec<(ClusterId, FeatRef)> },   // from S09
    Belt       { flex: FlexId, members: Vec<(ClusterId, FeatRef)> },   // bands/strings on pulleys
    Clutch     { joint: JointId, slip_torque_ncm: f64 },
    Differential { case: ClusterId, a: ClusterId, b: ClusterId },      // only for opaque single-part diffs
}
```

## 2. Connector instancing and spatial index

- `ConnInst` = connector def × part pose, with the position stored in **fixed-point 1/100 LDU**.
- Spatial hash: cells of 20 LDU (1 stud), keyed by the quantized connector origin. Long cylinders
  (axles) are inserted into every cell their segment crosses.
- Candidate pairs: male × female within the same or neighbouring cells, axis directions parallel
  within 1° (cylinders), families compatible (S03 §5).

## 3. Matching rules (cylinders)

Two cylinder connectors (M, F) form a **contact** if all of these hold:

1. The axes are colinear: angle ≤ 1°, and the perpendicular distance between the axis lines is
   ≤ 0.5 LDU.
2. The profiles **overlap axially** by more than 1 LDU, and in the overlapping interval, every male
   section fits inside the female section:

   | Male | Female | Fit | Rotational result |
   |---|---|---|---|
   | Axle r | Axle r | ✔ | **Locked** |
   | Axle r | Round R ≥ r | ✔ | **Free** |
   | Round r | Round R, \|R−r\| ≤ 0.6 | ✔ | **Free** |
   | Round r | Axle | ✘ (a round pin does not fit an axle hole), except the small pen, a part-specific allow | — |
   | Square | Square | ✔ | Locked (90° steps) |
   | Stop | anything | blocks further insertion; limits overlap | — |

3. The insertion is physically possible: caps on the female side cannot be crossed by male sections.
   The male must enter from an open end, and the overlap is clipped at a cap.

Rule 3, and "every male section fits" in rule 2, are **not applied** to contacts: fit is tested at
the middle of the overlap only. An audit of 252 models found about 700 contacts that fail them, and
all 20 part pairs reviewed were real connections: an axle's stop or a pin's collar just inside a
hole, an axle a few LDU past a cap. Snapping applies the cap rule, to where it places a part.

The contact records: overlap interval, rotational result (Locked/Free), whether slide is allowed
(`Slide` of both), and friction (FrictionJoint features on either part).

Other shapes:

- **Clip on bar**: a round male of matching radius with an uncapped length ≥ the clip length gives a
  Free rotation contact.
- **Fingers**: interval interleave check of the finger/gap sequences (fingers of one fit the gaps of
  the other) gives a Free rotation contact about the barrel axis.
- **Generic**: the bounds match by size or family, and the centres coincide within 0.5 LDU. The
  result follows `GenericDof`: Spherical, Revolute or Rigid.
- **Studs** (System): stud in anti-stud or tube counts as Locked. A grid of these between two parts
  is trivially rigid. System bricks have no anti-stud data, so the receiving part is found by its
  bounding box: the stud's middle inside it, and not level with the part's own top studs, which the
  box takes in. Requiring the sockets snapping derives (a part's underside, whole cells) loses real
  connections: brackets, panels, curved slopes. A hollow part that wrongly catches studs (a ball, a
  roller coaster car) sets `takes_studs: false`.

## 4. From contacts to joints (per part pair)

Each contact constrains a set of relative DOFs between parts A and B. Represent it as a **constraint
subspace** in the 6-D twist space at a common reference point:

| Contact | Constrained directions |
|---|---|
| Locked cylinder, no slide | all 6 |
| Locked cylinder, slide | 5 (free translation along the axis) |
| Free cylinder, no slide | 5 (free rotation about the axis) |
| Free cylinder, slide | 4 (free rotation and translation along the axis) |
| Spherical | 3 translations |
| Stud | 6 |

**Joint kind** = the free subspace left after stacking all contacts between A and B. Use the null
space of the stacked 6×k matrix, computed by SVD with tolerance 1e-6:

- rank 6 → `Rigid`;
- one free rotation → `Revolute { axis }`;
- one free translation → `Prismatic`;
- rotation + translation along the same axis → `Cylindrical`;
- 3 free rotations through a common point → `Spherical`;
- anything else → `Rigid` with a diagnostic "odd joint". This is a rare case, typically two
  non-coaxial free cylinders.

Classic consequence: a beam on two pins (two parallel free axes at different positions) is
correctly **rigid**, and an axle through two coaxial round holes is correctly **revolute**.

### 4.1 Axial slide policy (important for usable mechanisms)

Real Technic axles slide through axle and round holes, but in a finished model friction and
bushes stop them. If every slide were a free DOF, almost every mechanism would be under-constrained.

- **Default:** slide DOFs are **locked**, treated as held by friction.
- A slide is free **only** if:
  - both connectors have `Slide::Free` **and** an *intent* marks it. Intent comes from metadata
    (rack guides, linear-actuator internals, gear-shifting driving rings) or from a user override
    `!KINEBRICK JOINT ... slide=free`;
  - **or** the user enables "loose slides" in the mechanism inspector, a debug mode.

### 4.2 Friction joints

If either side is a friction feature (friction pin 2780, friction axle-pins), the joint becomes
`Friction { inner, holding_torque }`.

- Kinematics treats it as **held**: it moves only if driven.
- Dynamics (S06) treats it as Coulomb friction at the holding torque.

## 5. Rigid clusters

Union-find over parts with `Rigid` joints. Each cluster is a candidate body for S05. Its properties:

- the **parts** in it;
- the **ground** flag. The cluster is ground if it contains a part marked `!KINEBRICK GROUND`, or, when
  nothing is marked, it is the largest cluster by part count;
- a cached **mass/inertia** (S02 §5), summed over its parts.

## 6. Coupling detection

Use the feature instances (gears, worms, racks, sprockets) in world space, with a broadphase on
pitch-circle bounding spheres.

| Kind | Geometric test (tolerances in LDU / degrees) | Derived |
|---|---|---|
| **Spur–spur** | Axes parallel (≤ 1°). Centre distance = r_a + r_b (±0.6). Tooth faces overlap axially (> 1). Different clusters | ratio = −T_a/T_b (external) |
| **Internal** (turntable ring) | Parallel axes, distance = r_ring − r_pinion (±0.6) | ratio = +T_a/T_b |
| **Bevel/crown** | Axes intersect (≤ 0.6) at the cone apex, angle per the cone geometry (typically 90°). Pitch cones touch | ratio = ∓T_a/T_b. The sign comes from the side of the apex |
| **Double-bevel as spur** | Treated by the spur test when the axes are parallel | |
| **Worm–wheel** | Axes skew-perpendicular (90° ±1). The common-perpendicular length = r_worm + r_wheel (±0.8). The worm thread overlaps the wheel mid-plane | ratio = starts/T_wheel, self-locking from efficiencies |
| **Rack–pinion** | The pinion axis is perpendicular to the rack direction and parallel to the tooth face. The distance from the rack pitch line = r_pinion | lead = r_pinion |
| **Chain/belt** | From S09 paths: every sprocket or pulley feature that a path wraps around | ratio from teeth (chain) or groove radii (belt) |

**Phase.** For visuals, and for detecting meshing interference, compute the tooth phase at
detection time. For each gear: the gear's rotation about its axis modulo 360°/T, relative to the
line of centres. A mesh is *phase-valid* if tooth faces meet gaps: the phase offset ≈ half a tooth,
within ±25% of the pitch.

- Phase-invalid meshes ("tooth on tooth") still couple, but show a warning. The S12 snapping offers
  "rotate gear to mesh".
- Both mesh phases are stored in the coupling. S05 enforces the phase-locked relation
  (T_a·θ_a + T_b·θ_b = const), so teeth stay visually interleaved forever.

**False-positive guards.**

- Both gears are on the same cluster → not a mesh. The gears are on the same axle; no diagnostic.
- Gears overlap in volume without matching distance → diagnostic "gears collide", in red.

## 7. Overrides

Users can force things with `!KINEBRICK` lines (S13):

```
0 !KINEBRICK JOINT a=<partid> b=<partid> kind=revolute|rigid|free|none [slide=free]
0 !KINEBRICK MESH  a=<partid>:<feat> b=<partid>:<feat> enable=false
0 !KINEBRICK GROUND <partid>
```

Overrides are applied after inference. They are shown in the inspector with an "override" badge.

### As built (plan joint-editor J0/J1, 2026-10-25)

- **Core:** `kb_connect::build_with(parts, riders, &Overrides)`. `Overrides` holds joints,
  meshes, ratio couplings and ground parts, by graph part index.
- **Joints** are replaced right after they are inferred and **before clustering**, so clusters,
  relations, meshes and the mechanism all see them:
  - The joint keeps its contacts (for the inspector) and records what was inferred
    (`JointSource::Forced { inferred }`).
  - *Not connected* drops the pair's joint and lists it in `graph.removed`.
  - A *turn* or *slide* without an axis takes the inferred joint's axis.
  - A pair forced to move is **not** merged by "rigid through intermediates", and its forced kind
    is the relation between the two bodies whatever else joins them.
- **Meshes** are removed or added after mesh detection (`GearMesh.forced`).
- **Ratio couplings** are `MeshKind::Ratio` meshes with their own axes (`GearMesh.axes`, feature
  `NO_FEATURE`), so everything that indexes `graph.meshes` keeps working.
- **Ground:** the ground parts' clusters are merged; `graph.ground` is the frame
  `Mechanism::build` takes unless told otherwise.
- **Problems:** overrides that can't apply come back as `(OverrideRef, why)`, and the app quotes
  the line.
- **File:** S13 has the syntax. The app reads the lines in `ConnView::build` (`overrides::connections`)
  and writes them with `overrides::connection_lines` and `PendingEdits { ids, connections }`.
- **Checks:**
  - `KB_JOINT_REPORT` lists the overrides and every edited joint, removed pair and edited mesh.
  - `--screenshot … --write-connections copy.ldr` writes the overrides back into a copy and
    reads it again (the lines must come back the same).

## 8. Incremental updates

- An edit touching parts P invalidates their connectors and the spatial cells they occupy (old and
  new pose).
- Re-match only the candidate pairs involving P. Recompute joints for the affected part pairs. Union-
  find clusters are rebuilt **only for the affected components**: keep a component id per part, and
  re-flood-fill the touched components.
- Couplings: recheck features of P against the broadphase.
- Target: moving one part in a 20k-part model updates the graph in < 2 ms.

## As built (P2)

- **Matching.**
  - Female cylinders are sampled every 4 LDU into 20 LDU hash cells, and male samples look up
    their own cell only.
  - The fit check compares the male and female sections at the middle of the engaged range:
    axle-in-axle is `Locked`; anything round-or-axle in a round hole of at least its radius is
    `Free`; a pin in an axle hole doesn't fit.
  - Caps are recorded but not yet enforced.
- **Studs.** There is no anti-stud data. A stud locks to whichever other part's local bounding box
  contains the middle of the stud (shrunk by 0.5 LDU). Parts spanning more than 4096 cells
  (baseplates) are skipped for now.
  - Stud-sized grooves in a connector group (a 3713 bush's grooved flange) take studs only all
    together: when every groove of the group takes a stud of one part, the bush is wedged
    between them and locks (four parallel axes); with fewer it is no connection.
- **Joints.** A part pair with any locked contact is rigid. If all its free contacts share one
  axis, it's revolute (with friction if any contact is a friction pin). Otherwise it's rigid. This
  is a simplified rule rather than the 6-D null-space computation in §4.
- **Clusters.** Union-find over rigid joints, then repeated passes: two bodies linked by revolute
  relations about at least two different axes are merged. A relation can be direct, or implied
  through an intermediate body that turns about the same line in both, such as a pin or a free
  axle. This is what makes two beams on two pins one body.
- **Gears.**
  - Spur, double-bevel and crown gears mesh on parallel axes: centre distance within ±1 LDU of the
    sum of pitch radii, and tooth faces overlapping axially.
  - On perpendicular axes, bevel, double-bevel and crown gears (or a spur with a crown) mesh when
    their pitch circles come within 2 LDU.
  - Worms mesh by common-perpendicular distance, wheel mid-plane and worm length.
  - Ratios are signed per gear-axis direction.
  - **Tooth phase** is checked for spur meshes and verified visually on a real 8T/24T pair:
    tooth-on-tooth is flagged as a warning, since real models often don't phase their gears.
- **Not built yet:** overrides (§7), incremental updates (§8), rack/pinion, internal gears, and
  chain/belt couplings.
- **Performance:** a 29.5k-part model builds in 250 ms and a 46k-part model in 532 ms, both from
  scratch.

**P3S changes.**
- **Stud receivers:** only parts that have studs themselves, or have no Technic cylinder
  connectors, take studs. Gears and beams have air in their bounding boxes and no anti-studs, and
  used to fuse to neighbouring plates.
- **Motor outputs:** an axle in a spinning (motor output) connector makes a free contact, not a
  locked one.

**P4S changes.**
- **Slides.** A contact of an axle in a round hole is marked `slides`. A pair of parts (or two
  clusters) whose only contacts are parallel, non-coaxial sliding axles is a **prismatic** joint
  along them, not rigid. Pins never slide, so a beam on two pins stays rigid. Slide intent (§4.1)
  is decided later by the mechanism: a slide only moves when a linkage loop needs it. How far it
  moves comes from the contacts' ranges (S05 *As built: joint limits*, *slides stop at the next
  part*): it keeps engagement, and parts on one line (holes on one axle, axles in one hole) do not
  pass each other, so bushes, gears and axle ends stop it.
- **One axle in tilted bearings turns.** A contact also records the male connector's own axis
  (`Contact::axle`). When the holes' lines between two bodies disagree but every contact holds the
  same male connector (one straight axle), the joint turns about that axle's axis. In Akiyuki's
  Catch and Spin an Axle 4 in two beams of submodels placed 0.3° apart (0.57 LDU mid-way) used to
  become a slide, holding its gear train. Test:
  `an_axle_in_two_slightly_tilted_bearings_still_turns`. The contact tolerances are unchanged.
- **Holes stay the axis elsewhere.** Using the male axis for every joint was tried: it fixed loops
  where pins are the consistent set (Catch and Spin's fork gearbox, HopOnHopOff, Oval) but bound
  loops where the holes are (ZigZagFlag, GBC-PassCircle), since a planar linkage whose axes are
  0.3° out of parallel locks. Which set is consistent depends on the loop, not the contact.
- **An axle in round holes turns about its own axis.** When every contact of a joint is one axle
  in round holes (`slides`), the axle's line is the axis even if the holes agree, so its bearings
  on other bodies share one line. In BasketBall_shooter V0.76 a gear axle's frame hole is 0.1 LDU
  off while its beam bearing is on it. Pins keep the holes' line (above). Two axles in a joiner
  between the same bodies each have their own line; when those are a little apart but the holes
  agree, the holes' line is the axis (Studio/StepperModule). Test:
  `an_axle_turns_about_its_own_axis_in_a_hole_slightly_off`.
- **Relations.** `ConnectivityGraph::relations` lists the joint (revolute or prismatic) between
  every pair of clusters that touch, so the mechanism no longer re-derives it from part joints.
  `implied` records the "rigid through intermediates" merges for diagnostics
  (`KB_IMPLIED_REPORT`).
- **Clips on bars** match like pins in holes: a radius-4 bar in a radius-4 clip is a free contact
  (the clip turns about the bar). Pins (radius 6) don't fit clips.
- **Universal joints:** two `UJoint` ends whose crosses coincide (within 2 LDU), with shafts at
  most 45° from straight, give a `MeshKind::UJoint` relation. The mechanism turns it into a
  Cardan loop joint (S05). Its ratio, −1 relative to the outward shaft axes, is only used as a
  fallback when yokes are missing.
- **Cell boundaries (ZigZagStairs fix):** female connector samples are hashed into every cell
  within the colinear tolerance (0.5 LDU), not just their own. A male axis at z = −180 and a
  female at z = −180.00012 lie on a cell boundary and landed in neighbouring cells, so the 6L axle
  between two smooth joiners in Akiyuki's Zig Zag Stairs was never joined. Golden test:
  `axle_joiners.ldr`.
- **Slop stays slop.** Looser tolerances were tried and rejected: 1 LDU bound CardanLift, and a
  2.5 LDU second pass for unattached parts took TRON-Steppers from 6 to 126 loops. Parts placed a
  little off are for the user to fix; see the placement check (P4S part 2, T9).
- **Near misses** (`placement_check`, T9): the cylinder search run again with 3 LDU and 2°
  tolerances; pairs outside the contact tolerance are near misses (offset across the axis, angle).
  Proposals translate one unit: a body that keeps its exact contacts (it may slide along them), or
  a whole group of joined bodies that does not reach the frame. The move closing the most near
  misses goes first; later moves keep earlier fixes closed and see updated offsets, so cascades
  (a crank throw, then the step hanging on it) resolve in one pass. Studs and rotations are not
  covered yet. The graph itself never changes: the user accepts moves, which rewrite the model.
- **Contact ranges:** each cylinder contact records both connectors' extents along its axis
  (`male_range`, `female_range`, measured from the contact point) and their connector indices,
  for the slide limits in S05.
- **Riders** (`build_with_riders`): `(piece, carrier)` pairs from split assemblies and from
  universal-joint crosses. A piece with no contacts of its own gets a rigid joint to its carrier.
- **Bevel meshes on perpendicular axes** are found by tooth-zone overlap instead of pitch-circle
  distance: the axes must intersect (gap under 1 LDU), and points sampled on gear A's tooth band
  must lie inside gear B's band. This found the 90° bevel pairs up the Hockey Stick Lift's vertical
  shafts, which the circle test missed.
- **Tilted meshes** (2026-10-28): at any other angle, a bevel or double-bevel gear meshes with
  another gear by the same tooth-zone test, as long as the bands overlap on one side only (the
  contact sits at least 0.7 pitch radii off both axes, so two gears nearly on one axle don't mesh
  all round). Akiyuki's Five Tilted Rings needs this: a 24T 14° off an upright 20T double bevel,
  and two 12T double bevels 3° apart. These are `MeshKind::Bevel` with no phase check.

### As built: missed pin and axle joints (2026-10-27)

The contact-stops work reported joints connectivity misses, where parts that are really joined move
apart and pass through each other. Both reported cases are **placement slop**, not detection
faults: the part data and the cylinder test are right, and the parts are placed off their holes.

- **6558 long pin in a 3649 40T's hole** (NDL-GBC Workshop Module): only the older
  `PKH2022_WorkshopModule.io` has it. A 41678 holding two 6558s sits 0.79 LDU off the gear's pin
  holes, and a third pin is 0.50 off. The `workshop_module_final_*.ldr` versions are exact and
  every pin is joined. **Check placement** lists them as near misses.
- **Catch and Spin robots** (`A18050_54`/`_55`): the robots mix 17° and 18° rotations. The
  robot's 99008 axle (`A18050_63`) runs through the two 11478 thin beams 0.79 off, and the other
  99008 runs through the centre 24014 1.72 off. Without these joints the robot's insides form no
  loop: the frame (3706 cross axle with the 32184s) and the inner 4-bar hang free. The 4-bar is
  crank 99008 + 60483 → coupler 32140 → rocker 24014 + 6536. These two misses, with 87083 in a
  Beam 5 0.57 off, are the model's only 8 near misses. The 43093 / 32316 / 60483 crank really
  does hang on the 32073 by its round hole, as the file places it. The 32126 toggle joints'
  pin holes are empty.
- **Fit check:** across Catch and Spin, coaxial pairs that the section fit rejects are only 43093s
  against a radius-4 tube, which is correct.

**Tried and rejected: joining an axle that runs right through a hole up to 2 LDU off.** The
argument was that an axle that far off would cut through the holed part's wall. The rule took the
contact only between bodies nothing else joined, and it closed Catch and Spin's robot loops
(30 → 34). It also joined many other parts: BallFactory_v2 went from 446 loose parts to 199, and
ZigZagStairs went from *runs with gaps* to *runs*. But 4 models went to *blocked* with binding
linkages (GBC-PassCircle, JKBrickWorks-RobotDreams, BasketBall_shooter V0.5 and V0.75): their slop
joints close loops that don't quite close. Offsets don't separate the good cases from the bad ones
(0.5–1.3 LDU in the regressions, 0.8 and 1.7 in the robots). Slop stays slop.

**Instead, overrides:** `CatchAndSpin_contacts.ldr` (the copy with contact stops) has
`0 !KINEBRICK JOINT … kind=turn` lines for the six robot joints. Each one turns about its **hole's**
line (`axis=<hole id>:cK`). About the axles' lines, the robot's 4-bar locks and the whole robot
turns with its drive. With the holes' lines, the 4-bar runs: the crank turns at about 50 rpm in
the robot, and the centre 24014 at 22 rpm. The robot's hand still pushes into the side frame a little, and those stops give way
(*Parts pass through each other*). The arms only swing once the 24014 has gear data.
Test: `an_axle_through_a_hole_a_little_off_stays_a_near_miss_until_overridden`.

**Planned:** see [P4S part 2](../plans/p4s-part2.md) for the next additions to this spec.

## 9. API

```rust
pub fn build(input: ConnInput) -> ConnectivityGraph;                       // full (parallel matching)
impl ConnectivityGraph {
    pub fn update(&mut self, input: ConnInput, changed: &[PartId]) -> GraphDelta;
    pub fn attached_assembly(&self, p: PartId, through: JointFilter) -> Vec<PartId>;  // "select attached"
    pub fn rotating_train(&self, c: ClusterId) -> Vec<ClusterId>;          // follows revolute + couplings
    pub fn explain(&self, a: PartId, b: PartId) -> Explanation;            // contacts, subspace, verdict
}
pub fn snap_candidates(g: &ConnectivityGraph, moving: &[ConnDef], pose: Pose, radius: f64) -> Vec<SnapCandidate>; // for S12
```

## Performance budget

| Op | Budget |
|---|---|
| Full build, 5k Technic parts (≈ 40k connectors) | < 80 ms on 8 threads |
| Full build, 20k parts | < 300 ms |
| Incremental single-part move | < 2 ms |

## Tests

- Golden graphs (insta, as text: joints with kinds, clusters, couplings) for
  `tests/models/conn/`:
  - beam + 2 pins = rigid;
  - axle through round holes = revolute;
  - friction pin;
  - ball joint;
  - turntable;
  - each gear-pair combination: 8/24 spur, 12/20 double bevel at 90°, worm/24, rack/pinion, a
    turntable's internal gear, a differential;
  - a phase-invalid mesh.
- A property test: random rigid transforms of a whole model give an identical graph (invariance).
- A mutation test: delete one pin of a two-pin connection and the joint becomes revolute.
