# S05 — Mechanism model and kinematic solver (`kb_mech`)

## Purpose

Turn the connectivity graph (S04) into a **mechanism**: bodies, joints, couplings and drivers. Then
answer three questions:

- How many ways can it move (DOF), and is it jammed?
- Given driver motions, where is every body (kinematics)?
- What rigid-body structure does the dynamics (S06) need?

This replaces LDCad's per-model Lua ratios and hand-built joint trees with a **global constraint
solve**.

## 1. Model

```rust
pub struct Mechanism {
    pub bodies: Vec<Body>,              // one per non-ground rigid cluster (+ body 0 = ground)
    pub tree: Vec<TreeJoint>,           // spanning-tree joints: body i's parent and joint kind → generalized coords
    pub closures: Vec<ClosureJoint>,    // non-tree joints → position constraints Φ(q) = 0
    pub couplings: Vec<CouplingCon>,    // gear/chain/belt/rack/worm/diff → linear relations on joint coords
    pub drivers: Vec<Driver>,           // which coords are driven (ideal or motor; S06/S07)
    pub islands: Vec<Island>,           // independent sub-mechanisms (solved separately, in parallel)
}
pub struct Body { pub cluster: ClusterId, pub mass: MassProps /* SI, about the body origin */, pub rest_pose: Pose }
pub struct TreeJoint { pub body: BodyId, pub parent: BodyId, pub kind: JointKind, pub frame_in_parent: Pose, pub frame_in_child: Pose,
                       pub q_index: Range<usize> /* 0 (rigid to ground is impossible here), 1 (rev/pri), 2 (cyl), 3 (sph, as a quaternion with 3 velocity DOF) */ }
```

Generalized coordinates `q` are **relative joint coordinates**: a revolute angle, a prismatic
displacement, a spherical quaternion. Using relative coordinates is the central choice. It means:

- An axle spinning in a frame is exactly one scalar, with no drift and no constraint error.
- Gear relations become **linear** in `q` (§4), even for gears riding on moving carriers
  (planetaries, differentials, turntable-mounted gearboxes).
- Tree-shaped mechanisms (almost all GBC drivetrains) need no constraint solving at all for
  positions.

## 2. Building the tree

1. Bodies are the clusters (S04 §5). The ground cluster is body 0, the root. If several components
   are disconnected from ground, each gets a **virtual floating root** (a free 6-DOF joint to the
   world). These bodies fall in the physics world (S08), or are frozen in kinematic-only mode.
2. Spanning tree by BFS from ground over **non-rigid joints**. Weight the edges to prefer revolute
   over spherical over prismatic, and prefer the shortest path to ground. This keeps gear carriers
   close to the root, which keeps coupling relations short.
3. Every non-tree joint becomes a **closure** constraint (loops: 4-bar, crank-slider, two bearings
   that the cluster detection didn't merge, and so on).

## 3. Coordinates per joint kind

| Kind | q | q̇ dim | Notes |
|---|---|---|---|
| Revolute | θ (rad, unwrapped, f64) | 1 | Unwrapped, so gear phase is exact over hours of sim |
| Prismatic | s (m) | 1 | |
| Cylindrical | θ, s | 2 | |
| Spherical | unit quaternion | 3 | Renormalize after integration |
| Free (floating root) | pose | 6 | Handed to S08 when dynamic |
| Friction | as the inner kind | as inner | + friction parameters for S06 |

## 4. Couplings as linear relations

For a gear mesh between gear features on bodies G_a and G_b, find the path in the tree from G_a to
G_b. The relation is linear in the relative revolute coordinates on that path **when the axes are
fixed relative to a common carrier body C**, which holds for every real LEGO gear train. Use
Willis's equation:

```
T_a · (ω_a − ω_C)·n_a  ±  T_b · (ω_b − ω_C)·n_b  = 0
```

Here each ω is expressed through tree joint rates as a sum of the joint velocities along the path
from C. Because each gear axis is fixed in C, every term is a **constant linear combination of
q̇** (axis projections are constant). So the relation integrates exactly to a position relation:

```
c · q = c · q_0      (the phase constant captured at mesh detection; S04 §6)
```

Couplings therefore become **linear equality constraints `A q = b`**, stored sparse.

- **Spur/internal/bevel/crown:** as above, with sign and ratio from S04.
- **Worm:** `starts · θ_worm_rel − T_wheel · θ_wheel_rel = const`. The self-locking behaviour is
  dynamic (S06), not kinematic.
- **Rack–pinion:** `r · θ_pinion_rel − s_rack_rel = const`.
- **Chain/belt** (S09): for each pair of members on one loop, `T_i θ_i = T_j θ_j` (teeth for chains,
  radii for belts), same sign. The chain's own coordinate `s_chain = r_i θ_i` is exported for
  rendering links and for moving chain attachments (S09).
- **Opaque differential** (single-part diffs with no modelled spiders):
  `2 θ_case − θ_a − θ_b = 0`, all relative to the common carrier. If the diff is built from real
  bevel gears, the generic bevel coupling handles it automatically, with the case as the carrier of
  the spider axles.
- **Non-fixed axes** (rare): two gears whose centre distance can change, e.g. gears on two arms of
  a linkage. This is not linear.
  - The coupling becomes a **conditional contact**: it is enforced only while the S04 mesh test
    holds at the current pose, and re-tested each step.
  - When it is enforced, the relation is the instantaneous velocity relation, linearized at the
    current pose.
  - A diagnostic says "gear mesh on moving axes: approximate".
  - As built: the diagnostic only, and swing-arm gears, the one common case, are solved exactly
    (see *As built: swing gears*). `Coupling::carrier_exact` is false when the carrier search fell
    back to the common ancestor; the warning is shown while a gear axis of such a coupling moves
    relative to that carrier (`Mechanism::coupling_axes_move`, from the solved velocities), not
    for loose frame pieces that nothing moves.

## 5. Drivers

```rust
pub enum DriverKind {
    Ideal { coord: usize, motion: Motion /* ConstSpeed(rad/s) | Profile(curve) | Manual(drag) */ }, // debug + editor posing
    Motor { coord: usize, motor: MotorInstId },   // torque source, handled in S06/S07
    Manual { coord: usize },                      // user drags a crank in the editor (S12 §7)
}
```

- The motor's housing body and output body define the coordinate. The motor is a **revolute joint
  between them**, so a motor mounted on a moving arm works.
- Ideal drivers are linear constraints `q_i = f(t)`, appended to `A q = b(t)`.

## 6. DOF analysis and diagnostics

Assemble the constraint Jacobian at the current pose:

```
J = [ Φ_q (closures, linearized) ; A (couplings) ; D (ideal drivers) ]
```

Compute rank by sparse QR (faer) with column pivoting, tolerance 1e-9 relative to the scale. Then:

- `dof = n_q − rank(J_without_drivers)`. This number is shown in the inspector.
- **Free DOF without driver**: report the null-space basis vectors. Map each to the bodies that
  move with it, highlighted in the UI ("this assembly is free to spin").
- **Jammed**: the coupling matrix forces a gear train to zero motion while a driver demands motion.
  - Detection: add the drivers. If `rank(J) == rank(J_without_drivers)` while a driver row is not in
    the row space, the system is inconsistent and the train is jammed.
  - Find a **minimal conflicting set** (the cycle of couplings) by deletion filtering. Report it:
    "gear loop 8T–24T–16T–40T has ratio product 0.833 ≠ 1: jammed".
  - In dynamics the motor simply stalls. Kinematics freezes the affected island and shows the
    diagnostic.
- **Redundant but consistent** constraints (two bearings for one axle, parallel gear paths with
  equal ratios): fine. Dependent rows are dropped by the QR.
- **Closure infeasible** (a linkage that cannot be assembled at this pose): Newton fails to converge
  (§7). Report the joint with the largest residual.

Island split: connected components of the bipartite graph between coordinates and constraints.
Islands are solved independently, and in parallel.

## 7. Kinematic solve per step (no dynamics: P3S/P4S, and editor posing)

Given the current `q`, the driver targets at `t+dt`, and the previous velocity `q̇`:

1. **Predict:** `q* = q + dt · q̇_prev`. Ideal drivers are set exactly.
2. **Linear couplings:** project `q*` onto `{A q = b}` (sparse least-squares projection with the mass
   matrix as the metric, so the light parts move, not the heavy frame). This is exact for tree +
   gear mechanisms. A cached factorization `(A M⁻¹ Aᵀ)` is reused until the topology changes.
3. **Closures** (if any): Gauss–Newton on `Φ(q) = 0` jointly with `A q = b`, starting from the
   projection.
   - Typically 2–4 iterations; at most 10; tolerance 1e-7 m. Use a damped (Levenberg–Marquardt)
     step if the residual grows.
   - Spherical coordinates are updated via the exponential map.
4. **Velocity:** `q̇ = (q_new − q) / dt`, then project onto the null space of J (velocity-level
   consistency).
5. **Forward kinematics:** body world poses from the tree (parent pose × joint frames). Done in
   parallel per island.

Singular configurations (dead centre of a crank-slider driven from the slider) are handled by the
damped step plus momentum from `q̇_prev`. Kinematic mode shows a "dead point" warning when the
smallest singular value of `Φ_q` restricted to the free DOF drops below a threshold.

## 8. Joint limits

From `JointLimit` features or user overrides. Limits are applied as inequality clamps in the
projection (an active set with at most a few iterations). In dynamics they become unilateral
constraints (S06 §4).

## As built (P3S)

**Crate:** `crates/kb_mech`, using nalgebra for the small dense solves.

**Bodies and tree.**
- **Bodies** are connectivity clusters.
- **Ground** is the cluster with the most parts, with ties broken by its number of joints to other
  bodies.
- **Tree:** a breadth-first spanning tree over revolute relations between bodies. Coaxial
  duplicates (several bearings on one axle) collapse to one edge.
- **Coordinates:** each tree body gets one angle `q` relative to its parent.
- **Pins that stay still** (2026-11-11, `kb_mech::still_pins`). A body that is nothing but a pin
  or a bare axle gets no coordinate: it is a fixed leaf of its parent, and the bodies that hung
  on it hang on that parent, by their own joints (their lines are in rest coordinates, so they
  stand as they are). `Mechanism::still_pins` lists them. With a joint of its own such a body
  shared every turn of what sits on it, either way, and nothing but special cases in the friction
  and contact solves kept it from spinning. A body qualifies when all of this holds:
  its parts are thin (every corner of each part's box within `PIN_REACH` = 14 LDU of the body's
  axis; a part without a box does not count) and have no features;
  every joint of its parts to another body turns about the body's own axis, is not forced by an
  override (a linear actuator's input is such a part, and its screw is added after the build),
  and is not to a motor;
  none of its parts is in a mesh (belts and friction drives included), a rack, a ball joint or a
  channel;
  every body hanging on it turns about its line, without sliding or swinging;
  it is not on a rack's path, and has no assumed axis.
  A pin on a linkage loop qualifies like any other (second step, 2026-11-11): the loop is left
  with its bars' joints. A loop whose only freedom was its pins' spin then has none, which is
  what it has. Bars alone without freedom are a rigid frame: their island is `Idle`, as before.
  A gear train its loops hold rigid (`free_dof == 0` when the islands are built) is `Bound`;
  when no motor or driver is in it, it is no problem (as a `Locked` train nothing drives is
  none), the Mechanism panel counts it with the gear trains nothing drives that can't turn, and
  a report counts it as `held_trains`, not `binding`. CatchAndSpin has two, at its linear
  actuators: each actuator is one rigid part in that file, in one body with a gear. Before, each
  train passed as free by the spin of a pin on its loop. (The friction and contact holds of 2026-11-11
  above still keep a pin that does not qualify from spinning.)
  What follows: a pin or bare axle cannot be driven (`set_driver` says no), a string over one
  slides instead of rolling it, and a limit set between a part and what its pin sits in is a
  limit on the part's one joint (it was a two-joint limit).
- **Floating roots:** bodies not reachable from ground become fixed roots of their own.

**Gear couplings (Willis).**
- Each gear mesh becomes the row `(ω_B − ω_C)·b̂ = ratio·(ω_A − ω_C)·â`. Each ω is a sum over the
  body's full root path at the current pose, so shared ancestors cancel.
- **The carrier `C`** is the first body on the tree path between the two gears in which *both*
  gear axis lines stand still: every joint between the gear's parent and `C` turns about that same
  line.
  - This is not simply the lowest common ancestor. For a planetary set it is the arm, which the
    planetary test proves.
  - For ordinary trains it is the frame, so the rows are constant and integrate to exact phase.

**Islands and solving.**
- Coordinates linked by coupling rows form islands.
- Each driven island is solved per step by least squares (SVD; tolerance 1e-9 × the largest
  singular value).
- A residual above 1e-6 relative means the island is **jammed**, and it holds still.
- Undriven islands hold still (kinematic mode).

**Island states.**
- **Locked:** the gear rows alone remove every degree of freedom. A loop whose ratios disagree is
  reported with its meshes, by propagating speeds breadth-first; this is exact for fixed-axis
  trains.
- **Frozen:** the train is held only because one of its bodies sits in a linkage loop.
- **Moving** and **Idle** are as expected.

**Linkage loops** (non-tree revolute joints) are detected. Their bodies are frozen with `q̇ = 0`
rows until P4S adds loop-closure solving.

**Motors.**
- `Motor` part data (S03) marks the output connector as spinning, which turns the
  housing–output joint into a revolute.
- `Mechanism::motors` lists housing body, output body and nominal rpm.
- `run_motors()` places ideal drivers at those speeds until the real motor model arrives in P6.

**Assumed axes.** A floating body whose gear meshes with a mounted train is assumed to turn about
that gear's axis, relative to the frame (`Body::assumed`). This covers motors and parts we have no
data for yet.

**Not built yet:** the position projection (§7 steps 2–3) and drift correction for trains whose
rows depend on the pose; joint limits (§8); the opaque-differential coupling; rack/pinion and chain
couplings.

**Results on the author's models (P3S):**

| Model | Gear trains | Motors | Turning | Held by linkage loops | Locked | Jammed |
|---|---|---|---|---|---|---|
| TRON-Steppers | 67 | 27 | 26 | 1 | 0 | 0 |
| GBC-Tower-II | 32 | 28 | 27 | 2 | 1 (24T on an axle locked through three axle-hole bricks) | 0 |

## As built (P4S)

**Loop joints.** Every relation between bodies that is not a tree edge closes a loop
(`Mechanism::closures`, a `Closure { a, b, line, slide }`).
- A **revolute** loop joint pins two points on its axis, 20 LDU apart, to both bodies: 6 rows from
  point Jacobians `u × (x − c)` along the root paths.
- A **slide** loop joint lets three points of `b` move relative to `a` only along the slide, all by
  the same amount: 6 perpendicular rows plus 2 equal-travel rows. Each row is `w·(x_b − x_a)` with
  `w` fixed in `a`, so its derivative carries the extra term `ω_a·(w × (x_b − x_a))`.

**Slides.** A body joined to its parent by a prismatic relation (S04 P4S) gets a translation
coordinate only if it sits on a loop (a crank-slider). Elsewhere it rides with its parent: friction
holds such slides in a real model (S04 §4.1), and nothing pushes them. A slide's travel stops at
the ends of its axles and at the next part on its line (*As built: slides stop at the next part*). Poses compose `parent × T(d·q)`; slide
coordinates add `d` to point Jacobians and nothing to angular velocities. A gear axis still stands
still across a slide parallel to it (carrier search).

**Each step:**
1. Velocities: least squares over the island's gear rows, loop rows and driver rows.
2. Integrate `q += q̇·dt`.
3. Newton projection: up to 10 least-squares corrections of the loop mismatch, keeping drivers
   and gear rows, until every loop is closed below 1e-6 LDU.
4. A loop still open by more than 0.05 LDU means the linkage **binds** (a rigid shape or a dead
   point): the island's coordinates are restored and it is marked `Bound`.

**Diagnosis.** `conflicting_constraints(island)` finds a minimal set of gear meshes, loop joints
and drivers that still contradict, by deletion filtering. The Problems list paints those parts red
and names them. The app refreshes problems when an island gets stuck mid-run and focuses the first
blocker.

**Island states** are now Idle, Moving, Locked, Jammed and Bound. "Frozen" is gone, since loops
move. An undriven loop with no freedom and no gears is a rigid truss and stays Idle. Bound is kept
for gear trains held by a linkage, and for driven linkages that cannot move.

**Cylindrical joints.** An axle in a round hole can also slide along itself.
- The spanning tree takes such joints last, so in a loop they tend to become the loop joint. A
  cylindrical loop joint keeps two points of `b`'s axis on `a`'s axis (4 rows), leaving turning
  and sliding free.
- A tree body on a loop whose joint is cylindrical also gets a slide coordinate
  (`Body::slide_coord`); its pose is `parent × T(axis·s) × R(axis, q)`.
- Away from loops, sliding stays locked.
- Example: in ZigZagFlag an eccentric pushes a vertical shaft assembly up and down its own axle,
  through a perpendicular connector riding on another axle.

**Universal joints** (P4S part 2, T2) are Cardan loop joints, `ClosureKind::Cardan`. The cross
keeps the two fork pins at 90°: one row `g = u_A·u_B` with `u = R·yoke`, so
`ġ = (ω_A − ω_B)·(u_A × u_B)`, closed by the same Newton projection as the other loops.
- This gives the exact Cardan motion, `tan θ₂ = tan θ₁ / cos β`. The tests check that a 30° joint
  swings between cos β and 1/cos β, that a straight joint is exactly 1:1, and that a double Cardan
  in Z arrangement has constant velocity within 1e-6.
- Ends without a yoke, or whose yokes are not at 90° in the model (within 0.02), fall back to the
  1:1 coupling and are listed in `Mechanism::ujoint_fallbacks`.
- A free-floating U-joint end, or an intermediate shaft held only by its two joints, is assumed to
  turn about its shaft, as floating gears are.

**Coordinate noise.** Real models are placed to about 1e-3 LDU, so loop rows are never exactly
consistent.
- Singular values below 1e-3 count as noise, both in the rank (DOF) and in the least-squares
  solves. A loop joint that differs from a tree axis only by rounding no longer pins a shaft.
- The conflict search uses the same tolerances as the velocity solve.
- A loop whose joints all turn about (or slide along) one line constrains nothing and is dropped.
  Examples: an axle in several bearings, a hinge on two coaxial pins, a beam riding on the axle
  it carries.
- Joint lines on one body within 0.2 LDU of each other (`SAME_AXIS`) are one axis. Each body's
  children and loop joints are moved onto its first such line (its own axis, else its first
  child's), so a shaft does not wobble in its other bearings. In BasketBall_shooter V0.76 a gear
  axle turned about a frame hole 0.1 LDU off, and its beam bearing, held by a snapped pin, bound;
  in colortest two axles in a joiner are 0.02 LDU apart. A body then turns at most 0.4 LDU off its
  real joint, under the 0.5 LDU at which the report counts a joint apart (0.5 here opened
  CardanLift and Oval by up to 1 LDU). Test: `an_axle_in_a_frame_hole_slightly_off_turns_in_a_closed_gearbox`.
- Islands with loops accept a relative velocity residual up to 1e-3 (gear-only islands keep 1e-6).
  The position projection decides binding, at 0.05 LDU.

**Benchmark: Akiyuki's Hockey Stick Lift** (corrected copy with the PF M motor's output on the
drive axle; the original files are untouched).
- One driven island: 31 coordinates, 17 gear meshes, 11 loops. Four free DOF: the motor plus three
  pins that may spin freely in their holes (least squares keeps them still).
- Three fixes in other crates made it run:
  - bevel meshes on perpendicular axes (S04);
  - axle holes for angle connectors (S03);
  - slides: the top stage is a crank-slider whose lever slides along two axles (S04).
- It runs for 10 s without binding at about 0.09 ms per 240 Hz step.

**Regression models (motors run for 2 s):**

| Model | P3S | P4S |
|---|---|---|
| TRON-Steppers | 26 trains turning | 27 turning, 0 binding after 10 s |
| GBC-Tower-II | 27 turning (linkage bodies frozen), 8 locked | 26 turning (2 of them through linkages), 9 locked, 1 driven linkage binding |

The binding tower train was first blamed on a "slotted" 32065, but 32065 is a plain 7 × 0.5
liftarm. After the cylindrical-joint and noise fixes, no tower train binds.

**Not built yet:** pins sliding in slots, ball joints, and interference checks. (Channels, a
roller between two beams, came later: see "As built: channels".)

## As built: planar loops tolerate small tilts

A revolute loop joint on a planar loop (every joint on its tree path turns about an axis within
1° of it, or slides across it) is closed in the plane only: one point of the axis, two rows,
instead of two points in 3D. A four-bar whose bearing is placed 0.3° tilted used to lock (its
out-of-plane rows leave no freedom); now it moves. A truly flat loop moves the same either way.
- Test: `a_four_bar_with_a_slightly_tilted_bearing_still_turns`.
- Cylindrical loop joints keep their full rows: with in-plane rows only, BallFactory v2 ran but
  Oval stalled where it used to run, for a reason not yet understood.
- Not covered: spatial loops (Catch and Spin's fork gearbox, whose loop runs through two
  perpendicular axles) with small tilts.

## As built: channels (scotch yokes)

Akiyuki's Catch and Spin lifts its steps with a scotch yoke: a round pin joiner (62462) turns on
a crank throw between the two Beam 9s of each step, one stud apart, and pushes the step up and
down its axles.
- **Data (S03):** a `Roller` feature (centre, axis, radius, length) marks a round outer surface;
  62462 has one (r 10).
- **Detection (S04, `kb_connect::channels`):** a roller touches a face of another part's local
  bounding box when its axis lies along the face (within 1°), at its radius from it (within
  0.5 LDU), with the line of contact on the face. A channel is two opposite faces of different
  parts on one body. A roller on one face only (a cam pushing one way) is not a channel.
- **Joint:** `ClosureKind::Channel`, a loop joint: two points of the roller axis stay on the
  channel's mid-plane (two `w·(x_b − x_a)` rows, as for slides). Turning and sliding along the
  channel are free. Being on a loop gives the step's slide its coordinate.
- **Not modelled:** the channel's ends (the roller running off the beams), and one-way cams.
- Tests: `scotch_yoke_follows_the_crank_pin_across_its_channel`,
  `a_roller_on_one_face_is_not_a_channel`. On Catch and Spin the four rollers are found and all
  three steps travel ±40 LDU, the full throw.

## As built: least motion for free joints

Joint freedom that no constraint decides used to be resolved by the smallest joint speeds. A part
hanging from a crank pin on one joint then turned with the crank, and a free pin turned with its
parent. Instead, the solution moving bodies least in the world is chosen:
- Each body is weighted by √(part count), like inertia.
- The choice is lexicographic: first the least world rotation, then, within what rotation leaves
  open, the least movement of the body's centroid.
- This applies in driven islands (within the constraint null space) and to unconstrained free
  joints hanging off moving bodies (`hang_free_parts`).
- Test: `a_part_dangling_from_a_crank_pin_stays_level`.
- Free pins repeat a column of the rows, so these matrices are rank-deficient, and nalgebra's SVD
  can then return singular vectors that are orthonormal but do not multiply back to the matrix.
  A crank driven through a gear stopped as *Linkage binds* at the end of the rocker's swing,
  depending on speed and on the order of the parts. `pseudo_solve` and `null_space` check the
  result and go through `aᵀa` when it is wrong. Test:
  `a_crank_rocker_driven_through_a_gear_passes_the_ends_of_the_rockers_swing`.

## As built: swing gears

Plan: [`swing-gears.md`](../plans/swing-gears.md). Code: `crates/kb_mech/src/swing.rs`, rows in
`solve.rs`.

A **swing gear** is a gear (the *planet*) on an arm that pivots freely on the shaft that drives it
(the *sun*). The sun drags the arm round until the planet meets a frame gear (a *target*) and
drives it; turned the other way, the arm swings out and the target stops. GBC modules use this as
reverse-polarity protection, and with a target on each side as a reverser. Tooth contact holds the
arm only while it drives, so the arm gets a state, and the planet–target mesh row exists only while
engaged.

**Detection** (`Mechanism::build`, `Mechanism::swings`). A sun–planet coupling makes a swing when:
- its carrier is a body `A` (the arm) with a revolute coordinate about the sun's axis (0.5 LDU),
  and the planet is a body below `A`;
- the **base** is found from `A` upwards, past bodies turning about the pivot (the arm usually
  turns on the sun shaft, so its parent is the sun); the sun turns about the pivot relative to it;
- nothing else holds the arm: every loop joint from the arm's subtree goes to the subtree itself
  or to a *partner* (a body turning about the pivot relative to the base, not the sun or above it:
  the Pacer's second arm plate, tied to the first by the planet's axle); no motor and no other mesh
  touches the arm and its partners, except meshes with its own targets;
- there is a target: a spur-capable gear on a body outside the arm, its axis parallel to the pivot,
  overlapping the planet axially, standing still in the base, which the planet circle meets within
  40° of the modelled pose (or up to 3° behind it, for an arm modelled slightly into its target).
  Each meeting angle gets the direction that closes the gap there; per direction the nearest
  target counts. One target is a one-way swing, one each way a reverser.
- A mesh that connectivity found between the planet and a target (an arm modelled in mesh) is handed
  over: the swing owns it and it is not in `couplings`.
- A direction without a target gets a **clear angle**: where the planet's tips clear the other
  target by a tooth depth (centre distance + 6 LDU), else 15° past the other side's mesh angle.

**State and rows** (`SwingState`; arm angle `θ` about the pivot, relative to the base, 0 as
modelled; `ω_rel` the sun's speed the same way):
- `Held` at load and after `reset`; the arm stays where it was modelled.
- Before each step, from the velocities just solved: if `|ω_rel|` is above 1e-6 rad/s, the arm
  heads for the side `d = sign(ω_rel)`: `Swinging(d)`, or straight to `Engaged(d)` / `Clear(d)` if
  it is already there. A change rebuilds the islands and solves again, so on a reversal the mesh row
  drops in the same step and the output stops dead.
- Rows: the arm's angle is prescribed in every state. Pinned (`Held`, `Engaged`, `Clear`):
  `θ̇ = 0`, with the angle error as the position term in the loop projection. `Swinging(d)`:
  `θ̇ = sign(goal − θ)·d·ω_rel`, linear because the sun turns in direction `d`, so the arm keeps
  pace with the sun exactly. `Engaged(d)` adds the planet–target Willis row with the base as carrier,
  exact because the arm is pinned.
- After integrating, an arm that reached or passed its goal is pinned there, and the loop
  projection puts it exactly on the angle (it runs for islands with a swing off its angle too).
- A swing's rows link the sun's coordinates into its island always, count as gear rows for the
  rank, and are named by `Origin::Swing` in `conflicting_constraints`. A user driver on the arm
  turns its swing rows off.

**Reports:** the info problem *Swing gear: drives `<target>` when the motor runs forwards* (or
`<sun>` turns ±), with a caution when the model is more than 1 LDU off mesh; the warning *Gear mesh
on moving axes: approximate* for other couplings without an exact carrier while their axes move; `swing_gears` and
`swings_clear` in the test-pass record (verdict note *one-way* when a motor ran the way that drives
nothing); headless `KB_SWING_REPORT` (swings, state changes while stepping, couplings with an
inexact carrier) and `--drive motors --reverse`.

**Tests:** detection (one-way, reverser, modelled in mesh with the mesh handed over, an arm on a
linkage is not a swing); forward drives the target at the train ratio with the arm on its mesh
angle from the step it engages; reverse leaves the target still at the clear angle; reversal mid-run
gives engaged, clear, engaged with no jump; a reverser's output turns the same way both ways.
Pacer 2.2 (axle snap accepted): forward, the gearbox turns and the arm holds 41.40° from the
sun–target line; reversed, the gearbox is still.

**Out of scope:** gravity on a stopped arm, collisions while swinging, gears on two moving arms (the
diagnostic only), clutch slip (S06).

## As built: driving rings

Plan: [`driving-rings.md`](../plans/driving-rings.md). Code: `crates/kb_mech/src/shift.rs`, rows in
`solve.rs`; the fork in `kb_connect/src/channels.rs`; the ring's fit in `kb_connect/src/matching.rs`.

A **driving ring** turns with its axle and slides along it, between two **clutch gears** that turn
freely on the axle. Pushed into a gear's recess, it locks that gear to the axle. A **changeover
catch** pivots on a second axle with its tongue in the ring's groove, so turning the catch's lever
slides the ring: a gearbox with two drives and neutral.

**Pieces:**
- *Fit:* LDCad's `group=drivingRing1/2` connectors are imported (other groups are still left out),
  and a grouped connector matches only its own group. A grouped pair is a `ContactKind::Slide`
  (keyed, sliding), so the ring is a prismatic child of its axle.
- *Fork:* a `Roller` (the catch's tongue, `data/parts/6641.ron`) inside a `DrivingRing` feature's
  groove (within its width, between its floor and rim, across its axis) is a channel whose sides
  are the ring: the tongue's line stays on the groove's mid-plane. The loop it closes gives the
  ring's slide a coordinate.
- *Detection* (`Mechanism::shifts`): a ring on a slide, and per side the nearest `Clutch` face on
  its axis (1.5 LDU: the ring sits a little loose) facing it, on a body of its own, within 20 LDU of
  the ring's end. `gap` is the rest distance from the ring's end to the face.
- *State:* from the ring's offset `s` along its axis relative to the axle, the insertion on side `k`
  is `±s − gap`. At least `engage` deep is `Engaged(k)`; an engaged ring lets go 1 LDU shallower.
  Checked after every step; a change rebuilds the islands.
- *Rows:* while engaged, a 1:1 Willis row between the axle and the gear (carrier from
  `find_carrier`), treated like a gear row everywhere (islands, rank, exact rows in the velocity
  solve and the loop projection, `Origin::Shift` in conflicts).
- *Stops:* a `LimitSource::Clutch` limit on the ring's slide at `gap + depth` per side (fully home).
- *Detents:* `Mechanism::settle_shifts(lever)` moves the rings a lever drives to their nearest
  detent (home on a side, or centred) by turning the lever (`shift_to`). Drive mode calls it when a
  drag is released, so a ring never rests half engaged.
- *Shifting under drive:* a Drive mode drag of a lever keeps the other drivers (the motors) running
  beside the lever's own, and never hands the drag to a crank at the lever's stop.

**Reports:** the Drive mode status bar names each gearbox's state; `KB_SHIFT_REPORT` (rings, lever,
offset, state, axle and gear speeds); `--shift RING:SIDE` (`0`, `1`, `n`) turns the levers before a
headless drive.

**Tests:** grouped connectors import and only match their group (`kb_partdata`, `kb_connect`); a
synthetic gearbox where neutral drives neither output, each side drives its own at the gear ratio,
the stop holds the ring however hard the lever is pushed, and a lever let go half way clicks back to
neutral (`kb_mech`). Ball Factory V3 (`Drive Switch Gears`): with the input axle driven at 30 rpm,
neutral, side 0 and side 1 each turn the expected gear.

**Out of scope:** the catch's spring detents as forces, the ring's ridges as positions (the stops are
the recess floor), dog phase (the ring engages at any angle), torque through the lock (`torque.rs`
does not see it yet).

## As built (P4S part 2, T3: joint limits)

**What is limited** (`Mechanism::limits`, `crates/kb_mech/src/limits.rs`). A `Limit` bounds a
*value*, relative to the model's pose (where it is 0), to `[lo, hi]`. The value is either:
- a joint coordinate (`LimitOn::Coord`): rad for a revolute, LDU for a slide; or
- the slide inside a slide or cylindrical loop joint (`LimitOn::Closure`): `s = w·(x_b − x_a)` at
  the joint's axis point, with `w` the axis fixed in `a`.

Each value has a velocity row, so the solver handles both kinds the same way.

**Sources:**
- *Engagement* (automatic): for every slide, scan along it for the travel over which each
  cylinder contact between the two bodies keeps at least 1 LDU of engagement (the S04 contact
  threshold), using the contact ranges from S04. A part can no longer slide off its axle.
- *Blocked* (automatic): the next part on the slide's line stops it (*As built: slides stop at
  the next part*).
- *Data*: `JointLimit` features (S03) narrow the allowed engagement of a connector.
- *Override*: `0 !KINEBRICK LIMIT` lines (S13), on any tree joint coordinate.

**Solver:**
1. **Velocity pass (active set):** after the normal solve, a value at a bound whose rate points
   outward gets a hold row `ṡ = 0`. Solve again, at most 3 passes. If the drivers can no longer be
   met, the island becomes `AtLimit` and holds still (`IslandReport::at_limit` names the limits).
2. **Step:** if a value would overshoot a bound, the island's step is shortened so it lands on it.
3. **Newton projection:** values past a bound are pulled back and values at a bound are held,
   together with the loop rows.
4. Coordinate limits are clamped after each step.

**Problems:** "Stopped at a limit" names the part, the reason (off its axle, end of stroke, the
model's own limit) and where it stopped, e.g. "4519 cannot turn past the limit set in the model
(at +30° from its position in the file)".

**Tests:**
- engagement travel of a slider on guide axles (exact edges);
- a crank-slider whose guides end early stops exactly at the end;
- a sleeve in a cylindrical loop joint stops at the end of its axle;
- `JointLimit` data narrows the travel;
- an overridden crank angle stops the train, and reversing the driver frees it.

The six benchmark models have between 8 and 119 limits each (TRON none) and none trips.
End to end, a CardanLift copy with a `LIMIT` on the motor's output stops at +30°. These are planned in [P4S part 2](../plans/p4s-part2.md).

## As built: exact gears and drivers, motors against their housing

Found on the Sawtooth GBC module: its PF M motor orbited the 24T it drives, and once mounted, the
drive bound after a quarter turn of its cranks.

**Gear and driver rows are exact.** Steps 1 and 3 of "Each step" (P4S) no longer solve every row
together. Gear, swing-arm and driver rows hold exactly (their minimum-norm solution). Loop and
limit rows are then fitted as closely as possible within the freedom those leave
(`exact_then_fit`).
- Why: loop rows carry the model's coordinate noise (rotations off by about 1e-6). Solved together
  with the gear rows, that noise slipped the gears. Sawtooth's two cranks are geared 1:1 and carry a
  lift bar as a parallelogram. They drifted out of phase by about 1e-3 rad. Near the parallelogram's
  change point (cranks along the line of centres), a slightly non-parallel four-bar needs very
  different crank speeds, and the solve gave up (`Bound`).
- States: if the gear and driver rows contradict each other (relative residual above 1e-6), the
  island is `Jammed`, whatever its loops do, and forcing (driving on past binding) does not
  override that. Otherwise the linkage tolerance (1e-2) applies to the whole solution as before,
  and the error now lands on the loop rows.
- The Newton projection stops for an island once its mismatch no longer halves. With gears held
  exactly, noise can leave a loop open by about 1e-5 LDU for good, which spent all 10 iterations on
  every step. The 0.05 LDU binding test after the projection is unchanged.

**Motors drive against their housing.** A driver may name a reference body and axis (`Driver::
reference`). Its row is then `(ω_output − ω_housing)·axis = speed` over both root paths, so shared
ancestors cancel (the same construction as a gear row with its carrier). `run_motors()` sets the
housing as reference whenever something holds the housing: it is ground, it has a parent other
than its output, it has children, or it closes a loop. A housing that hangs on nothing but its own
output (a motor whose mounting we do not model) is taken as held still by hand, and the output
turns relative to its tree parent as before. Before, every motor drove its output relative to its
tree parent. When the tree reached the output through some other body, the motor turned against
that body. On Sawtooth that was a free bracket, which then orbited the 24T like a planet carrier.

**Data and placement** (other crates, same investigation):
- The PF M motor (58120) takes studs (`takes_studs: Some(true)`, S03). Its underside has anti-stud
  tubes but it has no studs of its own, so plates pressed onto it were ignored and the housing hung
  on its output alone.
- One of Sawtooth's toggle joints sits 0.52 LDU off its crank axle, just past the 0.5 LDU contact
  tolerance (S04). That tolerance stays (see [P4S part 2 §7b](../plans/p4s-part2.md)). A corrected copy,
  `Sawtooth_fix1.ldr`, moves the toggle, its T-beam and two axle-pins by 0.52 LDU along the axles.
  The original file is untouched. Once built, the T9 near-miss detector should report this offset.

**Results:** `Sawtooth_fix1.ldr` runs its motor for 10 s (about 22 crank turns, through every change
point) with the housing still and loop error below 1e-4 LDU.

**Tests:**
- `geared_parallel_cranks_pass_their_change_points`: two cranks geared 1:1 through an idler carry a
  coupler; the second crank is tilted by 1e-6 rad. Before, it bound at the first change point
  (π/2). Now it runs three turns with the crank phases equal to about 1e-13 rad.
- `a_motor_drives_its_output_against_its_housing`, `a_motor_hanging_on_its_output_alone_is_held_still`.

**Still to check:** the benchmark models (TRON-Steppers, GBC-Tower-II, CardanLift, Hockey Stick
Lift, ZigZag) were not re-run with this change.

## As built: frames of separate assemblies (test rigs)

- **The ground**, when no `GROUND` override names it: start from the largest body, as before,
  and take the frame of the group of bodies joined to it. The frame is the body the most others
  are joined to, then the one with the most connectors, then the most parts (`frame_of`). A
  small rig then stands on its beam, not on a gear that is bigger than the beam with its axle.
  In a closed linkage every bar has two neighbours, and the connectors pick the long beam, not
  a pin.
- **Separate assemblies:** every other group of joined bodies gets a frame of its own
  (`Mechanism::frames`), by the same rule. It is grounded: its frame holds still and its joints
  move.
  - Groups with a chain link are left out, since the chain moves them.
  - A body joined to nothing stays a floating root, which the problems list as *Loose*.
  - The app lists each separate frame as an info problem, *On its own frame*, instead of *Loose*.
- **Bench:** the main ground is unchanged in all six bench models. TRON-Steppers and GBC-Tower-II
  have one moving body fewer, and GBC-Tower-II one gear train fewer: one of their detached groups
  now stands on a different body than its first one. The frames chosen in the bench models are
  all structural parts (beams, plates, pins).
- **Chain links' hinges** are left out of the tree: joints between two links of a closed loop
  are skipped, since the chain drive moves every link along its path. 3711 links get pins and
  holes from the shadow library. Before this they hung from one link as a rigid string, which
  slid as one piece instead of running round the wheels. GBC-Tower-II's 33 × 3711 loop went
  from *locked* to *not driven* in `docs/conveyors.md`.
- **Test:** two alike rigs and a stray part. Each rig stands on the part its shafts turn in, even
  with a bush making a shaft's body the largest. The stray part stays loose, and the second rig's
  gears turn while its frame holds still.

## As built: closing a gap (`Mechanism::close_gap`, plan build-helpers B3)

- A revolute closure whose ends are apart at rest: `Closure::to` is `b`'s axis, which the rows
  bring onto `line` (`a`'s). With `to: None` closures work as before.
- `close_gap(a, b, line, to)` adds such a closure and projects the island's coordinates onto
  every loop of the island: least squares, gears held exactly. It halves a Newton step until the
  error shrinks, so the pose only ever gets nearer, and returns the gap left.
- **Tests:**
  - the crank-rocker with its coupler swung 0.4 rad off the rocker's pin closes onto the closed
    form (±1e-4 LDU), the crank turning less than the swing, and then runs closed;
  - a rocker 260 LDU away stops at the bars' nearest approach, 140 LDU.

## As built: contact stops

Code: `crates/kb_mech/src/contact.rs`, rows in `solve.rs`; the `CONTACT` line (S13) in
`kb_app::overrides::contacts`. Step 1 of making Akiyuki's Catch and Spin work: its robots stand
on the frame until a ball is caught (step 2: balls that push back; step 3: which motion gives way
under load, the robot lifting).

**Opt-in, named pairs.** Parts a model names in `0 !KINEBRICK CONTACT a=<ids> b=<ids>` lines stop
against each other; nothing else does. Stops between every pair of parts that are not joined were
tried first and stalled 78 of the test-pass models (51 with only pairs apart at rest), nearly all
on modelling gaps elsewhere: joints connectivity did not find (a pin through a gear's hole; in
TwinLifters a crank's 44809 whose second hole sits 0.96 LDU off the step's Axle 8, so the crank pin
sweeps through a step held still), gears without tooth data. Even with give-way rules the robots' own loose insides kept triggering stops, and a 46k-part
model ran 3× slower. Naming the contacts that matter is exact and costs nothing elsewhere.

**Detection.** `Mechanism::set_collider` takes a `Collider`: the interference check's proxies
(`kb_collide`, Low LOD meshes shrunk by 0.5 LDU) of the named parts only, and the pairs. After
each step the parts of bodies that moved are checked (`World::check_moving`). A pair counts when
it overlaps more than 0.01 LDU deeper than before the step (contact depth from parry): parts held
at a stop stay a hair apart, which the intersection test reads either way. Parts whose triangles
cross count as at least 0.02 LDU in, whatever parry measures (crossing triangles measure
shallow, or nothing), so a pair that was apart and now crosses is always a hit: a beam let go by
its stops and coming down again used to sink in unseen for two steps, and the contact measured
there faced along the edges that crossed. Loose parts (not grounded) are not walls.

**Shapes** (plan `sim-engine.md`, SE8). A part whose mesh fills its convex hull is also
measured by that hull (`kb_collide::Proxy::hull`, worked out on first use): against another such
part the distance and normal are exact and cheap at any range (GJK), where two meshes' nearest
triangles give a slanted normal for parts passing each other and cost about a millisecond a
pair. The mesh fills the hull when a ball of radius 8 LDU (an axle's) rolled over the hull meets
the mesh before it is 1 LDU in, on all but 2 % of the hull's surface; within 7.5 LDU of the axis
of one of the part's own holes for a pin or an axle (part data, female cylinders) the hull is not
checked, since only what is joined there goes in. So beams, thin liftarms, axles, pins, half
bushes and axle joiners have hulls (the ball bridges an axle's grooves and the pockets between a
beam's holes); bushes (the band behind the flange), bent beams, frames, forks and wheels with
spokes do not. Parts with a gear, worm or rack in their part data never do: a ball that size
bridges the gap between two teeth, and a pawl sits in it. A pair whose hulls already overlap
where the parts are built is measured as meshes. Whether parts cross is still tested on the
meshes.

**Ahead of touching** (SE8). After each step that ran nothing in, pairs of hulled parts whose
boxes are within reach (twice the farthest any part moved in the step, at most 40 LDU), that
may stop each other and of which one moves by its weight are measured. (A part only a drive
pushes into a named stop comes by the hit below: looked ahead for, `CatchAndSpin_contacts`'
bases stopped 0.05 rad sooner, on the hulls, and a part inside one robot no longer met its
stop.) A pair closing fast enough to meet within two steps gets its
`Stop` then, at its nearest points, with the gap `g` between them; the row
`n·(v_a(x) − v_b(x)) ≤ g/dt` lets the next steps close it exactly. No step is refused or
shortened for it (`Mechanism::stops_ahead` counts them). A pair not closing that fast gets none:
parts sliding past each other a hair apart are left alone.

**A hit** (plan `sim-engine.md`, SE8a): a pair that was not looked ahead for (one of its parts
is measured as a mesh, or only a drive moves them), or that came faster than the reach. The step is refused for the islands that move the two
bodies: they go back to where it started, and a `Stop` is placed where the parts come closest
there: a point fixed in `a`, a normal fixed in `b` (apart, the line between the nearest points;
touching, parry's contact normal; the relative motion if that does not oppose it), and the gap
`g` still between them. Its row
`n·(v_a(x) − v_b(x)) ≤ g/dt` is one-sided: a push, never a pull, and in the next step the parts
close exactly the gap. Where nothing can give (a drive pushing the part straight in), the island
goes on that step at the share of its speed that closes the gap, and stops there in the next. Up
to four points per part pair, so a part pivoting about its first point is held too. A stop
between two moving bodies joins their islands (one pushes the other).

The step is shortened instead (6 halvings, to just before the parts go deeper, the loops closed
again, and a stop without a gap there), as every hit used to be, in two cases: a pair that
already has its stops sinks in (another face came into play), and a pair whose refused step did
not hold: it ran in again in the next step without its stop, because where the parts were
nearest was not where they met (a tooth coming round from the side). Such a pair is remembered
and shortened from then on. `Mechanism::steps_refused` and `steps_shortened` count the two.

**Solve.** As for joint limits, an active set: a stop the solved motion pushes into gets its row,
held *exactly* with the gear and driver rows (fitted with the loops' coordinate noise it gave a
little every step), and the island is solved again. The drive goes into whatever freedom is left
(least motion). A stop the motion moves away from is released.

With weight, the push of the stops changes the speeds as little as the masses allow. A pin counts
as held by its rubbing there (as in the weight solve): a coordinate that no row asks anything of
and that turns a body whose parts all turn on it, or moves under a thousandth of the island's
largest inertia, is given that inertia. Else the pin keeps the speed the contact takes from the
part it sits in, every step, and turns on while everything rests.

**Giving way.** If the held stops would stall the drive, they give way instead of stalling it:
the pair passes through each other (`Mechanism::passing`, the warning *Parts pass through each
other*, record field `contact_passes`) until the parts have been apart for 24 steps. Stops between
two moving bodies give way first, stops against the frame only if that is not enough. A linkage
that binds with stops in its island gives them up the same way. A pair also passes when no stop
can hold it: bodies the chains pose, a pair that goes deeper four steps in a row, or one with no
contact where the step was cut back. Those bodies then pass with all their parts. Which motion
should give way under load (the robot lifting off its stop) is step 3.

**Catch and Spin** (`CatchAndSpin_contacts.ldr`, a copy with `ID` lines on each robot's base
3749 axle pins and 32449 liftarm, and on the Beam 11s, 3069b tiles, 6091 curved bricks and 3622
bricks beside them; one `CONTACT` line). Before: each robot turned with its drive shaft at 50.6 rpm.
Now each base stops against Beam 11 and the tile within a few degrees, both robot bodies (27940 +
99010 turntable top, 20 parts) are still in the world at 1, 2 and 5 s, and the shaft's 12T bevel
turns the robots' 20T double bevels at 30 rpm relative to them. Nothing passes through. The arms
do not swing yet: inside each robot the parts hang on free pins (no loops are found), so least
motion keeps them still. Since 24014 got gear data (S03), each robot's centre 24014 meshes with its
two side 24014s (bevel, ratio 1, "Gear mesh on moving axes: approximate").

**Results.** Test pass: no model changes verdict (models without `CONTACT` lines are untouched);
the Catch and Spin copy runs. `KB_STOP_REPORT` (with `--report`) prints the stops, passing pairs,
islands with stops and each moving body's world speed.

**Tests:** `a_free_arm_stopped_by_the_frame_lets_its_planet_turn` (an arm free on a driven shaft
carries a 20T planet on the shaft's 12T; stopped by a frame block, it stands still, the planet
turns 12:20, and reversed it leaves the block); `a_crank_driven_into_the_frame_gives_way` (a crank
fixed on its driven shaft would stall: it passes through, is listed as passing, and stops again
once clear); `kb_collide`: `touch_gives_the_gap_and_the_face_normal`.

**Not covered:** contacts found automatically (see above); a stop's position drift (only
velocities are held, so a curved contact can creep in by up to 0.01 LDU a step before it is
caught); contact on chain-posed parts; the cost on big models (the check is about 7 ms a step on
GBC-Tower-II's moving parts, were they all named).

## As built: vehicles on a floor

Code: `crates/kb_mech/src/floor.rs`, `Mechanism::floor`; plan `sim-engine.md`, SE9. A model whose
overrides say `FLOOR` stands on a flat floor instead of having a fixed frame.

**What stands on it.** `kb_connect::floor` (when `Overrides::floor` is set) gives
`ConnectivityGraph::floor`: the model's wheels and the floor's height. A wheel is a wheel-sized
round part (a part round about a pin or axle hole through its middle, or a tyre with no hole
round about a line its body turns on); of the round parts of one body on one line, those side by
side are each a wheel, and of those inside each other the biggest is (a tyre round its rim).
Each is a disc: axis, radius and half width from the part's box. The floor is at the lowest
point of any wheel's rims, +Y down, whatever the model's `GRAVITY` line says.

**The root joint.** `Mechanism::build` hangs the frame on six coordinates (`floor::stand`): a
world body that stays put, three bodies without parts sliding along X, Y and Z, two turning
about Y and X through the frame's centre, and the frame itself turning about Z there (as a ball
joint's helpers: the solver sees ordinary slides and turns). `Mechanism::ground` is still the
frame, so drives against it, carriers and guides are as on a stand. `Floor::root` lists the six
coordinates; they have no joint drag and no friction, are left out of what a contact counts as a
body's joints (`root_coords`: parts of the model stop each other as on a fixed frame), and are
not reported as falling. Euler angles: a model on its nose or its side (the X turn at 90°) is not
handled.

**Weight.** The frame always has weight (`Mechanism::weighs`), and so what it carries. `kb_sim`
loads the part masses for a floor model, gives the frame its mass (it has none on a stand) and
turns gravity on, down +Y. Without masses the floor does nothing useful: the least-motion solve
would turn the frame against its own wheels.

**Islands.** The root joint's coordinates and those between each wheel and the frame are one
island (`floor_coords`, joined after the linkages are told apart, like contact stops). A free
joint hanging on the frame is still an island of its own, as on a stand: it swings by its own
weight and the frame's tilt, but the frame's speeding up does not throw it back.

**Wheel contacts** (`floor_contacts`, rows in `one_sided`, `Side::Floor`). Each wheel has two
points, the lowest of each rim, found again from the poses at every solve; a wheel lying flat has
none. Per point within 40 LDU of the floor: a one-sided row (the point may go down no faster than
closes its gap in the step; under the floor it comes back up at ten times its depth a second, at
most 20 LDU/s), and with gravity two rows across it, along the wheel's rolling and along its
axle, each held to no speed by up to `TYRE_GRIP` (0.9) of the point's push for a tyre, `RUB` (0.3) for a wheel without one. Unlike a contact
stop's rubbing they act at any sliding speed, so a spinning wheel still pushes and a sliding one
still brakes. A driven wheel's row is its driver's, exact; the grip then moves the frame. A rim
still under the floor after the solve stops nothing (it is not *at a limit*). The pin hold of
contact solves leaves out every coordinate in a floor row: a light wheel still rolls.

**Wheels only.** If a part of the frame's assembly other than a wheel reaches within 0.5 LDU of
the floor where it is built (by its box), the model stays on its stand: `Mechanism::floor` is
`None`, `floor_skids` names the parts, and Problems says *Stays on its stand*. Also with no
wheel on the frame's assembly. Parts that are not joined to the frame stay where they are
built, and the floor stops nothing but wheels: a part that swings down to it later passes
through.

**Tests** (`floor_tests.rs`, six): a cart on two rollers stands where it is built; let go 30 LDU
up it lands and stays; a driven roller rolls it 200 LDU in 2 s and the free one rolls with it
without slipping; on a 10° slope it rolls off along its wheels at the rate its rollers' spin
allows and holds across them; a frame that reaches the floor leaves it on its stand; without the
line nothing changes. Engine, real library: `real_library_cart_stands_on_the_floor_drives_and_steers`
(the example *Cart on the floor*: 125.7 LDU/s on its tyres, steered 36° off and straight again,
never more than 0.2 LDU off the floor) and `real_library_cart_with_a_skid_stays_on_its_stand`.

**Suspension** (2026-11-11). An axle on an arm that a shock holds down is in the root joint's
island with its spring, and the model stands on its springs. Three things in the solve are for
it, all in `solve.rs`:

- *The floor's push meets the springs.* The weight solve takes springs implicitly
  (`spring_motion`: M + dt·(c + dt·k)·SᵀS on the left). `one_sided` pushed back through M alone,
  so the two disagreed about how the island answers a push, and the rest position was wrong by
  the ratio dt²·k / m, which is of order one for a shock under a light model (500 N/m at 240 Hz
  on 7 g: 1.2). With a floor or a resting contact in the island, `one_sided`'s metric now has
  the same spring term. Elsewhere it is as before: a stop holds a sprung part where it is, so
  its rest position does not come from this balance.
- *Pins against the floor.* The hold that keeps a pin with the part it sits in against a
  contact's push (its metric entry raised to the island's largest) was skipped for any
  coordinate named in a fixed row or a floor row, and without stops altogether. On a floor every
  pin of a suspension is in the shock's loop or under a wheel. There the hold now applies to a
  pin under its children whatever names it (they turn in its place), and to a light pin unless
  a limit, string, cam or wheel names it or a fixed row has a coefficient over `PIN_NAMED`
  (1e-6) on it.
- *A pin under a joint that slips.* In the weight solve's friction rounds a pin whose parts all
  turn on it stays held once one of them slips (it then has only that joint's rubbing to take,
  less than its own). It was held in the round its part gave and released in the next, where its
  hold's creep (that rubbing's share of `STICK_SPEED`) is a hair over the limit for a model in
  free fall between the floor's pushes; the arm's pivot pin then spun at 0.3–0.6 rad/s while the
  car stood. This one is not limited to floors.

Tests: `floor_tests::a_sprung_axle_carries_its_share_of_the_model` (a roller on an arm under a
spring: 0.99 LDU short of rest as its balance says; 2.47 before) and, real library,
`real_library_sprung_car_stands_on_its_springs_and_drives` (the example *Sprung car on the
floor*: two 6.5L shocks built 2.3 LDU short push it 3.7 LDU up, it sways and settles within half
a second, each arm's balance about its pivot holds within 6 %, it drives at its tyres' rim speed,
rocks as it starts and stops, and no pin turns in its hole).

**Not covered:** Real motors on a floor model, a wheel leaving the floor over an edge
(there is none), rolling resistance (a free model coasts until its axles' rubbing stops it),
tyres as anything but hard discs, contacts between the model and parts that stay put, treads and
walkers.

## As built: resting groups

Code: `crates/kb_mech/src/rest.rs`, `Mechanism::rest`; plan `sim-engine.md`, SE10. A loose group
(a tree of bodies that does not reach the frame) one of whose parts the overrides name in `REST`
rests on what is under it instead of staying where it is built.

**The groups.** `kb_connect::build_with` gives `ConnectivityGraph::rest` when `Overrides::rest`
is not empty: the marked parts, and the model's discs (`gears::discs`, the floor's wheels: wheel
sized round parts, side by side each one, inside each other the biggest; `Wheel::tyre` says
which are rubber). `rest::build` hangs each marked part's tree root on a free root joint of six
coordinates under a world body of its own (`floor::free_root`, the floor's joint), once per
tree. A group with joints has the marked part's body as its root and is no frame of its own
(`Mechanism::frames`). A marked part in the frame's tree is listed in `Rest::held` and does
nothing. `Mechanism::floor_root` is true of these coordinates too: no drag, no friction, not a
joint to contacts, not reported as falling.

**Weight.** A group's root always has weight (`Mechanism::weighs`), and so what it carries.
`kb_sim` loads the part masses when the model has a `REST` line and turns gravity on, down +Y,
when a group rests.

**Pairs.** A disc and a box can rest on each other (`RestPair`) when they are in different
trees, one of them resting: per disc, the bodies with a part's box within 30 LDU of the disc
where it is built, and then every box of such a body (a roller going round under a ring made of
quarters meets them all). A box is the part's bounds in its own axes.

**Contacts** (`rest_points`, `rest_contacts`; rows in `one_sided` as `Side::Floor`, with the
floor's). Per pair and solve, from the poses: for each face of the box the disc's centre is
outside of, unless the disc's axis is within 20° of the face's normal (lying flat), the point of
each rim nearest the face; it counts while over the face (1 LDU past its edges), no more than
20 LDU off it and less than a radius into it. Points of one disc on one body that coincide (the
boxes of one body overlapping) are taken once. Per point: a one-sided row on the relative speed
of the two bodies there along the face's normal (the gap closes in the step at most; a rim in
the face comes out at ten times its depth a second, at most 20 LDU/s), and with gravity two rows
across, along the rolling and along the axis, each held by up to 0.9 (a tyre) or 0.3 (`RUB`) of
the point's push, at any sliding speed. A roller between a fixed face and a moving one so rolls
at half the moving one's speed.

**Islands.** Each group's root coordinates, and for each pair the coordinates on both bodies'
ways to their roots, are joined into one island (`rest_coords`), after the linkages are told
apart. A free joint under a group's root is a linkage of its own, as on a floor.

**Wandering.** After each step a group whose root's centre is more than 200 LDU from where it
was built, or whose upright is tipped more than 60°, is stopped (`RestGroup::stopped`): its root
coordinates get exact rows of no speed until `Mechanism::reset`. Problems: *Left what it rests
on* (`Model::problems_stale` sees the count change), *Set to rest, but joined to the frame*, and
the *Loose* note names the menu entry.

**App.** Selection pane, **More**: *Rest on what is under it* on a part whose tree is not the
frame's, *Stop resting* on a part of a resting group (removes the group's lines).

**Not covered:** flat on flat, a disc lying flat, a disc on a round part, true face shapes (a
box covers holes and round ends), anything that keeps a group in place but friction, dragging a
resting group by hand (not tried), Real motors with a resting group (not tried). At rest the
issue's turntable creeps about 0.005° a second (the contact solve stops at its tolerance).
Cost: its 32 contact points take 0.7 ms a step.

## As built: slides stop at the next part

Code: `slide_travel` in `crates/kb_mech/src/limits.rs`, a second rule beside engagement (*As
built (P4S part 2, T3)*). A part sliding along a line stops where it meets the next part on it.

**Parts on one line.** S04 contacts along the slide are grouped by the connector they share: the
holes on one axle (a male), and the axles in one hole (a female). Each connector's extent along
the slide comes from the contact ranges. In each group, every connector of the sliding body is
paired with every connector of a body *held* along the line: the other side of the slide itself,
or a body turning in it about a parallel axis without sliding (an axle in a beam's hole). A pair
may overlap no more than in the model's pose plus `PLAY` (2 LDU), so:
- an axle stops at the end of the next axle in the same hole;
- a bush, gear or beam on a sliding axle stops at the beam the axle runs through;
- a sleeve or cross block on an axle stops at a bush or liftarm beside it.

The play covers real parts' axial play and models drawn 1–2 LDU off. In JK Brickworks' Robot
Dreams a 44809 on a crank of radius 20 runs between liftarms 40 apart, but is placed 1.24 LDU off
centre. Without play, 10 test-pass models went from running to blocked: their loops ask for a
little slide from parts sandwiched at rest (travel `±0.0`).

**Sources per end.** `Limit::source` is now `(lo, hi)`: each end says what sets it. `Blocked` is
the new source, and "Stopped at a limit" says "cannot slide further: it meets the next part on its
axle".

**Results.** Of 3049 slide limits in the 338 test-pass models, 2929 (in 176 models) have at least
one end set by the next part, 3241 ends within 3 LDU. Test pass vs a fresh baseline: 0 regressed;
no model's turning, jammed, bound or at-limit count changes. `KB_LIMIT_REPORT` (with
`--report`) lists every limit with its sources and value.

**What it did not fix.** The two models that motivated it had no axle sliding into another:
TwinLifters' pass is a missed 44809 joint (see *contact stops*), and BasketBall_shooter V0.6 with
all its 250 axles, pins and bushes named in `CONTACT` lines stops and passes nothing.

**Tests:** `a_bush_on_the_axle_stops_the_sleeve` (a crank drives a sleeve along an axle into a
bush; it stops there); `an_axle_stops_at_the_end_of_the_next_axle_in_its_hole` (the sliding axle
and a stub turning in the same round hole). `scotch_yoke_follows_the_crank_pin_across_its_channel`
moved the frame's holes 20 LDU down: the yoke's lower beam met them at the bottom of its stroke.

**Not covered:** bodies that are not held along the line (a third body that slides, or one moved
by a perpendicular joint); parts on the line that touch without a shared connector (a gear's face
against a beam the axle does not pass through).

## 9. API

```rust
pub fn build(graph: &ConnectivityGraph, intent: &MechIntent, store: &PartDataStore, mesh: &MeshStore) -> (Mechanism, Vec<Diagnostic>);
impl Mechanism {
    pub fn analyze(&self, q: &State) -> DofReport;                    // dof, free sets, jams, redundancies
    pub fn kin_step(&self, s: &mut State, drivers: &DriverInputs, dt: f64) -> StepReport;
    pub fn pose_to(&self, s: &mut State, target: DragTarget) -> Result<(), PoseError>; // editor "drag crank"
    pub fn body_poses(&self, s: &State, out: &mut [Pose]);
    pub fn telemetry(&self, s: &State) -> MechTelemetry;               // rpm per cluster, ratios from driver
}
pub struct State { pub t: f64, pub q: Vec<f64>, pub qd: Vec<f64> }   // + quaternion storage for spherical joints
```

## Performance budget (per 240 Hz step, 1 thread per island)

| Mechanism | Budget |
|---|---|
| Tree + 200 gear couplings (a typical GBC module) | < 30 µs |
| 20k-part GBC loop: ~1500 bodies, 1000 couplings, 30 closures | < 1.2 ms total over all islands (parallel) |
| A linkage island with 10 closures | < 100 µs |

## Tests

- Analytic checks: gear trains (ratio products), a differential with one side held (the other side
  turns 2×), planetary sets (Willis), a turntable-mounted gearbox, chain ratios.
- Linkages vs closed-form solutions: crank-slider, 4-bar (Freudenstein), U-joint output angle
  `tan θ₂ = tan θ₁ / cos β`.
- Jam detection: a loop of 3 gears in a triangle (odd cycle with external meshes jams), and a
  mismatched ratio loop.
- Determinism: same input gives bitwise-same `q` after 10k steps.
- Long-run drift: 1 hour of simulated time at 240 Hz, and the gear phase error stays below 1e-9 rad.
