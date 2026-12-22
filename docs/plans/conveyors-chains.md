# Plan: chains, treads, belts and conveyors

Status: **approved 2026-10-25 with decisions A–E as recommended; C0–C3 built** (data,
detection, couplings, moving links). The prototype of §2 has been replaced by `cargo xtask conveyors`, which writes
`docs/conveyors.md` from the real detection. Specs: S09 (flex parts), S04 §6
(chain/belt couplings), S05 (coupling rows), S03 (sprocket and pulley features), S13 (`!KINEBRICK`
lines). Decisions are in §5.

**C3 as built** (`kb_mech/src/chain.rs`):
- **One `ChainDrive` per closed loop** with a wheel. The chain coordinate comes from the first
  wheel's joint coordinate when it turns on its own axis, which is exact at any step size;
  otherwise from its turn, unwrapped step by step.
- **Link bodies leave the tree's control.** A link body that is a free root of the body tree
  (not joined to anything else) gets its pose from the drive, together with whatever is rigid
  with it. Bodies below it in the tree are re-posed after.
- **Even spacing** `L / n`, with each link's rest position from a circular mean of the
  projections.
- **Fading rest offsets** (translation lerp, rotation slerp; a mirrored link drops its offset
  at once). `Mechanism::reset` returns the chains to rest.
- **`ChainPath`** (`kb_connect`) is the path: tangent lines and arcs, with arcs parametrised at
  `N p / 2π` so pins one link apart are one pitch apart on arcs too. It has `point` and
  `project`. Its plane passes through the pins' centroid.
- **Tests:**
  - one link of travel per 2 teeth of a 16T, every link ending on its neighbour's rest pose,
    and home again after a full loop;
  - sloppy links exactly as modelled at rest, then all in the path plane after 1.5 pitches, and
    modelled again after *Reset*;
  - a chain with 2 extra links spread evenly.
- **Bench:** `docs/conveyors.md` runs the motors for 1 s and measures the largest gap between
  neighbouring links' pins. TRON-Steppers' Entry and Exit treads run at 8.10 links/s with gaps
  ≤ 1.04 LDU, which is their 26 LDU of slack spread over 25 links. A headless screenshot with
  `--isolate moving` shows the tread travelling round both sprockets.
- **Found in testing (fixed):**
  - The *Loose parts* problem offered chain links as loose. Its fix glued them to the sprockets,
    so half chains turned like wheels. Chain-driven bodies are no longer loose (in the app's
    problems and in `cargo xtask floating`).
  - TRON's tread links carry minifig telescopes (64644) plugged in by their stud. Connectivity
    had no "stud in a pin hole" rule, so the telescopes stayed behind. New rule
    (`matching::stud_in_hole_contacts`): a stud whose middle is on a round pin hole's axis,
    inside it, turns in it with friction. The telescopes are now children of their links and
    ride along.
- **Not yet:**
  - The other 11 bench loops have no motor reaching them (a gap upstream, listed as "not
    driven", "locked" or "driven, but 5 free motions left").

**C2 as built:**
- `MeshKind::Chain(conveyor)` couplings (`conveyors::chain_meshes`): from the first wheel of
  each closed loop to every other wheel with a part, `ω_b = σ_a σ_b (N_a / N_b) ω_a` about the
  wheels' axes. Ganged loops are coupled first wheel to first wheel, with the sign of their
  normals.
- An unknown wheel only takes a part with an axle-shaped connector (an axle or axle hole), so it
  never couples the chain to the frame.
- The inspector lists chain couplings as information, with no on/off. Chain overrides come
  with C5.
- **Tests:**
  - 8T → 24T gives 1/3, same way;
  - an outside 16T tensioner turns backwards at 12:8;
  - two loops ganged by a bar run at one speed.
- **Bench:** `docs/conveyors.md` has a *Speed* column.

**C1 as built** (`kb_connect/src/conveyors.rs`; `ConnectivityGraph::conveyors`):
- **Link data travels with the part.** The store loads `flex.ron`, and `ResolvedPart::link`
  (`LinkR`: family, pitch, pins, gear rule) carries it, so connectivity stays name-free.
- **Pin graph** on a spatial hash: tolerance `max(3, 0.15 pitch)`, axes within 2°. Closed loops,
  open runs (each end with its distance to the nearest free pin of another run) and branches.
  A lone link is dropped.
- **Plane and orientation**, plus an out-of-plane check.
- **Bends** are matched to a wheel feature of the family in two ways:
  - the bent pins lie on the feature's pin circle (within `max(3, 0.15 pitch)`), which shallow
    tensioner bends need;
  - else the fitted centre lies within `max(4, pitch/2)` of the feature, which sloppy models
    need.

  Otherwise a bend gets an unknown wheel: the part on the axis nearest the plane, N fitted. A
  part-less bend under 20° is a kink and is ignored.
- **Wheels on straight runs** count when their pin circle is within 1.5 LDU of a run. Their side
  comes from the winding number.
- **Attachments, ganging and locked hinges** come from the links' clusters.
- **Length residual:** links × pitch minus the path round the wheels (tangents between pin
  circles, arcs at `N p / 2π`). Over half a pitch is a problem.
- **Speed:** only parts whose world box meets a loop's box are indexed, so detection takes
  about 1.7 ms of a graph build on GBC-Tower-II and TRON-Steppers.
- **Tests:** 10 synthetic loops sampled from an ideal path:
  - 16T + 24T;
  - reversed links and a 2.5 LDU gap;
  - an open run;
  - a branch;
  - an outside tensioner;
  - an engaged idler and a clear guide;
  - an unknown wheel and too few wheels;
  - a kink;
  - ganging with a locked hinge;
  - no links.

  Golden: `chain_16_24.ldr` and `tread_57520.ldr`.
- **Bench** (`docs/conveyors.md`): 13 closed loops with 640 links, as the prototype found.
  - **GBC-Tower-II M01 loop 0:** the middle 16T sits between the two runs, 21 LDU from each,
    and turns consistently with both, so it is found as an engaged wheel on a run. The
    prototype's "3.6 LDU clear" came from a mean radius. The chain is **one link short** of its
    wheels (−16 LDU; the model hides that with a 0.17 LDU gap at each link).
  - **TRON-Steppers:** the 57519 loops have +24 LDU of slack (their 11-sided wraps) and the
    57520 loops +26.
  - **M05's middle tread** gets unknown wheels on its 3713 bushes (N ≈ 11).

**C0 as built:**
- `data/flex.ron` with the `kb_partdata::flex` module: families `technic_chain` (3711, 3873)
  and `tread_5w` (57518, 57518c01, 88323, 88323c01…c06), with `gear_teeth_per_link: 2` for
  chain on gears.
- `FlexFamily::links_per_rev` and `pin_circle_radius`.
- `flex::check`: pins one pitch apart and across the axis, no repeated parts, sprocket families
  known. `flex::check_geometry`: every pin lies on a cylinder primitive in the link's LDraw
  file. Both run in `cargo xtask validate-data`.
- `Sprocket` and `Pulley` features, with data for:
  - 57519: 10 links per rev, so decision E is settled from the teeth;
  - 57520: 6 links per rev;
  - 3736, 4185a and 32123a: groove radii.
- Tests: the catalogue agrees with the part data; bad pins, repeats and unknown families are
  reported; the gear and sprocket rule; cylinder names.
- Bench: TRON-Steppers' Entry and Exit sprockets now turn at the same 8.48 rad/s through the
  chain.

## 0. The problem

Gears mesh by themselves today. Chains, treads and belts don't: their links are loose parts that
stay where they were modelled, the sprockets at the two ends are not coupled, and paddle and cup
conveyors don't lift balls. GBC modules use them a lot (chain lifts, paddle elevators, tread
conveyors). The goal: **every chain or tread loop placed in a model is found and runs with no
setup**. That means:

- the loop is recognised from the placed links;
- the wheels it wraps are found (sprockets, gears, pulleys, idlers, tensioners);
- whatever drives one wheel drives them all, at the right ratio and direction;
- the links travel round the path, and the parts attached to them (paddles, cups, beams) go with
  them and push balls.

When the guess is wrong, the user fixes it the way joints are fixed (`joint-editor.md`): a
suggested fix with *Apply*, or one choice in the inspector, saved as a `!KINEBRICK` line.

## 1. What exists today

**Specified, not built.** S09 describes a `kb_flex` crate: authored paths of control points
(`!KINEBRICK FLEX BEGIN/POINT/END`), wrap circles from sprocket and pulley features, generated link
geometry, kinematic-taut chains, XPBD bands and strings. S04 lists `Coupling::Chain` and
`Coupling::Belt`. S05 §4 gives the chain row `T_i θ_i = T_j θ_j` and the chain coordinate
`s = r θ`. S03 lists `Sprocket` and `Pulley` features. None of this is in the code: there is no
`kb_flex` crate, no `data/flex.ron`, no sprocket or pulley feature, no chain coupling. S09 also
assumes the app *authors* the path. The models we have instead contain **placed links** (from
Studio or LDCad), with no path metadata (no `PATH_*`, LSynth or Studio flex metas in the bench
models). So detection from placed links comes first, and authoring comes later.

**Built, and usable as they are:**

| Piece | Where | Use here |
|---|---|---|
| Gear features (teeth, pitch radius, axis, face width) | `kb_partdata`, `data/parts/*.ron` | Technic gears are the usual chain wheels (8/16/24/40 T) |
| Gear mesh detection and `GearMesh` list | `kb_connect/src/gears.rs` | Model for a new `conveyors.rs` pass |
| `RATIO` override (`MeshKind::Ratio`): `ω_b = ratio · ω_a` about two given axes, with carriers | `kb_connect` overrides, `kb_mech` couplings | The coupling a loop needs between its wheels. The prototype drives TRON-Steppers' tread loops with it |
| `Roller` feature and channels (scotch yokes) | `kb_connect/src/channels.rs` | Example of a feature-driven, non-gear relation |
| Rigid clusters → bodies; `Mechanism::poses[body]` | `kb_connect`, `kb_mech` | **Each link (with what is pinned to it) is already a body of its own.** Renderer, ball physics (one kinematic Rapier body per mechanism body), interference and export all read `poses[body]`. Posing link bodies along the path reaches all of them with no change downstream |
| Suggested fixes, *Apply all suggested*, override lines with `ID`s | `kb_app::problems`, `kb_app::overrides`, `kb_mesh::edit` | Where chain fixes plug in |

**Part data today:**
- **3711** (chain link) and **3873** (chain tread 2.5 wide) have **no connector data**: every link
  is a loose part (`docs/floating-parts.md`).
- **57518** (tread 5 wide) has connectors (its pin holes). The beams pinned across it join links
  into rigid clusters.
- **57519** and **57520** (tread sprockets) have axle holes but no feature. Nothing says they are
  sprockets.
- Pulleys (**3736**, **4185a**) have holes only.

## 2. What the bench models contain (prototype)

This section records the throwaway prototype (`cargo xtask chains`, since replaced by
`cargo xtask conveyors`; see C1 above) of the detection in §3.2. It finds the loops, fits the bends, finds the wheels and couples them with
`RATIO` overrides. Then it runs the motors with and without those couplings. Results:

| Model | Loop | Links | Wheels found (links per rev) | Notes |
|---|---|---|---|---|
| GBC-Tower-II | M01 | 56 × 3711 + 14 × 3873 | 2 × 16T gear (8) | Mixed links: the 3873 are ball carriers in the chain. A 16T gear sits between the runs 3.6 LDU clear (a guide, not engaged) |
| GBC-Tower-II | M01 | 43 × 3711 | 16T (8), 24T (12) | Second chain in the same module |
| GBC-Tower-II | M08 | 33 × 3711 | 24T (12), 16T (8) | |
| GBC-Tower-II | M05 | 3 × 38 × 57518 | 57519 on the two outer loops; **bushes only** on the middle loop | 19 × 32278 beams pinned across all three treads: one ganged paddle conveyor |
| GBC-Tower-II | M09 | 50 × 57518 | 2 × 57520 (≈6) | 10 × 32316 beams as paddles |
| TRON-Steppers | Level-1…4 | 70 × 57518 each | 2 × 57519 (≈11) | No attachments; the wheels' axles aren't driven yet (an upstream mechanism gap) |
| TRON-Steppers | Entry, Exit | 25 × 57518 | 2 × 57520 (≈6) | **Runs:** one sprocket is motor-driven at 8.48 rad/s. Without the chain the other stands still; with it, it turns at 7.69 rad/s, both at 8.82 links/s |

All 640 links in the two models fall into 13 closed loops; nothing is left over. The other four
bench models have no links, and the prototype finds no loops in them.

- **Measured pitches:** 3711/3873 16 LDU, 57518 30 LDU. The hinge pins of 57518 sit at z = 0 and
  z = −30 in its frame, solved from neighbouring links turned on a sprocket.
- **Model slop:** pin gaps up to 2 LDU. TRON's tread bends are off-centre from their sprocket
  axes by 9–10 LDU. Matching must be tolerant (§3.2).
- **Speed:** 0.3–0.7 ms for the loops and 1.4–3.7 ms for the wheels, on 30k and 46k parts.
- **Driven vs not:** of the 13 loops, only TRON's two Entry/Exit loops have a motor reaching a
  wheel today. The other loops sit on islands with no driver, or on a locked one: their axles
  aren't connected to a motor in the graph, which is a gap in today's mechanism, not in the chain
  code. Once the chain couplings are in, those islands show up in the problem list as
  "conveyor turns nothing", which is the cue to fix them.

The prototype's full output is in the sessions' shared notes folder
(`conveyors-chains-prototype-output.txt`).

## 3. Design

### 3.1 Data

**`data/flex.ron`: link families.** Each family has:
- its link parts;
- per part, the two pin points and the pin axis in the part's frame;
- the pitch;
- whether spur gears are its wheels (`gear_teeth_per_link`); sprockets name their family
  themselves.

```ron
(id: "technic_chain", kind: Chain, pitch: 16, gear_teeth_per_link: Some(2),
 links: [(part: "3711", rear: (0,0,0), front: (0,0,16), axis: (1,0,0)),
         (part: "3873", rear: (0,0,0), front: (0,0,16), axis: (1,0,0))]),
(id: "tread_5w", kind: Tread, pitch: 30,
 links: [(part: "57518", rear: (0,0,0), front: (0,0,-30), axis: (1,0,0)), /* 57518c01, 88323, 88323c01..c06 */]),
```

- Attachment holes stay ordinary connectors in `data/parts` (57518 has them already). A beam
  pinned to a link then joins the link's cluster by today's rules.
- `cargo xtask validate-data` checks each family's pins against the LDraw geometry: every pin
  must lie on the axis of a cylinder primitive along the pin axis.

**Wheel features in `kb_partdata`** (S03's `Sprocket`/`Pulley`, made concrete):

```rust
Sprocket { id, family, links_per_rev: u32, center, axis, width }   // engagement circle in the part frame
Pulley   { id, groove_radius: f64, center, axis, width }           // belts, bands, strings
```

- **Technic gears need no new data.** Every spur or double-bevel gear feature also engages
  `technic_chain`, at `links_per_rev = teeth / 2` (16 LDU ≈ two 7.85 LDU teeth). The rule lives in
  the family's `gear_teeth_per_link`, not in 20 gear files.
- **Engagement radius** is derived, not stored: the pin circle `R = p / (2 sin(π/N))`. That gives
  20.9 LDU for 16T and 30.9 LDU for 24T with chain, and 30.0 LDU for 57520 (N = 6). The modelled
  pins agree within the slop.

### 3.2 Finding a loop (`kb_connect/src/conveyors.rs`, after gear meshes)

1. **Link pins in world space.** Every instance of a family part gives two pin points and a pin
   axis.
2. **Pin graph.** Pins of the same family within a tolerance merge into one node, using a spatial
   hash with cells of one pitch. The tolerance is `max(3, 0.15 · pitch)` LDU (models have 2 LDU of
   slop). The pin axes must be parallel within 2°. Each link is an edge between its two nodes. A
   link placed reversed works the same, since the graph is undirected.
3. **Components.**
   - Every node of degree 2: a **closed loop**, ordered by walking it.
   - Free ends: an **open run**. It is reported, with the gap at each end ("links 2.4 LDU apart:
     join?").
   - A node of degree 3 or more: **branched**. It is reported, and the loop isn't driven.
4. **Plane.** The normal is the pin axis, oriented so the loop runs anticlockwise about it. A loop
   more than 2° out of plane is flagged (S09 §2).
5. **Bends.** A bend is a run of pins that turn the same way by more than 3°. Each bend gets a
   circle fit in the plane, which gives its centre, radius and wrap angle. The turn sign gives the
   **side**: wrapped from inside the loop (a normal sprocket) or from **outside** (a tensioner or
   reverse bend, which turns the other way).
6. **Wheel on each bend.** Look for a wheel feature of an engaged family whose axis is parallel
   to the normal and passes within `max(4, pitch / 2)` LDU of the fitted centre, near the plane:
   a gear for chain, a `Sprocket`, or a `Pulley`. The wheel's own axis and engagement radius then
   replace the fit. If no wheel feature is there, take a part with an axle or hole on that axis
   (the prototype found these in M05's middle tread: bushes on an axle). It becomes an **unknown
   wheel**, with N taken from the fitted radius and a note that the part data is missing.
7. **Wheels on straight runs.** Idlers and guides often touch a straight run without bending it.
   A wheel feature counts as engaged when, in the plane, its engagement circle lies within
   1.5 LDU of a run's pin line. Its side is the side of the run it sits on. A wheel further off
   is a guide, as in M01 (3.6 LDU), and is not engaged.
8. **Attachments and ganging.**
   - The clusters of a loop's link bodies hold its attachments (beams, cups, paddles).
   - A cluster that holds links of **several loops** gangs them. The M05 beams across three treads
     do this: the loops share one chain coordinate. They must have the same pitch and link count
     (checked).
   - A cluster that holds **two links of one loop** would lock the hinge between them. It is
     flagged: "attachment X locks the chain at link k".
9. **Checks.**
   - **Path length** round the wheels: the tangent-and-arc length at the engagement radii,
     divided by the pitch, against the link count. A residual over 10% of the pitch gives "chain
     too tight/loose by X LDU" (S09 §2).
   - **Wrap:** a loop with fewer than two engaged wheels doesn't run.

Output: `ConnectivityGraph::conveyors: Vec<Conveyor>`. Each one has:
- its family, its links in order (part ids), and its ganged loops;
- per wheel: part, feature, axis line, N, side, wrap angle, and whether it was found by a bend or
  on a run;
- its attachments and diagnostics.

**Belts.** Rubber belts are one part, not links:
- **Round rings** 85543, 85545 and 85546, placed unstretched near the pulleys. These are
  sometimes only a hint, since LDraw rings don't stretch.
- **Formed variants** (`85543-f4`: "Formed for 2 Technic Bushes", …) and one-piece formed treads
  (`71372-f*`, 498, 486).
- **Generated band segments** from LDCad, LSynth or Studio.

Detection samples the part's baked mesh: a `Pulley` (or `Sprocket`) feature in the band's plane
is wrapped when band vertices lie on its groove circle. The arc they cover gives the side and
wrap. A ring that wraps nothing but lies in a pulley's plane is offered as a suggested belt
(§3.5). No bench model has a belt, so the tests need hand-built models (§4).

### 3.3 Driver and speed ratio

No explicit driver is picked. Each loop adds **coupling rows between its wheel bodies**, like
gear meshes: a `Coupling` with `MeshKind::Chain(conveyor)`, from the first wheel to each other
one. Whatever drives any wheel (a motor through gears, a crank, the user's drag) drives the
whole loop, and through it every gear train on the other wheels.

- **Ratio:** `ω_i = (σ_0 N_0 / σ_i N_i) · ω_0`, about each wheel's axis oriented along the loop
  normal. `σ` is +1 for inside wraps and −1 for outside ones. Chains and treads use N from the
  teeth. Belts use the groove radius instead of N.
- **Carriers** work as they already do for gears. A tensioner on a sprung arm has a moving axis;
  the row is then approximate (`carrier_exact = false`), just as gears on two arms are today.
- **Chain speed** `v = ω_0 N_0 p / 2π` (LDU/s), constant: polygonal (chordal) speed ripple isn't
  modelled.
- **Reporting:** the loop's driver, for the inspector and problems, is the wheel whose body is
  nearest a driver on the island (the motor output). A loop on an undriven island is the problem
  "conveyor turns nothing", listing its wheels.
- **Belts slip** in S09's dynamic model. Here they are kinematic and never slip, as S09 already
  plans for steady running.

### 3.4 Moving the links

- **Chain coordinate:** `s = σ_0 · q_0 · N_0 p / 2π` from the first wheel's joint coordinate,
  relative to its carrier, and shared by ganged loops.
- **Link bodies leave the spanning tree.** They are marked *flex-driven*, so they get no joint
  coordinate. `Mechanism::update_poses` sets their poses after the tree. Their attachments are in
  the same clusters, so they follow with no extra code.
- **Path.** Tangent lines and arcs round the wheels' engagement circles, at the wheels' actual
  axes. S09 §2's construction, with each wheel's side choosing the tangent. Unknown wheels use
  their fitted circle.
- **Even spacing.** Links are spaced evenly along the path: link k sits at
  `s_k = s_0 + k L / n`, where `L` is the path length and `n` the link count. They are not
  spaced at the pitch. This absorbs a chain that doesn't fit its wheels exactly. The bench
  models are off by 24 LDU (TRON-Steppers' 57519 loops) and −16 LDU (GBC-Tower-II M01) over 70
  links, about 0.3 LDU a link, which can't be seen. `s_0` comes from projecting the modelled
  links onto the path (their mean offset).
- **Fading rest offsets.** At rest each link keeps its modelled pose, as an offset `δ_k` from
  its ideal pose at `s_k`, so at `s = 0` the model looks exactly as built. The offset **fades
  out over the first pitch of travel**, `δ_k(s) = δ_k · max(0, 1 − |s| / p)` (interpolating
  position and rotation). From then on every link is on the ideal path. Carrying the offset all
  the way round would be wrong for sloppy models: a TRON link modelled 5 LDU outside its
  sprocket would stick out along the straight runs. *Reset* returns `s` to 0 and the offsets
  with it. At any `s` the ideal pose is:
  - rear pin at `path(s_k + s)`;
  - front pin where the circle of radius `L / n` about the rear pin crosses the path ahead;
  - the pin axis along the loop normal.

  Animation needs no change to the file. Rewriting the links to fit is the optional suggested
  fix *Re-seat links* (§3.5).
- **Cost:** about 0.2 µs per link (S09's budget: 200 links in under 10 µs). Tower-II's 310 links
  are negligible.
- **Fallback** with no usable wheels (open runs, or a loop the user marks as moving with no
  wheels): interpolate along the modelled pin polyline. This is exact at whole-link shifts.
- **Balls.** Physics already takes every moving body as a kinematic Rapier body from
  `poses[body]`, so paddles and cups lift balls with no change. Ball load back on the motor (S09
  §3.1, tension → wheel torque) waits for the dynamics phase (S06).

### 3.5 Fixing a wrong guess (overrides and suggested fixes)

A loop is named by **any one of its links**, using the existing `ID` lines. Wheels are named by
their parts. The new `!KINEBRICK CHAIN` lines are written with the other override lines (S13 §3):

```
0 !KINEBRICK CHAIN p12 off                      the loop through link p12 is static (a decorative tread)
0 !KINEBRICK CHAIN p12 wheel=p40 side=out       add (or force) a wheel; side=in|out
0 !KINEBRICK CHAIN p12 nowheel=p41              drop a wheel the detection added (a guide that doesn't engage)
0 !KINEBRICK CHAIN p12 wheel=p40 links=11       set links per revolution for a wheel with no data
0 !KINEBRICK CHAIN p12 join                     close an open run across its gaps
0 !KINEBRICK CHAIN p12 gang=p77 | nogang        share one coordinate with the loop through p77, or don't
0 !KINEBRICK BELT p5 p6 [p9] [sides=in,in,out]  a belt the geometry can't show; ratio from the pulleys' grooves
```

`RATIO` stays for anything else.

Suggested fixes (the `joint-editor.md` §2.5 pattern, each with *Apply*):

| Clue | Proposed fix |
|---|---|
| Open run, ends within 1.5 × tolerance | `join` |
| Bend with only an unknown wheel | Accept the measured N (`wheel= links=`) |
| Wheel feature 1.5–4 LDU off a run | Engage it (`wheel=`), or leave it as a guide |
| Loop on an undriven island, a motor output or driven axle within reach of a wheel's axis | Today's "connect the output to that axle" fix |
| Ring belt lying in a pulley plane, wrapping nothing | `BELT` over the pulleys it lies across |
| The links don't fit the wheels (the length residual is over half a pitch), or are far off the path (over 3 LDU) | **Re-seat links** (below) |

**Re-seat links.** Rebuilds a loop's link lines on the ideal path, so the file itself is tidy
for other tools (Studio, LDCad, rendering) and the link count fits the wheels.
- **Link count:** the count that best fits the path, `round(L / p)`. The fix says how many
  links it adds or removes and the fit after: "70 → 69 links, fits within 6 LDU" for TRON's
  57519 loops, "70 → 71 links" for M01.
- **Kept:** each link keeps its part, colour and order along the loop. Added links copy their
  neighbour's part and colour. Removed links are taken where no attachment is pinned. The
  attachments move with their links (the same rigid offset).
- **Never automatic.** It is offered like any suggested fix: *Show* previews the new links as a
  ghost over the old ones, and *Apply* writes them as one change (one *Undo*), saved through
  *Save* or *Save copy* like other edits. The app doesn't rebuild links on load, and animation
  doesn't need it (§3.4).
- Ganged loops are re-seated together, so their cross bars stay square.

**Inspector:**
- Selecting a link selects its loop.
- The *Connections* list (J2) gains a **Chain** row: family, link count, wheels (side, N,
  found/forced) with on/off, and *Static* (`off`).
- The *Joints* overlay draws the path and the engagement circles.

### 3.6 Part data missing

| Part(s) | What | How |
|---|---|---|
| 3711, 3873 | Family `technic_chain` pins | Done in the prototype; verified from the `4-4cylo` pin |
| 57518, 57518c01, 88323, 88323c01…c06 | Family `tread_5w` pins (z = 0, −30) | Hinge solve (prototype); check 88323 has the same pitch |
| 69900, 69910, 53551, 3249 | Other tread and chain links | One model each to measure; not in the bench models |
| 57519, 57520 | `Sprocket` features | **Done (C0).** Teeth counted from the geometry: tips every 36° on 57519 (10) and every 60° on 57520 (6). The pins sit just inside the tooth tips on both (0.94–0.95 of the tip radius at 10 and 6 links). The models' 11-sided wraps on 57519 are placement slop |
| 42529, 32007, 32089 | `Sprocket` features | Not done: which links they take needs a model with them |
| Technic spur gears | Nothing new: the `teeth / 2` rule via `gear_teeth_per_link` | |
| 3736, 4185a, 32123a | `Pulley` groove radius | **Done (C0)** from the geometry: groove bottoms 38, 27.5 and 6.75 LDU |
| Wheel rims with grooves, other pulleys | `Pulley` groove radius | With C6 (belts) |
| 85543, 85545, 85546 (+ `-fN`), 71372-f*, 498, 486 | Belt and formed-tread families (unstretched length, which pulleys) | Later stage (C6) |
| Attachment parts | Nothing: they already join links through ordinary connectors | |

### 3.7 Later (not in this plan's build order)

- S09 **authoring**: a *Chain helper* that picks sprockets and generates links, and `FLEX`
  paths with generated geometry.
- **Dynamic** slack chains (XPBD).
- **Band slip** (capstan friction).
- **Import of LDCad `PATH_*` and LSynth metas.** A model that has them can skip the bend fitting,
  since the circles are given.

## 4. Build order

Each stage leaves the app working, and each stage's tests run in `cargo test`.
- **Golden tests** on real geometry go in `tests/models/conn/` (hand-built models: a 16T–24T
  chain, a tread on 2 × 57520, a tensioner from outside, a ganged pair, a belt on two pulleys).
- **Bench checks** use `cargo xtask conveyors` (`docs/conveyors.md`) and `--apply-suggested --screenshot` on GBC-Tower-II
  and TRON-Steppers. The model files are never edited: scratch copies only.

| Id | Stage | Done when (tests) |
|---|---|---|
| C0 | **Data.** `data/flex.ron` (families, link pins) with loading and validation; `Sprocket` and `Pulley` features for 57519, 57520 and the pulleys; the gear rule (`gear_teeth_per_link`). An `xtask` check of link pins against the LDraw geometry | Validation rejects a family whose pins are not one pitch apart. The pin check passes for 3711, 3873 and 57518. `data-report` lists the new features |
| C1 | **Detection** (`conveyors.rs`): pin graph, loops, runs, branches, plane, bends, wheels (bend and run), sides, attachments, ganging, checks. `ConnectivityGraph::conveyors`. The prototype's logic moves here; the xtask becomes a report (`docs/conveyors.md`, like the floating report) | Unit tests on synthetic links: a loop round two circles, a reversed link, a 2.5 LDU gap (joined), a 5 LDU gap (open run), a branch, an outside tensioner, an idler on a run at 1 LDU (engaged) and at 3.6 LDU (not). Golden: `chain_16_24.ldr` finds 2 wheels with N 8 and 12. Bench: 13 closed loops, 640 links, and the wheels in §2 |
| C2 | **Couplings** in `kb_mech`: `MeshKind::Chain` rows between wheel bodies, signs from sides, belts by groove radius; a "conveyor turns nothing" problem | Unit: 8T→24T by chain gives 3:1 in the same direction (S09 test); an outside wheel turns backwards; a ganged pair runs at one speed. Golden: a motor on one sprocket of `tread_57520.ldr` turns the other at 1:1. Bench: TRON's Entry and Exit loops turn both sprockets at equal links/s, equal rad/s once N comes from the data |
| C3 | **Moving the links**: flex-driven bodies, the path, the chain coordinate, even spacing, fading rest offsets, the polyline fallback | Unit: at `s = 0` every link is exactly where it was modelled; after one pitch of travel every link of a sloppy loop (synthetic 5 LDU offsets) is on the ideal path; on an ideal loop, after `L / n` of travel every link sits on its neighbour's rest pose (within 0.01 LDU); a loop with 24 LDU of slack spaces its links evenly; a full revolution with offsets faded returns the links to their ideal poses. Headless screenshot of TRON Entry mid-travel (by eye). Timing under the S09 budget |
| C4 | **Attachments and balls**: attachments follow their links (no new code expected; verify), a lock-at-hinge diagnostic, a ball run with paddles | Ball test: a ball resting on a paddle of a hand-built tread conveyor rises with it (`kb_physics` test using real poses). Bench: GBC-Tower-II M05 paddles move in a ball run (by eye); the attachment diagnostic on a synthetic beam pinned across two links of one loop |
| C5 | **Overrides and fixes**: `CHAIN` and `BELT` lines (parse, write, `ID`s); suggested fixes in §3.5, with *Re-seat links* (preview, link count, attachments follow); the inspector's *Chain* row; the overlay | Round-trip: lines survive save and reload, byte-identical elsewhere. Unit: each `CHAIN` option changes the conveyor as described. Re-seat: on a scratch copy of TRON-Steppers, a 57519 loop becomes 69 links with a residual under 0.5 pitch, re-detected as one closed loop with no problems, and *Undo* restores the file byte for byte; on M05 the three ganged treads stay ganged and the 32278 bars stay pinned. `--apply-suggested` on a scratch copy of GBC-Tower-II joins nothing wrongly and lists the M05 middle loop's unknown wheels |
| C6 | **Belts**: ring, formed and generated parts by mesh sampling; the ring "suggested belt" | Golden: `belt_2_pulleys.ldr` with a formed `85543-f4` couples the two pulleys at the groove ratio; a loose ring gives the suggestion, not a coupling |
| C7 | **Specs and docs**: S09 (detection from placed links as the primary path; authoring later), S04 §6 (*As built*), S13 (`CHAIN`, `BELT`), roadmap | Docs only |

**Order of value:**
- C0–C2 make every bench chain *couple*: the drive goes through it.
- C3 makes the links *visibly move*.
- C4 makes conveyors *lift balls*.
- C5 makes wrong guesses fixable.

C1 needs no C0 data for 3711, 3873 and 57518: the prototype's table can go in first, behind the
same struct.

## 5. Decisions for the author

- **A. Loops from placed links first, S09 authoring later.** The models contain placed links and
  no path data, and "no setup" means reading what is there. *Recommended.* S09 gets amended in
  C7.
- **B. Keep the modelled link poses at rest**, against snapping links onto the ideal path at
  load. *Approved:* keep. **Revised 2026-10-25 (approved):**
  - the offsets fade out over the first pitch of travel, rather than being carried round the
    loop;
  - links are spaced evenly along the path, so a chain that doesn't fit still runs;
  - rewriting the links to fit is the optional fix *Re-seat links*, never automatic.
- **C. Unknown wheels.** A bend whose only part on the axis has no wheel data (M05's middle loop):
  - *Couple it* with N from the fit, plus a note. It runs, but the note is easy to miss.
  - *Leave it uncoupled* with a suggested fix. That is safer, but the loop doesn't run until
    *Apply*.

  *Recommended:* couple it, since an idler on bushes has no effect on the ratio of the driven
  wheels anyway.
- **D. Line syntax.** One `CHAIN` command with options, named by any link of the loop, against
  separate commands per option. *Recommended:* one command, like `JOINT`'s `kind=`.
- **E. 57519's links per revolution.** Settled in C0 from the geometry: **10** (the tooth
  count).
