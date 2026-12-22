# Plan: sliding gears (meshes that come and go as a gear slides)

Status: tasks 1–3 **built** 2026-12-17 (`kb_mech/src/sliding.rs`); tasks 4–7 open. Builds on [driving rings](driving-rings.md) and
[swing gears](swing-gears.md), which already switch a mesh row on and off while running. Spec:
[S05](../specs/S05-mechanism-solver.md) §4 and §7 (a section *As built: sliding gears* is added
with this plan).

## 0. What and why

A **sliding gear** moves along its axle into and out of mesh. A shift fork, a lever or a slid
plate moves the axle, or the gear on it. That makes the classic LEGO gearbox: one gear on a
sliding shaft, with neutral in the middle and a gear at each end. Today the app finds meshes once,
from the pose the model is built in. A gearbox built in neutral therefore never meshes, and one
built in gear never lets go. Forcing both meshes on locks two ratios together and jams the train.

The aim: build the gearbox, drag the selector (or give it a track), and the output stops in
neutral and changes speed in each gear, while the simulation runs. The builder sets nothing; the
app finds the sliding meshes the way it finds driving rings.

## 1. Facts this plan rests on (surveyed 2026-12-17)

- **The test model** is `data/examples/wip/Sliding gearbox.ldr`, a two-speed box. All axles run along X:
  - Input: the 3736 wheel (p3, with a timeline track) on a 3705 axle at z +20. Its 8T at x 90
    meshes a 24T on the 3707 axle at z −20, and an 8T on that axle (x 70) meshes a 24T on the 3706
    axle at z +20. The app finds both meshes.
  - Selector: the 3737 axle at z 0, y −110 carries one 8T at x 20, between the 3706 axle's 8T
    (x 10) and the 3707 axle's 8T (x 30). Each is 20 LDU away on the other side, the centre
    distance for 8T to 8T. Below, the 3708 output axle (y −70) carries two 24Ts at x 10.4 and
    x 30.4, 40 LDU away, the centre distance for 8T to 24T.
  - In the built pose the 8T is in **neutral**: 10 LDU from each partner, with 8T faces about
    8 LDU wide, so nothing overlaps and nothing meshes. At x 10 it meshes the 3706 axle's 8T and
    the near 24T (about 1:27). At x 30 it meshes the 3707 axle's 8T and the far 24T (about 1:9).
    Each gear position engages **two** meshes at once.
  - The 3709b plate (p2) slides on the frame along X (`JOINT a=p2 b=p1 kind=slide`, set by
    hand). It carries a 3651 connector that turns on the selector axle between two 3713 bushes, so
    sliding the plate pushes the axle along.
- **Mechanism** (`KB_BODY_LINKS`, `KB_BODY_REPORT`): 9 bodies, 1 linkage loop. The plate
  (body 8) has a slide coordinate, and the selector axle (body 6) a `slide_coord` from the loop.
  Dragging the plate did not carry the axle at first: the 3651's round hole on the axle was
  "turns and slides", so the loop let it slide through the bushes. Fixed in `kb_connect`
  (`graph::clamp_holes`): an axle in a round hole with parts fixed on it flush against both
  faces only turns.
- **The mesh test** (`kb_connect::gears::spur_phase`): parallel axes, centre distance within
  `SPUR_CENTRE_TOL` (2 LDU) of `r_a + r_b`, and the axial offset under `(w_a + w_b)/2 − 0.5`.
  That last bound is the **overlap** rule this plan reuses while running.
- **Precedents for meshes that change while running.**
  - Swing gears (`swing.rs`): a mesh row active only while engaged, a state with hold, and islands
    rebuilt on a change.
  - Driving rings (`shift.rs`): `ShiftState::{Neutral, Engaged(k)}` read from a slide coordinate
    with `HYSTERESIS`, a 1:1 coupling present only while engaged (`solve.rs` around line 865), and
    end stops pushed onto `m.limits`.
- **Also found:** the Connections list hid the output axle. Its pin fold rule took a geared shaft
  held at both ends for a pin. That is fixed (`body_links::Bodies::new`: a body with a feature is
  never folded).

## 2. Design

### 2.1 Candidates (at `Mechanism::build`, new `kb_mech/src/sliding.rs`)

A **sliding mesh** is a pair of spur-capable gears (`WorldGear`) on two bodies where:

- the axes are parallel (the `spur_phase` bound) and the centre distance is within
  `SPUR_CENTRE_TOL` of `r_a + r_b`, as now, but the axial offset is **free**;
- at least one of the two bodies can move along its gear's axis relative to the other. That is,
  somewhere on the path between them in the body tree there is a `slide_coord` along the axis (a
  cylindrical joint) or a `slide` coordinate along it (prismatic);
- the axial travel that coordinate allows (from its limits, else unbounded) reaches overlap from
  the built pose. Without limits, take pairs within one axle length (≤ 10 studs) of overlap, so
  every gear on a long parallel shaft does not become a candidate.

As built (tasks 1–3), pairs that mesh in the built pose keep their fixed mesh, so no model that
meshes as built changes (geared axles that turn and slide in a linkage loop are common). Open: a
gearbox built in gear does not shift out of it; letting such pairs slide needs every reader of
`Mechanism::couplings` (gear-train counts, the test drive, reports) to see sliding meshes too. A
pair with no axial freedom keeps today's fixed mesh, and is not touched.

Per candidate store a `SlidingMesh { a, b: (BodyId, gear), axis, offset_rest, half_widths,
coupling, state }`. `coupling` is the same `Coupling` a found mesh would get (ratio from teeth,
sign from the side, carrier by `find_carrier`), built once.

### 2.2 State and rows (per step, before `solve_velocities`)

- The **axial overlap** now is `(w_a + w_b)/2 − |axial offset now|`, with the offset read from
  both gears' current centres along the axis (the slide coordinates already move them).
- `Engaged` when overlap ≥ `ENGAGE` (decision A: 2 LDU, about a quarter of an 8T's face).
  It drops back to `Free` only below `ENGAGE − HYSTERESIS` (1 LDU), so a gear at the edge does not
  chatter.
- Engaged: its `coupling` row is in the solve. Free: it isn't. A change rebuilds the islands, as
  swing gears do. Several sliding meshes can engage on one step: the selector here engages two.
- **Tooth phase on engage** (decision B): snap. The gear being slid in is turned the fraction of a
  tooth (at most half a pitch) that `spur_turn` gives, so its teeth sit in the gaps. Real
  sliding-gear boxes need the shaft turning, or a nudge, for the same reason, so the snap is
  honest. It is a pose change on a free coordinate and needs no new row.
- The engine never changes the state on its own between steps. It changes only when a slide
  coordinate moves (a drag, a track, a driver, or the solver closing a loop).

### 2.3 Travel ends and detents

- **End stops.** If the slide that moves a sliding gear has no limit, propose one (not add it):
  "Stops at each gear" with a limit at full overlap on each side. The proposal goes in the Checks
  fold and in the pair card's Limit fold. A real gearbox has its stops in the frame, which the
  contact limits may already find. A model without them would slide the gear off its partners.
- **Detents** (decision C, nice to have): on the release of a drag, settle the slide to the
  nearest of neutral or full overlap on either side, as driving rings do. Off when the slide has a
  track or a driver.

### 2.4 UI

- **Connections overlay** (`link_glyphs`). A sliding mesh draws as a gear glyph for each gear:
  - free: a **dashed** pitch ring at the partner, labelled "Meshes when slid here";
  - engaged: the solid turning rings of an ordinary mesh;
  - while sliding: the dashed ring brightens as overlap nears `ENGAGE`.
  A short arrow from the gear to its partners shows which way to slide for which gear.
- **Connections list and pair card.** The pair reads "Gears mesh when slid in" (a new `Badge`
  variant, or `Gear` with a sliding flag; decision D). The Gears fold says which gear is engaged
  now and offers "Always", "When slid in" (the default) and "Never" (§2.6).
- **Selection pane.** For a sliding gear's body, a Motion row: "Gear 1 · neutral · gear 2", the
  engaged one lit, with buttons that slide it to each position (like `shift_to`, below).
- **Simulate.** The status line names the state while dragging the selector ("Gear 2 engaged,
  output 1:9").

### 2.5 Drive, tracks and the agent

- Drive mode: drag the plate (or the gear) as any slide is dragged. In Simulate the other
  drivers keep running while it is dragged, as for a driving ring's lever
  (`Mechanism::slides_gears`, `kb_sim::drag`).
- Timeline tracks: a track on a slide (keys in LDU) shifts on a schedule. Check whether `TRACK`
  takes a slide today; if not, add `keys` in LDU for slide coordinates.
- `shift_to` (driving rings) generalised: drive the selector's slide to a target overlap. Then
  `--shift <part>=neutral|0|1` and the agent's set-gear tool cover both kinds.
- `KB_SLIDING_REPORT`: each sliding mesh, its gears, axial offset, overlap, state and travel.

### 2.6 Saving and overrides

Poses are part positions, so saving a posed model saves the gear it is in. No new metadata is
needed for the found case. The builder's choice in the pair card is saved on the existing mesh
override with a new value: `0 !KINEBRICK MESH a=pN b=pM on=slide|1|0`. `on=1` (always) and `on=0`
(never) keep today's meaning, and `on=slide` is the default for candidates, so it is only written
when a builder turns a fixed mesh into a sliding one by hand (decision E).

## 3. Tests

- `kb_mech` (synthetic): a driver axle with two 8Ts, a selector axle with one 8T between them on a
  cylindrical joint, and an output.
  - In neutral, driving turns nothing past the selector.
  - Sliding to each side engages that side only, at the right ratio and sign.
  - At the edge, ±0.5 LDU around `ENGAGE`, it does not chatter (the hysteresis).
  - The snap turns the gear at most half a pitch.
  - A gear built in mesh with axial freedom lets go when slid out.
  - A fixed pair (no axial freedom) is unchanged: same rows as before.
- `kb_connect`: the candidate search finds the two selector pairs of the test model and no pair
  between gears on unconnected parallel shafts out of travel.
- Regress: `bench/models/sliding-gearbox.ldr` with `--shift` to neutral, 0 and 1. The output is
  still, then at 1:27, then at 1:9 (signs checked). Re-run `bench/test-pass.json` so no existing
  model changes its result (no new rows where nothing slides).
- UI: `--ui-actions` dragging the plate in Simulate. The screenshots show the dashed rings turning
  solid.

## 4. Decisions (recommendations marked)

- **A. How much overlap engages.** *2 LDU, hysteresis 1 LDU (recommended)*, or any overlap at all
  (the build-time rule). A gear that only grazes its partner would then drive it.
- **B. Tooth phase on engage.** *Snap the slid gear into the gaps (recommended)*, or engage at any
  phase, which overlaps teeth in the picture.
- **C. Detents.** *Yes, on drag release only (recommended)*, or never.
- **D. A badge of its own.** *Gear with a "when slid in" flag (recommended)*, keeping the kind
  colours and filters as they are, or a new `SlidingGear` badge.
- **E. Default for found candidates.** *When slid in (recommended)*: a pair that can slide meshes
  only while overlapping, with no setting. Or keep today's fixed meshes and make the builder opt in.

## 5. Tasks

1. *Done.* The model is in `data/examples/wip/`; the clamped-hole fix makes the plate carry the
   axle; a drag of a part that slides gears keeps the other drivers running.
2. *Done.* Candidates and the `KB_SLIDING_REPORT` (§2.1). Only the test model has any among the
   examples.
3. *Done.* State, rows and the phase snap (§2.2), with the synthetic tests
   (`sliding::tests`). Not done: the regress entry (needs `--shift` for sliding gears, task 6).
4. Proposed end stops and detents (§2.3).
5. Overlay, list, pair card and the Motion row (§2.4). Help topic.
6. Tracks on slides, `shift_to` and `--shift` for sliding gears, the agent tool (§2.5).
7. The `on=slide` override (§2.6).

Each task is its own commit. Tasks 2 and 3 make the test model shift in Drive mode, and the rest
makes it visible and easy.
