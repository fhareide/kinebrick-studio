# Swept curves: hoses, tubes and cables drawn as one mesh

Status: **built** 2026-11-08. Phases 1–4 built (phase 4 for strings; see its notes).

## Why

Flexible parts are already Kinebrick's own: a `CURVE` helper (`kb_editor/src/curve.rs`) holds the
ends, guide points, family and path, and LDCad paths convert into it (`ldcad_cable_ui.rs`,
`pneumatic_convert.rs`). Only the **mesh** is made of donor parts: the path is cut into straight
pieces (a 1 LDU tube stretched along each, at most 4 LDU, or segment parts at a pitch), written
into the member file (`kb-c1.dat`).

In Simulate each moving curve is, every frame (`kb_sim/src/flex_follow.rs`):

1. laid out again, its length met by a fresh 300-step search and bisection of the handle scale;
2. pushed out of the parts around it;
3. written out as LDraw text, parsed and baked through the whole mesh pipeline.

That jitters (the search can land on another fit from one frame to the next), shows facets on
tight bends (straight pieces), and costs frame time (the bake).

## The design

- **Sweep, not pieces.** The path, sampled by arc length, with rotation-minimising frames (double
  reflection), carries a ring of 12–16 points every ~2 LDU; neighbouring rings are joined into
  one smooth mesh. Each family has a **profile**: a circle (tubes, cables' wire), a radius rippled
  along the length (ribbed hoses), an axle cross (flexible axles), two circles (twin cables).
- **Straight to the GPU.** Simulate and editing write the swept mesh into the member's dynamic
  buffer (`Renderer::set_dynamic`): no LDraw text, parse or bake.
- **End pieces stay parts.** Plugs, fittings and end caps are rigid: they stay library parts at the
  path's ends.
- **Saved as LDraw.** The member file gets the same sweep as quads (coarser: fewer sides, rings
  further apart), so every LDraw program draws the same tube. No format change.
- **LDCad stays.** Converting still makes `CURVE` helpers; only how they are drawn changes.

## Phases

1. **No jitter.** The length fit starts from the last frame's handle scale and takes the crossing
   nearest it (a few dozen lengths, not 300+), so a part that moves a little bends a little. Falls
   back to the full search when there is none near.
2. **Sweep mesher** for the stretched families (tubes, hoses, cables), used live in Build and
   Simulate.
3. **Saving the sweep** into the member file.
4. **Profiles** for the pitched families (flexible axles, ribbed hoses, strings).

## Phase 1 findings

- The warm-started fit holds the length and moves the shape a little each step; a layout costs
  about 46 µs instead of 275 µs (release, a 200 LDU hose).
- Traced in Simulate: *Valve works a cylinder* moves its tubes smoothly (no frame turns back).
  *Motor compressor*'s first tube swings 10–20 LDU between frames with both ends in place: the
  pump it leaves rocks ±7° about its pivot faster than the frame rate shows, so the motion itself
  is sampled coarsely (aliasing), not the fit. The sweep won't change that; drawing such fast
  motion smoothly needs the frame's motion smoothed or blurred (not planned yet).

## Phase 2 as built

- `kb_editor::curve::sweep` (`curve_sweep.rs`) puts a curve's live shape together from its
  pieces' baked meshes: a body piece's vertices are bent along the path's **smooth frame**
  (`CurvePath::smooth_frame`: the tangent blended between samples, not the chord), its normals
  turned with them; end pieces are placed rigid, as in the member file. A stretched body is cut
  into pieces `RING` (2 LDU) long, so neighbouring pieces share a ring and its normals: no facets.
  Each ring's frame is found once per piece.
- The profile is the family's own body piece (the library's tube, or our cable donor), so a flat
  cable keeps its shape; no profile table was needed for the stretched families.
- `bake_shape` (Simulate, and an end dragged in Build) sweeps first and falls back to writing,
  parsing and baking the member's lines when a piece has no mesh.
- `piece_meshes` now bakes every family's end pieces and our own donors too. The member file
  still places our donors straight (`is_donor`), so saved files are unchanged.
- Release timings, a 200 LDU part bent into a U: a flex hose 0.9 ms (was 16 ms bent as lines), a
  pneumatic tube 0.5 ms (16 ms), a PF cable 1.3 ms (4.3 ms), a flexible axle 0.15 ms (4.3 ms).
  The swept tube has about twice the triangles (rings 2 LDU apart, not 4).
- A part too short for where its ends have moved used to keep its last shape (left behind by a
  swinging cylinder in *Valve works a cylinder*, its tubes 8–21 LDU short). It is now laid out as
  short as reaches, a little stretched, so it stays on its ends (`LiveCurve::lay`).

## Phase 3 as built

- The member file is still a list of the family's pieces as LDraw triangles (`bend_piece`), now
  bent along the **smooth frame**, the same one the live sweep uses, so the saved shape is the
  shape Simulate draws (a test checks every saved corner lies on a sweep vertex). Only how the
  triangles are placed changed: no new line types or meta commands, an `Unofficial_Part` member
  LDCad and other programs read as before, and the `GENERATED` hash (over the block's lines, not
  the member) still matches files saved before.
- Not done: writing the sweep itself (rings joined by quads). It would drop the library tube's
  own edges and look different from the pieces LDCad draws for its own paths; kept as pieces.

## Smooth over the whole length (Simulate)

*Valve works a cylinder* showed tubes with corners once the valve opened. Two causes:

- A length too short for the ends' spread was laid out taut, with near-straight runs meeting at
  a corner (79–94°). `LiveCurve::lay` now also lays out the roundest shape the family allows and
  takes it when it is longer and rounder: a part slightly too short is drawn a little stretched
  but round.
- Keeping out of parts pushed single samples aside (25° became 64–69°). The push now spreads
  along the tube (`SPREAD_PASSES` of neighbour averaging), ramped in from the held end runs and
  guides (`PUSH_RAMP`), then a Catmull-Rom pass resamples it. Sharpest bend left: about 20–27°,
  where a tube leaves its straight end run at the family's tightest bend.
- `kinks` (ignored, `KB_MODEL=<file>`) prints each curve's sharpest bend as laid and as kept
  out, every second of play.

## Phase 4 as built

- Strings: `StringHelper::mesh` builds the live tube straight from the same rings the member file
  writes (`StringHelper::rings`), wound outwards with round normals, in the instance's colour. No
  LDraw text, parse or bake per frame.
- Ribbed hoses and flexible axles needed no profile table: the sweep bends their own body pieces
  (phase 2), so the ribs and the axle's cross come from the library part.
- The headless `--screenshot` with `--drive motors --sim-time` now runs the followers, so it
  shows hoses, tubes, strings and bands as Simulate draws them (it showed the saved shapes).

## Elastic rod (Simulate)

The smoothing above still drew corners where a tube left its port and at its Build points: the
layout goes through the points, and the push out of parts was a patch on it. A hose or tube in
Simulate is now a thin elastic rod (`kb_sim/src/rod.rs`): the shape that bends least for its
length with each end clamped straight in its port, the discrete elastica (Bergou et al. 2008,
*Discrete Elastic Rods*, without twist: a round tube's twist doesn't show). Each step:

1. an implicit step towards less bending, `(I + λ KᵀK) x = p`, `K` the chain's second differences
   (a pentadiagonal solve);
2. the length put back, all segments at once (fast projection, Goldenthal et al. 2007: Newton steps
   with a tridiagonal solve, a little compliance as in XPBD so a taut rod gives instead of failing);
3. every fourth step, the free points pushed out of the parts.

It starts from the saved shape (200 steps the first frame) and carries on from the last frame's
(20 steps), each point first moved with the ends, so it keeps its route and moves smoothly.
Guide points are not held. λ = 40: at 400 a step and the length put back after it settle short of
the least bending (a hook of 23° a segment where the least is 19°).

- A tube further apart than it reaches is drawn 10% longer than the shortest round shape between
  its ends (`REACH_SPARE`), or it would be pulled taut with corners where its runs start.
- *Valve works a cylinder*: sharpest bend 2–5° a segment while the valve is shut, about 20° once
  the cylinder swings, where its tube turns away from the cylinder 9 LDU from the port (the
  layout has the same there). All four tubes cost 2.6 ms a frame (release), most of it the
  collision queries.
- Flexible axles still use the layout: they carry turning and must stay through their points.

## Keeping the saved shape (Drive and Simulate)

A hose, tube or cable keeps the shape it was saved with until something moves it: Drive and
Simulate draw it as in Build while its ends stay put. Its shape changes in Build only, by hand or
by *Relax* (see `flex-editing.md`, "Relax").

- **Following:** once an end (or a guide point held in a part) moves, the rod
  (`kb_editor/src/rod.rs`) runs from the saved shape, guide points included, carried along:
  each held point (the ends and the guides in parts) has a rigid motion since rest, and the
  points between two are moved by a smoothstep blend of the two (`flex_follow::carried`). The rod
  bends from that carried shape, not from straight: a rest term in the smoothing solve,
  `(I + λKᵀK) x = p + λKᵀK q`, `q` the carried shape (`Rod::carry`). The segment length is the
  carried shape's own, so a rod at rest stays where it is (checked to 1e-6 LDU).
- **Weightless; pushed only by moved parts:** a rod keeps clear of a part only once that part has
  moved, else a tube saved through a static part's edge would be pushed out of it with nothing
  moved. The floor stops it (`Rod::floor` at the model's ground, never above the saved shape's
  lowest point).
- A pull towards the rest shape after each step (to stop drift) rippled a tube following the
  swinging cylinder of *Valve works a cylinder*: removed. The rest term in the solve is enough.
- **Keep pose** saves only the parts that moved: one whose rod is more than 0.5 LDU from its saved
  shape (`LiveCurve::kept`). It is saved as guide points (`Curve::through_shape`, within 2 LDU),
  so it stays editable; one that can't be fitted falls back to the kept shape (`KeptShapes`).
- **Removed:** *Edit › Relax hoses and tubes*, and Drive mode's *Wires rest on the floor*
  (`Shift+W`). Their key bindings in a saved keymap are skipped.

Earlier, Drive settled each part from its layout with a little weight even with nothing moved,
and a first version before that settled in Build after every edit: both changed parts nobody had
touched.

- Flexible axles, and parts wound round a circle guide, keep the plain layout.
