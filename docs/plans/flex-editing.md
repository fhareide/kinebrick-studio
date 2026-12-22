# Plan: editing flexible parts (drag in, drag the ends, shape with handles)

Status: **decisions settled in a design review (2026-10-27); F0 and F1 built (2026-10-27).** Specs: S09 (flex parts),
S12 (editor), S13 (`!KINEBRICK` lines and interop). It builds on B5 in `build-helpers.md` (the `CURVE`
helper, `curve_ui.rs`, `curve_sim.rs`) and replaces how those parts are authored. Research:
[ldcad.md](../research/ldcad.md), LDCad's
[meta reference](http://www.melkert.net/LDCad/tech/meta).

## 0. What and why

Today you get a flexible axle or Flex-System hose by selecting two parts and pressing J or H. The
app picks the nearest free holes, and the only way to shape the part is `[` / `]` for length. The
target is a mix of LDCad and Studio:

- **Studio:** flexible parts carry a badge in the palette, and you drag them in like any part.
- **LDCad:** the shape is a path with Bézier points and handles, and the file is a real LDCad path
  subfile, so LDCad can edit it and we can edit LDCad's.
- **Ours:** the ends snap into holes and stay linked to them, guide points can lock into clips,
  fixed-length parts can't reach further than they are long, and everything refits when the
  mechanism moves.

## 1. Decisions (design review 2026-10-27)

**Scope.** Flexible axles, Flex-System hoses, pneumatic tubes, ribbed hoses, strings with end studs,
and Hose Rigid 3mm.

**Palette.** Every official flex part (Pneumatic Tube 11L, Ribbed Hose 4L, Flexible Axle 11,
String 21L …) is a normal tile with a *flexible* badge, and a *Flexible* category lists them all.
In the scene the badge shows on hover and on the selection only.

**Drop.** The first end snaps into the hole under the cursor, with normal placement snapping. The
part lies straight out of it. With no hole under the cursor it lies straight on the ground grid.

**Editing.** Selecting a flex part shows its grips: both ends, the guide points and their handles.
- Dragging an end snaps it into a hole, and the rest follows.
- Clicking on the path inserts a guide point there; Del removes the selected one.
- Dragging the body (not a grip) moves the whole part, as today.
- Each drag is one undo entry.

**Free ends.** An end may sit in empty space, with no warning. It has its own Bézier handle, and the
arrow keys turn and tip its direction in quarter steps, as they do for a part being placed.

**Guide points.** Each one has a position, a direction and an in/out weight (LDCad's
`prevCPDist`/`nextCPDist`).
- A guide point can snap into a clip or hole and is then anchored: it follows that part, with
  its direction along the clip's axis.
- LDCad's circle points (radius, plane, winding) are supported as well.

**Length.**
- **Fixed-length parts** (axles, rigid, ribbed, strings): you aim the handles, and the solver
  scales all the handle weights together to hit the exact length.
- **Reach:** an end dragged further than the part reaches stops at the reach boundary, which is
  drawn. Holes out of reach are not offered as snaps. Changing to another axle length stays an
  explicit `[` / `]`.
- **Cut hoses** (pneumatic, Flex-System): the shape decides the length. It is shown live, and
  capped at the longest stock hose.
- **Strings with slack** hang under gravity through their guide points. Stiff parts use the
  Bézier fit.

**Following.** When a part holding an end or an anchored guide point moves, the path refits from
your handles. If a fixed-length part can't reach, the move still happens, and the flex part is drawn
red and listed in Problems. In Simulate the path refits every frame (visual only; a flexible axle
still couples its ends, as today).

**Ends that fit.** A pneumatic hose end may go on any male R4 connector, bars included (nozzles are
not tagged apart). Each family's end fitting comes from its end part's own LDCad snap data (string
end studs onto anti-studs, and so on). A flexible axle's cross takes its roll from the hole.

**The old command.** *Flexible axle* (J) and *Hose* (H) on two selected parts stay, as a shortcut
that makes the same fully editable part.

**Checks.**
- **Bend radius:** each family has a minimum bend radius in `flex.ron`. It is measured from
  official formed parts where they exist, else estimated, and is tunable. Tighter stretches are
  drawn orange and listed in Problems, never blocked.
- **Interference:** flex paths go into the interference check, with no automatic avoidance.

**Naming.** A cut hose is shown with its stock part and cut length: "Pneumatic Tube, cut 11.5 studs
(92 mm), from 14653". Today's Parts tree label is where this shows. There is no BOM export yet; when
one comes, it uses the same line.

**Files.**
- Each shape is a **real LDCad path subfile**: `CONTENT`, `PATH_POINT` with our solved handle
  distances, `PATH_CAP`, `PATH_SKIN`, `PATH_LENGTH`, then an `!LDCAD GENERATED` fallback.
- Which hole each end and each anchored guide point sits in stays in `!KINEBRICK CURVE` lines in
  the parent.
- We read LDCad flex parts too. An end LDCad moved re-snaps to a hole within tolerance, else it
  becomes a free end.
- **Fallback geometry:** made of unscaled segments only, so it shows cleanly in Studio and LDView.
- **Donors:** LDCad's own templates and donors are "all rights reserved" and are not copied. We
  write our own donors from LDraw primitives (Hose Rigid 3mm first).
- **Old files:** models with today's `CURVE` (via points, no handles) are read as the new model with
  the same shape.

## 2. Facts this plan rests on (surveyed 2026-10-27)

- **Helpers** (`kb_editor/src/helpers.rs`): a helper is an intent block plus a `GENERATED` block
  and embedded files. `Helper::anchors` lists the part ids it depends on, and `follow_anchors`
  regenerates intact helpers whose anchors moved. `CURVE` (`kb_editor/src/curve.rs`) has `ends`
  (part id, hole centre, axis, axle/round) and `via` points. `fit_middle` scales one handle
  factor by search then bisection until the path is the target length.
- **Library parts** (in `LDRAWDIR`):
  - **Pneumatic tubes:** "Technic Pneumatic Tube nL", 2L to 80L (79306, 21761, 14653 … 96891).
    Each comes in `-f1` (plain) and `-f2` (end bulges). Each is `71533k02` or `71533k01` ends with
    one `71533k03` unit segment, scaled along X. There is no `5102`.
  - **Ribbed hoses:** "Technic Ribbed Hose nL", 2L to 31L (72504 … 22678). Each is a `71944k01` end
    at both ends and `71944k02` mid segments every 6.25 LDU, all unscaled.
  - **Strings with end studs:** 11/21/31/41L (76384, 75924, 14225, 71149; 76065 with grips). Each is
    `71149k01` end studs and `71149k02` segments every 6 LDU.
  - **Flex-System hoses:** 22463/22461/22296 (and 76279) are a `u9053` cap at each end and a `77`
    tube scaled in Y. Today's bake copies that scaling.
  - **Hose Rigid 3mm:** there is no official part, only LDCad's template `rigid3mmHose.ldr` with
    its own `ldcRigid3mmHose*.dat` donors.
- **LDCad templates** on this machine are in `%APPDATA%\LDCad\templates\path\` (pneumaticHose,
  technicRibHose, stringStudsLQ, rigid3mmHose, technicFlexAxle, technicFlexSysHose …). Our shadow
  parser ignores `PATH_*` (`kb_partdata/src/ldcad.rs:307`). The model loader keeps foreign
  `!LDCAD` lines verbatim (S13 §1).
- **Connectors:** pneumatic nozzles and bars are both male R4 `Cyl`, and clips are female R4 with
  `friction`. Hose ends today only look at female holes (`curve_ui.rs` `selected_holes`), so a
  nozzle can't take a hose yet.
- **Placement** (`kb_app/src/view/place.rs`, `kb_editor/src/snap.rs`): `candidates` snaps a whole
  `Moving` set of parts. There is no single-point snap. The arrow keys apply quarter turns and tips
  (`Placing::tilt`).
- **Palette badges** (`palette_ui.rs` `tile`, about line 627): hand-painted overlays on the tile
  rect (favourite dot, no-connectors ring, bin count), fed by a `HashSet<PartName>`.
- **Simulate** (`kb_app/src/curve_sim.rs`): refits a `CURVE` from its ends every frame already.
- **No published bend radii.** LDraw forum thread 23006 (LDCad flex parts in Studio) gives none.
  It does say Studio needs **unscaled segments** to avoid seam artefacts.

## 3. Design

### 3.1 Families (`data/flex.ron`, `kb_partdata::flex`)

Replace the `FlexAxle` / `Hose` split with one **path family** shape, so new kinds are data:

```ron
(
    id: "pneumatic_tube",
    kind: Path,
    length: Cut(max_from_parts),          // or Fixed: each part has its own length
    slack: Stiff,                         // or Hang (strings)
    transmits: false,                     // flexible axles: true
    min_bend: 12.0,                       // LDU, measured (§3.8)
    straight_end: 8.0,                    // straight from each end's centre
    ends: (part: "71533k02", alt: Some("71533k01"), fit: FromShadow),
    skin: (donor: "71533k03", seg: 4.0, scale: AxisOnly),
    parts: [(part: "79306", length: 40, variant: "-f1"), …],
)
```

- **`skin`** names the donor and its segment length. `scale: AxisOnly` is allowed only for
  donors that are plain tubes with no seams (71533k03, our rigid tube). Others (71944k02,
  71149k02, the flex axle pieces) are placed at their own pitch, unscaled.
- **Flex-System** moves from a scaled `77` to 4 LDU segments of an axis-scaled tube donor of our
  own.
- **Own donors** go in `data/donors/` (`kb-rigid3mm-seg.dat`, `kb-flexsys-seg.dat`), made of
  LDraw primitives. A model using one gets it embedded in its MPD, like `kb-c1.dat`, so other
  programs can draw it.
- **`fit: FromShadow`** gives the end's connector from the end part's shadow data. A
  `fit: Cyl(…)` override is there for any end part whose shadow data is missing.
- **`validate-data`**: each listed part's own lines must match the family's end and skin pieces,
  as B5 checks today.
- **Checks:** the families load; every listed part exists; the skins rebuild each official part
  within 0.1 LDU.

### 3.2 The curve model (`kb_editor::curve`, `CURVE` v2)

```text
0 !KINEBRICK CURVE BEGIN id=c1 v=2
0 !KINEBRICK CURVE family=pneumatic_tube part=14653 colour=0 length=92 file=kb-c1.ldr
0 !KINEBRICK CURVE end=a on=p3 at=0,10,0 axis=0,1,0 fit=round w=1
0 !KINEBRICK CURVE end=b at=120,-8,40 axis=1,0,0 w=1.4
0 !KINEBRICK CURVE point at=60,-30,0 dir=1,0,0 in=1 out=0.8
0 !KINEBRICK CURVE point on=p9 at=0,0,0 axis=0,0,1 in=1 out=1
0 !KINEBRICK CURVE circle at=… axis=… r=25 wind=cw
0 !KINEBRICK GENERATED BEGIN hash=…
1 0 0 0 0 1 0 0 0 1 0 0 0 1 kb-c1.ldr
0 !KINEBRICK GENERATED END
0 !KINEBRICK CURVE END
```

- **Ends:** an end with `on=` is linked, its `at`/`axis` in that part's frame. An end without
  `on=` is free, in the file frame. `w` is the end's handle weight.
- **Guide points:** `point` is a Bézier guide point, free or anchored with `on=`. `circle` is an
  LDCad circle point. `Helper::anchors` lists every `on=` part.
- **v1 lines** (`end=p3 …`, `via=`) still parse. Each via point becomes a guide point aimed along
  the chord through its neighbours (Catmull-Rom), with weights 1. Its handles are the ones v1's
  fit settled on, so the shape is unchanged.
- **Migration on write:** a v1 helper is written back as v2 the first time it is regenerated
  (moved, edited or followed). An untouched file stays byte-identical (S13 lossless round-trip).
- **Checks:** parse/print round-trip; v1 fixtures from B5 come out with the same baked lines.

### 3.3 Solving the path (`kb_editor::curve::solve`)

- **Knots:** end A, the guide points and end B. Each has a direction and in/out weights.
  - The handle lengths are `k · w`. The straight end runs come first, as today.
  - Circle points add an arc between tangents (S09 §2's tangent segments, shared with the chain
    code where it fits).
- **Cut length:** `k = k_user` (1 unless the user dragged a handle tip). The length is the path's.
- **Fixed length:** `fit_middle` generalised to the weighted handles: the search for the shortest
  path, then bisection on `k`.
  - **Too long:** `k` alone can't make the path short enough. The error says by how much.
  - **Too short:** the bulge is not enough. The error says by how much; a guide point fixes it.
- **Reach:** the shortest path the knots allow (`k` at its minimum).
  - `reach_ok(end_pos)` is that shortest length ≤ the part's length.
  - The drawn boundary is a sphere about the other end (or the last guide point), radius
    `length − straight ends − guide-chain length`. That is exact with no guide points and a
    conservative ring with them.
- **Hang** (strings): a static rope relaxation.
  - Particles at the string's segment pitch; guide points and ends are pinned.
  - Length constraints, gravity −Y in the model, 60 iterations at edit time. In Simulate it is
    warm-started, 8 iterations.
  - The result is resampled as Bézier knots for the subfile (§3.4).
- **Output:** `CurvePath` (samples, frames without twist, length), plus per-sample curvature for
  §3.8.
- **Checks:** unit tests for the fixed-length fit with weights; the reach boundary against brute
  force; cut length against an analytic arc; the hang sag against a catenary within 2%.

### 3.4 The LDCad subfile (`kb_editor::curve::ldcad`)

The embedded member (`kb-c1.ldr`) becomes a real LDCad path file. Its header:

```text
0 FILE kb-c1.ldr
0 Pneumatic Tube cut to 92 LDU
0 !LDCAD CONTENT [type=path] [addFallBack=default]
0 !LDCAD PATH_CAP [group=start] [part=71533k02.dat] [posOri=…] [extraLen=…]
0 !LDCAD PATH_POINT [type=bezier] [posOri=…] [prevCPDist=…] [nextCPDist=…]
…
0 !LDCAD PATH_CAP [group=end] …
0 !LDCAD PATH_SKIN [donPart=71533k03.dat] [donOri=…] [segSize=…] [donPlace=refsDyn]
0 !LDCAD PATH_LENGTH [lenTarget=…] [lenMargin=0.5ldu]
0 !LDCAD GENERATED [generator=Kinebrick Studio]
1 … unscaled segments (§3.1)
```

- **Point frames:** `posOri` is the knot's frame, with local Y as its direction. `prevCPDist` /
  `nextCPDist` are the *solved* handle lengths (`k · w`), so LDCad draws exactly our shape.
  `PATH_LENGTH` is written for fixed-length families only.
- **Hash:** our `GENERATED` hash covers our lines in the parent only. The subfile's fallback is
  LDCad's to rewrite, so LDCad saving it is not a user edit.
- **Reading back:**
  1. **Our own subfile:** compare its `PATH_POINT`s with what we would write.
  2. **Changed (LDCad edited it):** LDCad wins for the shape. Each knot frame becomes a guide
     point, with weights = CPDist / k for the fixed-length scale.
  3. **Moved ends:** an end that moved more than 1 LDU from its linked hole re-snaps to a free
     fitting connector within 4 LDU and 10°, else it becomes a free end. The banner says so.
  4. **Foreign LDCad path subfiles** (no `CURVE` around them): offered as flex parts when the
     skin donor or caps map to a family (by end part, else by donor name, `ldcPnuHoseSeg` →
     pneumatic). The ends start free and are re-snapped as in step 3. Unmapped ones stay plain
     parts, as today.
- **Hang:** a string's relaxed shape is written as Bézier knots every few segments. If LDCad edits
  it, those knots come back as guide points (accepted).
- **Checks:**
  - Write then parse round-trip.
  - A model saved by us opens in LDCad 1.7 with the same shape. This is a manual check, with a
    screenshot in the plan's as-built notes.
  - Fixtures written by hand in the LDCad syntax (not copied templates) import with the right
    family.

### 3.5 Snapping one end (`kb_editor::snap::probe`)

- **The probe:** a synthetic `ResolvedPart` with the single connector of the end's fitting. It is
  placed at the end and wrapped in a `Moving`, so `candidates` scores holes, nozzles, clips and
  anti-studs as it does for parts. Tab cycles candidates as in placement.
- **Reach filter:** candidates are dropped unless `reach_ok` holds (fixed-length families).
- **Engagement depth:** taken from the fitting. An axle end sits centred in its hole, as in B5; a
  hose end goes over a nozzle to its shoulder.
- **Guide points** use the same probe, with a male R4 for clips and bars, or the part's own section
  for holes. Anchored guide points get their direction from the connector axis.
- **Checks:** unit tests on the B5 bench models: a probe over a 2780 hole, a 4697b nozzle and a
  48729 clip snaps to them; an out-of-reach hole is not offered.

### 3.6 Palette and drop (`palette_ui.rs`, `view/place.rs`, new `curve_place.rs`)

- **Badge:** `flex_parts: HashSet<PartName>`, built from the families, feeds a new badge in
  `tile`: a small wave glyph at bottom left. Hover text: "Flexible: drag in, then drag its ends".
- **Category:** a *Flexible* special list.
- **Drop:**
  - Dragging a flex tile starts `Placing` with the probe of end A as the moving set. The
    preview draws the part straight along the snapped axis, or flat on the grid with no snap.
  - On release, it inserts a v2 `CURVE`: end A linked (or free), end B free at
    `straight length` along the axis, no guide points.
  - The new part is selected, so its grips show at once. One undo entry.
- **The old command:** J and H build a v2 `CURVE` too, both ends linked as today. A hose's via
  points become guide points. It leaves the part selected with grips, instead of the `[ ] Enter`
  session. `[` / `]` stay on a selected flexible axle to change its length.

### 3.7 Grips and editing (new `kb_app/src/curve_edit.rs`)

- **Grips** (drawn over the scene, picked in screen space, larger than the part) on the selected
  flex part:
  - end grips: a ring when linked, a ball when free;
  - guide points: diamonds, anchored ones filled;
  - handle tips: small dots on lines;
  - the reach boundary while an end drags.
- **Dragging:**
  - **An end:** a probe snap (§3.5). With no snap it is free on the plane through the end facing
    the view, and the arrow keys turn and tip its direction.
  - **A guide point:** free on that view plane, or snaps with the probe (Shift: free only, as in
    placement).
  - **A handle tip:** sets the knot's direction and its in or out weight. Alt moves both sides
    together. A linked end's direction is its hole axis, so only its weight moves.
- **Clicking:**
  - **On the path:** inserts a guide point at that `s`, aimed along the path, with weights set to
    keep the shape.
  - **Del with a grip selected:** removes it.
  - **On the body:** selects or moves the whole part, as today.
- **Feedback:** the path re-solves on every drag frame (no transaction). Release writes one
  transaction through `helpers::replace`. A failed fit shows the part red with the banner's reason.
- **Badge in the scene:** the wave glyph drawn at the path's middle on hover and on the selection.
- **Checks:** `--ui-actions` steps for a drop, an end drag into a hole, inserting and deleting a
  point, and a handle drag (headless, comparing the written `CURVE`); undo restores each.

### 3.8 Following, Simulate and checks

- **`follow_anchors`** already regenerates a helper whose anchors moved. Anchored guide points
  join the anchors. A fixed-length fit that fails keeps the last good shape drawn red and adds a
  Problem: "Flexible axle c1 can't reach: 14 LDU short".
- **Simulate** (`curve_sim.rs`): adds anchored guide points and the warm-started hang. It stays
  within S09's per-step budget: a hose of 60 segments under 30 µs, a string of 200 particles
  under 40 µs. Measure with `KB_SLOW_MS` on a model with 10 hoses.
- **Bend radius:**
  - `xtask measure-bends` reads official formed parts (`56823-f1` and any others found by
    "Formed" or "Bent" in the descriptions) and prints their tightest radius. These values go
    into `min_bend`, with a note naming the source; where none exists, an estimate marked as one.
  - At run time, curvature above `1/min_bend` paints that stretch orange (an overlay polyline) and
    adds a Problem: "Pneumatic hose c4 bends tighter than 12 LDU".
- **Interference:** the baked member is a part mesh like any other. It is checked against
  everything except its own end parts within the straight end runs (and anchored clip parts
  within ±4 LDU of the point).
- **Naming:** `Curve::label()` is one function for the Parts tree and a later BOM. Cut hoses give
  "Pneumatic Tube, cut 11.5 studs (92 mm), from 14653"; fixed ones give "Technic Ribbed Hose 4L".

### 3.9 Relax (Build, editing a hose, tube or cable)

A part keeps its shape until moved (`swept-curves.md`, "Keeping the saved shape"), so it settles
only when asked: while its points are being edited, hold **X** or the context bar's *Hold to relax*
button and it settles under a little weight, still stiff as the real part.

- **Rod** (`flex_follow::Relaxing`): starts from the shape as laid out, its ends and the guide
  points held in clips or holes pinned, free points let go. Weight per family (`sag` in
  `flex.ron`; without one, `0.05 × (10 / min_bend)²`), eased in over 40 steps past each end's
  straight run; the floor at the model's ground; parts pushed out of; the part's length kept.
  30 steps a frame while held. Parts first tried at 7× today's weights hung limp and folded.
- **On release** the shape is saved as guide points in one undo step ("Relax cable"):
  `Curve::through_shape` keeps the ends and the guides in parts and adds the fewest free points
  (up to 16, at least 1.5 × `min_bend` apart and out of the straight end runs) that lay the
  part out within 2 LDU of the settled shape; each round tries the 6 furthest places and takes a
  point only if it brings the shape closer. A cut part's handles become a third of each span.
- A drag of a point while holding cancels it. Not offered for flexible axles or parts wound round
  a circle guide.
- Scripted runs: the UI action `relax:N` holds it for N frames.

## 4. Steps

Each step is its own commit, with its checks passing and `cargo test` green.

| Step | What | Depends on |
|---|---|---|
| F0 | Path families in `flex.ron` (§3.1), new families, own donors, `validate-data` | — |
| F1 | `CURVE` v2 model, v1 reading, solver with weights, fixed/cut, reach, circle points (§3.2–3.3) | F0 |
| F2 | LDCad subfile write and read, unscaled fallback, foreign import (§3.4) | F1 |
| F3 | Single-point probe snap and reach filter (§3.5) | F1 |
| F4 | Palette badge, Flexible list, drop flow; J/H make v2 (§3.6) | F2, F3 |
| F5 | Grips and editing, scene badge (§3.7) | F4 |
| F6 | Hang for strings, Simulate refit of guide points (§3.3, §3.8) | F5 |
| F7 | Bend radius measurement and warnings, interference, labels, Problems (§3.8) | F5 |
| F8 | S09 / S13 as-built sections, B5 note pointing here, manual LDCad and Studio check | F6, F7 |

F2 and F3 can run in parallel, and so can F6 and F7.

**F0 as built:**
- **Schema 2** (`kb_partdata::flex`): `FlexKind::Path` with a `PathFamily` replaces `FlexAxle`
  and `Hose`.
  - Each family gives `length` (`Fixed` / `Cut`), `slack` (`Stiff` / `Hang`), `transmits`,
    `min_bend`, `straight_end`, `radius` and `frame` (`CentredX` / `StartY`).
  - The pieces are given in the run frame: `start` and `end` pieces, then a `body`. The body is
    either `Pitch` (unscaled, every `pitch`) or `Stretch` (a plain tube scaled along its +Y,
    drawn in pieces at most `most` long). `PathFamily::pieces` / `placed` draw any length.
- **Families** (136 library parts, each checked to be exactly its family's pieces):
  - `technic_axle_flexible` (6) and `technic_flex_hose` (36, every Flex-System length);
  - `pneumatic_tube` (35) and `pneumatic_tube_bulged` (34);
  - `technic_ribbed_hose` (21) and `string_end_studs` (4);
  - `hose_rigid_3mm`: no library part, so it is cut up to `max_cut` 640.
- **Changes from §3.1:**
  - The bulged pneumatic tubes are their own family, not a `variant`. Their end pieces sit
    inside the run (run = 20n − 40).
  - Flex-System keeps `77`, a plain tube scaled along its axis, as the stretch donor; it needs no
    donor of ours. Only Hose Rigid 3mm has donors of ours: `data/donors/kb-rigid3mm-seg.dat` and
    `-end.dat`, LDraw primitives, the same structure as `77` / `u9053`.
  - The end fitting (`fit`) comes in F3, which uses it.
- **Two library quirks are covered:**
  - **Turned ends.** Some parts draw a round end (or one rib) mirrored or turned half round the
    run: 76279, 76289 and 76307's far cap, and several ribbed hoses. `alt` gives that matrix for
    `validate-data` only; we draw `rows`.
  - **Centred strings.** A string's segments are centred between its studs (`centred`), 8 to 10
    LDU in.
  - 103671-f2 is left out: its tube is drawn 190 LDU over a 180 LDU run.
- **B5 is unchanged.** `curve_ui` takes its two families from the catalogue by id. The `CURVE`
  bake still uses `FlexAxlePart` / `HosePart` until F1, and a test holds the path families to give
  the same pieces.
- **`validate-data`** also checks that our own donors are in `data/donors`, and that a stretched
  donor's outer cylinder is the family's radius.
- **`min_bend` values are estimates** until F7.

**F1 as built:**
- **The model** (`kb_editor::curve`):
  - A `Curve` has its `family`, a `Size` (`Length`, or `Handle` for a cut part whose shape gives
    its length), two `CurveEnd`s (linked with `on=` or free, each with a weight `w`) and
    `Guide`s.
  - A `Guide` is a `Point` (`dir`, or along the path when it has none; `in` / `out` weights) or
    a `Circle` (`axis`, `r`, `wind`). Either may sit in a part.
  - `CurveHelper` (a curve with its `PathFamily`) is the `CURVE` helper. Its pieces come from the
    family; `seat` (new: 30 on the flexible axle) puts an end's point behind its straight run.
- **Changes from §3.2:**
  - There is no `v=2`: a head line with `family=` is version 2, one with `kind=` is version 1.
  - A cut part stores `handle=`, not its length, which would go stale when an anchor moves. Its
    `part=` is written for fixed lengths only, and the stock it is cut from is worked out
    (`Curve::stock`).
  - An end's `hole` is `round` unless it says `axle`. Version 1's default (axle) is kept when
    reading version 1.
- **The registry:** `helpers::Kinds` takes closures, so the curve kind is built with the flex
  catalogue (`curve::parser`). The app builds its kinds from the loaded families for each edit.
  `helpers::anchor_poses` is public.
- **The solver:**
  - Each Bézier handle is `k · w · chord`. The handle floor is half the family's `min_bend`
    (Flex-System's is now 20, so B5's floor of 10 is kept).
  - A fixed length is met by searching `k`, then bisecting, as B5 did. Version 1 shapes are
    unchanged.
  - A circle point is a tangent in, an arc and a tangent out. The tangents aim from the
    neighbouring knots, or a neighbouring circle's centre.
  - A cut part over the longest stock is refused ("longer than the longest stock").
- **Reach:** `shortest` and `reaches`. The reach ring is drawn in F5.
- **Simulate:** a curve follows any number of anchors. A cut part keeps the length of its saved
  shape.
- **The two-part commands** make version 2 curves. On a hose, `[` / `]` now bend it tighter or
  rounder (handles ×1.25) instead of ±10 LDU; the help page, keys bar and clip caption say so.
- B5's bake code (`FlexAxlePart`, `HosePart`) is gone.
- Checked in the app (2026-10-27) with `--ui-actions` on `data/help/models/flex.ldr`. J and H
  work, `U` / `I` work, Enter keeps the part, and the save writes version 2, which reopens
  unchanged. (`U` / `I` replaced `[` / `]` as the session keys, which need AltGr on a Norwegian
  keyboard; `[` / `]` still work.)

**F3 and the ends of F5 as built** (done before F2, so ends can be moved in the app first):
- **End fitting** (`PathFamily::fit`, `EndFit`): what a family's ends go in or on.
  - `Hole { min_radius }`: flexible axles (4.5) and the 3 mm hoses (3.5, clips included).
  - `Over { radius }`: pneumatic tubes and ribbed hoses, over a nozzle, bar or axle end (r 4).
  - `Stud`: strings, onto an anti-stud.
  - This is data, not read from the end parts' shadow data as §3.5 planned: simpler, and enough
    for these families.
- **Snapping one end** (`kb_editor::snap::end_targets`): it searches the snap world's connectors
  directly, not with a probe through `candidates`. The search returns each fitting connector
  within 40 px of the cursor, nearest first, with:
  - where the end goes: a hole's middle, the nozzle tip nearer the path, a stud's base;
  - which way out: towards the rest of the path, or along the hole when the path lies across it,
    as B5 did;
  - whether the hole keys an axle.
  - Hidden connectors are left out.
- **Grips** (`kb_app/src/view/curve_end.rs`):
  - A selected flexible part (its member selected, in Build, nothing else going on) shows a
    ring at each end, with a dot when the end sits in a part.
  - Dragging a ring snaps the end into a fitting connector of a top-level part in the main file.
    Off a connector, the end is free on the plane through where it was, facing the camera.
  - A fixed-length part is offered only connectors it reaches. A free end stops as far towards
    the cursor as it reaches.
  - The shape is drawn over the part as it moves (`curve_sim::bake_shape`, a dynamic mesh), with
    a banner: "Into the hole", "Into a keyed hole" or "Free end".
  - Letting go writes it as one undo entry. The target part gets an id if it has none.
  - Esc puts it back.
  - Scripted: `endgrab:N`, `enddrag:x;y`, `endrelease`.
- **Checked in the app:** an axle end dragged into the blue beam's far hole is written as
  `end=b on=p1 at=0,0,20`, and dragged into empty space it stays at the reach limit.
- **Not done yet:** the reach ring, a marker on the target connector, guide points and handles
  (the rest of F5).
- **Guide points as built (2026-11-06, with pneumatics):** diamond grips on the selected part's
  guide points; a double-click on the path adds a point aimed along it, on a point's grip takes it
  away; dragging one snaps into a hole or clip (`snap::guide_targets`: female, r ≥ 3.9, the middle,
  along the axis the way the path goes) or leaves it free on the view plane. Still to do: handles,
  Del on a selected grip, circle points' grips.

## 5. Risks

- **LDCad's Bézier evaluation** might not match ours exactly (it may normalise CPDist or use other
  segment sampling). F2 starts by placing one of our subfiles in LDCad and comparing the
  generated fallback with ours. If they differ, we match LDCad's evaluation.
- **Hash rules:** LDCad rewriting the subfile on save must not read as a user edit. §3.4 keeps our
  hash out of the subfile. Test this with a real LDCad save.
- **The reach ring with guide points** is conservative, so a hole just inside reach may be
  refused. The probe filter uses the exact `reach_ok`; only the drawing is approximate.
- **Free-length cut hoses** can be dragged absurdly long. They are capped at the longest stock
  part, and the banner says when the cap is hit.
