# Plan: Play controls, controllers in the model, and cables

Status: **built** 2026-11-07 to 2026-11-09 (§4, steps 1 to 4 as built): the Play pane with its knobs,
controllers in the model, and cables. Mockups in Claude Design: "Simulate Play
Controls" (https://claude.ai/artifact/RaE2TgfRMAgnStHoZRtkrB).

## 0. What and why

The Timeline pane (`docs/plans/sim-timeline.md`) is powerful but a lot to take in for "make it go".
This version:

1. puts the timeline behind an **Advanced** tab;
2. adds a **Play** tab in front: forward and backward, a speed control, a choice of what to start,
   and a way to start the part selected in the model;
3. lets the user **work the controllers in a model** (9V speed regulator, battery box switches),
   which then drive the motors they are wired to;
4. adds **cables** to wire them, built like the pneumatic tubes, with a **gizmo** on each edit point.

## 1. Play tab (part 1 and 2)

- The Timeline dock pane becomes the **Play** pane with two tabs: *Play* (default) and *Advanced*
  (today's timeline, unchanged). Space still plays and pauses in both.
- **Design: C, a knob per track** (a mixing desk). Each track is a channel card with a
  centre-zero knob (left backward, right forward, 1/16× to 4×), its live rpm or LDU/s, and the
  knob's colour for the direction. On the left: Play/Pause all, Reset, Stop all, Keep this pose.
- **What it does**: the Play tab drives the same `Timeline`. Each knob is a **multiplier** on its
  track's own speed (keys and all); a knob at the centre stops that track, so the knobs are also
  the choice of what starts. Backward is a negative multiplier: the drives turn the other way.
  No time rewind.
- **Play selected**: with a gear, axle or slide selected, the button adds a track for it (like
  today's *+ Track (selected)*, 30 rpm) as a new channel, knob at 1× forward.
- Model: each `Track` gains a play rate (signed `f64`, default 1, saved so a model opens as it
  was left, as `rate=` on the `TRACK` line). `Timeline::apply` multiplies its speed by the rate,
  so playing, scrubbing, ball runs, videos and the sweep all follow the knobs.

## 2. Controllers in the model (part 3)

- **Data**: a new `controllers` table in `data/power.ron` maps LDraw parts to a power unit and its
  **sockets**: where each cable plug sits on the part (position, which side is in and out). First
  set: 9V battery box 2847, 9V speed regulator 4548 (its dial, 6 steps each way, already a
  `Steps` unit), PF battery boxes 8881 (AA, three-way switch) and 88000 (AAA, speed wheel),
  PF IR receiver 8884 is left for later (needs a remote). Motors gain their socket positions in
  `motors.ron`.
- **Finding them**: on building the mechanism, every controller part in the scene is found; cables
  (§3) whose ends sit on sockets make an electric graph: supply → regulator → motor. With
  controllers wired, *Real motors* switches on with that graph instead of the power-unit combo,
  and a wired motor's track is replaced by its controller (its row in the Play tab says so).
- **Working them on the model**: the controls are worked **on the part itself**: hovering the
  regulator's dial or a battery box's switch in Simulate highlights it, dragging or scrolling turns
  the dial, a click flips the switch or presses a button, and that piece of the part moves (the dial
  turns, the switch slides). Each controller's moving pieces (the dial, the switch, buttons) and
  their travel are data. *Built:* each controller in `power.ron` names its piece (the switch
  920.dat in 58119, the dial 2870.dat in 2869c02, …) and its motion (`Slide` or `Turn`, a step);
  the part is baked again with that line moved to the setting, into a slot of its own per
  (part, setting), so no split model is needed. Dragging the piece slides or turns it the
  way it moves on screen, snapping to each setting (one undo step per drag); a click flips or
  steps it, right-click goes back, scroll steps; switching on starts playing. The 87520 and 84726 travels
  are guesses still to measure.
- **In the Play pane**: each controller is a card with the same dial or switch, highlighted while
  it is being worked in the view (and the part highlights while its card is hovered). *Changed:* the
  setting is live state, not saved (every controller opens Off, no undo step); `CONTROL` lines in
  older files are ignored. In Build's Drive mode switching on runs the motors there
  (`ModelView::drive_run`) without entering Build play.
- `kb_electric` gets a `Controller` (a unit plus its current setting) between a supply and its
  outputs; a battery box switch is `Direct` with three positions, the regulator `Steps`.

## 3. Cables (part 4)

LDCad treats a cable exactly as a hose: the same `CONTENT [type=path]`, `PATH_POINT`, `PATH_SKIN`,
`PATH_CAP` lines; only the donor (cross-section) and the caps change. Flat PF cables (and twin 9V
ones) are not round, so each point has a **roll** (`prevYRoll`/`nextYRoll` in LDCad).
gbc-workshop does not read LDCad path lines yet: tubes are our own `!KINEBRICK CURVE` helpers.

- `CurveKind::Cable(family)` next to `Tube`, with families in `data/flex.ron`:
  - `pf_cable`: `58124c01` plug at each end, flat 4-lobe body (our own section mesh; LDCad's
    donors are all rights reserved, `u9190` is an official segment to check);
  - `9v_cable`: the 2-stud 9V plug pair (`6625c01` + `2727ac01`) at each end, twin round body;
  - `pup_cable`: PF 2.0 / Powered Up, a cable fixed to its device (motor or sensor) at one end,
    the plug at the other; its length is the device's.
- `PathFamily` gains a cross-section that is not round and a roll per point; the curve's frame
  carries the roll along the path (parallel transport plus the keyed roll).
- Ends **snap onto sockets** (§2), the way tube ends snap onto nipples; middle points snap into
  holes and clips like tube points do.
- Length: free, with the readout of the nearest real cable and a warning when the path is longer
  than the cable chosen (mockup *Edit cable*).
- **Gizmos**: in *Edit tube / hose / cable*, the selected point gets the Move tool's three arrows
  (`gizmo.rs`), and on a cable a ring for its twist. Dragging an arrow is a move locked to its
  axis with the grid, Ctrl and Shift as for parts; free dragging stays. Tubes and hoses get the
  arrows too.
- **Reading LDCad cables**: `PATH_*` lines in imported models (the flex-editing plan §3.4) become
  editable cables of the matching family (by the caps' parts and the skin's donor); the
  `GENERATED` mesh is dropped and made again. Writing back as LDCad lines is not in this version.

## 4. Order of work

1. Play pane: tabs, Play tab, rate in `kb_sim::timeline`, help topic. **Built** 2026-11-07.
2. Gizmo on curve points (tubes and hoses), so cables inherit it. **Built** 2026-11-07.
3. Cables: families, roll, the cable mesh, snapping ends to sockets, reading LDCad cables.
   3a (PF extension wire between two sockets), 3b (9V wire), 3c (fixed device cables, PF and
   PF 2.0), 3d (the twist ring on cable points) and 3e (reading LDCad `PATH_*` cables) **built**
   2026-11-07.
4. Controllers: data, the electric graph from cables, the handles on the parts and the Play-pane
   cards, `CONTROL` lines, examples (a 9V regulator train, a PF box with a motor). **Built**
   2026-11-07.

Each step builds and runs; help.ron and the help topics ship with it.

### Step 1 as built

- `Track::rate` (`kb_sim::timeline`), `rate=` on `TRACK` lines, `Track::speed_at`.
- `kb_app::play_ui`: the Play tab. The Timeline dock pane is now titled **Play**; its tabs are
  *Play* and *Advanced · Timeline* (`timeline_ui::State::advanced`, not saved between runs).
- A knob being dragged plays at once through `Act::live` (the model's timeline, no undo step);
  letting go writes it (one undo step, "Turn knob"). Scroll, ‹ ›, double-click and Stop all write
  at once.
- Theme: `reverse`, `reverse_dim`, `accent_dim`.
- Script action `tlrate:N:R` for tests and clips.
- After trying it (2026-11-07): each card has its own play/pause (`Track::paused`, not saved:
  a paused track holds its part still). With nothing playing, a card's play runs only it (the
  others are paused) and the big button shows ▶ to let the rest join in, without starting the
  run again; pausing the last one running stops the run. The
  knob turns 1:1 with the pointer's angle round it, snapping to the stops, with a tick per stop;
  the gap at the bottom never flips it from one end to the other. The on/off tick is only on the
  Advanced tab now.
- Help: a new `play` topic; `timeline`, `simulate` and `build-play` say where the timeline went.
- Not done: a help clip for `play` (record one with `--record-clips` once a recipe exists);
  checked on Windows only.

### Step 2 as built

- While a tube's, hose's or flexible axle's points are edited, the point last clicked, dragged
  or added (`ModelView::point_focus`) carries the Move tool's three arrows (`gizmo::arrows`). An
  arrow dragged is an end drag locked to that model axis (`curve_end::AxisLock`): on the app's
  grid (`Grid::land`, as the Move tool), Ctrl off it, Shift a tenth of the travel; a point in a
  hole comes free. The banner shows the axis and how far. After the tube is rounded, the arrows
  stay on the point moved.
- After trying it: `R` swaps the arrows for the Rotate tool's rings (`gizmo::rings`, `G` back);
  a ring turns the point's `dir` about its axis, measured where the pointer's ray meets the
  ring's plane so it turns 1:1 (edge on: sideways travel), on the grid's turn step. A point keeps
  its own `dir` when moved by an arrow. `Delete` with a point clicked takes it away
  (`delete_focused_point`; it and the double-click share `write_points`). Scripts `pointrings`,
  `pointarrows`.
- Bézier handles (asked for after trying it): the clicked point shows a line through it along its
  way with a square tip each side (`point_handle_tips`), each tip at the point ± way × weight ×
  the path's handle scale × its span's chord (the knot next to an end being where its straight
  run ends), as `Middle::sample` builds the Bézier. Dragging a tip (on the plane facing the
  camera) sets the way and that side's `in`/`out` weight (0.05 to 10): "Shape point". Script
  `pointhandle:K:S`.
- Dragging the diamond itself is unchanged (snaps into holes and clips, else free on the view's
  plane). The twist ring is for cables (step 3).
- Script: `pointaxis:K:A` takes point K's arrow A (0 X, 1 Y, 2 Z) at the point; then
  `enddrag:x;y` / `enddragat:x;y;z` and `endrelease`.

### Which runs the model (after trying it)

- `Timeline::keyed`, saved as `use=timeline|knobs` on the `TIMELINE` line (written whenever
  there is any timeline line). The Play tab means the knobs: each track steady at its own speed
  (`Track::own_speed`: a motor's rated, a part's 30) times its knob, keys kept but not played
  (`Timeline::speed_of`); the Advanced tab means the keys times the knob. Switching tab writes it
  (one undo step). Read without `use=`: a model with timeline lines uses the timeline (models from
  before the Play tab), one without uses the knobs. A run stops at the end only with the timeline
  in use and not looping (`Timeline::stops`).

### Step 3a as built

- **Sockets are part data**: `Feature::Electric { sockets, cable }` in `data/parts/*.ron`. A
  socket is the seated plug's pose (`at`, `rows`), its `system` (`Pf`, `NineV`, `Pf2`) and the
  `turns` a plug fits in, about its middle (`pivot`, default 0). A PF plug sits on the 2 × 2 stud
  grid like a brick, either way round (`turns: 2`); on the IR receivers (58123, 58123p01) and the
  polarity switch (61929) only wire-out-front (`turns: 1`), since turned round its wire housing
  runs into the part. Filled in: the plugs 58124c01/c02 (plugs stack), battery boxes 58119, 84599,
  64228c01, IR receivers, polarity switch. The measurements (socket poses, cable exits of every PF,
  PF 2.0 and 9V device, cross-sections) are in the shared session notes, `electric-sockets.md`.
  One correction to them: a reversed PF plug turns about its middle, not about x = 8.5 between
  its contacts (that put it 17 LDU off the stud grid).
- **`pf_cable`** in `flex.ron`: cut, `fit: Plug(Pf)`, `twist: true`, a 58124c01 at each end (the
  wire leaves the plug at (30, 7, 0) along +X, its flat across the plug's Y), body our own
  `data/donors/kb-pfcable-seg.dat` (four wires r 1.75 × 1.365, 10.9 wide, 3.5 thick as the plug's
  stub), `max_cut` 1250 (8871, 50 cm).
- **Twist**: `CurveEnd.up` (`up=` on the end line) is the plug's top; `CurvePath::twisted_to`
  rolls the path evenly from the first end's up to the last's, the shorter way round.
- **Cable** (`Shift+C`, script `cable`) on two selected parts: the nearest pair of free sockets
  (a plug seated on one takes it), each turned so its wire leaves toward the other part. The
  banner gives the length and which extension wire (8886 20 cm, 8871 50 cm) it is cut from. Points
  edit as a tube's (**Edit cable**). The ends have no rings: a plug's end would snap into a hole.
  To move a plug, add the cable again.
- **Our donors go in the model**: a curve whose family uses one of `data/donors` (embedded with
  `include_str!`, `curve::DONORS`) writes it as an MPD member next to its `kb-c1.dat`, so other
  programs draw it; `Block::subfiles` follows members into members, so taking the cable off
  removes the donor when nothing else uses it.
- **Known gaps**: the donor is not in the library, so the ribbon is placed as short straight
  pieces, not bent like a library body. The member's title reads `~pf_cable cut to …`.

### Step 3b as built

- `CurveKind::Cable(PlugSystem)`: the Cable action (`CurveKind::CABLE`) takes the system both
  selected parts have free sockets of, PF first (`curve_ui::resolve`); its family is `pf_cable`,
  `9v_cable` or (later) `pup_cable`. The wire leaves a 9V plug at (17, 4.5, 0) along +X
  (`curve_ui::wire_exit`).
- **`9v_cable`** in `flex.ron`: the plug pair at each end (6625c01, 2727ac01 16 under it, as LDCad
  pairs them), the twin round wire from our own `data/donors/kb-9vcable-seg.dat` (two wires r 1.5,
  5.8 wide, 3.0 thick), twisting like the PF ribbon. `max_cut` 2000.
- **9V sockets** (`Electric`, `NineV`, 4 turns): battery box 4760c01 and its printed versions
  (five seats along its 2 × 6 studs), speed regulator 2869c01/c02, Mini-Motor 71427 (recessed
  top), Technic motor 74569/74569p01 (three seats under it, studs up: derived, not measured), the
  micromotor u9384c01 (under it), and the plug top 6625c01 (plugs stack).
- A seated plug covers a 2 × 2: another plug within 39 LDU across at the seat's height takes
  the socket, so overlapping seats on the 9V battery box are not offered twice.
- Not done: the banner names no 9V lead (their lengths are not known here).

### Step 3c as built

- `CurveKind::Lead(PlugSystem)`: a device's own wire, fixed to it at the first end, its plug on a
  socket at the other. Families `pf_lead` (58124c01 at the end only, PF ribbon) and `pup_lead`
  (23816c01 at the end, our own round-ish `kb-pupcable-seg.dat`). The Cable action tries
  Lead(Pf), Lead(Pf2), Cable(Pf), Cable(NineV), first that finds a pair (`curve_ui::resolve`).
- `FixedCable` (`Electric.cable`) on the PF motors, lights, sensors, servo, train motor, and on
  the Powered Up motors and sensors: where the wire leaves the part (from the 58124s03 / 23816s01
  stub in the LDraw part), which way, and the ribbon's thin side. `length` is 0 = not known.
- Powered Up hub ports (`Pf2`, 1 turn: keyed) on 28738, 22127, 26910.
- A device's wire was cut to its path at first; it now has a fixed length (see cable-parts.md). No PF 2.0
  extension wire (none exists); `pup_cable` is unused.

### Step 3d as built

- `Guide::Point.up` (`up=` on a `point` line): on a twisting family, the way the flat side faces
  at that point. `CurvePath::twisted_through` rolls the path piecewise evenly through each keyed
  point to the far end's plug, each the shorter way round from the one before
  (`twisted_to` is the one-key case). Tubes and hoses ignore it.
- The twist ring: on a cable's clicked point, an orange ring about the way the path runs there
  (`gizmo::twist_ring`, axis `TWIST_AXIS` = 3), next to the arrows or rings. Dragging it turns
  the point's up from the way the flat side faced (`AxisLock.twist`, about `AxisLock.about`), on
  the grid's turn step; undo "Twist cable". Script `pointaxis:K:3`.
- A point keeps its up when moved by arrows, into a hole, or let go of a moved part.

### Step 3e as built

- `kb_editor::ldcad_path::parse`: a member's `CONTENT [type=path]`, `PATH_POINT`s (bezier only;
  the way along is the frame's −Y, as LDCad's templates have it), `PATH_CAP`s and the skin's
  donor, up to its `GENERATED` fallback.
- **Make cables editable** (`ldcad_cable_ui`, action and command `convert_ldcad_cables`, script
  `ldcadcables`): every `1` line in the main file placing such a member whose caps are a plug at
  each end (58124c01/c02 PF, 6625c01 9V with its 2727ac01) or a device with a `FixedCable` and its
  plug (PF, Powered Up 23816/23816c01) becomes our `pf_cable`, `9v_cable`, `pf_lead` or
  `pup_lead`. A plug end on a top-level part's socket (wire exit within 0.5 LDU, same way) goes
  `on` that part; else it is free where the plug was. A device cap (LDCad's device templates
  keep the motor in the path) becomes a part line of its own with an id, the lead's first end on
  it. Inner points (not on an end's exit) become guide points with their way. One undo step;
  members nothing else uses are removed.
- Not done: LDCad's `prevYRoll`/`nextYRoll` (the wire rolls evenly between plugs); cables in
  submodels; caps we don't know (light wire ends, hubs) stay LDCad paths; writing LDCad lines
  back. Checked headless on hand-written fixtures in LDCad's syntax, not on a model saved by LDCad.

### Step 4 as built

- **Data**: `PowerTable::controllers` in `data/power.ron` (`ControllerPart`: LDraw parts, power
  unit, `ControlKind::Switch` or `Dial(n)`). PF AA box 58119 and AAA box 64228c01 (both a
  three-way switch: 88000's speed wheel is treated as one for now), rechargeable 84599 (8878,
  `Dial(7)`; its unit is now PWM), the 9V battery box 4760c01 and its prints (switch), the 9V
  speed regulator 2869c01/c02 (`Dial(6)`). The sockets are the parts' existing cable sockets (step
  3), not a new table.
- **The graph** (`kb_sim::controls`): cables' ends (`CURVE` blocks of a wire family) join the parts
  they sit on into nets (union-find; a plug stacked on a plug is the same net). Each controller
  runs the motors in its net. `Controls` is found when the mechanism is built
  (`Model::controls`); `Timeline::wired` (motor → −1…1) drives those motors and skips their tracks.
  With *Real motors*, each wired motor gets a `POWER` line on its controller's unit.
- **Setting** (`ModelView::set_control`): the motors change at once (also in a ball run); nothing
  is written (see the change in §2), and a mechanism rebuild keeps the settings by part id.
- **UI** (`kb_app::controller_ui`): a card per controller first in the Play tab (switch buttons,
  or the dial with ‹ › and scroll, the motors it runs); a ◀ setting ▶ handle at the part in the
  view in Simulate. Hovering either lights the part up. A wired motor's knob card is hidden.
  Script action `control:K:S`.
- **Examples**: *9V speed regulator* (regulator, 9V cable, Mini-Motor 71427 with a gear) and
  *Battery box and motor* (AA box, M motor on its own lead, an axle and gear).
- Not done: the 9V train is a regulator wired to a motor by cable (no track pickup or train
  motor on rails); the PF polarity switch passes power through (not a control yet); the IR
  receiver; worked pieces on the parts themselves (the dial turning, the switch sliding), which
  waits for the split part models; the handle is drawn at the part's origin. Checked headless:
  speeds at each setting (ideal), the Real-motors power lines, the card and handle rendering, the
  script action writing the line.

## 5. Open questions for the user

Answered 2026-11-07:

- Play design: **C**, a knob per track.
- Backward: **the drives turn the other way**; no rewind.
- Controllers: **worked on the model** (turn the dial, press the buttons, slide the switch on the
  part), and **highlighted in the Play pane**. Fredrik models the parts with their moving pieces
  later.
- Cables: **PF extension, 9V, PF 2.0 / Powered Up, and reading LDCad cables**.

## 6. Not tested here

Built and run on Windows only; macOS and Linux need a run of the same steps.
