# Plan: the model editor (Studio-style building)

Status: **approved as written (2026-10-25)**. **E0–E4 built (E4 2026-10-27): the milestone *build a model from
scratch* is done**; E5 (submodels in context) built 2026-10-28. Spec: S12 (editor),
which this plan builds in stages and amends where noted (§ *S12 changes*). Related: S09 (flex
parts, for the helpers), S13 (file format), the joint editor (`joint-editor.md`).

## Where we start

- **Edits only move lines today.** `kb_mesh::edit::PendingEdits` rewrites type-1 transforms and
  keeps every other byte. `ModelView::set_docs` re-flattens the scene but refuses an edit that
  changes which parts exist, then rebuilds connectivity, the mechanism and the problems from
  scratch on a worker thread.
- **Connector data is mostly free.** Connectors sit on Technic primitives (`peghole`, `axlehole`,
  pin halves, `stud`) and parts inherit them through the reference tree
  (`PartDataStore::resolve`); the 90 files in `data/parts` add or correct the rest. Gear features
  and the mesh rule are in `kb_partdata` / `kb_connect::gears`. `kb_connect::matching` finds
  contacts on a spatial grid, and `snap::placement_check` already proposes small moves that close
  near misses.
- **The library index** has each file's `!CATEGORY`, description and keywords, and
  `kb_ldraw::search` handles numbers, words, `1x9` and `!negation`.
- **Undo** exists twice: the placement fixes' history and the Connections panel's.
- The only gizmo is the ball pour box editor (`setup_editor` in `main.rs`).

## Decisions

1. **Build S12 in stages**, amending it where we differ.
2. **Edits are commands on the LDraw line list** (insert, remove, replace lines in
   `kb_ldraw::Document`), not a separate document model. Unchanged lines stay byte-identical.
   Part ids live in memory per session; an `!KINEBRICK ID` line is written only when something refers
   to the part.
3. **An explicit Build / Simulate switch.** In Build nothing runs: the mechanism sits at its rest
   pose and clicks select or place. Simulate is today's app (drive drag, play, balls). A new model
   opens in Build, an opened one in Simulate.
4. **First milestone:** New model; the palette with search and categories; placing with pin, axle,
   hole and stud snapping; select, move, rotate, delete, copy/paste, undo/redo; select attached
   assembly (`A`); save.
5. **Palette:** a bottom dock with a category list, a search box and a thumbnail grid. The
   categories are a Technic-first tree in `data/palette.ron` (rule filters over category,
   description words and keywords), with an *All LDraw* branch of the raw `!CATEGORY` values, plus
   *Recent*, *Favourites* and *In this model*.
6. **Colour:** new parts get the current colour, picked from a swatch strip at the right end of the
   dock (recent colours plus the full `LDConfig` picker). Recolouring the selection is one command.
   A paint-bucket tool comes later.
7. **Snapping:** S12 §5, with the grabbed connector as the default handle (the connector nearest
   where you grabbed the part, or a per-part default from the palette). Tab cycles candidates,
   Shift+Tab the handle, and the arrow keys roll around the active axis. With no candidate, the
   part goes on the grid on a working plane. Parts without connectors get a badge in the palette.
8. **Transforms:** dragging snap-moves. A gizmo (arrows and rings) does exact moves on the S12 grid
   presets (Technic: 10 LDU, 90/45°), typed values work while dragging, and the keys are
   Studio-like by default and rebindable in `settings.ron`. Orbit and pan stay as they are.
9. **One undo stack** for every edit, with a continuous drag as one entry. The two existing
   histories become commands on it.
10. **New lines go at the end of the file being edited**, as LDCad does: before the app's `!KINEBRICK`
    override block and an MPD's `0 NOFILE`. A paste keeps the copied lines' order. Steps are left
    alone for now.
11. **Submodels, Studio-style:** outside a submodel, an instance moves, copies and deletes as one
    unit. Double-clicking enters the submodel in context: the rest of the model is dimmed and
    locked, a breadcrumb shows where you are, and Esc leaves. Edits there change every copy (a
    banner says how many). *Make unique* turns one copy into its own submodel. *Make submodel*
    (Ctrl+G, asking a name) and *Release submodel* (Ctrl+U) are Studio's Create and Release:
    parts stay where they are; a released copy of a repeated submodel gets ids of its own.
12. **Overlap:** a toggle, on by default. A drop that collides is not refused. It slides to the
    nearest pose that doesn't collide: the next valid stop along the matched connector's axis (pin
    depth, axle slide step), or else the next-best candidate. The ghost shows where the part will
    land. If nothing nearby fits, the ghost turns red and the part drops where it is.
13. **Thumbnails:** the Low LOD mesh rendered into 64 px tiles of a GPU atlas, only for tiles on
    screen and a few per frame. They are cached on disk as small PNGs keyed by library key and
    part, and tinted to the colour when drawn. A zoom slider can re-render visible tiles larger
    later.
14. **Saving:** New gives an untitled model; the first Save asks for a `.ldr` name. Once the model
    has a submodel, Save asks to switch to `.mpd`. Opened models keep today's save in place (after
    asking) or *Save copy*. Every 60 s an autosave goes to `cache_dir()/autosave` as a recovery
    copy, offered on the next start. It never touches the user's file.
15. **A new `kb_editor` crate** holds the document commands, undo, selection, snapping and the
    palette index. It has no UI and is tested headless. `kb_app` keeps only the egui panels and
    viewport input.
16. **Live data while building:** snapping uses an editor-owned connector index, updated by each
    command, so it is instant. The full graph, the mechanism and the Problems list rebuild in the
    background after a short pause, with an *updating* marker.
17. **Gears get the most help** (after the milestone):
    - gear snapping with tooth phase;
    - a live ratio overlay, relative to the driver (motor or crank), or else to an axle you mark
      as the input;
    - suggestions from one selected gear, *Seated* or *Free*: Free shows only spots that standard
      parts can build, and offers the support that holds them;
    - a target-ratio helper, between two axles or as a free list.
18. **Order after the milestone:** submodel editing → gears → drive-to-pose → find compatible and
    axle length → selection extras → chain/conveyor → springs → elastics → actuators. The helpers
    are outlines here, and each gets its own design round when we reach it.

## Stages

Each stage ends checked by tests and a `--ui-screenshot` or a headless run on a **scratch copy**,
never the user's model.

### Milestone: build a model from scratch

**E0 — Edit commands and one undo stack (`kb_editor`).** *Built.* As built: the commands are
`InsertLines`, `RemoveLines`, `ReplaceLine` and `SetEol` (an append after an unterminated last
line); *SetOverrides* is a transaction of these (`lines::apply_pending`, which also takes the
placement fixes). New text goes on the end of the document's source so lines keep their bytes.
Instances are matched across edits by their placing lines (`InstKey`), not by index arithmetic.
The top bar has Undo and Redo (Ctrl+Z, Ctrl+Y / Ctrl+Shift+Z); saving keeps the stack. `0 FILE`
and `0 NOFILE` lines are protected (found by the random-sequence test).
- `EditDoc` wraps the loaded `Vec<Arc<Document>>`. The commands are `InsertLines`, `RemoveLines`,
  `ReplaceLine` (transform or colour) and `SetOverrides` (the joint editor's set). Each one reverts
  exactly and emits a `ChangeSet { added, removed, moved, recoloured, intent }`.
- The undo stack coalesces a drag into one entry. The placement fixes and `set_connections` move
  onto it.
- Re-flattening accepts added and removed instances (`set_docs` refuses them today). Instance
  indices are remapped through the `ChangeSet`, so selection, meshes and renderer slots survive.
- Part ids are stable for the session, and edits never reorder lines.
- A headless `--edit-script <file.ron>` applies commands, then saves or screenshots.
- **Tests:**
  - random command sequences, undone, give the original bytes;
  - insert and remove round-trip through save and load;
  - the existing `kb_mesh::edit` tests still pass.

**E1 — Build mode, selection and the basic commands.**
- The Build / Simulate switch. Build freezes the mechanism at rest.
- Selection: click, Shift adds, Ctrl toggles. Select attached assembly through rigid joints (`A`)
  or through every joint (`Shift+A`), from the graph.
- Delete, copy, paste (at the cursor, in snap mode, once E3 exists), duplicate.
- *File → New*. Saving and autosave as in decision 14.
- **Tests:** the commands in headless scripts. Delete then undo is byte-identical.

*Built.* As built:
- `kb_editor::ops`: a selected part edits as its outermost placing line, so a click on any part
  of a placed submodel selects, deletes and copies the whole placement. Delete also takes the
  part's `!KINEBRICK ID`/`NOSNAP` lines and the connection overrides naming that id.
- Copy puts the LDraw lines on the system clipboard; Paste takes the part lines of any clipboard
  text (from this app, LDCad or Studio) to the end of the main file. Until E3 places at the cursor,
  each paste lands one stud further along X, and Duplicate (Ctrl+D) copies the selection one stud
  along. The pasted parts become the selection.
- New models open in Build, opened ones in Simulate. In Build the side panel shows a Build section
  (selection, Delete, Duplicate, Copy, Attached) instead of the mechanism and balls; Play, Run
  motors, Drive and the ball buttons switch to Simulate. Ctrl+A selects all, Esc none.
- Top bar: New (Ctrl+N), Open (Ctrl+O), Save (Ctrl+S: in place after asking; an untitled model or
  a Studio archive asks for a name), Save as… (Ctrl+Shift+S; `.mpd` suggested for a model with
  submodels; the model then goes by the new name).
- Autosave: `kb_app::autosave` writes the main model (and edited referenced files) every 60 s
  while there are unsaved changes, removes the copy once nothing is unsaved, and offers copies
  left behind at start (Recover, Delete the copy, Later). Recovery restores the main model only;
  the recovered text counts as unsaved changes against the file on disk.
- Test hooks: `--new`, `--build`, `--recover <folder>` and `--ui-actions select:N,attached,
  duplicate,delete,copy,paste,undo,redo,…` (run once the model is ready, printing the selection),
  for `--ui-screenshot` checks. Edit scripts gained `Delete` and `Duplicate`.
- Not yet: box select, restoring the selection on undo, a native save dialog under test.

**E2 — Palette dock.**
- A palette index built from `Library::entries` and `data/palette.ron`. Search goes through
  `kb_ldraw::search`.
- Recent, favourites and in-this-model; favourites are saved in `settings.ron`.
- The colour strip.
- The thumbnail atlas (decision 13).
- The *no connectors* badge.
- **Tests:**
  - rule-filter unit tests (every Technic beam is in Beams; pins aren't in Axles);
  - thumbnail cache hits;
  - a screenshot of the dock.

*Built.* As built:
- `kb_editor::palette` builds the tree from `data/palette.ron` (rules over the header category,
  the description's start and words in description and keywords, in the search's normal form)
  plus *All LDraw* by raw category; parts sort with numbers read as numbers, and patterned and
  sticker variants stay out of the tree (search still finds them). The index builds on a worker
  the first time Build shows the dock.
- The dock (`kb_app::palette_ui`): Recent, Favourites and In this model above the tree; a search
  box; a virtualised grid (only rows on screen ask for thumbnails); the colour strip with recent
  colours and *All colours…*. Click chooses a part (for E3), double-click or *Add to the model*
  puts it at the origin and selects it until E3 places at the cursor. A colour click sets the new
  parts' colour and recolours the selection (one undo entry). Favourites, recent parts and colours
  live in `settings.ron` (`palette`); runs with `--ui-actions` don't save them.
- Thumbnails (`kb_app::thumbs`): a second renderer on the window's device draws the Low LOD mesh
  at 128 px on a transparent background (no key colour, which would show through glass), averaged
  to 64 px with its alpha, a few a frame, and caches each as a PNG
  in `cache_dir()/thumbs` keyed by part, file size and colour. Changed from decision 13: each tile
  is rendered in its colour (tinting would tint the edges and shading too) and kept as its own
  egui texture rather than in one atlas; a new colour re-renders the tiles on screen.
- The worker that bakes thumbnail meshes also looks up each part's connectors: parts without any
  get a struck-through ring (and a line in the tooltip); favourites get a dot.
- Test hooks: `--ui-actions` gained `palette:Gears/Spur`, `search:text`, `add:3648b.dat` and
  `colour:4`.

**E3 — Placing and snapping.**
- The connector index (by gender, profile and family, on the `matching` grid), updated from
  `ChangeSet`s.
- A ghost follows the cursor. Candidate poses come from S12 §5: align axes, insertion stops, keyed
  roll.
- Scoring: screen distance, plus extra matching connectors, plus a bonus for the grabbed handle.
- Tab / Shift+Tab / arrow keys. Grid fallback on a working plane chosen by view angle.
- Dropping commits; new joints flash.
- Dragging an existing selection uses the same path.
- **Tests:** S12's golden snapping cases for pins, axles, studs and multi-pin beams (gears come in
  G1).

*Built.* As built:
- `kb_editor::snap`: the fixed parts' connectors on a 20 LDU grid (`SnapWorld`, built from the
  scene when placing starts, without the moving parts), the moving set's connectors (`Moving`),
  and `candidates`: fixed connectors within 60 px of the cursor (the 24 nearest), every
  compatible pairing with each moving connector, poses with the axes lined up, the orientation
  square to the fixed part and nearest the current one (else the least turn), pushed to stops
  where section boundaries meet (pin half-way, flush) plus 10 LDU slide steps for axles, caps
  respected. Ranked by screen distance plus the handle bonus; the 48 closest are then checked for
  other engaged connectors (30 points each). Duplicate poses count once. `grid_pose` is the
  fallback: the ground grid (10 LDU) on a plane chosen by the view.
- Studs: parts that take studs (the `kb_connect` rule) get virtual anti-studs on their bottom
  face, one per stud cell of the mesh bounds' footprint.
- The app (`view/place.rs`): clicking a palette tile picks the part up; it follows the pointer
  (the ghost is extra instances after the model's) and a click puts it down, with the part still
  on the cursor for the next one; Esc drops it. Ctrl+V and Ctrl+D pick the copies up the same way
  (replacing E1's one-stud offset). Dragging a part in Build moves it and the rest of the
  selection (a part not selected is selected first; a submodel moves whole) and commits one Move
  on release. Tab cycles candidates, Shift+Tab the handle, the arrows turn a quarter about the
  connection. A banner at the bottom of the view says what it snaps to; a green cross marks the
  connection.
- Not yet: the incremental connector index (the world is rebuilt when placing starts: 6,319
  connectors in a 1,278-part model, 2–9 ms a search in a debug build), joint flashes on drop,
  collision checks (E4), paste into a submodel.
- Test hooks: `--ui-actions` gained `pick:`, `hover:x;y`, `click`, `tab`, `roll`, `esc`, `grab:`,
  `drag:` and `release`; scripted runs ignore the real pointer. `KB_SNAP_DEBUG` prints each
  search.

**E4 — Gizmo, grids, keys and overlap.**
- The translate/rotate gizmo on the selection. The grid presets (Technic, Fine, System, Free) and
  typed values.
- A rebindable keymap with a Studio-like default.
- The overlap toggle and resolve (decision 12), using the low-LOD interference world
  (`interference.rs`).
- **Tests:**
  - gizmo moves land on the grid;
  - a colliding drop resolves to the expected stop;
  - with the toggle off, the part drops in place.

*Built.* As built (the gizmo, the pose box, the toolbar and arrow-key turning came first, in
9ad3b15, 2bd2123, 4cbb311 and 8cf7213; the rest on 2026-10-27):
- **Gizmo.** The toolbar's Select / Move / Rotate / Swing tools (`kb_app::gizmo`): Move draws an
  arrow along each model axis, Rotate a ring about each, on the middle of the selection. Dragging
  one is a G or R locked to that axis (`view/transform.rs`): typed numbers are exact, X/Y/Z lock
  (again: the part's own axis; Shift: lock it out), C snaps to connections, P hands a turn to the
  pivot tool. The pose box beside the selection shows and takes exact values. No scale handles:
  nothing in the editor has scalable connectors yet (flexible parts have their own helpers).
- **Grids** (`kb_editor::grid`). Presets Technic (10 LDU, 45°), Fine (1 LDU, 15°), System (20 LDU
  across, 8 up, 90°) and Free, plus Custom: steps typed in the toolbar's *Grid* menu, the turn as
  degrees or an expression (`asin(0.8)`, `atan(1/2)`, `360/7`). Moves and turns land on the grid
  by default and Ctrl moves freely (Studio's way, replacing the earlier Ctrl-to-step). Along a
  model axis the anchor's coordinate lands on the grid, not just the distance moved; along a part's
  own axis the distance goes in whole steps. `[` and `]` step through the presets, also during a
  G or R. Drops onto the floor use the grid's step (Shift and Ctrl still pick 1 LDU, a stud or a
  plate). The grid is saved in `settings.ron`.
- **Keymap** (`kb_app::keymap`). 32 commands (file, edit, selection, tools, grid, overlap,
  helpers, view, play) read their keys from one keymap; the context bar, the right-click menu, the
  action palette, the tool tips and the shortcut bar show the keymap's keys. The default is
  Studio-like (Ctrl+N/O/S, Ctrl+Z/Y, Ctrl+D, Del, Ctrl+A, F) with Blender's G and R; the tools are
  V, M and T (Swing has no key). *Settings › Keys* rebinds them: click a key and press the new one
  (Esc cancels), × removes, + adds a second key, *Default* puts one back; keys two commands share
  are marked. Changes are saved in `keymap.ron` beside `settings.ron` (the AppData folder), holding
  only the commands that differ from the default, so a later default still reaches the rest; a
  command or key it doesn't know is skipped with a warning.
- **Overlap** (decision 12). A toggle in the toolbar (and `O`), on by default, saved in
  `settings.ron`. While a part or selection follows the pointer, each pose shown is checked against
  the model's Low LOD collision world at rest (`interference.rs`, the same world as the sweep;
  `kb_collide::World::first_hit` places the moving set's proxies in it). Parts the set connects to
  at that pose don't count. `snap::resolve_overlap` tries the pose, then the other stops along the
  same connection, nearest first (pin depth, axle slide steps), then the next-best candidates (at
  most 24 poses). The connection cross turns amber when it slid and red when nothing near fits; then
  the set is drawn red and drops where it is. A drop that didn't snap (on the floor) is only
  checked, not moved. Off, it drops where it is shown.
- Test hooks: `--ui-actions` gained `grid:technic|fine|system|free|custom` and `overlap:on|off`.
- **Not done (deferred):**
  - The relative grid (aligned to the selected part or to 3 picked points). A G or R locked to the
    part's own axis covers the common case.
  - Keymap presets beyond the default (S12 §8's "LDCad-like" and "Studio-like"). Also not in the
    keymap: the keys inside a running G or R, placing (Tab, arrows), the chain, band and curve
    tools, Enter and Esc to keep or put back, and the clipboard.
  - The overlap check doesn't cover G, R and gizmo moves (those land on the grid where they are
    put). It skips mirrored parts (a proxy is placed rigidly) and misses a part wholly inside
    another (only crossing surfaces count, as in the sweep). It waits for the collision world: the
    first placing after an edit may drop unchecked while the world builds on its worker.
  - S12 §5's collision penalty in candidate scoring: overlap resolves after ranking instead.

### After the milestone

**E5 — Submodels in context.** Double-click enters, with the dimmed and locked rest of the model,
the breadcrumb and Esc. Edits change every copy, with a banner. *Make unique*, and the `.mpd`
switch on save. **Tests:** an edit inside a submodel used twice moves both copies; *Make unique*
then moves one.

*Built.* As built:
- `kb_editor::ops`: `unit_line_in` / `unit_lines_in` / `instances_of_in` take the entered
  placement (`None`: the model), so a part inside edits as its line one level below it, and only
  the entered copy's instances move while placing (the others follow on the rebuild).
  `child_placement` is the submodel a double-click enters; `copies` counts a file's placements.
  `keys::placement_keys` names a placement by its placing lines' ids, so the entered one is found
  again after every edit, undo and redo (it is left when it goes).
- `ModelView` (`view/submodel.rs`): `entered` (chain and index), `enter`, `leave` (selects the
  placement just left), `leave_to`, `breadcrumb`, `make_unique`. Moves turn their model-space
  change into the file's frame (`local_delta`: `W⁻¹ · Δ · W`); new and pasted parts go at the end
  of the entered file, their transforms taken into its frame. *Turn on pivot* writes the inner
  lines too (`Model::pose_lines(within)`).
- The rest of the model is ghosted and can't be picked; Ctrl+A selects inside only. Helpers stay
  in the main model: inside a submodel they say to leave first. Simulate leaves.
- The bar under the tool strip: the breadcrumb (each level a button that leaves to it), the copies
  (amber when more than one), *Make unique* and *Leave*. Esc with nothing selected leaves one
  level. Only the model's own files are entered, not library models.
- *Make unique* (`ops::make_unique`) copies the file into the placing line's document as an MPD
  member (`wheel-2.ldr`, its `0 Name:` changed), making a plain document MPD content first, and
  points the placing line at it: one undo entry. Its parts get new ids (`p1-2`), as an id names one
  line: overrides among them are repeated for the new ids, and one to a part outside goes over
  when this copy was the nearest, as for a released copy.
- Save: an `.ldr` model that has become MPD content asks once for a name, suggesting `.mpd`
  (not in scripted runs).
- Script actions `enter:N`, `leave`, `unique`; the help clip `submodels`.

**G1 — Gear snapping and the ratio overlay.**
- Gears placed near gears also satisfy the mesh distance and auto-rotate to the tooth phase (S04
  §6, S12 §5). *Built (the tooth phase):* a gear snapped onto an axle beside a fixed gear turns
  about its axle into the gaps (`snap::in_mesh`, kept only when no other connector of the set
  comes out). For models already tooth on tooth, the gear mesh details offer **Turn to mesh**
  (`kb_connect::mesh_turns`): the gear with fewer other meshes turns, then the gears past it along
  the train, each once, as one undo step; a gear held off its axis stays.
- The live ratio overlay: labels at each axle (×3, ×1/5, a reversed arrow), relative to the
  driver, or else to the marked input axle. The pair ratio (24:8 = 3:1) shows by the ghost while
  dragging.
- **Tests:** golden snapping cases with phase; overlay ratios on a reduction train.

**G2 — Gear suggestions from one selected gear.**
- *Seated*: ghost gears that mesh and sit on a free axle or axle hole nearby (a parallel spur, or
  a crossed bevel or worm), each labelled with its ratio. Click to place.
- *Free*: also positions that need a new axle, but only at centre distances standard parts can
  hold. These come from a buildable-spacing table in `data/` (in line on a beam in whole or half
  studs, lattice right triangles such as 3-4-5, known liftarm and half-stud tricks).
  - v1 offers the axle plus one beam or liftarm that holds both axles and ties into the
    structure.
  - Searching supports of several parts is a later step.
- **Tests:** suggestions for a 24t on a beam, Seated and Free; every Free suggestion is in the
  table.

**G3 — Target-ratio helper.**
- You type a ratio, or an output rpm given the motor.
- **Between two picked axles:** trains of 1–3 stages from library gears that fit the distance,
  adding intermediate axles where needed (Free rules from G2). They are ranked by error, then
  stages, then size, and you preview and place them.
- **Free list:** "which gears give 1:5", without placing.
- **Tests:** 1:5 between axles 3 studs apart; an impossible ratio reports the nearest ones.

**D1 — Drive-to-pose in Build.** Drag a crank and the S05 solver moves the mechanism. Release
commits every moved body's line as one command. **Test:** S12's `link_4bar` crank to 90° gives
the analytic rocker angle ±0.01°.

**T1 — Find compatible and axle length.**
- For a selected free connector, the palette filters to parts with a mating connector.
- The axle-length helper measures through a stack of holes and places the right axle.

**T2 — Selection extras.** Box select (front-most or all), islands, select by colour or part,
invert, hide, lock, ghost and isolate (S12 §3).

### Helpers (outlines: each gets its own design round)

> Superseded, together with D1, by `build-helpers.md` (decisions settled 2026-10-26).

Every helper is a **tool**: picks in the view turn into one command that inserts parts and
`!KINEBRICK` intent lines. Parts it generates sit between `!KINEBRICK GENERATED BEGIN/END` and belong to
their intent line. Editing the intent regenerates them, and they can't be edited one by one (they
select as a group, and *Detach* turns them into plain parts). E0's `ChangeSet` and E3's connector
index are what the tools build on.

- **H1 — Chain and conveyor along a path.** Pick sprockets or a path, and the tool writes a `!KINEBRICK
  FLEX` path (S09 §5) with generated links, a link count and an *adjust to fit* hint. It takes in
  the conveyors and chains session's findings.
- **H2 — Springs and shock absorbers.** Two end connectors become a spring part sized to fit, plus
  its intent (S09).
- **H3 — Elastics.** Pick two pulleys or axles to get a band (S09 band families) and a `RATIO`
  coupling.
- **H4 — Linear actuators.** Placement with stroke limits (`LIMIT`) and drive intent.

## S12 changes (made when E0 landed)

- §1: drop the separate `Document` / `kb_model` model in favour of line commands (decision 2),
  and the crate becomes `kb_editor`.
- §3/§4: Build / Simulate switch; overlap toggle and resolve.
- §5: grabbed connector as the default handle.
- §6: bottom dock, `data/palette.ron`, 64 px atlas thumbnails.
- §7: gear helper widened to G1–G3.
- Submodels entered by double-click (decision 11).
