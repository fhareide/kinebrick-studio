# S12 — Editor: document, snapping, tools (`kb_editor`)

## Purpose

A building workflow that is fast for Technic. **Connection-first snapping** (decision D17) is the
default, and the editor is mechanism-aware, so edits keep machines valid and parts can be posed by
driving them.

Built in stages by `docs/plans/editor.md` (E0–E5, G1–G3, D1, T1–T2, helpers H1–H4), which amended
this spec where noted.

## 1. Document model (`kb_editor::EditDoc`)

*Amended by the editor plan (decision 2): there is no separate document model.* The documents are
the parsed LDraw files themselves (`kb_ldraw::Document`: the model, its MPD members and the local
files it references), and an edit is a command on their lines.

- `EditDoc` holds the documents and a `LineId` per line, stable for the session: a line keeps its
  id while it moves, changes or shifts in its file.
- Unchanged lines stay byte-identical. New text is appended to the document's source and the line's
  span points at it, so the writer copies it verbatim (a moved line keeps its number style) and a
  line taken out and put back keeps its original bytes.
- A part's identity is its placing lines (submodel lines down to its own) plus a piece number for
  split assemblies (`InstKey`). The app carries selection, meshes and renderer slots across edits
  by these keys.
- An `!KINEBRICK ID` line is written only when something refers to the part (connection overrides).
- `0 FILE` and `0 NOFILE` lines can't be inserted, changed or removed, and inserted lines land
  inside their file.
- **Submodels are linked instances**: editing a submodel updates every instance, as in Studio. For
  mechanics, the simulation flattens instances into world parts. Outside a submodel, an instance
  moves, copies and deletes as one unit; double-clicking enters it in context (the rest of the model
  dimmed and locked, a breadcrumb, Esc leaves), and *Make unique* turns one copy into its own
  submodel. *As built (E5):* entering goes one level per double-click; helpers are not put in
  inside a submodel.
- Groups and named selections are saved (`!KINEBRICK GROUP`), with a pivot each.

## 2. Commands and undo

- Every mutation is a `Command` on one file's lines: `InsertLines`, `RemoveLines`, `ReplaceLine`
  (transform or colour) and `SetEol`. Applying one returns the commands that revert it exactly. A
  set of connection overrides (and placement fixes) is one transaction of these.
- **One undo stack** for every edit (`Editor`). A continuous drag is one entry: its steps share a
  merge key and fold into the open entry until it is sealed. A transaction that fails part-way
  changes nothing. *Amended:* hiding is on the stack too, as a step with no commands
  (`Editor::hide_step`, §3).
- Each command emits a `ChangeSet { added, removed, moved, recoloured, intent }` by line. This
  drives the scene rebuild and render sync now, and the incremental connectivity update (S04 §8)
  and sim invalidation (S10 §5) later.
- New lines go at the end of the file being edited, as LDCad does: before the app's connection
  overrides and an MPD's `0 NOFILE`. Steps are left alone for now.
- Saving keeps the undo stack; undoing past a save makes the model edited again.
- Autosave every 60 s to `cache_dir()/autosave` as a recovery copy, offered on the next start. It
  never touches the user's file.
- Headless: `--edit-script <file.ron>` runs commands (insert, remove, move, drag, rotate, recolour,
  undo, redo), then saves or, with `--screenshot`, renders.

## 3. Selection

*Amended:* an explicit **Build / Simulate** switch. In Build nothing runs: the mechanism sits at its
rest pose and clicks select or place. Simulate is drive drag, play and balls. A new model opens in
Build, an opened one in Simulate.

- Click selects; Shift adds; Ctrl toggles; box select with a depth-aware mode (front-most only, or
  all). *As built:* a drag from empty space in Build draws the box; it takes the parts seen in it
  (the pick ids read back for the box), or with Alt held at release every part whose origin is
  in it.
- **Select attached assembly** through rigid joints (`A`), or **connected** through every joint
  (`Shift+A`).
- **Select rotating train**: from a cluster, follow revolute joints and couplings.
- Select by colour, by part, or both. Invert.
- Select **islands**: Studio-style "detached sections" built from the graph.
- Hide, lock and ghost (`H`, `Ctrl+H`, `G`). Isolate the selection. *As built:* Blender's keys for
  hiding: `H` hides the selection, `Shift+H` the rest, `Alt+H` shows all (view only, not saved);
  the hose moved to `Ctrl+H`. Lock and ghost are not built. Each change of the hidden parts is one
  undo step, as in Blender: it clears redo and does not count as an edit, and undoing `H` selects
  the parts again. A step holds instance indices: the stack only reaches it with the documents as
  they were. While a helper is open a hide is not a step (Esc takes the helper off by undoing its
  entry). The panels' own Undo buttons pass hide steps to reach the last edit. An undo or redo that
  moves or recolours a hidden part keeps it hidden and says so. The Parts pane shows hiding as an
  eye on each row (part, submodel, helper, build step): open, dimmed when only some of what the row
  places is hidden, struck through when all of it is. A click hides what is showing, else shows it,
  as one step. A row is a line, so it covers every copy of a shared submodel.

## 4. Transform tools

- Gizmo with translate/rotate/scale axes. Scale is applied only to scalable connectors such as flex
  and axle-length placeholders, never to parts. *As built (E4):* move arrows and rotate rings on the
  selection (the Move and Rotate tools); no scale handles yet.
- Grid presets (LDCad and Studio ideas):
  - **Technic**: 10 LDU move (half stud), 45° rotation (*as built*; 90° is two steps);
  - **Fine**: 1 LDU, 15°;
  - **System**: 20 LDU XZ / 8 LDU Y, 90°;
  - **Free**;
  - *As built:* **Custom**, steps typed in the toolbar's Grid menu.
- *As built (E4):* moves and turns land on the grid by default and Ctrl moves freely; along a model
  axis the part's coordinate lands on the grid. `[` and `]` step through the presets.
- Rotation-step expressions are allowed, e.g. `asin(0.8)` for a 3-4-5 triangle, or `atan(1/2)`
  (*as built:* in the Custom turn step).
- A relative grid aligned to the selected part, or to 3 picked points. *(Not built yet: E4 left it
  out; G or R locked to the part's own axis covers the common case.)*
- Exact value entry by typing a number while dragging (Blender-style), or in the property panel.
- A Studio-style hinge tool is replaced by mechanism-aware posing (§7). For static parts, a
  "rotate around this connector" pivot is available via Tab cycling (§5).
- **Overlap** (*amended*): a toggle, on by default. A colliding drop is not refused: it slides to
  the nearest pose that doesn't collide (the next valid stop along the matched connector's axis, or
  the next-best candidate), shown by the ghost. If nothing nearby fits, the ghost turns red and the
  part drops where it is. *As built (E4):* checked with the Low LOD collision world while a part
  follows the pointer (not during G, R or gizmo moves). Parts it connects to at that pose don't
  count. The candidate ranking has no collision penalty: the check runs after ranking.

## 5. Connection-first snapping (`kb_editor::snap`)

**While dragging a part or assembly (the "moving set"):**

1. Take the moving set's **free connectors**, the ones not matched inside the set, in world space at
   the cursor's proposed pose.
2. Query the S04 connector spatial index near the cursor ray hit (radius ≈ 2 studs) for compatible
   counterparts: by gender, by profile using the S04 §3 fit table, and by family.
3. For each candidate pair (moving connector `m`, fixed connector `f`), compute the **snap pose**:
   - align axes;
   - choose the insertion depth: the nearest valid stop (cap, collar, or an end aligned to the
     hole), or a slide step if sliding is allowed;
   - for keyed shapes (axle, square), snap the rotation around the axis to the nearest key angle
     (90°). For round shapes, keep the current roll, snapped to the rotation grid.
4. **Score** each candidate:
   - distance to the cursor, in screen space;
   - how many **other** connectors also match at that pose (multi-pin fits, such as a beam lining up
     on 2 pins, score much higher);
   - a collision penalty: proxy intersection against neighbours, via the S08 §8 checker;
   - a preference for the **grabbed connector** (*amended*): the connector nearest where the part
     was grabbed, or a per-part default from the palette, is the default handle.
5. Show the best pose as a ghost preview, with the matched connectors highlighted. **Tab** cycles
   candidates; **Shift+Tab** cycles which connector on the moving part is the "handle". Arrow keys
   rotate around the active connector axis in key or grid steps.
6. Drop: commit. The graph updates incrementally, and the new joints flash briefly (green for rigid,
   blue for revolute).

**Gears:** when the moving part has gear features, also query gear features nearby.

- If the axes are parallel and the centre distance is almost right, offer snaps that place the
  gear's hub connector on a nearby axle **and** satisfy the mesh distance.
- Auto-rotate the gear about its axis to the valid tooth phase (S04 §6). This gives "place a gear
  next to a gear and it meshes".

**Fallback:** with no candidates within the radius, use plain grid placement on the working plane,
which auto-switches with view angle (an LDCad idea).

Performance: candidate evaluation is under 1 ms for a typical moving set (≤ 50 connectors), using
the fixed-point maths from S04.

## 6. Part bin

*Amended:* a bottom dock with a category list, a search box and a thumbnail grid, and a colour
swatch strip at its right end. The categories are a Technic-first tree in `data/palette.ron` (rule
filters over category, description words and keywords), with an *LDraw* sorting of the raw
`!CATEGORY` values. Thumbnails are the Low LOD mesh rendered into 64 px tiles of a GPU atlas, only
for tiles on screen, cached on disk and tinted when drawn. Parts without connectors get a badge.

- Search (S01 §Search): number, words, the size pattern `1x9`, `!negation`.
- **Technic-focused categories**, from our metadata: Beams (straight, bent, thick, thin), Pins,
  Axles (by length, coloured by length as LEGO does), Connectors, Gears (by tooth count and kind),
  Motion (turntables, diffs, worm, racks, clutch), Electric (motors, batteries, hubs, receivers,
  cables, switches), Flex (chains, treads, bands, strings, hoses), GBC (balls, bins, ramps), Panels.
- Favourites, recent, a "parts in this model" bin, and custom bins with rule filters.
- Thumbnails are rendered by S11 in the background, using a per-part default orientation hint (S03
  `hints`), and cached.
- **Find compatible**: for the selected free connector, list parts that have a mating connector
  (Studio's "find compatible", here derived from connector profiles).

## 7. Technic tools

| Tool | Behaviour |
|---|---|
| **Drive-to-pose** | Grab any moving part (crank, gear, lever) and drag. The S05 kinematic solver moves the whole mechanism consistently (`Mechanism::pose_to`), and a release commits all body poses as one command. This replaces Studio's hinge tool and LDCad's Lua posing |
| **Spin test** | Pick an axle, scroll the wheel to rotate it, and watch everything connected follow. The ratio to every other axle is shown |
| **Gear helper** | *Amended (plan G1–G3):* gear snapping with tooth phase and a live ratio overlay; suggestions from one selected gear (*Seated* on a free axle nearby, or *Free* at spacings standard parts can build, with the support that holds them); a target-ratio helper between two axles or as a free list |
| **Chain helper** | Select sprockets to create a chain path (S09). Link count, plus an "adjust to fit" suggestion |
| **Axle length helper** | Show the needed axle length through a stack of selected holes, and place the correct axle |
| **Triangle helper** | For two selected beams with free pin holes, compute the angle that closes a triangle (law of cosines), and rotate to it |
| **Templates** | Editable multi-part presets: motor + battery box + switch + cable; a differential with bevel gears; a 2-gear reduction; a GBC input/output bin. A template is a submodel with its intent metas |
| **Mirror** | Mirror the selection across a plane. Use a mirror-pair table from our metadata (`hints.mirror_of`) for left/right parts, and correct the matrices so they are not mirrored |
| **Stability check** | Show the centre of mass against the support polygon, for free-standing modules (a Studio idea), using S02 masses |
| **Connection report** | List loose parts (not attached), free DOFs without drivers, and unmatched connectors in contact (near misses within 1 LDU, which usually mean placement errors) |

## 8. Keyboard-first

There is a command palette (`Ctrl+K`) for every action. Every tool has a rebindable key, and the
bindings are stored in `settings.ron`. Default keymap presets: "Kinebrick Studio", "LDCad-like" and
"Studio-like".

*As built (E4):* the keymap covers the app's commands and tools (*Settings › Keys*). The changed keys
are stored in their own `keymap.ron` beside `settings.ron`, holding only what differs from the
default. There is one default, Studio-like with Blender's G and R; the other presets are not built
yet. The keys inside a running tool (G/R axis locks and typed values, Tab and the arrows while
placing, `[ ]` in the chain, band and curve tools) stay fixed. The `Ctrl+K` palette lists the
actions that fit the selection.

## Tests

- Snapping golden tests: scripted drags (from part P at pose X, near target T) end at the expected
  pose and joints. There are 40 cases covering pins, axles, gears with phase, and multi-pin beams.
- An undo/redo property test: random command sequences, then undo all, give the original document
  bytes.
- Drive-to-pose: dragging the crank of `link_4bar` to 90° places the rocker at the analytic angle
  ±0.01°.
