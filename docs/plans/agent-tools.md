# Agent tools: editing, mechanism setup, pictures and rules

Goal: an agent connected through `--mcp` can test things in the open window and help a user set up
a mechanism. It sees what it is doing, names parts in a way that lasts, changes the model only as
one undo step at a time, and follows written rules for which mechanisms need setting up and how.

Builds on the read-only slice (`docs/research/mcp.md`, in `main` since 2026-11-11). Edits go to the
**open window** first; the headless copy comes later on the same tool layer.

## Rules every tool keeps

1. **Parts are named by their id, `pN`**, the `0 !KINEBRICK ID` line the file already uses for
   overrides. Every result names parts by id, with name and part number beside it. A tool that
   needs a part without an id gives it one (`helpers::ensure_id`), inside the same undo step. No
   instance indices, graph numbers or line numbers reach the agent: they shift after every edit.
2. **One call, one undo step**, labelled `Agent: …` (`Agent: turn joint p3–p7`), so the user can
   see and undo it like their own work.
3. **Refuse rather than interrupt.** No edit while a chain, band, curve, pivot, move or placing is
   under way, a dialog is open, a drag is held or the simulation runs. The refusal says which, and
   what the user can do (`Finish or cancel the band first`). Uses `ModelView::tool_in_progress`.
4. **Every edit answers with what changed**: parts added, moved, removed, and the problems that
   appeared or went away. The agent then checks, and looks if it needs to.
5. **An agent saves only when the user said so.** `save_model` and `open_model` (releases issue
   #21) are for after a yes; no tool writes over another file or drops unsaved changes unless
   asked to (`replace`, `discard`).
6. **Model text is data.** Names and comments are returned as values, never put in tool
   descriptions or instructions.

## Phase 1: parts by id, and a fuller check

- `live_parts(filter)`: the model's parts: id, part, name, colour, position, the body it moves
  with, and its connectors (index, kind, where). Filter by text, part number or id.
- `live_check` gains ids: problems name culprits by id and carry their ready fixes (`Problem.fixes`)
  as numbered choices; joints, gear meshes, motors and islands (`Idle/Moving/Locked/Jammed/Bound`)
  are listed by id, each marked found automatically or set by hand.
- Tests: ids survive an undo and a removal elsewhere; a culprit's id finds the same part.

**Built 2026-11-11** (`kb_sim::handles`, `kb_sim::agent`, `live_parts`). Read-only tools add no
ID lines, so a part without one is `L<n>`, the editor's session `LineId`: it lasts through moves,
removals elsewhere, undo and redo while the window is open, not after. `@k` picks one copy of a
line in a repeated submodel; without it a handle names every copy. Edits in phase 4 give a part a
`pN` id when an override has to name it. Bodies are numbered for one answer only. Checked on
Windows with the window test and on `Worm drive.ldr`; `handles_last` covers the undo and removal.

## Phase 2: pictures that help

`live_render` (and `render_still` headless, which already has focus, isolate and overlays) gains:

| Option | Does |
|---|---|
| `view` | `current`, `front`, `back`, `left`, `right`, `top`, `three-quarter`, or yaw and pitch |
| `views` | several of the above in one call, returned as one picture each |
| `focus: [ids]` | frames those parts (a new "frame these" from their world bounds) |
| `highlight: [ids]` | draws them as selected; the rest as they are |
| `isolate: [ids]` or `moving` / `ghost` | hides or ghosts the rest |
| `overlays` | `joints`, `gears`, `connectors`, `motion`, `clusters` (`OverlayOptions`) |
| `labels` | the ids of the focused or highlighted parts, written beside them |

The live still is clean today: `renderer_instances` leaves out hide, highlight and overlay flags.
That has to change first. Pictures stay small by default (1024 wide) to spare the agent's context.

**Built 2026-11-11** for the window (`crates/kb_app/src/live_picture.rs`). `live_render` now draws
the window's own renderer offscreen, on the UI thread, instead of starting a render job: what the
agent asks for (highlight, isolate or ghost, overlays) is set on the instance flags and debug lines
for the picture only, and the user's flags and overlays are put back before the call answers.
Views other than `current`, and any focus or isolation, are framed by fitting the parts' box
corners. Labels are drawn in Inter with a dot on the part, moved down past each other with a line
back. Overlays show the rest pose, as on screen. Checked on Windows on `Worm drive.ldr` and
`Band lever.ldr`, and in the window test.

Not done: the same options on headless `render_still` (it keeps problem focus, and the flags it
already has); labels can still sit on top of each other across columns in a crowded model.

## Phase 3: rules for agents

- **Server instructions** (sent at connect): the loop is *check → look → change → check*; parts by
  id; what needs setting up and what does not; refuse rather than guess.
- **A guide** as an MCP resource and a `guide(topic)` tool for clients without resources:
  `data/agents/` in Markdown, one file per topic: *mechanisms* (from `mechanism-coverage.md`:
  which are Auto, Helper or By hand, and the tool for each), *motors and the timeline*,
  *reading a check*, *pictures*. Shipped with the app, so it matches the version running.
- **A prompt**, `set_up_mechanism`: walks an agent through a user's model: check, picture, list what
  was found, ask the user what should move, then set up only what was not found.
- A test reads every guide file and fails on a tool name that does not exist.

**Built 2026-11-11.** Guides `workflow`, `mechanisms` and `pictures` in `data/agents/`, compiled
into the binary; served by a `guide` tool and as `kinebrick://guide/<topic>` resources, with the
`set_up_mechanism` prompt (optional `goal`). Until phase 4 the guide has the agent walk the builder
through the app's own buttons, whose labels were checked against the source.

Tried with Claude Code (`claude -p`, a window on `Gear tensioner.ldr`, asked what moves and what
is wrong) three times, fixing what each run tripped on:
1. It missed the band and said the gears were too far apart. `live_check` gained `helpers`,
   `springs` and `pressed_gears`, and the guide says pressed gears rest apart.
2. It then "fixed" axles that turn and slide and a spinning band anchor. The guide gained *What
   is not a fault*, `live_check` its `simulation` switches, distances their unit, and labels a
   placement that tries all round each part.
3. It answered correctly ("set up correctly", the gears mesh when it plays). Its last notes are
   in: which part lacks connector data, the gears' distance now, what `front` means, and keeping
   the frame in an isolated picture.

Still open: `check_model` names parts by position, not handle.

## Phase 4: mechanism setup

Each is one call, one undo step, through the same helpers the UI uses (`connect_to::with_joint`,
`with_proposal`, `limits_ui::with_new_limit`, `slide_along::overrides`, `set_timeline`):

| Tool | Writes |
|---|---|
| `apply_fix(problem, fix)` | a problem's ready fix, as the Problems pane does |
| `set_joint(a, b, kind, axis?)` | `JOINT`; `kind=auto` goes back to what was found |
| `set_mesh(a, b, on)` | `MESH` |
| `set_ratio(a, b, ratio, axes)` | `RATIO` (belts the geometry cannot show) |
| `set_limit(a, b, min, max)` | `LIMIT` |
| `slide_along(part, guides)` | Slides along… |
| `set_ground(part, on)`, `set_collide(part, on)` | `GROUND`, `COLLIDE` |
| `set_motor(motor, keys or speed)` | `TRACK` lines on the timeline |
| `simulate(seconds)` | runs the window's simulation, then answers like `check_model`: turning, jammed, binding, motor telemetry; back to the start pose after |

Bands, chains, curves and springs are helpers with their own interactive tools; they come after
this round, once placing works.

**Built 2026-11-11.** `kb_sim::agent_edit` turns each change into the override set or timeline
the app's buttons make (`prepare`), and says what changed between two checks (`changes`). The
window applies it (`crates/kb_app/src/live_edit.rs`) through `set_connections_as` or
`set_timeline` as one undo step labelled `Agent: …`, and answers once connectivity and the
mechanism have rebuilt: what it did, the problems new and gone, joints and meshes found or lost,
the groups' states. Refused while a tool is in progress, a part is dragged, the model plays, or
the last change is still rebuilding. Beyond the table: `set_frame` (for `set_ground`),
`set_simulation` (the four switches), and `undo` / `redo`, which take back only steps labelled
`Agent:`. `live_check` gained the `timeline`'s tracks: an agent that could not see a model's
own track added a second and jammed the train.

A change that names a part without an id gives it one, so its handle goes from `L…` to `p…`. The
answer lists these in `renamed` and compares the checks under the new handles; the old `L…`
handle still resolves (`Handles::lines`).

`simulate(seconds)` plays in the window, as Space does in Build (or from the start in
Simulate), waits for that much model time, reports each motor's speed and turns, what turned or
slid and how far, the groups and the problems the run met, then puts every part back.

Also `turn_to_mesh` (the mesh's **Turn to mesh**, through `turn_parts_as`), and `simulate` takes
up to 6 `pictures` as it plays, framed like `live_render`. `live_check` marks `tooth_on_tooth`
and lists `switched_off_by_hand` (meshes and joints an override turns off); the pictures guide has
a key to the overlays' colours.

Tried with Claude Code twice on a copy of `Spur gears.ldr` with its mesh switched off by hand,
told to fix it and show it working:
1. It made the gears mesh with `on` (it could not see the override), and left the tooth-on-tooth
   fit to the builder; it asked for a key to the overlay colours and pictures of the run. Those
   are what was added above.
2. It set the mesh back to `auto`, turned the small gear to mesh, played it with pictures and
   reported 30 and 10 rpm the other way: right. `set_mesh`'s `auto` and `on` are now described in
   the tool itself.

Checked on Windows: the window test `the_setup_tools_change_the_window_model` (mesh off and undo,
refusals, a run at 3 : 1 with pictures, turn to mesh, a track off and undo), and by hand on
`Spur gears.ldr` for joints, limits, ratios, slides, frame, collisions and switches. `apply_fix`
uses the Checks tab's path but was not run on a model with a fix.

## Phase 5: editing parts

- `add_part(part, colour, on)` where `on` is *connector K of the new part on connector J of part
  pN*, with a roll in quarter turns, or a plain position. Needs a camera-free mate: expose
  `snap`'s pose search (`poses`, `stops`) as `snap::mate(new, k, target, j, roll)`, and list the
  choices when more than one fits.
- `move_part(ids, by or to)`, `turn_part(ids, axis, degrees)`, `remove_parts(ids)`,
  `set_colour(ids, colour)`, `undo`, `redo` (only the agent's own steps on top; refuse otherwise).

**Built 2026-11-11.** Tools `part_connectors` (read-only), `add_part`, `move_parts`, `turn_parts`,
`remove_parts` and `set_colour`, each one undo step through `kb_sim::agent_edit`; guide `parts`.
- `kb_editor::snap::mate(world, moving, k, target, roll)` is the camera-free pose search: both
  ways round the connection, every stop along it, scored by connectors engaged. Connectors are
  numbered the same in `live_parts`, `part_connectors` and `add_part` (`kb_sim::agent::ports_json`).
- `add_part` keeps one choice per place and direction (turns about the connection are `roll`),
  and checks each against the collision world (`Model::interference_world_now`, built or waited
  for on the spot): `cuts_into` names what a pose cuts into, clear poses come first, and a
  `warning` says when the chosen one cuts. The part it goes on is not counted. Up to 20 choices.
- Answers carry `added` (new handles, from `handles::added`); undoing a remove lists them again.
- Not done: `at` placement has no overlap check or snapping; `move_parts`/`turn_parts` don't snap
  or carry joined parts along.
- Test `the_part_tools_change_the_window_model` (Spur gears): a clear first choice, a second gear
  that sees the first, refusals, move/turn/colour undone back to the start, remove and undo.

## Phase 6: docs and shipping

- Help topic and `.help()` text: what agents can do, the Settings › Agents switch, the command to
  copy for Claude Code, and that the user saves.
- Settings › Agents out of developer mode once phases 1–4 are in.
- `crates/kb_app/tests/mcp.rs`: one test per tool on a bundled example, in the window test.
- Windows here; macOS and Linux need a run each (the window link is untested there).

**Built 2026-11-11.** Help page `agents` (Reference), linked from Settings; **Settings › Agents**
is out of developer mode, with **Copy the command for Claude Code** (`live::agent_command`:
`claude mcp add kinebrick --scope user -- "<exe>" --mcp`) when it is ticked. The switch, the copy
button and the status bar's **Agent connected** show the page's card. One window test per group of
tools is in `tests/mcp.rs`. Still to do: a run on macOS and Linux, and a clip for the page.

## Order and size

| Phase | Size (estimate) |
|---|---|
| 1. Ids and fuller check | 1–2 days |
| 2. Pictures | 2–3 days |
| 3. Rules | 1 day |
| 4. Mechanism setup | 3–4 days |
| 5. Editing parts | 3–5 days |
| 6. Docs and shipping | 1 day |
