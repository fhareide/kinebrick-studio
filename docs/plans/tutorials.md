# Plan: Tutorial generator (video and written, from one recipe)

Status: **decisions taken** 2026-11-08 (§10). Parts 1–7 built (recipes, recording the video, overlays, the written tutorial, chapters and subtitles, the guided tour, the first full tutorial). Part 8, the tutorial editor in the app (§11): decisions in §11.9; built (8.1 recording steps, 8.2 the pane, 8.3 trying it).

## 0. What and why

Users need tutorials: a narrated walk through a task, with the shortcuts shown. Recording them by
hand is slow, and they go stale the moment a key, a pane or a menu changes. The app can already
drive itself (`--ui-actions`) and record its help clips (`--record-clips`, `clip_record.rs`), so
it can record its tutorials too.

The tutorials are published on **YouTube**. One **recipe** per tutorial gives:

1. a **video** (MP4, 1920×1080, 30 fps, as YouTube wants it) with the shortcut pressed shown as
   a key badge, a cursor that travels and clicks, and the step's caption; plus the chapters and
   an English subtitle file to upload with it;
2. the **written tutorial** as the video's **description**: a summary, the steps with their
   keys and the chapter times, as plain text ready to paste; plus a Markdown copy with a still
   per step, kept for a later web or manual page.

Both are regenerated with one command, so a release re-runs them instead of re-recording. Key
names come from the **default keymap**, never typed by hand, so they cannot go stale.

The same recipe also runs **in the app as a guided tour** (§7): it shows each step and waits
for the user to do it.

## 1. What exists and is reused

- **Scripted runs**: `--ui-actions` (main.rs) with its vocabulary (`select:N`, `g`, `taxis:`,
  `ttype:`, `click:`, `pointer:`, `pointeron:`, `press:`, `type:`, `pane:`, `palette:`, `add:`,
  …). Scripted runs already show the UI at 100%, use the default layout and leave the saved
  settings alone. `click:x;y` is a pick in the 3D view; there is no click on a control by name
  yet (§4).
- **The clip recorder** (`clip_record.rs`): settle, then run actions with `wait:S`, `caption:`,
  `camera:` and `point:`; copies frames off the GPU each frame. It keeps every frame in memory
  and times them by the wall clock, which is fine for a 30 s GIF at 560 px and not for minutes
  of 1080p (§3).
- **FFmpeg**: `fast::find_ffmpeg` and the H.264 encoder probe and pipe in `fast.rs` (hardware
  first, then OpenH264 and x264).
- **The keymap**: `keymap::Cmd` with ids and labels, `Keymap::labels(cmd)`; help topics already
  name commands by id and `help.rs` tests that each one exists.

## 2. The recipe (part 1)

`data/tutorials/<id>.ron`, one file per tutorial (they are longer than a clip):

```ron
(
    title: "Your first gear train",
    summary: "Place two gears, mesh them and run them with a motor.",
    model: "gears.ldr",            // under data/help/models/, as the clips
    camera: "0.75;0.5;0.8",
    steps: [
        (
            title: "Select a gear",
            text: "Click the 8-tooth gear. {key:select_none} selects nothing again.",
            actions: ["select:5", "wait:1.0"],
        ),
        (
            title: "Move it along its axle",
            text: "Press {key:grab}, then {key:y} to keep it on the axle, and type the distance.",
            caption: "{key:grab}  Move",          // optional; the video's lower third
            actions: ["g", "taxis:1", "ttype:-16", "tkeep", "wait:1.2"],
            still: true,                         // the written step gets a picture (default)
            expect: ["cmd:grab", "moved:5"],     // the guided tour: what the user must do (§7)
        ),
    ],
)
```

- **Placeholders** in `text` and `caption`: `{key:<cmd id>}` gives the key as the default
  keymap has it (`G`, `Ctrl+G`; ids as `keymap::Cmd`, e.g. `grab`, `select_none`,
  `make_submodel`); `{cmd:<cmd id>}` gives its label and key. The few keys outside the keymap
  (X Y Z in a G, Tab, Esc, Enter) get fixed names (`{key:y}`, `{key:esc}`). An unknown id is an
  error, not a blank.
- **Actions** are the clip vocabulary, unchanged, so a clip recipe and a tutorial step read
  alike. New verbs go into `--ui-actions`, where clips and tests get them too.
- **Validation test** (as `help.rs` does for topics): every recipe parses, its model exists,
  every placeholder names a command, every action verb and `expect` check is known. Runs in
  `cargo test`, no GPU.
- **English only.** The text is plain strings, not keyed for translation; if languages come
  later, `text` and `caption` can take a per-language map without changing the rest.

## 3. Recording the video (part 2)

`kinebrick-studio --record-tutorial <id>|all [--size 1920x1080] [--out DIR]`, one process per
tutorial as `--record-clips` does.

- **The whole window**, not a cut: menus, panes and the status bar are what a tutorial shows.
  The window opens at `--size` (default 1920×1080) at 100% scale.
- **Streamed to FFmpeg**: each frame is copied off the GPU and written straight to the encoder's
  stdin; nothing is kept in memory. *Built:* `fast::VideoOut`, shared with the Fast engine's
  videos; a window that opened at another size is fitted into `--size` with black bars.
- **A fixed clock.** The recorder runs on *recorded time*: every frame advances it by exactly
  1/30 s, whatever the frame took to draw. `wait:`, the simulation's step, the cursor's travel
  and egui's animations (its input time) all read this clock while recording, so a heavy model
  draws slowly but the video plays at the right speed with no dropped frames. *Built:* in
  `clip_record::Recorder` (a tutorial mode beside the clips', which keep the wall clock).
- **Settling** as the clips do: the actions start once the model is ready and has rested.
- *Built:* each step starts with a `step:N` action; `<out>/<id>/timing.ron` holds each step's
  title, start and end (recorded seconds) for the chapters and subtitles (part 5).
- *Built in part 3:* the status bar's figures (frame time, triangles, GPU) are left out while
  recording.

## 4. Overlays (part 3)

Drawn by the app into the frame (an egui layer above everything, only while recording), so they
are exact and need no editing afterwards:

- **Key badges**: when a keymap command fires (or a `press:`), its chord shows as keycaps at the
  bottom centre for ~1.2 s; several in a row stack (`G` → `Y` → `-16` → `Enter`). It hooks the
  place commands are dispatched, so it shows what really ran, not what the recipe claims.
- **The cursor**: a drawn arrow (the OS cursor is not in the frame). Before an action that
  points at something, it **travels** there on an eased path (~0.4 s), then the action runs;
  a click shows a ripple, a drag holds a ring. Targets:
  - a part (`select:N`, `pick:`, `hover:`, `enter:`): the centre of its on-screen box, from the
    camera's projection;
  - a viewport pick (`click:x;y`, `pointeron:` on a flexible part): that point;
  - a control: **new**. Today `pane:`, `palette:` and `barpick:` act on the UI directly, with no
    place on screen. A new verb `ui:<label>` (and `uiclick:<label>`) finds the widget by its
    text or help id in the frame's widget rects, so the cursor can travel to it and the click
    goes through egui like a real one. The `pane:`/`palette:` verbs get a target the same way;
  - `pointer:x;y`: that point.
  Actions with no place (a key) leave the cursor where it is.
- **Captions**: the step's `caption` (or its title) as a lower third, styled as the clip caption
  but bigger. Style per `docs/style-guide.md`.
- **Title card**: the tutorial's title and summary over the first 2 s; an end card at the close.

*Built* (`tutorial_overlay.rs`, driven from `clip_record` and `clip_steps` in `main.rs`):

- The **key badges come from the recipe's actions**, not from a hook where commands are
  dispatched: a scripted verb (`g`, `hide`, `taxis:1`, `ttype:-16`, `tkeep`, `press:Shift+L`, …)
  maps to its key in the default keymap (`tutorial_overlay::keys_of`). Most scripted actions set
  the app's state directly and never pass through the key handlers, so a dispatch hook would miss
  them. They show bottom right, the caption bottom left (clear of the view's axes).
- The **cursor** travels for `select:`, `enter:`, `linkhover:` (the part's origin, projected),
  `click:`/`hover:`/`dblclick:` (that pixel) and `pointer:` (that point); clicks ripple, a double
  click twice. The recorder holds the queue while it travels, and the UI steps (`pointer:`,
  `mousedown`, …) now wait for a recording's hold too.
- **`ui:<label>`** clicks a control by its label: AccessKit (always in egui 0.37) gives each
  labelled control's place in the frame; the cursor travels there and the step becomes
  `pointer:x;y`, `mousedown`, `mouseup`, a real click through egui. Exact label first, then one
  that starts with it. A label not in view is reported and skipped. `uiclick:` and targets for
  `pane:`/`palette:` were not needed yet.
- The **cards** are `card:start` / `card:end`, added by `tutorial::actions`; the end card shows
  the title alone.

## 5. The written tutorial: the YouTube description (part 4)

From the same run, so the times and pictures match the video:

- `description.txt`, plain text to paste into YouTube (no markup; YouTube links the times):
  the summary, the steps as `0:12  2. Move it along its axle: press G, then Y, type -16`, a
  *Shortcuts used* list (every key the tutorial used, with its command's label), and
  "Try it in the app: Help › Tutorials › Your first gear train" (§7). Checked against YouTube's
  5000-character limit; too long is an error.
- `title.txt`: the video title, from the recipe (checked against the 100-character limit).
- `thumbnail.png`: 1280×720, the still of a step the recipe names (`thumbnail: 3`, default the
  last) with the title over it.
- `tutorial.md` with a still per step (PNG at the end of each `still: true` step): not published
  now, kept so a web page or a manual topic can come later without re-recording.

*Built* (`tutorial::written`, saved by `clip_record`):

- Each step's still is the last frame of the step written to the video (`img/NN.png`, the full
  window, caption and keycaps in), taken at the next `step:` or at `step:end`, which
  `tutorial::actions` adds before the end card.
- The thumbnail is one extra frame at the end of its step: the queue holds, the overlay draws
  the view darkened toward the bottom with the title over it (the part after "Kinebrick Studio: "
  big, the app's name small in the accent colour), the view is cut to 16:9 and scaled to
  1280×720, and the frame is left out of the video (the clock skips it, so the times still match).
  Drawn by the app, so it has the app's own fonts. The view's own buttons and notices show in it.
- The description: summary, the steps with their start times, *Shortcuts used* (the commands
  the text and captions name, with their default keys; the fixed keys such as Y and Enter are
  not listed), "Made with Kinebrick Studio." The steps' times don't start at 0:00, so YouTube
  makes no chapters of them yet; chapters are part 5. The "Try it in the app" line waits for the
  tour (part 6).
- Checked: the title against 100 characters, the description against 5000, and both for `<` or
  `>` (YouTube refuses them). A problem leaves every file written and fails the recording.

## 6. Chapters and subtitles (part 5)

The step start times on the recorded clock give:

- the chapter lines in the description (YouTube needs the first at `0:00` and each at least
  10 s long: a shorter step joins the next chapter, with a warning), and the same as MP4
  chapter metadata (FFmpeg `-map_metadata` from an FFMETADATA file);
- `subtitles.vtt`: each step's text over its span, keys spelled out, to upload as the English
  captions. The burned-in lower third stays short (the caption); the subtitles carry the full
  text.

Output layout, per tutorial:

```
<out>/<id>/video.mp4
<out>/<id>/title.txt
<out>/<id>/description.txt
<out>/<id>/subtitles.vtt
<out>/<id>/thumbnail.png
<out>/<id>/tutorial.md
<out>/<id>/img/01.png …
```

Uploading stays by hand (YouTube Studio): the generator never publishes.

*Built* (`tutorial::chapters`, `subtitles`, `ffmetadata`; `fast::add_chapters`):

- Each step's end is recorded (at the next `step:` or `step:end`), so a span is exact rather
  than "until the next starts".
- **YouTube chapters**: the title card is "Intro", then the steps; a group shorter than 10 s
  takes in the next step (titles joined with " · "), a short tail joins the last group, and the
  first starts at 0:00. With three or more, the description gets a *Chapters* list and the steps
  lose their times (one list of times, so YouTube reads the right one). With fewer, the steps
  keep their times and the recording prints a note; it is not an error. Tutorials paced as
  `first-steps` (1–3 s steps, 21 s in all) are too short for chapters.
- **MP4 chapters**: every step its own (and "Intro"), the last running to the video's end, from
  `chapters.ffmeta`, copied in by FFmpeg without encoding again.
- **Subtitles**: the summary over the title card, each step's text over its span; a text longer
  than 84 characters is cut into cues (at sentence ends, else at spaces) timed by their length.

## 7. Guided tour in the app (part 6)

The same recipe, run by the user: **Help › Tutorials** lists the tutorials; picking one opens
its model as an unsaved copy (the user's files are never touched) and shows a **tour card**
docked at the top right of the view:

- the step's number, title and text (keys as keycaps, from the user's own keymap here, not the
  default, since it is their app);
- the **target highlighted**: the part outlined, or the control glowing, found the same way as
  the video's cursor targets (§4), so the two share one lookup;
- **Show me** runs the step's `actions` (the cursor overlay included), then puts the model back
  to the step's start so the user does it themself; **Skip** and **Back**;
- the card waits for the step's **`expect`** checks; when they all pass it ticks and moves on.
  A step without `expect` has a **Next** button instead.

`expect` checks, each a small predicate on the app's state, read every frame:

- `cmd:<id>`: that keymap command ran (by key, menu or button: it hooks the same dispatch as
  the key badges);
- `selected:N` / `selected:N,M` / `selected-none`: the selection;
- `moved:N` / `turned:N`: part N's placement changed since the step began;
- `mode:build` / `mode:simulate`, `pane:<title>` open, `playing`;
- `added:<part>`: a part with that LDraw id is in the model.

New checks are added as tutorials need them, as action verbs are. Each step's state at its start
is kept (an undo mark), so Back and Show me return to it.

The tour ships with the app: `data/tutorials/` and the models it names are bundled as
`data/help/` is. A help topic *Tutorials* (`help.ron`) explains the tour, with its own clip.

*Built* (`tour.rs`, wired in `main.rs`):
- **Help › Tutorials** lists the recipes by title (without the videos' "Kinebrick Studio: "),
  opens a working copy of the model (`examples::working_copy`, as File › Examples does), and the
  tour begins once that copy is open and ready: the recipe's camera and mode, then step 1.
  `--tutorial <id>` does the same from the command line.
- The card is opaque (`card` fill, as a toast) at the top right of the view, under the view's
  own buttons and figures, and moves to the top left when what the step points at would be
  under it. It stays above the view's floating bars. The text is one label, keys as keycaps.
  With more than one check, each is listed and ticked as it passes; when all pass the card
  shows "✔ Done" for 1.2 s and moves on. The last card says it is done, with the summary.
- The target: a `ui:<label>` control gets a pulsing accent outline, a part (`select:N`) a ring
  at its origin. Controls are found through AccessKit, as the recorder finds them (the card's
  own controls are left out). Steps of keys only point at nothing.
- Checks: `cmd:` is noted where `Keymap::pressed` sees the key, so it passes by key only (a
  menu item or button does not count; prefer a check on the result). It stays passed once seen;
  the others are states, read each frame. `moved:` / `turned:` compare with the placements at
  the step's start.
- Show me feeds the step's actions to the app's scripted queue one at a time, `wait:` on the
  wall clock, `ui:` as a pointer move and click; the video's own (`caption:`, `point:`, …) are
  left out. It rests a second on the result, then puts the model back: undos (or redos) to the
  step's undo depth (`Editor::undo_depth`), the mode, and the selection.
- `wait:S` now also rests in a plain `--ui-actions` run (wall clock), and `tour:<id>` starts a
  tour over the model already open, for the help clip.

## 8. First tutorial and docs (part 7)

- One short tutorial end to end (the gear train above, ~1 min): recorded, its description
  checked, and run as a tour, to judge both before writing more.
- `data/tutorials/README.md`: the recipe format, the placeholders, the `expect` checks, how to
  record and what to upload.
- The top of `main.rs`' usage lists `--record-tutorial`; `help.ron` gets the *Tutorials* topic.

*Built*: `gear-train` (`data/tutorials/gear-train.ron`, model `data/help/models/gear-train.ldr`:
a 9V geared motor with a bare axle, a second axle two studs away, in a 15L beam).
- Four steps: put an 8-tooth gear on the motor's axle, a 24-tooth on the other (they mesh 3:1),
  Simulate, play. 48 s; each step ≥ 10 s, so YouTube gets three chapters (the title card joins
  the first step: Intro is under 10 s). The description is about 1100 characters.
- New for it: Palette tiles have a label (the part's name and number, for screen readers and
  `ui:`), so a tutorial clicks a tile as a user would; `hoverat:x;y;z` holds the part being
  placed over a model point, so the gear lands on its axle at any window size.
- The tour runs it end to end: placing each gear by hand passes its step (`added:`), Simulate
  and Space finish it; Show me searches, clicks the tile, puts the gear on, and undoes it.
- Seen on the way: the tour card's keycaps could leave a sliver of fill at the end of the line
  before them (egui breaks after any space but U+00A0); the leading pad is now a tiny no-break
  space.

## 9. Platforms and risks

- FFmpeg is found the same way on Windows, macOS and Linux; the window, scale and layout are
  fixed in scripted runs, so the outputs should match. Only Windows can be tested here; macOS
  and Linux need a run each before a release that ships their videos.
- **Gaps in the vocabulary**: some things a user does (dragging from the Palette, opening a
  menu and choosing an item, a context menu) may not have a scripted action yet. Each tutorial
  will find a few; they are added to `--ui-actions`.
- **Cursor targets** for actions that pick by index need the part's screen position. A part out
  of view or hidden behind another is a recipe error, reported with the step.
- **Video size**: MP4s are large and don't belong in git. Recipes are committed; outputs go to
  `--out` (default `target/tutorials/`).

- **A tour step the user does differently** (moves the wrong part, picks another key): the
  `expect` checks look at the result, not the exact keys, where they can (`moved:5`, not "G
  then Y"), so any way that gets there passes.

## 10. Decisions (2026-11-08)

1. **Published on YouTube.** The written tutorial is the video's description; a web page or
   manual topic can come later from `tutorial.md`.
2. **No voiceover for now**: burned-in captions and an uploaded subtitle file. Text-to-speech
   (an extra audio track muxed by FFmpeg) can be added later without changing the recipes.
3. **English only for now**; the recipe can take translations later (§2).
4. **The guided tour is in this plan** (§7), after the video and description work.

## 11. The tutorial editor (part 8)

Writing a recipe by hand is slow where the app knows the answer: the model point a part snaps
to (`hoverat:`), a control's exact label (`ui:`), how long to wait, which check fits. The
editor lets the author **do each step in the app** while it writes the actions, then fill in
the words beside it. It writes the same `.ron` as today; the hand-written format stays, and
recipes can still be edited as text.

### 11.1 Where it opens

- **Help › Tutorials › New tutorial…** takes the model as it is now (unsaved edits included),
  the camera and the mode as the tutorial's start. It asks for an id (`gear-train`), saves the
  model as `<models>/<id>.ldr` and opens the editor on a recipe with no steps.
- **Edit** beside a listed tutorial opens its model as the tour does (a working copy) and the
  editor on its recipe.
- The editor is a **pane** (`dock::Pane::TutorialEditor`), docked on the right by default, so
  the view and the other panes stay usable while recording.

### 11.2 The pane

- The recipe: title (with the 100-character count), summary, thumbnail step, the start
  (camera and mode, with **Use current view**).
- The steps as a list: number, title, length; add, delete, move up and down. A step that may
  no longer start where it did (an earlier step was recorded again) is marked *check*.
- The open step: title, text, caption, `still`, its **actions** (one per line, editable as
  text) and its **checks** (`expect`, each with a tick box). Problems from the validator
  (`Recipe::problems`) show under the line they belong to, as they are typed.
- **Insert key** beside text and caption: pick a command from the keymap's list and it writes
  `{key:<id>}`, so no one types a key by hand.
- A preview of the step's tour card and of the video's caption, drawn by the same code
  (`tour::text`, the overlay's caption), with the default keymap.

### 11.3 Recording a step

**Record step** puts the model at the step's start (§11.5), then logs what the author does
until **Stop**. Each event becomes an action in the `--ui-actions` vocabulary, so what is
recorded plays back through the existing queue:

| The author | Recorded as |
|---|---|
| clicks a labelled control (button, tab, Palette tile, menu item) | `ui:<label>`: the AccessKit node under the pointer at mouse-down, the tour's lookup run backwards |
| types in the Palette search | `search:<text>` (the field's final text, not each key) |
| holds a part being placed and clicks to put it down | `hoverat:x;y;z` (the snapped point, model coordinates) then `click` |
| clicks a part in the view (Shift, Ctrl) | `select:N` (`shiftclick:`, `ctrlclick:`), N the part's line |
| double-clicks a submodel | `enter:N` |
| a keymap command | its verb: the inverse of `tutorial_overlay::keys_of` (Grab → `g`, Hide → `hide`, Undo → `undo`, …) |
| during a move or turn: X Y Z, a typed number, Enter | `taxis:N`, `ttype:<value>`, `tkeep` |
| Space (play) | `play` |
| orbits or zooms the camera | `camera:yaw;pitch;zoom` at the end of the drag (**Ignore camera** leaves them out) |

- **Waits** are the author's own pauses, rounded to 0.5 s and kept between 0.5 and 3 s, so
  hesitation doesn't end up in the video. Each step ends with a rest that brings it to 10 s
  if it is shorter (YouTube's chapter rule, §6); the pane shows the step's length and says
  when the tutorial will get no chapters.
- **What it can't turn into an action** (a drag from the Palette, a control with no label, a
  context menu, a gizmo drag) is written as a comment line, `# not recorded: dragged the
  gizmo's ring`, marked in the list. Playback skips comments, and the validator warns. This
  shows where the vocabulary has gaps, as §9 expects, instead of quietly dropping the event.
- The log hooks the places that already see these events: the AccessKit output the tour reads
  (`Tour::read_widgets`), `tour::fired` for keymap commands, the Palette's placing and search,
  the view's pick. No new input path: recording only listens.

### 11.4 Checks from the result

When recording stops, the editor compares the state at the step's start with its end, as the
tour's checks do, and suggests checks, ticked:

- parts added → `added:<part>`; parts moved or turned → `moved:N` / `turned:N`;
- the mode changed → `mode:…`; playing → `playing`; a pane opened → `pane:<title>`;
- the selection changed and nothing else did → `selected:…` / `selected-none`.

`cmd:` is never suggested (README: prefer the result). The author unticks what the step
shouldn't demand; a step left with none gets the tour's Next button.

### 11.5 A step's start

To record step N, the model must be where steps 1…N−1 leave it. The editor keeps an undo mark
at each step's start while recording, as the tour does (`Editor::undo_depth`), so going back to
a step recorded in this session is an undo. For a recipe opened from disk, it reopens the model
and plays steps 1…N−1's actions with no waits (the scripted queue, as `--ui-actions` runs
them). Recording step N again marks the steps after it *check*: their start may have moved.
**Play from here** plays the steps from the open one to the end, for checking.

### 11.6 Trying it

- **Show me**: the tour's, on the open step.
- **Run as tour**: saves, then starts the tour (`tour:<id>`) from step 1.
- **Check**: `Recipe::problems` and the vocabulary check (`--check-tutorials`), listed in the
  pane.
- **Record video**: saves, then starts `--record-tutorial <id>` as a child process (the
  recorder needs its own window at 1920×1080, 100% scale and the fixed clock, so it can't run
  in the author's window). The pane shows that it runs, then the output folder (**Open
  folder**) or the error.

### 11.7 Saving

- `<id>.ron` in the format of the hand-written recipes (one action list per line, the fields
  in the same order, a header comment), so a saved recipe reads like `gear-train.ron` and diffs
  cleanly. Comments inside a hand-written recipe are not kept; the editor says so the first time
  it saves over one.
- Where: in the source checkout, `data/tutorials/` and
  `data/help/models/` beside the others, ready to commit.
- The editor has its own undo for its fields (text edits, deleting a step), apart from the
  model's.

### 11.8 Parts and tests

1. **The capture log** (no pane yet): `--record-steps <out.ron>` in a scripted run logs the
   events above into a recipe. Test: run `gear-train`'s Show me actions with the log on; the
   recorded actions must equal the recipe's (waits aside). Unit tests: the verb for each
   keymap command round-trips through `keys_of`; checks suggested from two states.
   *Built* (`step_log.rs`): `--record-steps out.ron` writes the recipe as the steps go (and
   again on exit).
   - Controls come from the frame's AccessKit nodes that take a click: the smallest under the
     press. In the view only a small one counts (under 5% of it), so a click on the model is not
     a click on a panel round it.
   - Keys come from `Keymap::pressed`, beside the tour's `cmd:` hook. A command with a verb of
     its own (`tutorial_overlay::CMD_VERBS`, which `keys_of` now reads too, `play` added) is
     written as it, any other as `press:<default key>`.
   - Scripted verbs that set state directly (`g`, `taxis:`, `ttype:`, `select:`, `play`,
     `simulate`, …) are noted where `ui_action` pops them. That frame's move keys are then not
     read a second time from the actions. The rest (the pointer, `ui:`, `search:`, `click`) are
     seen where they land, as a user's would be.
   - A part put down is its pose's point (`hoverat:` at the part's origin, which snaps back to
     the same place: `40;0;-20.38` for the 24-tooth gear, not the recipe's `40;0;-20`), then
     `click`.
   - Search text is written once, as it ends up. Digits typed in a row are one `ttype:`.
   - A click in the view becomes `select:N` when it selects one part within 10 frames.
     Otherwise it is a `# not recorded:` line.
   - Waits: the pause after each action, rounded to 0.5 s and kept in 0.5–3 s. After `click`,
     `hoverat:` and the last action it is at least 1 s. A step under 10 s rests at its end.
   - Checks: `added:` per new or added-to id, `moved:`/`turned:` per part that changed,
     `mode:`, `playing`, and `pane:` when the mode stayed (a mode change brings its own panes).
     The selection is checked only when nothing else changed.
   - Drafts: "In the Palette, search for 3647 and click its tile.", "Click Simulate.",
     "Press {key:play}: play / pause.", with the title and caption from the first thing done.
   - A recipe now plays as a plain `--ui-actions` list. `ui:` clicks through the widgets AccessKit
     gives (it is on when a `ui:` is queued or steps are recorded). `camera:` frames the model,
     `step:` starts a recorded step, and `caption:`, `point:`, `card:` and `#` lines play nothing.
   - Checked: gear-train's actions played with the log on give its four steps back, with the same
     actions (waits aside) and checks. Playing that output again gives the same file, so it is a
     fixed point. A unit test does the same through the log's own input. `to_ron` writes every
     shipped recipe so it reads back the same.
2. **The pane**: fields, steps, actions and checks, validation as you type, saving, New and
   Edit from Help › Tutorials, a step's start (§11.5).
   *Built* (`tutorial_editor.rs`, wired in `main.rs`):
   - It is an `egui::Panel::right` (380 points, resizable), not a `dock::Pane`, so saved
     layouts are untouched and it stays put across Build and Simulate.
   - Help › Tutorials offers **New tutorial…** (needs a model; asks for the id) and an **Edit
     tutorial** submenu, only in a source checkout or with `--dev`. Scripted, `tutor-new:<id>`
     and `tutor-edit:<id>`.
   - New writes the model as it is now to `data/help/models/<id>.ldr` (`Model::write_copy`) and
     opens a working copy of it; Edit opens a working copy of the recipe's model, as the tour
     does.
   - Recording runs the step log of part 8.1 inside the app (`StepLog::new(None, …)`); Stop
     hands its step to the editor, which keeps any title, text or caption the author already
     wrote. Clicks inside the pane are not recorded.
   - A step's start: if this session marked it (undo depth, mode, playing, camera), undo back to
     it; otherwise reopen the start model and play the steps before with 0.4 s waits. The
     editor's own actions go to the front of the queue and end with a `#` marker line, so it
     knows when they are done even while a longer script runs.
   - Recording a step again marks the steps after it *check* and drops their marks.
   - While the editor plays steps, the real pointer is ignored, as in a scripted run.
   - `ui:` looks in the editor's pane last, so a step's `ui:Simulate` clicks the app's Simulate,
     not the step titled "Simulate" in the list.
   - Saving writes `to_ron` with a header line; a hand-written recipe (no header) gets a warning
     on the first Save, and the second goes ahead. Saving reloads the Help › Tutorials list.
   - `tutor-wait` holds a script until the editor has reached a step's start (it records) or
     finished playing; it is for testing the editor.
   - Checked: New tutorial from `gear-train`, record two steps (a gear placed, Simulate), record
     step 1 again by undo, save; then Edit, record step 2 again (reopens and replays step 1),
     Play from step 1, save. The recipe written plays back.
3. **Trying it and docs**: Show me, Run as tour, Check, Record video; the README's *Making a
   tutorial in the app*, the *Tutorials* help topic and its clip, `help.ron`.
   *Built*:
   - **Show me** plays the open step alone from its start (the editor's own, not the tour's: it
     leaves the model at the step's end, where the next one starts).
   - **Run as tour** saves and starts the tour over a fresh working copy (opened without asking
     about the copy's edits). While it runs, the pane's step buttons wait. Afterwards the model is
     where the author left it, so the next step's start is reached from the start model.
   - **Record video** saves and starts `--record-tutorial <id>` (with `--library` if given) as a
     child process. The pane shows that it runs (Stop kills it), then the folder with **Open
     folder**, or that it failed.
   - **Check** is the live list from 8.2. It adds what could not be played the last time steps
     played: `ui_action`'s unknown actions and `ui:` with no control by that label, reported
     through `tutorial_editor::trouble` and put on the step that has the action. It also flags a
     title with no name after "Kinebrick Studio:". The vocabulary check from the tests reads
     `main.rs`, so in the app it is replaced by this check of what actually played.
   - Help: the *Tutorials* topic says how tutorials are made and where the editor shows. The
     topic's clip is unchanged, since the editor is not in the app users get.
   - Checked: record two steps, Show me, Run as tour (the card comes up over a fresh copy), and
     Record video (all outputs, the video's steps right).

Each part builds and runs the app for testing before the next, as the earlier parts did. Only
Windows can be tested here; the editor is egui and the child process is the same binary, so
macOS and Linux need a run each.

### 11.9 Decisions (2026-11-09)

1. **For the app's authors only.** It saves into `data/tutorials/` and `data/help/models/` of
   the source checkout, ready to commit; users get the tutorials that ship. User-made
   tutorials (their own folder, sharing) can come later on the same format.
2. **Only in a source checkout or with `--dev`**: New tutorial… and Edit are not in released
   builds' Help › Tutorials. A source checkout is a `data/` beside a `Cargo.toml`.
3. **Camera moves are recorded**: each orbit or zoom becomes `camera:yaw;pitch;zoom` at the end
   of the drag, so the video moves as the author did; **Ignore camera** leaves them out.
4. **A first draft of the words**: when recording stops, an empty title, text and caption get
   a draft from the actions ("Click Simulate.", "Press {key:play} to play.", "Search for 3647
   and click its tile."), keys as `{key:…}`, for the author to rewrite. Fields with text are
   left alone.
