# Tutorials

One recipe per tutorial, `<id>.ron`. A recipe is recorded as a YouTube video with its title,
description, subtitles and thumbnail, and runs in the app as a guided tour under
**Help › Tutorials** (plan: `docs/plans/tutorials.md`).

Check every recipe:

```
kinebrick-studio --check-tutorials
```

`cargo test -p kb_app tutorial` checks them too, and also that every action is one the app takes.

Four tutorials so far: `first-steps` (select, move, hide; about 20 s), `gear-train` (place
two gears on a motor and run it; about 50 s, with chapters), `ujoint` (fit a universal joint
onto a tilted axle and turn it) and `pneumatics` (tube a pump, a tank, a valve and a cylinder
together and play the air).

Record one, all, or a list (each opens its own window; it needs FFmpeg, as the Render window's
videos do):

```
kinebrick-studio --record-tutorial first-steps
kinebrick-studio --record-tutorial all --out D:\videos
```

A recipe kept outside this folder is recorded by its path, and a folder of them one by one
(the 0.3.0 video's shots, `docs/video/0.3.0/`). Such a recipe's `model` is looked for beside it,
then under `data/help/models/`, then under `data/` (`examples/Cam.ldr`).

```
kinebrick-studio --record-tutorial docs\video\0.3.0\3a-cam.ron --no-captions --no-cursor
```

For a video narrated over, `--no-captions` leaves out the captions and the title and end cards
(the cursor and keys stay); `--no-cursor` also leaves out the cursor, its clicks and the keys,
for a shot of the model alone.

The video opens and closes on a title card, draws a cursor that travels to what each action
points at, shows the keys an action stands for as keycaps and the step's caption as a lower
third. The status bar's performance figures are left out.

Each goes into `<out>/<id>/` (default `target/tutorials/`):

| File | What |
|---|---|
| `video.mp4` | 1920×1080, 30 fps (`--size` for another), with a chapter per step |
| `title.txt` | the YouTube title (≤ 100 characters) |
| `description.txt` | the YouTube description: summary, chapters, steps, shortcuts used (≤ 5000 characters, no `<` or `>`) |
| `subtitles.vtt` | English captions to upload: each step's text over its time |
| `thumbnail.png` | 1280×720: the view at the end of the `thumbnail` step, with the title over it |
| `tutorial.md`, `img/NN.png` | the written tutorial, a still at the end of each step (`still: false` leaves one out) |
| `timing.ron` | when each step starts and ends |
| `chapters.ffmeta` | the MP4's chapters, as FFmpeg reads them |

YouTube only shows chapters when there are at least three, each at least 10 s long. Steps
shorter than that are joined into one chapter; a tutorial too short for three gets the steps'
times in its description instead, and the recording says so.

Time in the video is the recorded clock, one frame a frame, so a slow model records slowly but
plays smoothly. Uploading is by hand in YouTube Studio.

## The tour in the app

**Help › Tutorials** lists every recipe here, opens a copy of its model and shows a card per
step, with the user's own keys. The card moves on when the step's `expect` checks pass (or on
Next); **Show me** plays the step's actions and puts the model back. To try one from the command
line:

```
kinebrick-studio --tutorial first-steps
```

A step points at what its first `ui:` or `select:N` action names: an outline round the control,
a ring on the part.

## A recipe

```ron
(
    title: "Kinebrick Studio: select, move and hide parts",   // the video title, ≤ 100 characters
    summary: "What the viewer will have done.",
    model: "gears.ldr",            // under data/help/models/, as the help clips
    camera: "0.75;0.5;0.8",        // optional: yaw;pitch;zoom at the start
    simulate: false,               // optional: open in Simulate
    thumbnail: 3,                  // optional: the step whose still is the thumbnail (default the last)
    steps: [
        (
            title: "Move it with the keyboard",           // the chapter and the tour card's title
            text: "Press {key:grab} to move it ...",      // the description, subtitles and tour card
            caption: "{key:grab}  Move",                  // optional: the video's lower third (else the title)
            actions: ["g", "taxis:1", "ttype:-16", "tkeep", "wait:1.4"],
            still: true,                                  // optional: a still for the written page (default)
            expect: ["moved:5"],                          // optional: what the user must do in the tour
        ),
    ],
)
```

## Keys in text

Never type a key by hand: name the command, and the key comes from the keymap (the default one
in videos, the user's own in the tour).

- `{key:<command>}`: the command's key: `{key:grab}` is `G`, `{key:make_submodel}` is `Ctrl+G`.
- `{cmd:<command>}`: its name and key: `{cmd:undo}` is "Undo (Ctrl+Z)".
- Keys outside the keymap have fixed names: `{key:x}` `{key:y}` `{key:z}` `{key:c}` `{key:p}`
  `{key:[}` `{key:]}` `{key:tab}` `{key:enter}` `{key:esc}` `{key:shift}` `{key:ctrl}`
  `{key:alt}` `{key:left}` `{key:right}` `{key:up}` `{key:down}`, and the mouse: `{key:click}`
  `{key:double-click}` `{key:right-click}` `{key:drag}` `{key:scroll}`.

The command ids are those in Settings › Keys and `keymap.ron` (`crates/kb_app/src/keymap.rs`).

## Actions

The same as the help clips (`data/help/clips.ron`): the `--ui-actions` vocabulary (`select:N`,
`g`, `taxis:1`, `ttype:-16`, `tkeep`, `hide`, `unhide`, `undo`, `none`, …) plus `wait:S`,
`caption:text`, `camera:yaw;pitch;zoom` and `point:x;y`. Part numbers count the model's part
lines from 0.

Two actions move the camera smoothly while the next actions go on. Follow one with a `wait:` as
long as the move to hold the queue for it.

- `camera-to:yaw;pitch;zoom;secs`: to that view (as `camera:`) over `secs`, eased in and out.
- `orbit:degrees;secs`: round the model by that much, at one speed (a turntable);
  `orbit:degrees;secs;smooth` eases in and out.

Outside a recording, both go straight to where they end.

A model with camera keys on its timeline (the **Camera** row, Help › The Timeline) needs neither:
a recording follows its keys as the model plays, even with the row's tick off, unless the recipe
moves the camera itself with `camera-to:` or `orbit:`. `camkey:T` sets a camera key at T s from
the view as it is (as **Set view** does).

`ui:<label>` clicks a control by the text on it (`ui:Simulate`, `ui:Markers`): the
cursor goes there and clicks it as a user would. The exact label is tried first, then one that
starts with it. A Palette tile's label is the part's name and number, spaces tidied:
`ui:Technic Gear 8 Tooth (3647)`. Search first (`search:3647`) so the tile is in view, and give it a
moment (`wait:1.5`) before the click.

To put a part down where you want it, as `gear-train` does: click its tile, then
`hoverat:x;y;z` holds it over that point of the model (LDU, as in the `.ldr`; it snaps to what
is there, such as an axle), then `click`. A point rather than a pixel, so it lands the same at
any window size and camera.

## Recording the steps instead of writing them

`--record-steps out.ron` writes what is done in the window as a recipe: each click on a
labelled control as `ui:<label>`, the Palette search as `search:`, a part put down as
`hoverat:x;y;z` and `click`, a command's key as its verb (`g`, `hide`, `play`) or `press:<key>`,
a move's keys, a camera drag as `camera:`, and a click that selects a part as `select:N`. Pauses
become waits (half seconds, 0.5 to 3 s), and a step shorter than 10 s gets a rest at its end so
YouTube keeps its chapter. Each step gets checks from what changed (`added:3647`,
`mode:simulate`, …) and a first draft of its title, text and caption to rewrite.

```
kinebrick-studio data\help\models\gear-train.ldr --record-steps target\gear-train.ron
```

The whole session is one step unless `step:N` actions (in `--ui-actions`) start new ones; the
Tutorial editor (below) records step by step. What can't be written as an action, such as a
gizmo drag, is a line `# not recorded: …`: it plays nothing, and `--check-tutorials` lists it
until it is replaced.

A recipe's actions also run as a plain `--ui-actions` list now: `ui:` clicks its control,
`camera:` frames the model, and `step:`, `caption:`, `point:` and `card:` play nothing.

## Making a tutorial in the app

In a source checkout (or with `--dev`), **Help › Tutorials** has **New tutorial…** and **Edit
tutorial**. The editor opens on the right of the window.

- **New tutorial…** takes the model as it is now, with the view and the mode, as the start. It
  asks for an id (`gear-train`: lower case, digits and `-`), saves the model as
  `data/help/models/<id>.ldr` and opens a recipe with no steps.
- **Record step 1** starts the log: do the step in the app, then **Stop recording**. The actions,
  their waits, checks and a first draft of the title, text and caption come in; rewrite the
  words. **Record next step** goes on from where the model is.
- Select a step and **Record again** to redo it. The editor first puts the model where the step
  starts: an undo if the step was recorded in this session, or the model opened again with the
  steps before it played quickly. The steps after it are marked *check*, since their start may
  have changed.
- **Play from here** plays the steps from the selected one to the end; **Show me** plays the
  selected step alone, from its start. An action that could not be played (not one the app
  takes, or a `ui:` with no control by that label) is listed under Check.
- **Ignore camera moves** leaves out `camera:` actions while recording.
- The actions are one a line and can be edited as text; untick a check the step shouldn't
  demand, or add one. Problems show at the bottom of the pane.
- **Save** writes `data/tutorials/<id>.ron` (and the model). A recipe written by hand loses its
  comments; the first Save over one says so. Commit both files.
- **Run as tour** saves and runs the tour from step 1, as a user gets it. The editor waits while
  it runs; stop it on its card.
- **Record video** saves and runs `--record-tutorial <id>` in a window of its own (it needs
  1920×1080 and its own clock), then shows where the video went, with **Open folder**.
- **Check**, at the bottom, lists what `--check-tutorials` would, a tutorial with no name, and
  steps under 10 s.

Scripted (for testing the editor): `tutor-new:<id>`, `tutor-edit:<id>`, and `tutor-wait`, which
holds the script until the editor is recording or done playing.

## Checks for the tour (`expect`)

All must pass for the tour to move on; a step with none gets a Next button.

| Check | Passes when |
|---|---|
| `cmd:<command>` | that command's key was pressed (a menu item or button does not count) |
| `selected:N` / `selected:N,M` | exactly those parts are selected |
| `selected-none` | nothing is selected |
| `moved:N` / `turned:N` | part N moved / turned since the step began |
| `mode:build` / `mode:simulate` | that mode is on |
| `pane:<title>` | that pane is open |
| `playing` | the model is playing |
| `added:<part>` | a part with that LDraw id is in the model (`added:3648b`) |

Prefer a check on the result (`moved:5`) to one on the key (`cmd:grab`), so any way of doing the
step passes. The description ends with the line "Try it in the app: Help › Tutorials › …".
