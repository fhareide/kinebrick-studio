# Plan: the Simulate timeline

Status: **built** 2026-10-29 (see §7). Decisions from a grilling session; mockup in Claude Design (§6).

## 0. What and why

Simulate's drive controls sit in the Mechanism pane today (`mechanism_summary` in
`kb_app/src/main.rs`): Play/Pause, Reset, Keep this pose, *Run motors*, *Drive selected* at a part
rpm, a motor % slider with Forward/Reverse, the Real motors rows and a list of driven parts. Time
only runs forward, speeds are constant, and a video render just runs the mechanism on from now.

This plan replaces them with a **timeline** under the viewport, like a video editor: a play
button, a play head you can drag, and a **track** per driven thing holding **speed keys**. The
motors are driven by default; any gear, axle or slide can be driven too.

## 1. Decisions

| # | Topic | Decision |
|---|-------|----------|
| 1 | Targets | **Speed keys**: "from t = 2 s, run at −30 rpm" (or stop). Not position keys. |
| 2 | Time | The timeline has a **length** and **loops**. |
| 3 | Scrubbing | The play head can be **dragged**; the pose at that time is solved again (replay from 0, or from cached poses). |
| 4 | Placement | A new **Timeline** dock pane, Simulate's *Bottom* group. The Mechanism pane keeps status, Real motors telemetry, interference and balls. |
| 5 | Render | **Video and Sequence render one loop of the timeline**, keys and all; length and frames come from it. A still renders the pose at the play head. |
| 6 | Tracks | Motor tracks are **generated automatically**, one per connected motor, from the mechanism (marked *auto*, never added or removed by hand). Select a gear, axle or slide and press **+ Track (selected)** to add one. |
| 7 | Saving | In the model, as `!KINEBRICK` meta lines; undoable. |
| 8 | Speed change | Each key says how its speed is reached: **Step** (default: hold the previous speed, jump at the key) or **Ramp** (a straight line from the previous key). A ramp is two keys, so its start, end and length are set by placing them. Every key sits on the speed line. |
| 9 | Real motors | With Real motors on, a motor track's keys hold the motor **command** (power and direction) instead of rpm. |
| 10 | Balls | During a balls run the keys still drive the mechanism (looping); the head can't be dragged back, only reset. |
| 11 | Defaults | Length **10 s**. Each track starts with a fixed key at 0 s holding today's speed (motor rated rpm; part 30 rpm), so an untouched timeline behaves like today. |
| 12 | Key editing | Double-click a track adds a key there (at the speed the line has there); drag moves it (snaps to 0.1 s); click opens a popover (time, direction, speed, Step or Ramp); Del removes. |
| 13 | Transport | Reset to 0, Play/Pause (Space), loop toggle, `t / length` readout, length field, Keep this pose. *Run motors*, *Drive selected* and the motor % slider go. |
| 14 | Track header | A checkbox (on = drives; off keeps the track), name (click selects the part), live rpm or LDU/s, and remove on added tracks only. No icons beyond that: the look stays plain (a speed line and keys, no fills or badges). |
| 15 | Interference | The sweep covers one loop of the timeline; collisions show as red marks on the ruler, click to jump there. |

## 2. Model

- `Timeline { length: f64, looped: bool, tracks: Vec<Track> }`, `Track { target, muted, keys: Vec<Key> }`.
- `target`: a motor (by its part) or a body (by a part on it, so it survives a rebuild).
- `Key { t, value, ramp: bool }`: `value` is a signed speed (rpm, or LDU/s on a slide), or a motor
  command with Real motors on. The key at 0 can't be moved or deleted.
- The speed of a track at time t: with the next key a Ramp key, interpolated linearly between the
  key before and that one; otherwise the value of the last key at or before t. The mechanism's
  drivers are set from it each step.

## 3. Scrubbing

Dragging the head re-solves the pose at t. The solver is stateful (swing gears, linkage branches),
so the pose comes from stepping from 0 with the timeline's speeds: cache poses every 0.1 s while
playing, step from the nearest cached pose before t. Any edit to the timeline or the model clears
the cache.

## 4. Render

`ExportJob::from_model` takes the timeline: the frames are one loop at the chosen fps from t = 0,
the drivers following the keys. The dialog shows the length from the timeline instead of its own
seconds field when the timeline has keys beyond 0.

## 5. Open for implementation (not user decisions)

- The exact `!KINEBRICK` line syntax (follow the ball setup lines).
- Pose cache size and spacing.
- Help topics and clips: a `timeline` topic replaces `motors`/`simulate` parts (docs ship with the feature).

## 6. Design

The Claude Design mockup covers: default Simulate with the Timeline pane; the key popover; Real
motors plus a balls run (scrubbing off); interference marks on the ruler. Colours from
`kb_app/src/theme.rs` (charcoal greys, lime accent).

## 7. As built

- `kb_sim::timeline`: the model (`Timeline`, `Track`, `Key`, `Target`), `value_at`, reading and
  writing the lines, and `Timeline::apply`, which sets the drivers (or Real motors' commands) for a
  time. Playing (`Model::step`), scrubbing (`Model::seek`), ball runs (`Ctl::Timeline` to the
  worker), videos (`ExportJob::play_timeline`) and the sweep (`Interference::sweep_timeline`) all
  call it.
- Scrubbing keeps a pose every 0.25 s on the way (`Model::snapshots`) and replays from the nearest
  one at 1/120 s steps; any timeline edit, mechanism rebuild or motor-model switch drops them.
- Writing: the lines replace the old ones at the end of the main file. When every part already
  has an ID, the edit only reflattens the scene (`Model::refresh_docs`): the mechanism keeps its
  pose and, paused, is posed again at the play head. A part that needs a new ID rebuilds like any
  edit. Undo and redo of a timeline-only change take the light path too.
- A key drag or the key editor's fields change a working copy; it is written (one undo entry)
  when the drag ends or the field settles.
- Interference marks are a red tick at each pair's first hit (not a span); a click goes there.
- Real motors: a motor key's value is a share of full power (`Command::Run`); a track that is off
  floats its motor. Brake keys are not offered.
- Script actions for tests and clips: `seek:T`, `tlkey:N:T:V[r]`, `sweep`; `drive:N` now adds a
  track, `runmotors` plays.
- Not verified in the app: a Blender video of the timeline, and the sweep's marks on a model that
  collides.

## 8. The camera track (2026-11-15)

Views over the timeline's time, so a model can show itself off when it plays, a recorded video
shot needs no camera actions, and a video render moves the camera.

- **Model** (`kb_sim::camera_path`): `CameraPath { keys, on }`, a key `CamKey { t, target, yaw,
  pitch, distance, linear }`, held in `Timeline::camera`. Keys are absolute views (what was seen
  when the key was set), not framed against the model. Between keys the camera eases out of one
  and into the next (it rests on each), or with `linear` runs at one speed (a turntable); the
  distance changes evenly (by ratio). The turn is not wrapped, so a key 360° on goes round once.
  Before the first key it is the first, after the last the last.
- **File**: one line, `0 !KINEBRICK CAMERA [off] keys=t:x;y;z;yaw;pitch;distance[l],…`, written
  with the timeline's lines and counted as one of them (`is_timeline`). It doesn't make the
  timeline run the model (`use=` is unchanged by it).
- **Pane**: a **Camera** row under the tracks on the Advanced tab: a tick, **Set view** (a key at
  the play head from the view as it is), keys as diamonds on a line (dashed: steady). Double-click
  the row for a key there; drag a key to move it; click it for **At**, **Ease** / **Steady**,
  **Turn** (degrees), **Look**, **Set view**, **Delete**. Each change is one undo step.
- **Following**: in Simulate, or playing in Build, the view is set from the track whenever the
  play head moves (playing, scrubbing, a reset) and left alone while it stands, so the view can
  still be turned with the model paused. The tick off keeps the view yours in the app.
- **Recording** (`--record-tutorial`) follows the track even with the tick off, unless the recipe
  moves the camera itself (`camera-to:`, `orbit:`). `camkey:T` sets a key from a script.
- **Video**: a video or sequence of the timeline, with the camera as in the view and no
  turntable, takes each frame's camera from the track (`ExportJob::camera_at`): the Fast engine
  directly, Blender through `--camera-path` (each frame's eye and target, keyed in turn).
- Checked: playing and recording a model with keys set by `camkey:`, a file's own `CAMERA off`
  line followed by a recording, a Fast sequence, and Blender keying a path. Not yet: macOS and
  Linux, and a full Blender video started from the Render window.
