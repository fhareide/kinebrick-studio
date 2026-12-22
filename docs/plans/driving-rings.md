# Plan: driving rings (shiftable gearboxes)

Status: **built** 2026-10-26 (see §5). Spec: [S05](../specs/S05-mechanism-solver.md) §4 and §7 (a section
*As built: driving rings* is added with this plan).

## 0. What and why

A **driving ring** slides along an axle extension between two **clutch gears**. The gears spin
freely on the axle until the ring is pushed into one, and the ring's dogs then lock that gear to
the axle. A **changeover catch** (6641) pivots on a second axle. Its tongue sits in the ring's
groove, so turning the catch's axle swings the tongue and pushes the ring. This makes a
two-speed (or two-output) gearbox with neutral in the middle.

Akiyuki's *Ball Factory V3* (`Ball Factory V3_animated.mpd`, submodels *Drive Switch Gears* and
*Shifter*) uses one to send the drive to one of two outputs. Nothing about it runs today. You
should be able to grab the red knob in Drive mode, turn it, and watch the ring slide over and the
selected output start turning.

## 1. Facts this plan rests on (surveyed 2026-10-26)

- **Ball Factory gearbox.** The input axle (body 1056) is at y −202, z −320, along X. It carries
  32073, the 18948 extension and a 76019 24T, driven from below by a 3648b. Two 6542b 16T clutch
  gears sit on it at x 1531 and x 1609 (bodies 1057/1058, free on the axle: correct). Each meshes
  its own 94925 16T output: one above (y −162) and one below (y −242). The 18947 ring is at x 1570,
  0.55 LDU off the extension's centre, so the file is in **neutral**.
- **The ring is glued to the frame.** `ldcad.rs` skips every `SNAP_CYL` that has a `group`. The ring
  and the extension meet only through `group=drivingRing2` (18948: male A9/A10 ridged sections;
  18947: female, `slide=true`). The ring is left with no connectors and ends up rigid with a 64179
  frame it overlaps.
- **The shifter is a lever, not a slider.** Body 1073 (32073 axle 5, two 3713, the 6641 catch,
  32062, and the red 32474 knob) turns in two 87082 pin holes about Z (x 1570, y −242). It already
  has a revolute coordinate (819), so Drive mode can drag it.
- **6641 geometry** (LDraw part coordinates): the pivot axle hole is at (0,0,−20), the handle axle
  at (0,0,+6), and the tongue is an X-axis cylinder of radius 2 at (0,0,−42). The lever arm is
  22 LDU, so a ±8 LDU throw is about ±21° of knob turn. No shadow connector describes the tongue.
- **Precedents.** Swing gears change engagement at run time and rebuild islands
  (`swing.rs`, `rebuild_islands`). `ClosureKind::Channel` keeps a line on a plane fixed in another
  body. Slides get a translation coordinate when they sit on a loop (S05 §7). `limits.rs` already
  computes slide engagement and end stops.

## 2. Design

### 2.1 Grouped connectors (`kb_partdata`, `kb_connect`)

Import `SNAP_CYL` with a `group` instead of skipping it: `Connector.group: Option<SmolStr>`. In
snap matching, a grouped connector matches only a connector of the same group, and an ungrouped
one only ungrouped. This is LDCad's rule. It also stops pneumatic and electric connectors from
matching plain holes later. Count imported groups in the shadow import report.

The ridged sections make `drivingRing2` a **prismatic** joint: the ring turns with the extension
and slides along it.

**Check:** the ring joins body 1056's family as a slide child of the extension, no longer part of
body 0. Re-run the regress models to confirm no other group adds joints that change their results
(`bench/test-pass.json`).

### 2.2 Catch tongue in the ring groove (hand part data + a loop closure)

Add a hand fix for 6641: a **fork** feature, the tongue line (point (0,0,−42), direction X, in part
coordinates). Add a groove feature for the ring (18947, and the older 6539 and 32187 family when
surveyed): the groove's mid-plane, normal along the ring's axis.

At `Mechanism::build`, a fork whose tongue line lies in a ring's groove plane (within 1 LDU, with
the tongue within the ring's outer radius of its axis) becomes a `ClosureKind::Channel` loop
closure. The tongue stays on the groove's mid-plane. Turning and sliding in the plane stay free.
The ring's prismatic joint now sits on a loop, so it gets a slide coordinate (the existing rule).
Turning the knob drives the ring along the axle through the ordinary Newton loop closure.

### 2.3 Engagement (`kb_mech`, new `shift.rs`, modelled on `swing.rs`)

A `DrivingRing { ring, axle, dir, sides: [Option<ClutchSide>; 2], state }` for each ring found:

- `axle` is the body the extension is rigid with, and `dir` is the axle direction.
- Each `ClutchSide` is a clutch gear (part data `clutch: true`: 6542a/b, 18946, 6539, 95462 once
  checked) on its own body that turns on `axle` about the same line. It must be the nearest one on
  that side within the ring's reach, and the side's **engage offset** is measured from the rest
  geometry: half the gap between the gear's clutch face and the ring's end.
- `state` is `Left | Neutral | Right`, from the ring's slide coordinate against the engage offsets,
  with hysteresis of 1 LDU.

**Engaged** adds a rigid rotational coupling between the gear and the axle (ratio 1, carrier =
the axle's parent: Willis with equal speeds). **Neutral** removes it. A state change rebuilds the
islands, as swing gears do. The change happens only when the ring moves (a knob drag). The
solver never changes it on its own.

**End stops:** the ring cannot travel past full engagement. A one-sided slide limit at each engage
offset plus the dog depth (`limits.rs`) stops the knob drag there. Without it the lever would swing
the ring off the extension.

**Detents** (nice to have): on release of a knob drag, snap the ring to the nearest of the three
positions, so it never rests half engaged. The real catch clicks into notches.

### 2.4 Drive mode

Nothing new to build: the knob is already draggable. The status line names the gearbox state while
dragging a shifter ("Gearbox: left gear engaged"). A headless `KB_SHIFT_REPORT` prints each ring,
its sides, offsets and state, and `--shift <ring>=left|neutral|right` sets the state for regress
runs.

### 2.5 Saving

The ring and catch poses are ordinary part positions, so saving a posed model saves the mode.
There is no new metadata. Studio and LDCad see the same thing.

## 3. Tests

- `kb_partdata`: 18947 and 18948 import their `drivingRing2` connectors, and a grouped male never
  matches an ungrouped female.
- `kb_mech` (synthetic): an axle, extension, ring, two clutch gears each meshing an output, and a
  catch on a lever axle.
  - In neutral, driving the axle turns neither output.
  - Turning the lever +21° turns output A only, at the gear ratio. −21° turns output B only.
  - Past full engagement the lever stops.
- Regress: *Ball Factory V3*, `--shift left` and `--shift right`, so that each output's train runs
  and the other stands still.

## 4. Order

1. Grouped connectors (§2.1). This is useful alone: the ring stops being part of the frame.
2. Fork and groove closure (§2.2). Turning the knob then slides the ring.
3. Engagement, end stops and the report (§2.3, §2.4).
4. Detents.

## 5. As built (2026-10-26)

- All four steps are in, as designed. Tolerances found on the way: the ring sits 0.44 LDU off its
  extension's axis in Ball Factory V3, and one gear 0.5 LDU off it, so clutch faces count within
  1.5 LDU of the ring's axis.
- The 6542 dogs sit near the floor of a 12 LDU recess, so `engage` is 9 (18946: 5 of 8). The ring's
  travel is then gap + depth = 13 LDU each way, about 36° of the Ball Factory's knob.
- The clutch gears' own data (`6542a`, `6542b`, `18946`) had an axle bore from `gen-gears`. It is
  round now (they spin free on the axle until locked), and the files are `measured`, so a
  regeneration keeps the clutch features.
- `shift_to` turns the lever with a driver, probing which way moves the ring (and the other way
  when the first runs into a stop), and stops when the ring is there or stops moving.
- Dragging a gearbox lever in Drive mode keeps the motors running (other drags still take over every
  driver), so the gearbox shifts under drive; at its stop the lever just stops (no crank carry-on).
- **Ball Factory V3:** the two modes are *motor* (side 0: the PF L motor through a double bevel, a
  bevel and a 16T) and *hand crank* (side 1: a 16T on a shaft with a liftarm handle). The gearbox
  axle's 76019 24T is the output to the rest of the factory. The file needs three edits for it to
  run: the joint override `0 !KINEBRICK JOINT a=p334 b=p335 kind=rigid` glues the ring (p334) to a frame
  (p335), from before the ring had connectors; the motor's 32270 double bevel is 5.94 LDU off its
  axle (y −156.062, axle at −162; the same in `Ball Factory V3.ldr`); and the 9L axle with its 8T
  that carries the gearbox output on (60485 and 10928 at y −263.07, z −319.37) is 1.1 LDU off the
  line of the 24T and the other 8T on it (−262.50, −320.50). None are proposed by the placement
  check. With them, the motor in mode 0 and the crank in mode 1 each drive 14 meshes of the factory.
