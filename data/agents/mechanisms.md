# Setting up mechanisms

Most mechanisms are **found from the parts**: put them together the way LEGO does and the
simulation follows. Some need a **helper** (a part the app makes and keeps fitted, like a chain)
and a few are set **by hand**. Set by hand only what `live_check` shows is missing or wrong.

## How to tell what is there

- `live_check` → `moving_joints`: every joint that turns or slides, its kind and axis, and
  `set_by_hand`. Rigid joints are not listed unless set by hand.
- `gear_meshes`: each pair, its kind and ratio. `tooth_on_tooth`: the teeth meet tip to tip
  instead of interleaving (`tooth_phase_error` 0 is a perfect fit, 0.5 tip to tip). The mesh still
  drives; `turn_to_mesh` turns a gear so they interleave. `set_by_hand` is true only for a mesh the
  geometry does not give.
- `switched_off_by_hand`: gear meshes and joints the model turns off with an override, though
  the parts would give them. When a mesh or joint the builder wants is missing, look here first:
  `set_mesh` or `set_joint` with `auto` takes the override away.
- `groups`: each group of parts that moves together, with its `state`: `idle` (free, nothing
  drives it), `moving`, `locked` (driven but held, a worm turned from its wheel), `jammed`
  (drives fighting each other), `bound` (a linkage that can't close). `free_motions` is how many
  ways the group can move at once: a gear train is 1, two separate axles 2. It is not a fault.
- `simulation`: the model's switches (gravity, contacts, gear teeth catch pawls, interference
  check while playing).
- `helpers`: chains, bands, strings, flexible axles, hoses, tubes and shocks, each with the parts
  it is fitted `on`. Their pieces have handles like `b1.0` (helper `b1`, piece 0): leave those to
  the helper, which makes them again when its parts move.
- `springs`: bands and shocks that pull or push, `between` which parts.
- `pressed_gears`: gears modelled apart that a spring or band presses into mesh while the model
  plays (a gear tensioner). `in_mesh_now` is false as built; that is expected. **Don't move them
  closer**: play the model, or drag in drive mode, and they mesh.
- `timeline`: the tracks that drive the model when it plays: each motor, and any part driven like
  one, with its speed. `groups` read `driven` and `state` as these tracks drive them, also
  before the model has played. Two tracks on one gear train fight: the train jams.
- `problems`: what stops the model, with `parts` to blame and `fixes` the app can apply.
- A picture with `overlays: ["joints", "gears"]` and `isolate: ["moving"]` shows the same.

## What is not a fault

Real LEGO is loose, and the app models it so. Don't propose changes for these unless the builder
asks or `problems` lists them:

- An axle in round holes **turns and slides** (`turnslide`): that is how it is built. What stops
  it sliding out is bushes and parts beside it.
- An axle or bush that turns freely with nothing on it, such as a band's anchor.
- Groups that are `idle` with no motor: they move when dragged in drive mode (`D`) or given a
  timeline track.
- `in_mesh_now: false` on `pressed_gears` while the model is at rest: the distance now is more
  than the mesh distance until the spring pulls them in.
- A helper's pieces (`b1.0`) in `coverage`'s `without_connector_data`: the helper joins them.
  Other parts listed there join nothing; the **Missing data** overlay (`missing`) shows them.

Suggest a change only for what the builder wants to move differently, or for a listed problem.

## Found from the parts

Nothing to set up. If one is missing, the parts are usually not quite where they should be:
check `problems` for near misses, and the placement.

| Mechanism | Notes |
|---|---|
| Rigid assemblies: studs, axles in axle holes, pins | |
| Turning on a pin or axle; hinges, turntables | Click-hinge detents are not modelled |
| Turning and sliding: an axle in a round hole | |
| Sliding on two parallel axles, along guides | Travel from the parts |
| Universal joints | Drive turns through; both halves stay together, so what rests on one is held |
| Linkages: four-bar, crank and slider, Watt, steering | Dead points and binding are reported. To build one, `close_loop` turns the links to meet (see `parts`) |
| Spur, bevel and crown gears; worm drives | A worm locks when turned from its wheel |
| Rack and pinion | |
| Planetary sets, differentials, gearboxes, driving rings | |
| Turntable teeth, knob wheels | |
| Friction drive: a tyre or wheel touching another rim to rim | No slip |
| Slip clutch gear (76019) | Slips instead of jamming |
| Gears a spring or band presses together (tensioners) | Listed in `pressed_gears`; mesh while playing |
| Motors | Every connected motor runs at its rated speed |
| Ratchets and pawls, trip levers, latches | Need **Gravity** and **Contacts** on |
| Pendulums, counterweights, seesaws | Need **Gravity** on |

## Helpers

`add_helper` fits one on the parts you name, as the builder's own key does, and keeps it: one
undo step. The parts must be in place first (`add_part`); the helper makes its own pieces (the
links, the belt, the bent axle) and makes them again when its parts move.

| Mechanism | `kind` | `parts` | The builder's key |
|---|---|---|---|
| Chain or tread round sprockets | `chain` | the sprockets or wheels (two or more, in one plane) | **Wrap a chain** (`W`) |
| Rubber band: a belt over pulleys, or a spring pulling a lever | `band` | the pulleys, pins or axles it goes round | **Add a rubber band** (`B`) |
| String: winch, pulley block, hanging hook | `string` | the part it is tied to, the pulleys and the drum | **Add a string** (`Shift+B`) |
| Flexible axle between two axle holes | `flexible_axle` | the two parts, each with a free axle hole | **Add a flexible axle** (`J`) |
| Hose | `hose` | the two parts | **Add a hose** (`Ctrl+H`) |
| Pneumatic tube | `tube` | the two parts with the nipples | **Add a pneumatic tube** (`Shift+J`) |
| Electric cable (Power Functions, 9V, Powered Up) | `cable` | the two parts: a battery box, regulator or hub and a motor, or two cables' plugs | **Add a cable** (`Shift+C`) |
| Shock absorber, linear actuator | `shock` | the shock itself, placed with one end on a pin | **Fit a shock absorber** (`K`) |
| Valve with a lever to drive | (the builder) | | **Split a valve into box and lever** (`Shift+V`) |

- The answer gives the helper's id in `helper` (`f1`, `b1`, `c1`), how it fits in `fit` (a
  chain's links and slack, a band's stretch, an axle's length), and `changes` as every edit does.
  A `warning` means it does not fit well: `undo`, or try `resize`.
- The app picks the size: the chain's number of links, the belt, the axle's length. `resize`
  steps from that: `1` is one link more, the next belt up, the next axle length, a rounder bend
  for a hose or tube; `-1` the other way. A band's answer lists the `sizes` there are.
- A chain turns its gears a little so the teeth meet its links (`notes` says which). A belt
  between pulleys of different sizes sets their ratio; a band between a fixed part and a lever is
  a spring (see `springs` in `live_check`).
- `remove_helper` with the id takes a helper out with all its pieces. To change one, remove it
  and add it again. `live_check` lists them under `helpers`.
- Strings, hoses, flexible axles, tubes, cables and shocks go on parts of the main model, not
  inside a submodel.
- A cable takes the wire the two sockets need. A motor's own lead that is too short, or that
  goes to a 9V socket, gets an extension cable in between. A lead has one length: no `resize`.
- The parts you named are left selected in the window (when a helper is refused, the builder's
  selection stays as it was).
- A chain lift with special links (a 3873 or 3249 link every few, to carry balls), or parts
  pinned to tread links: `add_helper` lays plain links only. The builder's chain editor swaps
  links (pick 1 in every n) and copies parts onto the picked links; ask the builder to do it.

### How a chain is written

A chain is a `FLEX` block in the model, read again whenever the model opens:

```text
0 !KINEBRICK FLEX BEGIN id=f1
0 !KINEBRICK FLEX family=technic_chain part=3711 colour=0 pitch=16 rear=0,0,0 front=0,0,16 axis=1,0,0
0 !KINEBRICK FLEX wheel=p3 n=8 at=0,0,0 axis=0,0,1 side=in
0 !KINEBRICK FLEX wheel=p4 n=12 at=0,0,0 axis=0,0,1 side=out
0 !KINEBRICK FLEX link=5 part=3249 rear=0,0,0 front=0,0,16 axis=1,0,0
0 !KINEBRICK GENERATED BEGIN hash=…
1 … 3711.dat (the links)
0 !KINEBRICK GENERATED END
0 !KINEBRICK FLEX END
```

- `family` and `part`: the links (`data/flex.ron` lists each family's parts); `pitch` and
  `rear`, `front`, `axis`: the link's two pins in its own frame.
- `wheel=`: a sprocket by its `!KINEBRICK ID` (`p3`), its teeth `n`, its engagement circle (`at`,
  `axis`, in the wheel's own frame) and `side` (`in`: round it; `out`: a tensioner against it).
- `link=K part=…`: link `K`, counted from the chain's first, is that part of the family. Plain
  links stay the chain's `part`.
- The `hash` covers the generated lines: a block written or changed by hand has a wrong hash,
  so the app treats its links as plain parts until the chain is laid again. You need not work it
  out: write the intent lines, and the builder's **Wrap a chain** or a move of a wheel lays the
  links again and stamps the block.

## By hand

Each change is one tool call and one undo step, saved as a `0 !KINEBRICK` line when the builder
saves. The builder can make the same change in the **Mechanics** pane, **Connections** tab: `C`,
select the part (or two parts with `Ctrl+click`) and pick the link.

| Need | Tool | The builder's button |
|---|---|---|
| A problem with a fix | `apply_fix` with its `problem` and `fix` numbers | **Checks** tab: **Apply** |
| A joint the app got wrong (fixed that should turn, or the other way) | `set_joint`: `rigid`, `turn`, `slide`, `turnslide`, `none`; `auto` goes back to what was found | **Turns**, **Slides**, **Turns and slides**, **Rigid**, **Reset**; **Remove** |
| Two parts that should be joined but are not touching | `set_joint` with an `axis` | **New link** |
| Gears that should mesh but are not found, or the other way | `set_mesh`: `auto` when `switched_off_by_hand` lists it, else `on` or `off` | **Gears mesh** |
| A belt or link the parts can't show | `set_ratio` (negative: the other way) | **Fixed ratio** |
| A joint that should stop at an angle or distance | `set_limit` (`a` holds, `b` moves; degrees or LDU from as built) | `D`, drag to the stop, **Limit here** |
| A brick that slides along others (drawer, door) | `slide_along` | **Slides along…** |
| The part that stands still (the frame) | `set_frame` | Selection pane: **Make this the frame** |
| A part that should stop against everything it meets | `set_collide` | |
| Gears tooth on tooth (`tooth_on_tooth`) | `turn_to_mesh` (moves a gear less than a tooth) | Select the mesh: **Turn to mesh** |
| A cam: a part that pushes a follower as it turns | `find_cams` looks through the whole mechanism and saves those it finds (`cams_new`: the cam and its follower); it can take a while | Mechanism pane, **Cams**: **Find cams** |
| Two parts that should stop against each other where they meet (a lever on its rest) | `set_stop` with both; `on: false` takes it away, or lets a pair the live contacts stop pass through each other | Select both: tick **Stop** |
| A chain link that should push a part (a slider, a lever) | (the builder) | Select the link and the part (Shift+click), right-click: **Make cam…** (a chain cam) |

## Switches per model

`set_simulation`, or the Mechanism pane's **Simulation** switches, off in a new model: `gravity`,
`contacts` (needs gravity), `gear_teeth_catch_pawls` (needs contacts), and the
`interference_check` while playing. Turn on only what the model needs: they slow a big model.
`floor` stands a vehicle on its wheels on a flat floor, where it drives (it needs wheels).
`real_motors` makes motors slow and stall under load, from their power; it is not saved and not
an undo step, and the model opens with it off. `live_check` shows them under `simulation`.

With gravity on, a part gets its weight once something moves it; a cam's follower resting on its
cam has it from the start, so it comes down onto the lobe. `set_weight` with parts and
`always` (a counterweight hung on a joint that nothing drives), `never` (a part that should float)
or `auto`; it sets each part's whole body. `live_check` lists those set under `weight`. A loose
group, joined to nothing that reaches the frame (a plate on rollers), stays where it is built
until `set_rest` with one of its parts and `on: true`: then it has weight and lies on what is
under it. `live_check` lists those under `resting`.

## Motors and the timeline

Each connected motor gets a track on the **Timeline** (Play pane, **Advanced** tab, in Simulate):
+100 % of its rated speed, forward, from the start. Any turning or sliding part can get a track
too (a hand crank): `set_motor` with the part and a `speed` in rpm (LDU/s for a slide), or the
builder's **+ Track (selected)**. A motor's `speed` is in % of its rated speed. `keys` change
speed or direction over time; `on: false` stops a track; `remove` takes a part's track away.
**Real motors** (`set_simulation` `real_motors`) makes motors slow and stall under load.

Then `simulate` to see it run: `moved` says what turned (degrees, rpm now) or slid (LDU).

A pneumatic pump gets a track too (**Run as motor**): `set_motor` on the pump, `speed` in strokes
a minute.

## Battery boxes and speed regulators

A motor wired by cables to a battery box or a speed regulator runs at the controller's setting,
not on its own track. `set_controller` with no setting lists them: each one's `part`, `setting`
(0 is off) and the `motors` wired to it. `set_controller` with the controller (or one of its
motors) and a `setting` flips the switch or turns the dial: positive forward, negative backward,
up to its steps. It is not saved and not an undo step: every controller opens off, as the
builder's own clicks are. Set it, then `simulate`.

A motor that plays without turning: check it is wired (`motors` lists it) and the controller is
on. A plug seated the other way round turns the motor the other way (see the help, *Which way the
motors turn*).

## Hub programs (Pybricks)

A Powered Up, Control+, Boost or SPIKE hub runs a MicroPython program the Pybricks way, while the
model plays. `hub_program`:

- With no `hub`: the hubs in the model, and how each program did in the last run.
- With `hub` alone: its `program` text, the `ports` and the part on each, and its last run.
- With `program` (the whole text), `file` or `ports` (`{"A": "m1"}`): writes them. The program is
  a `.py` file beside the model, written at once (so the model must have been saved: ask the
  builder). Which file the hub runs and what is on its ports is a `PROGRAM` line in the model,
  one undo step. A `check_error` in the answer is a syntax error found before running.

`simulate` then runs it: `hubs` in the answer gives each one's `state` (running, ended, failed),
its last lines of `output` (what it printed) and an `error` with its line. Write programs with
`from pybricks.pupdevices import Motor` and `from pybricks.parameters import Port`, a motor on its
port (`Motor(Port.A)`), and `wait` from `pybricks.tools` for time.

The devices a port can have, with their Pybricks classes:
- `DCMotor` for a motor without an encoder, and `Motor` for one with an encoder.
- `ColorDistanceSensor` (88007).
- `ColorSensor`, `UltrasonicSensor` (mm, to 2000) and `ForceSensor`, the SPIKE sensors.
- `TiltSensor` and `InfraredSensor`, the WeDo 2.0 sensors.
- `Light` and `ColorLightMatrix`.
- `PFMotor(sensor, channel, Color.RED)`: a Power Functions motor the Colour and Distance Sensor
  drives over infrared. It isn't on a port: put it in `ports` under its channel and output,
  `{"PF1R": "m3"}` (`PF1R` to `PF4B`, R red, B blue). Speeds go in 7 steps, and each command takes
  Pybricks about 250 ms.

Sensors read what their eye sees in the model, an estimate.

The hub's own `hub.imu` (all but the Powered Up hub), `hub.buttons`, `hub.light`, and the Prime
hub's `hub.display` and `hub.speaker` work too. A Powered Up Remote in the model is found by
`Remote()`.

Only the ports the hub has are used: A–B on the Powered Up and Essential hubs, A–D on the Technic
and Move hubs, A–F on the Prime and Inventor hubs.

## Pneumatics

Air goes from a pump (or a tank) through valves to cylinders, in `tube`s. A valve sends the air
one way (`1`), the other (`-1`) or is closed (`0`), by its lever. `simulate` with `valves`
(`[{"part": "p4", "position": 1}]`) sets them as the run starts; the answer's `air` gives each
valve's position and the highest pressure. A valve drawn in one position as a single part can't
be worked: the builder splits it into box and lever first (select it, `Shift+V`). To throw a
valve during a run, give its lever a track with `keys` (`set_motor`).

## Not simulated yet

Say so rather than set something up that will not work: ball joints (towballs), torsion and leaf
springs, pullback and wind-up motors, escapements, a hand crank that coasts after it is let go,
and a universal joint's speed ripple.
