# Mechanism coverage

Goal: every LEGO mechanism simulates. Most are found from the parts; some are fine to set up by
hand, as long as the tool for it is good. This is the list to work through: what works, what is
partly there, and what is missing, with how each is (or should be) set up.

**Setup** says how a mechanism comes to be in the simulation:
- **Auto**: found from the parts, nothing to do.
- **Helper**: a build helper places it and records it (`FLEX`, `BAND`, `CURVE`, `SPRING`).
- **By hand**: an override line the user makes with a tool (Edit connections, a menu).
- **None**: no way yet.

Status as of 2026-11-04 (`main` at 29f6f2b).

## 1. Joints and linkages

| Mechanism | Status | Setup | Notes |
|---|---|---|---|
| Rigid assemblies (studs, axles in axle holes, pins) | Works | Auto; `JOINT kind=rigid` by hand | |
| Turning on a pin or axle | Works | Auto; `JOINT kind=turn` | Friction pins are marked, but friction isn't simulated (see 6) |
| Sliding (on two axles, along guides, bricks along a row) | Works | Auto; **Slides along…** | Travel from part data, `LIMIT`, `COLLIDE` |
| Turn and slide (axle in a round hole) | Works | Auto; `JOINT kind=turnslide` | |
| Closed loops: four-bar, crank–slider, pantograph, Watt, steering trapezoid | Works | Auto | Dead points and binding are reported |
| Scotch yoke (roller in a channel) | Works | Auto | |
| Pin in a slot (an arm resting on a pin, a slotted lever) | Works | **Pin in slot** between two bodies; `JOINT kind=slot` | Straight slots along the slotted part's long side; both parts must be held by other joints too |
| Hinges, click hinges, turntable top on base | Works as a turn | Auto | Click-hinge detents aren't modelled |
| Joint limits | Works | Drag in drive mode, then **Lower/Upper limit here** | Also on an arm turning on a spinning pin |
| Ball joints (towballs, 2-way ball joints) | **Missing** | None | No spherical joint in the solver |
| Universal joint bent at an angle | Partial | Auto | Equal speeds; the speed ripple isn't modelled |

## 2. Gear trains

| Mechanism | Status | Setup | Notes |
|---|---|---|---|
| Spur, bevel, crown gears | Works | Auto; `MESH on=` by hand | Tooth phase warning |
| Worm drive (self-locking) | Works | Auto | |
| Rack and pinion | Works | Auto | Rolls off the rack's end |
| Planetary sets, differentials (open) | Works | Auto | Single-part diffs are opaque |
| Swing gears: one-way drives, reversers | Works | Auto | |
| Driving rings, gearboxes, changeover catch | Works | Auto | |
| Belts the geometry can't show | Works | `RATIO`, via Edit connections | |
| Turntable teeth driven by a gear | Works | Auto | 60T, 56T (Type 1 and 2) and 28T tops; example: Old turntable |
| Knob wheels (32072) | Works | Auto | 1:1, side by side or crossed; knob wheels only; example: Knob wheels |
| Friction clutch gear that slips under load (76019 / 60c01) | Works | Auto; lock in the pane (`CLUTCH a=… locked`) | Slips instead of jamming; with Real motors above 3.75 N·cm, the gear then held (not turned back by the load); example: Slip clutch |
| Gears on a gear that doesn't line up (off-axis meshes) | Partial | `MESH on=true` | No tool to fix tooth phase |

## 3. Flexible transmissions

| Mechanism | Status | Setup | Notes |
|---|---|---|---|
| Chains and treads, conveyors with fittings | Works | Helper (`FLEX`) | Links ride the path; fittings carried |
| Rubber bands on pulleys | Works as a ratio | Helper (`BAND`) | No slip, no stretch as a spring |
| Flexible axles | Works | Helper (`CURVE`); auto for LDCad shapes and straight parts | Others are drawn as built; a tip in a pin hole is the end part's bearing; example: Flexible axle |
| Strings, winches, pulleys with string | Works (phase 6) | Helper (`STRING`) | Exact length limit, drums wind, pulleys roll, hanging loads swing in a plane |
| Pneumatics: pumps, cylinders, valves, hoses | Works (phase 7) | Helper (`CURVE` tubes) + port data; *Split valve* | Pressure per section, valves as joints, pumps with spring return and a most; motor compressors stall under Real motors |

## 4. Springs, actuators and stored energy

| Mechanism | Status | Setup | Notes |
|---|---|---|---|
| Shock absorbers as real springs | Works | Helper (`SPRING`) | Weight, bounce and settle; drag to compress |
| Linear actuators (small and large) | Works | Helper (`SPRING`) | Screw, self-lock, end clutch |
| Rubber band used as a spring (pulling a lever back) | Works (phase 5) | Helper (`BAND`) | A spring unless two or more anchors turn in one part (then a belt); `mode=` overrides |
| Torsion or leaf springs (flex parts bent as a spring) | **Missing** | None | |
| Pullback and wind-up motors | **Missing** | None | |

## 5. Contact and intermittent motion

| Mechanism | Status | Setup | Notes |
|---|---|---|---|
| Cams: lobe lifting an arm or plunger | Works | Auto; **Turn off** in Edit connections | New in 2077763 |
| Stops: a part resting against another | Works | Auto with weight; **Add stop** in the Mechanism pane | Pairs switch off in the pane (`CONTACT … off`) |
| Geneva drive (pin entering a slot) | Works | Auto (as cams) | An indexing drive: two measured walls that move on a step a turn; example: Geneva drive |
| Ratchet and pawl | Works | Auto | A pawl on gear teeth sits in a gap (phase 4b): it trails its pin to catch; examples Ratchet, Tripped ratchet |
| Escapement (clock, ratchet-driven step) | **Missing** | None | Needs ratchet plus a pendulum or balance |
| Friction drive: tyre on a wheel or gear | Works, no slip | Auto when rims touch; **Driven by friction** by hand | Example: Friction drive |
| Trip levers, latches, triggers (GBC) | Works | Auto | Sliding contacts (phase 4b); example Latch. A trip that steps a wheel a tooth at a time needs a steady pull (phase 5 or 6) |

## 6. Gravity, weight and free motion

| Mechanism | Status | Setup | Notes |
|---|---|---|---|
| Parts held by springs, with weight | Works | Auto (with a shock) | |
| Balls in a ball run (GBC) | Works | `BALLSOURCE` / `BALLSINK` | |
| Pendulum, counterweight, swinging arm with nothing driving it | Works | Auto | Phase 1; `GRAVITY off` / `dir=` |
| Seesaws, tippers, levers tipped by a ball's weight | Works (seesaw); tipper unchecked | Auto | Balls push weighted parts; no tipper example yet |
| Friction in joints (friction pins holding a pose) | Works | Auto | Breakaway from `data/torque.ron` (an estimate); plain pins rub by the load they carry |

## 7. Power and driving

| Mechanism | Status | Setup | Notes |
|---|---|---|---|
| Motors at set speed, or Real motors (torque, current) | Works | Auto; `POWER` | Power units, battery |
| Hand crank (drive mode `D`), timeline tracks | Works | Auto | |
| Hand-turned input left alone (a crank you let go) | Partial | | Stops at once; nothing coasts |
| Sensors and control (switches, a motor stopped by a limit) | **Missing** | None | A timeline can only script it |

## Decisions (grilled 2026-11-04)

- **Bar, per mechanism.** Most mechanisms only need to *look right* (kinematics, about the right
  timing). The ones gravity, springs or friction decide must *behave right*. Each phase says
  which bar each mechanism meets.
- **Auto if clear, else a tool.** A mechanism is found from the parts when they make it
  unambiguous. Where intent is ambiguous, a guided tool sets it up (click the parts, the app
  proposes, you confirm). Everything found or set up is listed in one place, the Mechanism pane.
- **Proof, two kinds.** Box-part unit tests for the solver. An example model per mechanism in
  `data/examples`, which is also a help demo and runs headless with an expected result. I build
  the examples from real parts, you review them, and your own models (PlatformJumper, the GBC
  builds) are extra checks.
- **Priorities.** All build types count the same. The order follows the dependencies.
- **Out of scope.** Programs, sensors and hubs (only "a switch stops the motor" on the
  timeline). Loose parts falling and tumbling. (Since 2026-11-09 a vehicle standing on a floor
  on its wheels is in scope: [sim-engine](sim-engine.md) SE9; since 2026-11-10 so is an
  assembly marked to rest on the model, such as a turntable on rollers: SE10. Named `CONTACT` stops giving way
  to a drive goes with its SE5: every contact holds.)
- **Gravity.** Every island with freedom left over by the drives and loops gets the per-island
  mass-matrix step that spring islands use today (`spring_motion`, `solve.rs`). Driven trains
  stay kinematic with ideal motors. On by default, with a per-model switch saved in the file.
  The Problems pane says when a part only stays up because of friction or a stop.
- **Friction, breakaway.** Friction pins and axles hold until the load's torque passes a
  breakaway value, then move with drag. Plain pins swing free. A drag overcomes friction.
- **Ball loads, always.** Ball contact forces reach any part that has weight, with or without
  Real motors (today they need Real motors).
- **Contacts, live.** Bodies get general one-sided contacts from the collision shapes each step
  (extending today's contact stops into pushes, with gravity and springs). Cams keep their exact
  measured profiles.
- **Slip clutch.** With ideal motors it slips when the train would jam. With Real motors and
  gravity, it slips above its rated torque.
- **Ball joints.** A true 3-degree-of-freedom spherical joint, found from ball and socket
  parts, with cone limits.
- **Springs from bands and flex parts.** A band between pins (not round pulleys) pulls with its
  stiffness, in the same spring step as shocks. A bent flex beam or axle is a bending spring
  from its rest shape.
- **Strings.** A tension-only rope of fixed length: it can go slack but not stretch, winds on
  drums, runs over pulleys, and a hanging load swings under gravity.
- **Pneumatics.** Air networks with pressure. Hoses join pumps, valves, tanks and cylinders into
  networks, each with a volume and a pressure. Pumping adds air, and a cylinder's force is
  pressure × area. Valves route and switch, and tanks store. No leaks.
- **Tools.** A Mechanism pane lists every coupling, contact, limit, spring, string and air
  network, each with on/off and Edit, plus Add stop and Add limit. Edit connections keeps the
  badges on the parts.
- **Performance.** (Replaced 2026-11-09 by [sim-engine](sim-engine.md) D7: the median model
  with a drive, about 860 parts, in real time at 240 Hz with Real motors, gravity and contacts.)
  60 fps up to about 500 parts. Bigger models may run slower than real time
  with a note, and never freeze: heavy work goes off the UI thread.
- **Form.** This master plan. Each phase is grilled in detail when it starts. UI phases can run
  as parallel sessions; solver phases go one at a time, since they all touch `solve.rs`.

## Phases

Each phase ends with its unit tests, its example models running headless in the test suite, a
help page, and a row in the tables above turned to Works.

### Phase 1: Gravity, friction and live contacts (phases 1 and 2 merged)
Grilled 2026-11-04. Gravity doesn't ship without contacts, so parts never fall through each other.

- **Island dynamics.** Generalize `spring_motion` (`solve.rs`) into a dynamics step for every
  island with freedom left by its drives and loops, springs or not. Driven islands too: a part
  hanging off a motor-driven crank swings while the crank keeps its set speed (ideal motors
  don't feel the load; Real motors do). `SpringPhysics` becomes the model's physics: masses,
  gravity, spring rate. It is built whenever the parts have masses.
- **Start.** Gravity acts from the first step: an arm built sticking out on a plain pin falls and
  swings to rest. The Problems pane notes parts that fall at start.
- **Down.** +Y as LDraw builds. A `0 !KINEBRICK GRAVITY dir=x,y,z` line sets another down, and
  `GRAVITY off` switches gravity off for the model. On by default.
- **Friction.** Friction pins and axles hold until the load passes the breakaway torque from
  `data/torque.ron` (`friction_joint_ncm`, an estimate to measure), then slip with that torque
  against the motion. Other joints get its plain-bushing drag. A drag in drive mode overcomes
  friction.
- **Live contacts.** One-sided contacts between parts of different bodies, from the collision
  shapes, solved with the dynamics:
  - **Which pairs:** every pair that can meet, less pairs overlapping as built (pins in holes,
    joined parts), gear meshes and cams (cams keep their profiles). Each pair can be switched off.
  - **Bounce:** low restitution (about 0.2), so it knocks back a little and settles fast.
  - **Rubbing:** sliding friction with one coefficient for ABS on ABS (about 0.3).
  - **Driven pushes:** a motor-driven part pushing into the frame jams; the train stops (or
    stalls with Real motors) and Problems names the parts. A weighted part in its way is pushed.
  - **Replaces** today's `CONTACT` / `COLLIDE` stops, which become "always on" pairs.
- **Ball loads.** Ball contact forces push any weighted part, with or without Real motors.
- **Done:**
  - a pendulum swings at its period
  - a counterweight balances a lever
  - a friction-pin arm holds and slips past breakaway
  - a ratchet and pawl holds a load and clicks over the teeth one way
  - a Geneva wheel steps 90° a turn and is locked between steps
  - a GBC tipper tips when a ball lands
  - a latch holds and releases
  - PlatformJumper still runs, and nothing freezes (performance target above)
- **Examples:** Pendulum, Seesaw, Ratchet and Cam are in. Geneva, latch and ball tipper are built
  by Fredrik in the app and wired up as they come (a Geneva needs a locking disc from ordinary
  parts; a star wheel on a plain axle only spins). Phase 3 goes ahead meanwhile.
- **Also in:** Problems notes parts that fall as soon as the model plays.

### Phase 3: Mechanism pane and setup tools
Grilled 2026-11-04; starts once phase 1's examples are done.

- **The Mechanism pane** lists what is simulated, grouped and collapsible: Gears, Chains &
  bands, Cams, Springs & actuators, Stops & limits, Gravity & contacts. Each group shows a count;
  open, its rows name the parts, with on/off and a focus button that highlights them.
- **Contacts** show as the rule (live where weight is involved; the model's Gravity switch), the
  pairs touching now, the named stops (`CONTACT`), and the pairs switched off, each with on/off.
  Switching one off writes `0 !KINEBRICK CONTACT a=… b=… off` (an override with undo and an
  Edit connections badge, like `CAM … off`).
- **Add stop:** select two parts (Shift+click), then **Add stop** in the pane or the right-click
  menu (writes `CONTACT`).
- **Limit by dragging:** in drive mode, drag a part to where it should stop; a bar by it offers
  **Lower limit here** / **Upper limit here** / **Clear** (writes `LIMIT`, one undo step).
- **Friction drive:** two round parts (tyres, wheels, bushes) on parallel axles touching rim to
  rim are found as a friction drive, the ratio from their radii; Edit connections turns one off
  or adds one by hand (**Driven by friction**).
- **Done:** every row of the tables above that works can be seen and switched in the pane, and
  a stop, a limit and a friction drive can each be added without typing a line.

### Phase 4: Data and small couplings
- Turntable teeth as a gear (the 99009 / 48452 / 18939 family), and knob wheels (32072: a new
  gear kind for crossed axes, 4 teeth).
- Flexible axles carry the turn from end to end (a 1:1 coupling between the end bodies).
- Slip clutch (76019 / 60c01) as decided above.
- **Done:** an example each turns the right way at the right ratio, and the clutch slips instead
  of stalling.

Grilled 2026-11-05. Already there: the 60T and 28T turntable tops mesh as gears, and `CURVE`
flex axles couple their ends 1:1 (build-helpers B5).

- **Turntables.** Add gear data for the Technic Turntable Type 1 and Type 2 tops (56 teeth),
  measured from the library geometry.
- **Knob wheels.** A new mesh kind, found when two knob wheels touch, with the axles crossed at
  a right angle or side by side. Always 1:1, knob wheel with knob wheel only.
- **Flex axles, however made.** Any flexible axle whose two ends sit in axle holes turns them
  1:1: LDCad-shaped submodels and straight flex axle parts, not only the `CURVE` helper.
- **Slip clutch, ideal motors.** When the train past the clutch would jam (a stop, a limit, a
  jammed worm), the clutch gear lets go of its axle: the motor side keeps turning, the blocked
  side stays, and it grips again once the load frees.
- **Slip clutch, Real motors and gravity.** It slips above 3.75 N·cm, the middle of the
  stamped 2.5–5 range, kept in `data/torque.ron` until measured.
- **Showing it.** The gear is tinted while it slips, and its Mechanism pane row says Slipping.
  The row's switch locks it so it never slips (a connection override line, with undo).
- **Examples.** I build them (old turntable, knob wheels, a flex axle made as an LDCad shape, a
  clutch slipping at a stop), with tracks and tests; Fredrik checks them in the app.

### Geneva drives (grilled 2026-11-05)
- **Two-sided cams.** An indexing drive is found by the cam search: the crank turned three
  times with the star moved only as far as it is pushed. The same step every turn means two cams,
  a measured wall each side of the star, that move on by that step each turn. Any pin in a slot
  that indexes is covered the same way.
- **Locking:** what the build holds. The walls close in where a slot or a locking disc holds the
  star; elsewhere the star stays put, as its bearing holds it.
- **Example:** Geneva drive, built from thin liftarms (spokes) and a crank with an axle end as
  the pin. An indexing drive wins over a plain cam found the other way round.

### Phase 4b: Sliding contacts (grilled 2026-11-05)
Building the latch showed what live contacts could not do: a stop held one point of one part
against a plane of the other, so a pin sliding along a part sank in and passed through, a part
squeezed between a drive and a weighted part passed or stalled, and stops between parts that had
swung apart lingered.
- **Re-measured each step.** While two parts touch, each stop's point and normal are measured
  again from the shapes every step; a stop goes as soon as its parts are apart.
- **A drive always wins over weight.** The weighted part is pushed; friction slides against a
  drive and holds only against weight.
- **Chains.** A drive pushes through any chain of weighted parts (the wheel turns back so the
  pawl can lift). It jams only where the chain ends at the frame or another drive, and Problems
  names the parts. Live contacts never pass through; only named `CONTACT` stops keep their
  give-way.
- **Settling.** Pins and axles turning in round holes lose a little each swing: a free swing
  halves in about 5 s, so released levers and catches settle. Driven parts are not damped;
  friction pins keep their own friction.
- **Real motors.** Weight pushed through contacts loads the motor, so a small motor lifting a
  heavy latch can stall.
- **Done:** a catch latch (a weighted lever held by a hanging catch, released when a crank moves
  its blocker), a crank-tripped ratchet (a weighted wheel stepping a tooth or two per turn) and
  a GBC ball tipper work without warnings and settle; the existing examples and the performance
  target hold. I build the examples and check them.
- **Built (2026-11-06):**
  - Contacts left the exact rows. The motion found without them is projected, in the
    island's mass metric, onto "nothing moves into what it touches" (projected Gauss–Seidel on
    the pushes). Friction grips parts nearly at rest against each other (up to 0.3 of the
    push); a contact whose push can only move its parts within the friction angle locks, where
    nothing drives. What cannot make way is a jam (**Stopped at a limit**).
  - Every touching pair is measured again each step (`World::contacts`: up to four points, one
    normal from the closest points); stops go once the pair is 2 LDU apart, and an overlap a
    step leaves is pushed out (10 /s). A live pair is never let through.
  - **Teeth** (grilled: "Teeth catch a pawl"): a part resting on a spur gear's rim also gets
    the push of a tooth flank (20°) facing the way the teeth run. A trailing pawl locks; a
    leading one is lifted over. The old Ratchet only caught through the friction shortcut.
  - A part only its weight turns is no cam (it meets what it touches as a live contact); parts
    a timeline track turns still are.
  - Plain pins already rub by the load they carry, so released parts settle in a second or
    two; the 5 s half-life drag applies to joints with no rubbing of their own.
  - Examples **Latch** and **Tripped ratchet**. The tripped wheel drops until its weight
    hangs: stepping a tooth a turn needs a steady pull, not a weight that swings down.
  - **Not yet:** the ball tipper (the headless ball test feeds no ball forces to the mechanism,
    so it is built and checked in the app), and a Real-motors test of contact load.

### Simulation switches (grilled 2026-11-06)
Playing a big model (Hockey Stick Lift) waited a long time on the cam search, and live contacts
and gravity slowed every step.
- **Cams on demand, saved.** No search when a model loads. **Find cams** (Mechanism pane) looks
  at every candidate on a worker and saves what it finds as `CAM a=… b=…` lines (one undo
  step); only saved pairs are measured on load. `CAM … off` still switches one off.
- **Switches, off by default, per model:** Gravity (`GRAVITY on`, or `dir=`), Contacts
  (`CONTACTS on`, needs gravity), Gear teeth catch pawls (`TEETH on`, needs contacts), and the
  interference check while playing (`INTERFERENCE on`). A **Simulation** group at the top of the
  Mechanism pane holds them. Masses are only computed with gravity on.
- **Examples** carry the lines they need (Pendulum, Seesaw, Ratchet, Cam, Geneva drive, Latch,
  Tripped ratchet). Hockey Stick Lift plays 3 s in 1.5 s headless (14 s with everything on).

### Cams picked by hand (2026-11-06)
- **Profiles, not live contacts.** Asked whether a picked pair should just collide in the
  simulation. Measured headless on Cam and Geneva drive, the `CAM` line against `CONTACTS on`:
  profiles are 5× (Geneva) to 65× (Cam) cheaper a step and exact; live contacts let the arm
  drift off the lobe's timing (up to 26°) and flung the Geneva star 32° past its second step at
  20 rpm (80° off at 120 rpm). Live contacts stay for parts only their weight moves.
- **Make cam** (Mechanism pane, under Cams): **Set cam driver** from the selection, then **Make
  cam** for what is selected next. One `CAM` line per driver body × pushed body, driver first.
  A saved line's `a` is now always the cam (`cams::saved_pairs`); it was matched either way
  round. Find cams already saved them cam first, so models keep working.
- **Why not:** `cams::why_not` names what keeps a pair from being a cam (no axle, the frame,
  another carrier or already linked); the button's tooltip says it before saving, and a saved
  pair that measures to nothing is listed as **no cam** with **Remove**.
- **Both ways by hand** already held: driving the Geneva star turns its crank while the pin is
  in a slot, and a follower driven into its cam stops on it.
- **The far side too.** A plain cam was one wall: lifted off, the follower passed through any
  part of the cam on its other side. Each cam is now also measured from the surface the
  follower rests on outwards, within its travel; where it meets the cam it gets a second wall
  the other way (`Cam::far`, named by the same parts, listed with its cam as "held both
  sides"). The solver already held a follower between two walls (as the Geneva's). The Cam
  example has none (nothing over the arm within its travel).

### Checked against MuJoCo (2026-11-06)
An export to MuJoCo (`kb_sim::mjcf`, `tools/mujoco`) runs the examples beside our engine.
- **Found and fixed:** a beam on a pin that turns too got its weight twice (the pin's joint and
  the beam's were separate islands: the model switched gravity on after building them), so it
  swung 1.5 times too fast. And a fixed joint drag (1e-5 N·m·s) stopped a few-gram beam in
  under a second: it is now the 5 s half-life drag, scaled to what each joint carries, with a
  hair of fixed drag (1e-7) that keeps a free pin from spinning.
- **Agree:** Seesaw (tips and rests), Tripped ratchet, the Ratchet the free way, the Pendulum's
  period. Our Pendulum dies down faster than MuJoCo's by the 5 s half-life drag, as chosen.
- **Differ by choice:** the Ratchet reversed. By geometry alone its pawl slips on spur teeth
  (MuJoCo); our gear-teeth rule makes it catch.
- **Open:** the Latch. In MuJoCo the catch holds the lever by friction after the bush moves
  away (it only creeps); ours lets go at once. The example should push the catch aside.
- Free pins still turn more in ours than in MuJoCo while a part on them is pushed (cosmetic).

### Phase 5: Rubber bands as springs (grilled 2026-11-06)
- **Belt or spring, by the anchors.** A `BAND` round two or more anchors that turn freely about
  their own axes (pulleys) is a belt, as today. Round anchors fixed to their part (pins, keyed
  axles, studs) it is a spring pulling them together. The helper's **Auto / Belt / Spring**
  (`mode=` on the `BAND` line, default auto) overrides it.
- **Stiffness from its size:** the band's own length and thickness (on its `BAND` line) and an
  estimated modulus for rubber (marked as an estimate, to correct by measuring later).
- **Its length round all its anchors** (a band over three pins is a triangle); it only pulls,
  slack when shorter than its own length; Problems warns past its stretch limit.
- **No switch:** springs run whenever a model has them (masses are computed for them, as for
  shocks). The Mechanism pane lists each band with what it was taken as.
- **Flex parts stay as they are:** flex axles carry a turn at an angle (phase 4); flex beams and
  hoses don't push back. Bending springs are dropped (never seen built that way).
- **Done:** examples band-pulled lever (oscillates and settles), band catapult (a crank winds an
  arm back and lets go), and band tensioner on a belt (belt and spring in one model). I build
  them and check them.
- **Built (2026-11-06):**
  - `Spring` carries its own stiffness and damping, the points it wraps round (`via`), pulls
    only (`slack`) and a stretch `limit`. A band spring is a closed loop round its anchors in
    order round their middle; what it wraps round the grooves is kept as it is in the file.
    Stiffness `E·A/L` with E = 1.5 MPa (estimate), damping 0.01 s × k.
  - **The belt rule, refined:** a belt when two or more anchors turn freely *in the same part*
    (pulleys on axles in a frame keep their distance). Bushes on axles turning in a lever and in
    the frame are a spring, though both turn in their holes. Belts are coupled after the graph is
    built (`kb_connect::add_ratios`), since the rule needs the graph.
  - The helper also goes round pins and axles (the far end of the last male section), and `M`
    in the band session cycles belt / spring / by its pulleys.
  - Real springs join the islands of what they pull, and a joint nothing else ties moves with
    what it hangs from (as with gravity); an island with a slack band keeps its momentum.
  - Problems: **Band overstretched** (noted while playing, refreshed when one goes past). The
    Mechanism pane lists band springs with their stiffness and stretch.
  - Examples **Band lever** (whips over, bounces off the taut band, settles in the slack zone),
    **Band catapult** and **Band tensioner** (belt over a tensioner bush, a spring band pulling the
    tensioner arm to its stop). **The catapult is built cocked** (the band flings the arm to a
    `LIMIT` at upright): a crank winding it back needs contact tuning, left with the Latch rework.
  - A light Technic arm whips over in a few hundredths of a second: real bands are strong
    against parts of a few grams.

### Phase 6: Strings (grilled 2026-11-06)
- **A `STRING` helper, like `BAND`:** select an end part, the pulleys and drums it runs over in
  order, and the other end part. The string part (end-stud strings 76384, 75924, 14225, 71149)
  is the smallest that reaches; `U` / `I` change it. Each end stud sits in an anti-stud or pin
  hole of its part, which is the tie point; on a drum it is tied on the rim.
- **Held exactly to its length:** its length round its anchors ≤ its own length, a one-sided
  limit like a joint limit or a contact. It never stretches: a winch stalls against an anchored
  load. Slack, it does nothing.
- **Drums:** an end tied to a turning part winds at its groove radius (a pulley feature) or the
  axle's radius, one layer: the free length changes by radius × angle. Fully unwound (the end is
  tied on) or wound up to the first pulley, the drum stops ("Stopped at a limit"), and Problems
  says why.
- **Pulleys roll with it while taut:** a free pulley turns at string speed over its groove
  radius (a coupling row, so a pulley on a gear train drives or is driven). Slack, it is left
  alone.
- **Hanging loads:** an end whose part (and what is rigid with it, a hook) is joined to nothing
  else, in a model with `GRAVITY on`, hangs: it turns about the last pulley's axis and slides
  along the string, a pendulum in that plane whose length the winch sets (3D swing comes with
  phase 8's ball joints). An end on a lever or a slide just pulls it.
- **Pulley blocks:** a load on a moving pulley, two strands up, slides between them without
  swinging; the length round all anchors gives the 2:1.
- **Drawn** taut as straight runs with their wraps, slack sagging between supports (the path's
  hang shape), each frame.
- **No switch:** strings run whenever a model has them; masses are computed when one has a
  hanging load. The Mechanism pane lists each string with its length and whether it is taut.
- **Done:** examples winch lifts a swinging hook, rope goes slack when the hook rests on a beam
  (contacts on) and lifts it again, a 2:1 pulley block lifts at half speed, and a string from a
  drum pulls a band-loaded lever and lets it back. I build them and check them.
- **Built (2026-11-06):**
  - `kb_mech::rope`: a `Rope` through points on bodies, its length centre to centre (what it
    wraps round pulleys taken as it is in the file), with drums `(point, coordinate, LDU per
    radian)` and rolling pulleys. Its limit `LimitOn::Rope` is one-sided in the same projection
    as the contacts (it pulls, never pushes, and lets go when a contact takes the load); after a
    step a string carried past its length is pulled back by its free coordinates and the speed
    that stretched it is taken off. Strings join islands after linkages are decided, like
    contacts, so a hanging load moves by its weight and stops against what it lands on.
  - `Mechanism::hang`: a new `Body::swing` joint, turning about the last pulley's axis and
    sliding out along the string (two coordinates, at least 12 LDU past the groove), and
    `hang_sliding` for a pulley block. A hung load counts as grounded (it stops things); the
    frame of a loose group with joints of its own (hook, axle and pulley) can hang too.
  - `kb_editor::string`: the `STRING` helper (ends, pulleys and a drum in order, each pulley's
    side), its path as straight runs and arcs, sagging by its slack, drawn as a thin tube.
  - **Add string** (`Shift+B`) goes in as one undo step, without a resize session: the tied end
    is the selected part without a groove, pulleys follow nearest first, the far end is a drum
    or a second tied part.
  - Drums get a coordinate limit at fully unwound; Problems names it ("its string is fully
    unwound"), a load at its pulley ("wound up to its pulley") and a winch against a held load
    ("its string is taut and cannot stretch").
  - Strings are redrawn each frame in Simulate next to flexible axles (`flex_follow::LiveString`).
  - Examples **Winch**, **Slack rope** (needs a 600 string so the drum has enough wound),
    **Pulley block** and **String lever** (its pivot pin glued to the frame with a `JOINT` line:
    a pin turning in its hole under a lever soaked up the string's correction and spun).
  - A bush or axle a band is hooked round rubs in its hole (μ × the band's pull × its radius),
    so it stays still; while a string or a contact stops what carries it, it stays held in the
    projection too (a contact pushing its cross-shaped end off centre included). Other joints'
    friction isn't applied in the contact projection: doing so for all of them changed the Latch
    and the Tripped ratchet. Offline render export doesn't animate strings yet.
  - A pin turning in its hole under an arm still splits the turn with the arm (the arm right,
    the pin turning slowly against it while the arm rests): settling it in the solver changed the
    Tripped ratchet, so Band lever, Band catapult and String lever glue their pivot pins to the
    frame (`JOINT … kind=rigid`). Band lever plays with gravity and contacts on.
  - Live contacts check pairs whose proxies overlap at most 0.3 LDU where they are built (a
    pose kept leaning on a part, as the contact solver leaves it): they stop going deeper. Pairs
    built further into each other are still left alone (wider, the Tripped ratchet's pawl,
    built resting in the teeth, changed). The interference check is unchanged.

### Phase 7: Pneumatics (grilled 2026-11-06)
- **Both systems:** the current (2015+) parts and the old ones, every old part modelled as its
  new counterpart (its ports from data; only geometry differs). Cylinders small and large,
  pumps, the switch (valve), the air tank, T-pieces and tubes.
- **Ports in part data:** each pneumatic part gets port connectors (added and checked per part
  by `validate-data`). A tube's two ends (`CURVE` `pneumatic_tube`) join the ports they sit on;
  a port with no tube is open to the air.
- **Pressure per section:** each section of tube between closed valves holds air; its pressure
  comes from how much air it holds and its volume (cylinder chambers grow and shrink, the tank
  is a fixed volume). Within a section pressure evens out at once. A cylinder pushes with
  (pressure on one side − the other) × its area against its load, so a load too heavy stalls
  it.
- **Valves are joints:** the switch's lever turns like any part (drag it, a timeline track, a
  mechanism pushing it); its angle joins the inlet to one outlet (the other open to the air),
  closes both in the middle, or the other way round.
- **Pumps:** a small cylinder whose piston is pushed in (a drag, a track, a motor's crank)
  forcing its air out through a one-way valve; its spring pulls it back, drawing fresh air in.
  Its force against the pressure is real. A hand pump reaches about 2 bar (an estimate, marked
  so), past which its piston stops ("the air is at its most"); one a motor works with Real
  motors stops when the motor stalls.
- **Numbers:** bores and strokes measured from the parts' geometry (checked by `validate-data`),
  volumes from those; pressures and the pump's most from published figures where found, else
  estimates marked so in the data.
- **Shown:** the Mechanism pane lists each air section with its pressure (bar) and what is in
  it; labels by cylinders and tanks give their pressure (like motor rpm labels); tubes colour
  from blue (open air) to red (full pressure).
- **No switch:** a model with tubes on ports simulates its air; cylinders without tubes slide
  free as before.
- **Done:** examples pump fills a tank, a valve extends and retracts a cylinder lifting a load,
  a cylinder stalls on a load heavier than pressure × area, and a motor-driven compressor whose
  pressure climbs until the motor stalls. I build them and check them.
- **Built (2026-11-06):**
  - Part data: `Air` features (kind, ports with their nipple tips and directions, bore, rod,
    volume, a valve's pivot and lever, a held valve's state, a pump's most) on 35 parts: the
    cylinders' and pumps' extended variants (beside their `Telescope`), valves held in a
    position, valve boxes with their levers, the tank, T-pieces and the connector. `validate-data`
    checks each port against an air hole in its nipple. Bores are from the inner cylinder and
    marked as estimates; a hand pump's most is 2 bar (estimate).
  - `kb_mech::air`: an `AirNet` of ports, joins (a tube's ends, a tank's or T-piece's ports),
    nodes (tubes and tanks fixed, cylinder and pump chambers from their telescope's length, with a
    dead volume) and valves. Each step the sections are found from the valves' settings (a held
    state, or a lever's angle past 10° each way), the air in each evened out (open to the air at
    1 bar), pumps push through a one-way valve and draw fresh air in, and each cylinder's and
    pump's telescope gets a steady push (`Spring::push`, N) of its pressures times its areas. It
    runs at the end of `Mechanism::step`, and after each *Real motors* step.
  - A pump's stop at its most is a new limit kind, `LimitOn::Spring` (its length), closed on the
    way in while the air is at its most: it works in a crank's loop too, where the pump has no
    slide coordinate of its own. With *Real motors* a pump in a motor's island has no most.
  - `kb_sim::air`: finds the pneumatic parts and the `CURVE` tubes (family `pneumatic_tube`) whose
    ends sit on their ports (a free end on a fitted cylinder's piece matches by position), and
    builds the net with the mechanism; a valve box's lever turns about its pivot (±30°).
  - **Tube** (`Shift+J`) bends a tube between the nearest free nipples of two parts (a fitted
    cylinder's pieces count as one part; nipples with a tube are skipped). **Split valve**
    (`Shift+V`) turns a held valve shortcut into its box and lever (the lever gets an id for a
    timeline track).
  - Shown: pressure labels by cylinders, pumps and tanks; tubes tinted blue to red; the
    Mechanism pane's **Air** group. Parts held only by their tubes (and a valve's lever) are not
    loose and not a frame of their own in Problems.
  - Examples **Pump and tank**, **Valve works a cylinder**, **Cylinder stalls** (the load is a
    shock absorber's spring on a lever: real parts are far too light to stall a cylinder at
    2 bar) and **Motor compressor** (a PF L motor; the pump's spring, at the shocks' estimated
    rate, takes much of its torque, so it stalls a little under 1 bar; a PF XL never stalls, the
    pump's dead volume capping it near 5 bar).
  - After trying them (2026-11-06): air flows between a section's tubes and tanks (one
    pressure) and each chamber through its port at `air::FLOW` (4·10⁵ LDU³ per bar per second,
    an estimate), solved implicitly per step, so a cylinder takes about a second for its stroke
    and the emptied side pushes back. A tube's end on a fitted cylinder or pump sits `on=` its
    body piece, addressed `<helper id>.<n>` (both `kb_editor::helpers::find_id` and
    `kb_sim::overrides::ids` know it), so tubes bend to follow them as hoses do.
    The air in a cylinder's chambers is a spring (stiff while a chamber is small): each step its
    push is handed to the solver linearised about the length now, as stiffness and rest length,
    which it takes implicitly; a steady push overshot and the piston flicked back and forth.
  - Tubes are drawn with LDCad's bulged ends (`pneumatic_tube_bulged`, `71533k01` over each
    nipple); plain-ended tubes still carry air. A selected tube (any flexible part) shows its
    guide points as diamonds: a double-click on its path adds one there (on its grip, takes it
    away), and a dragged one snaps into a hole or clip (`snap::guide_targets`: female, r ≥ 3.9)
    and is held there along its axis (`on=`), else is free; one undo entry each (flex-editing F5's
    guide points, without handles). Scripts: `curvepoint:F`, `enddragat:x;y;z`.
  - After trying it: points are edited in an **Edit tube / hose / flexible axle** mode (`E` on
    the selected part; `Enter`/`Esc` ends it), not whenever it is selected: its points show,
    a double-click adds or removes one, and `N` adds one that follows the pointer (snapping into
    holes and clips) until a click puts it down, nothing written before. The double-click was
    given in egui points where the view works in pixels, so it missed on a Retina screen.
    After each point or end change a cut part is kept from bending tighter than its family's
    `min_bend` (`CurvePath::tightest`): first the handles of the knots either side of the
    tightest turn are lengthened (×1.5, at most 6), then a free point is added there pushed out
    of the bend, at most four, each kept only if the turn gets rounder. Scripts: `editcurve`,
    `newpoint`, `pointeron:F`, `pointerat:x;y;z`; scripted `mousedown`/`mouseup` are no longer
    taken by the model's steps.
  - Tubes and hoses keep out of parts in Simulate (`flex_follow::LiveCurve::avoid`): once the
    collision world is built, whenever anything moves the path's middle (not the straight end
    runs plus 6 LDU, nor 10 LDU round a held guide point) is pushed out of the parts' proxies by
    its radius (`kb_collide::World::push_out`: the nearest surface, its side from each
    triangle's outward normal, up to four pushes per part, as a tank's inner faces need), eight
    rounds of push and smooth, at about 3 LDU spacing. Drawn only: it holds nothing back and its
    length is not kept. `KB_TUBE_REPORT` prints how deep each tube runs into parts, laid out and
    kept out: on the examples the moving parts' hits go to 0, a tube drawn through the tank
    keeps about 5 LDU at one point near its port.
  - Not yet: the 11L soft shock's (65151c01) end A hole is not found, so it can't be fitted.

### Phase 8: Ball joints
Moved to [sim-engine](sim-engine.md) as SE7 (2026-11-09): built on the unified solver (SE5).
- A spherical joint in the solver, found from towball and socket parts, with cone limits.
- **Done:** a suspension arm on a towball swings in two planes and twists, stopping at the socket's
  cone.

### Still to place
- **Waiting for the unified solver** ([sim-engine](sim-engine.md) SE5, decision D9, 2026-11-09):
  no new mechanism adds a branch to `solve_island` until it is in. Escapements, torsion springs
  and pullback motors are then added as rows on it.
- Click-hinge detents, the universal joint's speed ripple, and torsion springs inside parts
  (wind-up and pullback motors) fit into phases 1, 4 and 5 when each is grilled.
