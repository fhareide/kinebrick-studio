# Plan: Programmable hubs and Pybricks

Status: **proposal** 2026-11-11. Not agreed, not built. Step 1 (the spike) done 2026-11-11:
**way A**, the real Pybricks firmware, run as a helper process per hub (§10). Open questions in §9.

## 0. What and why

LEGO's programmable hubs (Powered Up 88009, Technic 88012, SPIKE Prime 45601, SPIKE Essential
45609, MINDSTORMS Inventor 51515, EV3 45500) run programs that drive motors and read sensors. Many
GBC modules use them: ball sorters by colour, counters, timed lifts, a module that waits for balls.
This plan lets a hub in the model **run a real program** against the simulation: the same Python
file that runs on the real hub, first written for **Pybricks**.

It is an **experimental feature, off by default** (§1). With it off, nothing changes: hubs stay
plain power units, the panes and menus below don't appear, and a model's program lines are kept as
they are on save.

What already exists:

- `data/power.ron` has the four hubs as power units (`pup_hub`, `technic_hub`, `spike_hub`,
  `ev3_brick`), and SPIKE and EV3 are speed-regulated (`kb_electric`, PI on the motor's speed).
- Controllers in the model and cable nets (`kb_sim::controls`, plan `play-controls.md` §2): a part
  in `controllers` drives the motors its cables reach. A hub is one more controller, with ports.
- Motor angle and speed are in the dynamics, so a motor's rotation sensor is a read.

## 1. The switch: an experimental feature

- `Settings` gains `programs: bool` (default `false`), shown in the Settings dialog under a new
  **Experimental** heading: *Programmable hubs (Pybricks)*, with a line saying it is early work.
- **Off** (default):
  - hub parts are treated as now: a power unit only (or decoration);
  - no **Program** pane, no hub cards in the Play pane, no *Run program* in menus or the keymap;
  - `0 !KINEBRICK PROGRAM` lines (§5) are read and written back unchanged, so a model made with it
    on survives a round trip with it off;
  - a model that has program lines shows a quiet note once: *This model has hub programs; turn on
    Programmable hubs in Settings › Experimental to run them.*
- **On**: everything below. Turning it on or off takes effect at the next mechanism build (no
  restart).
- Headless: `--programs` turns it on for a run (bench and tests), whatever the setting says.
- Build cost: the interpreter (§4) sits behind a Cargo feature `programs`, on by default, so a
  developer build can leave it out (`--no-default-features`) if it slows builds. The runtime
  setting is the user's switch; the Cargo feature is only for build time.
- When the feature is stable, the setting goes away and it is on for everyone (a separate
  decision, §9).

## 2. Hubs in the model

- **Data**: each hub joins `controllers` in `data/power.ron` with its LDraw parts (to check:
  88009, 88012, 45601, 45609, 51515, 95646 for EV3), its unit, and its **ports**: A–B (Powered
  Up), A–D (Technic), A–F (SPIKE Prime, Inventor), A–D outputs and 1–4 inputs (EV3). Each port is
  a socket like a battery box's (position, which way the plug goes in).
- **Wiring**: the Powered Up cable ends (`pup_lead`, `pup_cable`) seat in a port socket; a port's
  net is the one motor or sensor on it (Powered Up ports are one device each, unlike 9V and PF).
- **Without a program**, a hub with the feature on behaves like a controller with one card per
  port in the Play pane (speed −100…100 %), so hubs are useful even before programs.
- A hub's **buttons and light**: the centre button starts and stops the program (click it on the
  part, as with the battery box switch); the light shows the program's colour (the part is baked
  again with that colour, as the controller pieces are).

## 3. Sensors

New part data, a `Sensor` feature in the part's `.ron`, with where it looks from and which way:

| Sensor | Parts (to check) | What the sim gives |
|---|---|---|
| Motor rotation | every PU motor | angle, speed: already in the dynamics |
| Colour | 37308 (SPIKE), 88007 (PU) | a short ray: colour and reflection of the first part or ball hit |
| Distance | 37316 (SPIKE), 88007 (PU) | a ray: distance to the first hit, up to 2 m |
| Force / touch | 37312 (SPIKE) | the contact force on its plunger; pressed over a threshold |
| Hub tilt and gyro | the hubs | the hub part's orientation and turn rate |
| Hub buttons | the hubs | clicks on the part in the view, or on its card |

Colour first: a colour sorter is the most common programmed GBC module, and balls already have
colours. Each sensor's reading also shows on its port card and, while the pointer rests on the
sensor in the view, as its ray drawn in the view.

## 4. Running programs

- **Simulation time**: a program runs inside the sim step, not on the clock. `wait(100)` gives
  control back for 100 ms of sim time. So a run is the same every time, follows Play, Reset and the
  speed knob, and runs headless in the bench. Playing backward doesn't run the program backward:
  with a program running, its hub's motors only go forward in time.
- **One program per hub**, as on the real hub; several hubs run side by side, stepped in a fixed
  order.
- **Two ways to run Pybricks**, to decide by a spike (step 1 of §8):
  - **A. The real Pybricks firmware**, built for simulation. Pybricks has a *virtual hub* build
    meant for this: real MicroPython and the real motor control (its own PID, `hold`, stall
    detection) against simulated drivers. Closest to the real hub. To find out: does it build on
    Windows, macOS and Linux, can it be a library inside our process (not a separate one), and
    can its clock be our sim time.
  - **B. Our own `pybricks` modules** on an embedded MicroPython (or another embeddable Python):
    `pybricks.hubs`, `pybricks.pupdevices` (`Motor`, `ColorSensor`, `UltrasonicSensor`,
    `ForceSensor`, `ColorDistanceSensor`), `pybricks.parameters`, `pybricks.tools` (`wait`,
    `StopWatch`, `multitask`, `run_task`), `pybricks.robotics` later. Builds everywhere and we
    control it, but how motors behave under control is ours to match.
  - Prefer A if the spike says it works on all three systems; else B, keeping the API the same so
    A can replace it later.
- **Motor control**: `run`, `dc`, `stop`, `brake` map onto today's commands; `run_angle`,
  `run_target`, `run_time`, `run_until_stalled`, `hold`, `track_target` need a position loop.
  With A, the firmware's own loop does this and `kb_electric` only gives it voltage on the port.
  With B, `kb_electric` gains a position loop beside the speed loop.
- **Errors**: a program's exception stops that hub (its light goes red, as on the real one), and
  shows in the Program pane with the line, like Pybricks Code does.
- **Limits**: a program that never calls `wait` would hang the sim step; the runner gives each
  hub a budget per step and stops it with an error past it.

## 5. In the model and on disk

- The program is a `.py` file beside the model, so it can be edited in any editor and sent to a
  real hub unchanged. The model refers to it:
  `0 !KINEBRICK PROGRAM <hub id> file=sorter.py`
- *Or* embedded in the model as lines, so a model is one file (§9).
- The app watches the file and reloads the program on save (at the next Reset).

## 6. UI

- **Program pane** (a dock pane, only with the feature on): per hub, the program file, *Run* /
  *Stop*, the hub's output (`print`), errors with their line, and the ports with their live
  readings. *Open in editor* opens the `.py` file in the system editor; no editor of our own in
  the first version.
- **Play pane**: a hub is a card with its centre button and light, and a row per port.
- **Mechanism problems**: a port with a device the program asks for that isn't there
  (`Motor(Port.A)` with nothing on A) is a problem, as on the real hub.

## 7. Later

- **LEGO's own SPIKE Python** (`hub`, `motor`, `color_sensor`, …): a second set of modules on the
  same runner.
- **Block programs** (SPIKE word blocks, EV3 Classroom): need a block editor; much bigger, maybe
  never.
- **Real hubs**: send the same program to a real Pybricks hub over Bluetooth from the app, and
  maybe show the real hub's sensor readings beside the simulated ones.
- EV3 sensors (EV3 colour, ultrasonic, touch, gyro) and EV3 MicroPython (Pybricks 2.0 API).

## 8. Steps

Each step builds, runs, and has a test; help and clips come with the step that a user sees.

1. **Spike**: try the Pybricks virtual hub on Windows (and note what macOS and Linux need). Decide
   A or B (§4). Write down what was found here.
2. **The switch**: `Settings.programs`, the Experimental heading in Settings, `--programs`,
   `PROGRAM` lines kept unchanged when off, the note on opening.
3. **Hubs in the model**: `controllers` entries and port sockets for the Technic and SPIKE Prime
   hubs first; port cards in the Play pane (no program yet). Beside it, the `kinebrick-hub`
   helper and the `kb_hub` crate, built on all three systems (§10.6).
4. **Programs drive motors**: the runner on sim time, `Motor.run`, `dc`, `stop`, `angle`, `speed`,
   `wait`, `StopWatch`; the Program pane with output and errors; headless runs in the bench.
5. **Position control**: `run_angle`, `run_target`, `hold`, `run_until_stalled`. The firmware
   does the control (§10.6); this step checks it against our dynamics (a load, a stall).
6. **Colour and distance sensors**, with a colour-sorter example model in
   `data/examples/mechanisms`.
7. **Force sensor, hub tilt and gyro, hub buttons and light.**
8. **The other hubs**: Powered Up, SPIKE Essential, Inventor.
9. **Help**: a `help.ron` topic, `.help()` on the new controls, a clip of the sorter running.

## 9. Open questions

1. ~~Interpreter: A or B (§4)~~ A, as a helper process (§10).
2. Program file beside the model, or embedded in it (§5)? Beside it keeps one source for sim and
   real hub; embedded keeps the model one file.
3. Should a model with programs turn the feature on by itself (with a prompt), or only show the
   note?
4. When does the feature stop being experimental and the setting go away?
5. Sensor part numbers and port positions to check against the parts (§2, §3).
6. Which Pybricks version to pin, and how often to follow upstream (§10.5).

## 10. Spike findings (step 1, 2026-11-11)

Source: `pybricks/pybricks-micropython` at `c860b6a` (2026-11-06), MIT licence. The clone, the
build script and the test program are kept outside the repo.

### 10.1 What the virtual hub is

`bricks/virtualhub` builds the whole firmware as a desktop program: Pybricks' MicroPython, all
`pybricks.*` modules, and the real motor control (`lib/pbio`: observer, PID, trajectories, stall
detection). It acts as a SPIKE Prime hub with six ports and runs a `.py` given on the command line.
The hardware below it is a few small drivers:

- **Motors**: `drv/motor_driver/motor_driver_virtual_simulation.c` (264 lines). The firmware calls
  `set_duty_cycle` / `coast` and reads `get_angle`; the driver steps a fitted motor model at 1 kHz.
  This is the seam: our own driver hands the voltage to `kb_electric` and the dynamics, and gives
  back the motor's angle.
- **Clock**: with `CI_MODE=1` it uses a test clock that ticks 1 ms each time the firmware goes
  idle (`bricks/virtualhub/pbio_os_hook.c`). So time is already in steps, not the wall clock: our
  hook waits for the host's next step instead.
- **Ports**: the motors and their type per port are fixed in `platform/virtual_hub/platform.c`.
  We set them from the model (which motor is on which cable).
- **Not there**: sensors. The ports only do encoder motors; no colour, distance or force sensor
  is simulated, and the hub has no IMU (`PYBRICKS_PY_COMMON_IMU 0`). Sensors need a driver of
  ours that plays the sensor's side of the LEGO UART protocol (or a shortcut below it in `pbio`).

### 10.2 Built and run on Linux (WSL Ubuntu, gcc 15.2)

- Builds with `make -C bricks/virtualhub CI_MODE=1` after `make mpy-cross`. Needs the
  `micropython`, `lib/umm_malloc` and `lib/btstack` submodules, and Python with Pillow, cairosvg,
  freetype-py and GitPython (build-time only: images and fonts become C). 590 KB binary.
- A test program (`spike_motor.py`):

  | Call | Result |
  |---|---|
  | `run_target(500, 90, then=HOLD)` | 89° after 0.46 s |
  | `run_angle(720, 1080)` | 1169° (89 + 1080) after 1.9 s more |
  | `run(600)`, 2 s | 593°/s |
  | `run_until_stalled(300)` into the 142° end stop | 142°, stall found |
  | `run(400)`, `wait(60000)` | done; 65.6 s of hub time |

- **Speed**: the 65.6 s of hub time took about 3 s of wall time, WSL start included: over 20×
  real time with the firmware's own motor model. With our dynamics in the loop the sim step sets
  the pace instead.

### 10.3 Windows and macOS (not built here)

- **macOS**: `bricks/_common/common.mk` has a Darwin branch for the native build, so upstream
  builds it there. Not tried: no Mac in this session.
- **Windows**: not built (no gcc or clang on this machine; Rust here uses MSVC). What stands in
  the way, from the 542 sources in the build:
  - MicroPython's core and `vfs_posix` already build on Windows (its own Windows port uses them).
  - The Pybricks files with POSIX calls are all desktop glue we replace anyway: `platform.c`
    (termios), `pbio_os_hook.c` (signal masks, `pselect`), `clock_linux.c` (not used with the test
    clock), `rproc_virtual.c` (a UDP socket to the Python animator), `bluetooth_btstack_posix.c`
    (off in CI mode), `hmi_virtual.c`, `block_device_virtual.c`, `usb_simulation.c`.
  - Pybricks uses GCC extensions (statement expressions in 9 files, `__attribute__` in 21), so
    **MSVC is out**; clang or MinGW-w64 gcc are fine. Since the hub is its own process (§10.4),
    its compiler need not match the app's.
- Expected: a new brick of ours (`kinebrick`, copied from `virtualhub`) with those glue files
  replaced is small and portable. Building it on Windows is the first thing step 3 must prove.

### 10.4 How it fits: one helper process per hub

- The firmware keeps its state in globals (MicroPython's, `pbio`'s static driver tables), so one
  process holds **one hub**. Two hubs in a model need two copies, and a program stuck in a C loop
  must not hang the app. So each hub runs as a **helper program** (`kinebrick-hub`, built from
  our brick and shipped beside the app), not as a library inside it.
- **Lockstep over pipes**: per sim step the app sends each hub the time step and, per port, the
  motor's angle and speed (and later the sensor readings); the hub runs until its clock reaches
  the step's end and answers with each port's duty cycle, the light, and any printed text. Our
  idle hook blocks on the pipe where the test clock would tick. The run stays deterministic.
- **Motors**: the hub's duty cycle is the port's command for `kb_electric` (`Command::Run`,
  −1…1, on a `Percent` control). Its own speed loop takes over from our `SPEED_KP`/`SPEED_KI` for
  hubs run by a program, which is what real hubs do.
- **Cost**: at a 1 ms hub tick, about 1000 round trips per sim second per hub; pipes are ~10–20 µs
  each, a few per cent of a step. If too slow, the hub may run several 1 ms ticks per message.
- **Hub kinds**: the virtual hub acts as SPIKE Prime (`PrimeHub`, alias `EV3Brick`). Technic,
  City and Essential hubs differ in ports and classes (`TechnicHub`, …); one build per kind, or
  one build that reads its kind at start (to check in step 3).

### 10.5 Risks

- **Upstream moves fast**: the virtual hub was reworked in 2025–26; our brick and drivers must
  follow. Pin a commit and update on purpose.
- **Sensors are the most work**: nothing upstream to start from (§10.1).
- **Shipping a C helper** on three systems: the release build needs clang or gcc on each.

### 10.6 Steps changed by this

- Step 3 gains: build our `kinebrick` brick and the `kinebrick-hub` helper on Windows, macOS and
  Linux (CI), with the pipe protocol and a host-side `kb_hub` crate that starts and steps it.
- Step 5 (position control) needs no position loop of ours: the firmware's does it.
- Steps 6–7 (sensors) need our UART-side sensor driver (§10.1).

## 11. Pybricks Code as the editor (spike, 2026-11-12)

Question: can code.pybricks.com see the app as a hub, so people write and run programs there?

### 11.1 What Pybricks Code connects to

- Only **Web Bluetooth** (a device advertising the Pybricks service `c5f50001-…`) and **WebUSB**
  (LEGO's USB IDs). No network or local connection. Source: `pybricks/pybricks-code` at
  `ea9af98`, `src/ble/sagas.ts`, `src/usb/sagas.ts`.
- On connecting it reads the Device Information service (firmware version `2A26`, profile version
  `2A28`, PnP ID `2A50`: LEGO `0x0397`, hub kind), the hub's capabilities (`c5f50003`), and turns
  on notifications on `c5f50002`. **Run stays greyed out until the hub sends a status report**
  (a notification).
- Run sends `WriteUserProgramMeta(0)`, `WriteUserRam(offset, chunk)`…, `WriteUserProgramMeta(size)`,
  `StartUserProgram`. The program arrives already compiled (multi-MPY: per module, size, name,
  MicroPython bytecode). The hub answers with status reports and `WriteStdout` events.
- The virtual hub (§10) already speaks this same protocol, over a local UDP socket
  (`drv/rproc/rproc_virtual.c`, `drv/usb/usb_simulation.c`). The app only has to carry it.

### 11.2 Tested without a Bluetooth adapter

No adapter was plugged in, so the test used **Chrome's Bluetooth emulator** (the DevTools
`BluetoothEmulation` and `DeviceAccess` domains, Chrome 157), driven by a script playing the hub:

- A separate Chrome (own profile, debugging port) opened code.pybricks.com with an emulated
  adapter; the script offered "Kinebrick Hub" with both services.
- **Result**: Pybricks Code connected, read the versions and PnP ID, showed *Kinebrick Hub* with a
  battery in its status bar, enabled Run; a new file run from it arrived (26 bytes of bytecode,
  module `gbc_test`), started, and the hub's printed text showed in Pybricks Code's terminal.
- Caveats: the emulator can't send notifications, so a small page shim delivered the hub's events
  (status, text) to the characteristic; on real Bluetooth they are plain notifications. The
  emulator is on the browser target, not the page; picking the device twice in the chooser
  crashes Chrome 157. The terminal wants `\r\n`.
- Scripts (kept outside the repo): `cdp_fake_hub.py`, `cdp_eval.py`, `restart.ps1`.

### 11.3 What this means

- **The protocol side is proven**: a hub we play is accepted by the official site with no change
  to it, firmware version and hub kind included. Feeding its commands to the virtual hub (and its
  events back) makes Pybricks Code drive the simulation.
- **Same PC, real Bluetooth: still open.** It needs an adapter that can be a peripheral (WinRT
  `IsPeripheralRoleSupported`), and Windows may not show a PC its own advertisement. Next test
  when the Belkin adapter is plugged in: `ble_check.py`, `fake_hub.py`, `scan.py` in the same
  folder. A second device (tablet, other PC) should work if the adapter can be a peripheral.
- **The emulator route is a test tool, not a feature**: it needs a Chrome started with debugging
  by the app. Possible as a developer option ("Open Pybricks Code connected to this hub"), not for
  everyone's own browser.
- Option 2 (a Pybricks Code with a third, local connection) stays the reliable one-PC route.

### 11.4 Pybricks Code driving the real firmware (2026-11-12)

- The pretend hub now hands the package Pybricks Code sent to the virtual hub in WSL (§10.2) and
  sends its printed text back as `WriteStdout` events; Stop kills it.
- The virtual hub only loads programs from its command line, through `tools/compile.py`, and its
  UDP socket only takes button states. In the WSL test copy, `compile.py` passes a ready package
  (a file ending `.multi.py`) through unchanged. Our own brick would take the package over the
  pipe (§10.4) instead.
- **Result**: a motor program written and run in code.pybricks.com ran on the real firmware, and
  its output showed in Pybricks Code's terminal:
  `at 89 deg after 460 ms`, `at 1169 deg after 2360 ms`, `arm stalled at 142 deg`,
  `done after 3140 ms`. These are exactly the numbers of the command-line run (§10.2): Pybricks
  Code's compiler and the firmware's agree, and the run repeats.
- Not yet: the motors are the firmware's own model, not our dynamics (step 3), and the hub's test
  clock runs as fast as it can, so the output arrives at once rather than over 3 s.

## 12. Does the real firmware matter? (spike, 2026-11-14)

Question: would our own `pybricks` modules (way B) run programs like the firmware does, or does a
program need the real firmware (way A) to behave as on a real hub?

Test: three programs ran on the virtual hub (§10.2) and on a stand-in under CPython. The stand-in
uses the virtual hub's own motor model (same matrices, friction, 7.2 V, 1 ms step), so only the
control differs. It has two modes:

- **naive**: `kb_electric`'s speed regulation. That's feed-forward plus PI on speed, with the
  target jumping at once.
- **ramp**: the same, with the speed target limited to 2000 deg/s².

Files (kept outside the repo): `firmware-spike` (`t1_speed_steps.py`, `t2_position.py`,
`t3_follow.py`, `standin/`, `compare.py`, `out/compare.svg`).

| | Firmware | naive | ramp |
|---|---|---|---|
| T1 `run(600)`: speed after 100 / 200 ms (deg/s) | 91 / 298 | 602 / 600 | 195 / 399 |
| T1 angle at 1 / 2 / 3 s | 504 / 755 / 463 | 590 / 791 / 398 | 510 / 750 / 439 |
| T2 `run_target(500, 90)` | 89° at 460 ms | 87° at 247 ms | 87° at 361 ms |
| T2 `run_time(500, 1500)` ends at | 1794° | 1912° | 1860° |
| T3 follower gap error, lead stops | −26…−14° | −4° | −26…−13° |
| T3 gap error, lead speeds up to 500 | −15…+43° | 0…+8° | −2…+44° |

Findings:

- **Acceleration is what matters.** Pybricks never jumps to a new speed. It ramps along a
  trajectory at about 2000 deg/s². The naive stand-in reaches any speed at once, so an ACC
  follower looks 5–6× better than on a real hub (gap error 4° against 26°). That would make a
  script tuned in the app overshoot on the real cart.
- **With the ramp, speed programs agree.** For `run`/`stop` programs like the ACC script, T3
  agrees within about 2°, and T1's angles agree within 1–5%. That is enough for tuning a gain
  or a gap.
- **Position moves end at the same angle but take a different time.** The firmware plans the
  braking into the move (a trapezoid), so `run_target` took 460 ms against 361 ms. `run_time` also
  slows down inside its time. Matching this means copying pbio's trajectory code and its
  per-motor settings (speed, acceleration, PID, tolerances).
- **`speed()` lags on the firmware.** It reports the observer's estimate, about 50–100 ms behind
  the real speed after a change. A program reading `speed()` for control sees that lag only on
  the firmware.
- **Not in the stand-in at all:** stall detection (`run_until_stalled`, `stalled()`), `hold`
  stiffness, duty limits, and `multitask`/`run_task`.
- **The language was no problem.** CPython ran all three programs unchanged. MicroPython-only
  modules (`micropython.const`, `umath`) would need stubs. RustPython was not tried.
- **Not tested:**
  - a load on the motor: the virtual hub has none, only an end stop, and that is where our
    dynamics and the firmware's PID would meet;
  - sensors, which the firmware doesn't simulate either (§10.1).

So: way B gives the right answer for speed programs **only if it ramps as Pybricks does**. For
position moves, stalls and anything tuned on timing, it drifts from the real hub unless it
re-implements pbio's control. That is the firmware's value, and what way A gets for free.

## 13. The Kinebrick hub: real firmware in the app (2026-11-14)

Way A, built. A model's hubs run their Pybricks programs on the real firmware while it plays.

### The firmware side (our fork, not pushed)
`pybricks-micropython` v4.1.3 (c860b6a), branch `kinebrick`
(commits 75d9fe1 and 550b6e7; in this repo as `tools/hub/kinebrick.patch`). A native brick `bricks/kinebrick`, started from the virtual hub:

- **Lockstep link** on stdin/stdout (`lib/pbio/drv/kinebrick/link.h`): the app sends a step (until when, the
  buttons, each port's motor angle and speed and sensor readings); the hub runs its test clock to then and
  answers with each port's duty and coast. The program's `print` goes to stderr.
- **Ports** from `KB_HUB_PORTS` (`A:m1,B:s37`: letter, motor or sensor, LEGO type id). Motors are the counter
  and motor drivers (`motor_driver_kinebrick.c`); sensors are a LUMP device emulator (`uart_kinebrick.c`) that
  replays the Colour and Distance Sensor's real handshake, so the firmware's own LUMP code reads it.
- **Builds**: Linux natively (`make` in `bricks/kinebrick`). Windows with clang: `win_build.py` replays the
  Linux build's compile lines, using the files that build generated (genhdr, frozen modules, fonts), so a
  Windows CI job needs a Linux job before it. `mpy-cross` on Windows builds from its own `mpy-cross.vcxproj`.
  macOS is not built or tried yet (upstream builds the virtual hub there, so it should be close).

### The app side
- `kb_hub`: starts the hub (`kinebrick-hub`, beside the app or `KB_HUB_EXE`), compiles the program and the
  modules beside it that it imports with `mpy-cross` (`KB_MPY_CROSS`) and packs them as Pybricks does, and
  steps it. Several hubs run each step at once (`send`, then `receive`).
- `kb_sim::hubs`: `0 !KINEBRICK PROGRAM <hub> file=<x.py> A=<id> …`. A line in a submodel runs once per copy,
  each copy's hub with that copy's parts. A motor on a port is the hub's: the timeline leaves it
  (`Timeline::apply_except`) and its knob goes from the Play pane; the duty sets it as the timeline would
  (a share of its speed, or with Real motors its command). The hub reads back the output's turn relative
  to its housing. Back in time or a jump: the programs start again.
- **Distance**: part data `eye` (26912: at (0, 24, −40), looking −Z, 250 LDU). A ray against the collision
  world (`World::cast_ray`), its own vehicle left out; proximity is a step for every 25 LDU (about 1 cm),
  0–10. Colour, reflection and ambient read nothing yet. The range and steps are estimates.
- **Motor types**: from the catalogue id. The Powered Up medium motor (21980) has no encoder: type 1,
  `DCMotor` (as on the real hub, `Motor` refuses it).
- UI: a card per hub in the Play pane (program, ports, running, its last lines of output). Help topic `hubs`.

### What it showed: the ACC carts
The test scene (two Akiyuki ACC carts on an oval, `Cart on a track_test.mpd`, a copy) with a hub, motor and
sensor named in its `Cart.ldr`. Without programs the rear cart runs into the front one at the tower and
both freeze. With the ACC program (the leader at 70 %, the follower at up to 100 % slowing from distance 80,
stopped at 50), 60 s headless: both lap without stalling (about 45,500 LDU each, never under 550 LDU in a
second), the follower holding about 220 LDU between centres (closest 179; they touch at about 160).

Found on the way:
- The carts' top arms (a19030_05) meet above the sensor's eye, at a reading of about 40: the follower
  must keep back further than the eye alone suggests.
- At 50 % the leader jams at the tower (its bucket and handle, the contact fault the `CONTACT … off`
  lines work round); at 70 % it gets through. Without those lines it jams alone at about 3.5 s; the
  follower then stops 2 cm behind it rather than running into it.
- Contact between the two carts holds the whole island (AtLimit): both stop, not only the one hit.

### The Program pane (2026-11-14)
`program_ui.rs`, opened from a hub's right-click menu (*Program this hub…*), its card (*Edit program*) or
Window › Program. A hub is a part whose LDraw description names a whole hub (Powered Up, Control+, Move,
SPIKE).
- **Setup**: the program's file name and each port's part, from the motors and eyes in the hub's own file
  (model or submodel). Applying writes the `PROGRAM` line above the hub's id, with ids for the parts that
  have none, as one undo step (`write_setup`); *Remove* takes it out.
- **Code**: the `.py` beside the model, edited in the pane (Python colouring, line numbers), saved with
  Save or Ctrl+S. A file changed elsewhere is read again when nothing is unsaved. A missing file starts
  from `kb_hub::template` (each port set up by its kind, the first motor driven, slowing for the first
  eye).
- **Running**: Play, Restart (`Hubs::restart`), and Restart on save (on by default): a saved change takes
  effect while the model plays. The pane stays usable while Build plays.
- **Errors**: saving compiles the program (`kb_hub::package`): a syntax error shows at once. While it
  runs, a traceback in the output becomes the hub's error (`hubs::parse_error`): message and line, the
  line marked in the code, a click goes there. Modules are compiled under their own file names, so a
  traceback names `acc.py`, not `__main__`.

### Shipped with the app (2026-11-14)
The fork lives as a patch: `tools/hub/kinebrick.patch` (the `kinebrick` branch, c860b6a..550b6e7) on
Pybricks v4.1.3 (c860b6a), which `tools/hub/build.sh` fetches by commit, patches and builds:
- **Linux**: make (the hub and `mpy-cross`), and the build's generated files and compile log in a tarball.
- **Windows**: `win_build.py` compiles that log's lines again with LLVM's clang (`CLANG`, else
  `C:\Program Files\LLVM`); `mpy-cross` with MSBuild. So the Windows job needs the Linux job first.
- **macOS**: make once per architecture (`CC="clang -arch …"`, `-Wno-error`), joined with `lipo`.
`release.yml` (and the releases repo's workflow, which builds the real releases) has a `hub-linux` job;
each platform's package then has `kinebrick-hub`, `mpy-cross` and `PYBRICKS-LICENSE.txt` beside the
executable (macOS: in `Contents/MacOS`, signed ad hoc before the app). Tried here: Linux in WSL and
Windows from a clean fetch, the hub tests passing on both and the app finding them beside itself.

### Still to do
- macOS: the build is written but has not run; try the hub there (Apple clang, the universal build,
  Gatekeeper with helpers in the bundle).
- The release jobs have not run yet: the first release (or a run of `release.yml` by hand) tries them.
- The §1 experimental switch (programs run whenever the model has PROGRAM lines and the hub is found).
- Colour, reflection and ambient light; other sensors; hub buttons and lights; a program's errors also as
  model problems.
