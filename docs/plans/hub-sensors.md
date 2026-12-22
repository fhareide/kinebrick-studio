# Hub sensors: the full Pybricks set

The user asked for every sensor and hub device Pybricks supports on the Powered Up hubs, with
this list kept up to date along the way (2026-11-28). It follows `programmable-hubs.md` §13: the
real Pybricks firmware (our fork, `kinebrick` brick) runs each hub's program, and the app tells it
what each device senses.

Two halves:
- **Firmware** (our fork of `pybricks-micropython`, branch `kinebrick`;
  shipped as `tools/hub/kinebrick.patch`). It plays each device's side of the LEGO UART protocol
  (LUMP) in `drv/uart/uart_kinebrick.c`, so Pybricks' own device classes run unchanged, and adds
  drivers for the hub's IMU, light, light matrix and speaker.
- **App**. `kb_hub` is the link. `kb_sim::hubs` works out what each device senses in the model and
  shows what the hub drives, and `program_ui` sets up the ports.

## Status

Legend: [ ] to do, [x] under way, [x] done (commit), [-] dropped (why).

App side: the readings in `kb_sim::hubs`, the setup in `program_ui`, the card in `controller_ui`.
Firmware side: the fork (helper agent). Both halves are in: the fork's own tests pass with the real
firmware (`kb_hub`, 9 of 9), and in the window a Colour Sensor reads a red brick as `Color.RED`
and a Distance Sensor reads 84 mm to a brick 84 mm off. The sensors look through their own
collision world of every part (built once the meshes are in), so contacts need not be on.

### Fixes
- [x] SPIKE Essential small angular motor: type 65 with an encoder (was 1, a DC motor)
- [x] Move hub internal motors: type 39 with encoders (`boost_int`)
- [x] Ports per hub kind (`HubKind`, from the hub's part): City 2 (A–B), Essential 2 (A–B),
      Move 4 (A–B built in, C–D), Technic 4 (A–D), Prime and Inventor 6 (A–F). The Program pane
      lists only those; a `PROGRAM` line naming another warns.
- [x] Hub buttons: held from the hub's card in the Play pane (app), passed to the hub

### Sensors
- [x] Colour and Distance Sensor: `color()`, `reflection()`, `ambient()`, `hsv()` from the colour of
      the part it sees within a third of its reach (app)
- [x] SPIKE Colour Sensor (45605, type 61): `ColorSensor` (app: part data 37308, eye at its lens)
- [x] SPIKE Distance Sensor (45604, type 62): `UltrasonicSensor` (app: part data 37316, 2 m)
- [x] SPIKE Force Sensor (45606, type 63): `ForceSensor` (app: part data 37312, the plunger)
- [x] Hub IMU: `hub.imu` (app: from the hub body's motion; frame an estimate)
- [x] WeDo 2.0 Tilt Sensor (type 34): `TiltSensor` (app: part data 20841)
- [x] WeDo 2.0 Motion Sensor (type 35): `InfraredSensor` (app: part data 20844)

### Outputs and input devices
- [x] Hub status light: shown on the hub's card (app)
- [x] Powered Up Remote (88010): a Remote card with its buttons when the model has one (app)
- [x] Prime and Inventor light matrix and speaker: shown on the card (app)
- [x] Powered Up Lights (88005, type 8): `Light`, brightness on the card (app: part data 22168)
- [x] SPIKE 3×3 Colour Light Matrix (type 64): `ColorLightMatrix`, on the card (app; no LDraw
      part found yet)
- [x] Power Functions motors over IR (`PFMotor`, through a Colour and Distance Sensor): the
      `PROGRAM` line names each output's motor (`PF1R=m1` … `PF4B`), set in the Program pane's
      Power Functions section or by `hub_program`; the hub drives them from what its sensors
      send. Checked headless: forward, reverse, stop and 40% follow the program, in PF's 7
      steps, each command about 250 ms late, as Pybricks waits that long to send one

### Docs and release
- [x] Help topic `hubs`: each device, what it reads in the model and how much is an estimate
- [x] Agent guide `mechanisms.md`: the devices a hub program can use
- [~] Patch regenerated (fork fe92a4b) and built here on Windows; `tools/hub/build.sh` on macOS and
      Linux waits for the CI release run

## The link, version 2

One build of both halves goes out together, so the link changes in place (no version byte).
Little-endian. App → hub, a step:

```
"KBHS"  u32 until_ms  u8 buttons (pbio_button_flags_t)
hub:    f32 accel[3] (mm/s², the hub's frame: x forward, y left, z up; gravity reads +9810 z level)
        f32 gyro[3]  (deg/s, the same frame)
        u8  remote_buttons (pbio_button_flags_t)  u8 remote_on (a Remote is in the model, 0/1)
per port (6):
        f64 angle_deg  f64 speed_dps
        u8  prox (0..10)  i8 color (LEGO number, −1 none)  u8 reflection  u8 ambient
        u16 r, g, b (0..1024)
        u16 hue (0..359)  u8 sat (0..100)  u8 val (0..100)
        u16 distance_mm (Distance Sensor; 2000: nothing in range)
        u16 force_mn (Force Sensor, 0..10000)  u8 travel_tenth_mm (its plunger, 0..80)
        i8  tilt_pitch  i8 tilt_roll (WeDo tilt, degrees)
```

Hub → app, a report:

```
"KBHR"  u32 now_ms  u8 state (0 running)
per port (6):
        i16 duty (−1000..1000)  u8 coast
        u8  lights[9] (what the program last wrote to the device's lights: Distance Sensor 4
            brightnesses 0..100; Colour Sensor 3; Colour Light Matrix 9 colour ids; Colour and
            Distance Sensor its LED colour in [0]; unused: 0)
hub:    u8 light_rgb[3] (status light, 0..255)
        u8 matrix[25] (5×5 brightness 0..100, row by row from the top left)
        u16 beep_hz (0: silent)
```

## Notes

- The hub IMU's frame and where it sits in each hub part are an estimate from the LDraw parts:
  the hub's top is up, and its front is the end the Pybricks docs mark.
- Force: the real sensor reads 0–10 N over about 8 mm of plunger travel. Here the plunger's travel
  is how far the first part along its axis pushes into it, and the force grows with it.
