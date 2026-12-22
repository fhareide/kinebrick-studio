# S07 — Motors, power and controls (`kb_electric`)

## Purpose

Simulate the **electrical side** so that motors behave like the real ones (decisions D4, D5, D7):

- batteries and their internal resistance;
- controllers: IR receivers, switches, hubs and 9V speed regulators;
- PWM speed steps and current limits;
- DC motors with internal gearboxes, plus the speed-regulated servo motors of Spike and EV3.

The user can drive controls **live** while the simulation runs.

## 1. Motor catalogue (`data/motors.ron`)

```rust
pub struct MotorModel {
    pub id: MotorModelId,                   // "pf_m", "pf_l", "pf_xl", "pf_servo", "pup_l", "pup_xl", "pup_m_tacho",
                                            // "spike_s", "spike_m", "spike_l", "ev3_l", "ev3_m", "nxt", "9v_71427",
                                            // "9v_43362", "4p5v_...", "12v_..."
    pub family: Family,                     // PF | PoweredUp | Spike | Mindstorms | NineVolt | Legacy4p5 | Legacy12
    pub ldraw_parts: Vec<PartName>,         // assembled parts / shortcuts that are this motor (verified at authoring)
    pub nominal_v: f64,
    pub dc: DcParams,                       // at the OUTPUT shaft (gearbox included)
    pub control: MotorControl,              // OpenLoop | SpeedRegulated{max_rpm, kp, ki, torque_limit} | Servo{range_deg, steps}
    pub output_kind: OutputKind,            // AxleHole | Axle | DualAxleHole | Angular(..)
    pub internal_clutch_ncm: Option<f64>,
    pub rotor_inertia_kgm2: f64,            // reflected through the gearbox to the output
    pub sources: Vec<SmolStr>,              // where the numbers come from (measurement references)
}
pub struct DcParams { pub r_ohm: f64, pub k_v: f64 /* V·s/rad at output */, pub i_noload_a: f64, pub gearbox_eff: f64 }
```

**DC model at the output shaft:**

```
i = (V_eff − k_v ω) / R
τ = gearbox_eff · k_v · (i − i_noload·sign(ω))
```

So `τ_stall = η k_v (V/R − i0)`, `ω_noload ≈ (V − i0 R)/k_v`, and the curve is linear.

**Parameters.** Fit `R`, `k_v` and `i0` to published measurements: no-load rpm, stall torque, stall
current and no-load current at nominal voltage. The best-known public measurements are Philippe
Hurbain's ("Philo") motor comparison pages. Every number in `motors.ron` must carry a `sources`
entry. Until measured data is entered, the file holds **placeholders, flagged `verified: false`**,
and the UI shows "approximate motor data".

**Implementation task (P6):** collect no-load speed, stall torque and currents for every listed
motor from public measurements. Fit, validate the curve shape, and record the provenance.

### As built: measured data (2026-10-25)

`data/motors.ron` (`kb_partdata::motors`) holds the **measurements**; the fitted `DcParams` above
come with P6.
- **Coverage:** 24 motors from Philo's comparison page: the 9V Technic motors (2838, micromotor,
  71427, 43362, 5292, 47154), NXT, EV3 L/M, PF E/M/L/XL, the train motors, Powered Up Medium,
  Boost external and internal, Control+ L/XL and SPIKE M/L.
- **Per motor:**
  - no-load speed and current at 9 V;
  - stall torque and current (`extrapolated` where a thermal fuse stopped a direct measurement);
  - loaded points (torque, speed, current) at 3–12 V;
  - weight;
  - the LDraw parts that are this motor;
  - a source key. SPIKE's LEGO specification points are tagged `lego_spec`, the 9V train motor
    `vorst`.
- **Missing from the library** (catalogue only): 43362, the RC and Powered Up train motors, the
  Boost hub's internal motor.
- **`axle_output: false`** marks the micromotor (pulley) and the train motors (wheels built in),
  which have no part data.
- **Part data:** a `Motor` feature's `rpm` is the catalogue's no-load speed at 9 V. `check()`
  (run by the tests) reports:
  - a part-data motor model missing from the catalogue;
  - a speed that differs from the catalogue's;
  - a catalogue motor with an axle output but no part data.
- **Fixed:** 71427 360 rpm (it had 43362's 340) and SPIKE Medium 228 rpm (it had 185).
- **New part data:** 74569, EV3 Large 95658 and Medium 99455, NXT 53787, Boost 26913, Powered Up
  Medium 21980, SPIKE Large 54675 / 69730, SPIKE Medium 54696p02, E-Motor 87577, 47154c01, RC
  buggy 42908 (outer output only).
  - Outputs are on the axle connector each part resolves to.
  - Each was checked in a scratch model with an axle in the output: the motor is found and joined
    to the axle.
- **Speed slider:** sets `Mechanism::motor_scale`, a share of this 9 V speed. Hub voltages (SPIKE
  7.2–8.3 V, PF 9 V) come with the power model (§2).

### As built: the DC fit (P6.1, 2026-10-27)

`kb_partdata::motors::DcParams::fit` fits each catalogue motor from its no-load and stall points at
9 V: `R = V/i_stall`, `k_v = (V − i0·R)/ω0`, `η = τ_stall/(k_v·(i_stall − i0))` (all SI at the
output shaft). No-load speed and stall torque come out exactly; `line(v, ω)` gives S06 the
linearization `τ = τ0 − c·ω`, and `operating_point(v, τ)` the speed and current under a load.
- **Against the loaded points** (Philo's lifting tests): at 9 V most motors are within 15% on
  speed and 30% on current (PF Medium −1% and +5%, PF L −8% and +11%, PF XL −4% and +28%). At low
  voltage (4.5 V) the line over-predicts the speed loss by up to 50%: the no-load current is a
  constant friction, not one that falls with voltage. The micromotor (−56% speed) fits worst: its
  internal gearbox loses far more under load than at no load.
- **Rotor inertia** is not published: `J = 0.02 s · η·k_v²/R` (a 20 ms mechanical time constant),
  flagged as an estimate (plan p6-dynamics D8). PF Medium: 5.2e-5 kg·m² at the output.
- Every motor has a stall measurement, so the fit from a loaded point the plan allowed for is not
  needed.

## 2. Power sources (`data/power.ron`)

```rust
pub struct BatteryModel {
    pub id: SmolStr,                 // "pf_aa_box", "pf_aaa_box", "pf_rechargeable", "pup_hub_aa", "control_plus_hub",
                                     // "spike_hub_li", "ev3_brick_aa", "9v_train_regulator" (mains), "lab_supply"
    pub cells: CellChem,             // Alkaline | NiMH | LiPo | Mains
    pub v_oc_curve: Vec<(f64, f64)>, // open-circuit V vs state of charge (0..1)
    pub r_int_ohm: f64,
    pub capacity_ah: f64,
    pub current_limit_a: Option<f64>,// e.g. PF rechargeable/PUp overcurrent cut-out
}
```

There is a **lab supply** mode (an ideal voltage) for testing mechanisms without battery effects.

### As built: power units (P6.1, 2026-10-27)

`data/power.ron` (`kb_partdata::power`, checked by `validate-data`) lists **power units**: a supply
and the controller its motors plug into, as the user picks one (plan p6-dynamics D5). Each has an
open-circuit voltage, internal resistance, a `Control` (`Direct`, `PfPwm` 7 steps, `Percent`,
`Steps([V…])`, `SpeedRegulated`), an optional output count, a per-output current limit with or
without cut-out, and capacity. Units: lab supply 9 V (the default, `lab_9v`), PF AA and AAA boxes,
PF AA box with IR receiver, PF rechargeable, 9V battery box, 9V speed regulator, Powered Up hub,
Technic hub, SPIKE hub, EV3 brick. Apart from the lab supply every number is an **estimate**
(alkaline cells about 0.15 Ω each); the SoC curve of the sketch above is left out until battery
drain is modelled.

## As built (P6.4, 2026-10-27)

`kb_electric` (plan p6-dynamics §2.4) is simpler than the device and wire graph below: a list of
**supplies** (power units from `power.ron`) and one **port** per motor (supply, output, command).
- The controller is a property of the unit (`Control`), not a device of its own; ports on one
  output share its current limit. Speed regulation is a PI loop folded into the motor's line.
- `linearize` and `commit` work as §3 describes (bus sag lagged one step, duty share of current
  for PWM, soft limits scaling the duty, cut-outs after 0.5 s over the limit).
- Wires and devices as parts, the schematic panel and `DEVICE`/`WIRE`/`CONTROL` lines are not
  built (decision D6): `0 !KINEBRICK POWER [pN] unit=… [supply=…] [output=…]` assigns units instead.
- State of charge is not integrated.

## 3. Controllers and topology

```rust
pub enum Device {
    Battery(BatteryInst),
    PfIrReceiver { channel: u8, outputs: [PortId; 2], max_current_a: f64 },   // 7-step PWM per output (+float/brake)
    PfPolaritySwitch { state: Tri /* fwd/off/rev */ },
    PfSpeedRemote / PfRemote,                                                  // UI input devices (§5)
    PupHub { ports: Vec<PortId>, per_port_limit_a: f64 },                      // 2-port Hub, Technic Hub (4), Move Hub
    PupRemote,
    SpikeHub { ports: [PortId; 6] },                                           // motors in speed-regulated mode
    NineVoltController { steps: Vec<f64> /* voltage per step */ },
    Motor(MotorInst),
    LightOrIdle,                                                               // passive loads (lights) for current draw
}
pub struct Wire { pub from: (DeviceId, PortId), pub to: (DeviceId, PortId), pub resistance_ohm: f64 /* default ≈ 0 */ }
```

**Electrical solve per step.** The network is a tree: one source, to controller, to motors, so it
is solved directly with no general circuit solver.

1. Bus voltage: `V_bus = V_oc(SoC) − R_int · Σ i_out`.
2. Each output port: `V_eff = duty · V_bus · polarity`, where duty is PWM step / 7 for PF, or −100…100% for PUp.
3. Each motor's current depends on ω (from mechanics), so it is solved **implicitly**: give S06 the
   linearization `τ = τ0 − k ω` with `τ0 = η k_v (V_eff/R − i0)` and `k = η k_v² / R`.
4. Apply the receiver and hub current limits: if total current exceeds the limit, scale the duty
   down (PF receiver thermal behaviour is approximated as a soft limit), or trip a cut-out for PUp
   overcurrent protection.
5. Integrate SoC: `SoC −= Σi · dt / (3600 · capacity)`. Off by default, so long runs don't drain.

**Speed-regulated motors** (Spike, EV3, PUp tacho motors in speed mode): a PI controller on the
encoder ω produces `V_eff`, clamped by `V_bus`. When torque saturates, the motor drops below set
speed, which is realistic behaviour. **Servo mode** uses position control with a step input.

## 4. Wiring in the model

- PF and PUp cables are flex parts (S09) **and** electrical wires.
  - If a cable flex path connects two `PowerPort` features, the wire is created automatically.
  - Otherwise the user wires in the **Electrics panel**, an abstract schematic (S14), which writes
    `0 !KINEBRICK WIRE` metas.
- Validation: ports compatible by family (PF to PF; PUp to PUp; adapters exist), with a diagnostic
  for unpowered motors.

## 5. Live controls

- **Remote panel:** a virtual PF IR remote, speed remote, PUp remote and 9V dial. These are clickable
  in the UI, and mappable to keyboard keys (`!KINEBRICK KEYMAP`).
- **Switches** on the model are clickable in the 3D view during simulation (the polarity switch
  lever flips).
- **Scripted control timeline** (not programming, just a schedule): "at t = 5 s set channel 1A to
  +4". This is used for benchmarks and demos, stored as `0 !KINEBRICK SCHEDULE ...`.

### As built: live controls (P6.7, 2026-10-27)

The Simulate panel's *Real motors* mode has a power unit picker and a step slider per motor (the
unit's steps); no remote panels, switches in the 3D view, keymaps or schedules yet. Telemetry
(rpm, N·cm, A, V, stalled, cut out) is in the panel and on labels at the motors.

## 6. Telemetry

Per motor: V_eff, current, ω (rpm), torque, power, temperature proxy (I²R integral), and stall flag.
Per battery: voltage, current, SoC. The overlays show live rpm and torque at every motor.

## 7. API

```rust
pub struct Electrics { devices: Vec<Device>, wires: Vec<Wire>, /* ... */ }
impl Electrics {
    pub fn build(model: &Model, graph: &ConnectivityGraph, catalogue: &Catalogue) -> (Self, Vec<Diagnostic>);
    pub fn linearize(&mut self, motor_omega: &[f64], dt: f64) -> Vec<MotorLinearization>; // before the S06 step
    pub fn commit(&mut self, motor_omega: &[f64], dt: f64);                                // after: currents, SoC, telemetry
    pub fn input(&mut self, ev: ControlEvent);                                             // UI / schedule
}
```

## 8. Extension points (not v1)

- **Programmable hubs:** a `Controller` trait that receives sensor values and sets port duties. A
  future scripting or blocks layer plugs in here.
- **Sensors:** encoder angle (already available), colour, distance, touch. These need ray queries
  against the physics world.
- **Pneumatics:** a separate `fluid` domain with the same linearize/commit pattern.

## Tests

- Each motor model reproduces its source no-load rpm and stall torque within ±2% (fit quality).
- Two motors on one PF IR channel draw double current, and the voltage sags by `R_int · I`.
- A PUp hub overcurrent trips the cut-out when the motor stalls.
- A Spike motor at 50% speed holds rpm until its load reaches the torque limit.
