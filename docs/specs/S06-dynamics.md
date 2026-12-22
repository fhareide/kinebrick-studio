# S06 — Dynamics and load model (`kb_mech::dyn`)

## Purpose

Make motors **slow down and stall under real load** (decisions D4 and D6). The load comes from:

- the inertia of everything they spin;
- gravity on linkages and arms;
- friction in meshes, bushings and friction pins;
- worm self-locking and clutch slip;
- **forces coming back from the physics world**: balls being lifted, flex tension (S08, S09).

## As built (P6.2, 2026-10-27)

The first engine is **motor-coordinate dynamics on the kinematic solver** (plan
[p6-dynamics](../plans/p6-dynamics.md) §2.1, decision D1), not the full solver of §1–§2 below:
- `kb_mech::dynamics::MotorDynamics` implements `Engine`. Per island the motors are **leads**
  (free speeds) or **followers** (speeds the leads decide). For unit speed on each lead, one quiet
  velocity solve (`solve_islands(Some(..))`) gives every body's and motor's speed; from those, the
  reduced mass matrix, the motor slopes and the generalized forces (motor `τ0`, gravity on bodies
  with mass, external forces) are assembled, and `(M + dt·C) u⁺ = M u + dt·Q₀` is solved with
  motor friction as a Coulomb term (projected Gauss–Seidel, static at rest). The leads' drivers
  are set to `u⁺` and `Mechanism::step` runs as before.
- A lead the solver cannot move one way (a limit, a stop, a jam) is held when it would move that
  way, both ways when both are blocked: its motors sit at stall.
- Undriven parts stay kinematic (decision D2); gyroscopic terms are left out; masses are supplied
  by the caller (`BodyMass` per body, default none).
- S06's full solver may follow as a second engine behind the same `Engine` trait (plan phase
  P6.10).

### As built: springs (P6.6)

§7 as built: the spring is between two points of two bodies (a shock's holes, `Mechanism::springs`),
not on a prismatic coordinate; its force projects onto the leads by the rate its length changes.
One rate for every shock (`data/torque.ron` `shock`, an estimate); stiffness explicit, damping
implicit.

### As built: losses (P6.3)

§3 as built: mesh losses are Coulomb terms on the leads, not on mesh rows. Each load's path
efficiency from the lead motor (forward, and back with a worm's back efficiency 0) turns it into
a direction-dependent friction (`|q|/η − |q|` against the motion, `|q|(1 − η_back)` with it);
friction joints (0.5 N·cm) and other turning joints (0.02 N·cm, `bushing_ncm`) add symmetric drag.
There is no worm "lock row" with hysteresis: the back efficiency of 0 holds a back-driven worm by
static friction, and the kinematic solver's worm holds keep an undriven worm still as before.
Bushing friction from radial loads and the clutch gear are not built (plan D4, P6.11).

## 1. Equations

The state is the reduced coordinates `q` and velocities `v = q̇` (S05, spherical joints use 3-D
angular velocity). Dynamics:

```
M(q) v̇ + h(q, v) = τ_motor(v, electrics) + τ_grav(q) + τ_ext + τ_fric + τ_spring  +  Jᵀ λ
J v = 0 (couplings, closures, ideal drivers),   plus unilateral limits
```

- `M(q)`: the joint-space mass matrix, from the **composite rigid body algorithm** (CRBA) over the
  tree. It is sparse block-structured, and it is recomputed only when the island has closures or
  moving carriers. For a pure fixed-axis train, M is constant.
- `h`: Coriolis/centrifugal terms, from recursive Newton–Euler. Negligible at LEGO speeds, but
  cheap; kept.
- `τ_ext`: generalized forces from external wrenches, `Σ J_bodyᵀ F_body`. The wrenches come from
  contact impulses (S08) and flex tensions (S09), and are applied with **one-step lag**.

## 2. Time stepping

Semi-implicit, velocity-level, with these stabilizations:

```
[ M̃   Jᵀ ] [ v⁺ ]   [ M̃ v + dt (τ − h) ]
[ J    0 ] [ λ  ] = [ −(β/dt) Φ          ]       (Baumgarte β ≈ 0.2 for closures; couplings are exact, Φ = 0)
```

- **Implicit motor damping.** The motor torque `τ_m(ω) = τ_stall_eff − k ω` (linearized from S07
  each step) puts its slope into `M̃ = M + dt·K_motor`. This makes stiff motors stable at 240 Hz.
- **Implicit viscous friction**, added the same way (`+ dt·C`).
- Then position update: `q⁺ = q + dt v⁺`, with the exponential map for spherical joints. Then the
  S05 §7 position projection (step 3) for closures only, which removes drift.
- The linear solve is a sparse LDLᵀ with the KKT system (faer). The pattern is analyzed once per
  topology change, and only the numeric factorization runs per step. For islands with no closures
  and constant M, both the Schur complement `J M̃⁻¹ Jᵀ` and its factorization are reused across
  steps, which makes them O(nnz) per step.

## 3. Friction and losses

All of these are data-driven (S03 features, `data/materials.ron`):

| Source | Model |
|---|---|
| **Gear mesh loss** | Coulomb-like loss proportional to the transmitted load: `τ_loss = (1 − η) · |λ_mesh · r|`, opposing relative motion. Default η: spur 0.95, bevel 0.92, crown 0.85, rack 0.9, worm forward 0.4 |
| **Worm self-locking** | `η_back = 0` for worms. If power flows from the wheel into the worm (sign of `λ · ω_worm`), the mesh behaves as **locked**: an extra row `ω_wheel = 0` is added for that step (an active-set toggle, with hysteresis) |
| **Bushing/axle friction** | Per revolute joint: `τ = μ_b · r_axle · |F_radial| + τ_0` (τ_0 ≈ 0.02 N·cm, tunable). The radial force comes from the previous step's joint reaction |
| **Friction pins / axle-pins** | Coulomb with a holding torque from metadata (default friction pin ≈ 0.5 N·cm; to be measured) |
| **Clutch gear** | Joint is **locked** until `|τ_joint| > τ_slip` (≈ 2.5–5 N·cm, from data). Then it slips with kinetic torque `0.9 · τ_slip` |
| **Motor internal friction** | In the S07 motor model (no-load current) |

Coulomb terms are solved as **box-constrained** impulses in a few iterations of projected
Gauss–Seidel (PGS) on the reduced system, after the main solve. Static friction holds exactly at
zero velocity. This is the standard velocity-level friction formulation, applied in joint space.

## 4. Limits and contacts within the mechanism

- **Joint limits** are unilateral rows (λ ≥ 0), handled in the same PGS pass with restitution 0.
- **Self-collisions** inside the drivetrain (a rod hitting a frame) are *not* simulated in v1.
  The S08 interference checker flags them visually. Optional later: proxy contacts between
  mechanism bodies.

## 5. Gravity

- Per-body gravity wrench at the centre of mass, projected to generalized forces: `τ_grav = Jᵀ m g`.
- Gravity matters for linkages and arms, and for any vertical lift.

## 6. External loads from the physics world (balls)

- Every drivetrain body that has a collider in Rapier (S08) receives the **contact wrench**
  accumulated over the last physics step.
- The orchestrator (S10) passes it in as `τ_ext` for the next mechanism step.
- The mass ratio (a ball of about 1.5 g against drivetrain inertia) keeps one-step lag stable.
- A 10-ball cup on a chain lifter loads the motor exactly as it should.

## 7. Springs and shock absorbers

`Spring` features on prismatic joints add `τ = −k (s − s0) − c ṡ`, implicit in `M̃`, with stroke
limits as joint limits. Stiffness values are per part (soft/hard shock variants), and must be
measured or estimated (open question).

## 8. Energy and telemetry

Report these per step:

- **Per motor:** mechanical power, torque, speed.
- **Per mesh:** transmitted torque, loss.
- **Per joint:** reaction force magnitude. This feeds the "stress" heat-map overlay, which is
  informative only, not structural.
- **Totals:** kinetic energy, and an energy balance check (input − losses − ΔE). The balance
  should stay below 1% over 10 s in tests.

## 9. API

```rust
impl Mechanism {
    pub fn dyn_step(&self, s: &mut State, inputs: &DynInputs, dt: f64, out: &mut DynReport);
}
pub struct DynInputs<'a> {
    pub motors: &'a [MotorLinearization],     // from S07: (τ0, k) per motor coord, plus the electrical feedback hook
    pub ext_wrenches: &'a [(BodyId, Wrench)], // from S08/S09, lagged
    pub gravity: DVec3,
    pub ideal_drivers: &'a DriverInputs,
}
pub struct DynReport { pub joint_reactions: Vec<Wrench>, pub mesh_loads: Vec<f64>, pub motor_omega: Vec<f64>, pub energy: EnergyReport }
```

## Performance budget (240 Hz)

| Island | Budget |
|---|---|
| 1 motor, 50 axles, 60 meshes, no closures | < 40 µs |
| Linkage island with 10 closures, 30 bodies | < 150 µs |
| 20k-part loop (40 motors, about 60 islands, parallel) | < 2 ms total |

## Tests

- **Stall test:** a PF M motor on a winch drum of radius r, through a reduction G with efficiency η.
  The stall mass is `m = τ_stall · G · η / (g · r)`. The simulated stall must be within ±5% of this,
  given the same motor data.
- **Spin-up:** the time constant of a flywheel on a motor matches `J_total · ω0 / τ_stall`, ±5%.
- **Worm backdrive:** a weight hanging on the wheel does not move the worm (velocity < 1e-6).
- **Clutch:** a locked output slips at the configured torque, ±5%.
- **Energy balance**, as in §8.
