//! Motors, power units and controls (S07; plan `docs/plans/p6-dynamics.md` §2.4).
//!
//! Every motor of a mechanism sits on a **port**: an output of a **supply** (a power unit from
//! `data/power.ron`). Each step, [`Electrics::linearize`] turns the ports' commands and the
//! supplies' voltages into each motor's torque line for the dynamics ([`MotorDrive`]), and
//! [`Electrics::commit`] takes the motors' speeds back: currents, the supplies' sag, current
//! limits and cut-outs, telemetry. A supply's sag lags one step, which is stable for any LEGO
//! supply's internal resistance (well below a motor's).

mod lines;

pub use lines::{PowerLine, electrics};

use kb_mech::dynamics::MotorDrive;
use kb_partdata::motors::DcParams;
use kb_partdata::power::{Control, PowerUnit};

/// A cut-out trips after the current stays over its limit this long (s): a motor starting draws
/// its stall current for a moment, which real hubs allow.
pub const CUTOUT_DELAY_S: f64 = 0.5;

/// Speed regulation (SPIKE, EV3): proportional and integral gains, as multiples of the motor's
/// `k_v` (V per rad/s of error, and per rad of accumulated error).
const SPEED_KP: f64 = 4.0;
const SPEED_KI: f64 = 40.0;

/// What a port is told to do.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Command {
    /// −1…1: full reverse to full forward, as the unit's control allows (PF steps of 1/7, a 9V
    /// dial's steps, a share of no-load speed for a speed-regulated port). 0 lets the motor float.
    Run(f64),
    /// Open circuit: the motor turns freely against its own friction.
    Float,
    /// Short circuit: the motor brakes itself.
    Brake,
}

/// How many steps the control has each way (the controls panel's resolution).
pub fn steps(c: &Control) -> u32 {
    match c {
        Control::Direct => 1,
        Control::PfPwm => 7,
        Control::Steps(v) => v.len().saturating_sub(1).max(1) as u32,
        Control::Percent | Control::SpeedRegulated => 100,
    }
}

/// One supply: a power unit and its live state.
#[derive(Debug, Clone, PartialEq)]
pub struct Supply {
    pub unit: PowerUnit,
    /// Voltage at its terminals (V) and the current it gives (A), from the last commit.
    pub volts: f64,
    pub amps: f64,
}

/// A motor's port and its telemetry.
#[derive(Debug, Clone, PartialEq)]
pub struct Port {
    /// The motor's DC model (`None`: a motor the catalogue cannot fit; it runs free).
    pub dc: Option<DcParams>,
    pub supply: usize,
    /// Output of the supply: ports on one output share its setting's current limit.
    pub output: u32,
    pub command: Command,
    /// Cut out (over its limit too long): off until the command changes.
    pub tripped: bool,
    /// Telemetry: voltage across the motor (V), current (A), speed (rad/s), torque (N·m).
    pub volts: f64,
    pub amps: f64,
    pub omega: f64,
    pub torque: f64,
    /// Seconds the output has been over its limit.
    over: f64,
    /// Soft current limit: share of the voltage passed.
    limit_scale: f64,
    /// Speed regulation's accumulated error (rad).
    integral: f64,
    /// The voltage and slope used this step (for the commit).
    applied: (f64, f64),
}

impl Port {
    fn new(dc: Option<DcParams>, supply: usize, output: u32) -> Self {
        Self {
            dc,
            supply,
            output,
            command: Command::Run(1.0),
            tripped: false,
            volts: 0.0,
            amps: 0.0,
            omega: 0.0,
            torque: 0.0,
            over: 0.0,
            limit_scale: 1.0,
            integral: 0.0,
            applied: (0.0, 0.0),
        }
    }

    /// Mechanical power out (W) and electrical power in (W).
    pub fn power(&self) -> (f64, f64) {
        (self.torque * self.omega, self.volts * self.amps)
    }
}

/// The electrical side of one mechanism.
#[derive(Debug, Clone, PartialEq)]
pub struct Electrics {
    pub supplies: Vec<Supply>,
    /// Per motor of the mechanism, in order.
    pub ports: Vec<Port>,
}

impl Electrics {
    /// Every motor on its own output of one supply of `unit` (plan decision D5).
    pub fn new(motors: Vec<Option<DcParams>>, unit: PowerUnit) -> Self {
        let volts = unit.volts;
        let ports = motors.into_iter().enumerate().map(|(i, dc)| Port::new(dc, 0, i as u32)).collect();
        Self { supplies: vec![Supply { unit, volts, amps: 0.0 }], ports }
    }

    /// Adds a supply; returns its index.
    pub fn add_supply(&mut self, unit: PowerUnit) -> usize {
        let volts = unit.volts;
        self.supplies.push(Supply { unit, volts, amps: 0.0 });
        self.supplies.len() - 1
    }

    /// Puts motor `m` on `output` of `supply`.
    pub fn assign(&mut self, m: usize, supply: usize, output: u32) {
        let p = &mut self.ports[m];
        (p.supply, p.output, p.tripped, p.integral) = (supply, output, false, 0.0);
    }

    /// Sets motor `m`'s command (a cut-out resets).
    pub fn set(&mut self, m: usize, command: Command) {
        let p = &mut self.ports[m];
        if p.command != command {
            (p.command, p.tripped, p.over) = (command, false, 0.0);
        }
    }

    /// Sets every motor's command.
    pub fn set_all(&mut self, command: Command) {
        for m in 0..self.ports.len() {
            self.set(m, command);
        }
    }

    /// Each motor's torque line for the next step, from its command, its supply's voltage and its
    /// speed `omega` (rad/s, from the last step).
    pub fn linearize(&mut self, omega: &[f64], dt: f64) -> Vec<MotorDrive> {
        let mut out = Vec::with_capacity(self.ports.len());
        for (m, p) in self.ports.iter_mut().enumerate() {
            let Some(dc) = p.dc else {
                out.push(MotorDrive::FREE);
                continue;
            };
            let w = omega.get(m).copied().unwrap_or(0.0);
            let s = &self.supplies[p.supply];
            let bus = s.volts;
            let eta_kv = dc.gearbox_eff * dc.k_v;
            let mut drive = MotorDrive { torque0: 0.0, slope: 0.0, friction: eta_kv * dc.i_noload_a, rotor_inertia: dc.rotor_inertia };
            let level = match p.command {
                _ if p.tripped => None,
                Command::Float => None,
                Command::Brake => Some(0.0),
                Command::Run(0.0) => None,
                Command::Run(x) => Some(x.clamp(-1.0, 1.0)),
            };
            let Some(level) = level else {
                // Open circuit: no current, no torque but friction.
                p.applied = (0.0, 0.0);
                out.push(drive);
                continue;
            };
            // Voltage `v0 − kp·ω` across the motor (kp > 0 only for speed regulation).
            let (v0, kp) = match &s.unit.control {
                Control::Direct => (bus * level.signum() * f64::from(level != 0.0), 0.0),
                Control::PfPwm => (bus * (level * 7.0).round() / 7.0, 0.0),
                Control::Percent => (bus * (level * 100.0).round() / 100.0, 0.0),
                Control::Steps(v) => {
                    let i = (level.abs() * (v.len() - 1) as f64).round() as usize;
                    (v[i] * level.signum() * bus / s.unit.volts, 0.0)
                }
                Control::SpeedRegulated => {
                    // PI on the speed, aiming at a share of the no-load speed at the unit's voltage.
                    let target = level * dc.no_load_speed(s.unit.volts);
                    let ff = target * dc.k_v + dc.i_noload_a * dc.r_ohm * target.signum();
                    let (kp, ki) = (SPEED_KP * dc.k_v, SPEED_KI * dc.k_v);
                    let v = ff + kp * (target - w) + ki * p.integral;
                    if v.abs() < bus {
                        p.integral += (target - w) * dt;
                        (ff + kp * target + ki * p.integral, kp)
                    } else {
                        (bus * v.signum(), 0.0)
                    }
                }
            };
            let v0 = v0 * p.limit_scale;
            let kp = kp * p.limit_scale;
            p.applied = (v0, kp);
            drive.torque0 = eta_kv * v0 / dc.r_ohm;
            drive.slope = eta_kv * (dc.k_v + kp) / dc.r_ohm;
            out.push(drive);
        }
        out
    }

    /// Takes the motors' speeds and torques after the step: currents, supply sag, limits,
    /// telemetry.
    pub fn commit(&mut self, omega: &[f64], torque: &[f64], dt: f64) {
        for s in &mut self.supplies {
            s.amps = 0.0;
        }
        for (m, p) in self.ports.iter_mut().enumerate() {
            p.omega = omega.get(m).copied().unwrap_or(0.0);
            p.torque = torque.get(m).copied().unwrap_or(0.0);
            let Some(dc) = p.dc else { continue };
            let (v0, kp) = p.applied;
            let open = v0 == 0.0 && kp == 0.0 && !matches!(p.command, Command::Brake);
            p.volts = if open { 0.0 } else { v0 - kp * p.omega };
            p.amps = if open { 0.0 } else { dc.current(p.volts, p.omega) };
            // The supply gives the share of the current its switching passes (PWM: the duty).
            let s = &mut self.supplies[p.supply];
            let duty = if s.volts > 0.0 { (p.volts.abs() / s.volts).min(1.0) } else { 0.0 };
            s.amps += p.amps.abs() * if matches!(s.unit.control, Control::Steps(_)) { 1.0 } else { duty };
        }
        // Per output: current limits (soft) and cut-outs.
        let mut outputs: Vec<(usize, u32, f64)> = Vec::new();
        for p in &self.ports {
            match outputs.iter_mut().find(|o| o.0 == p.supply && o.1 == p.output) {
                Some(o) => o.2 += p.amps.abs(),
                None => outputs.push((p.supply, p.output, p.amps.abs())),
            }
        }
        for p in &mut self.ports {
            let s = &self.supplies[p.supply];
            let Some(limit) = s.unit.output_limit_a else { continue };
            let amps = outputs.iter().find(|o| o.0 == p.supply && o.1 == p.output).map_or(0.0, |o| o.2);
            if s.unit.cutout {
                p.over = if amps > limit { p.over + dt } else { 0.0 };
                if p.over >= CUTOUT_DELAY_S {
                    p.tripped = true;
                }
            } else if amps > limit {
                p.limit_scale = (p.limit_scale * limit / amps).max(0.05);
            } else {
                p.limit_scale = (p.limit_scale * 1.02).min(1.0);
            }
        }
        for s in &mut self.supplies {
            s.volts = (s.unit.volts - s.unit.r_int_ohm * s.amps).max(0.0);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kb_partdata::motors::MotorCatalogue;
    use kb_partdata::power::PowerTable;

    fn data() -> std::path::PathBuf {
        std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    fn dc(id: &str) -> DcParams {
        DcParams::fit(MotorCatalogue::load(&data()).unwrap().get(id).unwrap()).unwrap()
    }

    fn unit(id: &str) -> PowerUnit {
        PowerTable::load(&data()).unwrap().get(id).unwrap().clone()
    }

    /// Runs one motor on a flywheel of inertia `j` against a load torque `load` (N·m) for `secs`
    /// (the dynamics reduced to one shaft). Returns its speed.
    fn spin(e: &mut Electrics, j: f64, load: f64, secs: f64) -> f64 {
        let dt = 1.0 / 240.0;
        let mut w = 0.0;
        for _ in 0..(secs / dt) as usize {
            let d = e.linearize(&[w], dt)[0];
            let jt = j + d.rotor_inertia;
            let free = (jt * w + dt * (d.torque0 - load)) / (jt + dt * d.slope);
            let f = dt * d.friction / (jt + dt * d.slope);
            w = if free.abs() <= f { 0.0 } else { free - f * free.signum() };
            e.commit(&[w], &[d.torque0 - d.slope * w - d.friction * w.signum()], dt);
        }
        w
    }

    #[test]
    fn pf_steps_scale_the_voltage() {
        let mut e = Electrics::new(vec![Some(dc("pf_m"))], unit("pf_aa_ir"));
        e.set(0, Command::Run(4.0 / 7.0));
        let w = spin(&mut e, 1e-5, 0.0, 1.0);
        let full = dc("pf_m").no_load_speed(e.ports[0].volts);
        assert!((e.ports[0].volts / (e.supplies[0].volts * 4.0 / 7.0) - 1.0).abs() < 1e-9);
        assert!((w / full - 1.0).abs() < 0.02, "{w} vs {full}");
    }

    #[test]
    fn two_motors_on_one_output_draw_double_current_and_sag_the_supply() {
        let one = {
            let mut e = Electrics::new(vec![Some(dc("pf_m"))], unit("pf_aa_ir"));
            spin(&mut e, 1e-5, 0.03, 1.0);
            (e.ports[0].amps, e.supplies[0].amps)
        };
        let mut e = Electrics::new(vec![Some(dc("pf_m")), Some(dc("pf_m"))], unit("pf_aa_ir"));
        e.assign(1, 0, 0);
        // Both on output 0, each on its own shaft with the same load.
        let dt = 1.0 / 240.0;
        let mut w = [0.0, 0.0];
        for _ in 0..240 {
            let d = e.linearize(&w, dt);
            for (k, d) in d.iter().enumerate() {
                let jt = 1e-5 + d.rotor_inertia;
                let free = (jt * w[k] + dt * (d.torque0 - 0.03)) / (jt + dt * d.slope);
                w[k] = free - dt * d.friction / (jt + dt * d.slope);
            }
            let t: Vec<f64> = d.iter().zip(&w).map(|(d, w)| d.torque0 - d.slope * w - d.friction).collect();
            e.commit(&w, &t, dt);
        }
        let total = e.supplies[0].amps;
        assert!((total / (2.0 * one.1) - 1.0).abs() < 0.05, "{total} A vs twice {} A", one.1);
        assert!((e.ports[0].amps / one.0 - 1.0).abs() < 0.05);
        // The terminals sag by R_int · I.
        let sag = 9.0 - e.supplies[0].volts;
        assert!((sag - 0.9 * total).abs() < 1e-9, "{sag} V");
    }

    #[test]
    fn a_stalled_powered_up_large_motor_trips_the_hub() {
        let mut e = Electrics::new(vec![Some(dc("pup_l"))], unit("technic_hub"));
        // Held still: stall current 1.4 A over the hub's 1.0 A.
        let dt = 1.0 / 240.0;
        let mut t = 0.0;
        while !e.ports[0].tripped && t < 2.0 {
            let d = e.linearize(&[0.0], dt)[0];
            e.commit(&[0.0], &[d.torque0], dt);
            t += dt;
        }
        assert!(e.ports[0].tripped && (t - CUTOUT_DELAY_S).abs() < 0.02, "tripped after {t} s");
        let d = e.linearize(&[0.0], dt)[0];
        assert_eq!((d.torque0, d.slope), (0.0, 0.0));
        e.commit(&[0.0], &[0.0], dt);
        assert_eq!(e.ports[0].amps, 0.0);
        // A new command resets it.
        e.set(0, Command::Run(-1.0));
        assert!(!e.ports[0].tripped);
    }

    #[test]
    fn a_spike_motor_at_half_speed_holds_it_until_the_voltage_runs_out() {
        let m = dc("spike_m");
        let target = 0.5 * m.no_load_speed(8.3);
        let stall = m.stall_torque(8.3);
        for load in [0.0, 0.2 * stall, 0.4 * stall] {
            let mut e = Electrics::new(vec![Some(m)], unit("spike_hub"));
            e.set(0, Command::Run(0.5));
            let w = spin(&mut e, 1e-5, load, 2.0);
            assert!((w / target - 1.0).abs() < 0.02, "load {load}: {w} vs {target} rad/s");
        }
        // Past what the bus can give at that speed, it slows.
        let mut e = Electrics::new(vec![Some(m)], unit("spike_hub"));
        e.set(0, Command::Run(0.5));
        let w = spin(&mut e, 1e-5, 0.8 * stall, 2.0);
        assert!(w < 0.9 * target, "{w} vs {target}");
    }
}
