//! Pneumatics (plan `mechanism-coverage.md` phase 7): air in sections of tube between closed
//! valves. Each section's pressure comes from how much air it holds and its volume: cylinder and
//! pump chambers grow and shrink with their telescopes, tanks and tubes hold their own. The tubes
//! and tanks of a section share one pressure; air flows between them and each chamber through
//! its port at a rate set by the pressure difference ([`FLOW`]), so a cylinder fills and empties
//! over a moment, as through real tubes and valves. A port with no tube on it opens its section
//! to the air. A cylinder pushes its telescope with (pressure − the air's) × area on each side; a pump's
//! chamber pushes air out through a one-way valve and draws fresh air back in, and its piston
//! stops where the air is at its most.
//!
//! Pressures are absolute, in bar (1: the open air). Air is counted as bar · LDU³.

use crate::dynamics::LDU_M;
use crate::{Limit, LimitOn, LimitSource, Mechanism};

/// Bar in pascal.
const BAR: f64 = 1e5;
/// A valve's lever counts as over this far from the middle (degrees).
const VALVE_THROW: f64 = 10.0;
/// A pump's chamber this close to its most pressure (bar) counts as there.
const AT_MOST: f64 = 1e-3;
/// How fast air flows through a chamber's port (and a pump's valves): LDU³ of air at 1 bar a
/// second per bar of difference. An estimate for a LEGO tube's bore and a valve's passage, set so
/// a large cylinder takes about half a second for its stroke at a bar.
pub const FLOW: f64 = 4.0e5;

/// What holds a volume of air.
#[derive(Debug, Clone, PartialEq)]
pub enum Volume {
    /// A tank or a tube (LDU³).
    Fixed(f64),
    /// A chamber of a telescope (spring `spring` measures its length): `dead` LDU³ plus `area`
    /// LDU² for every LDU the length is past `from` (`grows` with the length) or short of it, up to
    /// `stroke`.
    Chamber { spring: usize, area: f64, from: f64, grows: bool, stroke: f64, dead: f64 },
}

/// A volume of air.
#[derive(Debug, Clone, PartialEq)]
pub struct Node {
    /// The port it is behind (`None`: a pump's chamber, behind its one-way valve).
    pub port: Option<usize>,
    pub volume: Volume,
    /// Its air (bar · LDU³), and pressure now (bar).
    pub air: f64,
    pub pressure: f64,
    /// A graph part it is in, and what it is, for the pane.
    pub part: u32,
    pub what: String,
    /// A tube's member file (the view tints its drawing by its pressure); empty otherwise.
    pub key: String,
}

/// How a valve is set.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Setting {
    /// Drawn in one position: +1 inlet to `a`, −1 to `b`, 0 closed.
    Held(i8),
    /// Its lever's coordinate (rad), `sign`: which way is towards `a`.
    Lever { coord: usize, sign: f64 },
}

#[derive(Debug, Clone, PartialEq)]
pub struct Valve {
    pub inlet: usize,
    pub a: usize,
    pub b: usize,
    pub setting: Setting,
    pub part: u32,
}

/// A pump: its chamber node, the port it pushes out of, its most pressure (bar, gauge), and the
/// spring measuring its length. While the chamber is at its most the piston can't go further in:
/// its limit `limit` (on that length, [`LimitOn::Spring`]) is closed at the length now, else open
/// (in or out of a loop: a crank's pump has no slide coordinate of its own). With
/// *Real motors*, a pump a motor works has no most: the air pushes back on its piston and the
/// motor stalls when it can push no more.
#[derive(Debug, Clone, PartialEq)]
pub struct Pump {
    pub node: usize,
    pub out: usize,
    pub most: f64,
    pub spring: usize,
    pub limit: Option<usize>,
}

/// A push on a telescope (spring `spring`): each node's pressure over the air's times `area` (m²,
/// signed: + pushes it longer).
#[derive(Debug, Clone, PartialEq)]
pub struct Push {
    pub spring: usize,
    pub sides: Vec<(usize, f64)>,
}

/// The model's air.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct AirNet {
    /// Port count; vertex `ports` is the open air.
    pub ports: usize,
    /// Ports with a tube on them (the others are open to the air).
    pub tubed: Vec<bool>,
    /// Ports always joined (a tube's two ends, a T-piece's or a tank's ports).
    pub joins: Vec<(usize, usize)>,
    pub nodes: Vec<Node>,
    pub valves: Vec<Valve>,
    pub pumps: Vec<Pump>,
    pub pushes: Vec<Push>,
    /// Each port's section after the last step (`usize::MAX`: open to the air).
    pub section: Vec<usize>,
    /// Each node's air when the mechanism was built ([`Mechanism::reset`] puts it back).
    pub start: Vec<f64>,
}

fn find(p: &mut [usize], mut x: usize) -> usize {
    while p[x] != x {
        p[x] = p[p[x]];
        x = p[x];
    }
    x
}

impl AirNet {
    /// Node `n`'s volume now (LDU³).
    pub fn volume(&self, m: &Mechanism, n: usize) -> f64 {
        match self.nodes[n].volume {
            Volume::Fixed(v) => v,
            Volume::Chamber { spring, area, from, grows, stroke, dead } => {
                let len = m.spring_length(spring);
                let x = if grows { len - from } else { from - len };
                dead + area * x.clamp(0.0, stroke)
            }
        }
    }

    /// Valve `v`'s position now: +1 inlet to `a`, −1 to `b`, 0 closed.
    pub fn valve_position(&self, m: &Mechanism, v: usize) -> i8 {
        match self.valves[v].setting {
            Setting::Held(s) => s,
            Setting::Lever { coord, sign } => {
                let deg = (sign * m.q.get(coord).copied().unwrap_or(0.0)).to_degrees();
                if deg > VALVE_THROW {
                    1
                } else if deg < -VALVE_THROW {
                    -1
                } else {
                    0
                }
            }
        }
    }

    /// The ports' sections as the valves are set now: a root per port, the air's `ports`.
    fn sections(&self, m: &Mechanism) -> Vec<usize> {
        let air = self.ports;
        let mut uf: Vec<usize> = (0..=air).collect();
        let join = |uf: &mut Vec<usize>, a: usize, b: usize| {
            let (ra, rb) = (find(uf, a), find(uf, b));
            if ra != rb {
                // The air stays its own root.
                if ra == air { uf[rb] = ra } else { uf[ra] = rb }
            }
        };
        for &(a, b) in &self.joins {
            join(&mut uf, a, b);
        }
        for (p, &tubed) in self.tubed.iter().enumerate().take(self.ports) {
            if !tubed {
                join(&mut uf, p, air);
            }
        }
        for v in 0..self.valves.len() {
            let Valve { inlet, a, b, .. } = self.valves[v];
            match self.valve_position(m, v) {
                1 => {
                    join(&mut uf, inlet, a);
                    join(&mut uf, b, air);
                }
                -1 => {
                    join(&mut uf, inlet, b);
                    join(&mut uf, a, air);
                }
                _ => {}
            }
        }
        (0..=air).map(|p| find(&mut uf, p)).collect()
    }

    /// One step of air over a section's `members` (node indices) at their volumes `vols`: its tubes
    /// and tanks share one pressure, and each chamber trades air with them through its port,
    /// `g` (LDU³ per bar) for the step. Solved implicitly, so a big `g` just evens it out. `open`:
    /// the section is open to the air at that pressure.
    fn flow(&mut self, members: &[usize], vols: &[f64], open: Option<f64>, g: f64) {
        let chamber = |n: &Node| matches!(n.volume, Volume::Chamber { .. });
        let (ch, fast): (Vec<usize>, Vec<usize>) = members.iter().partition(|&&i| chamber(&self.nodes[i]));
        // The shared pressure after the step.
        let shared = match open {
            Some(p) => Some(p),
            None => {
                let (vm, nm) = fast.iter().fold((0.0, 0.0), |a, &i| (a.0 + vols[i], a.1 + self.nodes[i].air));
                let (mut num, mut den) = (nm, vm);
                for &i in &ch {
                    let k = g / (vols[i] + g);
                    num += k * self.nodes[i].air;
                    den += g * (1.0 - k);
                }
                (den > 1e-12).then_some(num / den)
            }
        };
        let Some(p) = shared else {
            for &i in members {
                self.nodes[i].pressure = if vols[i] > 0.0 { self.nodes[i].air / vols[i] } else { 1.0 };
            }
            return;
        };
        for &i in &fast {
            self.nodes[i].air = p * vols[i];
            self.nodes[i].pressure = p;
        }
        for &i in &ch {
            let v = vols[i];
            let pi = if v + g > 0.0 { (self.nodes[i].air + g * p) / (v + g) } else { p };
            self.nodes[i].air = pi * v;
            self.nodes[i].pressure = pi;
        }
    }

    /// Whether pump `p`'s piston moves with a motor's output (one island).
    fn motor_worked(&self, m: &Mechanism, p: usize) -> bool {
        let Some(&(k, _)) = m.spring_jacobian(self.pumps[p].spring, |_| true).first() else { return false };
        let Some(&island) = m.island_of.get(k) else { return false };
        m.motors.iter().any(|mo| m.bodies[mo.output as usize].coord.and_then(|c| m.island_of.get(c)) == Some(&island))
    }

    /// One step: volumes from where the telescopes are, the air evened out over each section,
    /// the pumps' one-way valves, and the pushes on the telescopes. `real`: the motors are
    /// *Real motors* (a pump they work has no most).
    pub(crate) fn step(&mut self, m: &mut Mechanism, real: bool, dt: f64) {
        let vols: Vec<f64> = (0..self.nodes.len()).map(|n| self.volume(m, n)).collect();
        let roots = self.sections(m);
        let air = roots[self.ports];
        let g = FLOW * dt;
        let chamber = |n: &Node| matches!(n.volume, Volume::Chamber { .. });
        // Each section's nodes; a pump's chamber joins its outlet's while it is over its pressure
        // (its one-way valve open).
        let mut groups: std::collections::BTreeMap<usize, Vec<usize>> = std::collections::BTreeMap::new();
        for (i, n) in self.nodes.iter().enumerate() {
            if let Some(p) = n.port {
                groups.entry(roots[p]).or_default().push(i);
            }
        }
        let pressure = |n: &Node, v: f64| if v > 0.0 { n.air / v } else { 1.0 };
        let mut drawing = Vec::new();
        for p in &self.pumps {
            let c = p.node;
            let root = roots[p.out];
            let pc = pressure(&self.nodes[c], vols[c]);
            let out = if root == air {
                1.0
            } else {
                groups.get(&root).and_then(|g| g.iter().find(|&&i| !chamber(&self.nodes[i]))).map_or(1.0, |&i| self.nodes[i].pressure)
            };
            if pc > out {
                groups.entry(root).or_default().push(c);
            } else if pc < 1.0 {
                drawing.push(c);
            }
        }
        for (&root, members) in &groups {
            self.flow(members, &vols, (root == air).then_some(1.0), g);
        }
        // A pump drawing fresh air in through its inlet valve.
        for c in drawing {
            let n = &mut self.nodes[c];
            n.air = (n.air + g) * vols[c] / (vols[c] + g);
            n.pressure = n.air / vols[c].max(1e-9);
        }
        // Pump chambers neither pushing nor drawing keep their air.
        for p in &self.pumps {
            let n = &mut self.nodes[p.node];
            n.pressure = pressure(n, vols[p.node]);
        }
        // A pump at its most: its piston goes no further in.
        let worked: Vec<bool> = (0..self.pumps.len()).map(|p| real && self.motor_worked(m, p)).collect();
        for (p, &worked) in self.pumps.iter().zip(&worked) {
            let Some(li) = p.limit else { continue };
            let full = !worked && self.nodes[p.node].pressure - 1.0 >= p.most - AT_MOST;
            let len = m.spring_length(p.spring);
            let l = &mut m.limits[li];
            l.lo = if full { len } else { f64::NEG_INFINITY };
        }
        // Each telescope's push, as a spring: the chambers' air is one (its pressure falls as the
        // piston makes room), stiff when a chamber is small. Linearised about the length now and
        // handed to the solver as stiffness and rest length, which it takes implicitly; a steady
        // push alone would overshoot each step and flick back and forth.
        let ldu3 = LDU_M * LDU_M * LDU_M;
        for push in &self.pushes {
            let f: f64 = push.sides.iter().map(|&(n, area)| (self.nodes[n].pressure - 1.0) * BAR * area).sum();
            let k: f64 = push
                .sides
                .iter()
                .filter(|&&(n, _)| vols[n] > 0.0)
                .map(|&(n, area)| self.nodes[n].pressure * BAR * area * area / (vols[n] * ldu3))
                .sum();
            let len = m.spring_length(push.spring);
            if let Some(s) = m.springs.get_mut(push.spring) {
                let c = s.rate.map_or(0.0, |r| r.1);
                if k > 1e-9 {
                    (s.push, s.rest, s.rate) = (0.0, len + f / (k * LDU_M), Some((k, c)));
                } else {
                    (s.push, s.rate) = (f, Some((0.0, c)));
                }
            }
        }
        self.section = roots.into_iter().map(|r| if r == air { usize::MAX } else { r }).collect();
    }

    /// The pressure (bar, gauge) at port `p` after the last step.
    pub fn port_pressure(&self, p: usize) -> f64 {
        let Some(&s) = self.section.get(p) else { return 0.0 };
        if s == usize::MAX {
            return 0.0;
        }
        self.nodes
            .iter()
            .enumerate()
            .find(|(_, n)| n.port.is_some_and(|q| self.section.get(q) == Some(&s)))
            .map_or(0.0, |(_, n)| n.pressure - 1.0)
    }
}

impl Mechanism {
    /// Sets the model's air (built with the mechanism): each pump gets a limit on its length, open
    /// until its air is at its most.
    pub fn set_air(&mut self, mut net: AirNet) {
        for p in &mut net.pumps {
            let body = self.springs[p.spring].b;
            p.limit = Some(self.limits.len());
            self.limits.push(Limit {
                on: LimitOn::Spring(p.spring),
                lo: f64::NEG_INFINITY,
                hi: f64::INFINITY,
                source: (LimitSource::Data, LimitSource::Data),
                body,
            });
        }
        if !net.pumps.is_empty() {
            self.rebuild_islands();
        }
        // Everything starts at the open air's pressure.
        for i in 0..net.nodes.len() {
            let v = net.volume(self, i);
            let n = &mut net.nodes[i];
            if n.air <= 0.0 {
                (n.air, n.pressure) = (v, 1.0);
            }
        }
        net.start = net.nodes.iter().map(|n| n.air).collect();
        self.air = Some(net);
        self.air_step(false, 0.0);
    }

    /// The air after a step ([`AirNet::step`]); [`Mechanism::step`] runs it, and *Real motors*
    /// runs it after each of its steps with `real`; `dt`: the step (s), for the air flowing.
    pub fn air_step(&mut self, real: bool, dt: f64) {
        if let Some(mut net) = self.air.take() {
            net.step(self, real, dt);
            self.air = Some(net);
        }
    }
}
