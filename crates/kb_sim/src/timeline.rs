//! The Simulate timeline (plan `docs/plans/sim-timeline.md`): a length that loops, and a track per
//! driven thing holding speed keys. Every connected motor has a track of its own (made here from
//! the mechanism, never added by hand); any part that can turn or slide can get one too. The
//! timeline sets the drivers' speeds at each step of a run, a scrub, a ball run and a video.
//!
//! In the model it is `!KINEBRICK` lines in the main file, naming parts by their ids:
//!
//! ```text
//! 0 !KINEBRICK TIMELINE length=10 loop=1 use=timeline
//! 0 !KINEBRICK TRACK motor=p1 keys=0:1,3.5:1,4:-1r
//! 0 !KINEBRICK TRACK part=p4 off keys=0:30,1.5:30,2.5:60r,6:0
//! 0 !KINEBRICK TRACK motor=p2 rate=-0.5 keys=0:1
//! 0 !KINEBRICK TRACK pump=s1.0 keys=0:60
//! 0 !KINEBRICK CAMERA keys=0:10;-24;0;0.75;0.55;400,4:10;-24;0;2.1;0.4;260
//! ```
//!
//! `CAMERA` is the camera track, views over the same time ([`crate::camera_path`]).
//!
//! `use` says what runs the model: `knobs` (the Play tab: each track steady at its own speed, a
//! motor's rated or a part's 30, times its knob; the keys are kept but not played) or `timeline`
//! (the Advanced tab: the keys over time, times the knob). Left out, a model with timeline lines
//! uses the timeline (models from before the Play tab) and one without uses the knobs.
//!
//! `rate` is the track's knob on the Play tab: it multiplies the track's speed (negative runs the
//! track backward, 0 stops it). Left out, it is 1.
//!
//! A key is `time:value`, with `r` when the speed ramps to it from the key before (else it steps
//! at the key). A motor's value is its share of the rated speed (1 = rated, forward; with *Real
//! motors* the share of full power); a part's is rpm, or LDU/s on a slide; a pump's (run as a motor, `pump=` its body piece) strokes a
//! minute, either sign the same. Motor tracks as they
//! start (on, rated speed throughout) and the default length and loop write no line.

use crate::overrides::{Origin, PartRefs, ids};
use crate::real_motors::RealMotors;
use kb_electric::Command;
use kb_ldraw::{Line, Meta, fmt_num};
use kb_mech::{BodyId, Mechanism};
use kb_mesh::Scene;
use std::collections::BTreeMap;
use std::f64::consts::TAU;

/// A new timeline's length (s).
pub const DEFAULT_LENGTH: f64 = 10.0;
/// A new part track's speed (rpm, or LDU/s on a slide).
pub const PART_SPEED: f64 = 30.0;
/// A new pump track's speed (strokes a minute).
pub const PUMP_SPEED: f64 = 60.0;
/// A pump run as a motor turns back this close to either end of its stroke (LDU)...
const STROKE_END: f64 = 0.5;
/// ...or where it would be past that this long from now (s): a step (a scrub's, a slow frame's)
/// may be longer than the margin.
const LOOK_AHEAD: f64 = 0.05;
/// Keys snap to this (s).
pub const SNAP: f64 = 0.1;

/// A speed from `t` on (a step), or reached at `t` from the key before (`ramp`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Key {
    pub t: f64,
    pub v: f64,
    pub ramp: bool,
}

/// What a track drives.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Target {
    /// Motor `i` of the mechanism ([`Mechanism::motors`]).
    Motor(usize),
    /// Motor `k` of the motors with nothing in their output ([`Mechanism::unconnected_motors`]):
    /// only its own output piece turns. It has a track as any motor has, so it shows on the
    /// Play tab with its knob.
    FreeMotor(usize),
    /// A graph part, and its body (which turns or slides).
    Part { part: u32, body: BodyId },
    /// A pneumatic pump run as a motor: its body piece (graph part), the pump
    /// ([`kb_mech::air::AirNet::pumps`]) and the body that works it ([`pump_body`]). Its speed is
    /// strokes a minute, either sign the same.
    Pump { part: u32, pump: usize, body: BodyId },
}

impl Target {
    /// The body it drives (`None`: a motor, driven through its output).
    pub fn body(self) -> Option<BodyId> {
        match self {
            Target::Motor(_) | Target::FreeMotor(_) => None,
            Target::Part { body, .. } | Target::Pump { body, .. } => Some(body),
        }
    }

    /// The speed a new track for it starts at: a motor's rated, a part's [`PART_SPEED`], a pump's
    /// [`PUMP_SPEED`].
    pub fn own_speed(self) -> f64 {
        match self {
            Target::Motor(_) | Target::FreeMotor(_) => 1.0,
            Target::Part { .. } => PART_SPEED,
            Target::Pump { .. } => PUMP_SPEED,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Track {
    pub target: Target,
    /// Off: kept, but not driving.
    pub on: bool,
    /// By time; the first is at 0 and stays there.
    pub keys: Vec<Key>,
    /// The Play tab's knob: the keys' speeds times this (negative: backward; 0: stopped).
    pub rate: f64,
    /// Held still for now: paused on its own on the Play tab, or left out of a run of one track.
    /// Not saved (a run, not the model).
    pub paused: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Timeline {
    pub length: f64,
    pub looped: bool,
    pub tracks: Vec<Track>,
    /// The keys run the model (the Advanced tab); else each track runs steady at its own speed
    /// times its knob (the Play tab). Saved as `use=`.
    pub keyed: bool,
    /// Motors a controller in the model drives (plan `play-controls.md` §2): motor → its
    /// controller's setting, −1…1 (0 off). Their tracks are not played. Not saved here: the
    /// controllers' own `CONTROL` lines hold it ([`crate::controls`]).
    pub wired: BTreeMap<usize, f64>,
    /// Unconnected motors a controller drives ([`Mechanism::unconnected_motors`]) → its setting,
    /// −1…1. The others run whenever the timeline does, at their nominal speed.
    pub wired_free: BTreeMap<usize, f64>,
    /// The camera track: views at times on the timeline ([`crate::camera_path`]). Saved as a
    /// `CAMERA` line.
    pub camera: crate::camera_path::CameraPath,
}

impl Default for Timeline {
    fn default() -> Self {
        Self {
            length: DEFAULT_LENGTH,
            looped: true,
            tracks: Vec::new(),
            keyed: false,
            wired: BTreeMap::new(),
            wired_free: BTreeMap::new(),
            camera: Default::default(),
        }
    }
}

/// The value of `keys` at `t`: the last key at or before it, or on the way to the next key when
/// that one ramps.
pub fn value_at(keys: &[Key], t: f64) -> f64 {
    let i = keys.partition_point(|k| k.t <= t);
    let Some(prev) = i.checked_sub(1).map(|i| keys[i]) else { return keys.first().map_or(0.0, |k| k.v) };
    match keys.get(i) {
        Some(next) if next.ramp && next.t > prev.t => prev.v + (next.v - prev.v) * (t - prev.t) / (next.t - prev.t),
        _ => prev.v,
    }
}

impl Track {
    /// A track with one key at 0.
    pub fn new(target: Target, v: f64) -> Self {
        Self { target, on: true, keys: vec![Key { t: 0.0, v, ramp: false }], rate: 1.0, paused: false }
    }

    /// The keys' value at `t` (without the rate).
    pub fn value_at(&self, t: f64) -> f64 {
        value_at(&self.keys, t)
    }

    /// The speed the track drives at `t`: the keys' value times the rate, or 0 when paused.
    pub fn speed_at(&self, t: f64) -> f64 {
        if self.paused { 0.0 } else { self.value_at(t) * self.rate }
    }

    /// Its own speed, when the knobs run the model: a motor's rated speed, a part's
    /// [`PART_SPEED`].
    pub fn own_speed(&self) -> f64 {
        self.target.own_speed()
    }

    /// On, not paused and the knob off stop.
    pub fn running(&self) -> bool {
        self.on && !self.paused && self.rate != 0.0
    }

    /// Adds a key at `t` (snapped) holding the speed the track has there, so nothing changes until
    /// it is edited. Returns its index; an existing key at that time is returned instead.
    pub fn add_key(&mut self, t: f64, length: f64) -> usize {
        let t = snap(t).clamp(0.0, length);
        if let Some(i) = self.keys.iter().position(|k| (k.t - t).abs() < SNAP / 2.0) {
            return i;
        }
        let key = Key { t, v: self.value_at(t), ramp: false };
        let i = self.keys.partition_point(|k| k.t < t);
        self.keys.insert(i, key);
        i
    }

    /// Moves key `i` to `t` (snapped), between its neighbours; the first key stays at 0. Returns
    /// where it went.
    pub fn move_key(&mut self, i: usize, t: f64, length: f64) -> usize {
        if i == 0 || i >= self.keys.len() {
            return i;
        }
        let lo = self.keys[i - 1].t + SNAP;
        let hi = self.keys.get(i + 1).map_or(length, |k| k.t - SNAP);
        if lo <= hi {
            self.keys[i].t = snap(t).clamp(lo, hi);
        }
        i
    }

    /// Removes key `i` (not the first).
    pub fn remove_key(&mut self, i: usize) {
        if i > 0 && i < self.keys.len() {
            self.keys.remove(i);
        }
    }

    /// The track as it starts for a motor: on, at rated speed throughout.
    fn is_default_motor(&self) -> bool {
        self.on && self.keys.len() == 1 && self.keys[0].v == 1.0 && self.rate == 1.0
    }
}

/// `t` on the [`SNAP`] grid.
pub fn snap(t: f64) -> f64 {
    (t / SNAP).round() * SNAP
}

impl Timeline {
    /// A timeline with a track per motor of `mech`, at rated speed: the motors that turn
    /// something, then the ones with nothing in their output (their own output piece turns).
    pub fn for_mechanism(mech: &Mechanism) -> Self {
        let motors = (0..mech.motors.len()).map(Target::Motor);
        let free = (0..mech.unconnected_motors.len()).map(Target::FreeMotor);
        Self { tracks: motors.chain(free).map(|t| Track::new(t, 1.0)).collect(), ..Self::default() }
    }

    /// The speed track `tr` drives at `at` (a place on the timeline): its keys' there (with the
    /// timeline in use) or its own speed, times its knob; 0 when paused.
    pub fn speed_of(&self, tr: &Track, at: f64) -> f64 {
        match (tr.paused, self.keyed) {
            (true, _) => 0.0,
            (false, true) => tr.speed_at(at),
            (false, false) => tr.own_speed() * tr.rate,
        }
    }

    /// Whether a run stops at the end: the timeline is in use and does not loop.
    pub fn stops(&self) -> bool {
        self.keyed && !self.looped
    }

    /// Where `t` (seconds since the run began) is on the timeline.
    pub fn position(&self, t: f64) -> f64 {
        if self.length <= 0.0 {
            return 0.0;
        }
        if self.looped { t.rem_euclid(self.length) } else { t.min(self.length) }
    }

    /// The track that drives `body` (a part track on it, or the motor whose output it is).
    pub fn track_of(&self, mech: &Mechanism, body: BodyId) -> Option<usize> {
        self.tracks.iter().position(|tr| match tr.target {
            Target::Part { body: b, .. } | Target::Pump { body: b, .. } => b == body,
            Target::Motor(i) => mech.motors.get(i).is_some_and(|m| m.output == body),
            Target::FreeMotor(_) => false,
        })
    }

    /// Sets `mech`'s drivers (and with *Real motors*, the motors' commands) to the timeline's
    /// speeds at `t` (seconds since the run began). Drivers the timeline does not own are left.
    pub fn apply(&self, mech: &mut Mechanism, real: Option<&mut RealMotors>, t: f64) {
        self.apply_except(mech, real, t, &[]);
    }

    /// [`Timeline::apply`], leaving motors `owned` (a hub's) as they are.
    pub fn apply_except(&self, mech: &mut Mechanism, mut real: Option<&mut RealMotors>, t: f64, owned: &[usize]) {
        let at = self.position(t);
        let mut rebuild = false;
        for tr in &self.tracks {
            let v = self.speed_of(tr, at);
            match tr.target {
                // A motor a controller or a hub drives goes by its setting.
                Target::Motor(i) if self.wired.contains_key(&i) || owned.contains(&i) => {}
                Target::Motor(i) if i < mech.motors.len() => rebuild |= drive_motor(mech, real.as_deref_mut(), i, tr.on, v),
                // A motor with nothing in its output turns its own output piece, as its track
                // says (a controller's setting comes below).
                Target::FreeMotor(k) if !self.wired_free.contains_key(&k) => mech.run_free_motor(k, if tr.on { v } else { 0.0 }),
                Target::Part { body, .. } if (body as usize) < mech.bodies.len() => {
                    if !tr.on {
                        rebuild |= remove(mech, body);
                        continue;
                    }
                    let b = &mech.bodies[body as usize];
                    if b.coord.is_none() {
                        continue;
                    }
                    // Turning bodies are driven in rad/s, slides in LDU/s.
                    let speed = if b.axis.is_some() { v * TAU / 60.0 } else { v };
                    rebuild |= set(mech, kb_mech::Driver { body, speed, reference: None });
                }
                Target::Pump { pump, body, .. } if (body as usize) < mech.bodies.len() => {
                    if !tr.on || v == 0.0 {
                        rebuild |= remove(mech, body);
                        continue;
                    }
                    if let Some(d) = pump_driver(mech, pump, v.abs()) {
                        rebuild |= set(mech, d);
                    }
                }
                _ => {}
            }
        }
        for (&i, &v) in &self.wired {
            if i < mech.motors.len() && !owned.contains(&i) {
                rebuild |= drive_motor(mech, real.as_deref_mut(), i, v != 0.0, v);
            }
        }
        // Motors that turn nothing still turn their own output piece: as their controller says,
        // else as their track says (above); one without a track turns steadily.
        for k in 0..mech.unconnected_motors.len() {
            match self.wired_free.get(&k) {
                Some(&v) => mech.run_free_motor(k, v),
                None if !self.tracks.iter().any(|t| t.target == Target::FreeMotor(k)) => mech.run_free_motor(k, 1.0),
                None => {}
            }
        }
        if rebuild {
            mech.rebuild_islands();
        }
    }

    /// The lines for the main file (each the text after `0 !KINEBRICK `), naming parts by their
    /// ids; parts without one get a new id (returned as part line → id).
    pub fn lines(&self, mech: &Mechanism, refs: &PartRefs, inst_of: &[u32]) -> (Vec<String>, BTreeMap<Origin, String>) {
        let existing = ids(refs.scene);
        let by_origin: std::collections::HashMap<Origin, String> = existing.iter().map(|(k, v)| (*v, k.clone())).collect();
        let mut new_ids = BTreeMap::new();
        let mut next = 1;
        let mut name = |p: u32| -> String {
            let origin = refs.scene.instances[inst_of[p as usize] as usize].origin;
            if let Some(id) = by_origin.get(&origin).or(new_ids.get(&origin)) {
                return id.clone();
            }
            while existing.contains_key(&format!("p{next}")) {
                next += 1;
            }
            let id = format!("p{next}");
            next += 1;
            new_ids.insert(origin, id.clone());
            id
        };
        let mut out = Vec::new();
        for tr in &self.tracks {
            let who = match tr.target {
                Target::Motor(_) | Target::FreeMotor(_) if tr.is_default_motor() => continue,
                Target::Motor(i) => match mech.motors.get(i) {
                    Some(m) => format!("motor={}", name(m.part)),
                    None => continue,
                },
                Target::FreeMotor(k) => match mech.unconnected_motors.get(k) {
                    Some(m) => format!("motor={}", name(m.part)),
                    None => continue,
                },
                Target::Part { part, .. } => format!("part={}", name(part)),
                Target::Pump { part, .. } => format!("pump={}", name(part)),
            };
            let keys: Vec<String> =
                tr.keys.iter().map(|k| format!("{}:{}{}", fmt_num(k.t), fmt_num(k.v), if k.ramp { "r" } else { "" })).collect();
            let rate = if tr.rate == 1.0 { String::new() } else { format!(" rate={}", fmt_num(tr.rate)) };
            out.push(format!("TRACK {who}{}{rate} keys={}", if tr.on { "" } else { " off" }, keys.join(",")));
        }
        out.extend(self.camera.line());
        // Which runs the model is said whenever there is a line at all (track lines with no word
        // read as the timeline, from before the Play tab).
        if self.length != DEFAULT_LENGTH || !self.looped || self.keyed || !out.is_empty() {
            let using = if self.keyed { "timeline" } else { "knobs" };
            out.insert(0, format!("TIMELINE length={} loop={} use={using}", fmt_num(self.length), u8::from(self.looped)));
        }
        (out, new_ids)
    }
}

impl Timeline {
    /// The bodies the timeline's part tracks turn or slide (switched on).
    pub fn part_bodies(&self) -> Vec<BodyId> {
        self.tracks
            .iter()
            .filter(|t| t.on)
            .filter_map(|t| match t.target {
                Target::Part { body, .. } | Target::Pump { body, .. } => Some(body),
                Target::Motor(_) | Target::FreeMotor(_) => None,
            })
            .collect()
    }
}

/// Sets driver `d` (adding it if new). True when the set of drivers changed.
fn set(mech: &mut Mechanism, d: kb_mech::Driver) -> bool {
    match mech.drivers.iter_mut().find(|x| x.body == d.body) {
        Some(x) => {
            let changed = x.reference != d.reference;
            *x = d;
            changed
        }
        None => {
            mech.drivers.push(d);
            true
        }
    }
}

/// Runs motor `i` at `v` (−1…1 of its rated speed; `on` false: it floats): its driver, or with
/// *Real motors* its command. True if the drivers changed.
pub(crate) fn drive_motor(mech: &mut Mechanism, real: Option<&mut RealMotors>, i: usize, on: bool, v: f64) -> bool {
    if let Some(r) = real {
        if i < r.electrics.ports.len() {
            r.electrics.set(i, if on { Command::Run(v.clamp(-1.0, 1.0)) } else { Command::Float });
        }
        return false;
    }
    let out = mech.motors[i].output;
    if !on {
        return remove(mech, out);
    }
    let w = mech.motors[i].rpm * TAU / 60.0 * v;
    mech.motor_driver(i, w).is_some_and(|d| set(mech, d))
}

/// Removes the driver on `body`. True if there was one.
fn remove(mech: &mut Mechanism, body: BodyId) -> bool {
    let n = mech.drivers.len();
    mech.drivers.retain(|d| d.body != body);
    mech.drivers.len() != n
}

/// The pump graph part `part` is a piece of (its body or rod), as an index into the air's pumps.
pub fn pump_of(mech: &Mechanism, part: u32) -> Option<usize> {
    let net = mech.air.as_ref()?;
    // One of its pieces, or a part moving with one (its knob), not the frame it stands on.
    let moves_with = |b: BodyId| b != mech.ground && mech.bodies.get(b as usize).is_some_and(|x| x.parts.contains(&part));
    net.pumps
        .iter()
        .position(|p| mech.springs.get(p.spring).is_some_and(|s| s.anchors.contains(&part) || moves_with(s.a) || moves_with(s.b)))
}

/// What a track on body `body` drives: its pump run as a motor when it is a pump's, else the body
/// itself (`None`: it has no part).
pub fn target_for_body(mech: &Mechanism, body: BodyId) -> Option<Target> {
    let &part = mech.bodies.get(body as usize)?.parts.first()?;
    let pump = mech.bodies[body as usize].parts.iter().find_map(|&p| pump_target(mech, p).ok());
    Some(pump.unwrap_or(Target::Part { part, body }))
}

/// What works pump `pump` as a motor: a crank in its loop (a body turning on the frame, other than
/// the pump and what it pivots on), turned against the frame about its axle; else the pump's own
/// piston, when it slides free (a knob on no pin). `None` when nothing moves it.
pub fn pump_drive(mech: &Mechanism, pump: usize) -> Option<(BodyId, Option<(BodyId, glam::DVec3)>)> {
    let spring = mech.air.as_ref()?.pumps.get(pump)?.spring;
    let s = mech.springs.get(spring)?;
    // The pump's own bodies and what they hang from.
    let mut own = Vec::new();
    for mut b in [s.a, s.b] {
        own.push(b);
        while let Some(p) = mech.bodies[b as usize].parent {
            own.push(p);
            b = p;
        }
    }
    let island = |b: BodyId| mech.bodies[b as usize].coord.and_then(|k| mech.island_of.get(k).copied());
    let pumps = island(s.b).or_else(|| island(s.a))?;
    let g = mech.ground;
    // A crank on the frame closing the loop, or one the tree hangs from the frame.
    let closed = mech.closures.iter().find_map(|c| {
        let other = if c.a == g {
            c.b
        } else if c.b == g {
            c.a
        } else {
            return None;
        };
        (matches!(c.kind, kb_mech::ClosureKind::Revolute | kb_mech::ClosureKind::Cylindrical)
            && !own.contains(&other)
            && island(other) == Some(pumps))
        .then_some((other, Some((g, c.line.dir))))
    });
    let hung = || {
        (0..mech.bodies.len() as BodyId).find_map(|b| {
            let body = &mech.bodies[b as usize];
            (body.parent == Some(g) && body.axis.is_some() && !own.contains(&b) && island(b) == Some(pumps)).then_some((b, None))
        })
    };
    // Else its piston, sliding on its own.
    let piston = || {
        let b = &mech.bodies[s.b as usize];
        (b.axis.is_none() && b.coord.is_some()).then_some((s.b, None))
    };
    closed.or_else(hung).or_else(piston)
}

/// The body a pump track drives ([`pump_drive`]).
pub fn pump_body(mech: &Mechanism, pump: usize) -> Option<BodyId> {
    pump_drive(mech, pump).map(|d| d.0)
}

/// A pump track's target for graph part `part`, or why it can't have one.
pub fn pump_target(mech: &Mechanism, part: u32) -> Result<Target, &'static str> {
    let pump = pump_of(mech, part).ok_or("is not a fitted pump")?;
    let body = pump_body(mech, pump).ok_or("the pump's piston can't move: free its knob, or put it on a crank or a part that moves")?;
    let part = mech.springs[mech.air.as_ref().map_or(0, |n| n.pumps[pump].spring)].anchors.first().copied().unwrap_or(part);
    Ok(Target::Pump { part, pump, body })
}

/// The driver that works pump `pump` at `strokes` a minute, either way ([`pump_drive`]): a crank
/// goes round once a stroke, a piston in and out. It keeps the way it went until the pump nears an
/// end of its stroke, the air is at the pump's most while it pushes in, or it is blocked; then it
/// turns back. A crank that goes round within the stroke keeps going round.
fn pump_driver(mech: &Mechanism, pump: usize, strokes: f64) -> Option<kb_mech::Driver> {
    let (body, reference) = pump_drive(mech, pump)?;
    let b = mech.bodies.get(body as usize)?;
    let net = mech.air.as_ref()?;
    let p = net.pumps.get(pump)?;
    let kb_mech::air::Volume::Chamber { from, stroke, .. } = net.nodes.get(p.node)?.volume else { return None };
    let rate = match (reference, b.axis) {
        (Some(_), _) | (None, Some(_)) => strokes * TAU / 60.0,
        (None, None) => 2.0 * stroke * strokes / 60.0,
    };
    let was = mech.drivers.iter().find(|d| d.body == body).map(|d| d.speed).filter(|s| *s != 0.0);
    let mut way = was.map_or(1.0, f64::signum);
    if was.is_some() {
        // How the pump moves now: its length and how fast it grows.
        let (len, grows) = (mech.spring_length(p.spring), mech.spring_speed(p.spring));
        let next = len + grows * LOOK_AHEAD;
        let pushing_in = grows < 0.0;
        let full = p.limit.and_then(|l| mech.limits.get(l)).is_some_and(|l| l.lo.is_finite());
        let at_end = (next >= from + stroke - STROKE_END && grows > 0.0) || (next <= from + STROKE_END && pushing_in);
        let stuck = b.coord.and_then(|k| mech.island_of.get(k)).and_then(|&i| mech.islands.get(i)).is_some_and(|i| {
            !matches!(i.state, kb_mech::IslandState::Moving | kb_mech::IslandState::Idle) || i.loop_error > kb_mech::BINDING
        });
        if stuck || at_end || (full && pushing_in) {
            way = -way;
        }
    }
    Some(kb_mech::Driver { body, speed: way * rate, reference })
}

/// True for a `0 !KINEBRICK TIMELINE` or `TRACK` line.
pub fn is_timeline(line: &Line) -> bool {
    matches!(line, Line::Meta(Meta::Kinebrick(t)) if t.split_whitespace().next().is_some_and(|w| w.eq_ignore_ascii_case("TIMELINE") || w.eq_ignore_ascii_case("TRACK") || w.eq_ignore_ascii_case("CAMERA")))
}

/// The keys of a `keys=` value; `None` if one does not read or the first is not at 0.
fn parse_keys(text: &str) -> Option<Vec<Key>> {
    let mut keys = Vec::new();
    for k in text.split(',') {
        let (t, v) = k.split_once(':')?;
        let (v, ramp) = match v.strip_suffix(['r', 'R']) {
            Some(v) => (v, true),
            None => (v, false),
        };
        keys.push(Key { t: t.parse().ok()?, v: v.parse().ok()?, ramp });
    }
    keys.sort_by(|a, b| a.t.total_cmp(&b.t));
    (keys.first()?.t == 0.0 && keys.iter().all(|k| k.t.is_finite() && k.v.is_finite())).then_some(keys)
}

/// The model's timeline: a track per motor of `mech` (as the file sets it, else at rated speed)
/// and the part tracks the file names. Returns warnings for lines that do not apply.
pub fn read(scene: &Scene, refs: &PartRefs, cluster_of: &[BodyId], mech: &Mechanism) -> (Timeline, Vec<String>) {
    let mut tl = Timeline::for_mechanism(mech);
    let mut warnings = Vec::new();
    let Some(file) = scene.docs.first().and_then(|d| d.main()) else { return (tl, warnings) };
    let ids = ids(scene);
    let (mut lines, mut using) = (false, None);
    for e in &file.lines {
        let Line::Meta(Meta::Kinebrick(text)) = &e.line else { continue };
        let words: Vec<&str> = text.split_whitespace().collect();
        let arg = |k: &str| words.iter().find_map(|w| w.split_once('=').filter(|(a, _)| a.eq_ignore_ascii_case(k)).map(|(_, v)| v));
        match words.first().map(|w| w.to_ascii_uppercase()).as_deref() {
            Some("TIMELINE") => {
                lines = true;
                using = arg("use").map(|u| u.eq_ignore_ascii_case("timeline"));
                if let Some(l) = arg("length").and_then(|v| v.parse::<f64>().ok()).filter(|l| *l > 0.0) {
                    tl.length = l;
                }
                if let Some(l) = arg("loop") {
                    tl.looped = !matches!(l, "0" | "false");
                }
            }
            Some("TRACK") => {
                lines = true;
                let Some(keys) = arg("keys").and_then(parse_keys) else {
                    warnings.push(format!("TRACK needs keys=0:<speed>,…: `{text}`"));
                    continue;
                };
                let on = !words.iter().any(|w| w.eq_ignore_ascii_case("off"));
                let rate = arg("rate").and_then(|v| v.parse::<f64>().ok()).filter(|r| r.is_finite()).unwrap_or(1.0);
                let found = |id: &str| refs.part(&ids, id).ok();
                if let Some(id) = arg("motor") {
                    // A motor that turns something, or one with nothing in its output.
                    let part = found(id);
                    let target = part.and_then(|p| {
                        let driving = mech.motors.iter().position(|m| m.part == p).map(Target::Motor);
                        driving.or_else(|| mech.unconnected_motors.iter().position(|m| m.part == p).map(Target::FreeMotor))
                    });
                    match target.and_then(|t| tl.tracks.iter_mut().find(|tr| tr.target == t)) {
                        Some(tr) => (tr.on, tr.keys, tr.rate) = (on, keys, rate),
                        None => warnings.push(format!("TRACK: {id} is not a motor: `{text}`")),
                    }
                } else if let Some(id) = arg("part") {
                    let target = found(id).map(|p| (p, cluster_of[p as usize]));
                    match target.filter(|&(_, b)| b != mech.ground && mech.bodies[b as usize].coord.is_some()) {
                        Some((part, body)) => tl.tracks.push(Track { target: Target::Part { part, body }, on, keys, rate, paused: false }),
                        None => warnings.push(format!("TRACK: {id} names no part that turns or slides: `{text}`")),
                    }
                } else if let Some(id) = arg("pump") {
                    match found(id).ok_or("names no part").and_then(|p| pump_target(mech, p)) {
                        Ok(target) => tl.tracks.push(Track { target, on, keys, rate, paused: false }),
                        Err(why) => warnings.push(format!("TRACK: {id}: {why}: `{text}`")),
                    }
                } else {
                    warnings.push(format!("TRACK needs motor=, part= or pump=: `{text}`"));
                }
            }
            // The camera's views; not a sign the keys run the model (`lines` stays as it is).
            Some("CAMERA") => match crate::camera_path::CameraPath::parse(&words[1..]) {
                Some(path) => tl.camera = path,
                None => warnings.push(format!("CAMERA needs keys=<time>:<x;y;z;yaw;pitch;distance>,…: `{text}`")),
            },
            _ => {}
        }
    }
    tl.keyed = using.unwrap_or(lines);
    (tl, warnings)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn keys(k: &[(f64, f64, bool)]) -> Vec<Key> {
        k.iter().map(|&(t, v, ramp)| Key { t, v, ramp }).collect()
    }

    #[test]
    fn steps_hold_and_ramps_lead_into_their_key() {
        let k = keys(&[(0.0, 30.0, false), (1.5, 30.0, false), (2.5, 60.0, true), (6.0, 0.0, false)]);
        assert_eq!(value_at(&k, 0.0), 30.0);
        assert_eq!(value_at(&k, 1.0), 30.0);
        assert_eq!(value_at(&k, 2.0), 45.0);
        assert_eq!(value_at(&k, 2.5), 60.0);
        assert_eq!(value_at(&k, 5.99), 60.0);
        assert_eq!(value_at(&k, 6.0), 0.0);
        assert_eq!(value_at(&k, 9.0), 0.0);
    }

    #[test]
    fn a_new_key_holds_the_speed_the_line_has_there() {
        let mut tr = Track::new(Target::Motor(0), 0.0);
        tr.keys = keys(&[(0.0, 0.0, false), (2.0, 1.0, true)]);
        let i = tr.add_key(1.04, 10.0);
        assert_eq!(i, 1);
        assert!((tr.keys[1].t - 1.0).abs() < 1e-9);
        assert!((tr.keys[1].v - 0.5).abs() < 1e-9);
        // The ramp now runs from the new key.
        assert!((tr.value_at(1.5) - 0.75).abs() < 1e-9);
        // Moving stays between the neighbours; the first key does not move.
        tr.move_key(1, 5.0, 10.0);
        assert!((tr.keys[1].t - 1.9).abs() < 1e-9);
        tr.move_key(0, 3.0, 10.0);
        assert_eq!(tr.keys[0].t, 0.0);
        tr.remove_key(0);
        assert_eq!(tr.keys.len(), 3);
    }

    #[test]
    fn position_loops_or_stops_at_the_end() {
        let mut tl = Timeline::default();
        assert!((tl.position(12.5) - 2.5).abs() < 1e-9);
        tl.looped = false;
        assert_eq!(tl.position(12.5), 10.0);
    }

    #[test]
    fn the_knobs_run_steady_and_the_timeline_runs_the_keys() {
        let mut motor = Track::new(Target::Motor(0), 0.0);
        motor.keys.push(Key { t: 2.0, v: 0.5, ramp: false });
        motor.rate = -0.5;
        let part = Track::new(Target::Part { part: 3, body: 1 }, 60.0);
        let mut tl = Timeline { tracks: vec![motor, part], ..Timeline::default() };
        // The knobs: the motor at its rated speed, the part at 30, each times its knob.
        assert!(!tl.keyed);
        assert_eq!(tl.speed_of(&tl.tracks[0], 0.0), -0.5);
        assert_eq!(tl.speed_of(&tl.tracks[1], 5.0), PART_SPEED);
        // The timeline: the keys, times the knob.
        tl.keyed = true;
        assert_eq!(tl.speed_of(&tl.tracks[0], 0.0), 0.0);
        assert_eq!(tl.speed_of(&tl.tracks[0], 3.0), -0.25);
        assert_eq!(tl.speed_of(&tl.tracks[1], 5.0), 60.0);
        // A run stops at the end only with the timeline in use and not looping.
        tl.looped = false;
        assert!(tl.stops());
        tl.keyed = false;
        assert!(!tl.stops());
    }

    #[test]
    fn the_rate_scales_and_reverses_the_keys() {
        let mut tr = Track::new(Target::Motor(0), 1.0);
        tr.keys.push(Key { t: 2.0, v: 0.5, ramp: false });
        tr.rate = -2.0;
        assert_eq!(tr.speed_at(1.0), -2.0);
        assert_eq!(tr.speed_at(3.0), -1.0);
        assert!(!tr.is_default_motor());
        tr.rate = 0.0;
        assert_eq!(tr.speed_at(1.0), 0.0);
        // Paused holds it still and keeps the knob.
        tr.rate = 1.5;
        tr.paused = true;
        assert_eq!(tr.speed_at(1.0), 0.0);
        assert!(!tr.running());
        tr.paused = false;
        assert!(tr.running());
    }

    #[test]
    fn keys_read_back_as_written() {
        let k = parse_keys("0:1,4:-1r,3.5:1").unwrap();
        assert_eq!(k, keys(&[(0.0, 1.0, false), (3.5, 1.0, false), (4.0, -1.0, true)]));
        assert!(parse_keys("1:1").is_none());
        assert!(parse_keys("0:x").is_none());
    }
}

#[cfg(test)]
mod pump_trace {
    /// The first pump track's drive while the model runs: what it drives, the pump's length and the
    /// loop's error. `KB_MODEL=<file> [KB_FORCE=1] cargo test -p kb_sim --release pump_trace --
    /// --ignored --nocapture` (`KB_FORCE`: drive on through binding, as a scrub does).
    #[test]
    #[ignore = "needs the LDraw library and a model"]
    fn pump_trace() {
        let lib = crate::paths::open_library(None).unwrap();
        let path = std::env::var("KB_MODEL").unwrap();
        let args = crate::RunArgs { model: Some(path.into()), ..Default::default() };
        let (mut model, _) = crate::export::load_posed(&lib, &args).unwrap();
        let tl = model.timeline.clone();
        let m = model.mech.as_mut().unwrap();
        m.force = std::env::var("KB_FORCE").is_ok();
        let net = m.air.clone().unwrap();
        let p = &net.pumps[0];
        for i in 0..240 {
            let now = m.t;
            tl.apply(m, None, now);
            m.step(1.0 / 30.0);
            let body = tl.tracks[0].target.body().unwrap();
            let len = m.spring_length(p.spring);
            let k = m.bodies[body as usize].coord.unwrap();
            let j = m.spring_jacobian(p.spring, |c| c == k).first().map_or(0.0, |c| c.1);
            let d = m.drivers.iter().find(|d| d.body == body).map_or(0.0, |d| d.speed);
            let err: f64 = m.islands.iter().map(|i| i.loop_error).fold(0.0, f64::max);
            if i % 2 == 0 {
                println!(
                    "t={:.2} body={body} q={:.3} qd={:.2} drv={:.2} len={len:.1} j={:.1} err={:.3} st={:?}",
                    m.t, m.q[k], m.qd[k], d, j, err, m.islands[m.island_of[k]].state
                );
            }
        }
    }
}
