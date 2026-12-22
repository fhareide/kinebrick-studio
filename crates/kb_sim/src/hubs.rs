//! Programmable hubs in a running model (plan `docs/plans/programmable-hubs.md` §13, the devices
//! `hub-sensors.md`): each `0 !KINEBRICK PROGRAM` line puts a Pybricks program on a hub, which
//! runs on the real firmware ([`kb_hub`]) in step with the simulation, driving its motors from
//! what its sensors see.
//!
//! `0 !KINEBRICK PROGRAM h1 file=acc.py A=m1 B=s1`: hub part `h1` runs `acc.py` (beside the model
//! file) with motor `m1` on port A and sensor `s1` on port B. A line in a submodel runs once per
//! copy of it, each copy's hub with that copy's motor and sensor.
//!
//! - A motor on a hub's port is the hub's: the timeline leaves it alone. Its duty is its speed
//!   (as a share of its rated speed; with *Real motors*, the share of the supply's voltage), and
//!   the hub reads back how far its output has turned relative to its housing.
//! - A sensor (part data `device`) reads along its eye (part data `eye`): the first part its ray
//!   meets, other than its own vehicle's. The Colour and Distance Sensor's proximity is about a
//!   centimetre (25 LDU) a step of 0–10; the colour sensors read the colour of the part they see,
//!   brighter the nearer it is; the Distance Sensor reads millimetres; the Force Sensor how far a
//!   part pushes into its plunger. The WeDo Tilt Sensor reads its own tilt, and the hub's IMU how
//!   the hub moves and which way is up.
//! - What the program shows (the hub's light and light matrix, its speaker's tone, a device's
//!   lights, a Light's brightness) is kept for the hub's card.
//! - Going back in time (reset, a seek) starts the programs again from the beginning.

use crate::conn_view::ConnView;
use crate::overrides::{self, PartRefs};
use crate::real_motors::RealMotors;
use glam::{DAffine3, DMat3, DQuat, DVec3};
use kb_hub::{Device, Hub, HubIn, HubOut, PORTS, PortIn, PortOut};
use kb_ldraw::{Line, Meta};
use kb_mech::{BodyId, Mechanism};
use kb_mesh::Scene;
use kb_partdata::FeatureR;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

/// LDU a step of the sensor's proximity (about a centimetre).
const PROX_STEP: f64 = 25.0;
/// Millimetres an LDU.
const MM: f64 = 0.4;
/// Gravity (LDU/s², down: LDraw +Y).
const GRAVITY: f64 = 9806.65 / MM;
/// The Distance Sensor's reading with nothing in range (mm).
const NO_DISTANCE: u16 = 2000;
/// The Force Sensor's plunger: its full travel (LDU, about 8 mm) and the force there (mN).
const PLUNGER: f64 = 20.0;
const FULL_FORCE: f64 = 10_000.0;
/// Ambient light the sensors read (%), an estimate for a lit room.
const AMBIENT: u8 = 15;
/// Output lines kept for the app.
const KEEP_LINES: usize = 500;

/// A `PROGRAM` line.
#[derive(Debug, Clone, PartialEq)]
pub struct ProgramLine {
    pub hub: String,
    pub file: String,
    /// Each port's part id (A–F).
    pub ports: [Option<String>; PORTS],
    /// The Power Functions motors a Colour and Distance Sensor drives over infrared (`PFMotor`):
    /// each channel's red then blue output's part id (`PF1R=m3`), [`pf_key`] order.
    pub pf: [Option<String>; PF],
}

/// Power Functions outputs a hub's Colour and Distance Sensor drives: 4 channels, red and blue.
pub const PF: usize = 8;

/// Power Functions output `i`'s key on a `PROGRAM` line: `PF1R`, `PF1B`, … `PF4B`.
pub fn pf_key(i: usize) -> String {
    format!("PF{}{}", i / 2 + 1, if i.is_multiple_of(2) { 'R' } else { 'B' })
}

/// Power Functions output `i` as a program names it: `channel 1, red`.
pub fn pf_name(i: usize) -> String {
    format!("channel {}, {}", i / 2 + 1, if i.is_multiple_of(2) { "red" } else { "blue" })
}

impl ProgramLine {
    /// Reads the text after `!KINEBRICK` (`PROGRAM h1 file=acc.py A=m1`), or `None` if it is not a
    /// PROGRAM line.
    pub fn parse(text: &str) -> Option<Self> {
        let mut words = text.split_whitespace();
        if !words.next()?.eq_ignore_ascii_case("PROGRAM") {
            return None;
        }
        let mut line = ProgramLine { hub: String::new(), file: String::new(), ports: Default::default(), pf: Default::default() };
        for w in words {
            match w.split_once('=') {
                Some(("file", v)) => line.file = v.trim_matches('"').to_string(),
                Some((p, v)) if p.len() == 1 => {
                    let i = (p.as_bytes()[0].to_ascii_uppercase()).wrapping_sub(b'A') as usize;
                    if i < PORTS {
                        line.ports[i] = Some(v.to_string());
                    }
                }
                Some((p, v)) if let Some(i) = (0..PF).find(|&i| p.eq_ignore_ascii_case(&pf_key(i))) => line.pf[i] = Some(v.to_string()),
                Some(_) => {}
                None => line.hub = w.to_string(),
            }
        }
        (!line.hub.is_empty() && !line.file.is_empty()).then_some(line)
    }

    /// The line as the model file has it (`0 !KINEBRICK PROGRAM h1 file=acc.py A=m1`).
    pub fn to_line(&self) -> String {
        let mut s = format!("0 !KINEBRICK PROGRAM {} file={}", self.hub, self.file);
        for (i, id) in self.ports.iter().enumerate() {
            if let Some(id) = id {
                s.push_str(&format!(" {}={id}", (b'A' + i as u8) as char));
            }
        }
        for (i, id) in self.pf.iter().enumerate() {
            if let Some(id) = id {
                s.push_str(&format!(" {}={id}", pf_key(i)));
            }
        }
        s
    }
}

/// A program's error: the compiler's (a syntax error) or the one it stopped on while it ran,
/// with the line it points at.
#[derive(Debug, Clone, PartialEq)]
pub struct ProgramError {
    /// The line (1 = the first) in `file`, when the error names one.
    pub line: Option<u32>,
    /// The file that line is in (the program, or a module it imports).
    pub file: Option<String>,
    /// What went wrong (`NameError: name 'x' isn't defined`).
    pub message: String,
}

/// Starts a hub on its program. A program the setup names but nobody wrote yet says how to make
/// one, not the file system's "no such file".
fn start(setup: &Setup) -> Result<Hub, String> {
    if !setup.program.is_file() {
        return Err(missing_program(&setup.program));
    }
    Hub::start(&setup.program, &setup.devices)
}

fn missing_program(path: &Path) -> String {
    let file = path.file_name().map_or_else(|| path.display().to_string(), |f| f.to_string_lossy().into_owned());
    format!("{file} doesn't exist yet: Edit program › Start from a template")
}

/// Reads a MicroPython traceback (or any other message) as an error: the last
/// `File "x.py", line N` says where, the last other line what.
pub fn parse_error(text: &str) -> ProgramError {
    let mut at = None;
    let mut message = String::new();
    for line in text.lines() {
        let t = line.trim();
        if let Some(rest) = t.strip_prefix("File \"")
            && let Some((file, rest)) = rest.split_once('"')
        {
            let n = rest
                .trim_start_matches(',')
                .trim()
                .strip_prefix("line ")
                .map(|r| r.split(|c: char| !c.is_ascii_digit()).next().unwrap_or(""));
            if let Some(n) = n.and_then(|n| n.parse().ok()) {
                at = Some((file.to_string(), n));
            }
        } else if !t.is_empty() && !t.starts_with("Traceback") {
            message = t.to_string();
        }
    }
    ProgramError { line: at.as_ref().map(|a| a.1), file: at.map(|a| a.0), message }
}

/// The kind of hub a part is, which says how many ports it has and what it has built in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HubKind {
    /// The Powered Up hub (88009), `CityHub`.
    City,
    /// The Technic hub (Control+, 88012), `TechnicHub`.
    Technic,
    /// The Boost Move hub (88006), `MoveHub`: two motors built in on ports A and B.
    Move,
    /// The SPIKE Prime hub (45601) and the Robot Inventor hub (51515), `PrimeHub`.
    Prime,
    /// The SPIKE Essential hub, `EssentialHub`.
    Essential,
}

impl HubKind {
    /// The kind of the hub part `name` (its file, `28738.dat`), if it is one.
    pub fn of_part(name: &str) -> Option<Self> {
        let stem = name.rsplit(['/', '\\']).next().unwrap_or(name).trim_end_matches(".dat").to_ascii_lowercase();
        let base: String = stem.chars().take_while(char::is_ascii_digit).collect();
        Some(match base.as_str() {
            "28738" | "19066" => HubKind::City,
            "22127" | "25561" => HubKind::Technic,
            "26910" | "27191" => HubKind::Move,
            "45601" | "67718" => HubKind::Prime,
            "67351" => HubKind::Essential,
            _ => return None,
        })
    }

    /// How many ports it has (A on).
    pub fn ports(self) -> usize {
        match self {
            HubKind::City | HubKind::Essential => 2,
            HubKind::Technic | HubKind::Move => 4,
            HubKind::Prime => 6,
        }
    }

    /// Its class in `pybricks.hubs`.
    pub fn class(self) -> &'static str {
        match self {
            HubKind::City => "CityHub",
            HubKind::Technic => "TechnicHub",
            HubKind::Move => "MoveHub",
            HubKind::Prime => "PrimeHub",
            HubKind::Essential => "EssentialHub",
        }
    }

    /// It knows which way is up and how it moves (`hub.imu`).
    pub fn has_imu(self) -> bool {
        self != HubKind::City
    }

    /// It has the 5×5 light matrix and the speaker.
    pub fn has_matrix(self) -> bool {
        self == HubKind::Prime
    }
}

/// What a device on a port senses or shows, by its LEGO type id.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sense {
    /// The Colour and Distance Sensor (88007): proximity, colour, reflection.
    Cds,
    /// The SPIKE Colour Sensor: colour, reflection, ambient light.
    Colour,
    /// The SPIKE Distance Sensor: millimetres.
    Distance,
    /// The SPIKE Force Sensor: how hard its plunger is pushed.
    Force,
    /// The WeDo 2.0 Tilt Sensor: its own tilt.
    Tilt,
    /// The WeDo 2.0 Motion Sensor: distance and reflection.
    Motion,
    /// Powered Up Lights: a brightness.
    Light,
    /// The SPIKE 3×3 Colour Light Matrix: nine colours.
    Matrix,
}

impl Sense {
    /// The device a LEGO type id is, if a hub port can have it.
    pub fn of(id: u8) -> Option<Self> {
        Some(match id {
            kb_hub::COLOR_DISTANCE_SENSOR => Sense::Cds,
            kb_hub::COLOR_SENSOR => Sense::Colour,
            kb_hub::DISTANCE_SENSOR => Sense::Distance,
            kb_hub::FORCE_SENSOR => Sense::Force,
            kb_hub::WEDO_TILT_SENSOR => Sense::Tilt,
            kb_hub::WEDO_MOTION_SENSOR => Sense::Motion,
            kb_hub::LIGHT => Sense::Light,
            kb_hub::COLOR_LIGHT_MATRIX => Sense::Matrix,
            _ => return None,
        })
    }

    /// What it is, for the hub's card and messages.
    pub fn name(self) -> &'static str {
        match self {
            Sense::Cds => "colour and distance sensor",
            Sense::Colour => "colour sensor",
            Sense::Distance => "distance sensor",
            Sense::Force => "force sensor",
            Sense::Tilt => "tilt sensor",
            Sense::Motion => "motion sensor",
            Sense::Light => "light",
            Sense::Matrix => "colour light matrix",
        }
    }

    /// Its class in `pybricks.pupdevices`.
    pub fn class(self) -> &'static str {
        match self {
            Sense::Cds => "ColorDistanceSensor",
            Sense::Colour => "ColorSensor",
            Sense::Distance => "UltrasonicSensor",
            Sense::Force => "ForceSensor",
            Sense::Tilt => "TiltSensor",
            Sense::Motion => "InfraredSensor",
            Sense::Light => "Light",
            Sense::Matrix => "ColorLightMatrix",
        }
    }
}

/// What a hub port is wired to in the mechanism.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Port {
    None,
    /// Motor `i` of the mechanism.
    Motor(usize),
    /// A device: what it is, its body, its eye where built (model space: where it looks from,
    /// which way, how far it sees, LDU) and its part's turn where built.
    Device {
        sense: Sense,
        /// Its graph part, which its eye looks out of.
        part: u32,
        body: BodyId,
        eye: Option<Eye>,
        built: DMat3,
    },
}

/// One hub to run: its name for messages, its program and its ports.
#[derive(Debug, Clone)]
struct Setup {
    name: String,
    /// The hub's part id.
    hub: String,
    kind: Option<HubKind>,
    /// The hub part's body, and where its middle is and how it is turned where built.
    body: BodyId,
    centre: DVec3,
    built: DMat3,
    program: PathBuf,
    devices: [Device; PORTS],
    ports: [Port; PORTS],
    /// The mechanism's motor on each Power Functions output ([`ProgramLine::pf`]).
    pf: [Option<usize>; PF],
}

/// A hub running, with what it knows of its motors and how it moves.
#[derive(Debug)]
struct Running {
    hub: Hub,
    /// The model time the program started at.
    t0: f64,
    /// Each port's motor: angle turned (deg) and speed (deg/s), and its output's rotation
    /// relative to its housing at the last step.
    angle: [f64; PORTS],
    speed: [f64; PORTS],
    last: [Option<f64>; PORTS],
    /// The hub's middle and turn at the last step, its velocity (LDU/s), and what its IMU reads.
    was: Option<(DVec3, DMat3)>,
    velocity: Option<DVec3>,
    accel: DVec3,
    gyro: DVec3,
}

/// What a hub shows, as its program last set it: its ports' outputs (a motor's duty, a device's
/// lights) and its own.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Shown {
    pub ports: [PortOut; PORTS],
    pub hub: HubOut,
    /// What its IMU reads: acceleration (mm/s²) and turn rate (deg/s), in the hub's frame.
    pub accel: [f32; 3],
    pub gyro: [f32; 3],
}

#[derive(Debug, Default)]
struct Inner {
    setups: Vec<Setup>,
    running: Vec<Option<Running>>,
    /// Hubs that could not start (not tried again until the programs restart), and why.
    failed: Vec<Option<String>>,
    /// Each hub's last lines of output.
    recent: Vec<Vec<String>>,
    /// Each hub's error (it could not start, or stopped on one), and a traceback being read.
    errors: Vec<Option<ProgramError>>,
    trace: Vec<Option<Vec<String>>>,
    /// Each hub's buttons held down (Pybricks' button flags), and what it shows.
    buttons: Vec<u8>,
    shown: Vec<Shown>,
    /// The Remote's buttons held down, and whether the model has a Remote.
    remote_buttons: u8,
    remote: bool,
    /// Each graph part's colour, for the colour sensors.
    colours: Arc<Vec<[u8; 3]>>,
    /// What the sensors' eyes look through: every part of the model ([`Hubs::set_sight`]).
    sight: Option<crate::interference::Interference>,
    /// The model time of the last step.
    t: f64,
    /// Output and problems, a line each, for the app to show.
    lines: Vec<String>,
}

/// The model's hubs. Copies share them (the worker's run and the app's copy of it).
#[derive(Debug, Clone, Default)]
pub struct Hubs(Arc<Mutex<Inner>>);

/// Lines of a hub's output kept for its card and the Program pane.
const RECENT: usize = 200;

/// What a hub is doing, for the app.
#[derive(Debug, Clone, PartialEq)]
pub struct HubInfo {
    /// Its part id (and which copy).
    pub name: String,
    /// Its part id.
    pub hub: String,
    /// What kind of hub it is, if the app knows its part.
    pub kind: Option<HubKind>,
    /// The program's file name, and where it is.
    pub program: String,
    pub path: PathBuf,
    /// Each port in use: its letter and what is on it.
    pub ports: Vec<(char, &'static str)>,
    /// The devices that show something: their port and what they are.
    pub shows: Vec<(usize, Sense)>,
    /// Running (and how long, s), waiting to start, ended, or why it could not start.
    pub state: HubState,
    /// Its last lines of output.
    pub recent: Vec<String>,
    /// Why it could not start, or what it stopped on.
    pub error: Option<ProgramError>,
    /// What it shows, and its buttons held down.
    pub shown: Shown,
    pub buttons: u8,
}

#[derive(Debug, Clone, PartialEq)]
pub enum HubState {
    Waiting,
    Running(f64),
    Ended,
    Failed(String),
}

/// Pybricks' button flags as the link carries them (pbio's `pbio_button_flags_t`, but its
/// `RIGHT_UP`, 1 << 9, in bit 0, which no button uses): the hub's left, centre and right buttons
/// (`Button.LEFT`, …), and the Remote's (`Button.LEFT_PLUS`, …). The hub's `LEFT_UP` stops the
/// program, as its stop button.
pub mod button {
    pub const LEFT: u8 = 1 << 4;
    pub const CENTER: u8 = 1 << 5;
    pub const RIGHT: u8 = 1 << 6;
    /// The Remote: each side's minus, red and plus, and its green centre.
    pub const LEFT_MINUS: u8 = 1 << 1;
    pub const LEFT_RED: u8 = LEFT;
    pub const LEFT_PLUS: u8 = 1 << 7;
    pub const RIGHT_MINUS: u8 = 1 << 3;
    pub const RIGHT_RED: u8 = RIGHT;
    pub const RIGHT_PLUS: u8 = 1 << 0;
    pub const GREEN: u8 = CENTER;
}

/// The LEGO type id a motor catalogue entry runs as on a hub: Pybricks drives the ones with an
/// encoder with `Motor`, the others with `DCMotor`.
pub fn type_id(model: &str) -> u8 {
    match model {
        "boost_ext" => kb_hub::INTERACTIVE_MOTOR,
        "boost_int" => kb_hub::MOVE_HUB_MOTOR,
        "pup_l" => 46,
        "pup_xl" => 47,
        "spike_m" => 48,
        "spike_l" => 49,
        "spike_s" => kb_hub::SMALL_ANGULAR_MOTOR,
        "pup_train" => 2,
        // The Powered Up medium motor and everything else: a plain DC motor (no encoder).
        _ => 1,
    }
}

/// A sensor's eye in model space: where it looks from, which way (unit) and how far (LDU).
pub type Eye = (DVec3, DVec3, f64);

/// The device graph part `part` is to a hub (part data `device`), with its eye, if it has one.
pub fn device_of(conn: &ConnView, part: u32) -> Option<(u8, Option<Eye>)> {
    let inst = conn.parts.get(part as usize)?;
    inst.data.features.iter().find_map(|f| match f {
        FeatureR::Electric { device: Some(id), eye, .. } => Some((
            *id,
            eye.map(|(at, dir, range)| (inst.xform.transform_point3(at), inst.xform.transform_vector3(dir).normalize_or_zero(), range)),
        )),
        // A part with an eye and no device id: a Colour and Distance Sensor.
        FeatureR::Electric { device: None, eye: Some((at, dir, range)), .. } => Some((
            kb_hub::COLOR_DISTANCE_SENSOR,
            Some((inst.xform.transform_point3(*at), inst.xform.transform_vector3(*dir).normalize_or_zero(), *range)),
        )),
        _ => None,
    })
}

/// The model's `PROGRAM` lines.
pub fn lines(scene: &Scene) -> Vec<ProgramLine> {
    let mut out = Vec::new();
    for doc in &scene.docs {
        for file in &doc.files {
            for e in &file.lines {
                if let Line::Meta(Meta::Kinebrick(text)) = &e.line
                    && let Some(l) = ProgramLine::parse(text)
                {
                    out.push(l);
                }
            }
        }
    }
    out
}

/// The file name of the part scene instance `i` is.
fn part_name(scene: &Scene, i: usize) -> Option<&str> {
    match &scene.instances.get(i)?.mesh {
        kb_mesh::MeshKey::Library(name) => Some(name.as_str()),
        _ => None,
    }
}

/// Whether the model has a Powered Up Remote (28739, or its body).
fn has_remote(scene: &Scene) -> bool {
    (0..scene.instances.len()).filter_map(|i| part_name(scene, i)).any(|n| {
        let n = n.rsplit(['/', '\\']).next().unwrap_or(n).to_ascii_lowercase();
        n.starts_with("28739") || n.starts_with("35533")
    })
}

impl Hubs {
    /// The hubs `scene`'s `PROGRAM` lines set up (programs beside `model_file`), and the problems
    /// found (parts that are not there, ports with nothing a hub can use, ports the hub doesn't
    /// have). `None` without any. `colours`: the library's, for the colour sensors.
    pub fn new(
        scene: &Scene,
        conn: &ConnView,
        mech: &Mechanism,
        model_file: &Path,
        colours: &kb_ldraw::ColourTable,
    ) -> Option<(Self, Vec<String>)> {
        let programs = lines(scene);
        if programs.is_empty() {
            return None;
        }
        let ids = overrides::ids(scene);
        let refs = PartRefs { scene, part_of: &conn.part_of, parts: &conn.parts };
        let dir = model_file.parent().unwrap_or(Path::new("."));
        let mut setups = Vec::new();
        let mut warnings = Vec::new();
        for l in &programs {
            let hubs = match refs.placed(&ids, &l.hub) {
                Ok(h) => h,
                Err(e) => {
                    warnings.push(format!("PROGRAM: {e}"));
                    continue;
                }
            };
            let n = hubs.len();
            for (k, (hub_part, chain)) in hubs.iter().enumerate() {
                let name = if n > 1 { format!("{} ({} of {n})", l.hub, k + 1) } else { l.hub.clone() };
                let inst = conn.inst_of.get(*hub_part as usize).map(|&i| i as usize);
                let kind = inst.and_then(|i| part_name(scene, i)).and_then(HubKind::of_part);
                let xf = conn.parts.get(*hub_part as usize).map_or(DAffine3::IDENTITY, |p| p.xform);
                let mid = conn.parts.get(*hub_part as usize).and_then(|p| p.bounds).map_or(DVec3::ZERO, |(lo, hi)| (lo + hi) * 0.5);
                let mut setup = Setup {
                    name: name.clone(),
                    hub: l.hub.clone(),
                    kind,
                    body: conn.graph.cluster_of.get(*hub_part as usize).copied().unwrap_or(0),
                    centre: xf.transform_point3(mid),
                    built: xf.matrix3,
                    program: dir.join(&l.file),
                    devices: [Device::None; PORTS],
                    ports: [Port::None; PORTS],
                    pf: [None; PF],
                };
                for (i, id) in l.ports.iter().enumerate() {
                    let Some(id) = id else { continue };
                    let letter = (b'A' + i as u8) as char;
                    if let Some(kind) = kind
                        && i >= kind.ports()
                    {
                        let last = (b'A' + kind.ports() as u8 - 1) as char;
                        warnings.push(format!("PROGRAM {name}: port {letter}: a {} has ports A to {last} only", kind.class()));
                        continue;
                    }
                    // The copy in this hub's copy of the submodel (else the only one).
                    let copies = refs.placed(&ids, id).unwrap_or_default();
                    let part = copies.iter().find(|c| c.1 == *chain).or(if copies.len() == 1 { copies.first() } else { None }).map(|c| c.0);
                    let Some(part) = part else {
                        warnings.push(format!("PROGRAM {name}: port {letter}: no part {id} beside the hub"));
                        continue;
                    };
                    if let Some(m) = mech.motors.iter().position(|m| m.part == part) {
                        setup.devices[i] = Device::Motor(type_id(&mech.motors[m].model));
                        setup.ports[i] = Port::Motor(m);
                    } else if let Some((dev, eye)) = device_of(conn, part)
                        && let Some(sense) = Sense::of(dev)
                    {
                        setup.devices[i] = Device::Sensor(dev);
                        let built = conn.parts[part as usize].xform.matrix3;
                        setup.ports[i] = Port::Device { sense, part, body: conn.graph.cluster_of[part as usize], eye, built };
                    } else {
                        warnings.push(format!("PROGRAM {name}: port {letter}: {id} is not a motor or a device a hub can use"));
                    }
                }
                // Power Functions motors, for a Colour and Distance Sensor's infrared.
                let has_ir = setup.ports.iter().any(|p| matches!(p, Port::Device { sense: Sense::Cds, .. }));
                for (i, id) in l.pf.iter().enumerate() {
                    let Some(id) = id else { continue };
                    let what = pf_key(i);
                    if !has_ir {
                        warnings.push(format!("PROGRAM {name}: {what}: no Colour and Distance Sensor on the hub to send it infrared"));
                        continue;
                    }
                    let copies = refs.placed(&ids, id).unwrap_or_default();
                    let part = copies.iter().find(|c| c.1 == *chain).or(if copies.len() == 1 { copies.first() } else { None }).map(|c| c.0);
                    match part.and_then(|part| mech.motors.iter().position(|m| m.part == part)) {
                        Some(m) if setup.ports.iter().any(|p| matches!(p, Port::Motor(x) if *x == m)) => {
                            warnings.push(format!("PROGRAM {name}: {what}: {id} is on a port of the hub already"));
                        }
                        Some(m) => setup.pf[i] = Some(m),
                        None if part.is_none() => warnings.push(format!("PROGRAM {name}: {what}: no part {id} beside the hub")),
                        None => warnings.push(format!("PROGRAM {name}: {what}: {id} is not a motor")),
                    }
                }
                setups.push(setup);
            }
        }
        // Each graph part's colour (grey where the library has none).
        let part_colours = (0..conn.parts.len())
            .map(|p| {
                let code = conn.inst_of.get(p).and_then(|&i| scene.instances.get(i as usize)).map(|i| i.color);
                code.and_then(|c| colours.rgba(c)).map_or([128, 128, 128], |[r, g, b, _]| [r, g, b])
            })
            .collect();
        let n = setups.len();
        let inner = Inner {
            setups,
            running: (0..n).map(|_| None).collect(),
            failed: vec![None; n],
            recent: vec![Vec::new(); n],
            errors: vec![None; n],
            trace: vec![None; n],
            buttons: vec![0; n],
            shown: vec![Shown::default(); n],
            remote: has_remote(scene),
            colours: Arc::new(part_colours),
            ..Default::default()
        };
        Some((Self(Arc::new(Mutex::new(inner))), warnings))
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, Inner> {
        self.0.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// The mechanism's motors the hubs drive (the timeline leaves them).
    pub fn motors(&self) -> Vec<usize> {
        let inner = self.lock();
        inner
            .setups
            .iter()
            .flat_map(|s| {
                s.ports.iter().filter_map(|p| if let Port::Motor(m) = p { Some(*m) } else { None }).chain(s.pf.iter().flatten().copied())
            })
            .collect()
    }

    /// Hub `k`'s buttons held down now (Pybricks' flags, [`button`]).
    pub fn set_buttons(&self, k: usize, pressed: u8) {
        if let Some(b) = self.lock().buttons.get_mut(k) {
            *b = pressed;
        }
    }

    /// The Remote's buttons held down now ([`button`]).
    pub fn set_remote(&self, pressed: u8) {
        self.lock().remote_buttons = pressed;
    }

    /// Whether a sensor has an eye and nothing to look through yet ([`Hubs::set_sight`]).
    pub fn needs_sight(&self) -> bool {
        let inner = self.lock();
        inner.sight.is_none() && inner.setups.iter().flat_map(|s| s.ports.iter()).any(|p| matches!(p, Port::Device { eye: Some(_), .. }))
    }

    /// The collision world of every part, for the sensors' eyes.
    pub fn set_sight(&self, world: crate::interference::Interference) {
        self.lock().sight = Some(world);
    }

    /// Whether the model has a Remote for the programs to find.
    pub fn has_remote(&self) -> bool {
        self.lock().remote
    }

    /// Starts every program again from the beginning on the next step (its file was saved).
    pub fn restart(&self) {
        let mut inner = self.lock();
        inner.running.iter_mut().for_each(|r| *r = None);
        inner.failed.iter_mut().for_each(|f| *f = None);
        inner.recent.iter_mut().for_each(Vec::clear);
        inner.errors.iter_mut().for_each(|e| *e = None);
        inner.trace.iter_mut().for_each(|t| *t = None);
        inner.shown.iter_mut().for_each(|s| *s = Shown::default());
    }

    /// The programs' output and the hubs' problems since the last call, a line each.
    pub fn take_lines(&self) -> Vec<String> {
        std::mem::take(&mut self.lock().lines)
    }

    /// Each hub, for its card.
    pub fn info(&self) -> Vec<HubInfo> {
        let inner = self.lock();
        inner
            .setups
            .iter()
            .enumerate()
            .map(|(k, s)| {
                let state = match (&inner.running[k], &inner.failed[k]) {
                    (_, Some(e)) => HubState::Failed(e.clone()),
                    (Some(r), _) if r.hub.ended => HubState::Ended,
                    (Some(r), _) => HubState::Running(f64::from(r.hub.now_ms) / 1000.0),
                    (None, _) => HubState::Waiting,
                };
                let ports = s
                    .ports
                    .iter()
                    .enumerate()
                    .filter_map(|(i, p)| {
                        let what = match p {
                            Port::None => return None,
                            Port::Motor(_) => "motor",
                            Port::Device { sense, .. } => sense.name(),
                        };
                        Some(((b'A' + i as u8) as char, what))
                    })
                    .collect();
                let shows = s
                    .ports
                    .iter()
                    .enumerate()
                    .filter_map(|(i, p)| match p {
                        Port::Device { sense, .. } if matches!(sense, Sense::Light | Sense::Matrix | Sense::Distance | Sense::Colour) => {
                            Some((i, *sense))
                        }
                        _ => None,
                    })
                    .collect();
                HubInfo {
                    name: s.name.clone(),
                    hub: s.hub.clone(),
                    kind: s.kind,
                    program: s.program.file_name().map_or(String::new(), |f| f.to_string_lossy().into_owned()),
                    path: s.program.clone(),
                    ports,
                    shows,
                    state,
                    recent: inner.recent[k].clone(),
                    error: inner.errors[k].clone(),
                    shown: inner.shown[k],
                    buttons: inner.buttons[k],
                }
            })
            .collect()
    }

    /// Before a step of `dt` from `mech.t`: each hub reads its sensors and motors and runs to the
    /// step's end, and its motors are set as it says. (Back in time: the programs start again.)
    pub fn before_step(&self, mech: &mut Mechanism, mut real: Option<&mut RealMotors>, dt: f64) {
        let mut inner = self.lock();
        let inner = &mut *inner;
        // Back in time, or a jump ahead (a seek): the programs start again.
        if mech.t < inner.t - 1e-9 || mech.t > inner.t + 0.1 {
            inner.running.iter_mut().for_each(|r| *r = None);
            inner.failed.iter_mut().for_each(|f| *f = None);
            inner.recent.iter_mut().for_each(Vec::clear);
            inner.errors.iter_mut().for_each(|e| *e = None);
            inner.trace.iter_mut().for_each(|t| *t = None);
            inner.shown.iter_mut().for_each(|s| *s = Shown::default());
        }
        inner.t = mech.t;
        // Every hub starts on the step, then each is waited for (they run at once).
        for (k, setup) in inner.setups.iter().enumerate() {
            if inner.running[k].is_none() && inner.failed[k].is_none() {
                match start(setup) {
                    Ok(hub) => {
                        inner.running[k] = Some(Running {
                            hub,
                            t0: mech.t,
                            angle: [0.0; PORTS],
                            speed: [0.0; PORTS],
                            last: [None; PORTS],
                            was: None,
                            velocity: None,
                            accel: DVec3::ZERO,
                            gyro: DVec3::ZERO,
                        })
                    }
                    Err(e) => {
                        inner.lines.push(format!("{}: {e}", setup.name));
                        inner.errors[k] = Some(parse_error(&e));
                        inner.failed[k] = Some(e);
                    }
                }
            }
            let Some(run) = &mut inner.running[k] else { continue };
            let mut ins = [PortIn::default(); PORTS];
            for (i, port) in setup.ports.iter().enumerate() {
                match *port {
                    Port::Motor(_) => {
                        ins[i].angle_deg = run.angle[i];
                        ins[i].speed_dps = run.speed[i];
                    }
                    Port::Device { sense, part, body, eye, built } => {
                        ins[i] =
                            sense_now(Sight { mech, world: inner.sight.as_ref(), colours: &inner.colours }, sense, part, body, eye, built)
                    }
                    Port::None => {}
                }
            }
            let (accel, gyro) = imu_reading(mech, setup, run);
            let hub_in = HubIn { buttons: inner.buttons[k], accel, gyro, remote_buttons: inner.remote_buttons, remote_on: inner.remote };
            inner.shown[k].accel = accel;
            inner.shown[k].gyro = gyro;
            let until = ((mech.t + dt - run.t0) * 1000.0).round().max(0.0) as u32;
            run.hub.send(until, &hub_in, &ins);
        }
        let mut rebuild = false;
        for (k, setup) in inner.setups.iter().enumerate() {
            let Some(run) = &mut inner.running[k] else { continue };
            let was_running = !run.hub.ended;
            let out = run.hub.receive();
            inner.shown[k].ports = out;
            inner.shown[k].hub = run.hub.out;
            let mut said = run.hub.take_output();
            if was_running && run.hub.ended {
                said.push("(the program ended)".into());
            }
            for line in said {
                // A traceback: its lines up to the error's own (not indented) say what and where.
                let trace = &mut inner.trace[k];
                if line.starts_with("Traceback") {
                    *trace = Some(vec![line.clone()]);
                } else if let Some(t) = trace {
                    t.push(line.clone());
                    if !line.starts_with(' ') {
                        inner.errors[k] = Some(parse_error(&t.join("\n")));
                        *trace = None;
                    }
                }
                inner.lines.push(format!("{}: {line}", setup.name));
                let recent = &mut inner.recent[k];
                if recent.len() >= RECENT {
                    recent.remove(0);
                }
                recent.push(line);
            }
            for (i, port) in setup.ports.iter().enumerate() {
                if let Port::Motor(m) = *port {
                    let o = out[i];
                    rebuild |= crate::timeline::drive_motor(mech, real.as_deref_mut(), m, !o.coast, f64::from(o.duty) / 1000.0);
                }
            }
            // Power Functions motors: what the hub's Colour and Distance Sensors send over
            // infrared (any of them; a receiver hears each), stopped once the program ends.
            for (i, m) in setup.pf.iter().enumerate() {
                let Some(m) = *m else { continue };
                let pct = (0..PORTS)
                    .filter(|&p| matches!(setup.ports[p], Port::Device { sense: Sense::Cds, .. }))
                    .map(|p| i32::from(out[p].lights[1 + i] as i8))
                    .find(|&v| v != 0)
                    .filter(|_| !run.hub.ended)
                    .unwrap_or(0);
                rebuild |= crate::timeline::drive_motor(mech, real.as_deref_mut(), m, pct != 0, f64::from(pct) / 100.0);
            }
        }
        if inner.lines.len() > KEEP_LINES {
            let extra = inner.lines.len() - KEEP_LINES;
            inner.lines.drain(..extra);
        }
        if rebuild {
            mech.rebuild_islands();
        }
    }

    /// After a step of `dt`: how far each hub's motors turned, and how the hub moved.
    pub fn after_step(&self, mech: &Mechanism, dt: f64) {
        let mut inner = self.lock();
        let inner = &mut *inner;
        for (k, setup) in inner.setups.iter().enumerate() {
            let Some(run) = &mut inner.running[k] else { continue };
            for (i, port) in setup.ports.iter().enumerate() {
                let Port::Motor(m) = *port else { continue };
                let Some(now) = motor_turn(mech, m) else { continue };
                let delta = run.last[i].map_or(0.0, |was| {
                    let d = now - was;
                    (d + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI
                });
                run.last[i] = Some(now);
                run.angle[i] += delta.to_degrees();
                run.speed[i] = if dt > 0.0 { delta.to_degrees() / dt } else { 0.0 };
            }
            track_hub(mech, setup, run, dt);
        }
    }
}

/// How the hub's turn and position changed over the step: its acceleration (model space, LDU/s²,
/// smoothed a little: a difference of differences is noisy) and turn rate (rad/s).
fn track_hub(mech: &Mechanism, setup: &Setup, run: &mut Running, dt: f64) {
    let pose = mech.poses.get(setup.body as usize).copied().unwrap_or(DAffine3::IDENTITY);
    let (at, turn) = (pose.transform_point3(setup.centre), pose.matrix3 * setup.built);
    if let Some((was_at, was_turn)) = run.was
        && dt > 0.0
    {
        let v = (at - was_at) / dt;
        let a = run.velocity.map_or(DVec3::ZERO, |was_v| (v - was_v) / dt);
        run.accel = run.accel.lerp(a, 0.5);
        run.velocity = Some(v);
        let q = DQuat::from_mat3(&(turn * was_turn.transpose())).normalize();
        let (axis, angle) = q.to_axis_angle();
        let angle = if angle > std::f64::consts::PI { angle - std::f64::consts::TAU } else { angle };
        run.gyro = axis * angle / dt;
    }
    run.was = Some((at, turn));
}

/// The hub's frame in its part's LDraw frame (columns: its x forward, y left and z up): the hub's
/// top is up (LDraw −Y) and its front LDraw −Z. An estimate: the hubs' parts don't say.
fn hub_axes() -> DMat3 {
    DMat3::from_cols(DVec3::NEG_Z, DVec3::X, DVec3::NEG_Y)
}

/// What the hub's IMU reads now: acceleration with gravity (mm/s²; level and still, +9810 up) and
/// turn rate (deg/s), in the hub's frame.
fn imu_reading(mech: &Mechanism, setup: &Setup, run: &Running) -> ([f32; 3], [f32; 3]) {
    let pose = mech.poses.get(setup.body as usize).copied().unwrap_or(DAffine3::IDENTITY);
    let turn = pose.matrix3 * setup.built;
    let gyro = (turn * hub_axes()).transpose() * run.gyro;
    let f = |v: DVec3| [v.x as f32, v.y as f32, v.z as f32];
    (f(felt(turn, run.accel)), f(DVec3::new(gyro.x.to_degrees(), gyro.y.to_degrees(), gyro.z.to_degrees())))
}

/// What an accelerometer in a hub turned `turn` (its part's LDraw frame in model space) feels
/// accelerating at `accel` (LDU/s²): that less gravity's pull (LDraw +Y is down), in mm/s² in the
/// hub's frame.
fn felt(turn: DMat3, accel: DVec3) -> DVec3 {
    (turn * hub_axes()).transpose() * (accel - DVec3::new(0.0, GRAVITY, 0.0)) * MM
}

/// How far motor `m`'s output is turned relative to its housing from where it was built
/// (radians about its axis, −π…π).
fn motor_turn(mech: &Mechanism, m: usize) -> Option<f64> {
    let motor = mech.motors.get(m)?;
    let pose = |b: BodyId| mech.poses.get(b as usize).copied().unwrap_or(DAffine3::IDENTITY);
    let rel = pose(motor.housing).matrix3.transpose() * pose(motor.output).matrix3;
    let q = DQuat::from_mat3(&rel).normalize();
    Some(2.0 * q.xyz().dot(motor.axis.normalize_or_zero()).atan2(q.w))
}

/// The frame of the vehicle body `b` rides on, if it is on one.
fn vehicle_of(mech: &Mechanism, mut b: BodyId) -> Option<BodyId> {
    loop {
        if mech.vehicle_frame(b) {
            return Some(b);
        }
        b = mech.bodies.get(b as usize)?.parent?;
    }
}

/// What the eye of a device on body `body` meets now: how far (LDU, from the eye) and which graph
/// part, if any within `range`. The parts of its own body are never seen; with `vehicle`, nor
/// are those of its own vehicle.
fn look(
    mech: &Mechanism,
    sight: Option<&crate::interference::Interference>,
    part: u32,
    body: BodyId,
    (at, dir, range): Eye,
    vehicle: bool,
) -> Option<(f64, u32)> {
    let collider = sight?;
    let pose = mech.poses.get(body as usize).copied().unwrap_or(DAffine3::IDENTITY);
    let (from, way) = (pose.transform_point3(at), pose.transform_vector3(dir));
    let own = if vehicle { vehicle_of(mech, body) } else { None };
    let world = &collider.world;
    // Not the device itself, nor (a distance sensor) the vehicle it rides on; the parts built
    // with it in front of its eye it does see.
    let ignore = |i: u32| {
        collider.item_part.get(i as usize) == Some(&part)
            || (own.is_some() && world.body(i) != body && vehicle_of(mech, world.body(i)) == own)
    };
    let (d, item) = world.cast_ray_hit(from, way, range, &mech.poses, &ignore)?;
    Some(((d - kb_collide::INSET).max(0.0), collider.item_part.get(item as usize).copied()?))
}

/// What the devices see: the model as it is now, every part to look at, and each part's colour.
#[derive(Clone, Copy)]
struct Sight<'a> {
    mech: &'a Mechanism,
    world: Option<&'a crate::interference::Interference>,
    colours: &'a [[u8; 3]],
}

/// What a device reads now ([`Sense`]): from what its eye meets, or (the Tilt Sensor) how it is
/// turned.
fn sense_now(
    Sight { mech, world: sight, colours }: Sight,
    sense: Sense,
    part: u32,
    body: BodyId,
    eye: Option<Eye>,
    built: DMat3,
) -> PortIn {
    let mut p = PortIn { ambient: AMBIENT, ..PortIn::default() };
    match sense {
        Sense::Light | Sense::Matrix => {}
        Sense::Tilt => p.tilt = tilt(mech, body, built),
        Sense::Distance => {
            if let Some(e) = eye
                && let Some((d, _)) = look(mech, sight, part, body, e, true)
            {
                p.distance_mm = ((d * MM).round() as u16).min(NO_DISTANCE);
            }
        }
        Sense::Force => {
            // The eye looks from the plunger's base out past its tip: what is nearer than the tip
            // (2 LDU beyond it touches) pushes it in.
            if let Some(e) = eye
                && let Some((d, _)) = look(mech, sight, part, body, e, false)
            {
                let travel = (e.2 - d).clamp(0.0, PLUNGER);
                p.travel = (travel * MM * 10.0).round() as u8;
                p.force_mn = (travel / PLUNGER * FULL_FORCE).round() as u16;
            }
        }
        Sense::Cds | Sense::Colour | Sense::Motion => {
            let Some(e) = eye else { return p };
            let seen = look(mech, sight, part, body, e, true);
            if let Some((d, _)) = seen {
                p.prox = ((d / PROX_STEP).round().clamp(0.0, 10.0)) as u8;
            }
            // The colour reads only near (a third of the eye's reach for the Colour and Distance
            // Sensor, all of it for the Colour Sensor), brighter the nearer.
            let reach = if sense == Sense::Colour { e.2 } else { e.2 / 3.0 };
            if let Some((d, part)) = seen.filter(|s| s.0 < reach) {
                let rgb = colours.get(part as usize).copied().unwrap_or([128; 3]);
                let near = (1.0 - d / reach).clamp(0.0, 1.0);
                fill_colour(&mut p, rgb, near);
            }
        }
    }
    p
}

/// A colour sensor seeing a part of colour `rgb` at `near` (1: touching, 0: as far as it reads).
fn fill_colour(p: &mut PortIn, rgb: [u8; 3], near: f64) {
    let lit = 0.25 + 0.75 * near;
    let [r, g, b] = rgb.map(|c| f64::from(c) / 255.0);
    p.rgb = [r, g, b].map(|c| (c * lit * 1024.0).round().min(1023.0) as u16);
    let (h, s, v) = hsv(r, g, b);
    p.hsv = (h.round() as u16 % 360, (s * 100.0).round() as u8, (v * lit * 100.0).round() as u8);
    p.reflection = (((r + g + b) / 3.0) * lit * 100.0).round() as u8;
    p.color = lego_colour(h, s, v * lit);
}

/// Hue (degrees), saturation and value (0–1) of a colour.
fn hsv(r: f64, g: f64, b: f64) -> (f64, f64, f64) {
    let (hi, lo) = (r.max(g).max(b), r.min(g).min(b));
    let c = hi - lo;
    let h = if c == 0.0 {
        0.0
    } else if hi == r {
        60.0 * ((g - b) / c).rem_euclid(6.0)
    } else if hi == g {
        60.0 * ((b - r) / c + 2.0)
    } else {
        60.0 * ((r - g) / c + 4.0)
    };
    (h, if hi > 0.0 { c / hi } else { 0.0 }, hi)
}

/// The LEGO colour number the Colour and Distance Sensor reports for a colour (dark reads black:
/// LDraw's black is a dark blue-grey): black 0, blue 3,
/// green 5, yellow 7, red 9, white 10.
fn lego_colour(h: f64, s: f64, v: f64) -> i8 {
    if v < 0.25 {
        return 0;
    }
    if s < 0.25 {
        return if v > 0.5 { 10 } else { 0 };
    }
    match h {
        h if !(20.0..330.0).contains(&h) => 9,
        h if h < 70.0 => 7,
        h if h < 170.0 => 5,
        h if h < 260.0 => 3,
        _ => 9,
    }
}

/// The WeDo Tilt Sensor's pitch and roll now (degrees): how far its LDraw down (+Y) leans
/// towards its −Z (pitch) and its +X (roll).
fn tilt(mech: &Mechanism, body: BodyId, built: DMat3) -> [i8; 2] {
    let pose = mech.poses.get(body as usize).copied().unwrap_or(DAffine3::IDENTITY);
    tilt_of(pose.matrix3 * built)
}

/// [`tilt`] of a part turned `turn` (its LDraw frame in model space).
fn tilt_of(turn: DMat3) -> [i8; 2] {
    let down = turn.transpose() * DVec3::Y;
    let pitch = (-down.z).atan2(down.y).to_degrees();
    let roll = down.x.atan2(down.y).to_degrees();
    [pitch.round().clamp(-90.0, 90.0) as i8, roll.round().clamp(-90.0, 90.0) as i8]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_program_line_names_its_hub_file_and_ports() {
        let l = ProgramLine::parse("PROGRAM h1 file=\"acc.py\" A=m1 b=s1").unwrap();
        assert_eq!(l.hub, "h1");
        assert_eq!(l.file, "acc.py");
        assert_eq!(l.ports[0].as_deref(), Some("m1"));
        assert_eq!(l.ports[1].as_deref(), Some("s1"));
        assert!(l.ports[2..].iter().all(Option::is_none));
        assert!(ProgramLine::parse("PROGRAM h1").is_none(), "a program needs its file");
        assert!(ProgramLine::parse("POWER unit=pup_hub").is_none());
    }

    #[test]
    fn a_program_line_is_written_as_it_reads() {
        let text = "PROGRAM hub file=acc.py A=drive C=eye";
        let l = ProgramLine::parse(text).unwrap();
        assert_eq!(l.to_line(), format!("0 !KINEBRICK {text}"));
    }

    #[test]
    fn a_program_line_names_power_functions_motors_by_channel_and_output() {
        let text = "PROGRAM hub file=pf.py A=ir PF1R=m1 PF4B=m2";
        let l = ProgramLine::parse(text).unwrap();
        assert_eq!(l.pf[0].as_deref(), Some("m1"));
        assert_eq!(l.pf[7].as_deref(), Some("m2"));
        assert_eq!(l.ports[0].as_deref(), Some("ir"));
        assert_eq!(l.to_line(), format!("0 !KINEBRICK {text}"));
        assert_eq!(ProgramLine::parse("PROGRAM hub file=pf.py pf2b=m3").unwrap().pf[3].as_deref(), Some("m3"));
        assert_eq!((pf_key(2), pf_name(3)), ("PF2R".to_string(), "channel 2, blue".to_string()));
    }

    #[test]
    fn an_error_names_its_line_from_the_compiler_or_a_traceback() {
        let compile = "Traceback (most recent call last):\n  File \"acc.py\", line 2\nSyntaxError: invalid syntax";
        let e = parse_error(compile);
        assert_eq!((e.line, e.file.as_deref(), e.message.as_str()), (Some(2), Some("acc.py"), "SyntaxError: invalid syntax"));
        let run = "Traceback (most recent call last):\n  File \"acc.py\", line 9, in <module>\n  File \"lib.py\", line 4, in go\nNameError: name 'x' isn't defined";
        let e = parse_error(run);
        assert_eq!((e.line, e.file.as_deref()), (Some(4), Some("lib.py")));
        assert_eq!(e.message, "NameError: name 'x' isn't defined");
        let plain = parse_error("mpy-cross was not found");
        assert_eq!((plain.line, plain.message.as_str()), (None, "mpy-cross was not found"));
    }

    #[test]
    fn a_program_not_written_yet_says_how_to_make_it() {
        let m = missing_program(Path::new("models/hub.py"));
        assert!(m.starts_with("hub.py doesn't exist yet"), "{m}");
        assert!(m.contains("Start from a template"), "{m}");
        let e = parse_error(&m);
        assert_eq!((e.line, e.message.as_str()), (None, m.as_str()));
    }

    #[test]
    fn a_hub_part_says_its_kind_and_ports() {
        assert_eq!(HubKind::of_part("28738.dat"), Some(HubKind::City));
        assert_eq!(HubKind::of_part("parts/22127.dat"), Some(HubKind::Technic));
        assert_eq!(HubKind::of_part("26910.dat"), Some(HubKind::Move));
        assert_eq!(HubKind::of_part("45601p01.dat"), Some(HubKind::Prime));
        assert_eq!(HubKind::of_part("67718c01.dat"), Some(HubKind::Prime));
        assert_eq!(HubKind::of_part("67351c01.dat"), Some(HubKind::Essential));
        assert_eq!(HubKind::of_part("3001.dat"), None);
        let ports: Vec<usize> =
            [HubKind::City, HubKind::Essential, HubKind::Move, HubKind::Technic, HubKind::Prime].map(HubKind::ports).to_vec();
        assert_eq!(ports, [2, 2, 4, 4, 6]);
        assert!(!HubKind::City.has_imu() && HubKind::Technic.has_imu() && HubKind::Prime.has_matrix());
    }

    #[test]
    fn the_small_angular_and_move_hub_motors_have_encoders() {
        assert_eq!(type_id("spike_s"), kb_hub::SMALL_ANGULAR_MOTOR);
        assert_eq!(type_id("boost_int"), kb_hub::MOVE_HUB_MOTOR);
        assert_eq!(type_id("pup_m"), 1, "the medium motor has no encoder");
    }

    #[test]
    fn a_colour_seen_reads_as_its_lego_colour_brighter_nearer() {
        let mut near = PortIn::default();
        fill_colour(&mut near, [201, 26, 9], 1.0);
        assert_eq!(near.color, 9, "red");
        assert!(near.hsv.0 < 15 && near.hsv.1 > 80, "{:?}", near.hsv);
        let mut far = PortIn::default();
        fill_colour(&mut far, [201, 26, 9], 0.2);
        assert!(far.reflection < near.reflection && far.rgb[0] < near.rgb[0], "{far:?} {near:?}");
        let colour = |rgb: [u8; 3]| {
            let mut p = PortIn::default();
            fill_colour(&mut p, rgb, 1.0);
            p.color
        };
        assert_eq!(
            [colour([255, 255, 255]), colour([27, 42, 52]), colour([30, 90, 168]), colour([35, 120, 65]), colour([242, 205, 55])],
            [10, 0, 3, 5, 7]
        );
    }

    #[test]
    fn a_still_level_hub_feels_gravity_up() {
        let up = felt(DMat3::IDENTITY, DVec3::ZERO);
        assert!((up.z - 9806.65).abs() < 1e-6 && up.x.abs() < 1e-9 && up.y.abs() < 1e-9, "{up}");
        // On its side (turned a quarter about its front-to-back axis): gravity on its y.
        let side = felt(DMat3::from_rotation_z(std::f64::consts::FRAC_PI_2), DVec3::ZERO);
        assert!(side.z.abs() < 1e-6 && (side.y.abs() - 9806.65).abs() < 1e-6, "{side}");
        // Falling freely: nothing.
        let falling = felt(DMat3::IDENTITY, DVec3::new(0.0, GRAVITY, 0.0));
        assert!(falling.length() < 1e-6, "{falling}");
    }

    #[test]
    fn a_tilt_sensor_reads_how_far_it_leans() {
        assert_eq!(tilt_of(DMat3::IDENTITY), [0, 0]);
        // Leaning a little forward (its −Z down): pitch, no roll.
        let [pitch, roll] = tilt_of(DMat3::from_rotation_x(-0.3));
        assert!(pitch.abs() > 10 && roll == 0, "{pitch} {roll}");
    }
}
