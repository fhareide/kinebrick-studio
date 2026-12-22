//! The on-disk schema (RON), version 1. One file per LDraw file, named after it:
//! `data/p/peghole.ron` describes `p/peghole.dat`, `data/parts/3648b.ron` describes `3648b.dat`.
//!
//! Conventions: positions are LDU in the described file's own frame; a cylinder connector's
//! sections start at `pos` and run along `axis`.

use serde::{Deserialize, Serialize};
use smol_str::SmolStr;

pub const SCHEMA_VERSION: u32 = 1;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PartData {
    pub schema: u32,
    /// Drop connectors/features inherited from referenced files.
    #[serde(default, skip_serializing_if = "Clear::is_nothing")]
    pub clear: Clear,
    #[serde(default)]
    pub connectors: Vec<Connector>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub features: Vec<Feature>,
    /// A one-piece mechanism (a "complete" universal joint, shock absorber, actuator): the
    /// simulation splits it into the parts it references, so they can move apart.
    #[serde(default, skip_serializing_if = "is_false")]
    pub assembly: bool,
    /// Whether studs of other parts lock into this part. By default only parts with studs of
    /// their own, or without Technic cylinder connectors, take studs; a Technic tile with holes
    /// pressed onto a brick needs `Some(true)`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub takes_studs: Option<bool>,
    /// LDCad's data: the file declares anti-studs (a socket a stud wide), which says LDCad covers
    /// the part. Their places are in `stud_sockets`.
    #[serde(default, skip_serializing_if = "is_false")]
    pub anti_studs: bool,
    /// Where studs go into the part: the open end of each socket and the way the stud points.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub stud_sockets: Vec<StudSocket>,
    /// A GBC ball (S08 §2): the physics world drops it as a sphere of the mesh's size.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ball: Option<BallData>,
    /// How the data was obtained: `measured`, `from-geometry`, `from-description`, ...;
    /// `studio-geometry` for one of BrickLink Studio's own files, which the LDraw library lacks.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub provenance: Option<SmolStr>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub notes: Option<String>,
}

/// A place a stud goes into: its open end, and the direction into the part.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StudSocket {
    /// For `clear` to name.
    #[serde(default)]
    pub id: SmolStr,
    pub pos: [f64; 3],
    pub axis: [f64; 3],
}

impl PartData {
    /// Whether the file sets the part's connectors (adds or clears some, or splits it into its
    /// pieces), not only its features.
    pub fn fixes_connectors(&self) -> bool {
        !self.connectors.is_empty() || self.clear != Clear::Nothing || self.assembly
    }

    /// An empty file of the current schema.
    pub fn new() -> Self {
        Self {
            schema: SCHEMA_VERSION,
            clear: Clear::Nothing,
            connectors: Vec::new(),
            features: Vec::new(),
            assembly: false,
            takes_studs: None,
            anti_studs: false,
            stud_sockets: Vec::new(),
            ball: None,
            provenance: None,
            notes: None,
        }
    }

    /// The file's text as written to `data/` (fields left at their defaults are left out), under
    /// a comment line naming the part.
    pub fn to_file_text(&self, comment: &str) -> Result<String, String> {
        let cfg = ron::ser::PrettyConfig::new().indentor("    ".to_string());
        let body = ron::ser::to_string_pretty(self, cfg).map_err(|e| e.to_string())?;
        Ok(format!("// {comment}\n{body}\n"))
    }
}

impl Default for PartData {
    fn default() -> Self {
        Self::new()
    }
}

fn is_false(b: &bool) -> bool {
    !*b
}

/// A ball part's physical data (the radius comes from its mesh).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BallData {
    /// Mass in grams.
    pub mass_g: f64,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub enum Clear {
    #[default]
    Nothing,
    All,
    Ids(Vec<SmolStr>),
}

impl Clear {
    pub fn is_nothing(&self) -> bool {
        *self == Clear::Nothing
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Connector {
    pub id: SmolStr,
    #[serde(default)]
    pub pos: [f64; 3],
    /// Direction the connector runs in (cylinders: from `pos` along the sections; studs: towards
    /// the stud tip). Defaults to +Y.
    #[serde(default = "plus_y")]
    pub axis: [f64; 3],
    pub shape: Shape,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub grid: Option<Grid>,
    #[serde(default, skip_serializing_if = "ScalePolicy::is_none")]
    pub scale: ScalePolicy,
    /// Flip male/female when the geometry is drawn inverted (`BFC INVERTNEXT`; a mirrored matrix
    /// does not count, since BFC compensates it), for surface primitives that are a shaft when
    /// facing out and a hole when facing in.
    #[serde(default, skip_serializing_if = "is_false")]
    pub gender_by_winding: bool,
    /// A connector with a group matches only connectors of the same group, and an ungrouped one
    /// only ungrouped ones (LDCad's rule): a driving ring on its ridged extension.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub group: Option<SmolStr>,
}

fn plus_y() -> [f64; 3] {
    [0.0, 1.0, 0.0]
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Gender {
    Male,
    Female,
}

impl Gender {
    pub fn flipped(self) -> Self {
        match self {
            Gender::Male => Gender::Female,
            Gender::Female => Gender::Male,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum Shape {
    /// Pins, holes, axles, axle holes, bars: a stack of sections along the axis.
    Cyl {
        gender: Gender,
        sections: Vec<Section>,
        /// Closed ends block insertion: (at `pos`, at the far end).
        #[serde(default, skip_serializing_if = "no_caps")]
        caps: (bool, bool),
        /// Friction pins and friction axles resist rotation.
        #[serde(default, skip_serializing_if = "is_false")]
        friction: bool,
    },
    /// A System stud. `pos` is the stud base, `axis` points to its tip.
    Stud { height: f64 },
    /// Ball joints and sockets.
    Ball { gender: Gender, radius: f64 },
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Section {
    pub kind: SecKind,
    pub radius: f64,
    pub length: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SecKind {
    /// Free rotation.
    Round,
    /// Cross-shaped: keys rotation.
    Axle,
}

/// Replicates a connector on a regular grid (counts and steps along local X, Y, Z).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Grid {
    pub count: [u32; 3],
    pub step: [f64; 3],
    /// Centre the grid on `pos` instead of starting at it.
    #[serde(default)]
    pub centered: bool,
}

fn no_caps(c: &(bool, bool)) -> bool {
    !c.0 && !c.1
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum ScalePolicy {
    /// Dropped (with a diagnostic) when the referencing transform scales.
    #[default]
    None,
    /// Section lengths stretch with scaling along the axis (unit-length axle primitives).
    AxisOnly,
}

impl ScalePolicy {
    pub fn is_none(&self) -> bool {
        *self == ScalePolicy::None
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum Feature {
    Gear(Gear),
    Worm(Worm),
    Motor(Motor),
    UJoint(UJoint),
    UJointCross(UJointCross),
    JointLimit(JointLimit),
    Roller(Roller),
    Sprocket(Sprocket),
    Pulley(Pulley),
    Rack(Rack),
    Telescope(Telescope),
    DrivingRing(DrivingRing),
    Clutch(Clutch),
    Air(Air),
    Electric(Electric),
    Track(Track),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum GearKind {
    Spur,
    /// Meshes as a spur gear (parallel axes) and as a bevel gear (90°).
    DoubleBevel,
    Bevel,
    /// Meshes with any gear at 90° and, like a spur gear, on parallel axes.
    Crown,
    /// Teeth on the inside of a ring: a spur-type gear inside it on a parallel axis, its pitch
    /// circle touching the ring's, turns the same way.
    Internal,
    /// A knob wheel (32072): rounded knobs, not teeth. Two mesh 1:1, side by side (axles about
    /// two studs apart) or crossed at a right angle (axles meeting, each wheel about a stud from
    /// where they cross); nothing else meshes with one.
    Knob,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Gear {
    pub id: SmolStr,
    pub teeth: u32,
    pub kind: GearKind,
    /// Centre of the tooth ring (mid-plane) and rotation axis.
    pub center: [f64; 3],
    pub axis: [f64; 3],
    /// Pitch radius in LDU. Technic module 1 mm: `1.25 × teeth`.
    pub pitch_radius: f64,
    /// Tooth width along the axis (LDU).
    pub face_width: f64,
    /// Angle (degrees, about `axis`, from the `ref_dir`) of one tooth tip.
    #[serde(default)]
    pub tooth_phase_deg: f64,
    /// Reference direction perpendicular to `axis` for `tooth_phase_deg`.
    #[serde(default)]
    pub ref_dir: Option<[f64; 3]>,
}

/// A motor: its output connectors spin relative to the housing.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Motor {
    pub id: SmolStr,
    /// Catalogue model id (S07), e.g. `pf_xl`.
    pub model: SmolStr,
    /// Points on the output axes (one per output); cylinder connectors through them spin.
    pub outputs: Vec<[f64; 3]>,
    /// Approximate no-load speed at nominal voltage (rpm), used for ideal drivers until P6.
    pub rpm: f64,
    /// The file of the output's own piece in the part's LDraw file (the orange axle hub, e.g.
    /// `47157.dat`): drawn turning about the output it sits on while the motor runs, with or
    /// without an axle in it. `None`: the part is drawn whole and nothing in it turns.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rotor: Option<SmolStr>,
}

/// Which plugs fit a socket or end a cable.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PlugSystem {
    /// Power Functions: the 2 × 2 stacking connector (plug 58124c01).
    Pf,
    /// 9V: 2 × 2 studs with metal contacts (plug 6625c01 over 2727ac01).
    NineV,
    /// Powered Up / PF 2.0: the six-pin plug (23816c01), into a hub's port.
    Pf2,
}

impl PlugSystem {
    /// Where a plug's wire leaves it and which way, in its own frame (its +Y the wire's flat): the
    /// PF plug's ribbon, the 9V plug's twin wire (both along +X), the Powered Up plug's ribbon
    /// (along −Z, the plug going in along +Z).
    pub fn wire_exit(self) -> (glam::DVec3, glam::DVec3) {
        use glam::DVec3;
        match self {
            PlugSystem::Pf => (DVec3::new(30.0, 7.0, 0.0), DVec3::X),
            PlugSystem::NineV => (DVec3::new(17.0, 4.5, 0.0), DVec3::X),
            PlugSystem::Pf2 => (DVec3::new(0.0, 0.0, -14.0), -DVec3::Z),
        }
    }
}

/// The polarity a plug seated way `k` of a socket's `turns` gives (+1 or −1), the ways counted as
/// in [`Socket::turns`]. A PF plug turned half round swaps its two lines. A 9V plug's contacts
/// sit so that two neighbouring ways give one polarity and the other two the other: on the 4548
/// speed regulator, seen from its dial, the wire leaving to the left turns a motor one way, and
/// straight back or to the right the other way. A keyed plug fits one way.
pub fn plug_polarity(turns: usize, k: usize) -> f64 {
    match turns {
        4 => [1.0, 1.0, -1.0, -1.0][k % 4],
        2 => [1.0, -1.0][k % 2],
        _ => 1.0,
    }
}

/// An electric part (plan `play-controls.md` §2–3): the sockets its plugs and cables go on, and
/// the cable fixed to it (a PF motor's, say).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Electric {
    pub id: SmolStr,
    #[serde(default)]
    pub sockets: Vec<Socket>,
    #[serde(default)]
    pub cable: Option<FixedCable>,
    /// A sensor's eye: where it looks from and which way (a Colour and Distance Sensor), for a
    /// program on a hub to read.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub eye: Option<Eye>,
    /// The LEGO device type id a Powered Up hub knows it by (37 the Colour and Distance Sensor,
    /// 61 the SPIKE Colour Sensor, 62 the Distance Sensor, 63 the Force Sensor, 64 the 3×3 Colour
    /// Light Matrix, 34 and 35 the WeDo 2.0 Tilt and Motion Sensors, 8 the Light), for a program
    /// on a hub. Motors are known by their motor instead.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub device: Option<u8>,
}

/// Where a sensor looks from (`at`), which way (`dir`) and how far it sees (LDU), in the part's
/// frame.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Eye {
    pub at: [f64; 3],
    pub dir: [f64; 3],
    pub range: f64,
}

/// A connector a plug sits on: where the plug part goes when it is seated, in this part's frame.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Socket {
    pub system: PlugSystem,
    /// The seated plug part's position and rotation (LDraw matrix, row by row).
    pub at: [f64; 3],
    pub rows: [f64; 9],
    /// The ways a plug fits, evenly about the plug's up (−Y) through `pivot`: 4 for 9V's square
    /// of studs, 2 for PF (the plug turned half round, its wire the other way), 1 for a keyed port.
    #[serde(default = "four_turns")]
    pub turns: u8,
    /// Where the plug turns about, in the seated plug's frame: its middle unless said (a 2 × 2
    /// plug sits on the stud grid either way round).
    #[serde(default)]
    pub pivot: [f64; 3],
    /// Ways (counted as in `turns`) a plug can't sit, the part being in its wire's way: on the
    /// 4548 speed regulator, the wire can't leave towards the dial. They still count for
    /// [`plug_polarity`].
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub blocked: Vec<u8>,
}

fn four_turns() -> u8 {
    4
}

/// A cable fixed to the part: where it leaves it and which way, the way its flat side faces (a
/// PF cable is a flat ribbon: this is across its thin side), and its length to its plug (LDU; 0
/// when not known: the wire is cut to its path).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FixedCable {
    pub system: PlugSystem,
    pub at: [f64; 3],
    pub dir: [f64; 3],
    pub up: [f64; 3],
    #[serde(default)]
    pub length: f64,
}

/// One end of a universal joint: it turns its shaft and passes the rotation through the cross to
/// the other end.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UJoint {
    pub id: SmolStr,
    /// Centre of the cross.
    pub center: [f64; 3],
    /// Shaft direction, pointing away from the cross.
    pub axis: [f64; 3],
    /// Direction of the cross pin this end's fork holds (perpendicular to `axis`). Without it the
    /// joint falls back to a 1:1 coupling.
    #[serde(default)]
    pub yoke: Option<[f64; 3]>,
}

/// How far a mating part may be inserted into cylinder connector `conn` (LDU of engagement): a
/// shock absorber's or actuator's stroke, a rod that must stay in its guide.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JointLimit {
    pub id: SmolStr,
    pub conn: SmolStr,
    /// (min, max) engagement.
    pub insert: (f64, f64),
}

/// A transmission driving ring: it turns with its extension and slides along it into a clutch
/// gear's recess, locking that gear to the axle. A changeover catch's tongue rides in its groove.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DrivingRing {
    pub id: SmolStr,
    /// Middle of the groove, and the ring's axis.
    pub center: [f64; 3],
    pub axis: [f64; 3],
    /// The groove's floor and rim radii, and its width along the axis (LDU).
    pub groove_inner: f64,
    pub groove_outer: f64,
    pub groove_width: f64,
    /// From the groove's middle to each end of the ring, along the axis (LDU).
    pub half_length: f64,
}

/// A pneumatic part (plan `mechanism-coverage.md` phase 7): what it does with air, and its ports
/// (a tube goes over each nipple). Positions are in the part's frame (for a cylinder or pump, the
/// frame of its telescope data, the ports on end A's body).
///
/// - `Cylinder`: port `extend` feeds the chamber that pushes the rod out, `retract` (if any) the
///   one round the rod that pulls it in; `bore` and `rod` are their radii (LDU).
/// - `Pump`: port `out`; pushing the piston in drives its air out through a one-way valve, its
///   spring pulls it back drawing fresh air; it pushes air to at most `most` bar (gauge).
/// - `Valve`: ports `in`, `a`, `b`. The lever (part `lever`) turning about `pivot` (centre, axis)
///   one way past 10° joins `in` to `a` and opens `b` to the air, the other way `in` to `b`; in
///   between both are closed. A valve drawn in one position (a shortcut with its lever in it) is held at `state`
///   (+1: `a`, −1: `b`, 0: closed).
/// - `Tank`: holds `volume` LDU³ of air; all its ports join.
/// - `Junction`: a T-piece or tube connector: all its ports join.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Air {
    pub id: SmolStr,
    pub kind: AirKind,
    pub ports: Vec<AirPort>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bore: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rod: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub volume: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pivot: Option<([f64; 3], [f64; 3])>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub most: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub state: Option<i8>,
    /// A valve box: its lever's part, which turns on `pivot`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lever: Option<SmolStr>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AirKind {
    Cylinder,
    Pump,
    Valve,
    Tank,
    Junction,
}

/// A port: the nipple's tip and the direction out of it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AirPort {
    pub id: SmolStr,
    pub at: [f64; 3],
    pub dir: [f64; 3],
}

/// A clutch gear's dog recess: a driving ring pushed into it at least `engage` deep locks the gear
/// to the ring (and so to its axle); it stops at `depth`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Clutch {
    pub id: SmolStr,
    /// Centre of the face the recess opens in, and the direction out of the face.
    pub center: [f64; 3],
    pub axis: [f64; 3],
    pub engage: f64,
    pub depth: f64,
}

/// A round outer surface that can ride in a channel: a round pin joiner on a crank throw between
/// two parallel beams (a scotch yoke) slides along them and pushes them across.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Roller {
    pub id: SmolStr,
    /// Middle of the cylinder, and its axis.
    pub center: [f64; 3],
    pub axis: [f64; 3],
    pub radius: f64,
    /// Length along the axis (LDU).
    pub length: f64,
}

/// A piece of train track: the centre line a vehicle on it follows, in the part's frame. A
/// straight from `from` to `to`, or, with `centre`, the short arc about it from `from` to `to`
/// (both ends the same distance from it). Pieces whose ends meet join into one path; only the
/// line across the floor counts (height is the floor's).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Track {
    pub id: SmolStr,
    pub from: [f64; 3],
    pub to: [f64; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub centre: Option<[f64; 3]>,
}

/// A wheel a chain or tread wraps (S09): the flex family it engages (`data/flex.ron`) and how many
/// links it takes per revolution (one per tooth). Technic gears need none: a family's
/// `gear_teeth_per_link` makes every spur gear a wheel for it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Sprocket {
    pub id: SmolStr,
    /// Flex family id (`tread_5w`, ...).
    pub family: SmolStr,
    pub links_per_rev: u32,
    /// Middle of the tooth ring, and the rotation axis.
    pub center: [f64; 3],
    pub axis: [f64; 3],
    /// Tooth width along the axis (LDU).
    pub width: f64,
}

/// A grooved wheel a belt, rubber band or string runs in.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Pulley {
    pub id: SmolStr,
    /// Radius of the groove bottom (LDU); a band's centre line runs half its thickness further out.
    pub groove_radius: f64,
    /// Middle of the groove, and the rotation axis.
    pub center: [f64; 3],
    pub axis: [f64; 3],
    /// Groove width along the axis (LDU).
    pub width: f64,
}

/// A gear rack: a straight row of teeth a spur gear rolls along (one pitch per tooth).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Rack {
    pub id: SmolStr,
    /// The middle of the toothed length, on the pitch line (halfway up the teeth).
    pub center: [f64; 3],
    /// Along the row of teeth.
    pub dir: [f64; 3],
    /// Out of the teeth, towards a meshing gear's centre (perpendicular to `dir`).
    pub normal: [f64; 3],
    /// Toothed length along `dir` (LDU), centred on `center`.
    pub length: f64,
    /// Tooth width across the rack (LDU), along `dir × normal`.
    pub face_width: f64,
    pub teeth: u32,
}

/// A part that telescopes between two ends, as a shock absorber does (plan `build-helpers.md`
/// B2): ends `a` and `b` (the middles of its pin holes, or the mouth of a hole along the shock)
/// move apart as end B slides along `slide` (by default the line between them), from `min` to
/// `max` apart, and its spring rests at `rest` (`a` and `b` are the ends at rest). `pin` is end
/// A's hole axis and `pin_b` end B's (by default the same); an end whose axis is along the
/// shock takes an axle or a stud along it. `pieces` are the library parts it is drawn from (its
/// own lines: `validate-data` checks them), each carried by an end or stretched between, so the
/// editor can pose them at any length. `springs`: whether it springs back to rest (by default
/// when a piece is stretched; a damper or pump without one slides free, and a shock whose spring
/// is inside it and not drawn says `Some(true)`). `formed` are the other library parts that are this one drawn at another length (an
/// `-f2` compressed beside an `-f1` extended): they share this data. `screw`: a linear actuator,
/// whose input piece turns end B out (see [`Screw`]).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Telescope {
    pub id: SmolStr,
    pub a: [f64; 3],
    pub b: [f64; 3],
    pub pin: [f64; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pin_b: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub slide: Option<[f64; 3]>,
    pub min: f64,
    pub max: f64,
    pub rest: f64,
    pub pieces: Vec<TelescopePiece>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub springs: Option<bool>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub formed: Vec<Formed>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub screw: Option<Screw>,
}

/// A linear actuator's screw: its input piece (one of the pieces on end A, `piece` its part)
/// turns on the slide's axis, and each turn (right-handed about `slide`) moves end B `lead` LDU
/// out (negative: in). It holds wherever it is unless the input turns (the screw does not turn
/// back), and at either end of the stroke its clutch lets the input turn on.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Screw {
    pub piece: SmolStr,
    pub lead: f64,
}

impl Telescope {
    /// Whether it springs back to rest.
    pub fn springs(&self) -> bool {
        self.springs.unwrap_or_else(|| self.pieces.iter().any(|p| matches!(p.follows, Follows::Stretch { .. })))
    }

    /// The way end B slides out (unit).
    pub fn slide_dir(&self) -> [f64; 3] {
        let d = self.slide.unwrap_or([self.b[0] - self.a[0], self.b[1] - self.a[1], self.b[2] - self.a[2]]);
        let n = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if n > 0.0 { [d[0] / n, d[1] / n, d[2] / n] } else { [0.0, 1.0, 0.0] }
    }
}

/// Another library part that is a [`Telescope`] drawn with end B slid `slide` LDU out from rest
/// (negative: in).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Formed {
    /// LDraw part name without `.dat`.
    pub part: SmolStr,
    pub slide: f64,
}

/// A library part a [`Telescope`] is drawn from, placed at `at` (its frame at rest), turned by
/// `turn` (the line's matrix, row by row as LDraw writes it) when it is not upright.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TelescopePiece {
    /// LDraw part name without `.dat`.
    pub part: SmolStr,
    /// Its colour in the part's own line (16: the part's colour).
    pub colour: u32,
    pub at: [f64; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub turn: Option<[f64; 9]>,
    pub follows: Follows,
}

/// What a [`TelescopePiece`] moves with as the length changes.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum Follows {
    A,
    B,
    /// A spring `length` long at rest along its own Y from `at`, scaled along the slide to span
    /// the ends' pieces. Its own Y towards end B, `at` stays with end A; away from it (its
    /// origin on end B's side, as a pump's spring under the piston), `at` goes with end B.
    Stretch {
        length: f64,
    },
}

/// The centre cross of a universal joint. It rides with the end whose cross centre it sits on.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UJointCross {
    pub id: SmolStr,
    pub center: [f64; 3],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Worm {
    pub id: SmolStr,
    pub starts: u32,
    pub center: [f64; 3],
    pub axis: [f64; 3],
    pub pitch_radius: f64,
    pub length: f64,
}
