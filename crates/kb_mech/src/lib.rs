//! Mechanism model and kinematic drivetrain solver (spec: `docs/specs/S05-mechanism-solver.md`).
//!
//! - **Bodies** are the rigid clusters of the connectivity graph; the frame (largest cluster) is
//!   ground.
//! - A **spanning tree** over revolute joints gives every moving body one relative angle `q`
//!   about its joint axis (relative coordinates: an axle spinning in a frame is one exact scalar).
//! - **Gear meshes** become linear velocity constraints relative to the gears' common carrier
//!   (Willis): `(ω_B − ω_C)·b̂ = ratio · (ω_A − ω_C)·â`. For axes fixed in the carrier, which is
//!   every ordinary gear train, the rows are constant and integrate to exact phase relations.
//! - **Ideal drivers** pin a body's relative speed.
//! - Coupled coordinates form **islands**, each solved per step by least squares; an
//!   inconsistent island is **jammed**, and an island with no freedom is **locked**.
//!
//! - **Linkage loops** (revolute joints that close a loop) become position constraints: two points
//!   on the joint axis must coincide on both bodies. Each step solves velocities with them, then a
//!   few Newton iterations pull the loops exactly closed again (S05 §7).
//! - **Slides** (a part guided by parallel axles in its round holes) get a translation coordinate
//!   when they sit on a loop (crank-sliders); elsewhere they stay put, since axle end stops are not
//!   modelled.

pub mod air;
pub mod cam;
mod chain;
mod cod;
mod contact;
mod diagnose;
pub mod dynamics;
pub mod floor;
mod limits;
pub mod press;
pub mod rest;
pub mod rope;
pub mod screw;
mod shift;
mod sliding;
mod solve;
mod swing;
pub mod timing;
pub mod torque;

pub use chain::ChainDrive;
pub use contact::{Collider, Stop};
pub use diagnose::{IslandReport, IslandState};
pub use limits::{Limit, LimitOn, LimitSource};
pub use shift::{ClutchSide, DrivingRing, ShiftState};
pub use sliding::SlidingMesh;
pub use solve::{BINDING, Origin};
pub use swing::{SwingGear, SwingState, SwingTarget};

/// What a loop joint lets its two bodies do relative to each other.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ClosureKind {
    /// Turn about the line (a pin, or an axle held in place).
    Revolute,
    /// Turn about and slide along the line (an axle sliding through a round hole).
    Cylindrical,
    /// Slide along the line only (a part guided by parallel axles).
    Slide,
    /// A universal joint's cross: the fork pin of `a` (`yoke_a`, rest coordinates) stays at 90° to
    /// the fork pin of `b`. `line` is shaft `a` through the cross centre.
    /// It also holds the two ends together: the displacement of `at_a` (fixed in `a`) equals that
    /// of `at_b` (fixed in `b`). Each is the cross centre on its own end's shaft line, so turning a
    /// shaft never works against the hold where the two lines miss each other a little.
    Cardan { yoke_a: DVec3, yoke_b: DVec3, at_a: DVec3, at_b: DVec3 },
    /// A roller of `b` in a channel of `a` (a scotch yoke): the roller's axis `line` stays on the
    /// channel's mid-plane, whose `normal` (rest coordinates) is fixed in `a`. Turning and sliding
    /// along the channel are free.
    Channel { normal: DVec3 },
    /// A ball in its socket: `line.point` is the ball's centre, and stays one point of both
    /// bodies. Turning any way about it is free.
    Ball,
}

/// A ball joint in the body tree (plan `sim-engine.md`, SE7): `child` turns any way about the
/// ball's centre on `parent`, as three turns in a row through that centre: two on bodies without
/// parts (`swing`), the third `child`'s own. One of the three is about the ball's stem, and is
/// free all the way round (a link on a crank's ball); the other two tilt the socket on the ball
/// (`tilt`), as far as the socket's rim lets the stem go.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BallJoint {
    pub parent: BodyId,
    pub child: BodyId,
    /// The two bodies between them.
    pub swing: (BodyId, BodyId),
    /// The two bodies whose turns tilt the socket on the ball (of `swing` and `child`).
    pub tilt: (BodyId, BodyId),
    /// The ball's centre (rest coordinates).
    pub center: DVec3,
    /// The ball and socket parts (graph parts), for messages.
    pub parts: (u32, u32),
}

/// How far a socket tilts on its ball from where it is built, until part data says (rad: 40°,
/// an estimate; [`Mechanism::set_ball_cone`]).
pub const BALL_CONE: f64 = 0.698;

use glam::{DAffine3, DQuat, DVec3};
use kb_connect::{ConnectivityGraph, JointKind, Line3, PartInst};
use kb_partdata::FeatureR;
use std::collections::VecDeque;

pub type BodyId = u32;

/// One rigid body (a connectivity cluster).
#[derive(Debug, Clone)]
pub struct Body {
    /// Graph part indices in this body.
    pub parts: Vec<u32>,
    pub parent: Option<BodyId>,
    /// Index into the coordinate vector, for bodies that turn about their parent.
    pub coord: Option<usize>,
    /// Rotation axis relative to the parent, in rest (model) coordinates.
    pub axis: Option<Line3>,
    /// Slide direction relative to the parent (rest coordinates) for prismatic joints. Without a
    /// coordinate the slide is locked and the body moves with its parent.
    pub slide: Option<DVec3>,
    /// A revolute joint that could also slide along its axis (an axle in round holes).
    pub slides: bool,
    /// On a loop, such a joint is cylindrical: this coordinate slides along `axis` (LDU).
    pub slide_coord: Option<usize>,
    /// Rest centroid of the body's parts (model space), for the least-motion choice.
    pub center: DVec3,
    /// Bodies with no path to ground through joints are their own fixed roots.
    pub grounded: bool,
    /// The joint axis was assumed: a floating body (often a motor whose output we cannot model
    /// yet) meshes with a mounted gear train, so it is taken to turn about its gear's axis.
    pub assumed: bool,
    /// A load hanging on a string ([`Mechanism::hang`]): it turns about `axis` (the last pulley's)
    /// and `slide_coord` slides it along this direction, turned with it (rest coordinates): out
    /// along the string.
    pub swing: Option<DVec3>,
}

/// A gear mesh as a constraint between two bodies.
#[derive(Debug, Clone, Copy)]
pub struct Coupling {
    pub mesh: usize,
    pub a: BodyId,
    pub b: BodyId,
    /// Gear axes in rest coordinates (each gear's own axis direction).
    pub a_axis: DVec3,
    pub b_axis: DVec3,
    /// Gear axis lines (through the gear centres) in rest coordinates.
    pub a_line: Line3,
    pub b_line: Line3,
    /// `ω_b = ratio · ω_a` about those axes, relative to the carrier.
    pub ratio: f64,
    /// The body in which both gear axes stand still (Willis's carrier): usually the frame, the
    /// arm of a planetary set, or the case of a differential.
    pub carrier: Option<BodyId>,
    /// False when no such body exists and `carrier` fell back to the gears' common ancestor: the
    /// axes move relative to each other (gears on two arms), and the row is approximate.
    pub carrier_exact: bool,
    /// `a` is a worm driving wheel `b`: the wheel cannot turn the worm (it is self-locking).
    pub worm: bool,
    /// A slip clutch (`a` the axle, `b` the clutch gear): it lets go while gripping would jam the
    /// train past it ([`Mechanism::slipping`]).
    pub clutch: bool,
}

/// A spur gear rolling on a rack: while its pitch circle is over the teeth, the gear's pitch point
/// and the rack move together along the rack (no slip). Off the teeth the gear turns freely.
#[derive(Debug, Clone, Copy)]
pub struct RackCoupling {
    /// Index into the graph's `racks`.
    pub mesh: usize,
    pub gear: BodyId,
    pub rack: BodyId,
    /// The gear's centre and axis (rest coordinates) and pitch radius.
    pub center: DVec3,
    pub axis: DVec3,
    pub radius: f64,
    /// The rack's pitch line from the start of its teeth, the direction out of them, and the
    /// toothed length (rest coordinates).
    pub line: Line3,
    pub normal: DVec3,
    pub length: f64,
    /// How far the gear's pitch circle is from the rack's pitch line as built (LDU, + apart):
    /// while the gear is on the teeth the rack keeps this distance, so a rack resting on its gear
    /// can tilt and slide over it but not lift off ([`Mechanism::rack_hold_row`]).
    pub gap: f64,
    /// Whether the rack keeps that distance: not where keeping it would leave its linkage nothing
    /// to move (it lifts off its gear instead). Set as the islands are built.
    pub holds: bool,
}

/// A motor found in the model: its housing body and the body its output turns.
#[derive(Debug, Clone, PartialEq)]
pub struct MotorInfo {
    /// Graph part index of the motor.
    pub part: u32,
    pub model: String,
    pub housing: BodyId,
    pub output: BodyId,
    /// Output axis direction (rest coordinates).
    pub axis: DVec3,
    /// Approximate no-load speed (rpm) from the part data.
    pub rpm: f64,
}

/// A motor whose output turns nothing (no revolute joint through it). Its output's own piece
/// still turns when it runs: [`UnconnectedMotor::angle`] is how far, for drawing it.
#[derive(Debug, Clone, PartialEq)]
pub struct UnconnectedMotor {
    pub part: u32,
    pub model: String,
    /// Output point and axis in model space.
    pub output: DVec3,
    pub axis: DVec3,
    /// Approximate no-load speed (rpm) from the part data.
    pub rpm: f64,
    /// How fast its output turns now (rad/s about `axis`; 0: off).
    pub speed: f64,
    /// How far its output has turned since the last reset (rad about `axis`).
    pub angle: f64,
}

/// A joint that closes a loop (linkages) between bodies `a` and `b`, along `line`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Closure {
    pub a: BodyId,
    pub b: BodyId,
    pub line: Line3,
    pub kind: ClosureKind,
    /// A revolute joint on a planar loop: every joint on the loop turns about an axis within 1° of
    /// `line` or slides across it, so the loop moves in the plane and is only closed in it. Axes
    /// placed a fraction of a degree out of parallel then do not lock it. (Cylindrical joints keep
    /// their full rows: with in-plane rows only, Oval stalls where it used to run.)
    pub planar: bool,
    /// `b`'s end of a revolute joint being made ([`Mechanism::close_gap`]): its axis at rest,
    /// which the joint brings onto `line`. `None`: both ends are on `line` at rest.
    pub to: Option<Line3>,
    /// The joint's clearance (LDU): how far open it may stay before its loop binds, on top of
    /// [`BINDING`] (plan `sim-engine.md`, SE6). 0 until [`Mechanism::set_play`].
    pub play: f64,
}

/// The furthest a universal joint's cross centre may be off its shaft's turning axis and still
/// be held on that axis (LDU): parts placed with a little slop.
const SHAFT_SLOP: f64 = 2.0;

/// The point that holds a universal-joint end of `body`: its cross `center` moved onto the axis
/// its shaft turns about (the body's own, or that of what it is fixed to), where that axis runs
/// along the end's `axis` close by; else `center` itself.
fn on_shaft(bodies: &[Body], body: BodyId, center: DVec3, axis: DVec3) -> DVec3 {
    let mut x = &bodies[body as usize];
    while x.coord.is_none()
        && let Some(p) = x.parent
    {
        x = &bodies[p as usize];
    }
    let (Some(line), Some(_)) = (x.axis, x.coord) else { return center };
    let dir = line.dir.normalize();
    let on = line.point + dir * (center - line.point).dot(dir);
    if dir.dot(axis).abs() > PLANAR_COS && on.distance(center) <= SHAFT_SLOP { on } else { center }
}

/// Cosine of the largest angle between the axes of a planar loop (1°, like contacts).
const PLANAR_COS: f64 = 0.999_847_7;

/// How a body moves relative to its tree parent. `Turn`'s flag: it could also slide along the
/// axis (an axle in a round hole), which the tree ignores but a loop joint can use.
#[derive(Debug, Clone, Copy)]
enum Motion {
    Turn(Line3, bool),
    Slide(Line3),
}

/// A spring between two bodies (a shock absorber, plan `build-helpers.md` B2, decision 14; a
/// rubber band, plan `mechanism-coverage.md` phase 5): its length, from point `pa` on body `a`
/// round the `via` points to `pb` on body `b` (rest coordinates), is pulled back to `rest`. Without
/// [`Mechanism::spring_physics`] it is kinematic (no force, no mass), else it pulls with its
/// stiffness.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Spring {
    pub a: BodyId,
    pub b: BodyId,
    pub pa: DVec3,
    pub pb: DVec3,
    pub rest: f64,
    /// Its shortest length, fully in (LDU; 0: none known).
    pub min: f64,
    /// The points it wraps round between `pa` and `pb`, in order (a band round pegs).
    pub via: Vec<(BodyId, DVec3)>,
    /// Its own stiffness and damping (N/m, N·s/m); `None`: the shocks' ([`dynamics::SpringPhysics`]).
    pub rate: Option<(f64, f64)>,
    /// Pulls only (a rubber band): no force while it is no longer than `rest`.
    pub slack: bool,
    /// Past this length it is overstretched (LDU; 0: no limit).
    pub limit: f64,
    /// The graph parts it is anchored on, for messages (empty: its bodies').
    pub anchors: Vec<u32>,
    /// A steady push lengthening it (N; negative: pulling in), besides its stiffness: air in a
    /// pneumatic cylinder ([`air`]).
    pub push: f64,
}

impl Spring {
    /// How far it pulls from rest at length `len` (LDU): 0 while a band is slack.
    pub fn stretch(&self, len: f64) -> f64 {
        let off = len - self.rest;
        if self.slack && off < 0.0 { 0.0 } else { off }
    }

    /// Its points in order, each on its body: `pa`, the `via` points, `pb`.
    pub fn points(&self) -> impl Iterator<Item = (BodyId, DVec3)> + '_ {
        std::iter::once((self.a, self.pa)).chain(self.via.iter().copied()).chain(std::iter::once((self.b, self.pb)))
    }
}

/// An ideal driver: body `body` turns at `speed` rad/s relative to its parent, or, with a
/// `reference`, relative to that body about that axis (a motor's output against its housing,
/// wherever the spanning tree put the two).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Driver {
    pub body: BodyId,
    pub speed: f64,
    /// The body the speed is measured against and the axis (rest coordinates).
    pub reference: Option<(BodyId, DVec3)>,
}

#[derive(Debug, Clone)]
pub struct Mechanism {
    pub bodies: Vec<Body>,
    pub ground: BodyId,
    pub couplings: Vec<Coupling>,
    /// Gears on racks.
    pub racks: Vec<RackCoupling>,
    /// Joints that close a loop (linkages).
    pub closures: Vec<Closure>,
    /// Bodies on a closed linkage loop (informational).
    pub in_loop: Vec<bool>,
    /// Body of each coordinate.
    pub coord_body: Vec<BodyId>,
    /// Breadth-first order from the roots (parents before children).
    order: Vec<BodyId>,
    pub drivers: Vec<Driver>,
    pub q: Vec<f64>,
    pub qd: Vec<f64>,
    pub t: f64,
    /// Current transform of each body relative to its rest pose (model space).
    pub poses: Vec<DAffine3>,
    /// Where each tree root stands (identity: at rest). The frame stays put; a loose group (a
    /// root of its own) can be moved whole, as Connect does to bring it to a pin.
    pub root_poses: Vec<DAffine3>,
    pub islands: Vec<IslandReport>,
    /// Island of each coordinate.
    pub island_of: Vec<usize>,
    /// Per coordinate: its linkage (an id shared by the coordinates joints, gears and loops tie
    /// together, before contact stops join any). Live contacts within one are left out.
    pub(crate) linkage_of: Vec<usize>,
    /// Per coordinate: whether its linkage moves by its weight ([`Mechanism::weighted_body`]).
    pub(crate) weighted_coord: Vec<bool>,
    /// Per body, set by the model (`WEIGHT`): `Some(true)` it always has weight, `Some(false)`
    /// never; `None` (or past the end) only once something has moved it ([`Self::weighs`]).
    pub weight: Vec<Option<bool>>,
    /// Per body: moved by something other than its weight (a motor, air, a drag, what it hangs
    /// from) since the last reset, so gravity now pulls it.
    pub(crate) awake: Vec<bool>,
    /// The poses [`Self::awake`] was last checked against.
    pub(crate) wake_poses: Vec<DAffine3>,
    pub motors: Vec<MotorInfo>,
    pub unconnected_motors: Vec<UnconnectedMotor>,
    /// Universal joints (mesh indices) modelled as a 1:1 coupling because their ends' yokes are
    /// unknown or not at 90° in the model.
    pub ujoint_fallbacks: Vec<usize>,
    /// Travel limits (slides from engagement and part data, user overrides).
    pub limits: Vec<Limit>,
    /// The motors' speed as a share of their nominal speed: 1 runs them as rated, 0.5 at half
    /// speed, a negative value backwards ([`Mechanism::set_motor_scale`]).
    pub motor_scale: f64,
    /// Gears on arms that swing into mesh in one direction (one-way drives and reversers).
    pub swings: Vec<SwingGear>,
    /// Gears modelled apart that mesh when pressed together (a gear on a sprung lever).
    pub presses: Vec<press::PressMesh>,
    /// Driving rings that lock a clutch gear to their axle when pushed into it.
    pub shifts: Vec<DrivingRing>,
    /// Gears that mesh only while slid into each other (a gearbox's selector gear).
    pub sliding: Vec<SlidingMesh>,
    /// Chains moving their links along the path round their wheels.
    pub chains: Vec<ChainDrive>,
    /// Shock absorbers' springs: each pulls back towards its rest length wherever the joints
    /// and drives leave its length free.
    pub springs: Vec<Spring>,
    /// Linear actuators' screws ([`screw::ScrewCoupling`]), and whether each one's clutch slips
    /// now (at an end of its stroke with the input turning on).
    pub screws: Vec<screw::ScrewCoupling>,
    /// Cams and their followers ([`cam::Cam`]).
    pub cams: Vec<cam::Cam>,
    pub screw_slip: Vec<bool>,
    /// Per coupling: a slip clutch slipping now (gripping would have jammed its island this step).
    pub slipping: Vec<bool>,
    /// The torque a slip clutch slips at with Real motors (N·m; `None`: it slips only to save a
    /// jam).
    pub clutch_torque: Option<f64>,
    /// Per coupling: a slip clutch made to slip this step (the torque through it passes
    /// [`Mechanism::clutch_torque`]; the motor dynamics decide it).
    pub hold_slip: Vec<bool>,
    /// Per coupling: when (model time) a slip clutch last could not grip, while stepping. It slips
    /// on, without trying to grip, for a frame (1/60 s): a jammed drive would else be
    /// solved twice in every solve of every step.
    slip_tried: Vec<f64>,
    /// Whether [`Mechanism::step`] is running (the solves after a drag or an edit try to grip).
    stepping: bool,
    /// With masses and spring rates: the springs move as real springs ([`dynamics::SpringPhysics`]);
    /// without, each goes back to its rest length wherever nothing else decides it.
    pub spring_physics: Option<dynamics::SpringPhysics>,
    /// Forces from outside for the next steps (balls pushing on parts): the island dynamics step
    /// moves parts with weight by them ([`Mechanism::spring_physics`]).
    pub ext_forces: Vec<dynamics::ExtForce>,
    /// The step being taken (s) while its velocities are solved (0 otherwise: no time passes, so
    /// a spring keeps its momentum and no force acts).
    spring_dt: f64,
    /// The velocities before the current solve (what the springs' motion carries on from).
    qd_prev: Vec<f64>,
    /// Drive anyway: a linkage whose joints and gears cannot all hold (it binds) still moves,
    /// with the motion that comes closest, and loops that cannot close are left a little open
    /// instead of stopping it. The user's choice, for a model the solver cannot run exactly.
    pub force: bool,
    /// Bodies the chains pose and their descendants, parents first.
    flex_order: Vec<BodyId>,
    /// Pins and bare axles that stay with the part they sit in ([`still_pins`]): they have no
    /// joint of their own, and what is on them turns on them.
    pub still_pins: Vec<BodyId>,
    /// Frames of separate assemblies: groups with joints that reach neither the ground nor a
    /// chain. Each stands still on its own, so a small test rig runs without being attached to
    /// the model ([`frame_of`] picks it).
    pub frames: Vec<BodyId>,
    /// The model's collision proxies: with them, moving parts stop against the parts they touch
    /// ([`Mechanism::set_collider`]).
    pub collider: Option<Collider>,
    /// Contact stops now in force.
    pub stops: Vec<Stop>,
    /// How far item pairs overlapped after the last step (the contact check's memory).
    overlaps: std::collections::HashMap<(u32, u32), f64>,
    /// Per pair of collision items with stops: where the second stood, in the first's frame,
    /// when their stops were last measured ([`Mechanism::stop_contacts`]). A pair that has not
    /// moved against each other since keeps its stops.
    measured: std::collections::HashMap<(u32, u32), glam::DAffine3>,
    /// Collision item pairs whose step was cut right back while they already had stops: the
    /// solved motion fits their stops but not their shapes. The island is held there (jammed)
    /// until its motion moves the pair apart.
    pub(crate) wedged: Vec<(u32, u32)>,
    /// Pairs of collision items whose step was refused in the last step.
    pub(crate) refused_pairs: Vec<(u32, u32)>,
    /// Pairs of collision items that meet somewhere else than where they are nearest (teeth):
    /// their steps are shortened to the touch, not refused.
    pub(crate) rough: Vec<(u32, u32)>,
    /// The length of the step the contact stops were last measured after (s): a stop's gap may
    /// close in a step of that length.
    pub(crate) contact_dt: f64,
    /// How many steps were refused because parts ran into each other in them (plan
    /// `sim-engine.md`, SE8): the islands involved took that step again from where it started,
    /// with the contact in place.
    pub steps_refused: usize,
    /// How many steps were shortened (bisected) because a pair that already had its stops sank in.
    pub steps_shortened: usize,
    /// The floor the model stands on (plan `sim-engine.md`, SE9): its frame is free and has
    /// weight, and its wheels roll on the floor. `None`: the frame is fixed, as on a stand.
    pub floor: Option<floor::Floor>,
    /// The model's other assemblies that stand on the floor on wheels of their own (a second
    /// cart, a wagon): each a vehicle like the model's, rolling and keeping to the track.
    pub vehicles: Vec<floor::Floor>,
    /// The model asks for a floor but is left on its stand: these parts (graph parts) other than
    /// wheels touch the floor where it is built.
    pub floor_skids: Vec<u32>,
    /// The loose groups the model marks to rest on what is under them (plan `sim-engine.md`,
    /// SE10), and the discs and faces that can rest on each other.
    pub rest: rest::Rest,
    /// Stops placed for pairs about to meet, before they touched (`place_ahead`).
    pub stops_ahead: usize,
    /// The ball joints in the body tree. Balls that close a loop are closures
    /// ([`ClosureKind::Ball`]).
    pub ball_joints: Vec<BallJoint>,
    /// Per closure, the furthest open it has stayed after a step since the last reset (LDU):
    /// past [`BINDING`] and within its play, its loop is strained.
    pub strain: Vec<f64>,
    /// Springs stretched past their limit since the last reset (indices into `springs`, in the
    /// order they went past).
    pub overstretched: Vec<usize>,
    /// Strings ([`rope::Rope`]): each held to its length by a limit.
    pub ropes: Vec<rope::Rope>,
    /// The model's air ([`air::AirNet`]), when it has tubes on ports.
    pub air: Option<air::AirNet>,
}

/// The axis line (model space, at rest) of side `side` (0: `a`, 1: `b`) of a mesh: its gear,
/// worm or universal-joint feature's, or a ratio coupling's own.
fn mesh_axis(m: &kb_connect::GearMesh, parts: &[PartInst], side: usize) -> Option<Line3> {
    if let Some((a, b)) = m.axes {
        return Some(if side == 0 { a } else { b });
    }
    let (p, f) = if side == 0 { m.a } else { m.b };
    let part = parts.get(p as usize)?;
    match part.data.features.get(f as usize)? {
        FeatureR::Gear { center, axis, .. } | FeatureR::Worm { center, axis, .. } | FeatureR::UJoint { center, axis, .. } => {
            Some(Line3 { point: part.xform.transform_point3(*center), dir: (part.xform.matrix3 * *axis).normalize() })
        }
        FeatureR::Motor { .. }
        | FeatureR::UJointCross { .. }
        | FeatureR::JointLimit { .. }
        | FeatureR::Roller { .. }
        | FeatureR::Sprocket { .. }
        | FeatureR::Pulley { .. }
        | FeatureR::Rack { .. }
        | FeatureR::Telescope { .. }
        | FeatureR::DrivingRing { .. }
        | FeatureR::Clutch { .. }
        | FeatureR::Air { .. }
        | FeatureR::Electric { .. }
        | FeatureR::Track { .. } => None,
    }
}

/// Picks the ground body: most parts, ties broken by the number of joints to other bodies.
pub fn choose_ground(g: &ConnectivityGraph) -> BodyId {
    let mut links = vec![0usize; g.clusters.len()];
    for j in &g.joints {
        let (a, b) = (g.cluster_of[j.a as usize], g.cluster_of[j.b as usize]);
        if a != b {
            links[a as usize] += 1;
            links[b as usize] += 1;
        }
    }
    (0..g.clusters.len() as u32).max_by_key(|&c| (g.clusters[c as usize].parts.len(), links[c as usize])).unwrap_or(0)
}

/// The frame of a group of bodies joined to each other: one built with studs (bricks and plates
/// on each other: a wall, not a crank whose pins and arms happen to join more bodies), then the
/// body the most others are joined to (a beam holding axles), then one without gears or worms
/// (held still, a gear locks its whole train), then the one with the most connectors (in a closed
/// linkage every bar has two neighbours: the long beam with many holes, not a pin), then the most
/// parts.
fn frame_of(group: &[u32], adj: &[Vec<(u32, Motion)>], graph: &ConnectivityGraph, parts: &[PartInst]) -> u32 {
    let studded = |b: u32| {
        graph
            .contacts
            .iter()
            .any(|c| c.female_ci.is_none() && graph.cluster_of[c.male as usize] == b && graph.cluster_of[c.female as usize] == b)
    };
    let neighbours = |b: u32| {
        let mut v: Vec<u32> = adj[b as usize].iter().map(|&(c, _)| c).collect();
        v.sort_unstable();
        v.dedup();
        v.len()
    };
    let connectors =
        |b: u32| graph.clusters[b as usize].parts.iter().map(|&p| parts.get(p as usize).map_or(0, |x| x.data.conns.len())).sum::<usize>();
    let gearless = |b: u32| {
        !graph.clusters[b as usize].parts.iter().any(|&p| {
            parts
                .get(p as usize)
                .is_some_and(|x| x.data.features.iter().any(|f| matches!(f, FeatureR::Gear { .. } | FeatureR::Worm { .. })))
        })
    };
    group
        .iter()
        .copied()
        .max_by_key(|&b| (studded(b), neighbours(b), gearless(b), connectors(b), graph.clusters[b as usize].parts.len()))
        .unwrap_or(0)
}

/// Groups of bodies joined to each other (each body in one).
fn joined_groups(adj: &[Vec<(u32, Motion)>]) -> Vec<Vec<u32>> {
    let mut seen = vec![false; adj.len()];
    let mut out = Vec::new();
    for start in 0..adj.len() {
        if seen[start] {
            continue;
        }
        seen[start] = true;
        let mut group = vec![start as u32];
        let mut k = 0;
        while k < group.len() {
            for &(c, _) in &adj[group[k] as usize] {
                if !seen[c as usize] {
                    seen[c as usize] = true;
                    group.push(c);
                }
            }
            k += 1;
        }
        out.push(group);
    }
    out
}

/// Rotation by `angle` about the line `l` (rest coordinates).
fn rotation_about(l: &Line3, angle: f64) -> DAffine3 {
    DAffine3::from_translation(l.point) * DAffine3::from_quat(DQuat::from_axis_angle(l.dir, angle)) * DAffine3::from_translation(-l.point)
}

impl Mechanism {
    /// Builds the mechanism from a connectivity graph. `ground` defaults to the frame the graph's
    /// overrides name, else [`choose_ground`].
    pub fn build(graph: &ConnectivityGraph, parts: &[PartInst], ground: Option<BodyId>) -> Self {
        let n = graph.clusters.len();
        let named = ground.or(graph.ground);
        let mut is_link = vec![false; n];
        for c in graph.conveyors.iter().filter(|c| c.closed) {
            for &p in &c.links {
                is_link[graph.cluster_of[p as usize] as usize] = true;
            }
        }
        // Joints between bodies: one revolute axis or one slide per touching pair. Two chain links'
        // hinge is left to the chain, which moves every link along its path (links whose part
        // data joins them to each other would otherwise hang from one link as a rigid string).
        let mut adj: Vec<Vec<(u32, Motion)>> = vec![Vec::new(); n];
        for &(a, b, kind) in &graph.relations {
            if is_link[a as usize] && is_link[b as usize] {
                continue;
            }
            let m = match kind {
                JointKind::Revolute { axis, slides, .. } => Motion::Turn(axis, slides),
                JointKind::Prismatic { axis } => Motion::Slide(axis),
                JointKind::Rigid => continue,
            };
            adj[a as usize].push((b, m));
            adj[b as usize].push((a, m));
        }

        // Spanning tree: BFS from ground, then from any body not yet reached (floating roots).
        // Joints that could also slide (axles in round holes) are taken last, so in a loop they
        // become the loop joint and keep their slide (a crank driving a part along an axle).
        let mut bodies: Vec<Body> = graph
            .clusters
            .iter()
            .map(|c| Body {
                parts: c.parts.clone(),
                parent: None,
                coord: None,
                axis: None,
                slide: None,
                slides: false,
                slide_coord: None,
                center: c.parts.iter().map(|&p| parts[p as usize].xform.translation).sum::<DVec3>() / c.parts.len().max(1) as f64,
                grounded: false,
                assumed: false,
                swing: None,
            })
            .collect();
        let mut visited = vec![false; n];
        let mut order = Vec::with_capacity(n);
        // The ground: the frame the overrides name, else the frame of the assembly with the
        // largest body in it (a beam holding axles, not the largest gear on one of them).
        let ground = named.unwrap_or_else(|| {
            // On track, the vehicle (what the wheels are on) is the model, not the track.
            let big = match graph.floor.as_ref().filter(|f| !f.track_parts.is_empty()).and_then(|f| f.wheels.first()) {
                Some(w) => graph.cluster_of[w.part as usize],
                None => choose_ground(graph),
            };
            joined_groups(&adj)
                .into_iter()
                .find(|g| g.contains(&big))
                .map(|g| g.into_iter().filter(|&b| !is_link[b as usize]).collect::<Vec<u32>>())
                .filter(|g| !g.is_empty())
                .map_or(big, |g| frame_of(&g, &adj, graph, parts))
        });
        // No bodies at all (every part missing or without data): no tree, and no ground to start from.
        // Chain links before other bodies: a link is the root of what hangs on it (pins,
        // telescopes, paddles), so the chain can move it (`chain::drives` takes free roots).
        let mut roots: Vec<u32> = if n > 0 { vec![ground] } else { Vec::new() };
        // Separate assemblies (joints, no chain link, apart from the ground) stand on frames of
        // their own; a part joined to nothing stays loose.
        // (One marked to rest has the marked part's body as its root: that is what its root
        // joint carries.)
        let marked: Vec<u32> = graph.rest.iter().flat_map(|r| &r.parts).map(|&p| graph.cluster_of[p as usize]).collect();
        let mut frames: Vec<u32> = joined_groups(&adj)
            .into_iter()
            .filter(|g| g.len() > 1 && !g.contains(&ground) && !g.iter().any(|&b| is_link[b as usize]))
            .map(|g| g.iter().copied().find(|b| marked.contains(b)).unwrap_or_else(|| frame_of(&g, &adj, graph, parts)))
            .collect();
        roots.extend((0..n as u32).filter(|&b| b != ground && is_link[b as usize]));
        roots.extend(frames.iter().copied());
        roots.extend((0..n as u32).filter(|&b| b != ground && !is_link[b as usize]));
        for root in roots {
            if visited[root as usize] {
                continue;
            }
            let grounded = root == ground || frames.contains(&root);
            visited[root as usize] = true;
            bodies[root as usize].grounded = grounded;
            order.push(root);
            let mut queue = VecDeque::from([root]);
            let mut later: VecDeque<(u32, u32, Motion)> = VecDeque::new();
            loop {
                let next = match queue.pop_front() {
                    Some(b) => {
                        for &(c, l) in &adj[b as usize] {
                            if matches!(l, Motion::Turn(_, true)) {
                                later.push_back((b, c, l));
                            } else if !visited[c as usize] {
                                attach(&mut bodies, &mut visited, &mut order, b, c, l, grounded);
                                queue.push_back(c);
                            }
                        }
                        continue;
                    }
                    None => later.pop_front(),
                };
                let Some((b, c, l)) = next else { break };
                if !visited[c as usize] {
                    attach(&mut bodies, &mut visited, &mut order, b, c, l, grounded);
                    queue.push_back(c);
                }
            }
        }

        // Ball joints (plan `sim-engine.md`, SE7). A body nothing else holds (a steering link
        // between two balls: the root of a tree of its own) hangs on its ball: three turns in a
        // row through the ball's centre, the first two on bodies without parts. A ball between
        // bodies already in one tree closes a loop (below). Constant-velocity joints are left to
        // their mesh; a ball of a body that is not its tree's root is left as it was (it holds
        // nothing).
        let mut ball_joints: Vec<BallJoint> = Vec::new();
        let mut ball_loops: Vec<usize> = Vec::new();
        {
            let cl = |p: u32| graph.cluster_of[p as usize];
            let mut pending: Vec<usize> = (0..graph.balls.len())
                .filter(|&i| {
                    let b = &graph.balls[i];
                    // (Nor the ball at the heart of a universal joint: its mesh holds the two ends.)
                    let jointed = graph.meshes.iter().any(|m| {
                        let ends = (cl(m.a.0), cl(m.b.0));
                        matches!(m.kind, kb_connect::MeshKind::UJoint | kb_connect::MeshKind::Cv)
                            && (ends == (cl(b.male), cl(b.female)) || ends == (cl(b.female), cl(b.male)))
                    });
                    b.cv.is_none()
                        && !jointed
                        && cl(b.male) != cl(b.female)
                        && !is_link[cl(b.male) as usize]
                        && !is_link[cl(b.female) as usize]
                })
                .collect();
            loop {
                let mut progress = false;
                let mut left = Vec::new();
                for &i in &pending {
                    let ball = &graph.balls[i];
                    let (x, y) = (cl(ball.male), cl(ball.female));
                    let root_of = |bodies: &[Body], mut z: u32| {
                        while let Some(p) = bodies[z as usize].parent {
                            z = p;
                        }
                        z
                    };
                    let (rx, ry) = (root_of(&bodies, x), root_of(&bodies, y));
                    if rx == ry {
                        ball_loops.push(i);
                        progress = true;
                        continue;
                    }
                    // The side that is its own tree's root and stands on nothing hangs on the other.
                    let free = |r: u32, z: u32| r == z && !bodies[r as usize].grounded;
                    let (p, c) = if free(ry, y) {
                        (x, y)
                    } else if free(rx, x) {
                        (y, x)
                    } else {
                        left.push(i);
                        continue;
                    };
                    // The stem: from the ball's part to the ball.
                    let stem = (ball.center - parts[ball.male as usize].xform.translation).try_normalize().unwrap_or(DVec3::Z);
                    let t1 = stem.any_orthonormal_vector();
                    let t2 = stem.cross(t1);
                    // The stem is fixed in the ball's part: the turn about it comes next to that
                    // part, the tilts next to the socket's.
                    let ball_holds = p == x;
                    let (a1, a2, a3) = if ball_holds { (stem, t1, t2) } else { (t1, t2, stem) };
                    let helper = |parent: u32, dir: DVec3| Body {
                        parts: Vec::new(),
                        parent: Some(parent),
                        coord: None,
                        axis: Some(Line3 { point: ball.center, dir }),
                        slide: None,
                        slides: false,
                        slide_coord: None,
                        center: ball.center,
                        grounded: false,
                        assumed: false,
                        swing: None,
                    };
                    let v1 = bodies.len() as u32;
                    bodies.push(helper(p, a1));
                    bodies.push(helper(v1, a2));
                    let body = &mut bodies[c as usize];
                    body.parent = Some(v1 + 1);
                    body.axis = Some(Line3 { point: ball.center, dir: a3 });
                    let tilt = if ball_holds { (v1 + 1, c) } else { (v1, v1 + 1) };
                    ball_joints.push(BallJoint {
                        parent: p,
                        child: c,
                        swing: (v1, v1 + 1),
                        tilt,
                        center: ball.center,
                        parts: (ball.male, ball.female),
                    });
                    progress = true;
                }
                pending = left;
                if !progress || pending.is_empty() {
                    break;
                }
            }
            if !ball_joints.is_empty() {
                // Parents before children again, and what hangs on a ball stands on what holds it.
                let depth = |bodies: &[Body], mut z: u32| {
                    let mut d = 0;
                    while let Some(p) = bodies[z as usize].parent {
                        z = p;
                        d += 1;
                    }
                    d
                };
                order.extend(n as u32..bodies.len() as u32);
                order.sort_by_key(|&b| depth(&bodies, b));
                for &b in &order {
                    if let Some(p) = bodies[b as usize].parent {
                        bodies[b as usize].grounded = bodies[p as usize].grounded;
                    }
                }
            }
        }
        // A model on a floor (plan `sim-engine.md`, SE9): its frame hangs on a root joint of six
        // coordinates under a world body, unless something other than a wheel touches the floor.
        let (mut floor, mut floor_skids, mut root_slides) = (None, Vec::new(), Vec::new());
        if let Some(spec) = graph.floor.as_ref().filter(|_| n > 0) {
            match floor::stand(&mut bodies, &mut order, ground, spec, parts, &graph.cluster_of) {
                Ok((f, slides)) => (floor, root_slides) = (Some(f), slides),
                Err(skids) => floor_skids = skids,
            }
        }
        // So does each separate assembly on wheels of its own: it no longer stands still on its
        // frame. (One with no wheel down on the floor, or with parts other than wheels at it,
        // stays on its frame.)
        let mut vehicles = Vec::new();
        if let Some(spec) = graph.floor.as_ref().filter(|_| floor.is_some()) {
            let down: Vec<BodyId> = frames.iter().copied().filter(|&r| floor::touches(&bodies, r, spec, &graph.cluster_of)).collect();
            for root in down {
                if let Ok((f, slides)) = floor::stand(&mut bodies, &mut order, root, spec, parts, &graph.cluster_of) {
                    vehicles.push(f);
                    root_slides.extend(slides);
                }
            }
            frames.retain(|r| !vehicles.iter().any(|v: &floor::Floor| v.chain.last() == Some(r)));
        }
        // Loose groups marked to rest (SE10) hang on root joints of their own.
        let mut rest = rest::Rest::default();
        if let Some(spec) = graph.rest.as_ref().filter(|_| n > 0) {
            let (r, slides) = rest::build(&mut bodies, &mut order, ground, spec, parts, &graph.cluster_of);
            rest = r;
            root_slides.extend(slides);
            // They stand on no frame of their own.
            frames.retain(|f| !rest.groups.iter().any(|g| g.root == *f));
        }
        let n = bodies.len();

        // Floating bodies whose gears (or universal-joint ends) mesh with mounted trains turn about
        // that gear's axis.
        loop {
            let mut promoted = false;
            for m in &graph.meshes {
                for ((p_float, f_float), (p_other, _)) in [(m.a, m.b), (m.b, m.a)] {
                    let (fb, ob) = (graph.cluster_of[p_float as usize], graph.cluster_of[p_other as usize]);
                    let floating = |b: u32| bodies[b as usize].parent.is_none() && !bodies[b as usize].grounded;
                    if fb == ob || !floating(fb) || floating(ob) {
                        continue;
                    }
                    let side = if (p_float, f_float) == m.a { 0 } else { 1 };
                    let Some(line) = mesh_axis(m, parts, side) else { continue };
                    let body = &mut bodies[fb as usize];
                    body.parent = Some(ground);
                    body.axis = Some(line);
                    body.grounded = true;
                    body.assumed = true;
                    // Its subtree is now grounded too.
                    let mut stack = vec![fb];
                    while let Some(x) = stack.pop() {
                        for (y, b) in bodies.iter_mut().enumerate() {
                            if b.parent == Some(x) && !b.grounded {
                                b.grounded = true;
                                stack.push(y as u32);
                            }
                        }
                    }
                    promoted = true;
                }
            }
            if !promoted {
                break;
            }
        }

        // Joint lines on one body a hair apart ([`SAME_AXIS`]) are one axis: a shaft in bearings
        // placed a little apart (0.1 LDU in BasketBall_shooter's gearbox), or two axles in a joiner
        // 0.02 LDU apart. Each body's joints take the first such line (its own axis, else its first
        // child's), so the shaft turns about one line and does not wobble in its other bearings,
        // which would bind the loop they close.
        let mut axes: Vec<Vec<Line3>> = bodies.iter().map(|b| b.axis.into_iter().collect()).collect();
        for &c in &order {
            let (Some(p), Some(l)) = (bodies[c as usize].parent, bodies[c as usize].axis) else { continue };
            let snapped = on_axis(&axes, p, p, l);
            if snapped == l {
                axes[p as usize].push(l);
            }
            bodies[c as usize].axis = Some(snapped);
            axes[c as usize] = vec![snapped];
        }

        // Every relation that is not a tree edge closes a loop.
        let mut closures = Vec::new();
        for &(a, b, kind) in &graph.relations {
            let tree = bodies[a as usize].parent == Some(b) || bodies[b as usize].parent == Some(a);
            let (line, kind) = match kind {
                JointKind::Revolute { axis, slides: false, .. } => (axis, ClosureKind::Revolute),
                JointKind::Revolute { axis, slides: true, .. } => (axis, ClosureKind::Cylindrical),
                JointKind::Prismatic { axis } => (axis, ClosureKind::Slide),
                JointKind::Rigid => continue,
            };
            // A loop whose joints all turn about (or slide along) one line (an axle in several
            // bearings, a hinge on two coaxial pins, a beam riding on the axle it carries)
            // constrains nothing; model-coordinate noise would make it bind.
            let along =
                |x: &Body| x.axis.is_some_and(|l| l.same_as(&line, 0.5)) || x.slide.is_some_and(|d| d.dot(line.dir).abs() > 0.999_847_7);
            let path = path_between(&bodies, a, b);
            let coaxial = kind != ClosureKind::Slide && path.iter().all(|&x| along(&bodies[x as usize]));
            // Planar: every joint on the loop turns about a parallel axis or slides across it.
            let in_plane = |x: &Body| {
                x.axis.is_none_or(|l| l.dir.dot(line.dir).abs() > PLANAR_COS) && x.slide.is_none_or(|d| d.dot(line.dir).abs() < 0.0175)
            };
            let planar = kind == ClosureKind::Revolute && path.iter().all(|&x| in_plane(&bodies[x as usize]));
            if !tree && !coaxial {
                let line = if kind == ClosureKind::Slide { line } else { on_axis(&axes, a, b, line) };
                closures.push(Closure { a, b, line, kind, planar, to: None, play: 0.0 });
            }
        }
        // Balls between bodies of one tree close a loop: the ball's centre stays one point.
        for &i in &ball_loops {
            let ball = &graph.balls[i];
            let (a, b) = (graph.cluster_of[ball.male as usize], graph.cluster_of[ball.female as usize]);
            closures.push(Closure {
                a,
                b,
                line: Line3 { point: ball.center, dir: DVec3::Z },
                kind: ClosureKind::Ball,
                planar: false,
                to: None,
                play: 0.0,
            });
        }
        // Rollers in channels (scotch yokes) close a loop through the channel's body.
        for ch in &graph.channels {
            let (a, b) = (graph.cluster_of[ch.sides.0 as usize], graph.cluster_of[ch.roller as usize]);
            if a != b {
                closures.push(Closure {
                    a,
                    b,
                    line: ch.axis,
                    kind: ClosureKind::Channel { normal: ch.normal },
                    planar: false,
                    to: None,
                    play: 0.0,
                });
            }
        }
        let on_loops = |closures: &[Closure]| {
            let mut in_loop = vec![false; n];
            for c in closures {
                for x in path_between(&bodies, c.a, c.b) {
                    in_loop[x as usize] = true;
                }
            }
            in_loop
        };
        let in_loop_before = on_loops(&closures);
        // A body on a loop held between frame parts on two opposite sides (a stepper's lifter
        // on two parallel cranks, between the bricks beside it) slides along them only: in the
        // plane its joint turns in, across the faces' normal. So does the free end of a chain (a
        // piston block on its rod, on a crank, in its opening): it carries nothing. Not a body
        // turning on a frame shaft (a crank or gear whose box fits between two beams still turns).
        let carries = |x: BodyId| bodies.iter().any(|o| o.parent == Some(x));
        for gd in &graph.guides {
            let moving = match gd.bodies {
                (x, y) if y == ground => x,
                (x, y) if x == ground => y,
                _ => continue,
            };
            let b = &bodies[moving as usize];
            let Some(axis) = b.axis else { continue };
            if !(in_loop_before[moving as usize] || !carries(moving)) || !b.grounded || b.parent == Some(ground) {
                continue;
            }
            let dir = axis.dir.cross(gd.normal);
            if dir.length() < 0.5 {
                continue;
            }
            let line = Line3 { point: b.center, dir: dir.normalize() };
            closures.push(Closure { a: ground, b: moving, line, kind: ClosureKind::Slide, planar: false, to: None, play: 0.0 });
        }
        let in_loop = on_loops(&closures);

        // Slides between a gear and its rack: the rack (or the gear) moves along them.
        let mut on_rack = vec![false; bodies.len()];
        for r in &graph.racks {
            for x in path_between(&bodies, graph.cluster_of[r.gear.0 as usize], graph.cluster_of[r.racks[0].0 as usize]) {
                on_rack[x as usize] = true;
            }
        }

        // A slide with stroke data (a shock's rod in its cylinder) can move on its own: its spring
        // returns it.
        let has_stroke = |b: BodyId| {
            bodies[b as usize]
                .parts
                .iter()
                .any(|&p| parts[p as usize].data.features.iter().any(|f| matches!(f, FeatureR::JointLimit { .. })))
        };
        // So can one an override forces (a shock's rod in its cylinder, whatever its pieces; a hand
        // pump's free knob). A joint is between parts: their bodies.
        let forced_slide = |b: BodyId, p: BodyId| {
            graph.joints.iter().any(|j| {
                let ends = (graph.cluster_of[j.a as usize], graph.cluster_of[j.b as usize]);
                matches!(j.source, kb_connect::JointSource::Forced { .. })
                    && matches!(j.kind, JointKind::Prismatic { .. })
                    && (ends == (b, p) || ends == (p, b))
            })
        };
        let mut stroke: Vec<bool> = bodies
            .iter()
            .enumerate()
            .map(|(b, body)| {
                body.slide.is_some()
                    && (has_stroke(b as BodyId) || body.parent.is_some_and(|p| has_stroke(p) || forced_slide(b as BodyId, p)))
            })
            .collect();
        // So do the slides of a floor's root joint.
        for &b in &root_slides {
            stroke[b as usize] = true;
        }
        // And one a saved cam pushes (a carriage on two axles a chain's link shoves along): it
        // stays where the cam leaves it.
        for &p in &graph.cam_followers {
            let b = graph.cluster_of[p as usize];
            if bodies[b as usize].slide.is_some() {
                stroke[b as usize] = true;
            }
        }
        // Pins and bare axles stay with what they sit in: what is on them turns on them.
        // Such a pin is a fixed leaf of its parent, and what hung on it hangs on that parent (the
        // joints' lines are in rest coordinates, so they stand as they are): to everything that
        // asks what a part is joined to, the pin is part of what it sits in.
        let still_pins = still_pins(&bodies, graph, parts, &on_rack);
        let mut is_still = vec![false; bodies.len()];
        let mut in_loop = in_loop;
        for &b in &still_pins {
            is_still[b as usize] = true;
            bodies[b as usize].axis = None;
            in_loop[b as usize] = false;
        }
        // Parents come first in `order`, so a still pin's own parent is settled when its
        // children are reached (a pin in a pin hangs on what the first sits in).
        for &c in &order {
            if let Some(p) = bodies[c as usize].parent.filter(|&p| is_still[p as usize]) {
                bodies[c as usize].parent = bodies[p as usize].parent;
            }
        }
        // Coordinates: every revolute joint, and the slides on a loop or a rack, or with a stroke.
        let mut coord_body = Vec::new();
        for &b in &order {
            let body = &mut bodies[b as usize];
            let slides = in_loop[b as usize] || (body.slide.is_some() && (on_rack[b as usize] || stroke[b as usize]));
            if body.parent.is_some() && (body.axis.is_some() || slides) && !is_still[b as usize] {
                body.coord = Some(coord_body.len());
                coord_body.push(b);
                if body.axis.is_some() && body.slides && in_loop[b as usize] {
                    body.slide_coord = Some(coord_body.len());
                    coord_body.push(b);
                }
            }
        }

        // Universal joints with known yokes at 90° become Cardan loop joints (exact speed ripple);
        // the others stay 1:1 couplings below.
        let mut cardan = vec![false; graph.meshes.len()];
        let mut ujoint_fallbacks = Vec::new();
        for (mi, m) in graph.meshes.iter().enumerate() {
            if m.kind != kb_connect::MeshKind::UJoint {
                continue;
            }
            let end = |p: u32, f: u32| match &parts[p as usize].data.features[f as usize] {
                FeatureR::UJoint { center, axis, yoke, .. } => {
                    let x = &parts[p as usize].xform;
                    Some((x.transform_point3(*center), (x.matrix3 * *axis).normalize(), (x.matrix3 * *yoke).normalize_or_zero()))
                }
                _ => None,
            };
            let (Some((center, axis_a, yoke_a)), Some((_, axis_b, yoke_b))) = (end(m.a.0, m.a.1), end(m.b.0, m.b.1)) else { continue };
            let (a, b) = (graph.cluster_of[m.a.0 as usize], graph.cluster_of[m.b.0 as usize]);
            if yoke_a == DVec3::ZERO || yoke_b == DVec3::ZERO || yoke_a.dot(yoke_b).abs() > 0.02 || a == b {
                ujoint_fallbacks.push(mi);
                continue;
            }
            cardan[mi] = true;
            let at_a = on_shaft(&bodies, a, center, axis_a);
            let at_b = on_shaft(&bodies, b, center, axis_b);
            closures.push(Closure {
                a,
                b,
                line: Line3 { point: center, dir: axis_a },
                kind: ClosureKind::Cardan { yoke_a, yoke_b, at_a, at_b },
                planar: false,
                to: None,
                play: 0.0,
            });
        }

        // Gear meshes → couplings between bodies.
        let couplings = graph
            .meshes
            .iter()
            .enumerate()
            .filter(|&(mi, _)| !cardan[mi])
            .filter_map(|(mi, m)| {
                let (pa, pb) = (m.a.0 as usize, m.b.0 as usize);
                let (a, b) = (graph.cluster_of[pa], graph.cluster_of[pb]);
                let (Some(a_line), Some(b_line)) = (mesh_axis(m, parts, 0), mesh_axis(m, parts, 1)) else { return None };
                (a != b).then(|| {
                    let (carrier, carrier_exact) = find_carrier(&bodies, &closures, a, &a_line, b, &b_line);
                    Coupling {
                        mesh: mi,
                        a,
                        b,
                        a_axis: a_line.dir,
                        b_axis: b_line.dir,
                        a_line,
                        b_line,
                        ratio: m.ratio,
                        carrier,
                        carrier_exact,
                        worm: m.kind == kb_connect::MeshKind::Worm,
                        clutch: m.kind == kb_connect::MeshKind::Clutch,
                    }
                })
            })
            .collect();

        // Gears on racks → rolling rows between the gear's body and the rack's.
        let racks = graph
            .racks
            .iter()
            .enumerate()
            .filter_map(|(mi, r)| {
                let (gear, rack) = (graph.cluster_of[r.gear.0 as usize], graph.cluster_of[r.racks[0].0 as usize]);
                let p = parts.get(r.gear.0 as usize)?;
                let FeatureR::Gear { center, axis, pitch_radius, .. } = p.data.features.get(r.gear.1 as usize)? else { return None };
                let center = p.xform.transform_point3(*center);
                (gear != rack).then(|| RackCoupling {
                    mesh: mi,
                    gear,
                    rack,
                    center,
                    axis: (p.xform.matrix3 * *axis).normalize(),
                    radius: *pitch_radius,
                    line: r.line,
                    normal: r.normal,
                    length: r.length,
                    gap: (center - r.line.point).dot(r.normal) - pitch_radius,
                    holds: true,
                })
            })
            .collect();

        // Motors: the revolute joint through each output point connects housing and output body.
        let mut motors = Vec::new();
        let mut unconnected_motors = Vec::new();
        for (pi, p) in parts.iter().enumerate() {
            for f in &p.data.features {
                let FeatureR::Motor { model, outputs, rpm, .. } = f else { continue };
                let housing = graph.cluster_of[pi];
                let found_before = motors.len();
                for out in outputs {
                    let w = p.xform.transform_point3(*out);
                    // The spinning connector gives the output axis.
                    let out_axis = p.data.conns.iter().find(|c| c.spins).map(|c| (p.xform.matrix3 * c.axis).normalize());
                    for j in graph.joints_of(pi as u32) {
                        let JointKind::Revolute { axis, .. } = j.kind else { continue };
                        // Along the output: a pin across the housing can pass through the output
                        // point too (an XL motor's front pin holes), and the motor does not turn it.
                        if out_axis.is_some_and(|o| o.dot(axis.dir).abs() < 0.99) {
                            continue;
                        }
                        // An axle a little off the output's axis is still in it: the joint is on
                        // the axle's line, up to `kb_connect`'s near-miss distance away.
                        let near = if out_axis.is_some() { 3.1 } else { 1.0 };
                        if (w - axis.point).reject_from(axis.dir).length() > near {
                            continue;
                        }
                        let other = graph.cluster_of[if j.a == pi as u32 { j.b } else { j.a } as usize];
                        if other != housing && !motors.iter().any(|m: &MotorInfo| m.output == other) {
                            motors.push(MotorInfo {
                                part: pi as u32,
                                model: model.to_string(),
                                housing,
                                output: other,
                                axis: axis.dir,
                                rpm: *rpm,
                            });
                        }
                    }
                }
                // Nothing in any of its outputs (a motor with a hole through it has two, one
                // each side): the motor is there once, at its first.
                if let Some(out) = outputs.first()
                    && motors.len() == found_before
                    && !motors.iter().any(|m| m.part == pi as u32)
                {
                    // The spinning connector gives the output axis.
                    let axis = p.data.conns.iter().find(|c| c.spins).map_or(DVec3::Z, |c| c.axis);
                    unconnected_motors.push(UnconnectedMotor {
                        part: pi as u32,
                        model: model.to_string(),
                        output: p.xform.transform_point3(*out),
                        axis: (p.xform.matrix3 * axis).normalize(),
                        rpm: *rpm,
                        speed: 0.0,
                        angle: 0.0,
                    });
                }
            }
        }

        for f in floor.iter_mut().chain(&mut vehicles) {
            f.root = f.chain.iter().filter_map(|&b| bodies[b as usize].coord).collect();
        }
        for g in &mut rest.groups {
            g.coords = g.chain.iter().filter_map(|&b| bodies[b as usize].coord).collect();
        }
        let coords = coord_body.len();
        let mut m = Self {
            bodies,
            ground,
            couplings,
            racks,
            closures,
            in_loop,
            coord_body,
            order,
            drivers: Vec::new(),
            q: vec![0.0; coords],
            qd: vec![0.0; coords],
            t: 0.0,
            poses: vec![DAffine3::IDENTITY; n],
            root_poses: vec![DAffine3::IDENTITY; n],
            islands: Vec::new(),
            island_of: Vec::new(),
            motors,
            unconnected_motors,
            ujoint_fallbacks,
            limits: Vec::new(),
            motor_scale: 1.0,
            swings: Vec::new(),
            presses: Vec::new(),
            shifts: Vec::new(),
            sliding: Vec::new(),
            chains: Vec::new(),
            springs: Vec::new(),
            screws: Vec::new(),
            cams: Vec::new(),
            screw_slip: Vec::new(),
            slipping: Vec::new(),
            clutch_torque: None,
            hold_slip: Vec::new(),
            slip_tried: Vec::new(),
            stepping: false,
            spring_physics: None,
            ext_forces: Vec::new(),
            linkage_of: Vec::new(),
            weighted_coord: Vec::new(),
            weight: Vec::new(),
            awake: Vec::new(),
            wake_poses: Vec::new(),
            spring_dt: 0.0,
            qd_prev: Vec::new(),
            flex_order: Vec::new(),
            still_pins,
            frames,
            force: false,
            collider: None,
            stops: Vec::new(),
            overlaps: std::collections::HashMap::new(),
            measured: std::collections::HashMap::new(),
            wedged: Vec::new(),
            refused_pairs: Vec::new(),
            rough: Vec::new(),
            contact_dt: 1.0 / 240.0,
            steps_refused: 0,
            steps_shortened: 0,
            stops_ahead: 0,
            floor,
            vehicles,
            floor_skids,
            rest,
            ball_joints,
            strain: Vec::new(),
            overstretched: Vec::new(),
            ropes: Vec::new(),
            air: None,
        };
        // Swing gears; meshes between a planet and its targets (an arm modelled in mesh) are theirs.
        let (mut swings, handed) = swing::detect(&m, graph, parts);
        if !handed.is_empty() {
            let kept: Vec<usize> = (0..m.couplings.len()).filter(|ci| !handed.contains(ci)).collect();
            m.couplings = kept.iter().map(|&ci| m.couplings[ci]).collect();
            for s in &mut swings {
                s.sun_coupling = kept.iter().position(|&ci| ci == s.sun_coupling).expect("the sun mesh is kept");
            }
        }
        m.swings = swings;
        m.find_slide_limits(graph, parts);
        press::detect(&mut m, graph, parts);
        let shifts = shift::detect(&mut m, graph, parts);
        m.shifts = shifts;
        // Gears that slide into and out of mesh.
        m.sliding = sliding::detect(&m, graph, parts);
        m.chains = chain::drives(&m, graph, parts);
        m.flex_order = chain::flex_order(&m, &m.order);
        m.rebuild_islands();
        m
    }

    /// Sets (or replaces) the ideal driver on `body`. Bodies without a coordinate cannot be driven.
    /// The body a drive without motors turns (the report's and the export's `auto` drive): a
    /// gear of the largest train that can turn (of equals, the one with more joints, then
    /// the first in the file). Where a linkage joins two runs of gears into one
    /// island (a crank on one swinging a shaft of the other), the longer run is the drive: the
    /// other has dead points as the crank goes round. Of that run's gears, one with the fewest
    /// moving bodies between it and the frame, and of those the one that turns fastest: the end
    /// of the train a motor would be on.
    pub fn test_drive_body(&self) -> Option<BodyId> {
        // Of trains of the same length, the one with more joints, then the one whose gears
        // come first in the file: nothing here hangs on the order the islands are found in.
        let train = self
            .islands
            .iter()
            .filter(|i| !i.couplings.is_empty() && i.free_dof > 0)
            .max_by_key(|i| (i.couplings.len(), i.coords.len(), std::cmp::Reverse(i.couplings.iter().copied().min())))?;
        let moving_above = |mut b: BodyId| {
            let mut n = 0;
            while let Some(p) = self.bodies[b as usize].parent {
                n += usize::from(self.bodies[p as usize].coord.is_some() || self.bodies[p as usize].slide_coord.is_some());
                b = p;
            }
            n
        };
        // The runs of gears that mesh with each other, each gear with its speed against the
        // run's first (carriers taken as still). The longest run, the first of equals.
        let mut left: Vec<usize> = train.couplings.clone();
        let mut run: Vec<usize> = Vec::new();
        let mut speed: std::collections::HashMap<BodyId, f64> = std::collections::HashMap::new();
        while !left.is_empty() {
            let mut here = vec![left.remove(0)];
            let mut found: std::collections::HashMap<BodyId, f64> = std::collections::HashMap::new();
            found.insert(self.couplings[here[0]].a, 1.0);
            found.insert(self.couplings[here[0]].b, self.couplings[here[0]].ratio.abs());
            loop {
                let before = here.len();
                left.retain(|&ci| {
                    let c = &self.couplings[ci];
                    match (found.get(&c.a).copied(), found.get(&c.b).copied()) {
                        (None, None) => return true,
                        (Some(s), None) => {
                            found.insert(c.b, (s * c.ratio).abs());
                        }
                        (None, Some(s)) => {
                            found.insert(c.a, if c.ratio.abs() > 1e-9 { (s / c.ratio).abs() } else { 0.0 });
                        }
                        (Some(_), Some(_)) => {}
                    }
                    here.push(ci);
                    false
                });
                if here.len() == before {
                    break;
                }
            }
            if here.len() > run.len() {
                (run, speed) = (here, found);
            }
        }
        let gears: Vec<BodyId> = run
            .iter()
            .flat_map(|&c| [self.couplings[c].a, self.couplings[c].b])
            .filter(|&b| self.bodies[b as usize].coord.is_some())
            .collect();
        let least = gears.iter().map(|&b| moving_above(b)).min()?;
        // The first of the fastest: a tie keeps the gear the train lists first.
        let mut best: Option<(BodyId, f64)> = None;
        for &b in gears.iter().filter(|&&b| moving_above(b) == least) {
            let s = speed.get(&b).copied().unwrap_or(0.0);
            if best.is_none_or(|(_, t)| s > t * (1.0 + 1e-9)) {
                best = Some((b, s));
            }
        }
        best.map(|(b, _)| b)
    }

    pub fn set_driver(&mut self, body: BodyId, speed: f64) -> bool {
        if self.bodies[body as usize].coord.is_none() {
            return false;
        }
        match self.drivers.iter_mut().find(|d| d.body == body) {
            Some(d) => *d = Driver { body, speed, reference: None },
            None => self.drivers.push(Driver { body, speed, reference: None }),
        }
        self.rebuild_islands();
        true
    }

    pub fn remove_driver(&mut self, body: BodyId) {
        self.drivers.retain(|d| d.body != body);
        self.rebuild_islands();
    }

    /// Keeps only the couplings `keep` says yes to. What numbers couplings follows them (the
    /// clutches' slip, the swing gears' sun meshes; a swing whose sun goes goes with it), and
    /// the islands are found again: they hold coupling numbers, and anything that solves with
    /// the old ones reads the wrong mesh or past the end.
    pub fn retain_couplings(&mut self, mut keep: impl FnMut(&Coupling) -> bool) {
        let kept: Vec<usize> = (0..self.couplings.len()).filter(|&ci| keep(&self.couplings[ci])).collect();
        if kept.len() == self.couplings.len() {
            return;
        }
        let new_of = |ci: usize| kept.iter().position(|&k| k == ci);
        let follow = |v: &[bool]| -> Vec<bool> {
            if v.is_empty() { Vec::new() } else { kept.iter().map(|&ci| v.get(ci).copied().unwrap_or(false)).collect() }
        };
        self.slipping = follow(&self.slipping);
        self.hold_slip = follow(&self.hold_slip);
        self.slip_tried = if self.slip_tried.is_empty() {
            Vec::new()
        } else {
            kept.iter().map(|&ci| self.slip_tried.get(ci).copied().unwrap_or(f64::NEG_INFINITY)).collect()
        };
        self.swings.retain_mut(|s| match new_of(s.sun_coupling) {
            Some(ci) => {
                s.sun_coupling = ci;
                true
            }
            None => false,
        });
        self.couplings = kept.iter().map(|&ci| self.couplings[ci]).collect();
        self.rebuild_islands();
    }

    /// Sets the motors' speed and direction ([`Mechanism::motor_scale`]). Motors already running
    /// change at once; others take it when they are run.
    pub fn set_motor_scale(&mut self, scale: f64) {
        self.motor_scale = scale;
        for k in 0..self.unconnected_motors.len() {
            if self.unconnected_motors[k].speed != 0.0 {
                self.run_free_motor(k, scale);
            }
        }
        let running: Vec<usize> =
            (0..self.motors.len()).filter(|&i| self.drivers.iter().any(|d| d.body == self.motors[i].output)).collect();
        for i in running {
            let (b, w) = (self.motors[i].output, self.motor_speed(i));
            if let Some(d) = self.drivers.iter_mut().find(|d| d.body == b) {
                d.speed = w;
            }
        }
        self.rebuild_islands();
    }

    /// Motor `i`'s output speed (rad/s) at the current [`Mechanism::motor_scale`].
    pub fn motor_speed(&self, i: usize) -> f64 {
        self.motors[i].rpm * std::f64::consts::TAU / 60.0 * self.motor_scale
    }

    /// Drives every motor's output at its nominal speed times [`Mechanism::motor_scale`] (ideal
    /// drivers), relative to its housing when something holds the housing. A housing that hangs
    /// on nothing but its own output (often a motor whose mounting connectors we do not model) is
    /// taken as held still by hand instead, and the output turns relative to its tree parent.
    pub fn run_motors(&mut self) -> usize {
        for k in 0..self.unconnected_motors.len() {
            self.run_free_motor(k, self.motor_scale);
        }
        let targets: Vec<Driver> = (0..self.motors.len()).filter_map(|i| self.motor_driver(i, self.motor_speed(i))).collect();
        let n = targets.len();
        for t in targets {
            match self.drivers.iter_mut().find(|d| d.body == t.body) {
                Some(d) => *d = t,
                None => self.drivers.push(t),
            }
        }
        self.rebuild_islands();
        n
    }

    /// The driver that turns motor `i`'s output at `speed` ([`Mechanism::run_motors`]): relative
    /// to its housing when something holds the housing, else relative to the output's tree
    /// parent. `None` when nothing can turn.
    pub fn motor_driver(&self, i: usize, speed: f64) -> Option<Driver> {
        let m = &self.motors[i];
        let (h, out) = (m.housing, m.output);
        let held = h == self.ground
            || self.bodies[h as usize].parent.is_some_and(|p| p != out)
            || self.bodies.iter().any(|b| b.parent == Some(h))
            || self.closures.iter().any(|c| c.a == h || c.b == h);
        let t = Driver { body: out, speed, reference: held.then_some((h, m.axis)) };
        (self.bodies[out as usize].coord.is_some() || t.reference.is_some_and(|(h, _)| self.bodies[h as usize].coord.is_some()))
            .then_some(t)
    }

    /// Runs unconnected motor `k` at `share` of its nominal speed (negative: backwards; 0: off).
    /// Nothing moves but its output's own piece ([`UnconnectedMotor::angle`]).
    pub fn run_free_motor(&mut self, k: usize, share: f64) {
        if let Some(m) = self.unconnected_motors.get_mut(k) {
            m.speed = m.rpm * std::f64::consts::TAU / 60.0 * share;
        }
    }

    /// Turns every driver the other way (a motor connected backwards).
    pub fn reverse_drivers(&mut self) {
        for d in &mut self.drivers {
            d.speed = -d.speed;
        }
        for m in &mut self.unconnected_motors {
            m.speed = -m.speed;
        }
        self.rebuild_islands();
    }

    /// Gives every loop joint its clearance (LDU, from `of`): a loop that stays open by no more
    /// than that runs, strained ([`Mechanism::strain`]), instead of binding.
    pub fn set_play(&mut self, of: impl Fn(&Closure) -> f64) {
        for c in &mut self.closures {
            c.play = of(c).max(0.0);
        }
    }

    /// The loops that have stayed open past [`BINDING`] within their joint's play since the last
    /// reset: each closure and how far (LDU).
    pub fn strained(&self) -> Vec<(usize, f64)> {
        self.strain.iter().copied().enumerate().filter(|&(_, s)| s > BINDING).collect()
    }

    /// Returns every body to its rest pose (swing arms held where they were modelled).
    pub fn reset(&mut self) {
        self.q.iter_mut().for_each(|x| *x = 0.0);
        self.qd.iter_mut().for_each(|x| *x = 0.0);
        self.t = 0.0;
        for m in &mut self.unconnected_motors {
            m.angle = 0.0;
        }
        self.reset_chains();
        self.update_poses();
        // Back at rest nothing has weight until something moves it again.
        self.awake.clear();
        self.wake_poses.clear();
        // The air goes back to how it started too: what a pump pushed in would push the
        // cylinders out again from rest.
        if let Some(mut net) = self.air.take() {
            for (n, &air) in net.nodes.iter_mut().zip(&net.start) {
                n.air = air;
            }
            self.air = Some(net);
            self.air_step(false, 0.0);
        }
        let swung = self.swings.iter().any(|s| s.state != SwingState::Held) || !self.stops.is_empty();
        for g in &mut self.rest.groups {
            g.stopped = false;
        }
        self.stops.clear();
        self.overlaps.clear();
        self.wedged.clear();
        self.rough.clear();
        self.refused_pairs.clear();
        self.steps_refused = 0;
        self.steps_shortened = 0;
        self.stops_ahead = 0;
        self.strain.clear();
        self.overstretched.clear();
        self.note_overstretched();
        for s in &mut self.swings {
            (s.state, s.hold) = (SwingState::Held, 0.0);
        }
        let shifted = self.update_shifts();
        let slid = self.update_sliding();
        if swung || shifted || slid {
            self.rebuild_islands();
        } else {
            self.solve_velocities();
        }
    }

    /// Advances the kinematic state by `dt` seconds.
    pub fn step(&mut self, dt: f64) {
        let _t = timing::scope(timing::Stage::Step);
        self.stepping = true;
        self.step_inner(dt);
        self.stepping = false;
    }

    /// [`Mechanism::step`] while [`Mechanism::stepping`].
    fn step_inner(&mut self, dt: f64) {
        // What was dragged since the last step wakes.
        self.wake_moved();
        self.spring_dt = dt;
        self.solve_velocities();
        self.spring_dt = 0.0;
        // Stops the drive now moves away from are released.
        self.release_stops();
        // Swing arms follow the direction their suns now turn (a mesh row may come or go).
        if self.update_swings() {
            self.rebuild_islands();
        }
        let before = self.q.clone();
        let poses_before = self.collider.is_some().then(|| self.poses.clone());
        let values_before: Vec<f64> = (0..self.limits.len()).map(|li| self.limit_value(li)).collect();
        let swings_before: Vec<f64> = (0..self.swings.len()).map(|si| self.swing_angle(si)).collect();
        for (q, qd) in self.q.iter_mut().zip(&self.qd) {
            *q += qd * dt;
        }
        self.t += dt;
        // Unconnected motors' outputs turn freely: nothing they carry can stop them.
        for m in &mut self.unconnected_motors {
            m.angle = (m.angle + m.speed * dt) % std::f64::consts::TAU;
        }
        self.update_poses();
        self.stop_at_limits(&before, &values_before);
        self.project_ropes();
        self.air_step(false, dt);
        let swung = self.finish_swings(&swings_before);
        self.close_loops(&before);
        self.clamp_coord_limits();
        // A driving ring pushed into (or out of) a clutch gear locks (or frees) it.
        let shifted = self.update_shifts();
        // A sliding gear pushed into (or out of) its partner meshes (or lets go).
        let slid = self.update_sliding();
        if swung || shifted || slid {
            self.rebuild_islands();
        }
        // Parts that moved into others go back, with a stop that lets them meet.
        if let Some(poses_before) = poses_before {
            self.stop_contacts(&before, &poses_before, dt);
        }
        self.note_overstretched();
        // A resting group that left what it rests on stays where it got to.
        if self.stop_wanderers() {
            self.solve_velocities();
        }
        self.wake_moved();
    }

    /// Whether gravity pulls body `b` (with gravity on): as the model sets it (`WEIGHT always`
    /// or `never`), else as it is set for what `b` hangs from (the nearest body with a setting
    /// on its way to the frame, if that is `always`: a beam set to always takes the parts that
    /// hang on its pins with it, so one of them left on a single pin swings without being set
    /// too), else once something other than its weight has moved it. A linkage nothing moves
    /// stays where it is built, so nothing falls as the model starts playing; the arm a cylinder
    /// lifts, and the grabber hanging from it, swing and settle under their weight. A cam's
    /// follower that rests on its cam has weight from the start: the cam holds it up, so it comes
    /// down onto the lobe rather than float where it is built.
    pub fn weighs(&self, b: BodyId) -> bool {
        // (A frame on a floor always has weight, and so what it carries: it stands on its wheels.)
        // (So has a group that rests, and a follower on its cam.)
        let free = |b: BodyId| self.vehicle_frame(b) || self.rest.groups.iter().any(|g| g.root == b) || self.on_cam(b);
        let set = |b: BodyId| self.weight.get(b as usize).copied().flatten().or(free(b).then_some(true));
        if let Some(w) = set(b) {
            return w;
        }
        let mut up = self.bodies[b as usize].parent;
        while let Some(p) = up {
            match set(p) {
                Some(true) => return true,
                Some(false) => break,
                None => up = self.bodies[p as usize].parent,
            }
        }
        self.awake.get(b as usize).copied().unwrap_or(false)
    }

    /// Whether body `b` is a cam's follower with the cam under it: gravity pulls its coordinate
    /// the way the cam pushes against (it rests on the lobe, rather than the cam pressing it down).
    pub fn on_cam(&self, b: BodyId) -> bool {
        let Some(p) = self.spring_physics.as_ref().filter(|p| p.gravity != DVec3::ZERO) else { return false };
        let Some(k) = self.bodies[b as usize].coord else { return false };
        self.cams.iter().filter(|c| c.follower == b && !c.far).any(|c| {
            let com = p.masses.get(b as usize).filter(|m| m.mass_kg > 0.0).map_or(self.bodies[b as usize].center, |m| m.com);
            let at = self.poses[b as usize].transform_point3(com);
            let pull: f64 = self.point_jacobian(b, at).into_iter().filter(|&(j, _)| j == k).map(|(_, v)| v.dot(p.gravity)).sum();
            pull * c.side < -1e-9 * p.gravity.length()
        })
    }

    /// Marks the bodies that moved since the poses were last checked as awake ([`Self::weighs`]).
    /// A body that is not yet awake has no weight, so whatever moved it was something else.
    fn wake_moved(&mut self) {
        if !self.spring_physics.as_ref().is_some_and(|p| p.gravity != DVec3::ZERO) {
            return;
        }
        if self.wake_poses.len() != self.poses.len() || self.awake.len() != self.poses.len() {
            self.wake_poses = self.poses.clone();
            self.awake = vec![false; self.poses.len()];
            return;
        }
        for (b, (now, then)) in self.poses.iter().zip(&self.wake_poses).enumerate() {
            let moved = now.translation.distance(then.translation) > 1e-3
                || (now.matrix3 - then.matrix3).to_cols_array().iter().any(|v| v.abs() > 1e-6);
            if moved {
                self.awake[b] = true;
            }
        }
        self.wake_poses.clone_from(&self.poses);
    }

    /// Adds the springs now past their limit to [`Self::overstretched`].
    pub fn note_overstretched(&mut self) {
        for si in 0..self.springs.len() {
            let limit = self.springs[si].limit;
            if limit > 0.0 && !self.overstretched.contains(&si) && self.spring_length(si) > limit {
                self.overstretched.push(si);
            }
        }
    }

    /// The joint `b` turns on with its parent's, when the parent turns on the same line (an arm on
    /// a pin that turns in its hole): the parent's coordinate, `b`'s, and the sign of `b`'s against
    /// it. Their sum is how `b` turns against its grandparent.
    pub fn coaxial_with_parent(&self, b: BodyId) -> Option<(usize, usize, i8)> {
        let body = &self.bodies[b as usize];
        let (k, axis) = (body.coord?, body.axis?);
        let parent = &self.bodies[body.parent? as usize];
        let (kp, pa) = (parent.coord?, parent.axis?);
        parent.parent?;
        axis.same_as(&pa, 0.5).then(|| (kp, k, if axis.dir.dot(pa.dir) >= 0.0 { 1 } else { -1 }))
    }

    /// The bodies in tree order (each after its parent).
    pub fn tree_order(&self) -> &[BodyId] {
        &self.order
    }

    /// Forward kinematics: body transforms from the coordinates (parents first).
    pub fn update_poses(&mut self) {
        let _t = timing::scope(timing::Stage::Poses);
        for i in 0..self.order.len() {
            self.pose_body(self.order[i]);
        }
        self.pose_chains();
    }

    /// Forward kinematics of the bodies `islands` move (each after its parent), and the chains:
    /// enough when only those islands' coordinates changed since the last posing, as in loop
    /// closure. The rest keep their poses.
    pub(crate) fn pose_islands(&mut self, islands: &[usize]) {
        let _t = timing::scope(timing::Stage::Poses);
        let mut moved = vec![false; self.bodies.len()];
        for &ii in islands {
            for &b in &self.islands[ii].moved_bodies {
                moved[b as usize] = true;
            }
        }
        for i in 0..self.order.len() {
            let b = self.order[i];
            if moved[b as usize] {
                self.pose_body(b);
            }
        }
        self.pose_chains();
    }

    /// Forward kinematics of `bodies` alone (each after its parent; the rest keep their poses, and
    /// chains are not followed): cheap posing of a few bodies, as when turning a cam to measure it.
    pub fn pose_only(&mut self, bodies: &[BodyId]) {
        for i in 0..self.order.len() {
            let b = self.order[i];
            if bodies.contains(&b) {
                self.pose_body(b);
            }
        }
    }

    /// Forward kinematics of one body from its parent's pose (roots at rest).
    fn pose_body(&mut self, b: BodyId) {
        let body = &self.bodies[b as usize];
        let pose = match (body.parent, body.axis, body.slide, body.coord) {
            (Some(p), Some(axis), _, Some(c)) if body.swing.is_some() => {
                let out = body.slide_coord.map_or(0.0, |k| self.q[k]);
                self.poses[p as usize] * rotation_about(&axis, self.q[c]) * DAffine3::from_translation(body.swing.unwrap_or_default() * out)
            }
            (Some(p), Some(axis), _, Some(c)) => {
                let along = body.slide_coord.map_or(0.0, |k| self.q[k]);
                self.poses[p as usize] * DAffine3::from_translation(axis.dir * along) * rotation_about(&axis, self.q[c])
            }
            (Some(p), None, Some(d), Some(c)) => self.poses[p as usize] * DAffine3::from_translation(d * self.q[c]),
            (Some(p), ..) => self.poses[p as usize],
            _ => self.root_poses.get(b as usize).copied().unwrap_or(DAffine3::IDENTITY),
        };
        self.poses[b as usize] = pose;
    }

    /// Speed of `body` relative to its parent: rad/s about its joint axis, or LDU/s along a slide.
    pub fn relative_speed(&self, body: BodyId) -> Option<f64> {
        self.bodies[body as usize].coord.map(|c| self.qd[c])
    }

    /// World angular velocity of a body (model space, rad/s).
    pub fn angular_velocity(&self, body: BodyId) -> DVec3 {
        let mut w = DVec3::ZERO;
        let mut b = body;
        while let Some(p) = self.bodies[b as usize].parent {
            if let (Some(axis), Some(c)) = (self.bodies[b as usize].axis, self.bodies[b as usize].coord) {
                w += self.poses[p as usize].matrix3 * axis.dir * self.qd[c];
            }
            b = p;
        }
        w
    }

    /// Number of coordinates (moving bodies).
    pub fn coord_count(&self) -> usize {
        self.q.len()
    }
}

/// Makes `c` a tree child of `b`, moving as `l` says.
fn attach(bodies: &mut [Body], visited: &mut [bool], order: &mut Vec<BodyId>, b: BodyId, c: BodyId, l: Motion, grounded: bool) {
    visited[c as usize] = true;
    let body = &mut bodies[c as usize];
    body.parent = Some(b);
    match l {
        Motion::Turn(axis, slides) => {
            body.axis = Some(axis);
            body.slides = slides;
        }
        Motion::Slide(axis) => body.slide = Some(axis.dir),
    }
    body.grounded = grounded;
    order.push(c);
}

/// A part no further than this from its body's axis (LDU, to the corners of its box) is as thin
/// as a pin, an axle or a bush (a bush's box reaches 13).
const PIN_REACH: f64 = 14.0;

/// The bodies that are nothing but a pin or a bare axle (bushes and all): thin parts without
/// features, every joint of theirs to another body a turn about the body's own axis, and
/// nothing else of the mechanism on them (no mesh, belt, rack, ball or channel, no motor, no
/// child that slides or swings, no joint forced by an override). Such a body has nothing to say about how it turns: left a
/// joint of its own it shared every turn of what sits on it, either way, and spun in its holes
/// where a real pin stays put. It gets none: it moves with its parent, and the parts on it turn
/// on it by their own joints. So does a pin on a linkage loop: a loop whose only freedom was
/// its pins' spin is then left with none, which is what it has (a frame built of hinges, a
/// gear train held by a rigid part).
fn still_pins(bodies: &[Body], graph: &ConnectivityGraph, parts: &[PartInst], on_rack: &[bool]) -> Vec<BodyId> {
    let n = bodies.len();
    let mut ok: Vec<bool> = bodies
        .iter()
        .enumerate()
        .map(|(b, body)| {
            let Some(line) = body.axis else { return false };
            body.parent.is_some()
                && !body.parts.is_empty()
                && body.slide.is_none()
                && body.swing.is_none()
                && !body.assumed
                && !on_rack[b]
                && body.parts.iter().all(|&p| {
                    let part = &parts[p as usize];
                    let Some((lo, hi)) = part.bounds else { return false };
                    part.data.features.is_empty()
                        && (0..8).all(|c| {
                            let corner = DVec3::new(
                                if c & 1 == 0 { lo.x } else { hi.x },
                                if c & 2 == 0 { lo.y } else { hi.y },
                                if c & 4 == 0 { lo.z } else { hi.z },
                            );
                            (part.xform.transform_point3(corner) - line.point).reject_from(line.dir).length() <= PIN_REACH
                        })
                })
        })
        .collect();
    // Every joint to another body turns about the body's own axis, and not in a motor.
    let is_motor = |p: u32| parts[p as usize].data.features.iter().any(|f| matches!(f, FeatureR::Motor { .. }));
    for j in &graph.joints {
        let (a, b) = (graph.cluster_of[j.a as usize], graph.cluster_of[j.b as usize]);
        if a == b {
            continue;
        }
        for (x, other) in [(a, j.b), (b, j.a)] {
            let coaxial =
                matches!(j.kind, JointKind::Revolute { axis, .. } if bodies[x as usize].axis.is_some_and(|l| l.same_as(&axis, 0.5)));
            // (A joint an override forces is a helper's own: a linear actuator's input turns in
            // its body by one, and its screw is added to the mechanism after it is built.)
            let forced = matches!(j.source, kb_connect::JointSource::Forced { .. });
            if !coaxial || forced || is_motor(other) {
                ok[x as usize] = false;
            }
        }
    }
    // Nothing else of the mechanism is on it.
    let mut used = |p: u32| ok[graph.cluster_of[p as usize] as usize] = false;
    for m in &graph.meshes {
        used(m.a.0);
        used(m.b.0);
    }
    for r in &graph.racks {
        used(r.gear.0);
        r.racks.iter().for_each(|x| used(x.0));
    }
    for ball in &graph.balls {
        used(ball.male);
        used(ball.female);
    }
    for ch in &graph.channels {
        used(ch.roller);
        used(ch.sides.0);
        used(ch.sides.1);
    }
    // What hangs on it turns about its line.
    for c in 0..n {
        let (Some(p), child) = (bodies[c].parent, &bodies[c]) else { continue };
        let on_line = bodies[p as usize].axis.is_some_and(|l| child.axis.is_some_and(|a| a.same_as(&l, 0.5)));
        if !on_line || child.slide.is_some() || child.swing.is_some() {
            ok[p as usize] = false;
        }
    }
    (0..n as BodyId).filter(|&b| ok[b as usize]).collect()
}

/// How far apart (LDU) two joint lines on one body may be and still be one axis. A body then
/// turns up to twice this off its real joint, which must stay under the 0.5 LDU at which a joint
/// counts as apart.
const SAME_AXIS: f64 = 0.2;

/// How far apart (LDU) two joint lines of bodies already joined to each other may be and still
/// be one shaft, for the carrier of a gear pair and the pivot of a swing arm. Placement slop of
/// half an LDU is common (Studio: a thin liftarm and its gears 0.5 LDU off the axle they turn
/// on), and these lines are compared only along a chain of joints, never to find a joint.
pub(crate) const COAXIAL_SLOP: f64 = 1.0;

/// `line` moved onto the first axis of body `a` or `b` (in `axes`) within [`SAME_AXIS`] of it.
fn on_axis(axes: &[Vec<Line3>], a: BodyId, b: BodyId, line: Line3) -> Line3 {
    let Some(l) = [a, b].iter().flat_map(|&x| &axes[x as usize]).find(|l| l.same_as(&line, SAME_AXIS)) else { return line };
    Line3 { point: l.point + l.dir * (line.point - l.point).dot(l.dir), dir: l.dir * l.dir.dot(line.dir).signum() }
}

/// Bodies on the tree path from `a` to `b` (inclusive), excluding their common ancestor.
fn path_between(bodies: &[Body], a: BodyId, b: BodyId) -> Vec<BodyId> {
    let up = |mut x: BodyId| {
        let mut v = vec![x];
        while let Some(p) = bodies[x as usize].parent {
            v.push(p);
            x = p;
        }
        v
    };
    let (pa, pb) = (up(a), up(b));
    let lca = pa.iter().find(|x| pb.contains(x)).copied();
    let take = |p: &Vec<BodyId>| p.iter().copied().take_while(|&x| Some(x) != lca).collect::<Vec<_>>();
    let mut out = take(&pa);
    out.extend(take(&pb));
    out
}

/// True if `line` (fixed in body `from`) also stands still in body `to`: they are linked by joints
/// that each turn about that same line, slide along it, or are locked. Tree joints count up the
/// tree, and loop joints (`closures`) either way: a crank whose axle turns in frame holes is often
/// reached through the linkage it drives, its frame bearing then being the loop joint, and its
/// axis still stands still in the frame.
fn stationary(bodies: &[Body], closures: &[Closure], line: &Line3, from: BodyId, to: BodyId) -> bool {
    if from == to {
        return true;
    }
    let from_side = coaxial_reach(bodies, closures, line, from);
    coaxial_reach(bodies, closures, line, to).iter().any(|x| from_side.contains(x))
}

/// The bodies reached from `start` through joints that turn about `line`, slide along it, or are
/// locked: up the tree, and either way along loop joints.
fn coaxial_reach(bodies: &[Body], closures: &[Closure], line: &Line3, start: BodyId) -> Vec<BodyId> {
    let (mut seen, mut stack) = (vec![start], vec![start]);
    while let Some(x) = stack.pop() {
        let b = &bodies[x as usize];
        let mut next: Vec<BodyId> = Vec::new();
        match (b.parent, b.axis, b.slide) {
            (Some(p), Some(axis), _) if axis.same_as(line, COAXIAL_SLOP) => next.push(p),
            (Some(p), None, Some(d)) if b.coord.is_none() || d.dot(line.dir).abs() > 0.999_847_7 => next.push(p),
            _ => {}
        }
        for c in closures {
            if matches!(c.kind, ClosureKind::Revolute | ClosureKind::Cylindrical) && c.line.same_as(line, COAXIAL_SLOP) {
                if c.a == x {
                    next.push(c.b);
                } else if c.b == x {
                    next.push(c.a);
                }
            }
        }
        for y in next {
            if !seen.contains(&y) {
                seen.push(y);
                stack.push(y);
            }
        }
    }
    seen
}

/// The first body on the path between the two gears' bodies in which both gear axes stand still
/// (else one off the path), and whether there is one (otherwise the gears' common ancestor,
/// flagged inexact). Bodies in separate trees have no carrier.
fn find_carrier(bodies: &[Body], closures: &[Closure], a: BodyId, a_line: &Line3, b: BodyId, b_line: &Line3) -> (Option<BodyId>, bool) {
    let Some(lca) = common_ancestor(bodies, a, b) else { return (None, true) };
    let chain = |mut x: BodyId| {
        let mut v = Vec::new();
        while x != lca {
            x = bodies[x as usize].parent.unwrap_or(lca);
            v.push(x);
        }
        v
    };
    let (up_b, mut up_a) = (chain(b), chain(a));
    up_a.pop(); // the LCA is already the last element of `up_b`
    up_a.reverse();
    // Then bodies off that path that either gear's axis stands still in: a shaft that only a loop
    // holds (in toggle joints on two crank axles) meshing with a crank's gear has its carrier in
    // the toggle on that crank's axle, which the shaft reaches through a loop joint.
    let off_path = coaxial_reach(bodies, closures, a_line, a).into_iter().chain(coaxial_reach(bodies, closures, b_line, b));
    let candidates = up_b.into_iter().chain(up_a).chain(off_path);
    for x in candidates {
        if stationary(bodies, closures, a_line, a, x) && stationary(bodies, closures, b_line, b, x) {
            return (Some(x), true);
        }
    }
    (Some(lca), false)
}

fn common_ancestor(bodies: &[Body], a: BodyId, b: BodyId) -> Option<BodyId> {
    let mut seen = Vec::new();
    let mut x = Some(a);
    while let Some(v) = x {
        seen.push(v);
        x = bodies[v as usize].parent;
    }
    let mut y = Some(b);
    while let Some(v) = y {
        if seen.contains(&v) {
            return Some(v);
        }
        y = bodies[v as usize].parent;
    }
    None
}

#[cfg(test)]
mod air_tests;
#[cfg(test)]
mod ball_tests;
#[cfg(test)]
mod dynamics_tests;
#[cfg(test)]
mod floor_tests;
#[cfg(test)]
mod gravity_tests;
#[cfg(test)]
mod press_tests;
#[cfg(test)]
mod rest_tests;
#[cfg(test)]
mod rope_tests;
#[cfg(test)]
mod tests;
