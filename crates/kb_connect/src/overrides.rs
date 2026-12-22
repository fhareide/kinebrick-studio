//! User overrides of the inferred connectivity (S04 §7; plan `joint-editor.md`): a joint between
//! two parts forced to another kind (or removed, or added), a gear mesh turned off or on, a ratio
//! coupling the geometry can't show (a belt, a rubber band), and the parts that are the frame.
//! Parts are graph part indices; the app maps `!KINEBRICK ID` names to them.

use crate::graph::{JointKind, Line3};

/// The kind a joint is forced to. An axis left `None` is the axis of the inferred joint.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ForcedJoint {
    Rigid,
    /// Turns about the line.
    Turn(Option<Line3>),
    /// Slides along the line.
    Slide(Option<Line3>),
    /// Turns about and slides along the line (an axle loose in round holes).
    TurnSlide(Option<Line3>),
    /// A pin in a slot: a pin of one part, its axis the line, rides in a straight slot of the
    /// other (the one with the longer side across the pin, along that side), sliding along the
    /// slot and turning in it, as far as the slot's ends. The pair's contacts are ignored; the slot closes a loop, so both
    /// parts must be held by other joints too.
    Slot(Option<Line3>),
    /// Not connected: the pair's contacts are ignored.
    None,
}

impl ForcedJoint {
    /// The line the joint turns or slides about, as given.
    pub fn axis(self) -> Option<Line3> {
        match self {
            ForcedJoint::Turn(a) | ForcedJoint::Slide(a) | ForcedJoint::TurnSlide(a) | ForcedJoint::Slot(a) => a,
            ForcedJoint::Rigid | ForcedJoint::None => None,
        }
    }

    /// The joint kind (`None` for "not connected"), taking a missing axis from the inferred joint.
    /// An error when there is no axis to take.
    pub fn joint_kind(self, inferred: Option<JointKind>) -> Result<Option<JointKind>, &'static str> {
        let axis = |given: Option<Line3>| {
            given
                .or(match inferred {
                    Some(JointKind::Revolute { axis, .. } | JointKind::Prismatic { axis }) => Some(axis),
                    _ => None,
                })
                .ok_or("no axis given, and the parts had no turning or sliding joint to take one from")
        };
        Ok(match self {
            ForcedJoint::Rigid => Some(JointKind::Rigid),
            ForcedJoint::Turn(a) => Some(JointKind::Revolute { axis: axis(a)?, friction: false, slides: false }),
            ForcedJoint::Slide(a) => Some(JointKind::Prismatic { axis: axis(a)? }),
            ForcedJoint::TurnSlide(a) => Some(JointKind::Revolute { axis: axis(a)?, friction: false, slides: true }),
            // The slot is a loop joint, added after assembly ([`crate::channels::slots`]).
            ForcedJoint::Slot(a) => {
                axis(a)?;
                None
            }
            ForcedJoint::None => None,
        })
    }
}

/// The joint between parts `a` and `b`, whatever was inferred.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointOverride {
    pub a: u32,
    pub b: u32,
    pub kind: ForcedJoint,
}

/// A gear mesh between two gear features (part, feature index), off or forced on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MeshOverride {
    pub a: (u32, u32),
    pub b: (u32, u32),
    pub on: bool,
}

/// Parts `a` and `b` turn together, `ω_b = ratio · ω_a`, about the given axes (each the line the
/// part turns about, in model space).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RatioOverride {
    pub a: u32,
    pub b: u32,
    pub a_axis: Line3,
    pub b_axis: Line3,
    pub ratio: f64,
}

/// Which override a problem is about: an index into [`Overrides`]' lists.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OverrideRef {
    Joint(usize),
    Mesh(usize),
    Ratio(usize),
}

/// An override that could not be applied, and why.
pub type OverrideProblem = (OverrideRef, String);

/// All overrides of one model.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Overrides {
    pub joints: Vec<JointOverride>,
    pub meshes: Vec<MeshOverride>,
    pub ratios: Vec<RatioOverride>,
    /// Parts whose bodies are the frame (merged into one fixed body).
    pub ground: Vec<u32>,
    /// Parts that stop against every other part they would pass into (`COLLIDE`, a part sliding
    /// along bricks). The simulation's contact stops use them; the graph does not.
    pub collide: Vec<u32>,
    /// Cams switched off (`CAM a=… b=… off`): a part of the cam and a part of its follower. The
    /// simulation's cam finder skips them; the graph does not use them.
    pub cams_off: Vec<(u32, u32)>,
    /// Part pairs the model names as stopping each other (`CONTACT a=… b=…`).
    pub contacts: Vec<(u32, u32)>,
    /// Live contacts switched off (`CONTACT a=… b=… off`): the pair passes through each other.
    pub contacts_off: Vec<(u32, u32)>,
    /// Joint limits (`LIMIT a=… b=… min=… max=…`).
    pub limits: Vec<LimitOverride>,
    /// Which way is down (a unit vector) when the model has gravity (`GRAVITY on`: +Y, as LDraw
    /// builds; `GRAVITY dir=x,y,z`); `None`: no gravity, the default.
    pub gravity: Option<glam::DVec3>,
    /// Cams measured by the simulation (`CAM a=… b=…`): a part of the cam and a part of its
    /// follower, found by **Find cams** or set by hand. Only these are measured when the model
    /// loads.
    pub cams: Vec<(u32, u32)>,
    /// Those of [`Self::cams`] saved as track cams (`CAM a=… b=… track`): a ramp beside a track
    /// (`a`) and a follower on a vehicle on it (`b`), driven by the vehicle's travel.
    pub track_cams: Vec<(u32, u32)>,
    /// Those of [`Self::cams`] saved as chain cams (`CAM a=… b=… chain`): a link of a chain, or a
    /// part on one (`a`), and a follower beside the chain (`b`), driven by the chain going round.
    pub chain_cams: Vec<(u32, u32)>,
    /// Live contacts (`CONTACTS on`): with gravity, every part stops against what it runs into.
    pub contacts_live: bool,
    /// Gear teeth catch what rests on them (`TEETH on`): a pawl on a gear sits in a gap.
    pub teeth: bool,
    /// The interference check runs while the model plays (`INTERFERENCE on`).
    pub interference: bool,
    /// Slip clutches locked so they never slip (`CLUTCH a=… locked`): the clutch gear's part.
    pub clutches_locked: Vec<u32>,
    /// Slip clutches found, not written: a clutch gear turning on its axle, held to it 1:1 until
    /// the train past it would jam (`a` the axle's part, `b` the gear's).
    pub clutches: Vec<RatioOverride>,
    /// Parts whose body always (`true`) or never (`false`) has weight with gravity on (`WEIGHT
    /// part=… always|never`); the rest get it once something moves them.
    pub weights: Vec<(u32, bool)>,
    /// Parts left out of the live contacts (`NOCONTACTS part=…`): they pass through everything
    /// but the stops the model names for them.
    pub no_contacts: Vec<u32>,
    /// Play set by hand for the loop joint between two parts (`PLAY a=… b=… ldu=…`): how far
    /// open it may stay before its loop binds (LDU), in place of its kind's own.
    pub plays: Vec<(u32, u32, f64)>,
    /// The model stands on a floor (`FLOOR`): its frame is free, and its wheels roll on a flat
    /// floor under the lowest of them ([`crate::FloorSpec`]).
    pub floor: bool,
    /// A path drawn on the floor (`PATH x,z x,z … [closed]`): the points across the floor (LDU)
    /// a vehicle on it keeps to, smoothly through each.
    pub path: Vec<[f64; 2]>,
    pub path_closed: bool,
    /// Parts whose loose group rests on the model under its weight (`REST`) instead of staying
    /// where it is built ([`crate::RestSpec`]).
    pub rest: Vec<u32>,
}

/// A joint limit set by hand: degrees for a turn, LDU for a slide, relative to the pose in the
/// file, on the joint between parts `a` and `b`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LimitOverride {
    pub a: u32,
    pub b: u32,
    pub min: f64,
    pub max: f64,
    /// `Some(true)`: the slide, `Some(false)`: the turn; `None`: whichever the joint has.
    pub slide: Option<bool>,
}

impl Overrides {
    /// Gravity on (down as it was, else +Y) or off. Off takes contacts and gear teeth with it:
    /// they need it.
    pub fn set_gravity(&mut self, on: bool) {
        if on {
            self.gravity.get_or_insert(glam::DVec3::Y);
        } else {
            self.gravity = None;
            self.contacts_live = false;
            self.teeth = false;
        }
    }

    /// Live contacts on (gravity with them: they need it) or off (gear teeth with them).
    pub fn set_contacts_live(&mut self, on: bool) {
        self.contacts_live = on;
        if on {
            self.set_gravity(true);
        } else {
            self.teeth = false;
        }
    }

    /// Gear teeth catch pawls, on (contacts and gravity with them: they need both) or off.
    pub fn set_teeth(&mut self, on: bool) {
        self.teeth = on;
        if on {
            self.set_contacts_live(true);
        }
    }

    pub fn is_empty(&self) -> bool {
        self.joints.is_empty()
            && self.meshes.is_empty()
            && self.ratios.is_empty()
            && self.ground.is_empty()
            && self.collide.is_empty()
            && self.cams_off.is_empty()
            && self.contacts.is_empty()
            && self.contacts_off.is_empty()
            && self.limits.is_empty()
            && self.gravity.is_none()
            && self.cams.is_empty()
            && !self.contacts_live
            && !self.teeth
            && !self.interference
            && self.clutches_locked.is_empty()
            && self.weights.is_empty()
            && self.no_contacts.is_empty()
            && self.plays.is_empty()
            && !self.floor
            && self.path.is_empty()
            && self.rest.is_empty()
    }
}
