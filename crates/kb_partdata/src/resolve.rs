//! Resolution: connectors and features of a part, inherited through its LDraw reference tree
//! (S03 §3), then coaxial pieces of the same pin/hole/axle merged into one connector.

use crate::schema::{Clear, Feature, GearKind, Gender, Grid, ScalePolicy, Section, Shape};
use crate::underside::{Socket, Underside};
use glam::{DAffine3, DVec3};
use smol_str::SmolStr;

/// A connector in part space after resolution.
#[derive(Debug, Clone, PartialEq)]
pub struct Conn {
    pub id: SmolStr,
    /// A motor output: turns relative to the rest of the part.
    pub spins: bool,
    /// Matches only connectors of the same group (`None`: ungrouped ones).
    pub group: Option<SmolStr>,
    /// Cylinders: start of the first section. Studs: stud base. Balls: centre.
    pub origin: DVec3,
    /// Unit direction (cylinders: along the sections; studs: towards the tip).
    pub axis: DVec3,
    pub kind: ConnKind,
}

#[derive(Debug, Clone, PartialEq)]
pub enum ConnKind {
    Cyl { gender: Gender, sections: Vec<Section>, caps: (bool, bool), friction: bool },
    Stud { height: f64 },
    Ball { gender: Gender, radius: f64 },
}

impl Conn {
    /// Total length of a cylinder connector (0 for others).
    pub fn length(&self) -> f64 {
        match &self.kind {
            ConnKind::Cyl { sections, .. } => sections.iter().map(|s| s.length).sum(),
            _ => 0.0,
        }
    }

    pub fn gender(&self) -> Gender {
        match &self.kind {
            ConnKind::Cyl { gender, .. } | ConnKind::Ball { gender, .. } => *gender,
            ConnKind::Stud { .. } => Gender::Male,
        }
    }

    /// The section covering distance `t` along the axis from `origin`.
    pub fn section_at(&self, t: f64) -> Option<&Section> {
        let ConnKind::Cyl { sections, .. } = &self.kind else { return None };
        let mut acc = 0.0;
        for s in sections {
            if t >= acc - 1e-6 && t <= acc + s.length + 1e-6 {
                return Some(s);
            }
            acc += s.length;
        }
        None
    }
}

/// A mechanical feature in part space.
#[derive(Debug, Clone, PartialEq)]
pub enum FeatureR {
    Gear {
        id: SmolStr,
        teeth: u32,
        kind: GearKind,
        center: DVec3,
        axis: DVec3,
        pitch_radius: f64,
        face_width: f64,
        ref_dir: DVec3,
        tooth_phase_deg: f64,
    },
    Worm {
        id: SmolStr,
        starts: u32,
        center: DVec3,
        axis: DVec3,
        pitch_radius: f64,
        length: f64,
    },
    Motor {
        id: SmolStr,
        model: SmolStr,
        outputs: Vec<DVec3>,
        rpm: f64,
        /// The output's own piece in the part's LDraw file ([`crate::schema::Motor::rotor`]).
        rotor: Option<SmolStr>,
    },
    UJoint {
        id: SmolStr,
        center: DVec3,
        axis: DVec3,
        /// Fork pin direction (zero when unknown).
        yoke: DVec3,
    },
    UJointCross {
        id: SmolStr,
        center: DVec3,
    },
    JointLimit {
        id: SmolStr,
        conn: SmolStr,
        insert: (f64, f64),
    },
    Roller {
        id: SmolStr,
        center: DVec3,
        axis: DVec3,
        radius: f64,
        length: f64,
    },
    Sprocket {
        id: SmolStr,
        family: SmolStr,
        links_per_rev: u32,
        center: DVec3,
        axis: DVec3,
        width: f64,
    },
    Pulley {
        id: SmolStr,
        groove_radius: f64,
        center: DVec3,
        axis: DVec3,
        width: f64,
    },
    Rack {
        id: SmolStr,
        center: DVec3,
        dir: DVec3,
        normal: DVec3,
        length: f64,
        face_width: f64,
        teeth: u32,
    },
    /// Ends at rest, their pin axes, the slide and the stroke in the part's frame; the pieces as
    /// the data gives them (in the frame of the part that declares them, which is the one the
    /// editor reads them for). `slid`: how far end B is out from rest in this part (a formed
    /// variant drawn compressed: negative).
    Telescope {
        id: SmolStr,
        a: DVec3,
        b: DVec3,
        pin: DVec3,
        pin_b: DVec3,
        slide: DVec3,
        slid: f64,
        springs: bool,
        min: f64,
        max: f64,
        rest: f64,
        pieces: Vec<crate::schema::TelescopePiece>,
        /// A linear actuator's screw ([`crate::schema::Screw`]).
        screw: Option<crate::schema::Screw>,
    },
    DrivingRing {
        id: SmolStr,
        center: DVec3,
        axis: DVec3,
        groove_inner: f64,
        groove_outer: f64,
        groove_width: f64,
        half_length: f64,
    },
    Clutch {
        id: SmolStr,
        center: DVec3,
        axis: DVec3,
        engage: f64,
        depth: f64,
    },
    /// A pneumatic part ([`crate::schema::Air`]): its ports (tip, direction out) and pivot in
    /// the part's frame.
    Air {
        id: SmolStr,
        kind: crate::schema::AirKind,
        ports: Vec<(SmolStr, DVec3, DVec3)>,
        bore: f64,
        rod: f64,
        volume: f64,
        pivot: Option<(DVec3, DVec3)>,
        most: f64,
        state: Option<i8>,
        lever: Option<SmolStr>,
    },
    /// An electric part: the sockets plugs go on (each every pose a plug fits it in, seated),
    /// and the cable fixed to it (where it leaves, its way out, its up, its length).
    Electric {
        id: SmolStr,
        sockets: Vec<(crate::schema::PlugSystem, Vec<DAffine3>)>,
        /// For each socket, the ways (indices into its poses) a plug can't sit.
        blocked: Vec<Vec<usize>>,
        cable: Option<(crate::schema::PlugSystem, DVec3, DVec3, DVec3, f64)>,
        /// A sensor's eye: where it looks from, which way (unit) and how far (LDU).
        eye: Option<(DVec3, DVec3, f64)>,
        /// The LEGO device type id a hub knows it by ([`crate::schema::Electric::device`]).
        device: Option<u8>,
    },
    /// A piece of train track's centre line ([`crate::schema::Track`]).
    Track {
        id: SmolStr,
        from: DVec3,
        to: DVec3,
        centre: Option<DVec3>,
    },
}

impl FeatureR {
    pub fn id(&self) -> &str {
        match self {
            FeatureR::Gear { id, .. }
            | FeatureR::Worm { id, .. }
            | FeatureR::Motor { id, .. }
            | FeatureR::UJoint { id, .. }
            | FeatureR::UJointCross { id, .. }
            | FeatureR::JointLimit { id, .. }
            | FeatureR::Roller { id, .. }
            | FeatureR::Sprocket { id, .. }
            | FeatureR::Pulley { id, .. }
            | FeatureR::Rack { id, .. }
            | FeatureR::Telescope { id, .. }
            | FeatureR::DrivingRing { id, .. }
            | FeatureR::Clutch { id, .. }
            | FeatureR::Air { id, .. }
            | FeatureR::Electric { id, .. }
            | FeatureR::Track { id, .. } => id,
        }
    }
}

/// Resolution result for one file, in its own frame, before merging.
#[derive(Debug, Clone, Default)]
pub(crate) struct Raw {
    /// LDCad's data: this file or one it references declares anti-studs.
    pub anti_studs: bool,
    /// Declared stud sockets, with the id `clear` names each by.
    pub sockets: Vec<(SmolStr, Socket)>,
    pub conns: Vec<RawConn>,
    pub features: Vec<FeatureR>,
    pub dropped: u32,
}

#[derive(Debug, Clone)]
pub(crate) struct RawConn {
    pub conn: Conn,
    /// Gender flips with winding for surface primitives.
    pub by_winding: bool,
    /// Accumulated INVERTNEXT inversion relative to the data file's frame.
    pub inverted: bool,
    /// Scaling allowed by the data file that declared the connector.
    pub policy: ScalePolicy,
}

/// The resolved data for a part.
#[derive(Debug, Clone, Default)]
pub struct ResolvedPart {
    pub conns: Vec<Conn>,
    pub features: Vec<FeatureR>,
    /// Inherited connectors dropped because of unsupported scaling.
    pub dropped: u32,
    /// The part's own `takes_studs` setting (not inherited).
    pub takes_studs: Option<bool>,
    /// A chain or tread link (`data/flex.ron`): its family and pins.
    pub link: Option<crate::flex::LinkR>,
    /// Where studs go into it.
    pub under: Underside,
}

impl ResolvedPart {
    /// Whether studs of other parts lock into it: as its data says, else a part with studs of its
    /// own or without Technic connectors (gears, beams, axles and pins have air in their boxes and
    /// no anti-studs).
    pub fn takes_studs(&self) -> bool {
        let has_studs = self.conns.iter().any(|c| matches!(c.kind, ConnKind::Stud { .. }));
        let has_technic = self.conns.iter().any(|c| matches!(c.kind, ConnKind::Cyl { .. }));
        self.takes_studs.unwrap_or(!has_technic || has_studs)
    }
}

fn any_perpendicular(a: DVec3) -> DVec3 {
    let p = if a.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    a.cross(p).normalize()
}

/// Transforms an inherited connector into the parent frame. `None` if the scaling is not allowed.
pub(crate) fn transform_conn(rc: &RawConn, xf: &DAffine3, line_invert: bool) -> Option<RawConn> {
    let m = xf.matrix3;
    let a = m * rc.conn.axis;
    let s = a.length();
    if s < 1e-9 {
        return None;
    }
    let p = any_perpendicular(rc.conn.axis);
    let q = rc.conn.axis.cross(p);
    let radial_ok = ((m * p).length() - 1.0).abs() < 1e-3 && ((m * q).length() - 1.0).abs() < 1e-3;
    if !radial_ok {
        return None;
    }
    let mut conn = rc.conn.clone();
    if (s - 1.0).abs() > 1e-3 {
        match (&mut conn.kind, rc.policy) {
            (ConnKind::Cyl { sections, .. }, ScalePolicy::AxisOnly) => {
                for sec in sections.iter_mut() {
                    sec.length *= s;
                }
            }
            _ => return None,
        }
    }
    conn.origin = xf.transform_point3(rc.conn.origin);
    conn.axis = a / s;
    // Only INVERTNEXT turns a surface inside out: LDraw BFC compensates mirrored matrices, so a
    // mirrored axle surface still faces outward.
    Some(RawConn { conn, by_winding: rc.by_winding, inverted: rc.inverted ^ line_invert, policy: rc.policy })
}

pub(crate) fn transform_feature(f: &FeatureR, xf: &DAffine3) -> FeatureR {
    let m = xf.matrix3;
    let dir = |v: DVec3| (m * v).normalize_or_zero();
    match f.clone() {
        FeatureR::Gear { id, teeth, kind, center, axis, pitch_radius, face_width, ref_dir, tooth_phase_deg } => {
            // Mirroring reverses the sense of rotation for the phase angle.
            let phase = if m.determinant() < 0.0 { -tooth_phase_deg } else { tooth_phase_deg };
            FeatureR::Gear {
                id,
                teeth,
                kind,
                center: xf.transform_point3(center),
                axis: dir(axis),
                pitch_radius,
                face_width,
                ref_dir: dir(ref_dir),
                tooth_phase_deg: phase,
            }
        }
        FeatureR::Worm { id, starts, center, axis, pitch_radius, length } => {
            FeatureR::Worm { id, starts, center: xf.transform_point3(center), axis: dir(axis), pitch_radius, length }
        }
        FeatureR::UJointCross { id, center } => FeatureR::UJointCross { id, center: xf.transform_point3(center) },
        // Engagement lengths do not change with placement (scaled placements drop connectors).
        f @ FeatureR::JointLimit { .. } => f,
        FeatureR::UJoint { id, center, axis, yoke } => {
            FeatureR::UJoint { id, center: xf.transform_point3(center), axis: dir(axis), yoke: dir(yoke) }
        }
        FeatureR::Motor { id, model, outputs, rpm, rotor } => {
            FeatureR::Motor { id, model, outputs: outputs.iter().map(|p| xf.transform_point3(*p)).collect(), rpm, rotor }
        }
        FeatureR::Roller { id, center, axis, radius, length } => {
            FeatureR::Roller { id, center: xf.transform_point3(center), axis: dir(axis), radius, length }
        }
        FeatureR::DrivingRing { id, center, axis, groove_inner, groove_outer, groove_width, half_length } => FeatureR::DrivingRing {
            id,
            center: xf.transform_point3(center),
            axis: dir(axis),
            groove_inner,
            groove_outer,
            groove_width,
            half_length,
        },
        FeatureR::Clutch { id, center, axis, engage, depth } => {
            FeatureR::Clutch { id, center: xf.transform_point3(center), axis: dir(axis), engage, depth }
        }
        FeatureR::Air { id, kind, ports, bore, rod, volume, pivot, most, state, lever } => FeatureR::Air {
            id,
            kind,
            ports: ports.into_iter().map(|(p, at, d)| (p, xf.transform_point3(at), dir(d))).collect(),
            bore,
            rod,
            volume,
            pivot: pivot.map(|(c, a)| (xf.transform_point3(c), dir(a))),
            most,
            state,
            lever,
        },
        FeatureR::Electric { id, sockets, blocked, cable, eye, device } => FeatureR::Electric {
            id,
            blocked,
            device,
            eye: eye.map(|(at, d, range)| (xf.transform_point3(at), dir(d), range)),
            sockets: sockets.into_iter().map(|(sys, poses)| (sys, poses.into_iter().map(|p| *xf * p).collect())).collect(),
            cable: cable.map(|(sys, at, d, up, len)| (sys, xf.transform_point3(at), dir(d), dir(up), len)),
        },
        FeatureR::Sprocket { id, family, links_per_rev, center, axis, width } => {
            FeatureR::Sprocket { id, family, links_per_rev, center: xf.transform_point3(center), axis: dir(axis), width }
        }
        FeatureR::Track { id, from, to, centre } => FeatureR::Track {
            id,
            from: xf.transform_point3(from),
            to: xf.transform_point3(to),
            centre: centre.map(|c| xf.transform_point3(c)),
        },
        FeatureR::Pulley { id, groove_radius, center, axis, width } => {
            FeatureR::Pulley { id, groove_radius, center: xf.transform_point3(center), axis: dir(axis), width }
        }
        FeatureR::Rack { id, center, dir: along, normal, length, face_width, teeth } => {
            FeatureR::Rack { id, center: xf.transform_point3(center), dir: dir(along), normal: dir(normal), length, face_width, teeth }
        }
        FeatureR::Telescope { id, a, b, pin, pin_b, slide, slid, springs, min, max, rest, pieces, screw } => FeatureR::Telescope {
            id,
            a: xf.transform_point3(a),
            b: xf.transform_point3(b),
            pin: dir(pin),
            pin_b: dir(pin_b),
            slide: dir(slide),
            slid,
            springs,
            min,
            max,
            rest,
            pieces,
            screw,
        },
    }
}

/// Expands a connector's grid into individual offsets (in the file frame).
pub(crate) fn grid_offsets(g: Option<&Grid>) -> Vec<(DVec3, String)> {
    let Some(g) = g else { return vec![(DVec3::ZERO, String::new())] };
    let mut out = Vec::new();
    let start = |n: u32, step: f64| if g.centered { -(f64::from(n.max(1)) - 1.0) * step * 0.5 } else { 0.0 };
    for i in 0..g.count[0].max(1) {
        for j in 0..g.count[1].max(1) {
            for k in 0..g.count[2].max(1) {
                let o = DVec3::new(
                    start(g.count[0], g.step[0]) + f64::from(i) * g.step[0],
                    start(g.count[1], g.step[1]) + f64::from(j) * g.step[1],
                    start(g.count[2], g.step[2]) + f64::from(k) * g.step[2],
                );
                out.push((o, format!("#{i}.{j}.{k}")));
            }
        }
    }
    out
}

/// Converts the connectors and features declared in a data file into raw form.
pub(crate) fn own_entries(d: &crate::schema::PartData) -> Raw {
    let mut raw = Raw::default();
    for c in &d.connectors {
        let axis = DVec3::from(c.axis).normalize_or(DVec3::Y);
        for (off, suffix) in grid_offsets(c.grid.as_ref()) {
            let kind = match &c.shape {
                Shape::Cyl { gender, sections, caps, friction } => {
                    ConnKind::Cyl { gender: *gender, sections: sections.clone(), caps: *caps, friction: *friction }
                }
                Shape::Stud { height } => ConnKind::Stud { height: *height },
                Shape::Ball { gender, radius } => ConnKind::Ball { gender: *gender, radius: *radius },
            };
            let conn = Conn {
                id: SmolStr::new(format!("{}{suffix}", c.id)),
                spins: false,
                group: c.group.clone(),
                origin: DVec3::from(c.pos) + off,
                axis,
                kind,
            };
            raw.conns.push(RawConn { conn, by_winding: c.gender_by_winding, inverted: false, policy: c.scale });
        }
    }
    for s in &d.stud_sockets {
        let axis = DVec3::from(s.axis).normalize_or(DVec3::NEG_Y);
        raw.sockets.push((s.id.clone(), Socket { at: s.pos.into(), axis }));
    }
    for f in &d.features {
        raw.features.push(match f {
            Feature::Gear(g) => {
                let axis = DVec3::from(g.axis).normalize_or(DVec3::Z);
                let ref_dir = g.ref_dir.map(DVec3::from).unwrap_or_else(|| any_perpendicular(axis)).reject_from(axis).normalize_or_zero();
                FeatureR::Gear {
                    id: g.id.clone(),
                    teeth: g.teeth,
                    kind: g.kind,
                    center: g.center.into(),
                    axis,
                    pitch_radius: g.pitch_radius,
                    face_width: g.face_width,
                    ref_dir,
                    tooth_phase_deg: g.tooth_phase_deg,
                }
            }
            Feature::Worm(w) => FeatureR::Worm {
                id: w.id.clone(),
                starts: w.starts,
                center: w.center.into(),
                axis: DVec3::from(w.axis).normalize_or(DVec3::Z),
                pitch_radius: w.pitch_radius,
                length: w.length,
            },
            Feature::UJointCross(c) => FeatureR::UJointCross { id: c.id.clone(), center: c.center.into() },
            Feature::JointLimit(l) => FeatureR::JointLimit { id: l.id.clone(), conn: l.conn.clone(), insert: l.insert },
            Feature::UJoint(u) => FeatureR::UJoint {
                id: u.id.clone(),
                center: u.center.into(),
                axis: DVec3::from(u.axis).normalize_or(DVec3::Z),
                yoke: u.yoke.map_or(DVec3::ZERO, |y| DVec3::from(y).normalize_or_zero()),
            },
            Feature::Motor(m) => FeatureR::Motor {
                id: m.id.clone(),
                model: m.model.clone(),
                outputs: m.outputs.iter().map(|p| DVec3::from(*p)).collect(),
                rpm: m.rpm,
                rotor: m.rotor.clone(),
            },
            Feature::DrivingRing(r) => FeatureR::DrivingRing {
                id: r.id.clone(),
                center: r.center.into(),
                axis: DVec3::from(r.axis).normalize_or(DVec3::Z),
                groove_inner: r.groove_inner,
                groove_outer: r.groove_outer,
                groove_width: r.groove_width,
                half_length: r.half_length,
            },
            Feature::Clutch(c) => FeatureR::Clutch {
                id: c.id.clone(),
                center: c.center.into(),
                axis: DVec3::from(c.axis).normalize_or(DVec3::Z),
                engage: c.engage,
                depth: c.depth,
            },
            Feature::Roller(r) => FeatureR::Roller {
                id: r.id.clone(),
                center: r.center.into(),
                axis: DVec3::from(r.axis).normalize_or(DVec3::Z),
                radius: r.radius,
                length: r.length,
            },
            Feature::Sprocket(s) => FeatureR::Sprocket {
                id: s.id.clone(),
                family: s.family.clone(),
                links_per_rev: s.links_per_rev,
                center: s.center.into(),
                axis: DVec3::from(s.axis).normalize_or(DVec3::Z),
                width: s.width,
            },
            Feature::Pulley(p) => FeatureR::Pulley {
                id: p.id.clone(),
                groove_radius: p.groove_radius,
                center: p.center.into(),
                axis: DVec3::from(p.axis).normalize_or(DVec3::Z),
                width: p.width,
            },
            Feature::Rack(r) => FeatureR::Rack {
                id: r.id.clone(),
                center: r.center.into(),
                dir: DVec3::from(r.dir).normalize_or(DVec3::X),
                normal: DVec3::from(r.normal).normalize_or(DVec3::NEG_Y),
                length: r.length,
                face_width: r.face_width,
                teeth: r.teeth,
            },
            Feature::Telescope(t) => telescope(t, 0.0),
            Feature::Air(a) => air(a),
            Feature::Track(t) => {
                FeatureR::Track { id: t.id.clone(), from: t.from.into(), to: t.to.into(), centre: t.centre.map(DVec3::from) }
            }
            Feature::Electric(e) => FeatureR::Electric {
                id: e.id.clone(),
                sockets: e
                    .sockets
                    .iter()
                    .map(|s| {
                        let m = glam::DMat3::from_cols_array(&s.rows).transpose();
                        let seat = DAffine3::from_mat3_translation(m, s.at.into());
                        let pivot = DVec3::from(s.pivot);
                        let turns = s.turns.max(1);
                        // Each way it fits: the seated plug turned about its Y through the pivot.
                        let poses = (0..turns)
                            .map(|k| {
                                let a = std::f64::consts::TAU * f64::from(k) / f64::from(turns);
                                let turn =
                                    DAffine3::from_translation(pivot) * DAffine3::from_rotation_y(a) * DAffine3::from_translation(-pivot);
                                seat * turn
                            })
                            .collect();
                        (s.system, poses)
                    })
                    .collect(),
                blocked: e.sockets.iter().map(|s| s.blocked.iter().map(|&k| usize::from(k)).collect()).collect(),
                cable: e.cable.as_ref().map(|c| {
                    let dir = DVec3::from(c.dir).normalize_or(DVec3::X);
                    (c.system, c.at.into(), dir, DVec3::from(c.up).reject_from(dir).normalize_or(DVec3::Y), c.length)
                }),
                eye: e.eye.as_ref().map(|y| (y.at.into(), DVec3::from(y.dir).normalize_or(DVec3::NEG_Z), y.range)),
                device: e.device,
            },
        });
    }
    raw
}

/// A pneumatic part's resolved form, in its own frame.
pub fn air(a: &crate::schema::Air) -> FeatureR {
    FeatureR::Air {
        id: a.id.clone(),
        kind: a.kind,
        ports: a.ports.iter().map(|p| (p.id.clone(), DVec3::from(p.at), DVec3::from(p.dir).normalize_or(DVec3::Z))).collect(),
        bore: a.bore.unwrap_or(0.0),
        rod: a.rod.unwrap_or(0.0),
        volume: a.volume.unwrap_or(0.0),
        pivot: a.pivot.map(|(c, ax)| (DVec3::from(c), DVec3::from(ax).normalize_or(DVec3::X))),
        most: a.most.unwrap_or(DEFAULT_MOST),
        state: a.state,
        lever: a.lever.clone(),
    }
}

/// A pump's most pressure when its data gives none (bar, gauge): about what a hand can push (an
/// estimate).
pub const DEFAULT_MOST: f64 = 2.0;

/// A telescope's resolved form, drawn with end B `slid` out from rest.
pub(crate) fn telescope(t: &crate::schema::Telescope, slid: f64) -> FeatureR {
    let pin = DVec3::from(t.pin).normalize_or(DVec3::Z);
    FeatureR::Telescope {
        id: t.id.clone(),
        a: t.a.into(),
        b: t.b.into(),
        pin,
        pin_b: t.pin_b.map_or(pin, |p| DVec3::from(p).normalize_or(pin)),
        slide: DVec3::from(t.slide_dir()),
        slid,
        springs: t.springs(),
        min: t.min,
        max: t.max,
        rest: t.rest,
        pieces: t.pieces.clone(),
        screw: t.screw.clone(),
    }
}

pub(crate) fn apply_clear(raw: &mut Raw, clear: &Clear) {
    match clear {
        Clear::Nothing => {}
        Clear::All => {
            raw.conns.clear();
            raw.features.clear();
        }
        Clear::Ids(ids) => {
            let base = |id: &str| id.split(['#', '+']).next().unwrap_or(id).to_string();
            raw.conns.retain(|c| !ids.iter().any(|i| *i == base(&c.conn.id)));
            raw.features.retain(|f| !ids.iter().any(|i| *i == f.id()));
            raw.sockets.retain(|(id, _)| !ids.iter().any(|i| i == id));
        }
    }
}

/// A file's declared sockets, each once.
pub(crate) fn distinct_sockets(raw: &Raw) -> Vec<Socket> {
    let mut out: Vec<Socket> = Vec::new();
    for (_, s) in &raw.sockets {
        if !out.iter().any(|o| o.at.distance(s.at) < 0.5 && o.axis.dot(s.axis) > 0.999) {
            out.push(*s);
        }
    }
    out
}

/// Final assembly: apply winding-dependent gender, then merge coaxial, touching cylinder
/// pieces of the same gender (two pin halves → one pin; two hole ends → one hole).
pub(crate) fn finish(raw: &Raw) -> ResolvedPart {
    let mut cyls: Vec<Conn> = Vec::new();
    let mut others: Vec<Conn> = Vec::new();
    for rc in &raw.conns {
        let mut c = rc.conn.clone();
        if rc.by_winding
            && rc.inverted
            && let ConnKind::Cyl { gender, .. } | ConnKind::Ball { gender, .. } = &mut c.kind
        {
            *gender = gender.flipped();
        }
        match c.kind {
            ConnKind::Cyl { .. } => cyls.push(c),
            _ => {
                if !others.iter().any(|o| o.kind == c.kind && o.origin.distance(c.origin) < 0.01 && o.axis.dot(c.axis) > 0.999) {
                    others.push(c);
                }
            }
        }
    }
    let mut conns = merge_cylinders(cyls);
    conns.extend(others);
    mark_spins(&mut conns, &raw.features);
    ResolvedPart {
        conns,
        features: raw.features.clone(),
        dropped: raw.dropped,
        takes_studs: None,
        link: None,
        under: Underside { sockets: distinct_sockets(raw), ..Default::default() },
    }
}

/// Motor outputs: cylinder connectors whose axis passes through an output point spin.
pub(crate) fn mark_spins(conns: &mut [Conn], features: &[FeatureR]) {
    for f in features {
        if let FeatureR::Motor { outputs, .. } = f {
            for c in conns.iter_mut() {
                let len = c.length();
                for &p in outputs {
                    let t = (p - c.origin).dot(c.axis);
                    if len > 0.0 && (p - c.origin).reject_from(c.axis).length() < 1.0 && t > -1.0 && t < len + 1.0 {
                        c.spins = true;
                    }
                }
            }
        }
    }
}

/// One cylinder piece expressed along a group's line.
struct Piece {
    start: f64,
    end: f64,
    sections: Vec<Section>,
    caps: (bool, bool),
    friction: bool,
    id: SmolStr,
}

fn merge_cylinders(cyls: Vec<Conn>) -> Vec<Conn> {
    // Group by gender, line and size: a bar (every section r ≤ 5, like the r4 bar hole through
    // a Technic pin) never merges with a pin, hole or axle on the same line. A connector group
    // (a driving ring's ridges) never merges with ungrouped holes on its line either.
    struct Group {
        gender: Gender,
        bar: bool,
        group: Option<SmolStr>,
        base: DVec3,
        dir: DVec3,
        pieces: Vec<Piece>,
    }
    let mut groups: Vec<Group> = Vec::new();
    for c in cyls {
        let ConnKind::Cyl { gender, sections, caps, friction } = c.kind else { continue };
        let len: f64 = sections.iter().map(|s| s.length).sum();
        let bar = sections.iter().all(|s| s.radius <= 5.0);
        let g = groups.iter_mut().find(|g| {
            g.gender == gender
                && g.bar == bar
                && g.group == c.group
                && g.dir.dot(c.axis).abs() > 0.9998
                && (c.origin - g.base).reject_from(g.dir).length() < 0.05
        });
        let g = match g {
            Some(g) => g,
            None => {
                groups.push(Group { gender, bar, group: c.group.clone(), base: c.origin, dir: c.axis, pieces: Vec::new() });
                groups.last_mut().expect("just pushed")
            }
        };
        let t0 = (c.origin - g.base).dot(g.dir);
        let piece = if c.axis.dot(g.dir) > 0.0 {
            Piece { start: t0, end: t0 + len, sections, caps, friction, id: c.id }
        } else {
            let mut s = sections;
            s.reverse();
            Piece { start: t0 - len, end: t0, sections: s, caps: (caps.1, caps.0), friction, id: c.id }
        };
        g.pieces.push(piece);
    }
    let mut out = Vec::new();
    for g in groups {
        let mut pieces = g.pieces;
        pieces.sort_by(|a, b| a.start.total_cmp(&b.start).then(a.end.total_cmp(&b.end)));
        let mut cur: Option<Piece> = None;
        let flush = |p: Piece, out: &mut Vec<Conn>| {
            out.push(Conn {
                id: p.id,
                spins: false,
                group: g.group.clone(),
                origin: g.base + g.dir * p.start,
                axis: g.dir,
                kind: ConnKind::Cyl { gender: g.gender, sections: p.sections, caps: p.caps, friction: p.friction },
            });
        };
        for p in pieces {
            match &mut cur {
                Some(c) if p.start <= c.end + 0.1 => {
                    if p.end > c.end {
                        // Append the part of `p` beyond the current end.
                        let mut skip = (c.end - p.start).max(0.0);
                        for s in p.sections {
                            if skip >= s.length - 1e-9 {
                                skip -= s.length;
                                continue;
                            }
                            c.sections.push(Section { length: s.length - skip, ..s });
                            skip = 0.0;
                        }
                        c.end = p.end;
                        c.caps.1 = p.caps.1;
                    }
                    c.friction |= p.friction;
                    if !c.id.split('+').any(|x| x == p.id) {
                        c.id = SmolStr::new(format!("{}+{}", c.id, p.id));
                    }
                }
                _ => {
                    if let Some(done) = cur.take() {
                        flush(done, &mut out);
                    }
                    cur = Some(p);
                }
            }
        }
        if let Some(done) = cur {
            flush(done, &mut out);
        }
    }
    // Merge consecutive equal sections for tidy profiles.
    for c in &mut out {
        if let ConnKind::Cyl { sections, .. } = &mut c.kind {
            let mut merged: Vec<Section> = Vec::new();
            for s in sections.drain(..) {
                match merged.last_mut() {
                    Some(l) if l.kind == s.kind && (l.radius - s.radius).abs() < 1e-6 => l.length += s.length,
                    _ => merged.push(s),
                }
            }
            *sections = merged;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::schema::SecKind;

    fn cyl(origin: DVec3, axis: DVec3, gender: Gender, secs: &[(SecKind, f64, f64)]) -> Conn {
        Conn {
            id: "c".into(),
            spins: false,
            group: None,
            origin,
            axis,
            kind: ConnKind::Cyl {
                gender,
                sections: secs.iter().map(|&(kind, radius, length)| Section { kind, radius, length }).collect(),
                caps: (false, false),
                friction: false,
            },
        }
    }

    #[test]
    fn two_peg_hole_ends_merge_into_one_hole() {
        use SecKind::Round;
        // Ends at y = −10 (bore +Y) and y = +10 (bore −Y), as beams use peghole.dat.
        let top = cyl(DVec3::new(0.0, -10.0, 0.0), DVec3::Y, Gender::Female, &[(Round, 8.0, 2.0), (Round, 6.0, 8.0)]);
        let bot = cyl(DVec3::new(0.0, 10.0, 0.0), -DVec3::Y, Gender::Female, &[(Round, 8.0, 2.0), (Round, 6.0, 8.0)]);
        let out = merge_cylinders(vec![top, bot]);
        assert_eq!(out.len(), 1);
        let ConnKind::Cyl { sections, .. } = &out[0].kind else { panic!() };
        let profile: Vec<(f64, f64)> = sections.iter().map(|s| (s.radius, s.length)).collect();
        assert_eq!(profile, [(8.0, 2.0), (6.0, 16.0), (8.0, 2.0)]);
        assert_eq!(out[0].origin, DVec3::new(0.0, -10.0, 0.0));
    }

    #[test]
    fn different_lines_or_genders_stay_apart() {
        use SecKind::Round;
        let a = cyl(DVec3::ZERO, DVec3::X, Gender::Male, &[(Round, 6.0, 20.0)]);
        let b = cyl(DVec3::new(0.0, 20.0, 0.0), DVec3::X, Gender::Male, &[(Round, 6.0, 20.0)]);
        let c = cyl(DVec3::new(20.0, 0.0, 0.0), DVec3::X, Gender::Female, &[(Round, 6.0, 20.0)]);
        assert_eq!(merge_cylinders(vec![a, b, c]).len(), 3);
    }

    #[test]
    fn grids_expand_centered() {
        let g = Grid { count: [3, 1, 1], step: [20.0, 0.0, 0.0], centered: true };
        let xs: Vec<f64> = grid_offsets(Some(&g)).iter().map(|(o, _)| o.x).collect();
        assert_eq!(xs, [-20.0, 0.0, 20.0]);
    }
}
