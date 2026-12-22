//! Turn on pivot (Build): the selection's body nearest the frame turns about its own joint, and
//! everything that hangs from it turns along, while the rest of the model stays where it is. The
//! gears it takes out of mesh are put back in a tooth further on: a gear arm re-indexed on its
//! rack, a crank set a few teeth round against its train.
//!
//! *Select linked* (L) picks such a group: a part's body and every body below it in the
//! mechanism (away from the frame); loose parts added to it by hand (joined to nothing) ride
//! along. R turns it: the pointer going round the axle turns it in whole teeth of the gears it
//! re-meshes (Ctrl: degrees, Alt: freely); a click or Enter keeps the new pose as one undo step,
//! Esc puts it back. Within a few degrees of meshing a rack that just misses its gear it goes
//! there ([`rack_settle`]); letting go of a Swing near it does the same.
//!
//! A fitted linear actuator turns by its input instead ([`PivotTurn::screw`]): the pointer going
//! round turns the input as a drive-mode drag does (geared up), its screw moves the piston, and
//! what the piston holds moves with it.

use glam::{DQuat, DVec2};
use kb_connect::{ConnectivityGraph, PartInst};
use kb_math::det::Det;
use kb_mech::{BodyId, Mechanism};
use kb_partdata::FeatureR;

/// The step without gears to re-mesh, and with Ctrl (degrees).
const PLAIN_STEP: f64 = 15.0;
const FINE_STEP: f64 = 1.0;
/// Pixels of sideways pointer motion per radian when the axle is seen edge-on.
const EDGE_ON_PX: f64 = 100.0;
/// A turn within this of meshing a rack it carries (or a gear on a rack) goes the rest of the
/// way (degrees): the mesh is a fraction of a degree wide on a long arm.
pub const RACK_SNAP: f64 = 4.0;

/// Which bodies are `top` or below it in the mechanism's tree.
pub fn subtree(mech: &Mechanism, top: BodyId) -> Vec<bool> {
    (0..mech.bodies.len())
        .map(|b| {
            let mut x = Some(b as BodyId);
            while let Some(y) = x {
                if y == top {
                    return true;
                }
                x = mech.bodies[y as usize].parent;
            }
            false
        })
        .collect()
}

/// Of `bodies`, the one nearest the frame (fewest joints up to its root).
pub fn top_body(mech: &Mechanism, bodies: impl IntoIterator<Item = BodyId>) -> Option<BodyId> {
    let depth = |mut b: BodyId| {
        let mut n = 0;
        while let Some(p) = mech.bodies[b as usize].parent {
            n += 1;
            b = p;
        }
        n
    };
    bodies.into_iter().min_by_key(|&b| (depth(b), b))
}

/// The turn of `body` about its joint (rad, from where the mechanism has it now) that brings a
/// rack just missing its gear onto the meshing distance, when a rack or the gear turns with it
/// (`body` and below in the tree) and the other doesn't: `None` when none is that close, or
/// more than [`RACK_SNAP`] away.
pub fn rack_settle(mech: &Mechanism, graph: &ConnectivityGraph, parts: &[PartInst], body: BodyId) -> Option<f64> {
    let coord = mech.bodies.get(body as usize)?.coord.filter(|_| mech.bodies[body as usize].axis.is_some())?;
    let inside = subtree(mech, body);
    let posed = |m: &Mechanism| -> Vec<PartInst> {
        parts
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let mut p = p.clone();
                if let Some(&b) = graph.cluster_of.get(i) {
                    p.xform = m.poses[b as usize] * p.xform;
                }
                p
            })
            .collect()
    };
    let body_of = |p: u32| graph.cluster_of.get(p as usize).map(|&b| inside[b as usize]);
    let now = posed(mech);
    let miss = kb_connect::rack_misses(&now, graph)
        .into_iter()
        .filter(|r| body_of(r.gear.0).is_some_and(|g| body_of(r.racks[0].0).is_some_and(|k| g != k)))
        .min_by(|a, b| a.off.abs().total_cmp(&b.off.abs()))?;
    let mut t = mech.clone();
    let start = mech.q[coord];
    let mut off_at = |a: f64| {
        t.q[coord] = start + a;
        t.update_poses();
        kb_connect::rack_offset(&posed(&t), miss.gear, miss.racks[0])
    };
    // Secant steps from here and half a degree on.
    let (mut a0, mut o0) = (0.0, miss.off);
    let mut a1 = 0.5_f64.to_radians();
    let mut o1 = off_at(a1)?;
    for _ in 0..8 {
        if (o1 - o0).abs() < 1e-9 {
            return None;
        }
        let a2 = a1 - o1 * (a1 - a0) / (o1 - o0);
        if a2.abs() > (2.0 * RACK_SNAP).to_radians() {
            return None;
        }
        (a0, o0, a1) = (a1, o1, a2);
        o1 = off_at(a1)?;
        if o1.abs() < 0.05 {
            break;
        }
    }
    (o1.abs() < 0.5 && a1.abs() <= RACK_SNAP.to_radians()).then_some(a1)
}

fn gcd(a: u32, b: u32) -> u32 {
    if b == 0 { a } else { gcd(b, a % b) }
}

/// The tooth counts of gears turning on `top`'s axle inside the subtree that mesh with gears
/// (or racks) outside it: turned by a whole tooth of each, they mesh again. A worm counts its
/// starts.
fn remeshing_teeth(mech: &Mechanism, graph: &ConnectivityGraph, parts: &[PartInst], top: BodyId, inside: &[bool]) -> Vec<u32> {
    let Some(axis) = mech.bodies[top as usize].axis else { return Vec::new() };
    let teeth = |(p, f): (u32, u32)| match parts.get(p as usize)?.data.features.get(f as usize)? {
        FeatureR::Gear { teeth, .. } => Some(*teeth),
        FeatureR::Worm { starts, .. } => Some(*starts),
        _ => None,
    };
    let mut out = Vec::new();
    for c in &mech.couplings {
        let Some(m) = graph.meshes.get(c.mesh) else { continue };
        let (moved, line, side) = match (inside[c.a as usize], inside[c.b as usize]) {
            (true, false) => (c.a, c.a_line, m.a),
            (false, true) => (c.b, c.b_line, m.b),
            _ => continue,
        };
        if inside[moved as usize] && line.same_as(&axis, 1.0) {
            out.extend(teeth(side));
        }
    }
    for r in &mech.racks {
        let line = kb_connect::Line3 { point: r.center, dir: r.axis };
        if inside[r.gear as usize] && !inside[r.rack as usize] && line.same_as(&axis, 1.0) {
            out.extend(graph.racks.get(r.mesh).and_then(|m| teeth(m.gear)));
        }
    }
    out
}

/// A turn in progress.
#[derive(Debug, Clone)]
pub struct PivotTurn {
    /// The body turned (its joint is the pivot) and its coordinate.
    pub body: BodyId,
    coord: usize,
    /// Loose bodies (joined to nothing) that turn with it as if fixed to it.
    riders: Vec<BodyId>,
    /// The coordinate before the turn.
    start: f64,
    /// The gears it re-meshes: their tooth counts, and the angle that re-meshes them all (rad).
    pub teeth: Vec<u32>,
    pub tooth: Option<f64>,
    /// The pointer last frame (none before the first).
    last: Option<DVec2>,
    /// The turn the pointer asked for, and the turn given (snapped), rad.
    wanted: f64,
    pub angle: f64,
    /// The turn (rad, from the start) that meshes a rack just missing its gear: the pointer
    /// near it snaps there ([`RACK_SNAP`]).
    pub rack: Option<f64>,
    /// Turning a linear actuator by its input, not a body on its pivot.
    screw: Option<ScrewTurn>,
}

/// A linear actuator turned by its input ([`PivotTurn::screw`]).
#[derive(Debug, Clone)]
struct ScrewTurn {
    /// The screw (index into [`Mechanism::screws`]), how far out its piston was, and how far it
    /// has moved since.
    si: usize,
    out: f64,
    moved: f64,
    /// Where the input is (grabbed there), and every coordinate before the turn.
    centre: glam::DVec3,
    q: Vec<f64>,
    /// The drag turning the input, from the first pointer on.
    drag: Option<crate::drag::DriveDrag>,
}

impl PivotTurn {
    /// Starts turning `top` about its joint, with loose `riders`. An error says why it can't turn.
    pub fn start(
        mech: &Mechanism,
        graph: &ConnectivityGraph,
        parts: &[PartInst],
        top: BodyId,
        riders: Vec<BodyId>,
    ) -> Result<Self, String> {
        let b = &mech.bodies[top as usize];
        if b.parent.is_none() {
            return Err("That is the frame: it has no pivot to turn on.".into());
        }
        let (Some(_), Some(coord)) = (b.axis, b.coord) else {
            return Err("It does not turn on a pivot (it is fixed, or slides).".into());
        };
        let inside = subtree(mech, top);
        let teeth = remeshing_teeth(mech, graph, parts, top, &inside);
        let common = teeth.iter().copied().fold(0, gcd);
        let tooth = (common > 0).then(|| std::f64::consts::TAU / f64::from(common));
        let rack = rack_settle(mech, graph, parts, top);
        Ok(Self { body: top, coord, riders, start: mech.q[coord], teeth, tooth, last: None, wanted: 0.0, angle: 0.0, rack, screw: None })
    }

    /// Starts turning linear actuator `si` by its input (at `centre`): its piston moves, and what
    /// it holds moves with it.
    pub fn screw(mech: &Mechanism, si: usize, centre: glam::DVec3) -> Result<Self, String> {
        let input = mech.screws.get(si).ok_or("That is not a linear actuator.")?.input;
        let coord = mech.bodies[input as usize].coord.ok_or("Its input does not turn.")?;
        Ok(Self {
            body: input,
            coord,
            riders: Vec::new(),
            start: mech.q[coord],
            teeth: Vec::new(),
            tooth: None,
            last: None,
            wanted: 0.0,
            angle: 0.0,
            rack: None,
            screw: Some(ScrewTurn { si, out: mech.screw_out(si), moved: 0.0, centre, q: mech.q.clone(), drag: None }),
        })
    }

    /// Turns by the pointer going round the axle since last frame: in steps of one tooth of the
    /// gears it re-meshes (15° without), `fine` (Ctrl) in degrees, `free` (Alt) not snapped.
    pub fn drag(&mut self, mech: &mut Mechanism, proj: &crate::drag::Projector, pointer: DVec2, fine: bool, free: bool) {
        if let Some(s) = &mut self.screw {
            // The input as a drive-mode drag turns it; Ctrl a quarter as fast.
            if s.drag.is_none() {
                s.drag = crate::drag::DriveDrag::grab(mech, self.body, s.centre, 10.0, proj, pointer);
            }
            if let Some(d) = &mut s.drag {
                let pace = crate::drag::Pace { scale: if fine { 0.25 } else { 1.0 }, ..Default::default() };
                d.drag(mech, proj, pointer, 1.0 / 60.0, pace);
            }
            self.angle = mech.q[self.coord] - self.start;
            s.moved = mech.screw_out(s.si) - s.out;
            return;
        }
        if let Some(last) = self.last.replace(pointer) {
            self.wanted += self.swept(mech, proj, last, pointer);
        }
        let step = if free {
            None
        } else if fine {
            Some(FINE_STEP.to_radians())
        } else {
            Some(self.tooth.unwrap_or(PLAIN_STEP.to_radians()))
        };
        self.angle = step.map_or(self.wanted, |s| (self.wanted / s).round() * s);
        // Near the turn that meshes a rack: that turn (not with Alt).
        if let Some(r) = self.rack.filter(|r| !free && (self.wanted - r).abs() < RACK_SNAP.to_radians()) {
            self.angle = r;
        }
        self.set(mech, self.angle);
    }

    /// Turns to `angle` (rad) from where it started.
    pub fn set(&mut self, mech: &mut Mechanism, angle: f64) {
        if let Some(s) = &mut self.screw {
            // An actuator's input, driven there a little at a time (what it holds follows).
            let saved = std::mem::take(&mut mech.drivers);
            let dt = 1.0 / 60.0;
            for _ in 0..10_000 {
                let left = self.start + angle - mech.q[self.coord];
                if left.abs() < 1e-9 {
                    break;
                }
                mech.drivers = vec![kb_mech::Driver { body: self.body, speed: left.clamp(-0.5, 0.5) / dt, reference: None }];
                mech.rebuild_islands();
                let before = mech.q[self.coord];
                mech.step(dt);
                if (mech.q[self.coord] - before).abs() < 1e-12 {
                    break;
                }
            }
            mech.drivers = saved;
            mech.rebuild_islands();
            self.angle = mech.q[self.coord] - self.start;
            s.moved = mech.screw_out(s.si) - s.out;
            return;
        }
        self.angle = angle;
        mech.q[self.coord] = self.start + angle;
        mech.update_poses();
        // Loose parts at rest: they move as the turned body does.
        let pose = mech.poses[self.body as usize];
        for &r in &self.riders {
            mech.poses[r as usize] = pose;
        }
    }

    /// Puts it back where it was.
    pub fn cancel(&mut self, mech: &mut Mechanism) {
        if let Some(s) = &mut self.screw {
            if let Some(d) = s.drag.take() {
                d.release(mech);
            }
            mech.q.clone_from(&s.q);
            mech.update_poses();
            mech.rebuild_islands();
            return;
        }
        mech.q[self.coord] = self.start;
        mech.update_poses();
    }

    /// Ends it where it is (before the pose is kept): an actuator's drag lets go.
    pub fn finish(&mut self, mech: &mut Mechanism) {
        if let Some(d) = self.screw.as_mut().and_then(|s| s.drag.take()) {
            d.release(mech);
        }
    }

    /// The angle (rad, about the joint) the pointer went round the axle from `from` to `to`; seen
    /// edge-on, its sideways motion.
    fn swept(&self, mech: &Mechanism, proj: &crate::drag::Projector, from: DVec2, to: DVec2) -> f64 {
        let b = &mech.bodies[self.body as usize];
        let Some(a) = b.axis else { return 0.0 };
        let pose = mech.poses[self.body as usize];
        let ax = pose.transform_vector3(a.dir).normalize_or_zero();
        let c0 = pose.transform_point3(a.point);
        let c = c0 + ax * (pose.transform_point3(b.center) - c0).dot(ax);
        let round = || {
            let cs = proj.screen(c)?;
            let (u0, u1) = (from - cs, to - cs);
            if u0.length() < 6.0 || u1.length() < 6.0 {
                return None;
            }
            // How the axle's turning goes round on screen (its sense, and its speed at a slant).
            let r = ax.any_orthonormal_vector() * 30.0;
            let h = 1e-3;
            let (g0, g1) = (proj.screen(c + r)? - cs, proj.screen(c + DQuat::from_axis_angle(ax, h) * r)? - cs);
            let rate = g0.perp_dot(g1).datan2(g0.dot(g1)) / h;
            (rate.abs() > 0.2).then(|| u0.perp_dot(u1).datan2(u0.dot(u1)) / rate)
        };
        round().unwrap_or((to.x - from.x) / EDGE_ON_PX)
    }

    /// The banner while turning.
    pub fn banner(&self) -> String {
        if let Some(s) = &self.screw {
            return format!(
                "Turn the actuator's input: {:+.1} turns, the piston {:+.1} LDU {}",
                self.angle / std::f64::consts::TAU,
                s.moved.abs(),
                if s.moved < 0.0 { "in" } else { "out" }
            );
        }
        let deg = self.angle.to_degrees();
        let how = match (self.tooth, self.teeth.as_slice()) {
            (Some(t), [one]) => format!("{:+.0} teeth of the {one}T ({deg:+.1}°)", self.angle / t),
            (Some(t), _) => format!("{:+.0} steps of {:.1}° ({deg:+.1}°), so every gear meshes again", self.angle / t, t.to_degrees()),
            (None, _) => format!("{deg:+.1}°"),
        };
        let meshed = if self.rack == Some(self.angle) { ", the rack in mesh" } else { "" };
        format!("Turn on pivot: {how}{meshed}")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{DAffine3, DVec3};
    use kb_partdata::{Conn, ConnKind, GearKind, Gender, ResolvedPart, SecKind, Section};
    use std::sync::Arc;

    fn cyl(x: f64, y: f64, gender: Gender, kind: SecKind, len: f64) -> Conn {
        Conn {
            id: "c".into(),
            spins: false,
            group: None,
            origin: DVec3::new(x, y, -30.0),
            axis: DVec3::Z,
            kind: ConnKind::Cyl {
                gender,
                sections: vec![Section { kind, radius: 6.0, length: len }],
                caps: (false, false),
                friction: false,
            },
        }
    }

    fn part(conns: Vec<Conn>, features: Vec<FeatureR>) -> PartInst {
        PartInst {
            xform: DAffine3::IDENTITY,
            data: Arc::new(ResolvedPart { conns, features, dropped: 0, takes_studs: None, link: None, under: Default::default() }),
            bounds: None,
        }
    }

    fn gear(teeth: u32, x: f64) -> FeatureR {
        FeatureR::Gear {
            id: "g".into(),
            teeth,
            kind: GearKind::Spur,
            center: DVec3::new(x, 0.0, 0.0),
            axis: DVec3::Z,
            pitch_radius: 1.25 * f64::from(teeth),
            face_width: 9.5,
            ref_dir: DVec3::X,
            tooth_phase_deg: 0.0,
        }
    }

    /// A frame with shafts at x = 0 (a 24T and an arm pinned to it) and x = 50 (a 16T).
    fn rig() -> (Mechanism, ConnectivityGraph, Vec<PartInst>) {
        let parts = vec![
            part(vec![cyl(0.0, 0.0, Gender::Female, SecKind::Round, 20.0), cyl(50.0, 0.0, Gender::Female, SecKind::Round, 20.0)], vec![]),
            // The 24T's shaft, with a hole for the arm's pin at (0, 40).
            part(
                vec![
                    cyl(0.0, 0.0, Gender::Male, SecKind::Axle, 40.0),
                    Conn { origin: DVec3::new(0.0, 40.0, 10.0), ..cyl(0.0, 40.0, Gender::Female, SecKind::Round, 10.0) },
                ],
                vec![gear(24, 0.0)],
            ),
            part(vec![cyl(50.0, 0.0, Gender::Male, SecKind::Axle, 40.0)], vec![gear(16, 50.0)]),
            // An arm hanging on the shaft's pin.
            part(vec![Conn { origin: DVec3::new(0.0, 40.0, 10.0), ..cyl(0.0, 40.0, Gender::Male, SecKind::Round, 10.0) }], vec![]),
        ];
        let g = kb_connect::build(&parts);
        let m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
        (m, g, parts)
    }

    fn body(m: &Mechanism, p: u32) -> BodyId {
        m.bodies.iter().position(|b| b.parts.contains(&p)).unwrap() as BodyId
    }

    #[test]
    fn the_24t_turns_alone_in_whole_teeth_and_takes_its_arm_along() {
        let (mut m, g, parts) = rig();
        let (shaft, other, arm) = (body(&m, 1), body(&m, 2), body(&m, 3));
        let inside = subtree(&m, shaft);
        assert!(inside[shaft as usize] && inside[arm as usize] && !inside[other as usize], "the arm hangs on the 24T");
        assert_eq!(top_body(&m, [arm, shaft]), Some(shaft));
        let mut t = PivotTurn::start(&m, &g, &parts, shaft, Vec::new()).unwrap();
        assert_eq!(t.teeth, vec![24]);
        assert!((t.tooth.unwrap() - 15f64.to_radians()).abs() < 1e-12);
        // 40° asked for: snapped to 3 teeth; the 16T it meshes with stays put.
        t.wanted = 40f64.to_radians();
        let proj = crate::drag::Projector::new(glam::Mat4::IDENTITY, 0.0, 0.0, 100.0, 100.0);
        t.last = Some(DVec2::ZERO);
        t.drag(&mut m, &proj, DVec2::ZERO, false, false);
        assert!((t.angle - 45f64.to_radians()).abs() < 1e-12, "{}", t.angle.to_degrees());
        let k = m.bodies[other as usize].coord.unwrap();
        assert_eq!(m.q[k], 0.0);
        // The arm's pin went round with the shaft.
        let pin = m.poses[arm as usize].transform_point3(DVec3::new(0.0, 40.0, 0.0));
        assert!(pin.distance(DVec3::new(0.0, 40.0, 0.0)) > 20.0, "{pin:?}");
        t.cancel(&mut m);
        assert!(m.poses[arm as usize].abs_diff_eq(DAffine3::IDENTITY, 1e-9));
    }

    #[test]
    fn a_rack_just_missing_its_gear_settles_into_mesh() {
        // The arm carries a rack along X whose pitch line is 3 LDU too far above the 16T.
        let (_, _, mut parts) = rig();
        let rack = FeatureR::Rack {
            id: "r".into(),
            center: DVec3::new(50.0, 23.0, 0.0),
            dir: DVec3::X,
            normal: DVec3::NEG_Y,
            length: 40.0,
            face_width: 9.5,
            teeth: 13,
        };
        parts[3] = part(parts[3].data.conns.clone(), vec![rack]);
        let g = kb_connect::build(&parts);
        let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
        assert!(g.racks.is_empty(), "it misses at rest");
        let (arm, gear) = (body(&m, 3), (2, 0));
        let off = |m: &Mechanism| {
            let posed: Vec<PartInst> = parts
                .iter()
                .enumerate()
                .map(|(i, p)| PartInst { xform: m.poses[g.cluster_of[i] as usize] * p.xform, ..p.clone() })
                .collect();
            kb_connect::rack_offset(&posed, gear, (3, 0)).unwrap()
        };
        assert!((off(&m) - 3.0).abs() < 1e-9);
        let turn = rack_settle(&m, &g, &parts, arm).expect("within reach");
        assert!(turn.abs() < RACK_SNAP.to_radians(), "{}", turn.to_degrees());
        // Turning the arm so: in mesh.
        let mut t = PivotTurn::start(&m, &g, &parts, arm, Vec::new()).unwrap();
        assert_eq!(t.rack, Some(turn));
        t.set(&mut m, turn);
        assert!(off(&m).abs() < 0.05, "{}", off(&m));
        // Turned far off, nothing to settle onto.
        t.set(&mut m, 30f64.to_radians());
        assert_eq!(rack_settle(&m, &g, &parts, arm), None);
    }

    #[test]
    fn the_frame_and_fixed_parts_do_not_turn() {
        let (m, g, parts) = rig();
        assert!(PivotTurn::start(&m, &g, &parts, m.ground, Vec::new()).is_err());
    }
}
