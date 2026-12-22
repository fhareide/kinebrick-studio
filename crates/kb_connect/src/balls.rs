//! Balls in their sockets: a tow ball in a link's socket, a wheel spindle driver's ball in a
//! steering hub or a constant-velocity joint.
//!
//! A ball in a socket holds the two parts together and lets them turn any way about its centre
//! (a spherical joint). The graph's joints are one line each, so a ball joint is listed apart
//! ([`crate::ConnectivityGraph::balls`]): it joins the parts (what is held to what: building
//! instructions), and the mechanism makes its joints from the list (`kb_mech::BallJoint`, and
//! a ball closing a loop).
//!
//! A **constant-velocity joint** also drives: when both parts are keyed to an axle on the line
//! through the ball (a spindle driver on its drive axle, a steering hub's axle hole), one turns
//! the other 1:1 about its own shaft, at any angle between them ([`MeshKind::Cv`]). A tow ball on
//! a round pin is not keyed, and only holds.

use crate::PartInst;
use crate::gears::{GearMesh, MeshKind, NO_FEATURE};
use crate::graph::{ConnectivityGraph, Line3};
use crate::matching::ConnInst;
use glam::DVec3;
use kb_partdata::{ConnKind, Gender, SecKind};

/// A ball and a socket meet when their centres are this close (LDU).
const SEAT: f64 = 1.0;
/// And their radii this close (LDU).
const RADIUS: f64 = 0.5;
/// A shaft's line passes this close to the ball's centre (LDU).
const ON_LINE: f64 = 0.5;

/// A ball in a socket.
#[derive(Debug, Clone, PartialEq)]
pub struct BallJoint {
    /// The part with the ball, and the part with the socket.
    pub male: u32,
    pub female: u32,
    /// The ball's centre (model space).
    pub center: DVec3,
    /// A constant-velocity joint: both parts keyed to an axle through the ball; each one's shaft,
    /// pointing along the drive line (from the male's side to the female's).
    pub cv: Option<(Line3, Line3)>,
}

/// Every ball seated in a socket of another part (each ball in the nearest socket).
pub(crate) fn find_balls(parts: &[PartInst], conns: &[ConnInst]) -> Vec<BallJoint> {
    let ball = |c: &ConnInst| match c.def(parts).kind {
        ConnKind::Ball { gender, radius } => Some((gender, radius)),
        _ => None,
    };
    let sockets: Vec<(&ConnInst, f64)> = conns.iter().filter_map(|c| ball(c).filter(|b| b.0 == Gender::Female).map(|b| (c, b.1))).collect();
    let mut out = Vec::new();
    for m in conns {
        let Some((Gender::Male, r)) = ball(m) else { continue };
        let seat = sockets
            .iter()
            .filter(|(f, fr)| f.part != m.part && (fr - r).abs() <= RADIUS && f.origin.distance(m.origin) <= SEAT)
            .min_by(|a, b| a.0.origin.distance(m.origin).total_cmp(&b.0.origin.distance(m.origin)));
        let Some((f, _)) = seat else { continue };
        let center = (m.origin + f.origin) / 2.0;
        let cv = match (shaft(parts, m.part, center), shaft(parts, f.part, center)) {
            // Into the male part, and into the female one: the drive line runs from one to the
            // other, so the male's shaft points out of it towards the ball.
            (Some(into_m), Some(into_f)) => Some((Line3 { point: center, dir: -into_m }, Line3 { point: center, dir: into_f })),
            _ => None,
        };
        out.push(BallJoint { male: m.part, female: f.part, center, cv });
    }
    out
}

/// The direction into part `p` along its axle-keyed shaft through `center`, if it has one: a
/// cylinder connector with an axle section whose line passes through the ball.
fn shaft(parts: &[PartInst], p: u32, center: DVec3) -> Option<DVec3> {
    let part = &parts[p as usize];
    part.data.conns.iter().find_map(|c| {
        let ConnKind::Cyl { sections, .. } = &c.kind else { return None };
        if !sections.iter().any(|s| s.kind == SecKind::Axle) {
            return None;
        }
        let origin = part.xform.transform_point3(c.origin);
        let axis = (part.xform.matrix3 * c.axis).normalize_or_zero();
        let off = center - origin;
        if off.reject_from(axis).length() > ON_LINE {
            return None;
        }
        // The connector's middle is on the part's side of the ball.
        let middle = origin + axis * (c.length() / 2.0);
        let into = (middle - center).dot(axis);
        (into.abs() > 1e-6).then(|| axis * into.signum())
    })
}

/// The 1:1 couplings of the constant-velocity joints between parts of different bodies.
pub(crate) fn cv_meshes(g: &ConnectivityGraph) -> Vec<GearMesh> {
    g.balls
        .iter()
        .filter_map(|b| {
            let (a, f) = b.cv?;
            let (ca, cf) = (g.cluster_of.get(b.male as usize)?, g.cluster_of.get(b.female as usize)?);
            (ca != cf).then_some(GearMesh {
                a: (b.male, NO_FEATURE),
                b: (b.female, NO_FEATURE),
                kind: MeshKind::Cv,
                ratio: 1.0,
                contact: b.center,
                phase_error: None,
                forced: false,
                axes: Some((a, f)),
            })
        })
        .collect()
}
