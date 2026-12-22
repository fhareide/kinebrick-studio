//! Closing a linkage in Build (plan `build-helpers.md` B3, decisions 9–11).
//!
//! With the Swing tool, a part that turns on a pin or axle (a beam pinned to the frame or to a
//! turning arm) swings about it when dragged, and the mechanism follows (Alt moves it freely). While
//! it swings, its free pins and holes look for a pin or hole of the other gender on another body
//! nearby. With one in reach, a copy of the mechanism closes the gap
//! ([`kb_mech::Mechanism::close_gap`]): everything the mechanism lets move, moves as little as
//! possible. The view shows that pose, and letting go writes it into the model (one undo step).
//! Out of reach, the banner says how far.

use crate::model::Model;
use kb_connect::Line3;
use kb_mech::{BodyId, Mechanism};
use kb_partdata::{ConnKind, Gender};

/// How near (LDU, across the axes) a free pin or hole has to come to a target to try closing.
const REACH: f64 = 12.0;
/// A closure that leaves more than this gap (LDU) is out of reach.
const CLOSED: f64 = 0.5;

/// The loop being closed while a hanging part swings.
#[derive(Debug, Clone)]
pub struct Closing {
    /// The mechanism with the gap closed (or as near as it came).
    pub trial: Mechanism,
    pub gap: f64,
    /// The two parts being joined (graph part indices): the swinging part's, the target's.
    pub parts: (u32, u32),
}

impl Closing {
    pub fn closed(&self) -> bool {
        self.gap < CLOSED
    }
}

/// Why a part can't swing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NoSwing {
    /// No mechanism yet, or the part has no connections in it.
    NotJoined,
    /// It is the frame, or rigidly part of it.
    Frame,
    /// It stands on its own, joined to nothing it could turn on.
    Loose,
    /// Its joint slides rather than turns.
    Slides,
    /// Its joint can't move (a locked slide, or held another way).
    Held,
}

impl NoSwing {
    /// For "Can't swing this part: …".
    pub fn reason(self) -> &'static str {
        match self {
            NoSwing::NotJoined => "it has no pins, holes or axles joined to the rest",
            NoSwing::Frame => "it is part of the frame, which stands still",
            NoSwing::Loose => "it isn't on a pin or axle it could turn on",
            NoSwing::Slides => "its joint slides rather than turns",
            NoSwing::Held => "its joint is held so it can't turn",
        }
    }
}

/// The body instance `inst` swings on: one that turns about its parent on a pin or axle, a beam
/// pinned to the frame or to a turning arm, or a gear on its axle. What hangs from it and any loop
/// through it follow it, as a drag in Drive mode.
pub fn swinging(m: &Model, inst: usize) -> Result<BodyId, NoSwing> {
    let mech = m.mech.as_ref().ok_or(NoSwing::NotJoined)?;
    let b = m.body_of_instance(inst).ok_or(NoSwing::NotJoined)?;
    swing_body(mech, b)
}

/// [`swinging`] for body `b` of `mech`.
pub fn swing_body(mech: &Mechanism, b: BodyId) -> Result<BodyId, NoSwing> {
    let body = &mech.bodies[b as usize];
    if b == mech.ground {
        return Err(NoSwing::Frame);
    }
    if body.parent.is_none() || body.axis.is_none() && body.slide.is_none() {
        return Err(NoSwing::Loose);
    }
    match (body.coord, body.slide) {
        (Some(_), None) => Ok(b),
        (Some(_), Some(_)) => Err(NoSwing::Slides),
        (None, _) => Err(NoSwing::Held),
    }
}

/// A cylinder connector of a part: its gender, axis line (model space at rest) and length.
struct Cyl {
    part: u32,
    gender: Gender,
    line: Line3,
    length: f64,
}

fn cylinders(m: &Model, parts: impl IntoIterator<Item = u32>) -> Vec<Cyl> {
    let Some(c) = &m.conn else { return Vec::new() };
    parts
        .into_iter()
        .flat_map(|p| {
            let inst = &c.parts[p as usize];
            inst.data.conns.iter().filter_map(move |k| match &k.kind {
                ConnKind::Cyl { gender, .. } => Some(Cyl {
                    part: p,
                    gender: *gender,
                    line: Line3 { point: inst.xform.transform_point3(k.origin), dir: (inst.xform.matrix3 * k.axis).normalize_or_zero() },
                    length: k.length(),
                }),
                _ => None,
            })
        })
        .collect()
}

/// Tries to close a loop from swinging body `b`: its free pins and holes against the nearest
/// pin or hole of the other gender on another body (not one it is joined to already: its pivot's,
/// what hangs from it, the other end of a loop through it), in the current pose.
pub fn try_close(m: &Model, b: BodyId) -> Option<Closing> {
    let (mech, conn) = (m.mech.as_ref()?, m.conn.as_ref()?);
    let pivot = mech.bodies[b as usize].axis?;
    let joined = joined_to(mech, b);
    let pose = |body: BodyId, l: &Line3| {
        let x = mech.poses[body as usize];
        Line3 { point: x.transform_point3(l.point), dir: (x.matrix3 * l.dir).normalize_or_zero() }
    };
    // The swinging part's connectors off its pivot axis (the pivot is joined already).
    let own: Vec<Cyl> = cylinders(m, mech.bodies[b as usize].parts.iter().copied())
        .into_iter()
        .filter(|k| (k.line.point - pivot.point).reject_from(pivot.dir).length() > 1.0)
        .collect();
    if own.is_empty() {
        return None;
    }
    let mut best: Option<(f64, usize, Cyl, BodyId)> = None;
    for (oi, o) in own.iter().enumerate() {
        let ow = pose(b, &o.line);
        for (p, part) in conn.parts.iter().enumerate() {
            let other = conn.graph.cluster_of[p];
            if other == b || joined.contains(&other) || part.data.conns.is_empty() {
                continue;
            }
            // Parts far from the connector are skipped before their connectors are looked at.
            let here = mech.poses[other as usize].transform_point3(part.xform.translation);
            if here.distance(ow.point) > 400.0 {
                continue;
            }
            for k in cylinders(m, [p as u32]) {
                if k.gender == o.gender {
                    continue;
                }
                let kw = pose(other, &k.line);
                if kw.dir.dot(ow.dir).abs() < 0.995 {
                    continue;
                }
                let across = (ow.point - kw.point).reject_from(kw.dir).length();
                let along = (ow.point - kw.point).dot(kw.dir);
                if across > REACH || along.abs() > k.length.max(o.length) + 4.0 {
                    continue;
                }
                if best.as_ref().is_none_or(|(d, ..)| across < *d) {
                    best = Some((across, oi, k, other));
                }
            }
        }
    }
    let (_, oi, target, other) = best?;
    let o = &own[oi];
    // The target's axis at rest, shifted along itself to where the swinging connector sits along
    // it now (an inserted pin keeps its depth); the swinging end points the same way.
    let (ow, kw) = (pose(b, &o.line), pose(other, &target.line));
    let along = (ow.point - kw.point).dot(kw.dir);
    let line = Line3 { point: target.line.point + target.line.dir * along, dir: target.line.dir };
    let to = Line3 { point: o.line.point, dir: if ow.dir.dot(kw.dir) < 0.0 { -o.line.dir } else { o.line.dir } };
    let mut trial = mech.clone();
    trial.drivers.clear();
    trial.rebuild_islands();
    let gap = trial.close_gap(other, b, line, to);
    Some(Closing { trial, gap, parts: (o.part, target.part) })
}

/// The bodies `b` is joined to by a joint: its parent, its children, the other ends of loops.
fn joined_to(mech: &Mechanism, b: BodyId) -> Vec<BodyId> {
    let parent = mech.bodies[b as usize].parent;
    let children = (0..mech.bodies.len() as BodyId).filter(|&o| mech.bodies[o as usize].parent == Some(b));
    let looped = mech.closures.iter().filter_map(|c| match (c.a == b, c.b == b) {
        (true, _) => Some(c.b),
        (_, true) => Some(c.a),
        _ => None,
    });
    parent.into_iter().chain(children).chain(looped).collect()
}

/// The banner while a part swings.
pub fn banner(m: &Model, name: &dyn Fn(u32) -> String) -> String {
    match &m.closing {
        Some(c) if c.closed() => {
            let moved = m.mech.as_ref().map_or(0, |now| moved_bodies(now, &c.trial).len());
            format!(
                "Let go to connect {} to {}: {moved} bod{} move to close the loop · Alt: move freely",
                name(c.parts.0),
                name(c.parts.1),
                if moved == 1 { "y" } else { "ies" }
            )
        }
        Some(c) => format!("{} can't reach {}: {:.1} LDU short · Alt: move freely", name(c.parts.0), name(c.parts.1), c.gap),
        None => "Swinging on its pin: bring a free pin or hole onto another to close a loop · Alt: move freely".to_string(),
    }
}

/// Bodies whose pose differs between two mechanisms (what closing the loop moves).
pub fn moved_bodies(a: &Mechanism, b: &Mechanism) -> Vec<BodyId> {
    (0..a.poses.len().min(b.poses.len())).filter(|&i| !a.poses[i].abs_diff_eq(b.poses[i], 1e-9)).map(|i| i as BodyId).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{DAffine3, DVec3};
    use kb_connect::PartInst;
    use kb_partdata::{Conn, ResolvedPart, SecKind, Section};
    use std::sync::Arc;

    /// A part with pins and holes along Z at (x, y, z).
    fn bar(pins: &[(f64, f64, f64)], holes: &[(f64, f64, f64)]) -> PartInst {
        let at = |&(x, y, z): &(f64, f64, f64), gender| Conn {
            id: "c".into(),
            spins: false,
            group: None,
            origin: DVec3::new(x, y, z),
            axis: DVec3::Z,
            kind: ConnKind::Cyl {
                gender,
                sections: vec![Section { kind: SecKind::Round, radius: 6.0, length: 20.0 }],
                caps: (false, false),
                friction: false,
            },
        };
        let conns = pins.iter().map(|p| at(p, Gender::Male)).chain(holes.iter().map(|h| at(h, Gender::Female))).collect();
        PartInst {
            xform: DAffine3::IDENTITY,
            data: Arc::new(ResolvedPart { conns, features: vec![], dropped: 0, takes_studs: None, link: None, under: Default::default() }),
            bounds: None,
        }
    }

    /// The body of each part, with part 0 the frame.
    fn bodies(parts: &[PartInst]) -> (Mechanism, Vec<BodyId>) {
        let g = kb_connect::build(parts);
        let m = Mechanism::build(&g, parts, Some(g.cluster_of[0]));
        let of = (0..parts.len() as u32).map(|p| m.bodies.iter().position(|b| b.parts.contains(&p)).unwrap() as BodyId).collect();
        (m, of)
    }

    #[test]
    fn a_beam_pinned_to_the_frame_swings() {
        // Frame with a pin; a beam on it with a free hole at its other end; a loose part far off.
        let parts = [bar(&[(0.0, 0.0, -30.0)], &[]), bar(&[], &[(0.0, 0.0, -30.0), (40.0, 0.0, -30.0)]), bar(&[], &[(500.0, 0.0, 0.0)])];
        let (m, of) = bodies(&parts);
        assert_eq!(swing_body(&m, of[1]), Ok(of[1]), "the beam on the frame pin");
        assert_eq!(swing_body(&m, of[0]), Err(NoSwing::Frame));
        assert_eq!(swing_body(&m, of[2]), Err(NoSwing::Loose));
    }

    #[test]
    fn an_arm_with_a_beam_on_it_swings_and_so_does_the_beam() {
        // Frame pin, an arm on it with a pin at its end, a beam hanging from that pin.
        let parts = [
            bar(&[(0.0, 0.0, -30.0)], &[]),
            bar(&[(40.0, 0.0, -10.0)], &[(0.0, 0.0, -30.0)]),
            bar(&[], &[(40.0, 0.0, -10.0), (40.0, 60.0, -10.0)]),
        ];
        let (m, of) = bodies(&parts);
        assert_eq!(swing_body(&m, of[1]), Ok(of[1]), "the arm, with the beam hanging from it");
        assert_eq!(swing_body(&m, of[2]), Ok(of[2]), "the beam on the arm");
        assert_eq!(joined_to(&m, of[1]), vec![of[0], of[2]], "the arm is joined to the frame and the beam");
    }
}
