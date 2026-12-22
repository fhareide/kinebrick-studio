//! Replace a placed part with another (a pin for a pin with friction, a 3L axle for a 4L one, a
//! 24T gear for a 40T gear on the same axle, a beam for a longer beam on the same pins).
//!
//! The new part goes where its connectors line up with every connection the old part had: each
//! fixed connector the old part was joined to must be joined by the new one. It is offered only
//! when the new part has at least as many connectors of each sort (kind, gender and section
//! shape: an axle hole for an axle hole) as the old part used. Of the poses that keep every
//! connection, the one nearest the old part's (place, then turn) wins.
//!
//! The line keeps its colour, its id and the metas above it ([`set_part`] swaps only the
//! transform and the file), so joints and helpers that name it still work.

use crate::doc::{At, Command, EditDoc, EditError, NewLine};
use crate::snap::{Port, PortKind, SnapPart, SnapWorld, engaged_by, every_pose, ports, turn_between};
use glam::DAffine3;
use kb_ldraw::{Line, PartName, format_line};
use kb_partdata::SecKind;
use std::collections::BTreeMap;

/// A connector's sort, for matching an old part's connectors with a new one's.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Sort {
    Pin,
    Axle,
    PinHole,
    AxleHole,
    Stud,
    AntiStud,
}

impl Sort {
    fn of(p: &Port) -> Sort {
        let keyed = |s: &[kb_partdata::Section]| s.iter().any(|s| s.kind == SecKind::Axle);
        match &p.kind {
            PortKind::Male { sections } if keyed(sections) => Sort::Axle,
            PortKind::Male { .. } => Sort::Pin,
            PortKind::Female { sections, .. } if keyed(sections) => Sort::AxleHole,
            PortKind::Female { .. } => Sort::PinHole,
            PortKind::Stud => Sort::Stud,
            PortKind::AntiStud => Sort::AntiStud,
        }
    }

    /// What one reads as, and more than one.
    fn nouns(self) -> (&'static str, &'static str) {
        match self {
            Sort::Pin => ("pin", "pins"),
            Sort::Axle => ("axle", "axles"),
            Sort::PinHole => ("round hole", "round holes"),
            Sort::AxleHole => ("axle hole", "axle holes"),
            Sort::Stud => ("stud", "studs"),
            Sort::AntiStud => ("stud socket", "stud sockets"),
        }
    }

    /// What `n` of them read as.
    pub fn name(self, n: usize) -> String {
        let (one, many) = self.nouns();
        if n == 1 { format!("1 {one}") } else { format!("{n} {many}") }
    }
}

/// Where a replacement goes.
#[derive(Debug, Clone, PartialEq)]
pub struct Fit {
    /// The new part's pose (model space).
    pub pose: DAffine3,
    /// How many fixed connectors it stays joined to (all the old part was).
    pub kept: usize,
}

/// Why a part can't take another's place.
#[derive(Debug, Clone, PartialEq)]
pub enum Refusal {
    /// The new part lacks connectors of a sort the old one used: (sort, how many it has, how
    /// many the old part used).
    Lacks(Sort, usize, usize),
    /// It has them, but no pose joins all the connections: (the best kept, all).
    NoPose(usize, usize),
}

impl std::fmt::Display for Refusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match *self {
            Refusal::Lacks(s, 0, need) => write!(f, "it has no {}, and the old part is joined through {}", s.nouns().0, s.name(need)),
            Refusal::Lacks(s, have, need) => write!(f, "it has only {}, and the old part is joined through {}", s.name(have), s.name(need)),
            Refusal::NoPose(best, all) => {
                write!(f, "its connectors don't line up with the old part's {all} connections (at best it keeps {best})")
            }
        }
    }
}

/// Where `new` (its connector data and mesh bounds; its `xform` is ignored) goes in place of `old`
/// (at its pose in the model), joined to everything `old` was joined to in `world` (the other
/// parts). A part joined to nothing keeps the old part's pose.
pub fn fit(world: &SnapWorld, old: &SnapPart, new: &SnapPart) -> Result<Fit, Refusal> {
    // The old part's connectors that are joined, and to what.
    let used: Vec<(Port, Vec<u32>)> = ports(&old.data, old.bounds)
        .into_iter()
        .map(|p| p.moved(&old.xform))
        .map(|p| {
            let to = engaged_by(world, &p);
            (p, to)
        })
        .filter(|(_, to)| !to.is_empty())
        .collect();
    if used.is_empty() {
        return Ok(Fit { pose: old.xform, kept: 0 });
    }
    let new_ports = ports(&new.data, new.bounds);
    let mut need: BTreeMap<Sort, usize> = BTreeMap::new();
    for (p, _) in &used {
        *need.entry(Sort::of(p)).or_default() += 1;
    }
    for (&sort, &n) in &need {
        let have = new_ports.iter().filter(|p| Sort::of(p) == sort).count();
        if have < n {
            return Err(Refusal::Lacks(sort, have, n));
        }
    }
    let mut targets: Vec<u32> = used.iter().flat_map(|(_, to)| to.iter().copied()).collect();
    targets.sort_unstable();
    targets.dedup();
    // Anchor on the first connection: each new connector of the same sort, joined to it every way.
    let (first, to) = &used[0];
    let anchor = to[0];
    let sort = Sort::of(first);
    let mut best: Option<(f64, DAffine3)> = None;
    let mut best_kept = 0;
    let axis = world.axis(anchor).unwrap_or(glam::DVec3::Y);
    for np in new_ports.iter().filter(|p| Sort::of(p) == sort) {
        // The stops along the connection, and each slid so the new connector's middle is where
        // the old one's was (a part off the stops stays where it was).
        let stops = every_pose(world, anchor, np, &old.xform.matrix3);
        let centred = stops.iter().map(|pose| {
            let shift = (first.middle() - np.moved(pose).middle()).dot(axis);
            DAffine3::from_translation(axis * shift) * *pose
        });
        let tried: Vec<DAffine3> = centred.collect::<Vec<_>>().into_iter().chain(stops.iter().copied()).collect();
        for pose in tried {
            let joined: Vec<u32> = new_ports.iter().flat_map(|p| engaged_by(world, &p.moved(&pose))).collect();
            let kept = targets.iter().filter(|t| joined.contains(t)).count();
            best_kept = best_kept.max(kept);
            if kept < targets.len() {
                continue;
            }
            // Nearest the old part: its place, and a quarter turn weighs as 20 LDU.
            let cost = pose.translation.distance(old.xform.translation) + 10.0 * turn_between(&pose.matrix3, &old.xform.matrix3);
            if best.is_none_or(|(c, _)| cost < c - 1e-9) {
                best = Some((cost, pose));
            }
        }
    }
    match best {
        Some((_, pose)) => Ok(Fit { pose, kept: targets.len() }),
        None => Err(Refusal::NoPose(best_kept, targets.len())),
    }
}

/// The command putting part `file` at `xform` (its file's frame) on the part line at `at`: the
/// line's colour, number style and id are kept.
pub fn set_part(doc: &EditDoc, at: At, xform: DAffine3, file: &PartName) -> Result<Command, EditError> {
    let Line::Ref { color, .. } = &doc.entry(at).ok_or(EditError::NoLine(at.0, at.1, at.2))?.line else {
        return Err(EditError::NotRef(at.2));
    };
    let text = doc.text(at).and_then(|t| kb_mesh::edit::restyle(&t, &xform)).and_then(|t| with_file(&t, file.as_str()));
    let text = text.unwrap_or_else(|| format_line(&Line::Ref { color: *color, xform, file: file.clone() }));
    Ok(Command::ReplaceLine { at, line: NewLine::text(text) })
}

/// Part line `t` naming `file` instead (the name is everything after the 14th token).
fn with_file(t: &str, file: &str) -> Option<String> {
    let mut n = 0;
    let mut in_token = false;
    for (i, ch) in t.char_indices() {
        if ch.is_whitespace() {
            in_token = false;
        } else if !in_token {
            in_token = true;
            n += 1;
            if n == 15 {
                return Some(format!("{}{file}", &t[..i]));
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{DMat3, DVec3};
    use kb_partdata::{Conn, ConnKind, Gender, ResolvedPart, Section};
    use std::sync::Arc;

    fn sec(kind: SecKind, length: f64) -> Section {
        Section { kind, radius: 6.0, length }
    }

    fn cyl(gender: Gender, origin: DVec3, axis: DVec3, sections: Vec<Section>) -> Conn {
        Conn {
            id: "c".into(),
            spins: false,
            group: None,
            origin,
            axis,
            kind: ConnKind::Cyl { gender, sections, caps: (false, false), friction: false },
        }
    }

    fn part(conns: Vec<Conn>) -> Arc<ResolvedPart> {
        Arc::new(ResolvedPart { conns, ..Default::default() })
    }

    /// A beam along X with `n` round holes along Z, its middle hole at the origin.
    fn beam(n: usize) -> Arc<ResolvedPart> {
        let first = -10.0 * (n as f64 - 1.0);
        part(
            (0..n)
                .map(|i| cyl(Gender::Female, DVec3::new(first + 20.0 * i as f64, 0.0, -10.0), DVec3::Z, vec![sec(SecKind::Round, 20.0)]))
                .collect(),
        )
    }

    /// A pin along Y, its middle at the origin.
    fn pin() -> Arc<ResolvedPart> {
        part(vec![cyl(Gender::Male, DVec3::new(0.0, -20.0, 0.0), DVec3::Y, vec![sec(SecKind::Round, 20.0), sec(SecKind::Round, 20.0)])])
    }

    /// An axle along Y, its middle at the origin.
    fn axle(len: f64) -> Arc<ResolvedPart> {
        part(vec![cyl(Gender::Male, DVec3::new(0.0, -len / 2.0, 0.0), DVec3::Y, vec![sec(SecKind::Axle, len)])])
    }

    /// A gear: an axle hole along Z through its middle, 8 thick.
    fn gear() -> Arc<ResolvedPart> {
        part(vec![cyl(Gender::Female, DVec3::new(0.0, 0.0, -4.0), DVec3::Z, vec![sec(SecKind::Axle, 8.0)])])
    }

    fn at(data: &Arc<ResolvedPart>, xform: DAffine3) -> SnapPart {
        SnapPart { xform, data: data.clone(), bounds: None }
    }

    /// Pins along Z at `xs` on the X axis (pin frame Y turned to Z), half in a beam at the origin.
    fn pins(xs: &[f64]) -> Vec<Option<SnapPart>> {
        let r = DMat3::from_rotation_x(std::f64::consts::FRAC_PI_2);
        xs.iter().map(|&x| Some(at(&pin(), DAffine3 { matrix3: r, translation: DVec3::new(x, 0.0, 10.0) }))).collect()
    }

    #[test]
    fn a_longer_beam_goes_on_the_same_pins() {
        // A 3L beam on pins in its outer holes; a 5L beam takes its place, still on both.
        let world = SnapWorld::build(&pins(&[-20.0, 20.0]));
        let old = at(&beam(3), DAffine3::IDENTITY);
        let f = fit(&world, &old, &at(&beam(5), DAffine3::IDENTITY)).unwrap();
        assert_eq!(f.kept, 2);
        assert!(f.pose.translation.distance(DVec3::ZERO) < 1e-6, "{:?}", f.pose);
        assert!(turn_between(&f.pose.matrix3, &DMat3::IDENTITY) < 1e-6);
        // Moved along: still on both pins, the nearest pose that is.
        let old = at(&beam(3), DAffine3::from_translation(DVec3::new(20.0, 0.0, 0.0)));
        let world = SnapWorld::build(&pins(&[0.0, 40.0]));
        let f = fit(&world, &old, &at(&beam(7), DAffine3::IDENTITY)).unwrap();
        assert!(f.pose.translation.distance(DVec3::new(20.0, 0.0, 0.0)) < 1e-6, "{:?}", f.pose);
    }

    #[test]
    fn a_beam_too_short_for_the_pins_is_refused() {
        let world = SnapWorld::build(&pins(&[-40.0, 40.0]));
        let old = at(&beam(5), DAffine3::IDENTITY);
        // Two holes, but 20 apart, not 80.
        assert_eq!(fit(&world, &old, &at(&beam(2), DAffine3::IDENTITY)), Err(Refusal::NoPose(1, 2)));
        // One hole: lacks one.
        assert_eq!(fit(&world, &old, &at(&beam(1), DAffine3::IDENTITY)), Err(Refusal::Lacks(Sort::PinHole, 1, 2)));
    }

    #[test]
    fn a_gear_takes_another_gears_place_on_its_axle() {
        // An axle along Z through the origin; a gear on it 10 LDU along.
        let r = DMat3::from_rotation_x(std::f64::consts::FRAC_PI_2);
        let world = SnapWorld::build(&[Some(at(&axle(80.0), DAffine3 { matrix3: r, translation: DVec3::ZERO }))]);
        let old = at(&gear(), DAffine3::from_translation(DVec3::new(0.0, 0.0, 10.0)));
        let f = fit(&world, &old, &at(&gear(), DAffine3::IDENTITY)).unwrap();
        assert!(f.pose.translation.distance(DVec3::new(0.0, 0.0, 10.0)) < 1e-6, "{:?}", f.pose);
        // A beam's round hole is not an axle hole.
        let refused = fit(&world, &old, &at(&beam(3), DAffine3::IDENTITY)).unwrap_err();
        assert_eq!(refused, Refusal::Lacks(Sort::AxleHole, 0, 1));
        assert_eq!(refused.to_string(), "it has no axle hole, and the old part is joined through 1 axle hole");
    }

    #[test]
    fn a_longer_axle_stays_in_the_same_holes() {
        // A 3L axle (60) through a gear at the origin; a 4L axle (80) keeps it, centred as before.
        let world = SnapWorld::build(&[Some(at(&gear(), DAffine3::IDENTITY))]);
        let r = DMat3::from_rotation_x(std::f64::consts::FRAC_PI_2);
        let old = at(&axle(60.0), DAffine3 { matrix3: r, translation: DVec3::ZERO });
        let f = fit(&world, &old, &at(&axle(80.0), DAffine3::IDENTITY)).unwrap();
        assert_eq!(f.kept, 1);
        assert!(f.pose.translation.distance(DVec3::ZERO) < 1e-6, "{:?}", f.pose);
        assert!(turn_between(&f.pose.matrix3, &r) < 1e-6);
        // A pin has no axle.
        assert_eq!(fit(&world, &old, &at(&pin(), DAffine3::IDENTITY)), Err(Refusal::Lacks(Sort::Axle, 0, 1)));
    }

    #[test]
    fn a_loose_part_keeps_its_place() {
        let old = at(&beam(3), DAffine3::from_translation(DVec3::new(5.0, 6.0, 7.0)));
        let f = fit(&SnapWorld::default(), &old, &at(&pin(), DAffine3::IDENTITY)).unwrap();
        assert_eq!((f.pose, f.kept), (old.xform, 0));
    }

    #[test]
    fn the_line_keeps_its_colour_and_style() {
        assert_eq!(
            with_file("1 0x2FF0000  10 0 0  1 0 0 0 1 0 0 0 1   3673.dat", "6558.dat").as_deref(),
            Some("1 0x2FF0000  10 0 0  1 0 0 0 1 0 0 0 1   6558.dat")
        );
        assert_eq!(with_file("1 4 0 0 0 1 0 0 0 1 0 0 0 1 my part.ldr", "x.dat").as_deref(), Some("1 4 0 0 0 1 0 0 0 1 0 0 0 1 x.dat"));
        assert_eq!(with_file("1 4 0 0", "x.dat"), None);
    }
}
