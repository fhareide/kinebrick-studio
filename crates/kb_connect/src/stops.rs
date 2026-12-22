//! Axles with a stop (87083, 24316, 55013): the stop is a short stretch as wide as a pin's collar
//! at one end. It rests on the face of an axle hole, or sits flush in the recess of a beam's hole;
//! it never goes inside a stretch of a hole narrower than it.

use crate::PartInst;
use glam::DVec3;
use kb_partdata::{ConnKind, Gender, SecKind, Section};

/// How much wider (LDU of radius) a stretch of a male must be than the hole round it to count as
/// not going in, and how far (LDU) it must reach into that stretch of the hole: files from other
/// editors sit a few tenths off.
const WIDER: f64 = 0.6;
const BURIED: f64 = 1.0;
/// Axes this near (LDU) and this parallel are one line.
const COLINEAR: f64 = 1.0;
const PARALLEL_COS: f64 = 0.9995;

/// Where an axle's stop begins, along it: the inner edge of a first or last section wider than the
/// axle beside it (87083's `A 6 78  R 8 2`). Pins have none: their collars sit in a hole's recess.
pub fn shoulders(male: &[Section]) -> Vec<f64> {
    let len: f64 = male.iter().map(|s| s.length).sum();
    let mut out = Vec::new();
    if let [first, next, ..] = male
        && next.kind == SecKind::Axle
        && first.radius > next.radius + WIDER
    {
        out.push(first.length);
    }
    if let [.., prev, last] = male
        && prev.kind == SecKind::Axle
        && last.radius > prev.radius + WIDER
    {
        out.push(len - last.length);
    }
    out
}

/// How far an axle's stop has to slide (along the female's axis, signed) to come out of a stretch
/// of the hole too narrow for it, with the male starting at `s0` along the female and running
/// `dir` (±1); `None` when no stop is inside one. It comes out the way it faces, into the face's
/// recess when that has one (flush, as a pin's collar sits), else against the face.
pub fn buried_stop(male: &[Section], female: &[Section], s0: f64, dir: f64) -> Option<f64> {
    let len: f64 = male.iter().map(|s| s.length).sum();
    let fl: f64 = female.iter().map(|s| s.length).sum();
    for sh in shoulders(male) {
        // The stop's span along the male, and its radius.
        let first = sh < len * 0.5;
        let (t0, t1, radius) = if first { (0.0, sh, male[0].radius) } else { (sh, len, male[male.len() - 1].radius) };
        let (a, b) = ((s0 + dir * t0).min(s0 + dir * t1), (s0 + dir * t0).max(s0 + dir * t1));
        let mut acc = 0.0;
        let mut deepest: f64 = 0.0;
        for fs in female {
            if radius > fs.radius + WIDER {
                deepest = deepest.max(b.min(acc + fs.length) - a.max(acc));
            }
            acc += fs.length;
        }
        if deepest > BURIED {
            let outward = if first { -dir } else { dir };
            let face = if outward > 0.0 { fl } else { 0.0 };
            let (out, flush) = (face - (s0 + dir * sh), face - (s0 + dir * sh) - outward * (t1 - t0));
            let recessed = flush.abs() > 1e-6 && buried_stop(male, female, s0 + flush, dir).is_none();
            return Some(if recessed { flush } else { out });
        }
    }
    None
}

/// An axle whose stop sits inside a part.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BuriedStop {
    /// The axle, and the part its stop is inside.
    pub axle: u32,
    pub inside: u32,
    /// The move (model space, LDU) that brings the stop out, along the axle.
    pub delta: DVec3,
}

/// Every axle with a stop that sits inside a part's hole, with the move that brings it out: one
/// per axle (the largest move, when it is inside several).
pub fn buried_stops(parts: &[PartInst]) -> Vec<BuriedStop> {
    let mut out: Vec<BuriedStop> = Vec::new();
    for (ai, a) in parts.iter().enumerate() {
        for mc in &a.data.conns {
            let ConnKind::Cyl { gender: Gender::Male, sections: male, .. } = &mc.kind else { continue };
            if shoulders(male).is_empty() {
                continue;
            }
            let (mo, ma) = (a.xform.transform_point3(mc.origin), (a.xform.matrix3 * mc.axis).normalize_or_zero());
            let ml: f64 = male.iter().map(|s| s.length).sum();
            let mut worst: Option<BuriedStop> = None;
            for (bi, b) in parts.iter().enumerate() {
                // Cheap reject: too far to share the axle's line.
                if bi == ai || (b.xform.translation - mo).reject_from(ma).length() > 400.0 {
                    continue;
                }
                for fc in &b.data.conns {
                    let ConnKind::Cyl { gender: Gender::Female, sections: female, .. } = &fc.kind else { continue };
                    if mc.group != fc.group {
                        continue;
                    }
                    let (fo, fa) = (b.xform.transform_point3(fc.origin), (b.xform.matrix3 * fc.axis).normalize_or_zero());
                    let c = ma.dot(fa);
                    if c.abs() < PARALLEL_COS || (mo - fo).reject_from(fa).length() > COLINEAR {
                        continue;
                    }
                    let (s0, dir) = ((mo - fo).dot(fa), c.signum());
                    let fl: f64 = female.iter().map(|s| s.length).sum();
                    // The axle is in this hole at all.
                    let (lo, hi) = (s0.min(s0 + dir * ml).max(0.0), s0.max(s0 + dir * ml).min(fl));
                    if hi - lo < BURIED {
                        continue;
                    }
                    if let Some(d) = buried_stop(male, female, s0, dir)
                        && worst.is_none_or(|w| d.abs() > w.delta.length())
                    {
                        worst = Some(BuriedStop { axle: ai as u32, inside: bi as u32, delta: fa * d });
                    }
                }
            }
            out.extend(worst);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sec(kind: SecKind, radius: f64, length: f64) -> Section {
        Section { kind, radius, length }
    }

    #[test]
    fn a_stop_comes_out_the_way_it_faces() {
        let axle = [sec(SecKind::Axle, 6.0, 78.0), sec(SecKind::Round, 8.0, 2.0)];
        let gear = [sec(SecKind::Axle, 6.0, 20.0)];
        let beam = [sec(SecKind::Round, 8.0, 2.0), sec(SecKind::Round, 6.0, 16.0), sec(SecKind::Round, 8.0, 2.0)];
        // Inside a gear's axle hole: out, against the face.
        assert_eq!(buried_stop(&axle, &gear, -60.0, 1.0), Some(2.0));
        // A Studio file's 0.3 LDU off: still found, and moved by what is left.
        assert!((buried_stop(&axle, &gear, -59.7, 1.0).unwrap() - 1.7).abs() < 1e-9);
        // Half way into a beam's hole: out to the recess, flush.
        assert_eq!(buried_stop(&axle, &beam, -70.0, 1.0), Some(10.0));
        // Flush in the recess, or a few tenths off it, or outside: fine.
        assert_eq!(buried_stop(&axle, &beam, -60.0, 1.0), None);
        assert_eq!(buried_stop(&axle, &beam, -60.3, 1.0), None);
        assert_eq!(buried_stop(&axle, &gear, -58.0, 1.0), None);
        // The stop first (24316), turned the other way round.
        let short = [sec(SecKind::Round, 8.0, 2.0), sec(SecKind::Axle, 6.0, 58.0)];
        assert_eq!(buried_stop(&short, &gear, 20.0, -1.0), Some(2.0));
        // A plain axle and a pin have no stop.
        assert!(shoulders(&gear).is_empty());
        let pin = [sec(SecKind::Round, 8.0, 2.0), sec(SecKind::Round, 6.0, 18.0)];
        assert!(shoulders(&pin).is_empty());
    }
}
