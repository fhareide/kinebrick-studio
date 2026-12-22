//! Paths a vehicle on a floor follows: the centre lines of train track pieces laid in the model
//! (their `Track` feature, joined where their ends meet), or a path drawn on the floor (`PATH`
//! line). Only the line across the floor counts: X and Z; the floor carries the height.

use crate::PartInst;
use glam::DVec3;
use kb_partdata::FeatureR;

/// Track ends at most this far apart (LDU, across the floor) join.
pub const JOIN: f64 = 4.0;
/// Arcs are drawn in pieces of at most this angle (radians).
const ARC_STEP: f64 = 0.5 * std::f64::consts::PI / 180.0;
/// Points per span of a drawn path.
pub const DRAWN_STEPS: usize = 12;

/// One line to follow, in model space (`y` as built, not used): open, or `closed` (its last
/// point runs back to its first).
#[derive(Debug, Clone, PartialEq)]
pub struct PathLine {
    pub points: Vec<DVec3>,
    pub closed: bool,
}

/// The point of a path nearest a point, across the floor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Near {
    pub point: DVec3,
    /// The way the path runs there, level and of unit length.
    pub tangent: DVec3,
    /// How far from the point (LDU, across the floor).
    pub distance: f64,
    /// How far along the line it is from its first point (LDU, across the floor).
    pub along: f64,
}

fn flat(v: DVec3) -> DVec3 {
    DVec3::new(v.x, 0.0, v.z)
}

impl PathLine {
    fn segments(&self) -> impl Iterator<Item = (DVec3, DVec3)> + '_ {
        let n = self.points.len();
        let last = if self.closed { n } else { n.saturating_sub(1) };
        (0..last).map(move |i| (self.points[i], self.points[(i + 1) % n]))
    }

    /// The nearest point to `p` across the floor.
    pub fn nearest(&self, p: DVec3) -> Option<Near> {
        let q = flat(p);
        let mut best: Option<Near> = None;
        let mut start = 0.0;
        for (a, b) in self.segments() {
            let (a, b) = (flat(a), flat(b));
            let d = b - a;
            let len2 = d.length_squared();
            if len2 < 1e-12 {
                continue;
            }
            let len = len2.sqrt();
            let t = ((q - a).dot(d) / len2).clamp(0.0, 1.0);
            let point = a + d * t;
            let distance = (q - point).length();
            if best.is_none_or(|n| distance < n.distance) {
                best = Some(Near { point, tangent: d / len, distance, along: start + t * len });
            }
            start += len;
        }
        best
    }

    /// The point `along` LDU along the line from its first point (across the floor), and the way
    /// the line runs there; round again past the end of a closed line, `None` off an open one's
    /// ends.
    pub fn at(&self, along: f64) -> Option<(DVec3, DVec3)> {
        let total = self.length();
        if total <= 0.0 {
            return None;
        }
        let s = if self.closed {
            along.rem_euclid(total)
        } else if (0.0..=total).contains(&along) {
            along
        } else {
            return None;
        };
        let mut start = 0.0;
        let mut last = None;
        for (a, b) in self.segments() {
            let (a, b) = (flat(a), flat(b));
            let len = (b - a).length();
            if len < 1e-9 {
                continue;
            }
            let tangent = (b - a) / len;
            if s <= start + len {
                return Some((a + tangent * (s - start), tangent));
            }
            start += len;
            last = Some((b, tangent));
        }
        last
    }

    /// Its length across the floor (LDU).
    pub fn length(&self) -> f64 {
        self.segments().map(|(a, b)| flat(b - a).length()).sum()
    }
}

/// The centre line of one track feature, in model space, from its `from` end to its `to` end.
fn piece(from: DVec3, to: DVec3, centre: Option<DVec3>) -> Vec<DVec3> {
    let Some(c) = centre else { return vec![from, to] };
    let (u, v) = (flat(from - c), flat(to - c));
    let r = u.length();
    if r < 1e-9 {
        return vec![from, to];
    }
    // The short way round, about the vertical.
    let sweep = (u.x * v.z - u.z * v.x).atan2(u.dot(v));
    let n = ((sweep.abs() / ARC_STEP).ceil() as usize).max(1);
    let a0 = u.z.atan2(u.x);
    (0..=n)
        .map(|i| {
            let a = a0 + sweep * i as f64 / n as f64;
            let y = from.y + (to.y - from.y) * i as f64 / n as f64;
            DVec3::new(c.x + r * a.cos(), y, c.z + r * a.sin())
        })
        .collect()
}

/// The track laid among `parts`: its pieces joined end to end into lines, and the parts that
/// are track.
pub fn track_paths(parts: &[PartInst]) -> (Vec<PathLine>, Vec<u32>) {
    let mut pieces: Vec<Vec<DVec3>> = Vec::new();
    let mut track_parts = Vec::new();
    for (p, part) in parts.iter().enumerate() {
        let mut any = false;
        for f in &part.data.features {
            if let FeatureR::Track { from, to, centre, .. } = f {
                let x = |v: DVec3| part.xform.transform_point3(v);
                pieces.push(piece(x(*from), x(*to), centre.map(x)));
                any = true;
            }
        }
        if any {
            track_parts.push(p as u32);
        }
    }
    (join(pieces), track_parts)
}

/// Pieces joined where their ends meet ([`JOIN`]), each line as long as it goes. Three ends at
/// one place (points) join the first two found.
pub fn join(mut pieces: Vec<Vec<DVec3>>) -> Vec<PathLine> {
    let near = |a: DVec3, b: DVec3| flat(a - b).length() < JOIN;
    let mut out = Vec::new();
    while let Some(mut line) = pieces.pop() {
        // Grow the end, then the start, by pieces meeting them.
        for _ in 0..2 {
            loop {
                let end = *line.last().unwrap();
                let Some(k) = pieces.iter().position(|q| near(q[0], end) || near(*q.last().unwrap(), end)) else { break };
                let mut q = pieces.swap_remove(k);
                if !near(q[0], end) {
                    q.reverse();
                }
                line.extend(q.into_iter().skip(1));
            }
            line.reverse();
        }
        let closed = line.len() > 2 && near(line[0], *line.last().unwrap());
        if closed {
            line.pop();
        }
        out.push(PathLine { points: line, closed });
    }
    out
}

/// A path drawn through `points` (model space; their height is not used): a smooth curve
/// through each (Catmull-Rom), back to the first when `closed`.
pub fn drawn_path(points: &[DVec3], closed: bool) -> Option<PathLine> {
    let n = points.len();
    if n < 2 {
        return None;
    }
    let at = |i: isize| -> DVec3 {
        if closed { points[i.rem_euclid(n as isize) as usize] } else { points[i.clamp(0, n as isize - 1) as usize] }
    };
    let spans = if closed { n } else { n - 1 };
    let mut out = Vec::with_capacity(spans * DRAWN_STEPS + 1);
    for s in 0..spans as isize {
        let (p0, p1, p2, p3) = (at(s - 1), at(s), at(s + 1), at(s + 2));
        for k in 0..DRAWN_STEPS {
            let t = k as f64 / DRAWN_STEPS as f64;
            let (t2, t3) = (t * t, t * t * t);
            out.push(0.5 * (2.0 * p1 + (p2 - p0) * t + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t2 + (3.0 * p1 - p0 - 3.0 * p2 + p3) * t3));
        }
    }
    if !closed {
        out.push(points[n - 1]);
    }
    Some(PathLine { points: out, closed })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_curve_piece_runs_round_its_centre() {
        let c = DVec3::new(0.0, 0.0, -800.0);
        let (a, b) = (DVec3::new(-156.0722, 0.0, -15.3718), DVec3::new(156.0722, 0.0, -15.3718));
        let pts = piece(a, b, Some(c));
        assert!(pts.len() > 20);
        assert!((pts[0] - a).length() < 1e-3 && (*pts.last().unwrap() - b).length() < 1e-3);
        for p in &pts {
            assert!(((*p - c).length() - 800.0).abs() < 1e-3);
        }
        // The middle bulges away from the centre, through the part's origin.
        let line = PathLine { points: pts.clone(), closed: false };
        assert!(line.nearest(DVec3::ZERO).unwrap().distance < 0.1);
    }

    #[test]
    fn sixteen_curves_end_to_end_close_into_a_circle() {
        let c = DVec3::new(0.0, 0.0, -800.0);
        let (a, b) = (DVec3::new(-156.0722, 0.0, -15.3718), DVec3::new(156.0722, 0.0, -15.3718));
        let step = std::f64::consts::TAU / 16.0;
        let mut pieces = Vec::new();
        for i in 0..16 {
            // Each piece turned about the circle's centre by one more step; every other one flipped.
            let rot = glam::DMat3::from_rotation_y(step * i as f64);
            let x = |v: DVec3| c + rot * (v - c);
            let mut p = piece(x(a), x(b), Some(x(c)));
            if i % 2 == 1 {
                p.reverse();
            }
            pieces.push(p);
        }
        let lines = join(pieces);
        assert_eq!(lines.len(), 1);
        assert!(lines[0].closed);
        assert!((lines[0].length() - std::f64::consts::TAU * 800.0).abs() < 2.0, "{}", lines[0].length());
        let near = lines[0].nearest(DVec3::new(0.0, 0.0, 30.0)).unwrap();
        assert!((near.distance - 30.0).abs() < 0.5);
        assert!(near.tangent.x.abs() > 0.99);
    }

    #[test]
    fn a_drawn_path_runs_through_its_points() {
        let pts = [DVec3::new(0.0, 0.0, 0.0), DVec3::new(400.0, 0.0, 0.0), DVec3::new(400.0, 0.0, 400.0), DVec3::new(0.0, 0.0, 400.0)];
        let line = drawn_path(&pts, true).unwrap();
        assert!(line.closed);
        for p in pts {
            assert!(line.nearest(p).unwrap().distance < 1e-6);
        }
        let open = drawn_path(&pts, false).unwrap();
        assert!((*open.points.last().unwrap() - pts[3]).length() < 1e-9);
    }

    #[test]
    fn a_point_is_found_by_how_far_along_the_line_it_is_and_back() {
        // A square 400 a side, round from the origin.
        let pts = [DVec3::ZERO, DVec3::new(400.0, 0.0, 0.0), DVec3::new(400.0, 0.0, 400.0), DVec3::new(0.0, 0.0, 400.0)];
        let line = PathLine { points: pts.to_vec(), closed: true };
        let (p, t) = line.at(500.0).unwrap();
        assert!((p - DVec3::new(400.0, 0.0, 100.0)).length() < 1e-9 && (t - DVec3::Z).length() < 1e-9);
        assert!((line.nearest(DVec3::new(410.0, 0.0, 100.0)).unwrap().along - 500.0).abs() < 1e-9);
        // Round again past the end of a closed line; off the ends of an open one.
        assert!((line.at(1700.0).unwrap().0 - DVec3::new(100.0, 0.0, 0.0)).length() < 1e-9);
        let open = PathLine { closed: false, ..line };
        assert!(open.at(1250.0).is_none() && open.at(-1.0).is_none());
    }
}
