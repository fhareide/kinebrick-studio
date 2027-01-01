//! Where studs go into a part (LDraw +Y is down): the sockets its data declares (LDCad's, or a
//! hand fix's), and, for what the data does not say, the part's own surface.
//!
//! By its surface, a stud goes into a stud cell from below at a level where the part has a rim to
//! rest on round it, on more than one side, and room for it inside that rim. And a stud anywhere
//! has something of the part within its own width, or it is in thin air.

use glam::{DAffine3, DVec2, DVec3};
use kb_ldraw::{Document, LdFile, Library, Line, PartName};
use std::collections::HashMap;
use std::sync::{Arc, Mutex};

/// A place a stud goes into: its open end and the direction into the part (part frame).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Socket {
    pub at: DVec3,
    pub axis: DVec3,
}

impl Socket {
    /// The socket placed by `xf` (a reference to the file that declares it).
    pub(crate) fn placed(&self, xf: &DAffine3) -> Socket {
        Socket { at: xf.transform_point3(self.at), axis: (xf.matrix3 * self.axis).normalize_or(DVec3::NEG_Y) }
    }
}

/// Where studs go into a part.
#[derive(Debug, Clone, Default)]
pub struct Underside {
    /// The sockets the part's data declares.
    pub sockets: Vec<Socket>,
    /// The part's surface; none for a part that takes no studs (or one made up in a test).
    pub surface: Option<Arc<Surface>>,
    /// Whether anti-studs worked out from the part's box are checked against the surface: not a
    /// hand-fixed part's, nor one whose studs are not these (Duplo).
    pub check: bool,
}

/// A stud's radius and height (LDU).
const RADIUS: f64 = 6.0;
const HEIGHT: f64 = 4.0;
/// Directions round a stud that its rim is looked for in.
const AROUND: usize = 16;
/// How far out from a stud's axis the rim is looked for: just outside the stud, to the cell's edge.
const RIM: [f64; 4] = [6.25, 7.25, 8.5, 9.75];
/// Where room for the stud is checked, besides on its axis: two rings inside it.
const ROOM: [f64; 2] = [2.75, 5.25];
/// The most directions in a row a clear rim may lack ([`Surface::clear_stud_level`]): a third of
/// the way round. A cell a part's edge cuts through the middle of lacks half.
const CLEAR_OPEN: usize = 5;
/// Rim hits this close in height are one level.
const LEVEL: f64 = 0.35;
/// How far past a stud's own radius its part still counts as at it (LDU): a tube a stud presses
/// against from outside is drawn a little clear of it.
const REACH: f64 = RADIUS + 0.75;
const MAX_DEPTH: u32 = 32;
const BIN: f64 = 10.0;

/// A part's surface as triangles, in its own frame, binned on a grid in X and Z.
#[derive(Debug)]
pub struct Surface {
    tris: Vec<[DVec3; 3]>,
    bins: HashMap<(i32, i32), Vec<u32>>,
    /// Faces too wide to bin.
    wide: Vec<u32>,
    /// [`Surface::level`]'s answers, by place in hundredths.
    levels: Mutex<HashMap<(i64, i64), Option<Level>>>,
}

/// A level a stud goes in at, and the most directions in a row its rim lacks there.
type Level = (f64, usize);

fn bin(v: f64) -> i32 {
    (v / BIN).floor() as i32
}

impl Surface {
    pub fn of_part(lib: &Library, name: &PartName) -> Option<Self> {
        let doc = lib.load(name).ok()?;
        Some(Self::of_file(lib, &doc, doc.main()?))
    }

    /// The surface of `file` of `doc`; references resolve as baking does: the document's own
    /// files first, then the library.
    pub fn of_file(lib: &Library, doc: &Document, file: &LdFile) -> Self {
        let mut tris = Vec::new();
        walk(lib, doc, file, DAffine3::IDENTITY, 0, &mut tris);
        Self::new(tris)
    }

    pub fn new(tris: Vec<[DVec3; 3]>) -> Self {
        let mut bins: HashMap<(i32, i32), Vec<u32>> = HashMap::new();
        let mut wide = Vec::new();
        for (i, t) in tris.iter().enumerate() {
            let lo = t[0].min(t[1]).min(t[2]);
            let hi = t[0].max(t[1]).max(t[2]);
            let (x0, x1) = (bin(lo.x), bin(hi.x));
            let (z0, z1) = (bin(lo.z), bin(hi.z));
            if (i64::from(x1) - i64::from(x0) + 1) * (i64::from(z1) - i64::from(z0) + 1) > 1024 {
                wide.push(i as u32);
                continue;
            }
            for x in x0..=x1 {
                for z in z0..=z1 {
                    bins.entry((x, z)).or_default().push(i as u32);
                }
            }
        }
        Self { tris, bins, wide, levels: Mutex::default() }
    }

    /// The corners of the box round it, `None` if it has no faces.
    pub fn bounds(&self) -> Option<(DVec3, DVec3)> {
        let first = self.tris.first()?[0];
        Some(self.tris.iter().flatten().fold((first, first), |(lo, hi), v| (lo.min(*v), hi.max(*v))))
    }

    /// The lowest surface (largest Y) over (`x`, `z`): what a ray from below meets first.
    fn lowest(&self, x: f64, z: f64) -> Option<f64> {
        let mut best: Option<f64> = None;
        for &i in self.bins.get(&(bin(x), bin(z))).into_iter().flatten().chain(&self.wide) {
            let [a, b, c] = self.tris[i as usize];
            let den = (b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z);
            if den.abs() < 1e-9 {
                continue; // upright: seen edge on from below
            }
            let u = ((b.z - c.z) * (x - c.x) + (c.x - b.x) * (z - c.z)) / den;
            let v = ((c.z - a.z) * (x - c.x) + (a.x - c.x) * (z - c.z)) / den;
            let w = 1.0 - u - v;
            if u < -1e-6 || v < -1e-6 || w < -1e-6 {
                continue;
            }
            let y = u * a.y + v * b.y + w * c.y;
            if best.is_none_or(|q| y > q) {
                best = Some(y);
            }
        }
        best
    }

    /// The level a stud on the upright axis through (`x`, `z`) can go in at from below: the lowest
    /// one with a rim round it and room inside it, else none.
    pub fn stud_level(&self, x: f64, z: f64) -> Option<f64> {
        self.level(x, z).map(|(y, _)| y)
    }

    /// [`Surface::stud_level`] where the rim goes most of the way round, so that it is a socket
    /// and not half of one, cut by the part's edge: sure enough to add beside declared sockets.
    pub fn clear_stud_level(&self, x: f64, z: f64) -> Option<f64> {
        self.level(x, z).filter(|&(_, open)| open <= CLEAR_OPEN).map(|(y, _)| y)
    }

    fn level(&self, x: f64, z: f64) -> Option<Level> {
        let key = ((x * 100.0).round() as i64, (z * 100.0).round() as i64);
        if let Some(known) = self.levels.lock().expect("poisoned").get(&key) {
            return *known;
        }
        // Rounded: interpolating over a face leaves noise around 1e-14.
        let level = self.find_level(x, z).map(|(y, open)| ((y * 1000.0).round() / 1000.0, open));
        self.levels.lock().expect("poisoned").insert(key, level);
        level
    }

    fn find_level(&self, x: f64, z: f64) -> Option<Level> {
        // A hair off the axis lines: LDraw's faces meet exactly there.
        let (x, z) = (x + 0.013, z + 0.017);
        let at = |r: f64, k: usize| {
            let (s, c) = (std::f64::consts::TAU * (k as f64 + 0.5) / AROUND as f64).sin_cos();
            (x + r * c, z + r * s)
        };
        let rim: Vec<[Option<f64>; RIM.len()]> = (0..AROUND)
            .map(|k| {
                RIM.map(|r| {
                    let (px, pz) = at(r, k);
                    self.lowest(px, pz)
                })
            })
            .collect();
        // The highest Y anything inside the stud's width reaches: there must be room for the stud
        // above the level, and nothing of the part below it there.
        let inside = std::iter::once((x, z))
            .chain(ROOM.iter().flat_map(|&r| (0..AROUND).map(move |k| at(r, k))))
            .filter_map(|(px, pz)| self.lowest(px, pz))
            .fold(f64::NEG_INFINITY, f64::max);
        let mut levels: Vec<f64> = rim.iter().flatten().copied().flatten().collect();
        levels.sort_by(|a, b| b.total_cmp(a));
        levels.dedup_by(|a, b| (*a - *b).abs() < LEVEL);
        levels.into_iter().find_map(|y| {
            let bears: [bool; AROUND] = std::array::from_fn(|k| rim[k].iter().any(|h| h.is_some_and(|h| (h - y).abs() < LEVEL)));
            // A rim on more than one side: no more than a half turn without it.
            let open = longest_open(&bears);
            (inside <= y - (HEIGHT - 0.6) && open <= AROUND / 2).then_some((y, open))
        })
    }

    /// Whether anything of the part is at a stud standing at `base` along `axis`: within its width,
    /// somewhere along its height.
    pub fn touches(&self, base: DVec3, axis: DVec3) -> bool {
        let axis = axis.normalize_or(DVec3::NEG_Y);
        let side = axis.any_orthonormal_vector();
        let other = axis.cross(side);
        let tip = base + axis * HEIGHT;
        let pad = DVec3::splat(REACH);
        let (lo, hi) = (base.min(tip) - pad, base.max(tip) + pad);
        let mut near: Vec<u32> = self.wide.clone();
        for x in bin(lo.x)..=bin(hi.x) {
            for z in bin(lo.z)..=bin(hi.z) {
                near.extend(self.bins.get(&(x, z)).into_iter().flatten());
            }
        }
        near.sort_unstable();
        near.dedup();
        near.iter().any(|&i| {
            let t = self.tris[i as usize];
            if t[0].max(t[1]).max(t[2]).cmplt(lo).any() || t[0].min(t[1]).min(t[2]).cmpgt(hi).any() {
                return false;
            }
            // The face's part between the stud's base and tip, seen along the stud's axis.
            let flat = t.map(|p| ((p - base).dot(axis), DVec2::new((p - base).dot(side), (p - base).dot(other))));
            let poly = clip(&clip(&flat, |h| h + 0.5), |h| HEIGHT + 0.5 - h);
            near_origin(&poly, REACH)
        })
    }
}

/// The part of a polygon, of (height, point), where `keep` of the height is not negative.
fn clip(poly: &[(f64, DVec2)], keep: impl Fn(f64) -> f64) -> Vec<(f64, DVec2)> {
    let mut out = Vec::new();
    for (i, &(h, p)) in poly.iter().enumerate() {
        let (h2, p2) = poly[(i + 1) % poly.len()];
        let (a, b) = (keep(h), keep(h2));
        if a >= 0.0 {
            out.push((h, p));
        }
        if (a >= 0.0) != (b >= 0.0) {
            let s = a / (a - b);
            out.push((h + (h2 - h) * s, p + (p2 - p) * s));
        }
    }
    out
}

/// Whether a flat polygon comes within `reach` of the origin, or holds it.
fn near_origin(poly: &[(f64, DVec2)], reach: f64) -> bool {
    let (mut left, mut right) = (false, false);
    for (i, &(_, a)) in poly.iter().enumerate() {
        let d = poly[(i + 1) % poly.len()].1 - a;
        let s = if d.length_squared() > 1e-12 { (-a.dot(d) / d.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
        if (a + d * s).length() <= reach {
            return true;
        }
        let turn = a.perp_dot(d);
        left |= turn > 1e-9;
        right |= turn < -1e-9;
    }
    left != right // the origin is on the same side of every edge
}

/// The most directions in a row, round the stud, that do not bear (more than all the way round
/// when none does).
fn longest_open(bears: &[bool; AROUND]) -> usize {
    let (mut gap, mut most) = (0, 0);
    for k in 0..2 * AROUND {
        gap = if bears[k % AROUND] { 0 } else { gap + 1 };
        most = most.max(gap);
    }
    most
}

fn walk(lib: &Library, doc: &Document, file: &LdFile, xf: DAffine3, depth: u32, out: &mut Vec<[DVec3; 3]>) {
    for e in &file.lines {
        match &e.line {
            Line::Tri { v, .. } => out.push(v.map(|p| xf.transform_point3(p))),
            Line::Quad { v, .. } => {
                let p = v.map(|p| xf.transform_point3(p));
                out.push([p[0], p[1], p[2]]);
                out.push([p[0], p[2], p[3]]);
            }
            Line::Ref { xform, file: child, .. } if depth < MAX_DEPTH => {
                let x = xf * *xform;
                if let Some(sub) = doc.embedded(child) {
                    walk(lib, doc, sub, x, depth + 1, out);
                } else if let Ok(sub) = lib.load(child)
                    && let Some(main) = sub.main()
                {
                    walk(lib, &sub, main, x, depth + 1, out);
                }
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A flat face, `x` and `z` from and to, at height `y`.
    fn face(x: (f64, f64), z: (f64, f64), y: f64) -> [[DVec3; 3]; 2] {
        let [a, b, c, d] = [(x.0, z.0), (x.1, z.0), (x.1, z.1), (x.0, z.1)].map(|(x, z)| DVec3::new(x, y, z));
        [[a, b, c], [a, c, d]]
    }

    /// A 1 x 1 plate's underside: the rim at y 8, the ceiling at 4.
    fn plate() -> Surface {
        let rim = [((-10.0, -6.0), (-10.0, 10.0)), ((6.0, 10.0), (-10.0, 10.0)), ((-6.0, 6.0), (-10.0, -6.0)), ((-6.0, 6.0), (6.0, 10.0))];
        let mut tris: Vec<[DVec3; 3]> = rim.iter().flat_map(|&(x, z)| face(x, z, 8.0)).collect();
        tris.extend(face((-6.0, 6.0), (-6.0, 6.0), 4.0));
        Surface::new(tris)
    }

    #[test]
    fn a_hollow_underside_takes_a_stud_and_a_flat_one_does_not() {
        assert_eq!(plate().stud_level(0.0, 0.0), Some(8.0));
        let flat = Surface::new(face((-10.0, 10.0), (-10.0, 10.0), 8.0).to_vec());
        assert_eq!(flat.stud_level(0.0, 0.0), None, "no room for the stud");
    }

    #[test]
    fn no_stud_level_in_thin_air_or_beside_a_lone_wall() {
        assert_eq!(plate().stud_level(20.0, 0.0), None);
        let wall = Surface::new(face((6.0, 10.0), (-10.0, 10.0), 8.0).to_vec());
        assert_eq!(wall.stud_level(0.0, 0.0), None, "a rim on one side holds nothing");
    }

    #[test]
    fn half_a_cell_is_not_a_clear_rim() {
        // A rim on the half up to x = 0, as under a corner plate whose edge cuts the cell.
        let half = [((-10.0, -6.0), (-10.0, 10.0)), ((-6.0, 0.0), (-10.0, -6.0)), ((-6.0, 0.0), (6.0, 10.0))];
        let s = Surface::new(half.iter().flat_map(|&(x, z)| face(x, z, 8.0)).collect());
        assert_eq!(s.stud_level(0.0, 0.0), Some(8.0));
        assert_eq!(s.clear_stud_level(0.0, 0.0), None);
        assert_eq!(plate().clear_stud_level(0.0, 0.0), Some(8.0));
    }

    #[test]
    fn a_stud_touches_what_is_within_its_width() {
        let up = DVec3::NEG_Y;
        assert!(plate().touches(DVec3::new(0.0, 8.0, 0.0), up));
        assert!(plate().touches(DVec3::new(10.0, 8.0, 0.0), up), "half a stud off");
        assert!(!plate().touches(DVec3::new(30.0, 8.0, 0.0), up), "beside the part");
        assert!(!plate().touches(DVec3::new(0.0, 20.0, 0.0), up), "under it, short of it");
        let ceiling = Surface::new(face((-20.0, 20.0), (-20.0, 20.0), 0.0).to_vec());
        assert!(ceiling.touches(DVec3::new(0.0, 2.0, 0.0), up), "a face wider than the stud");
    }
}
