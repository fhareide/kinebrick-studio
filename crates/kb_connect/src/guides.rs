//! Guides: a body held between parts of another body on two opposite faces (a stepper's lifter
//! between the bricks beside it) can only slide along them. The mechanism uses a guide as a
//! slide joint where the body sits on a loop (`kb_mech`), so a lifter on two parallel cranks
//! goes up and down instead of swinging through its neighbours.
//!
//! Faces come from the parts' boxes in model space, for parts placed square to the model axes
//! (bricks, plates and tiles nearly always are); other parts are not considered.

use crate::{ClusterId, ConnectivityGraph, PartInst};
use glam::DVec3;
use std::collections::HashMap;

/// How far apart two faces may be and still touch (LDU), like the contact tolerance.
const TOUCH_TOL: f64 = 0.5;
/// How much two touching faces must overlap in each direction across them (LDU).
const MIN_FACE: f64 = 2.0;
/// Hash cell (LDU).
const CELL: f64 = 40.0;

/// A body held between faces of another body.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Guide {
    /// The held body and the body holding it (unordered: either may be the frame).
    pub bodies: (ClusterId, ClusterId),
    /// A part of each body at one of the faces.
    pub parts: (u32, u32),
    /// The faces' normal (a model axis): the held body cannot move along it.
    pub normal: DVec3,
}

/// The faces of a held body another body touches (bit 0: its low face, bit 1: its high face),
/// and a part of each at one of them.
type Sides = (u8, (u32, u32));

/// The model-space box of a part placed square to the model axes, or `None`.
fn square_box(p: &PartInst) -> Option<(DVec3, DVec3)> {
    let (lo, hi) = p.bounds?;
    let m = p.xform.matrix3;
    for c in [m.x_axis, m.y_axis, m.z_axis] {
        let big = c.abs().max_element();
        if (big - 1.0).abs() > 1e-4 || c.abs().element_sum() - big > 1e-4 {
            return None;
        }
    }
    let corners = (0..8).map(|i| {
        p.xform.transform_point3(DVec3::new(
            if i & 1 == 0 { lo.x } else { hi.x },
            if i & 2 == 0 { lo.y } else { hi.y },
            if i & 4 == 0 { lo.z } else { hi.z },
        ))
    });
    Some(corners.fold((DVec3::MAX, DVec3::MIN), |(a, b), c| (a.min(c), b.max(c))))
}

/// Every pair of bodies where one holds the other between two opposite faces (one guide per pair
/// and axis).
pub(crate) fn find_guides(parts: &[PartInst], g: &ConnectivityGraph) -> Vec<Guide> {
    let boxes: Vec<Option<(DVec3, DVec3)>> = parts.iter().map(square_box).collect();
    let cell = |v: f64| (v / CELL).floor() as i64;
    let mut grid: HashMap<(i64, i64, i64), Vec<u32>> = HashMap::new();
    for (pi, b) in boxes.iter().enumerate() {
        let Some((lo, hi)) = b else { continue };
        for x in cell(lo.x - TOUCH_TOL)..=cell(hi.x + TOUCH_TOL) {
            for y in cell(lo.y - TOUCH_TOL)..=cell(hi.y + TOUCH_TOL) {
                for z in cell(lo.z - TOUCH_TOL)..=cell(hi.z + TOUCH_TOL) {
                    grid.entry((x, y, z)).or_default().push(pi as u32);
                }
            }
        }
    }
    // Touching faces between bodies: (held body, other body, axis) → sides of the held body
    // touched (bit 0: its low face, bit 1: its high face), with a part pair of each side.
    let mut sides: HashMap<(ClusterId, ClusterId, usize), Sides> = HashMap::new();
    let mut seen = std::collections::HashSet::new();
    // In cell order: the first pair found for a side is the one the guide names.
    let mut cells: Vec<_> = grid.into_iter().collect();
    cells.sort_by_key(|(k, _)| *k);
    for (_, cands) in &cells {
        for (i, &a) in cands.iter().enumerate() {
            for &b in &cands[i + 1..] {
                let (ca, cb) = (g.cluster_of[a as usize], g.cluster_of[b as usize]);
                if ca == cb || !seen.insert((a.min(b), a.max(b))) {
                    continue;
                }
                let ((alo, ahi), (blo, bhi)) = (boxes[a as usize].unwrap_or_default(), boxes[b as usize].unwrap_or_default());
                for ax in 0..3 {
                    let across = (0..3).filter(|&k| k != ax).all(|k| ahi[k].min(bhi[k]) - alo[k].max(blo[k]) >= MIN_FACE);
                    if !across {
                        continue;
                    }
                    // b against a's high face, or against its low face.
                    let side = if (blo[ax] - ahi[ax]).abs() <= TOUCH_TOL {
                        2u8
                    } else if (alo[ax] - bhi[ax]).abs() <= TOUCH_TOL {
                        1u8
                    } else {
                        continue;
                    };
                    let e = sides.entry((ca, cb, ax)).or_insert((0, (a, b)));
                    e.0 |= side;
                    // And a, seen from b: the opposite face of b.
                    let f = sides.entry((cb, ca, ax)).or_insert((0, (b, a)));
                    f.0 |= 3 - side;
                }
            }
        }
    }
    let mut out: Vec<Guide> = Vec::new();
    let mut keys: Vec<_> = sides.into_iter().filter(|(_, (s, _))| *s == 3).collect();
    keys.sort_by_key(|((a, b, ax), _)| (*a, *b, *ax));
    for ((held, other, ax), (_, parts)) in keys {
        if out.iter().any(|g| g.bodies == (other, held) && g.normal[ax] != 0.0) {
            continue;
        }
        let mut normal = DVec3::ZERO;
        normal[ax] = 1.0;
        out.push(Guide { bodies: (held, other), parts, normal });
    }
    out
}

/// How far to move body `held` across `along` so it sits in the middle of the opening the
/// `holder` body's parts make around it (a piston block built a little into one wall of its
/// opening and as far clear of the other, before it slides along `along`). Only an opening as
/// wide as the body, within [`FIT_TOL`], walled on both sides across `along`, and a move of at
/// most [`MAX_NUDGE`] count. `None`: nothing to move. Square-placed parts only, as guides.
pub fn opening_offset(parts: &[PartInst], g: &ConnectivityGraph, held: ClusterId, holder: ClusterId, along: DVec3) -> Option<DVec3> {
    let across = Across::new(parts, g, held, holder)?;
    let mut shift = DVec3::ZERO;
    for a in 0..3 {
        if axis(a).dot(along.normalize_or_zero()).abs() <= 0.1
            && let Some(off) = across.offset(a)
        {
            shift[a] = off;
        }
    }
    (shift.length() > TOUCH_TOL).then_some(shift)
}

/// The opening body `held` sits in, a little off its middle, after Connect put it there: walled
/// on both sides in two directions and open in the third (the way it can slide). Returns how far
/// to move it to the middle and the open direction. `None`: no such opening, or in its middle.
pub fn opening_fit(parts: &[PartInst], g: &ConnectivityGraph, held: ClusterId, holder: ClusterId) -> Option<(DVec3, DVec3)> {
    let across = Across::new(parts, g, held, holder)?;
    let offs: Vec<Option<f64>> = (0..3).map(|a| across.offset(a)).collect();
    // Exactly one direction open: in a box walled all round it could not slide.
    let open: Vec<usize> = (0..3).filter(|&a| offs[a].is_none()).collect();
    let [along] = open[..] else { return None };
    let mut shift = DVec3::ZERO;
    for a in (0..3).filter(|&a| a != along) {
        shift[a] = offs[a]?;
    }
    (shift.length() > TOUCH_TOL).then(|| (shift, axis(along)))
}

fn axis(a: usize) -> DVec3 {
    [DVec3::X, DVec3::Y, DVec3::Z][a]
}

/// The box of a held body and the boxes of its holder's square-placed parts.
struct Across {
    lo: DVec3,
    hi: DVec3,
    walls: Vec<(DVec3, DVec3)>,
}

impl Across {
    fn new(parts: &[PartInst], g: &ConnectivityGraph, held: ClusterId, holder: ClusterId) -> Option<Self> {
        let boxes: Vec<(usize, (DVec3, DVec3))> = parts.iter().enumerate().filter_map(|(pi, p)| square_box(p).map(|b| (pi, b))).collect();
        let (lo, hi) =
            boxes.iter().filter(|(pi, _)| g.cluster_of[*pi] == held).map(|(_, b)| *b).reduce(|a, b| (a.0.min(b.0), a.1.max(b.1)))?;
        let walls = boxes.iter().filter(|(pi, _)| g.cluster_of[*pi] == holder).map(|(_, b)| *b).collect();
        Some(Self { lo, hi, walls })
    }

    /// Along axis `a`: how far the body is from the middle of an opening as wide as it, walled on
    /// both sides (0 in the middle). `None`: not walled on both sides, or not as wide.
    fn offset(&self, a: usize) -> Option<f64> {
        let (lo, hi) = (self.lo, self.hi);
        let mid = (lo[a] + hi[a]) * 0.5;
        let (mut wall_lo, mut wall_hi) = (f64::NEG_INFINITY, f64::INFINITY);
        for &(blo, bhi) in &self.walls {
            // Beside the body: overlapping it along the other two axes.
            let faces = (0..3).filter(|&k| k != a).all(|k| bhi[k].min(hi[k]) - blo[k].max(lo[k]) >= MIN_FACE);
            if !faces || bhi[a] - blo[a] < 1.0 {
                continue;
            }
            let centre = (blo[a] + bhi[a]) * 0.5;
            if centre < mid && bhi[a] <= lo[a] + MAX_NUDGE + TOUCH_TOL {
                wall_lo = wall_lo.max(bhi[a]);
            } else if centre > mid && blo[a] >= hi[a] - MAX_NUDGE - TOUCH_TOL {
                wall_hi = wall_hi.min(blo[a]);
            }
        }
        if !(wall_lo.is_finite() && wall_hi.is_finite()) || ((wall_hi - wall_lo) - (hi[a] - lo[a])).abs() > FIT_TOL {
            return None;
        }
        let off = (wall_lo + wall_hi) * 0.5 - mid;
        (off.abs() <= MAX_NUDGE).then_some(if off.abs() > TOUCH_TOL { off } else { 0.0 })
    }
}

/// How much wider or narrower than the body its opening may be and still be fitted (LDU).
const FIT_TOL: f64 = 1.0;
/// The furthest a body is nudged into its opening (LDU): a few LDU of building slop.
const MAX_NUDGE: f64 = 8.0;

#[cfg(test)]
mod opening_tests {
    use super::*;
    use kb_partdata::ResolvedPart;
    use std::sync::Arc;

    /// A part with no connectors filling the box `lo`..`hi` (model space).
    fn boxed(lo: DVec3, hi: DVec3) -> PartInst {
        PartInst {
            xform: glam::DAffine3::IDENTITY,
            data: Arc::new(ResolvedPart {
                conns: vec![],
                features: vec![],
                dropped: 0,
                takes_studs: None,
                link: None,
                under: Default::default(),
            }),
            bounds: Some((lo, hi)),
        }
    }

    #[test]
    fn a_block_built_into_one_wall_of_its_opening_is_moved_to_its_middle() {
        // Walls at z <= -40 and z >= 0 around a 40-wide block built at z -36..4 (4 into the back).
        let parts = vec![
            boxed(DVec3::new(-40.0, 0.0, -60.0), DVec3::new(0.0, 24.0, -40.0)),
            boxed(DVec3::new(-40.0, 0.0, 0.0), DVec3::new(0.0, 24.0, 20.0)),
            boxed(DVec3::new(-40.0, 0.0, -36.0), DVec3::new(0.0, 24.0, 4.0)),
        ];
        let mut g = crate::build(&parts);
        // The two walls are one body (the frame), the block another.
        g.cluster_of = vec![0, 0, 1];
        let shift = opening_offset(&parts, &g, 1, 0, DVec3::Y).expect("a nudge");
        assert!((shift - DVec3::new(0.0, 0.0, -4.0)).length() < 1e-9, "{shift:?}");
        // Walled across z only: no opening to fit after Connect (it needs two walled directions).
        assert_eq!(opening_fit(&parts, &g, 1, 0), None);
        // Centred already, or in an opening much wider than it: nothing.
        let mut centred = parts.clone();
        centred[2] = boxed(DVec3::new(-40.0, 0.0, -40.0), DVec3::new(0.0, 24.0, 0.0));
        assert_eq!(opening_offset(&centred, &g, 1, 0, DVec3::Y), None);
        let mut wide = parts.clone();
        wide[1] = boxed(DVec3::new(-40.0, 0.0, 20.0), DVec3::new(0.0, 24.0, 40.0));
        assert_eq!(opening_offset(&wide, &g, 1, 0, DVec3::Y), None);
    }

    #[test]
    fn after_connect_a_block_off_the_middle_of_a_four_walled_opening_is_fitted_and_slides_up() {
        // Walls at z <= -40, z >= 0, x <= -40 and x >= 0; the block 4 into the z >= 0 wall.
        let parts = vec![
            boxed(DVec3::new(-40.0, 0.0, -60.0), DVec3::new(0.0, 24.0, -40.0)),
            boxed(DVec3::new(-40.0, 0.0, 0.0), DVec3::new(0.0, 24.0, 20.0)),
            boxed(DVec3::new(-60.0, 0.0, -40.0), DVec3::new(-40.0, 24.0, 0.0)),
            boxed(DVec3::new(0.0, 0.0, -40.0), DVec3::new(20.0, 24.0, 0.0)),
            boxed(DVec3::new(-40.0, 0.0, -36.0), DVec3::new(0.0, 24.0, 4.0)),
        ];
        let mut g = crate::build(&parts);
        g.cluster_of = vec![0, 0, 0, 0, 1];
        let (shift, along) = opening_fit(&parts, &g, 1, 0).expect("a fit");
        assert!((shift - DVec3::new(0.0, 0.0, -4.0)).length() < 1e-9, "{shift:?}");
        assert_eq!(along, DVec3::Y);
    }
}
