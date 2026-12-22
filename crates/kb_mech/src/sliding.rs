//! Sliding gears (plan `docs/plans/sliding-gears.md`).
//!
//! A gear that slides along its axle meshes with a gear beside it only while their teeth overlap:
//! a gearbox's selector gear, slid one way or the other by a lever or a plate. Two spur gears on
//! parallel axes at the meshing distance, one of which can move along its axis (a cylindrical or
//! sliding joint between them), are a sliding mesh. Its gear row is in the solve only while the
//! faces overlap by [`ENGAGE`] or more, and it lets go only below [`ENGAGE`] − [`HYSTERESIS`], so a
//! gear at the edge does not chatter. On engaging, the slid gear turns the fraction of a tooth
//! that puts its teeth in its partner's gaps.

use crate::{BodyId, Coupling, Mechanism, find_carrier, path_between};
use glam::DVec3;
use kb_connect::{ConnectivityGraph, Line3, PartInst, SPUR_CENTRE_TOL, WorldGear, spur_turn, world_gears};

/// The faces overlap this much along the axis to engage (LDU): about a quarter of an 8T's face.
pub const ENGAGE: f64 = 2.0;
/// An engaged mesh lets go only this much below [`ENGAGE`] (LDU).
pub const HYSTERESIS: f64 = 1.0;
/// Gears further than this along the axis from overlapping are not candidates (LDU, 10 studs): so
/// that every gear on a long parallel shaft does not become one.
const TRAVEL: f64 = 200.0;
/// Parallel axes (as `kb_connect`'s spur test).
const PARALLEL: f64 = 0.9994;

/// Two gears that mesh only while their faces overlap along the axis.
#[derive(Debug, Clone)]
pub struct SlidingMesh {
    /// Graph part and feature of each gear.
    pub a: (u32, u32),
    pub b: (u32, u32),
    /// The gears at rest (model space).
    pub gear_a: WorldGear,
    pub gear_b: WorldGear,
    /// The coordinates that move one gear along the axis relative to the other.
    pub slides: Vec<usize>,
    /// The row while engaged (`a`, `b` the gears' bodies).
    pub coupling: Coupling,
    pub engaged: bool,
}

/// Every sliding mesh. Gears that mesh as built keep their fixed mesh for now (plan §2.1: a
/// gearbox built in gear does not shift out of it yet), so that no model that meshes as built
/// changes.
pub(crate) fn detect(m: &Mechanism, graph: &ConnectivityGraph, parts: &[PartInst]) -> Vec<SlidingMesh> {
    // Gears that swing or are pressed into mesh have their own rule.
    let mut taken: Vec<u32> = Vec::new();
    for s in &m.swings {
        taken.extend([s.arm, s.planet]);
    }
    let pressed: Vec<(u32, u32)> = m.presses.iter().flat_map(|p| p.gears).collect();
    let body = |g: &WorldGear| graph.cluster_of[g.part as usize];
    let gears: Vec<WorldGear> = world_gears(parts)
        .into_iter()
        .filter(|g| g.spur_capable() && !taken.contains(&body(g)) && !pressed.contains(&(g.part, g.feat)))
        .collect();
    let mut out = Vec::new();
    for i in 0..gears.len() {
        for k in i + 1..gears.len() {
            let (ga, gb) = (&gears[i], &gears[k]);
            let (ba, bb) = (body(ga), body(gb));
            let dot = ga.axis.dot(gb.axis);
            if ba == bb || dot.abs() <= PARALLEL {
                continue;
            }
            let delta = gb.center - ga.center;
            let reach = (ga.width + gb.width) * 0.5;
            let axial = delta.dot(ga.axis);
            if (delta.reject_from(ga.axis).length() - (ga.radius + gb.radius)).abs() > SPUR_CENTRE_TOL || axial.abs() > reach + TRAVEL {
                continue;
            }
            let slides = axial_freedom(m, ba, bb, ga.axis);
            if slides.is_empty() {
                continue;
            }
            // Meshed as built (or by an override): a fixed mesh.
            let key = |x: &WorldGear| (x.part, x.feat);
            if graph.meshes.iter().any(|me| (me.a, me.b) == (key(ga), key(gb)) || (me.a, me.b) == (key(gb), key(ga))) {
                continue;
            }
            let (a_line, b_line) = (Line3 { point: ga.center, dir: ga.axis }, Line3 { point: gb.center, dir: gb.axis });
            let (carrier, carrier_exact) = find_carrier(&m.bodies, &m.closures, ba, &a_line, bb, &b_line);
            let coupling = Coupling {
                mesh: usize::MAX,
                a: ba,
                b: bb,
                a_axis: ga.axis,
                b_axis: gb.axis,
                a_line,
                b_line,
                ratio: -f64::from(ga.teeth) / f64::from(gb.teeth) * dot.signum(),
                carrier,
                carrier_exact,
                worm: false,
                clutch: false,
            };
            out.push(SlidingMesh { a: key(ga), b: key(gb), gear_a: ga.clone(), gear_b: gb.clone(), slides, coupling, engaged: false });
        }
    }
    out
}

/// The coordinates on the tree path between bodies `a` and `b` that slide along `axis`: a
/// cylindrical joint's slide, or a sliding joint's.
fn axial_freedom(m: &Mechanism, a: BodyId, b: BodyId, axis: DVec3) -> Vec<usize> {
    let along = |d: DVec3| d.dot(axis).abs() > PARALLEL;
    path_between(&m.bodies, a, b)
        .into_iter()
        .filter_map(|x| {
            let body = &m.bodies[x as usize];
            match (body.slide_coord, body.axis, body.slide, body.coord) {
                (Some(k), Some(l), ..) if along(l.dir) => Some(k),
                (_, None, Some(d), Some(k)) if along(d) => Some(k),
                _ => None,
            }
        })
        .collect()
}

impl Mechanism {
    /// Whether moving `body`'s joint slides a sliding gear: its coordinate is one that moves a
    /// sliding mesh along its axis, or is tied to one by loop joints (a plate pushing the
    /// selector's axle). Like a driving ring's lever, it can then be dragged while the rest runs.
    pub fn slides_gears(&self, body: BodyId) -> bool {
        let Some(k) = self.bodies[body as usize].coord else { return false };
        let slides: Vec<usize> = self.sliding.iter().flat_map(|s| s.slides.iter().copied()).collect();
        if slides.contains(&k) {
            return true;
        }
        if slides.is_empty() {
            return false;
        }
        // Coordinates tied by the loop joints alone (not the gears).
        let mut uf: Vec<usize> = (0..self.coord_count()).collect();
        fn find(uf: &mut [usize], mut x: usize) -> usize {
            while uf[x] != x {
                uf[x] = uf[uf[x]];
                x = uf[x];
            }
            x
        }
        for ci in 0..self.closures.len() {
            for row in self.closure_rows(ci, false).0 {
                for w in row.coefs.windows(2) {
                    let (a, b) = (find(&mut uf, w[0].0), find(&mut uf, w[1].0));
                    uf[a] = b;
                }
            }
        }
        let root = find(&mut uf, k);
        slides.iter().any(|&x| find(&mut uf, x) == root)
    }

    /// Gear `g` (at rest) where body `b` has it now.
    fn gear_now(&self, b: BodyId, g: &WorldGear) -> WorldGear {
        let p = self.poses[b as usize];
        WorldGear { center: p.transform_point3(g.center), axis: p.matrix3 * g.axis, ref_dir: p.matrix3 * g.ref_dir, ..g.clone() }
    }

    /// How far the faces of sliding mesh `si` overlap along the axis now (LDU; negative when apart),
    /// and whether the gears are still at the meshing distance.
    pub fn sliding_overlap(&self, si: usize) -> (f64, bool) {
        let s = &self.sliding[si];
        let (a, b) = (self.gear_now(s.coupling.a, &s.gear_a), self.gear_now(s.coupling.b, &s.gear_b));
        let delta = b.center - a.center;
        let reach = (a.width + b.width) * 0.5;
        let apart = (delta.reject_from(a.axis).length() - (a.radius + b.radius)).abs();
        (reach - delta.dot(a.axis).abs(), apart <= SPUR_CENTRE_TOL && a.axis.dot(b.axis).abs() > PARALLEL)
    }

    /// The rows of sliding mesh `si`: its gear row while engaged.
    pub(crate) fn sliding_rows(&self, si: usize) -> Vec<crate::solve::Row> {
        let s = &self.sliding[si];
        if s.engaged { vec![self.gear_row(&s.coupling)] } else { Vec::new() }
    }

    /// Puts each sliding mesh in the state its overlap gives, and turns a gear that engages into
    /// its partner's gaps. True if any changed (rebuild the islands).
    pub(crate) fn update_sliding(&mut self) -> bool {
        let mut changed = false;
        for si in 0..self.sliding.len() {
            let (overlap, near) = self.sliding_overlap(si);
            let s = &self.sliding[si];
            let next = near && if s.engaged { overlap >= ENGAGE - HYSTERESIS } else { overlap >= ENGAGE };
            if next != s.engaged {
                self.sliding[si].engaged = next;
                changed = true;
                if next {
                    self.snap_sliding(si);
                }
            }
        }
        changed
    }

    /// Turns one gear of sliding mesh `si` (the one that slides, if it turns on its own joint)
    /// at most half a tooth, so its teeth sit in the other's gaps.
    fn snap_sliding(&mut self, si: usize) {
        let s = &self.sliding[si];
        let slid = |b: BodyId| self.bodies[b as usize].slide_coord.is_some_and(|k| s.slides.contains(&k));
        let turns = |b: BodyId, g: &WorldGear| {
            let body = &self.bodies[b as usize];
            match (body.coord, body.axis) {
                (Some(k), Some(l)) if body.slide.is_none() && l.same_as(&Line3 { point: g.center, dir: g.axis }, 1.0) => {
                    Some((k, l.dir.dot(g.axis).signum()))
                }
                _ => None,
            }
        };
        let (a, b) = (self.gear_now(s.coupling.a, &s.gear_a), self.gear_now(s.coupling.b, &s.gear_b));
        // (gear to turn, its coordinate and sign, the gear it sits against)
        let mut order = [(s.coupling.b, &s.gear_b, b.clone(), a.clone()), (s.coupling.a, &s.gear_a, a, b)];
        if slid(s.coupling.a) && !slid(s.coupling.b) {
            order.swap(0, 1);
        }
        let Some((k, sign, angle)) = order.iter().find_map(|(body, rest, now, other)| {
            let (k, sign) = turns(*body, rest)?;
            Some((k, sign, spur_turn(other, now)?))
        }) else {
            return;
        };
        self.q[k] += angle * sign;
        self.update_poses();
    }
}

#[cfg(test)]
mod tests {
    use crate::tests::{body, frame, gear_feat, geared_shaft, part};
    use crate::{BodyId, Mechanism};
    use glam::DVec3;
    use kb_connect::{PartInst, build};

    /// A selector shaft at (20, 0) with an 8T at `z`, between an 8T shaft at (0, 0) (gear at
    /// z = −20) and a 24T shaft at (60, 0) (gear at z = +20), all turning in one frame. The
    /// selector's turn gets a slide coordinate by hand (in a model a loop through what pushes it
    /// gives it one). Returns the mechanism, the selector's slide coordinate (+ towards the 24T)
    /// and the bodies of the selector, the 8T and the 24T.
    fn gearbox(z: f64) -> (Mechanism, usize, f64, [BodyId; 3]) {
        let shaft = |x: f64, teeth: u32, gz: f64| {
            part(geared_shaft(x, 0.0, teeth).data.conns.clone(), vec![gear_feat(teeth, DVec3::new(x, 0.0, gz))])
        };
        let parts: Vec<PartInst> =
            vec![frame(&[(0.0, 0.0), (20.0, 0.0), (60.0, 0.0)]), shaft(20.0, 8, z), shaft(0.0, 8, -20.0), shaft(60.0, 24, 20.0)];
        let g = build(&parts);
        let mut m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
        let sel = body(&m, 1);
        let k = m.coord_body.len();
        m.coord_body.push(sel);
        m.q.push(0.0);
        m.qd.push(0.0);
        m.bodies[sel as usize].slide_coord = Some(k);
        m.sliding = super::detect(&m, &g, &parts);
        m.update_sliding();
        m.rebuild_islands();
        let sign = m.bodies[sel as usize].axis.unwrap().dir.z.signum();
        let bodies = [sel, body(&m, 2), body(&m, 3)];
        (m, k, sign, bodies)
    }

    /// Slides the selector to `z` from where it was built, and steps.
    fn slide(m: &mut Mechanism, k: usize, sign: f64, z: f64) {
        m.q[k] = z * sign;
        m.update_poses();
        m.step(1.0 / 240.0);
    }

    fn speeds(m: &Mechanism, b: [BodyId; 3]) -> [f64; 3] {
        b.map(|x| m.angular_velocity(x).z)
    }

    #[test]
    fn a_selector_in_neutral_drives_nothing_and_slid_either_way_drives_that_side() {
        let (mut m, k, sign, b) = gearbox(0.0);
        assert_eq!(m.sliding.len(), 2, "{:?}", m.sliding.iter().map(|s| (s.a, s.b)).collect::<Vec<_>>());
        assert!(m.sliding.iter().all(|s| !s.engaged));
        assert!(m.set_driver(b[0], 1.0));
        slide(&mut m, k, sign, 0.0);
        let [s, a, c] = speeds(&m, b);
        assert!((s.abs() - 1.0).abs() < 1e-9 && a.abs() < 1e-9 && c.abs() < 1e-9, "neutral: {s} {a} {c}");
        // To the 8T (z −20): it turns the other way at 1:1, the 24T stays.
        slide(&mut m, k, sign, -20.0);
        let [s, a, c] = speeds(&m, b);
        assert!((a + s).abs() < 1e-9 && c.abs() < 1e-9, "8T side: {s} {a} {c}");
        // To the 24T (z +20): it turns the other way at 1:3, the 8T stays.
        slide(&mut m, k, sign, 20.0);
        let [s, a, c] = speeds(&m, b);
        assert!((c + s / 3.0).abs() < 1e-9 && a.abs() < 1e-9, "24T side: {s} {a} {c}");
    }

    #[test]
    fn at_the_edge_it_engages_at_two_ldu_of_overlap_and_lets_go_below_one() {
        let (mut m, k, sign, _) = gearbox(0.0);
        // The 24T's face (9.5 wide, as the 8T's) meets the 8T's at 20 − 9.5 = 10.5 along.
        let at = |overlap: f64| 20.0 - 9.5 + overlap;
        let engaged = |m: &Mechanism| m.sliding.iter().any(|s| s.engaged);
        for (z, want) in [(at(1.5), false), (at(2.5), true), (at(1.5), true), (at(1.2), true), (at(0.5), false), (at(1.5), false)] {
            slide(&mut m, k, sign, z);
            assert_eq!(engaged(&m), want, "at overlap {:.1}", z - at(0.0));
        }
    }

    #[test]
    fn a_gear_slid_into_mesh_turns_its_teeth_into_the_gaps() {
        let (mut m, k, sign, _) = gearbox(0.0);
        slide(&mut m, k, sign, -20.0);
        let si = m.sliding.iter().position(|s| s.engaged).expect("engaged");
        let s = &m.sliding[si];
        let (a, b) = (m.gear_now(s.coupling.a, &s.gear_a), m.gear_now(s.coupling.b, &s.gear_b));
        let off = kb_connect::spur_turn(&a, &b).expect("they mesh");
        assert!(off.abs() < 1e-6, "teeth in the gaps: {off}");
    }

    #[test]
    fn a_selector_built_in_mesh_keeps_that_mesh_fixed_and_slides_into_the_other() {
        // For now: meshed as built, the pair is a fixed mesh (so no model built in mesh changes).
        let (mut m, k, sign, b) = gearbox(-20.0);
        assert_eq!(m.sliding.len(), 1, "only the 24T is a sliding mesh");
        assert_eq!(m.couplings.len(), 1, "the 8T stays a fixed mesh");
        assert!(m.set_driver(b[0], 1.0));
        slide(&mut m, k, sign, 0.0);
        let [s, _, c] = speeds(&m, b);
        assert!(c.abs() < 1e-9, "the 24T is still out of mesh: {s} {c}");
    }

    #[test]
    fn gears_that_cannot_slide_keep_their_fixed_mesh() {
        // The same box, the selector's slide not given: nothing is a sliding mesh.
        let parts: Vec<PartInst> = vec![frame(&[(0.0, 0.0), (20.0, 0.0)]), geared_shaft(0.0, 0.0, 8), geared_shaft(20.0, 0.0, 8)];
        let g = build(&parts);
        let m = Mechanism::build(&g, &parts, Some(g.cluster_of[0]));
        assert!(m.sliding.is_empty());
        assert_eq!(m.couplings.len(), 1);
    }
}
