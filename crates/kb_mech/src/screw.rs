//! Linear actuators' screws: the input turning on the actuator's axis moves the piston along it
//! (`lead` LDU per turn), never the other way round (the screw holds what pushes on the piston),
//! and at either end of the stroke a clutch lets the input turn on without it.

use crate::solve::{Row, add, find};
use crate::{BodyId, Line3, Mechanism};
use glam::DVec3;

/// Within this of an end of its stroke (LDU) a piston is at it.
const AT_END: f64 = 1e-6;

/// A linear actuator's screw between its body, its input and its piston.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScrewCoupling {
    pub body: BodyId,
    pub input: BodyId,
    pub rod: BodyId,
    /// The actuator's axis (rest coordinates): a point on the piston's line and the way it slides
    /// out.
    pub line: Line3,
    /// LDU the piston slides out per turn of the input against the body, right-handed about
    /// `line.dir`.
    pub lead: f64,
    /// How far the piston can go in and out from where it rests in the model (LDU, `lo ≤ 0 ≤ hi`
    /// when it rests within its stroke).
    pub travel: (f64, f64),
}

impl Mechanism {
    /// Adds a screw (after [`Mechanism::build`]; the islands are rebuilt).
    pub fn add_screw(&mut self, s: ScrewCoupling) {
        self.screws.push(s);
        self.screw_slip.push(false);
        self.rebuild_islands();
    }

    /// The axis's way out now, and the point on it the piston and the body share at rest.
    fn screw_axis(&self, si: usize) -> (DVec3, DVec3, DVec3) {
        let s = &self.screws[si];
        let body = &self.poses[s.body as usize];
        let u = (body.matrix3 * s.line.dir).normalize_or_zero();
        (u, self.poses[s.rod as usize].transform_point3(s.line.point), body.transform_point3(s.line.point))
    }

    /// How far screw `si`'s piston is out from where it rests in the model (LDU).
    pub fn screw_out(&self, si: usize) -> f64 {
        let (u, rod, body) = self.screw_axis(si);
        (rod - body).dot(u)
    }

    /// The piston's slide rate out per coordinate: `u·(v_rod − v_body)` at the piston's point.
    fn screw_slide(&self, si: usize) -> Vec<(usize, f64)> {
        let s = &self.screws[si];
        let (u, p, _) = self.screw_axis(si);
        let mut coefs: Vec<(usize, f64)> = Vec::new();
        for (k, j) in self.point_jacobian(s.rod, p) {
            add(&mut coefs, k, u.dot(j));
        }
        for (k, j) in self.point_jacobian(s.body, p) {
            add(&mut coefs, k, -u.dot(j));
        }
        coefs
    }

    /// The input's turning rate against the body about the axis, per coordinate.
    fn screw_turn(&self, si: usize) -> Vec<(usize, f64)> {
        let s = &self.screws[si];
        let (u, _, _) = self.screw_axis(si);
        let mut coefs: Vec<(usize, f64)> = Vec::new();
        for (k, a) in self.path_axes(s.input, None) {
            add(&mut coefs, k, a.dot(u));
        }
        for (k, a) in self.path_axes(s.body, None) {
            add(&mut coefs, k, -a.dot(u));
        }
        coefs
    }

    /// Screw `si`'s row: the piston slides out `lead` per turn of the input,
    /// `slide − lead/2π · turn = 0`.
    pub(crate) fn screw_row(&self, si: usize) -> Row {
        let k = self.screws[si].lead / std::f64::consts::TAU;
        let mut coefs = self.screw_slide(si);
        for (c, v) in self.screw_turn(si) {
            add(&mut coefs, c, -k * v);
        }
        coefs.retain(|(_, v)| v.abs() > 1e-12);
        Row { coefs, rhs: 0.0 }
    }

    /// The rows of island `ii`'s screws whose clutch holds (not slipping at an end).
    pub(crate) fn screw_rows(&self, ii: usize) -> Vec<Row> {
        self.islands[ii].screws.iter().filter(|&&si| !self.screw_slip[si]).map(|&si| self.screw_row(si)).collect()
    }

    /// Island `ii`'s screws that nothing turns from their input's side, held: the piston cannot
    /// turn the screw back, so pushing on it moves nothing. One row each, the input still against
    /// the body (with the screw's row, the piston too).
    pub(crate) fn screw_holds(&self, ii: usize) -> Vec<Row> {
        let isl = &self.islands[ii];
        if isl.screws.is_empty() {
            return Vec::new();
        }
        // The island's coordinates linked by gears, racks, swing arms and driving rings (not by
        // loops, worms or screws, which carry nothing back to an input): those a driver reaches
        // are driven.
        let mut uf: Vec<usize> = (0..self.coord_count()).collect();
        let mut link = |row: &Row| {
            for w in row.coefs.windows(2) {
                let (a, b) = (find(&mut uf, w[0].0), find(&mut uf, w[1].0));
                uf[a] = b;
            }
        };
        for &ci in isl.couplings.iter().filter(|&&ci| !self.couplings[ci].worm) {
            link(&self.coupling_row(ci));
        }
        for row in self.rack_rows(ii, false) {
            link(&row);
        }
        for &si in &isl.swings {
            self.swing_rows(si, false).iter().for_each(&mut link);
        }
        for &ri in &isl.shifts {
            self.shift_rows(ri).iter().for_each(&mut link);
        }
        for &si in &isl.sliding {
            self.sliding_rows(si).iter().for_each(&mut link);
        }
        let mut driven: Vec<usize> = Vec::new();
        for row in self.driver_rows(ii, false) {
            driven.extend(row.coefs.iter().map(|&(k, _)| find(&mut uf, k)));
        }
        let mut out = Vec::new();
        for &si in &isl.screws {
            let s = &self.screws[si];
            let below: Vec<usize> = self.path_axes(s.body, None).into_iter().map(|(k, _)| k).collect();
            let own: Vec<usize> = self.path_axes(s.input, None).into_iter().map(|(k, _)| k).filter(|k| !below.contains(k)).collect();
            if own.iter().any(|&k| driven.contains(&find(&mut uf, k))) {
                continue;
            }
            let mut coefs = self.screw_turn(si);
            coefs.retain(|(_, v)| v.abs() > 1e-12);
            if !coefs.is_empty() {
                out.push(Row { coefs, rhs: 0.0 });
            }
        }
        out
    }

    /// After a velocity solve `rate` (the island's speeds): the screws of island `ii` it drives
    /// past an end of their stroke start slipping (their input turns on, the piston stays), and
    /// those moving back in from it engage again. True when a clutch changed.
    pub(crate) fn update_screw_slip(&mut self, ii: usize, rate: &dyn Fn(&Row) -> f64) -> bool {
        let mut changed = false;
        for si in self.islands[ii].screws.clone() {
            let (lo, hi) = self.screws[si].travel;
            let out = self.screw_out(si);
            let slide = Row { coefs: self.screw_slide(si), rhs: 0.0 };
            // With the screw engaged, the way the piston would go.
            let v = if self.screw_slip[si] {
                let k = self.screws[si].lead / std::f64::consts::TAU;
                k * rate(&Row { coefs: self.screw_turn(si), rhs: 0.0 })
            } else {
                rate(&slide)
            };
            let past = (out >= hi - AT_END && v > 1e-9) || (out <= lo + AT_END && v < -1e-9);
            if past != self.screw_slip[si] {
                self.screw_slip[si] = past;
                changed = true;
            }
        }
        changed
    }
}
