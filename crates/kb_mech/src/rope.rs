//! Strings (plan `mechanism-coverage.md` phase 6): a string's length round what it runs over is
//! held to its own length by a one-sided limit, exactly, like a joint limit: it never stretches,
//! and slack it does nothing. A drum it is tied to winds it in or pays it out; a pulley it runs
//! over rolls with it while it is taut. A load hanging on one ([`Mechanism::hang`]) swings about
//! the last pulley's axis and slides along the string.

use crate::limits::{Limit, LimitOn, LimitSource};
use crate::solve::{Row, add};
use crate::{BodyId, Mechanism};
use glam::DVec3;
use kb_connect::Line3;

/// How close to its length a string counts as taut (LDU): it holds, and its pulleys roll. Well
/// above what the position correction after a step leaves.
pub const TAUT: f64 = 0.05;
/// Projection rounds after a step that put a string past its length.
const PROJECT_ROUNDS: usize = 4;

/// A string through points on bodies.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Rope {
    /// Its points in order (rest coordinates): its ends' tie points, and the centres of the
    /// pulleys it runs over (a drum end: the drum's centre).
    pub points: Vec<(BodyId, DVec3)>,
    /// Its free length as `points` measure it: centre to centre, with what it wraps round
    /// pulleys taken off (LDU).
    pub length: f64,
    /// Drums it is tied to: (point index, coordinate, LDU wound in per radian of it).
    pub drums: Vec<(usize, usize, f64)>,
    /// Pulleys that roll with it: (point index, coordinate, groove radius, world axis of the
    /// coordinate at rest).
    pub rolls: Vec<(usize, usize, f64, DVec3)>,
    /// Graph parts it ties to and runs over, for messages.
    pub anchors: Vec<u32>,
    /// Its helper's member file, and the placement of the file holding the helper.
    pub file: String,
    pub within: Option<u32>,
}

impl Mechanism {
    /// Adds string `r`, held to its length by a limit. Returns its index.
    pub fn add_rope(&mut self, r: Rope) -> usize {
        let ri = self.ropes.len();
        let body = r.points.last().map_or(self.ground, |p| p.0);
        self.ropes.push(r);
        self.limits.push(Limit {
            on: LimitOn::Rope(ri),
            lo: f64::NEG_INFINITY,
            hi: 0.0,
            source: (LimitSource::String, LimitSource::String),
            body,
        });
        self.rebuild_islands();
        ri
    }

    /// The world points of string `ri`, now.
    fn rope_world(&self, ri: usize) -> Vec<(BodyId, DVec3)> {
        self.ropes[ri].points.iter().map(|&(b, p)| (b, self.poses[b as usize].transform_point3(p))).collect()
    }

    /// How much longer string `ri`'s path is than the string (LDU): 0 taut, negative slack.
    pub fn rope_value(&self, ri: usize) -> f64 {
        let r = &self.ropes[ri];
        let w = self.rope_world(ri);
        let path: f64 = w.windows(2).map(|p| p[0].1.distance(p[1].1)).sum();
        path - r.length + r.drums.iter().map(|&(_, k, rate)| rate * self.q[k]).sum::<f64>()
    }

    /// How slack string `ri` is (LDU; 0 taut).
    pub fn rope_slack(&self, ri: usize) -> f64 {
        (-self.rope_value(ri)).max(0.0)
    }

    /// How fast the path from string `ri`'s first point to point `upto` grows per unit of each
    /// coordinate (LDU).
    fn rope_path_coefs(&self, ri: usize, upto: usize) -> Vec<(usize, f64)> {
        let w = self.rope_world(ri);
        let mut coefs: Vec<(usize, f64)> = Vec::new();
        for s in w.windows(2).take(upto) {
            let u = (s[1].1 - s[0].1).normalize_or_zero();
            if u == DVec3::ZERO {
                continue;
            }
            for (sign, (body, p)) in [(1.0, s[1]), (-1.0, s[0])] {
                for (k, v) in self.point_jacobian(body, p) {
                    add(&mut coefs, k, sign * u.dot(v));
                }
            }
        }
        coefs
    }

    /// String `ri`'s limit row: how fast its value grows per unit of each coordinate.
    pub(crate) fn rope_row(&self, ri: usize) -> Row {
        let r = &self.ropes[ri];
        let mut coefs = self.rope_path_coefs(ri, r.points.len());
        for &(_, k, rate) in &r.drums {
            add(&mut coefs, k, rate);
        }
        coefs.retain(|(_, c)| c.abs() > 1e-12);
        Row { coefs, rhs: 0.0 }
    }

    /// While string `ri` is taut, each pulley it runs over turns with it: its rim at the string's
    /// speed through it (the rate the string between its first point and the pulley grows, plus
    /// what a drum there pays out).
    pub(crate) fn roll_rows(&self, ri: usize) -> Vec<Row> {
        let r = &self.ropes[ri];
        if r.rolls.is_empty() || self.rope_value(ri) < -TAUT {
            return Vec::new();
        }
        let w = self.rope_world(ri);
        let mut out = Vec::new();
        for &(i, k, radius, axis) in &r.rolls {
            if i == 0 || i + 1 >= w.len() {
                continue;
            }
            let (din, dout) = ((w[i].1 - w[i - 1].1).normalize_or_zero(), (w[i + 1].1 - w[i].1).normalize_or_zero());
            // The string meets the rim on the outside of its bend.
            let m = -(dout - din * dout.dot(din)).normalize_or_zero();
            if m == DVec3::ZERO {
                continue;
            }
            let body = self.coord_body[k];
            let a = self.bodies[body as usize].parent.map_or(axis, |p| self.poses[p as usize].matrix3 * axis);
            let rim = a.cross(m * radius).dot(din);
            let mut coefs: Vec<(usize, f64)> = self.rope_path_coefs(ri, i).into_iter().map(|(c, v)| (c, -v)).collect();
            for &(di, dk, rate) in &r.drums {
                if di == 0 {
                    add(&mut coefs, dk, -rate);
                }
            }
            add(&mut coefs, k, rim);
            coefs.retain(|(_, c)| c.abs() > 1e-12);
            out.push(Row { coefs, rhs: 0.0 });
        }
        out
    }

    /// The coordinates string `ri` ties together (for islands): its path's, its drums' and its
    /// pulleys'.
    pub(crate) fn rope_coords(&self, ri: usize) -> Vec<usize> {
        let r = &self.ropes[ri];
        let mut ks: Vec<usize> = self.rope_row(ri).coefs.iter().map(|&(k, _)| k).collect();
        for &(i, _, _) in &r.drums {
            ks.extend(self.point_jacobian(r.points[i].0, r.points[i].1).into_iter().map(|(k, _)| k));
        }
        ks.extend(r.rolls.iter().map(|&(_, k, _, _)| k));
        ks.sort_unstable();
        ks.dedup();
        ks
    }

    /// After a step: a string the step carried past its length (the curve of a swing, a load
    /// caught falling) is pulled back to it by the free coordinates (not its drums or pulleys),
    /// and what they still move to stretch it is taken off their speeds (else it would carry
    /// them out again, step after step, faster each time).
    pub(crate) fn project_ropes(&mut self) {
        for ri in 0..self.ropes.len() {
            if self.rope_value(ri) <= 0.0 {
                continue;
            }
            for _ in 0..PROJECT_ROUNDS {
                let g = self.rope_value(ri);
                if g <= 0.0 {
                    break;
                }
                let fixed: Vec<usize> = self.ropes[ri].drums.iter().map(|d| d.1).chain(self.ropes[ri].rolls.iter().map(|r| r.1)).collect();
                let row = self.rope_row(ri);
                let free: Vec<(usize, f64)> = row.coefs.into_iter().filter(|(k, _)| !fixed.contains(k)).collect();
                let norm: f64 = free.iter().map(|(_, c)| c * c).sum();
                if norm < 1e-12 {
                    break;
                }
                for (k, c) in free {
                    self.q[k] -= g * c / norm;
                }
                self.update_poses();
            }
            let fixed: Vec<usize> = self.ropes[ri].drums.iter().map(|d| d.1).chain(self.ropes[ri].rolls.iter().map(|r| r.1)).collect();
            let row = self.rope_row(ri);
            let rate: f64 = row.coefs.iter().map(|&(k, c)| c * self.qd[k]).sum();
            let free: Vec<(usize, f64)> = row.coefs.into_iter().filter(|(k, _)| !fixed.contains(k)).collect();
            let norm: f64 = free.iter().map(|(_, c)| c * c).sum();
            if rate > 0.0 && norm > 1e-12 {
                for (k, c) in free {
                    self.qd[k] -= rate * c / norm;
                }
            }
        }
    }

    /// Hangs loose body `load` (a root of its own, joined to nothing) on a string from `parent`:
    /// it turns about `axis` (the last pulley's) and slides out along `out` (unit, rest
    /// coordinates, from the axis to the load), at least `min_out` from the axis. `at` is how far
    /// out it is now. Two new coordinates; the islands are rebuilt.
    pub fn hang(&mut self, load: BodyId, parent: BodyId, axis: Line3, out: DVec3, at: f64, min_out: f64) -> Result<(), String> {
        self.attach_loose(load, parent)?;
        let k = self.q.len();
        let body = &mut self.bodies[load as usize];
        body.axis = Some(axis);
        body.swing = Some(out);
        body.coord = Some(k);
        body.slide_coord = Some(k + 1);
        self.coord_body.extend([load, load]);
        self.q.extend([0.0, 0.0]);
        self.qd.extend([0.0, 0.0]);
        self.limits.push(Limit {
            on: LimitOn::Coord(k + 1),
            lo: min_out - at,
            hi: f64::INFINITY,
            source: (LimitSource::String, LimitSource::String),
            body: load,
        });
        self.rebuild_islands();
        Ok(())
    }

    /// Hangs loose body `load` from `parent` sliding along `dir` only (a pulley block between two
    /// strands). One new coordinate; the islands are rebuilt.
    pub fn hang_sliding(&mut self, load: BodyId, parent: BodyId, dir: DVec3) -> Result<(), String> {
        self.attach_loose(load, parent)?;
        let k = self.q.len();
        let body = &mut self.bodies[load as usize];
        body.slide = Some(dir);
        body.coord = Some(k);
        self.coord_body.push(load);
        self.q.push(0.0);
        self.qd.push(0.0);
        self.rebuild_islands();
        Ok(())
    }

    /// Makes loose root `load` (and what hangs from it) a child of `parent` in the tree.
    fn attach_loose(&mut self, load: BodyId, parent: BodyId) -> Result<(), String> {
        let b = &self.bodies[load as usize];
        // A loose part, or the frame of a group joined to nothing else (it would stand still).
        let loose = !b.grounded || self.frames.contains(&load);
        if b.parent.is_some() || load == self.ground || !loose || load == parent {
            return Err("the load is joined to something already".into());
        }
        // `parent` must not hang from `load`.
        let mut x = Some(parent);
        while let Some(y) = x {
            if y == load {
                return Err("the load holds the string's pulley".into());
            }
            x = self.bodies[y as usize].parent;
        }
        self.bodies[load as usize].parent = Some(parent);
        // Tree order: the load and everything under it after the parent (moved to the end).
        let under: Vec<BodyId> = self
            .order
            .iter()
            .copied()
            .filter(|&o| {
                let mut x = Some(o);
                while let Some(y) = x {
                    if y == load {
                        return true;
                    }
                    x = self.bodies[y as usize].parent;
                }
                false
            })
            .collect();
        self.order.retain(|o| !under.contains(o));
        // Hung from the tree, it reaches the frame as its parent does (a loose part is no wall,
        // and stops nothing: this one does).
        let grounded = parent == self.ground || self.bodies[parent as usize].grounded;
        for &o in &under {
            self.bodies[o as usize].grounded = grounded;
        }
        self.order.extend(under);
        self.frames.retain(|&f| f != load);
        Ok(())
    }
}
