//! Cams: a part turning on its axle pushes a follower (an arm on a pivot, a plunger on a guide)
//! that turns or slides on the same carrier. The cam's surface is measured once from the parts'
//! shapes ([`Cam::profile`]: at each angle of the cam, the lowest place the follower can be
//! without cutting into it, lobe and hub alike). The follower may not go below it, `side·(q_f −
//! f(θ)) ≥ 0`, a one-sided row like a contact stop: it holds only while the follower rests on the
//! surface and would move into it (`q̇_f = f′(θ)·q̇_cam`), so gravity or a spring keeps the
//! follower on the cam, it rides up each lobe and falls back, and lifted by hand it comes off.
//! With several cams on one follower, the highest surface holds it. Where the cam also reaches
//! round the follower's far side, that face is a second wall the other way ([`Cam::far`]), so
//! the follower lifted off cannot pass through it either.
//!
//! An **indexing** drive (a Geneva: a crank's pin turning a slotted star a step each turn) is two
//! cams on one follower, a wall each side of it (`side` +1 and −1), measured as the star is
//! pushed through one turn of the crank. The star never comes back: each whole turn of the crank
//! adds [`Cam::step`] to both walls. Between the walls the star stays where it is, as its bearing
//! holds it; where they close in (the pin in a slot, a locking disc) they hold it both ways.
//!
//! A **track cam** is driven by travel, not a turn: a part that stays put beside a track (a ramp
//! on a tower) and a follower on a vehicle that keeps to the track (a bucket on a hinge). Its
//! surface is measured along the vehicle's path ([`Travel`]): at each place along it, the lowest
//! place the follower can be as the vehicle passes. The row is the same one-sided row, with how
//! far the vehicle has gone along its path in place of the cam's angle, so the ramp tips the
//! bucket as the cart drives by, the cart pushing it, and gravity or a spring brings it back.
//!
//! A **chain cam** is driven by a chain: a link (or a fitting on one) goes round with the chain
//! and shoves a follower that slides or turns beside it. The link is something in the follower's
//! way with a face each side ([`ChainRide`]): two cams, measured along one loop of the chain,
//! the follower kept out past the one it is on the side of. Nothing brings it back: it stays
//! where the link left it until a link (this one coming round, or another chain's) meets it
//! again, from either side. A follower the link arrives across goes the way the link travels.

use crate::solve::{Row, add};
use crate::{BodyId, Mechanism};
use glam::DVec3;
use kb_connect::PathLine;
use std::f64::consts::TAU;

/// Coordinates that together make one part's turn, each with its sign ([`Mechanism::coaxial`]).
type Chain = Vec<(usize, f64)>;

/// A follower this near its cam's surface (rad or LDU) rests on it.
const ON_SURFACE: f64 = 1e-4;
/// A chain cam's follower is across the link when it is further inside both faces than this
/// share of the link's thickness there.
const ACROSS: f64 = 0.1;

/// A cam and its follower.
#[derive(Debug, Clone, PartialEq)]
pub struct Cam {
    /// The turning body and the one it pushes (both on the same carrier).
    pub cam: BodyId,
    pub follower: BodyId,
    /// The lowest place the follower can be (its coordinate from where it is built: rad, or LDU
    /// along a slide), at evenly spaced angles of the cam over a turn from where it is built,
    /// turning the way its axis points. NaN where nothing of the cam is under it.
    pub profile: Vec<f64>,
    /// The way the cam pushes the follower's coordinate (+1 or −1): it may be anywhere on that
    /// side of the surface.
    pub side: f64,
    /// The graph parts that touch (a cam part and a follower part), to name the pair.
    pub parts: (u32, u32),
    /// How far the follower moves on for each whole turn of the cam (an indexing drive's step;
    /// 0 for a cam whose follower comes back).
    pub step: f64,
    /// The cam's face on the follower's far side: the follower lifted off the surface it rests
    /// on meets it there instead of passing through (a yoke round the lobe, an arm swung over).
    /// Listed with the cam that pushes; `side` is the other way.
    pub far: bool,
    /// A track cam: `cam` stays put and the follower rides on a vehicle; the profile is along the
    /// vehicle's path, not round a turn.
    pub travel: Option<Travel>,
    /// A chain cam: `cam` is a link of a chain (or rides on one); the profile is along one loop
    /// of the chain, not round a turn.
    pub chain: Option<ChainRide>,
}

/// What drives a chain cam: how far a chain has gone round its path.
#[derive(Debug, Clone, PartialEq)]
pub struct ChainRide {
    /// The chain (index into [`Mechanism::chains`]) and the length of its path (LDU): the
    /// profile's samples are evenly spaced over it, from where the chain is built.
    pub drive: usize,
    pub length: f64,
    /// The link's other face, sampled as the profile is: the follower is kept out past the
    /// profile (along `side`) only while it is on that side of the link.
    pub other: Vec<f64>,
}

/// What drives a track cam: how far a vehicle has gone along its path.
#[derive(Debug, Clone, PartialEq)]
pub struct Travel {
    /// The vehicle's frame, and the point on it (rest coordinates) followed along the line.
    pub body: BodyId,
    pub point: DVec3,
    /// The line the vehicle keeps to, and its length (LDU): the profile's samples are evenly
    /// spaced along it from its first point.
    pub line: PathLine,
    pub length: f64,
}

impl Cam {
    /// The surface at cam angle `theta` and its slope there; `None` where nothing is under the
    /// follower.
    /// For a track cam, `theta` is how far along its path the vehicle is (LDU), and the slope is
    /// per LDU.
    pub fn at(&self, theta: f64) -> Option<(f64, f64)> {
        self.read(&self.profile, theta)
    }

    /// [`Cam::at`] for `profile` (the cam's own, or a chain cam's other face).
    fn read(&self, profile: &[f64], theta: f64) -> Option<(f64, f64)> {
        let n = profile.len();
        if n == 0 {
            return None;
        }
        let dt = self.period() / n as f64;
        let t = theta / dt;
        let i = t.floor() as i64;
        let f = t - t.floor();
        // An open path has nothing past its ends.
        let wraps = self.travel.as_ref().is_none_or(|t| t.line.closed);
        // Sample `k` of any turn: an indexing drive's surface is on by its step each turn.
        let sample = |k: i64| {
            if !wraps && !(0..n as i64).contains(&k) {
                return f64::NAN;
            }
            profile[k.rem_euclid(n as i64) as usize] + k.div_euclid(n as i64) as f64 * self.step
        };
        let (a, b) = (sample(i), sample(i + 1));
        if a.is_nan() || b.is_nan() {
            return None;
        }
        let value = a * (1.0 - f) + b * f;
        // The slope from the neighbouring samples, eased between them (no jumps in speed); one
        // sided at the edge of a gap.
        let slope_at = |k: i64| {
            let (p, x, q) = (sample(k - 1), sample(k), sample(k + 1));
            match (p.is_nan(), q.is_nan()) {
                (false, false) => (q - p) / (2.0 * dt),
                (true, false) => (q - x) / dt,
                (false, true) => (x - p) / dt,
                (true, true) => 0.0,
            }
        };
        let slope = slope_at(i) * (1.0 - f) + slope_at(i + 1) * f;
        Some((value, slope))
    }

    /// What the profile's samples span: a turn (rad), or a track or chain cam's path (LDU).
    pub fn period(&self) -> f64 {
        if let Some(c) = &self.chain {
            return c.length;
        }
        self.travel.as_ref().map_or(TAU, |t| t.length)
    }

    /// How far the surface reaches over the turn (its lowest and highest place, along `side`).
    pub fn reach(&self) -> Option<(f64, f64)> {
        let v: Vec<f64> = self.profile.iter().filter(|x| !x.is_nan()).map(|x| x * self.side).collect();
        (!v.is_empty()).then(|| (v.iter().copied().fold(f64::INFINITY, f64::min), v.iter().copied().fold(f64::NEG_INFINITY, f64::max)))
    }
}

impl Mechanism {
    /// Adds cams (after [`Mechanism::build`]; the islands are rebuilt).
    pub fn set_cams(&mut self, cams: Vec<Cam>) {
        self.cams = cams;
        self.rebuild_islands();
    }

    /// How `top` and the body of graph part `part` below it turn about `top`'s joint: every
    /// coordinate on the way from that body up to `top` whose joint is on the same line (a pin
    /// spinning in its hole with an arm turning on it), with its sign. Together they are the
    /// part's turn; one alone would leave the other free. Just `top`'s own for a slide.
    fn coaxial(&self, top: BodyId, part: u32) -> Vec<(usize, f64)> {
        let t = &self.bodies[top as usize];
        let Some(k) = t.coord else { return Vec::new() };
        let Some(axis) = t.axis else { return vec![(k, 1.0)] };
        let mut out = vec![(k, 1.0)];
        let mut b = self.bodies.iter().position(|b| b.parts.contains(&part)).map(|b| b as BodyId);
        while let Some(x) = b.filter(|&x| x != top) {
            let body = &self.bodies[x as usize];
            if let (Some(kx), Some(ax)) = (body.coord, body.axis)
                && ax.same_as(&axis, 0.5)
            {
                out.push((kx, ax.dir.dot(axis.dir).signum()));
            }
            b = body.parent;
        }
        if b.is_none() {
            return vec![(k, 1.0)];
        }
        out
    }

    /// The cam's and the follower's turn coordinates, each with its sign ([`Mechanism::coaxial`]).
    /// A track cam has none of its own: its vehicle's travel drives it ([`Mechanism::travel_now`]).
    fn cam_chains(&self, ci: usize) -> Option<(Chain, Chain)> {
        let c = &self.cams[ci];
        let fol = self.coaxial(c.follower, c.parts.1);
        if c.travel.is_some() || c.chain.is_some() {
            return (!fol.is_empty()).then_some((Vec::new(), fol));
        }
        let cam = self.coaxial(c.cam, c.parts.0);
        (!cam.is_empty() && !fol.is_empty()).then_some((cam, fol))
    }

    /// Whether coordinate `k` turns a track cam's follower that rests on its ramp now: the
    /// vehicle's travel sets where it is.
    pub(crate) fn rides_a_track_cam(&self, k: usize) -> bool {
        (0..self.cams.len())
            .filter(|&ci| self.cams[ci].travel.is_some() && self.cam_gap(ci).is_some_and(|g| g <= ON_SURFACE))
            .any(|ci| self.cam_chains(ci).is_some_and(|(_, fol)| fol.iter().any(|&(f, _)| f == k)))
    }

    /// Track cam `ci`'s vehicle now: how far along its path it is (LDU), the way the path runs
    /// there, and where the point followed is (model space).
    pub fn travel_now(&self, ci: usize) -> Option<(f64, DVec3, DVec3)> {
        let t = self.cams[ci].travel.as_ref()?;
        let p = self.poses[t.body as usize].transform_point3(t.point);
        let near = t.line.nearest(p)?;
        Some((near.along, near.tangent, p))
    }

    /// What drives cam `ci` now: its turn (rad), or a track cam's travel (LDU).
    fn cam_driver_value(&self, ci: usize, cam: &[(usize, f64)]) -> Option<f64> {
        if let Some(c) = &self.cams[ci].chain {
            return self.chain_s(c.drive);
        }
        match self.cams[ci].travel {
            Some(_) => self.travel_now(ci).map(|(s, ..)| s),
            None => Some(self.chain_value(cam)),
        }
    }

    /// How fast cam `ci`'s driver goes per unit of each coordinate: its coaxial coordinates, or
    /// for a track cam the vehicle's speed along its path from each coordinate that moves it.
    fn cam_driver_coefs(&self, ci: usize, cam: &[(usize, f64)]) -> Vec<(usize, f64)> {
        if let Some(c) = &self.cams[ci].chain {
            // (A chain whose wheel's turn is unwrapped has no coordinate to push back on.)
            return self.chains.get(c.drive).and_then(|d| d.coef()).into_iter().collect();
        }
        let Some(t) = self.cams[ci].travel.as_ref() else { return cam.to_vec() };
        let Some((_, tangent, p)) = self.travel_now(ci) else { return Vec::new() };
        let mut out = Vec::new();
        for (k, j) in self.point_jacobian(t.body, p) {
            add(&mut out, k, tangent.dot(j));
        }
        out
    }

    /// The sum of `chain`'s coordinates (rad or LDU).
    fn chain_value(&self, chain: &[(usize, f64)]) -> f64 {
        chain.iter().map(|&(k, s)| s * self.q[k]).sum()
    }

    /// Cam `ci`'s surface under the follower now and its slope there (`None`: nothing under it).
    pub fn cam_at(&self, ci: usize) -> Option<(f64, f64)> {
        let (cam, _) = self.cam_chains(ci)?;
        self.cams[ci].at(self.cam_driver_value(ci, &cam)?)
    }

    /// How far cam `ci`'s follower is above its surface, along the way it pushes (negative: cut
    /// into it; `None`: nothing under it).
    pub fn cam_gap(&self, ci: usize) -> Option<f64> {
        let (cam, fol) = self.cam_chains(ci)?;
        let c = &self.cams[ci];
        let s = self.cam_driver_value(ci, &cam)?;
        let (value, slope) = c.at(s)?;
        let at = self.chain_value(&fol);
        let gap = c.side * (at - value);
        // A chain cam's link has a face each side: this one holds only a follower on its side.
        if let Some(ride) = c.chain.as_ref().filter(|_| gap < -ON_SURFACE)
            && let Some((other, other_slope)) = c.read(&ride.other, s)
        {
            let other_gap = -c.side * (at - other);
            // Just inside one face (a step's worth, as the link tips round a wheel): still on
            // that face's side.
            let skin = -ACROSS * (value - other).abs();
            if other_gap >= -ON_SURFACE || (gap < skin && other_gap >= skin) {
                return None;
            }
            if gap < skin {
                // Across the link: out the way the link travels, the nearer way when it stands
                // still.
                let speed: f64 = self.cam_driver_coefs(ci, &cam).iter().map(|&(k, per)| per * self.qd[k]).sum();
                let way = 0.5 * (slope + other_slope) * speed;
                let mine = if way.abs() > 1e-9 { way.signum() == c.side } else { gap > other_gap || (gap == other_gap && c.side > 0.0) };
                if !mine {
                    return None;
                }
            }
        }
        Some(gap)
    }

    /// Cam `ci`'s row: `q̇_f − f′(θ)·q̇_c`, over each side's coaxial coordinates; with `position`,
    /// its right side is how far the follower is below the surface (it moves out by that), else 0.
    pub(crate) fn cam_row(&self, ci: usize, position: bool) -> Option<Row> {
        let (cam, fol) = self.cam_chains(ci)?;
        let (value, slope) = self.cam_at(ci)?;
        let mut coefs = Vec::new();
        for &(k, s) in &fol {
            add(&mut coefs, k, s);
        }
        for (k, s) in self.cam_driver_coefs(ci, &cam) {
            add(&mut coefs, k, -slope * s);
        }
        coefs.retain(|(_, v): &(usize, f64)| v.abs() > 1e-12);
        let rhs = if position { value - self.chain_value(&fol) } else { 0.0 };
        Some(Row { coefs, rhs })
    }

    /// Per follower of island `ii` and side it is pushed from, the cam whose surface is highest
    /// under it now (an indexing drive's two walls each hold their own side).
    fn holding_cams(&self, ii: usize) -> Vec<usize> {
        let mut best: Vec<(BodyId, bool, usize, f64)> = Vec::new();
        for &ci in &self.islands[ii].cams {
            let Some(gap) = self.cam_gap(ci) else { continue };
            let (f, up) = (self.cams[ci].follower, self.cams[ci].side > 0.0);
            match best.iter_mut().find(|(b, u, ..)| *b == f && *u == up) {
                Some(e) if gap < e.3 - 1e-12 => *e = (f, up, ci, gap),
                Some(_) => {}
                None => best.push((f, up, ci, gap)),
            }
        }
        best.into_iter().map(|(.., ci, _)| ci).collect()
    }

    /// The position rows of island `ii`'s cams whose followers cut into them: each moves out onto
    /// its surface.
    pub(crate) fn cam_rows(&self, ii: usize, position: bool) -> Vec<Row> {
        self.holding_cams(ii)
            .into_iter()
            .filter(|&ci| self.cam_gap(ci).is_some_and(|g| g < -ON_SURFACE))
            .filter_map(|ci| self.cam_row(ci, position))
            .collect()
    }

    /// The velocity rows of island `ii`'s cams whose followers rest on them, and which way each
    /// pushes: held when the solved motion would take the follower into its surface.
    pub(crate) fn resting_cams(&self, ii: usize) -> Vec<(Row, f64)> {
        self.holding_cams(ii)
            .into_iter()
            .filter(|&ci| self.cam_gap(ci).is_some_and(|g| g <= ON_SURFACE))
            .filter_map(|ci| Some((self.cam_row(ci, false)?, self.cams[ci].side)))
            .collect()
    }

    /// Every cam's row, for grouping coordinates into islands (all of them: which one holds a
    /// follower changes as it turns). Each names both sides' coordinates.
    pub(crate) fn all_cam_rows(&self) -> Vec<Option<Row>> {
        (0..self.cams.len())
            .map(|ci| {
                let (cam, fol) = self.cam_chains(ci)?;
                let coefs =
                    fol.iter().map(|&(k, s)| (k, s)).chain(self.cam_driver_coefs(ci, &cam).into_iter().map(|(k, _)| (k, 0.0))).collect();
                Some(Row { coefs, rhs: 0.0 })
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_surface_is_read_smoothly_round_the_turn_with_gaps_where_nothing_is_under() {
        // A lobe: up 1 over a quarter turn, back down over the next, then the hub at 0 for a
        // quarter, and nothing under the follower for the last.
        let n = 360;
        let profile: Vec<f64> = (0..n)
            .map(|i| {
                let a = i as f64 / n as f64;
                if a < 0.25 {
                    a * 4.0
                } else if a < 0.5 {
                    (0.5 - a) * 4.0
                } else if a < 0.75 {
                    0.0
                } else {
                    f64::NAN
                }
            })
            .collect();
        let cam = Cam { cam: 1, follower: 2, profile, side: 1.0, parts: (0, 0), step: 0.0, far: false, travel: None, chain: None };
        let (v, s) = cam.at(TAU * 0.125).unwrap();
        assert!((v - 0.5).abs() < 1e-9, "{v}");
        assert!((s - 4.0 / TAU).abs() < 1e-6, "{s}");
        // Past a full turn it comes round again, and backwards too.
        assert!((cam.at(TAU * 1.125).unwrap().0 - 0.5).abs() < 1e-9);
        assert!((cam.at(-TAU * 0.875).unwrap().0 - 0.5).abs() < 1e-9);
        assert!(cam.at(TAU * 0.6).unwrap().0.abs() < 1e-12);
        assert!(cam.at(TAU * 0.9).is_none(), "nothing under it");
        assert_eq!(cam.reach(), Some((0.0, 1.0)));
        // An indexing drive's surface is a step on each turn, and smooth across the turn's end.
        let index = Cam { step: 2.0, profile: (0..n).map(|i| i as f64 / n as f64 * 2.0).collect(), ..cam };
        assert!((index.at(TAU * 1.25).unwrap().0 - 2.5).abs() < 1e-9);
        assert!((index.at(-TAU * 0.75).unwrap().0 + 1.5).abs() < 1e-9);
        let (v, s) = index.at(TAU - 1e-9).unwrap();
        assert!((v - 2.0).abs() < 1e-6 && (s - 2.0 / TAU).abs() < 1e-6, "{v} {s}");
    }
}
