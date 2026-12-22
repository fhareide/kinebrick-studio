//! A hose, tube or cable as a thin elastic rod (plan `swept-curves.md`, "Elastic rod"): the shape
//! a real one takes, bending as little as it can for its length, each end held straight in its
//! port, hanging a little under its own weight ([`Rod::sag`]), through its guide points held in
//! parts ([`Rod::pin_near`]).
//!
//! The rod is a chain of points [`SEGMENT`] apart. Each step:
//!
//! 1. **Bend less:** an implicit smoothing step towards less bending, the squared second
//!    differences of the chain (the discrete elastica, as in Bergou et al. 2008, *Discrete
//!    Elastic Rods*, for a rod that does not twist): `(I + λ KᵀK) x = p`, a pentadiagonal solve.
//!    The ends' straight runs are held where the ports put them.
//! 2. **Keep its length:** each segment back to its length, all at once (fast projection,
//!    Goldenthal et al. 2007): a few Newton steps on the chain's constraints, a tridiagonal solve
//!    each, with a little compliance so a rod pulled straight past its length gives instead of
//!    failing (as in XPBD).
//! 3. **Keep out of parts:** each free point pushed out of what it runs into.
//!
//! Its weight is a constant pull in the smoothing step (`(I + λ KᵀK) x = p + g`). A floor
//! ([`Rod::floor`]) holds every free point above it after each step, so a heavy wire comes to rest
//! lying on it.
//!
//! In Simulate and Drive mode a part keeps the shape it was laid in ([`Rod::carry`]): the smoothing
//! step bends it away from that shape as little as it can, carried along with the parts its ends
//! and guide points sit in, so it only moves where a move pushes or pulls it. *Relax* in Build
//! settles it towards least bending under its weight instead, onto what is under it.

use glam::DVec3;

/// Points along the rod are about this far apart (LDU).
pub const SEGMENT: f64 = 2.0;
/// How strongly a step smooths the bending (λ): larger settles the rod's overall shape in fewer
/// steps, but a step this large and the length put back after it settle a little short of the
/// least bending (400 left a hook 23° per segment where the least is under 19°).
const STIFF: f64 = 40.0;
/// Settling from scratch, the first half of its steps are this much bigger (λ × `ROUGH`).
const ROUGH: f64 = 30.0;
/// How stiffly a pin holds the curve through its point, in the smoothing step (against `STIFF`).
const PIN: f64 = 1e4;
/// How much stiffer a rod with an easing ([`Rod::sag_ease`]) is where its ends' runs end.
const END_STIFF: f64 = 30.0;
/// Pushed out of parts every this many steps (the queries cost most).
const COLLIDE_EVERY: usize = 4;
/// Newton steps holding the length, each step.
const LENGTH_STEPS: usize = 3;
/// Compliance of the length constraint: a rod pulled taut stretches a little instead of failing.
const COMPLIANCE: f64 = 1e-4;

/// An end of the rod: where the part's very end is and the way its straight run goes out.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EndRun {
    pub at: DVec3,
    pub dir: DVec3,
}

#[derive(Debug, Clone)]
pub struct Rod {
    pts: Vec<DVec3>,
    /// The segments' length.
    h: f64,
    /// Each end's straight run (LDU).
    run: f64,
    ends: [EndRun; 2],
    /// Only points at least this far from both ends are pushed out of parts (LDU): nearer, the
    /// tube sits in the part its end is on.
    pub touch_from: f64,
    /// Its weight: how far a step pulls each free point (LDU, down; zero: weightless).
    pub sag: DVec3,
    /// Its weight comes in over this far past each end's straight run (LDU, eased): a heavy
    /// wire leaves its plug the way the plug points and curves down, instead of folding where
    /// the run ends. Zero: all at once. Over the same stretch it is stiffer, [`END_STIFF`] times
    /// at the run's end easing to its own, as a wire is where it goes into its plug: it rounds
    /// away from the plug instead of bending most right where the run ends.
    pub sag_ease: f64,
    /// A floor no free point goes below: `p · n <= d` (`n` the way down, unit).
    pub floor: Option<(DVec3, f64)>,
    /// Points it passes through (guide points), sliding through them like a clip.
    pins: Vec<DVec3>,
    /// λ of the smoothing step now (see [`STIFF`]).
    stiff: f64,
    /// The shape it keeps ([`Rod::carry`]): it bends away from it as little as it can, instead of
    /// towards straight. `None`: towards straight.
    rest: Option<Vec<DVec3>>,
}

impl Rod {
    /// A rod `length` long, its points spread evenly along `start` (any sampled path from end to
    /// end), its ends' runs `run` long.
    pub fn new(start: &[DVec3], length: f64, run: f64, ends: [EndRun; 2]) -> Rod {
        let n = (length / SEGMENT).ceil().max(2.0) as usize;
        let mut rod = Rod {
            pts: resample(start, n),
            h: length / n as f64,
            run,
            ends,
            touch_from: run,
            sag: DVec3::ZERO,
            sag_ease: 0.0,
            floor: None,
            pins: Vec::new(),
            stiff: STIFF,
            rest: None,
        };
        rod.pin();
        rod
    }

    pub fn points(&self) -> &[DVec3] {
        &self.pts
    }

    /// Its length made `length` (a tube pulled further than it reaches is drawn stretched).
    pub fn set_length(&mut self, length: f64) {
        self.h = length / (self.pts.len() - 1) as f64;
    }

    /// Its length now (it stretches a little when pulled taut).
    pub fn length(&self) -> f64 {
        self.pts.windows(2).map(|w| w[0].distance(w[1])).sum()
    }

    /// It passes through `at` (a guide point), free to slide through it like a clip, so neither
    /// side is pulled taut by how much of it is on that side.
    pub fn pin_near(&mut self, at: DVec3) {
        self.pins.push(at);
        self.through_pins();
    }

    /// Its pins (guide points held in parts) are where `pins` are now, instead.
    pub fn set_pins(&mut self, pins: Vec<DVec3>) {
        self.pins = pins;
    }

    /// The shape it keeps is `rest` now (any sampled path from end to end, spread over its
    /// points): Simulate's saved shape carried along with the parts it sits on. Its points move
    /// as much as the shape it keeps moved since the last one; the first time, they are put on it.
    /// From then on a step bends it away from that shape as little as it can (its length kept,
    /// out of parts), not towards straight: a cable keeps the shape it was laid in.
    pub fn carry(&mut self, rest: &[DVec3]) {
        let new = resample(rest, self.pts.len() - 1);
        match &self.rest {
            Some(old) => {
                for ((p, a), b) in self.pts.iter_mut().zip(old).zip(&new) {
                    *p += *b - *a;
                }
            }
            None => {
                // Its segments as long as the shape's, so holding its length leaves it as it is.
                self.h = new.windows(2).map(|w| w[0].distance(w[1])).sum::<f64>() / (new.len() - 1) as f64;
                self.pts = new.clone();
            }
        }
        self.rest = Some(new);
    }

    /// Where on the curve pin `at` holds it: the segment (from sample `k`) and how far along
    /// it, its point nearest the pin (a segment with a free end).
    fn pinned_at(&self, at: DVec3) -> Option<(usize, f64)> {
        let free = |i: usize| self.held(i).is_none();
        let mut best: Option<(usize, f64, f64)> = None;
        for k in 0..self.pts.len() - 1 {
            if !free(k) && !free(k + 1) {
                continue;
            }
            let (a, b) = (self.pts[k], self.pts[k + 1]);
            let ab = b - a;
            let t = if ab.length_squared() > 0.0 { ((at - a).dot(ab) / ab.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
            let d = (a + ab * t).distance_squared(at);
            if best.is_none_or(|x| d < x.2) {
                best = Some((k, t, d));
            }
        }
        best.map(|(k, t, _)| (k, t))
    }

    /// The curve moved onto each pin, exactly: the point of it nearest the pin, between two
    /// samples, moved there by moving both samples (each by its share). The smoothing step holds
    /// it there already, nearly: this takes up the last of it.
    fn through_pins(&mut self) {
        for at in self.pins.clone() {
            let free = |i: usize| self.held(i).is_none();
            let Some((k, t)) = self.pinned_at(at) else { continue };
            // Only free samples move: their shares of the way to the pin.
            let (wa, wb) = (if free(k) { 1.0 - t } else { 0.0 }, if free(k + 1) { t } else { 0.0 });
            let norm = wa * (1.0 - t) + wb * t;
            if norm <= 1e-9 {
                continue;
            }
            let d = at - (self.pts[k] + (self.pts[k + 1] - self.pts[k]) * t);
            self.pts[k] += d * (wa / norm);
            self.pts[k + 1] += d * (wb / norm);
        }
    }

    /// Settles where it is: `steps` steps with its ends where they are and nothing in its way.
    /// Its overall shape comes first, in big steps (λ [`ROUGH`] times larger: fast, a little off),
    /// then small ones settle it exactly.
    pub fn settle(&mut self, steps: usize) {
        self.stiff = STIFF * ROUGH;
        self.follow(self.ends, steps / 2, &mut |p| p);
        self.stiff = STIFF;
        self.follow(self.ends, steps - steps / 2, &mut |p| p);
    }

    /// Point `i` held on an end's straight run: where.
    fn held(&self, i: usize) -> Option<DVec3> {
        let n = self.pts.len() - 1;
        let (s, t) = (i as f64 * self.h, (n - i) as f64 * self.h);
        let [a, b] = self.ends;
        if s <= self.run + 1e-9 {
            Some(a.at + a.dir * s)
        } else if t <= self.run + 1e-9 {
            Some(b.at + b.dir * t)
        } else {
            None
        }
    }

    fn pin(&mut self) {
        for i in 0..self.pts.len() {
            if let Some(p) = self.held(i) {
                self.pts[i] = p;
            }
        }
    }

    /// The ends moved to `ends`: the middle carried along with them (each point by both ends'
    /// moves, blended by how far along it is), then `steps` steps settle it, `collide` pushing
    /// each free point out of the parts.
    pub fn follow(&mut self, ends: [EndRun; 2], steps: usize, collide: &mut dyn FnMut(DVec3) -> DVec3) {
        let (ma, mb) = (ends[0].at - self.ends[0].at, ends[1].at - self.ends[1].at);
        let n = self.pts.len() - 1;
        for (i, p) in self.pts.iter_mut().enumerate() {
            let t = i as f64 / n as f64;
            *p += ma * (1.0 - t) + mb * t;
        }
        self.hold_to(ends, steps, collide);
    }

    /// The ends put at `ends` (the middle not carried along: [`Rod::carry`] did that), then
    /// `steps` steps settle it, `collide` pushing each free point out of the parts.
    pub fn hold_to(&mut self, ends: [EndRun; 2], steps: usize, collide: &mut dyn FnMut(DVec3) -> DVec3) {
        self.ends = ends;
        self.pin();
        for k in 0..steps {
            // Out of the parts first, so the step smooths what the push did: a point pushed far
            // takes the tube round with it, not a spike.
            if k % COLLIDE_EVERY == 0 {
                self.collide(collide);
            }
            self.bend_less();
            self.keep_length();
            self.through_pins();
            self.on_floor();
        }
    }

    /// Each free point below the floor put back on it.
    fn on_floor(&mut self) {
        let Some((n, d)) = self.floor else { return };
        for i in 0..self.pts.len() {
            let under = self.pts[i].dot(n) - d;
            if under > 0.0 && self.held(i).is_none() {
                self.pts[i] -= n * under;
            }
        }
    }

    /// Each free point pushed out of the parts, at most a segment at a time: one deep in a part
    /// (a part swept into it) comes out over a few steps, the tube following, instead of jumping
    /// to the part's far side.
    fn collide(&mut self, collide: &mut dyn FnMut(DVec3) -> DVec3) {
        let n = self.pts.len() - 1;
        for i in 0..=n {
            if (i.min(n - i) as f64) * self.h >= self.touch_from && self.held(i).is_none() {
                let d = collide(self.pts[i]) - self.pts[i];
                self.pts[i] += d.clamp_length_max(self.h);
            }
        }
    }

    /// The free points (between the ends' runs): first and last index.
    fn free(&self) -> Option<(usize, usize)> {
        let n = self.pts.len();
        let first = (0..n).find(|&i| self.held(i).is_none())?;
        let last = (0..n).rev().find(|&i| self.held(i).is_none())?;
        Some((first, last))
    }

    /// One implicit step towards less bending: `(I + λ KᵀK) x = p + g` over the free points, `K`
    /// the second differences along the whole chain, `g` its weight, the held points known. With
    /// a shape to keep `q`, less bending away from it: `(I + λ KᵀK) x = p + g + λ KᵀK q`.
    fn bend_less(&mut self) {
        let Some((f0, f1)) = self.free() else { return };
        let m = f1 - f0 + 1;
        let known: Vec<bool> = (0..self.pts.len()).map(|i| self.held(i).is_some()).collect();
        // The symmetric band: a (diagonal), b (one off), c (two off).
        let (mut a, mut b, mut c) = (vec![1.0; m], vec![0.0; m], vec![0.0; m]);
        let n = self.pts.len() - 1;
        let weight = |i: usize| {
            if self.sag_ease <= 0.0 {
                return 1.0;
            }
            // How far past the nearer end's straight run, eased in (smoothstep).
            let past = ((i.min(n - i) as f64) * self.h - self.run).max(0.0);
            let t = (past / self.sag_ease).min(1.0);
            t * t * (3.0 - 2.0 * t)
        };
        let mut rhs: Vec<DVec3> = (f0..=f1).map(|i| if known[i] { self.pts[i] } else { self.pts[i] + self.sag * weight(i) }).collect();
        // Each pin a stiff spring on the curve's point nearest it, `(1 − t) x_k + t x_k+1`, so the
        // smoothing rounds the curve through it instead of pulling it off.
        for at in &self.pins {
            let Some((pk, t)) = self.pinned_at(*at) else { continue };
            let w = [(pk, 1.0 - t), (pk + 1, t)];
            let mut target = *at;
            for &(i, wi) in &w {
                if known[i] {
                    target -= self.pts[i] * wi;
                }
            }
            for &(i, wi) in &w {
                if known[i] || i < f0 || i > f1 {
                    continue;
                }
                let row = i - f0;
                rhs[row] += target * (PIN * wi);
                a[row] += PIN * wi * wi;
            }
            if !known[pk] && !known[pk + 1] && pk >= f0 && pk < f1 {
                b[pk - f0] += PIN * w[0].1 * w[1].1;
            }
        }
        let k = [1.0, -2.0, 1.0];
        for r in 1..self.pts.len() - 1 {
            for (x, kx) in k.iter().enumerate() {
                let ix = r - 1 + x;
                if ix < f0 || ix > f1 || known[ix] {
                    continue;
                }
                let row = ix - f0;
                for (y, ky) in k.iter().enumerate() {
                    let iy = r - 1 + y;
                    let v = self.stiff * (1.0 + (END_STIFF - 1.0) * (1.0 - weight(r))) * kx * ky;
                    if let Some(q) = &self.rest {
                        rhs[row] += q[iy] * v;
                    }
                    if iy < f0 || iy > f1 || known[iy] {
                        rhs[row] -= self.pts[iy] * v;
                    } else if iy == ix {
                        a[row] += v;
                    } else if iy == ix + 1 {
                        b[row] += v;
                    } else if iy == ix + 2 {
                        c[row] += v;
                    }
                }
            }
        }
        let x = solve_penta(&a, &b, &c, &rhs);
        self.pts[f0..=f1].copy_from_slice(&x);
    }

    /// Each segment back to its length, together: Newton steps on `|pₖ₊₁ − pₖ| = h`, the held
    /// points not moving.
    fn keep_length(&mut self) {
        let n = self.pts.len();
        let w: Vec<f64> = (0..n).map(|i| if self.held(i).is_some() { 0.0 } else { 1.0 }).collect();
        // Only segments with a free point.
        let segs: Vec<usize> = (0..n - 1).filter(|&k| w[k] + w[k + 1] > 0.0).collect();
        if segs.is_empty() {
            return;
        }
        for _ in 0..LENGTH_STEPS {
            let d: Vec<DVec3> = segs.iter().map(|&k| (self.pts[k + 1] - self.pts[k]) / self.h).collect();
            // C = (|d|² h² − h²) / 2h: zero at length h, its gradient ±d.
            let cons: Vec<f64> = d.iter().map(|d| (d.length_squared() - 1.0) * self.h * 0.5).collect();
            if cons.iter().all(|c| c.abs() < 1e-6) {
                break;
            }
            // J W Jᵀ (tridiagonal, neighbouring segments share a point) plus compliance.
            let m = segs.len();
            let (mut diag, mut off) = (vec![0.0; m], vec![0.0; m]);
            for j in 0..m {
                let k = segs[j];
                diag[j] = (w[k] + w[k + 1]) * d[j].length_squared() + COMPLIANCE;
                if j + 1 < m && segs[j + 1] == k + 1 {
                    off[j] = -w[k + 1] * d[j].dot(d[j + 1]);
                }
            }
            let mu = solve_tri(&diag, &off, &cons);
            for j in 0..m {
                let k = segs[j];
                self.pts[k] += d[j] * (w[k] * mu[j]);
                self.pts[k + 1] -= d[j] * (w[k + 1] * mu[j]);
            }
        }
    }
}

/// `n + 1` points evenly along the polyline `pts` by length.
fn resample(pts: &[DVec3], n: usize) -> Vec<DVec3> {
    let (Some(&first), Some(&last)) = (pts.first(), pts.last()) else { return vec![DVec3::ZERO; n + 1] };
    let total: f64 = pts.windows(2).map(|w| w[0].distance(w[1])).sum();
    if total <= 1e-9 {
        return (0..=n).map(|i| first.lerp(last, i as f64 / n as f64)).collect();
    }
    let mut out = Vec::with_capacity(n + 1);
    let (mut k, mut acc) = (0, 0.0);
    for i in 0..=n {
        let s = total * i as f64 / n as f64;
        while k + 2 < pts.len() && acc + pts[k].distance(pts[k + 1]) < s {
            acc += pts[k].distance(pts[k + 1]);
            k += 1;
        }
        let span = pts[k].distance(pts[k + 1]);
        let f = if span > 0.0 { ((s - acc) / span).clamp(0.0, 1.0) } else { 0.0 };
        out.push(pts[k].lerp(pts[k + 1], f));
    }
    out
}

/// Solves the symmetric positive-definite pentadiagonal system with diagonal `a`, first
/// off-diagonal `b` (`A[i][i+1]`) and second `c` (`A[i][i+2]`), by `LDLᵀ`.
fn solve_penta(a: &[f64], b: &[f64], c: &[f64], r: &[DVec3]) -> Vec<DVec3> {
    let m = a.len();
    let (mut d, mut e, mut f) = (vec![0.0; m], vec![0.0; m], vec![0.0; m]);
    for i in 0..m {
        let mut di = a[i];
        if i >= 1 {
            di -= e[i - 1] * e[i - 1] * d[i - 1];
        }
        if i >= 2 {
            di -= f[i - 2] * f[i - 2] * d[i - 2];
        }
        d[i] = di;
        let mut bi = b[i];
        if i >= 1 {
            bi -= f[i - 1] * e[i - 1] * d[i - 1];
        }
        e[i] = bi / di;
        f[i] = c[i] / di;
    }
    let mut z = vec![DVec3::ZERO; m];
    for i in 0..m {
        let mut v = r[i];
        if i >= 1 {
            v -= z[i - 1] * e[i - 1];
        }
        if i >= 2 {
            v -= z[i - 2] * f[i - 2];
        }
        z[i] = v;
    }
    let mut x = vec![DVec3::ZERO; m];
    for i in (0..m).rev() {
        let mut v = z[i] / d[i];
        if i + 1 < m {
            v -= x[i + 1] * e[i];
        }
        if i + 2 < m {
            v -= x[i + 2] * f[i];
        }
        x[i] = v;
    }
    x
}

/// Solves the symmetric tridiagonal system with diagonal `a` and off-diagonal `b` (`A[i][i+1]`).
fn solve_tri(a: &[f64], b: &[f64], r: &[f64]) -> Vec<f64> {
    let m = a.len();
    let (mut d, mut z) = (vec![0.0; m], vec![0.0; m]);
    for i in 0..m {
        let (prev_e, prev_z) = if i > 0 { (b[i - 1] / d[i - 1], z[i - 1]) } else { (0.0, 0.0) };
        d[i] = a[i] - if i > 0 { prev_e * b[i - 1] } else { 0.0 };
        z[i] = r[i] - prev_e * prev_z;
    }
    let mut x = vec![0.0; m];
    for i in (0..m).rev() {
        x[i] = (z[i] - if i + 1 < m { b[i] * x[i + 1] } else { 0.0 }) / d[i];
    }
    x
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The sharpest turn between neighbouring segments (degrees).
    fn sharpest(pts: &[DVec3]) -> f64 {
        pts.windows(3).map(|w| (w[1] - w[0]).normalize().angle_between((w[2] - w[1]).normalize()).to_degrees()).fold(0.0, f64::max)
    }

    fn run(at: DVec3, dir: DVec3) -> EndRun {
        EndRun { at, dir }
    }

    /// Both ends point down (+Y) 60 apart, 150 of tube: a U.
    fn u_ends(gap: f64) -> [EndRun; 2] {
        [run(DVec3::ZERO, DVec3::Y), run(DVec3::new(gap, 0.0, 0.0), DVec3::Y)]
    }

    #[test]
    fn a_kinked_start_settles_round_at_its_length() {
        // Started as a box with sharp corners: straight down, across, up.
        let start = [DVec3::ZERO, DVec3::new(0.0, 45.0, 0.0), DVec3::new(60.0, 45.0, 0.0), DVec3::new(60.0, 0.0, 0.0)];
        let mut rod = Rod::new(&start, 150.0, 8.0, u_ends(60.0));
        assert!(sharpest(rod.points()) > 30.0, "the start has corners");
        rod.follow(u_ends(60.0), 60, &mut |p| p);
        assert!((rod.length() - 150.0).abs() < 0.5, "keeps its length: {}", rod.length());
        // About 75 segments round a U: each turns a few degrees.
        assert!(sharpest(rod.points()) < 8.0, "round: {}", sharpest(rod.points()));
        let n = rod.points().len();
        assert!(rod.points()[1].distance(DVec3::new(0.0, rod.h, 0.0)) < 1e-9, "the end run held");
        assert!(rod.points()[n - 1].distance(DVec3::new(60.0, 0.0, 0.0)) < 1e-9);
        // Symmetric, its bottom in the middle.
        let bottom = rod.points().iter().map(|p| p.y).fold(0.0, f64::max);
        assert!(bottom > 30.0 && bottom < 75.0, "{bottom}");
    }

    #[test]
    fn an_end_moving_carries_the_rod_smoothly() {
        let start = [DVec3::ZERO, DVec3::new(0.0, 45.0, 0.0), DVec3::new(60.0, 45.0, 0.0), DVec3::new(60.0, 0.0, 0.0)];
        let mut rod = Rod::new(&start, 150.0, 8.0, u_ends(60.0));
        rod.follow(u_ends(60.0), 60, &mut |p| p);
        // One end moves up and away, turning outwards half a radian, over a second, 20 steps a
        // frame (a port turned to face away from the other end makes the tube hook back).
        for f in 1..=60 {
            let t = f as f64 / 60.0;
            let dir = DVec3::new((0.5 * t).sin(), (0.5 * t).cos(), 0.0);
            let ends = [run(DVec3::ZERO, DVec3::Y), run(DVec3::new(60.0 + 30.0 * t, -20.0 * t, 0.0), dir)];
            let before = rod.points().to_vec();
            rod.follow(ends, 20, &mut |p| p);
            let most = before.iter().zip(rod.points()).map(|(a, b)| a.distance(*b)).fold(0.0, f64::max);
            assert!(most < 6.0, "frame {f}: a point jumped {most:.1}");
            // Settled, its tightest bend is 8.6° a segment (radius 13), by the raised end; 20
            // steps a frame lag a little behind.
            assert!(sharpest(rod.points()) < 12.0, "frame {f}: {}", sharpest(rod.points()));
            assert!((rod.length() - 150.0).abs() < 1.0, "frame {f}: {}", rod.length());
        }
    }

    #[test]
    fn a_rod_too_short_stretches_instead_of_failing() {
        let mut rod = Rod::new(
            &[DVec3::ZERO, DVec3::new(100.0, 0.0, 0.0)],
            100.0,
            8.0,
            [run(DVec3::ZERO, DVec3::X), run(DVec3::new(100.0, 0.0, 0.0), -DVec3::X)],
        );
        rod.follow([run(DVec3::ZERO, DVec3::X), run(DVec3::new(110.0, 0.0, 0.0), -DVec3::X)], 30, &mut |p| p);
        assert!(rod.points().iter().all(|p| p.is_finite()));
        assert!(rod.length() > 100.0 && rod.length() < 112.0, "{}", rod.length());
    }

    #[test]
    fn a_rod_bends_round_what_it_runs_into() {
        // A post (radius 10) at the U's bottom: the tube goes round it, still round.
        let start = [DVec3::ZERO, DVec3::new(0.0, 45.0, 0.0), DVec3::new(60.0, 45.0, 0.0), DVec3::new(60.0, 0.0, 0.0)];
        let mut rod = Rod::new(&start, 150.0, 8.0, u_ends(60.0));
        rod.follow(u_ends(60.0), 60, &mut |p| p);
        let bottom = rod.points().iter().map(|p| p.y).fold(0.0, f64::max);
        let post = DVec3::new(30.0, bottom - 5.0, 0.0);
        let mut collide = |p: DVec3| {
            let d = DVec3::new(p.x - post.x, p.y - post.y, 0.0);
            if d.length() < 12.0 { post + d.normalize_or(DVec3::Y) * 12.0 + DVec3::Z * p.z } else { p }
        };
        rod.follow(u_ends(60.0), 120, &mut collide);
        let inside = rod.points().iter().map(|p| DVec3::new(p.x - post.x, p.y - post.y, 0.0).length()).fold(f64::MAX, f64::min);
        assert!(inside > 11.0, "kept out: {inside}");
        assert!(sharpest(rod.points()) < 12.0, "still round: {}", sharpest(rod.points()));
    }

    /// Ends facing each other 100 apart, 120 of tube, started bowed up (−Y) through (50, −30),
    /// a little to the side (bowed straight up or down it is balanced: it can't roll over).
    fn bowed_up() -> Rod {
        let ends = [run(DVec3::ZERO, DVec3::X), run(DVec3::new(100.0, 0.0, 0.0), -DVec3::X)];
        let start = [DVec3::ZERO, DVec3::new(50.0, -30.0, 3.0), DVec3::new(100.0, 0.0, 0.0)];
        Rod::new(&start, 120.0, 8.0, ends)
    }

    fn middle(rod: &Rod) -> DVec3 {
        rod.points()[rod.points().len() / 2]
    }

    #[test]
    fn a_heavy_rod_hangs_lower_and_stays_round() {
        // Hanging down already (+Y), 140 of tube between ends 100 apart.
        let hanging = || {
            let ends = [run(DVec3::ZERO, DVec3::X), run(DVec3::new(100.0, 0.0, 0.0), -DVec3::X)];
            Rod::new(&[DVec3::ZERO, DVec3::new(50.0, 40.0, 1.0), DVec3::new(100.0, 0.0, 0.0)], 140.0, 8.0, ends)
        };
        let mut light = hanging();
        light.settle(300);
        let mut heavy = hanging();
        heavy.sag = DVec3::Y * 0.05;
        heavy.settle(300);
        // Its length mostly sets how deep it hangs; its weight takes it a little lower.
        assert!(middle(&heavy).y > middle(&light).y + 0.3, "it hangs lower: {} vs {}", middle(&heavy), middle(&light));
        assert!((heavy.length() - 140.0).abs() < 0.5, "at its length: {}", heavy.length());
        // Bent most where it leaves its ends' straight runs (the moment of its weight is greatest
        // at a clamped end), 13.7° a segment: no corner.
        assert!(sharpest(heavy.points()) < 16.0, "round: {}", sharpest(heavy.points()));
    }

    #[test]
    fn a_dropped_wire_lies_on_the_floor_at_its_length() {
        // 300 of wire between ends 100 apart, 20 above a floor at y = 20 (+Y down): heavy, it
        // falls until its middle lies along the floor, and is still its length.
        let ends = [run(DVec3::ZERO, DVec3::X), run(DVec3::new(100.0, 0.0, 0.0), -DVec3::X)];
        let mut rod = Rod::new(&[DVec3::ZERO, DVec3::new(50.0, -60.0, 1.0), DVec3::new(100.0, 0.0, 0.0)], 300.0, 8.0, ends);
        rod.sag = DVec3::Y * 0.5;
        rod.floor = Some((DVec3::Y, 20.0));
        rod.follow(ends, 600, &mut |p| p);
        let lowest = rod.points().iter().map(|p| p.y).fold(f64::MIN, f64::max);
        assert!(lowest <= 20.0 + 1e-6, "not through the floor: {lowest}");
        let lying = rod.points().iter().filter(|p| p.y > 19.0).count() as f64 * SEGMENT;
        assert!(lying > 60.0, "a stretch lies on the floor: {lying}");
        assert!((rod.length() - 300.0).abs() < 1.0, "at its length: {}", rod.length());
        // Its weight eased in past the runs: no fold where they end.
        let mut eased = Rod::new(&[DVec3::ZERO, DVec3::new(50.0, -60.0, 1.0), DVec3::new(100.0, 0.0, 0.0)], 300.0, 8.0, ends);
        eased.sag = DVec3::Y * 0.5;
        eased.sag_ease = 40.0;
        eased.floor = Some((DVec3::Y, 20.0));
        eased.follow(ends, 600, &mut |p| p);
        assert!(sharpest(eased.points()) < sharpest(rod.points()), "{} vs {}", sharpest(eased.points()), sharpest(rod.points()));
        // Where it leaves each end (the first 30 LDU past the runs) it turns gently.
        let p = eased.points();
        let turns: Vec<f64> = p.windows(3).map(|w| (w[1] - w[0]).angle_between(w[2] - w[1]).to_degrees()).collect();
        let k = (8.0 / SEGMENT) as usize;
        let near: Vec<f64> = turns[k - 2..k + 15].iter().chain(&turns[turns.len() - k - 15..turns.len() - k + 2]).copied().collect();
        assert!(near.iter().all(|&t| t < 8.0), "round where it leaves its ends: {near:?}");
    }

    #[test]
    fn a_pinned_point_holds_and_the_rod_rounds_through_it() {
        let mut rod = bowed_up();
        rod.sag = DVec3::Y * 0.01;
        let at = DVec3::new(50.0, -20.0, 2.0);
        rod.pin_near(at);
        rod.settle(300);
        let off = rod.points().windows(2).map(|w| {
            let ab = w[1] - w[0];
            let t = ((at - w[0]).dot(ab) / ab.length_squared()).clamp(0.0, 1.0);
            (w[0] + ab * t).distance(at)
        });
        assert!(off.fold(f64::MAX, f64::min) < 1e-6, "through its pin");
        // Bent most leaving its ends' runs and at the pin, where the pin pushes on it (15° a
        // segment; held at one sample, it kinked 25–51°).
        assert!(sharpest(rod.points()) < 16.0, "round through it: {}", sharpest(rod.points()));
        assert!((rod.length() - 120.0).abs() < 0.5, "{}", rod.length());
    }

    #[test]
    fn a_rod_keeping_its_shape_stays_put_and_follows_a_small_move() {
        // A bowed, uneven shape (not the least bending): kept, nothing moved, it stays exactly.
        let ends = [run(DVec3::ZERO, DVec3::X), run(DVec3::new(100.0, 0.0, 0.0), -DVec3::X)];
        let start = [DVec3::ZERO, DVec3::new(30.0, -40.0, 5.0), DVec3::new(70.0, -10.0, -5.0), DVec3::new(100.0, 0.0, 0.0)];
        let mut rod = Rod::new(&start, 140.0, 8.0, ends);
        rod.follow(ends, 100, &mut |p| p);
        let shape = rod.points().to_vec();
        let mut kept = Rod::new(&shape, rod.length(), 8.0, ends);
        kept.carry(&shape);
        let shape = kept.points().to_vec();
        kept.hold_to(ends, 60, &mut |p| p);
        let most = shape.iter().zip(kept.points()).map(|(a, b)| a.distance(*b)).fold(0.0, f64::max);
        assert!(most < 0.05, "it stays: {most}");
        // Both ends carried 10 along Z together: it moves with them, its shape kept.
        let shift = DVec3::new(0.0, 0.0, 10.0);
        let moved = [run(shift, DVec3::X), run(DVec3::new(100.0, 0.0, 10.0), -DVec3::X)];
        let carried: Vec<DVec3> = shape.iter().map(|p| *p + shift).collect();
        kept.carry(&carried);
        kept.hold_to(moved, 20, &mut |p| p);
        let most = carried.iter().zip(kept.points()).map(|(a, b)| a.distance(*b)).fold(0.0, f64::max);
        assert!(most < 0.05, "carried along: {most}");
        // Without a shape to keep, the same steps take it towards least bending, well off it.
        let mut free = Rod::new(&start, 140.0, 8.0, ends);
        free.follow(ends, 300, &mut |p| p);
        let off = shape.iter().zip(free.points()).map(|(a, b)| a.distance(*b)).fold(0.0, f64::max);
        assert!(off > 1.0, "{off}");
    }
}
