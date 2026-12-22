//! How each body moves through an agent's run (`simulate`): its turn against the frame followed
//! every frame, so a rocker that swings back and forth shows its swing, not its net turn of
//! about nothing, and a rod with no fixed axis shows how far it travels.

use glam::DVec3;
use kb_mech::Mechanism;
use serde_json::{Value, json};

/// Each body's motion so far.
pub(crate) struct Motion {
    bodies: Vec<Track>,
}

#[derive(Clone)]
struct Track {
    /// The line it turns about on the frame (a crank on a loop too), else its own axis's
    /// direction only (a coupler: it turns about no fixed line).
    frame: Option<kb_connect::Line3>,
    dir: Option<DVec3>,
    /// Its turn about `dir` against its rest pose, followed through whole turns (radians), and
    /// that at the first reading.
    turn: f64,
    first: f64,
    lo: f64,
    hi: f64,
    /// The last reading: model time and turn, and the turn rate between the last two.
    last: Option<(f64, f64)>,
    rate: f64,
    /// Where its centre has been (model space).
    centre: DVec3,
    c_lo: DVec3,
    c_hi: DVec3,
}

impl Motion {
    /// At the run's start.
    pub(crate) fn new(mech: &Mechanism) -> Self {
        let bodies = (0..mech.bodies.len() as u32)
            .map(|b| {
                let body = &mech.bodies[b as usize];
                let frame = kb_sim::explain::frame_line(mech, b);
                let c = mech.poses.get(b as usize).map_or(body.center, |p| p.transform_point3(body.center));
                Track {
                    frame,
                    dir: frame.map(|l| l.dir).or(body.axis.map(|l| l.dir)).map(DVec3::normalize_or_zero),
                    turn: 0.0,
                    first: 0.0,
                    lo: 0.0,
                    hi: 0.0,
                    last: None,
                    rate: 0.0,
                    centre: body.center,
                    c_lo: c,
                    c_hi: c,
                }
            })
            .collect();
        let mut m = Self { bodies };
        m.sample(mech);
        m
    }

    /// Reads each body where it is now.
    pub(crate) fn sample(&mut self, mech: &Mechanism) {
        for (b, t) in self.bodies.iter_mut().enumerate() {
            let Some(pose) = mech.poses.get(b) else { continue };
            let c = pose.transform_point3(t.centre);
            t.c_lo = t.c_lo.min(c);
            t.c_hi = t.c_hi.max(c);
            let Some(n) = t.dir.filter(|d| d.length() > 0.5) else { continue };
            // Its turn about `n`: where a line across `n` has gone.
            let u = n.any_orthonormal_vector();
            let w = pose.matrix3 * u;
            let raw = n.dot(u.cross(w)).atan2(u.dot(w));
            let turn = match t.last {
                None => raw,
                Some((_, prev)) => {
                    let mut d = raw - prev.rem_euclid(std::f64::consts::TAU);
                    d = (d + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
                    prev + d
                }
            };
            if let Some((t0, prev)) = t.last
                && mech.t > t0 + 1e-9
            {
                t.rate = (turn - prev) / (mech.t - t0);
            }
            if t.last.is_none() {
                t.lo = turn;
                t.hi = turn;
                t.first = turn;
            }
            t.turn = turn;
            t.lo = t.lo.min(turn);
            t.hi = t.hi.max(turn);
            t.last = Some((mech.t, turn));
        }
    }

    /// What body `b` did: fields for its `moved` entry, and how much it moved (to sort by; 0:
    /// it did not).
    pub(crate) fn report(&self, b: usize) -> (Value, f64) {
        let Some(t) = self.bodies.get(b) else { return (json!({}), 0.0) };
        let r1 = |x: f64| (x * 10.0).round() / 10.0 + 0.0;
        let r3 = |x: f64| (x * 1000.0).round() / 1000.0 + 0.0;
        let start = t.first;
        let (net, swing) = ((t.turn - start).to_degrees(), (t.hi - t.lo).to_degrees());
        let mut v = json!({});
        let mut size = 0.0;
        if let Some(l) = t.frame
            && swing > 1.0
        {
            // Against the frame, about the line it turns on there.
            v["axis"] = json!({"at": [r1(l.point.x), r1(l.point.y), r1(l.point.z)], "dir": [r3(l.dir.x), r3(l.dir.y), r3(l.dir.z)]});
            v["turned_degrees"] = json!(r1(net));
            v["rpm_now"] = json!(r1(t.rate * 60.0 / std::f64::consts::TAU));
            size += swing / 10.0;
        }
        if swing > 1.0 && swing < 359.0 {
            // Back and forth: where it went, from where it started.
            v["swing_degrees"] = json!([r1((t.lo - start).to_degrees()), r1((t.hi - start).to_degrees())]);
            size = size.max(swing / 10.0);
        }
        let travel = t.c_hi - t.c_lo;
        if t.frame.is_none() && travel.length() > 0.5 {
            v["centre_travel"] =
                json!({"min": [r1(t.c_lo.x), r1(t.c_lo.y), r1(t.c_lo.z)], "max": [r1(t.c_hi.x), r1(t.c_hi.y), r1(t.c_hi.z)]});
            size = size.max(travel.length());
        }
        (v, size)
    }

    /// Whether body `b` turns about a line on the frame (its report gives `axis` against the frame).
    pub(crate) fn on_frame(&self, b: usize) -> bool {
        self.bodies.get(b).is_some_and(|t| t.frame.is_some())
    }
}
