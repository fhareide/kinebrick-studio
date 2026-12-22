//! A ball run for agents (`drop_balls`): the run [`crate::ball_run`] plays, on no clock and with
//! nothing drawn, following every ball. The answer says where each ball went (arrived at the exit,
//! fell out, came to rest, still rolling), near which part, and how fast balls reach the exit, so
//! an agent can check a GBC module's rules by itself. Nothing in the model changes.

use crate::ball_run::{Prepared, RunInput};
use crate::balls;
use crate::handles::Handles;
use crate::model::Model;
use crate::timeline::Timeline;
use glam::{DAffine3, DVec3};
use kb_physics::{BallSetup, BallWorld, DT, Feeder, SetupOrigin, Source, Zone};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::collections::HashMap;
use std::time::{Duration, Instant};

/// The longest run (model seconds).
pub const MAX_SECONDS: f64 = 120.0;
/// The most balls one run drops.
pub const MAX_BALLS: usize = 300;
/// The longest a run may take to compute, unless asked for longer.
const WALL_LIMIT: Duration = Duration::from_secs(120);
/// The longest a run may be allowed to compute.
pub const WALL_MAX: Duration = Duration::from_secs(600);
/// Balls listed one by one; the rest are only counted.
const LISTED: usize = 60;
/// A ball this slow (m/s) is at rest.
const REST_SPEED: f64 = 0.01;
/// At rest this long (s) outside the input, a ball is stuck (as the Balls panel counts jams).
const STUCK_AFTER: f64 = 5.0;

/// An axis-aligned box by its middle and size (LDU).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct BoxArg {
    pub at: [f64; 3],
    pub size: [f64; 3],
}

/// What an agent asks of a ball run.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct BallCheck {
    /// Model seconds to run.
    pub seconds: f64,
    /// Where balls are dropped (LDU). Left out: the model's saved input, else the input bin found.
    pub at: Option<[f64; 3]>,
    /// Balls in all. Left out: one at a point, a steady feed into a bin.
    pub balls: Option<usize>,
    /// Balls a second.
    pub rate: Option<f64>,
    /// Balls dropped at once, each time (default 1).
    #[serde(default)]
    pub batch: Option<usize>,
    /// Seconds between drops (default 1): `batch` balls every `every` seconds.
    #[serde(default)]
    pub every: Option<f64>,
    /// All of them at the start (a basket filled at once).
    #[serde(default)]
    pub at_once: bool,
    /// Balls are spread this far (LDU) either side of the drop point.
    pub spread: Option<f64>,
    /// The exit: balls that get here are counted and taken out.
    pub exit: Option<BoxArg>,
    /// The longest the run may take to compute (s, real time), [`WALL_LIMIT`] when left out, at
    /// most [`WALL_MAX`]: chains, treads and many balls compute slowly.
    #[serde(default)]
    pub compute_seconds: Option<f64>,
    /// Ball settings for this run only; those left out are the builder's.
    #[serde(default)]
    pub physics: Option<PhysicsPatch>,
}

/// Some ball settings ([`kb_physics::BallPhysics`]), the rest left as they are.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize, PartialEq)]
pub struct PhysicsPatch {
    pub sub_steps: Option<u32>,
    pub solver_iterations: Option<u32>,
    pub contact_margin_mm: Option<f64>,
    pub friction: Option<f64>,
    pub restitution: Option<f64>,
    pub damping: Option<f64>,
    pub max_speed: Option<f64>,
    /// Balls that reach the exit stay in it, piling up, instead of being taken out.
    pub keep_in_sink: Option<bool>,
    /// Balls that fall off stay on the floor under the model.
    pub keep_on_floor: Option<bool>,
    /// Kept balls at rest are frozen in place.
    pub freeze_at_rest: Option<bool>,
}

impl PhysicsPatch {
    /// `base` with these settings over it, kept within the ranges.
    pub fn over(&self, base: kb_physics::BallPhysics) -> kb_physics::BallPhysics {
        kb_physics::BallPhysics {
            sub_steps: self.sub_steps.unwrap_or(base.sub_steps),
            solver_iterations: self.solver_iterations.unwrap_or(base.solver_iterations),
            contact_margin_mm: self.contact_margin_mm.unwrap_or(base.contact_margin_mm),
            friction: self.friction.unwrap_or(base.friction),
            restitution: self.restitution.unwrap_or(base.restitution),
            damping: self.damping.unwrap_or(base.damping),
            max_speed: self.max_speed.unwrap_or(base.max_speed),
            keep_in_sink: self.keep_in_sink.unwrap_or(base.keep_in_sink),
            keep_on_floor: self.keep_on_floor.unwrap_or(base.keep_on_floor),
            freeze_at_rest: self.freeze_at_rest.unwrap_or(base.freeze_at_rest),
        }
        .clamped()
    }
}

impl BallCheck {
    /// How long the run may take to compute.
    pub fn wall_limit(&self) -> Duration {
        self.compute_seconds.map_or(WALL_LIMIT, |s| Duration::from_secs_f64(s.clamp(5.0, WALL_MAX.as_secs_f64())))
    }
}

/// A part's box, to say which part a ball is near.
#[derive(Debug, Clone)]
pub struct PartBox {
    pub handle: String,
    pub body: usize,
    /// Model space (at rest) to the part's own frame.
    to_local: DAffine3,
    lo: DVec3,
    hi: DVec3,
}

/// Every part with a mesh, by handle.
pub fn part_boxes(m: &Model) -> Vec<PartBox> {
    let h = Handles::new(m);
    let mut out = Vec::new();
    for (i, inst) in m.loaded.scene.instances.iter().enumerate() {
        let (Some(handle), Some(body)) = (h.get(i), m.body_of_instance(i)) else { continue };
        let key = m.loaded.instance_key.get(i).copied().unwrap_or(u32::MAX);
        let Some((lo, hi)) = m.key_bounds.get(key as usize).copied().flatten() else { continue };
        out.push(PartBox { handle: handle.to_string(), body: body as usize, to_local: inst.xform.inverse(), lo, hi });
    }
    out
}

/// The part nearest to `p` (model LDU) with the bodies posed as `poses`, and how far its box is.
fn nearest<'a>(parts: &'a [PartBox], inverse: &[DAffine3], p: [f64; 3]) -> Option<(&'a str, f64)> {
    let p = DVec3::from(p);
    let mut best: Option<(&str, f64)> = None;
    for part in parts {
        let Some(inv) = inverse.get(part.body) else { continue };
        let q = part.to_local.transform_point3(inv.transform_point3(p));
        let d = (part.lo - q).max(q - part.hi).max(DVec3::ZERO).length();
        if best.is_none_or(|(_, b)| d < b) {
            best = Some((&part.handle, d));
        }
    }
    best
}

fn r1(x: f64) -> f64 {
    (x * 10.0).round() / 10.0 + 0.0
}

fn r2(x: f64) -> f64 {
    (x * 100.0).round() / 100.0 + 0.0
}

fn p3(p: [f64; 3]) -> [f64; 3] {
    p.map(r1)
}

fn zone_json(z: &Zone) -> Value {
    json!({"min": p3(z.lo), "max": p3(z.hi)})
}

fn grown(z: &Zone, by: f64) -> Zone {
    Zone { lo: z.lo.map(|x| x - by), hi: z.hi.map(|x| x + by) }
}

/// The setup `q` asks for on a prepared model, and where it came from.
fn setup_for(prep: &Prepared, q: &BallCheck) -> Result<(BallSetup, &'static str), String> {
    let r = prep.input.radius;
    let (mut setup, from) = match q.at {
        Some(at) => {
            // The exit and the waiting zone as a click there would give them; the balls drop
            // exactly where asked.
            let mut s = kb_physics::setup_at(&prep.det.bins, at, &prep.std, prep.hi_x, prep.bottom, r);
            let in_bin = prep.det.bins.iter().any(|b| at[0] >= b.lo[0] && at[0] <= b.hi[0] && at[2] >= b.lo[1] && at[2] <= b.hi[1]);
            s.sources = vec![Source { at, spread: 0.0, rate: prep.std.balls_per_second, count: Some(1), batch: None }];
            if !in_bin {
                s.bins.clear();
            }
            (s, "the point given")
        }
        None => match (&prep.saved, &prep.det.setup) {
            (Some(s), _) => {
                (s.clone(), if s.origin == SetupOrigin::Model { "the model's own lines" } else { "the input saved for the model" })
            }
            (None, Some(s)) => (s.clone(), "the input bin found by the GBC standard"),
            (None, None) => {
                return Err(format!(
                    "no input bin was found ({} bins in all) and none is saved for the model: say where to drop the balls with `at`",
                    prep.det.bins.len()
                ));
            }
        },
    };
    if let Some(e) = q.exit {
        if e.size.iter().any(|&s| s.is_nan() || s <= 0.0) {
            return Err("the exit's size must be more than 0 each way".into());
        }
        setup.sinks = vec![Zone::around(e.at, e.size)];
    }
    let src = setup.sources.first_mut().ok_or("the setup has no place to drop balls: give `at`")?;
    if let Some(n) = q.balls {
        if n == 0 || n > MAX_BALLS {
            return Err(format!("balls must be from 1 to {MAX_BALLS}"));
        }
        src.count = Some(n);
    }
    if let Some(rate) = q.rate {
        if rate.is_nan() || rate <= 0.0 || rate > 20.0 {
            return Err("rate must be more than 0 and at most 20 balls a second".into());
        }
        src.rate = rate;
    }
    if q.batch.is_some() || q.every.is_some() {
        use crate::ball_run::Feed;
        if q.rate.is_some() && q.every.is_some() {
            return Err("give rate (balls a second) or every (seconds between drops), not both".into());
        }
        if q.at_once {
            return Err("at_once drops all the balls at the start: leave out batch and every".into());
        }
        let balls = q.batch.unwrap_or(1);
        if !Feed::BALLS.contains(&balls) {
            return Err(format!("batch must be from {} to {}", Feed::BALLS.start(), Feed::BALLS.end()));
        }
        let every = match q.every {
            Some(e) if !Feed::EVERY.contains(&e) => {
                return Err(format!("every must be from {} to {} seconds", Feed::EVERY.start(), Feed::EVERY.end()));
            }
            Some(e) => e,
            // A batch alone keeps the rate: 30 at 1 a second is 30 every 30 s.
            None => balls as f64 / src.rate,
        };
        Feed { balls, every }.apply(src);
    }
    if let Some(s) = q.spread {
        if !(0.0..=400.0).contains(&s) {
            return Err("spread must be from 0 to 400 LDU".into());
        }
        src.spread = s;
    }
    if q.at_once {
        let n = src.count.unwrap_or(prep.std.batch_max);
        src.count = Some(n);
        src.batch = Some(n);
        // At a point, a layer wide enough that the pile is about as high as it is wide.
        if q.spread.is_none() && src.spread < r {
            let side = (n as f64).cbrt().ceil();
            src.spread = (side - 1.0) * (2.0 * r + 2.0) * 0.5;
        }
    }
    // A feed with no end stops at the most one run may drop.
    let most = (src.rate * q.seconds).ceil() as usize + 1;
    if src.count.is_none() && most > MAX_BALLS {
        return Err(format!("{} balls a second for {} s is more than {MAX_BALLS} balls: lower the rate or the time", src.rate, q.seconds));
    }
    setup.sources.truncate(1);
    Ok((setup, from))
}

/// What became of one ball.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Fate {
    /// Still in the model.
    In,
    Arrived {
        t: f64,
        exit: usize,
    },
    FellOut {
        t: f64,
        at: [f64; 3],
    },
}

#[derive(Debug, Clone)]
struct Tracked {
    dropped: f64,
    from: [f64; 3],
    last: [f64; 3],
    /// Seconds at rest, now.
    still: f64,
    fate: Fate,
}

/// Runs `q` on `input` (the window's mechanism, its bodies' triangles) and reports. `timeline`
/// drives the mechanism from its rest pose, as a run in the window does.
pub fn run(input: RunInput, timeline: Option<Timeline>, parts: &[PartBox], q: &BallCheck) -> Result<Value, String> {
    if !(0.5..=MAX_SECONDS).contains(&q.seconds) {
        return Err(format!("seconds must be from 0.5 to {MAX_SECONDS}"));
    }
    let prep = Prepared::start(input).recv().map_err(|_| "the run could not be prepared".to_string())??;
    let (setup, from) = setup_for(&prep, q)?;
    let bins_found: Vec<Value> = prep
        .det
        .bins
        .iter()
        .map(|b| {
            let c = b.center();
            json!({
                "middle": [r1(c[0]), r1(c[1])],
                "opening": [r1(b.hi[0] - b.lo[0]), r1(b.hi[1] - b.lo[1])],
                "floor_y": r1(b.floor_y),
                "rim_y": r1(b.rim_y),
            })
        })
        .collect();
    let RunInput { mut mech, meshes, radius, mass_g, mut real, physics, .. } = prep.input;
    let physics = q.physics.as_ref().map_or(physics, |p| p.over(physics));
    if timeline.is_some() {
        mech.reset();
    }
    let mut world = BallWorld::with_physics(&meshes, mech.ground as usize, radius, mass_g, physics);
    world.add_table(prep.bottom);
    let mut feeder = Feeder::new(setup.clone(), false);
    let mut loads: Vec<kb_physics::BodyLoad> = Vec::new();
    let mut balls: Vec<Tracked> = Vec::new();
    let mut index: HashMap<_, usize> = HashMap::new();
    let exits: Vec<Zone> = setup.sinks.iter().map(|z| grown(z, radius)).collect();
    let started = Instant::now();
    let steps = (q.seconds / DT).round() as usize;
    let mut stopped_early = false;
    for k in 0..steps {
        if k % 240 == 0 && started.elapsed() > q.wall_limit() {
            stopped_early = true;
            break;
        }
        if let Some(tl) = &timeline {
            let t = mech.t;
            tl.apply(&mut mech, real.as_mut(), t);
        }
        mech.ext_forces = balls::forces(&loads);
        match &mut real {
            Some(m) => m.step(&mut mech, &loads, DT),
            None => mech.step(DT),
        }
        let report = world.step(&balls::poses(&mech));
        let escaped_before = feeder.meters.escaped.len();
        feeder.after_step(&mut world, &report);
        loads = report.loads;
        let now = world.time;
        // Where the balls that fell out this step went (the meters').
        let mut fell = feeder.meters.escaped[escaped_before..].to_vec();
        // Who is still here, and where.
        let mut here = vec![false; balls.len()];
        for (b, p) in world.balls.iter().zip(world.ball_positions()) {
            let i = *index.entry(b.handle).or_insert_with(|| {
                balls.push(Tracked { dropped: now, from: p, last: p, still: 0.0, fate: Fate::In });
                here.push(false);
                balls.len() - 1
            });
            here[i] = true;
            let t = &mut balls[i];
            t.last = p;
            // Kept where it ended up (`keep_in_sink`, `keep_on_floor`): it stays in the world.
            if t.fate == Fate::In {
                if feeder.is_delivered(b.handle) {
                    t.fate = Fate::Arrived { t: now, exit: exits.iter().position(|z| z.contains(p)).unwrap_or(0) };
                } else if feeder.is_on_floor(b.handle) {
                    let d2 = |q: &[f64; 3]| (0..3).map(|k| (q[k] - p[k]).powi(2)).sum::<f64>();
                    let nearest = (0..fell.len()).min_by(|&a, &c| d2(&fell[a].1).total_cmp(&d2(&fell[c].1)));
                    let at = nearest.map_or(p, |n| fell.swap_remove(n).1);
                    t.fate = Fate::FellOut { t: now, at };
                }
            }
            t.still = if world.ball_speed(b) < REST_SPEED { t.still + DT } else { 0.0 };
        }
        // A ball that left arrived if it was at an exit, else it fell out: where the meters say.
        for (i, t) in balls.iter_mut().enumerate() {
            if here[i] || t.fate != Fate::In {
                continue;
            }
            t.fate = match exits.iter().position(|z| z.contains(t.last)) {
                Some(exit) => Fate::Arrived { t: now, exit },
                None => {
                    let d2 = |p: &[f64; 3]| (0..3).map(|k| (p[k] - t.last[k]).powi(2)).sum::<f64>();
                    let nearest = (0..fell.len()).min_by(|&a, &b| d2(&fell[a].1).total_cmp(&d2(&fell[b].1)));
                    let at = nearest.map_or(t.last, |n| fell.swap_remove(n).1);
                    Fate::FellOut { t: now, at }
                }
            };
        }
    }
    let ran = world.time;
    let inverse: Vec<DAffine3> = mech.poses.iter().map(DAffine3::inverse).collect();
    let near = |p: [f64; 3]| nearest(parts, &inverse, p).filter(|(_, d)| *d < 3.0 * radius).map(|(h, _)| h.to_string());
    let on_table = |p: [f64; 3]| p[1] >= prep.bottom - radius - 4.0;
    let waiting: Vec<Zone> = setup.bins.iter().map(|z| grown(z, radius)).collect();

    let (mut arrived, mut fell_out, mut resting, mut stuck, mut rolling, mut in_input) = (0, 0, 0, 0, 0, 0);
    let mut rows = Vec::new();
    for (i, b) in balls.iter().enumerate() {
        let mut row = json!({"ball": i + 1, "dropped_at_s": r2(b.dropped), "from": p3(b.from)});
        match b.fate {
            Fate::Arrived { t, exit } => {
                arrived += 1;
                row["fate"] = json!("arrived");
                row["at_s"] = json!(r2(t));
                row["took_s"] = json!(r2(t - b.dropped));
                if exits.len() > 1 {
                    row["exit"] = json!(exit);
                }
            }
            Fate::FellOut { t, at } => {
                fell_out += 1;
                row["fate"] = json!("fell_out");
                row["at_s"] = json!(r2(t));
                row["at"] = json!(p3(at));
                if on_table(at) {
                    row["onto"] = json!("the table");
                }
                if let Some(h) = near(b.last) {
                    row["near"] = json!(h);
                }
            }
            Fate::In => {
                let fate = if waiting.iter().any(|z| z.contains(b.last)) {
                    in_input += 1;
                    "in_the_input"
                } else if b.still >= STUCK_AFTER {
                    stuck += 1;
                    "stuck"
                } else if b.still > 0.25 {
                    resting += 1;
                    "resting"
                } else {
                    rolling += 1;
                    "moving"
                };
                row["fate"] = json!(fate);
                row["at"] = json!(p3(b.last));
                if b.still > 0.25 {
                    row["still_for_s"] = json!(r1(b.still));
                }
                if let Some(h) = near(b.last) {
                    row["near"] = json!(h);
                }
            }
        }
        rows.push(row);
    }
    // The exit's rate: between the first and the last arrival, and over the whole run.
    let mut times: Vec<f64> = balls
        .iter()
        .filter_map(|b| match b.fate {
            Fate::Arrived { t, .. } => Some(t),
            _ => None,
        })
        .collect();
    times.sort_by(f64::total_cmp);
    let mut exit = json!({"arrived": arrived, "balls_per_second_over_the_run": r2(arrived as f64 / ran.max(DT))});
    if let (Some(first), Some(last)) = (times.first(), times.last()) {
        exit["first_at_s"] = json!(r2(*first));
        exit["last_at_s"] = json!(r2(*last));
        if times.len() > 1 && last > first {
            exit["balls_per_second"] = json!(r2((times.len() - 1) as f64 / (last - first)));
            exit["longest_gap_s"] = json!(r2(times.windows(2).map(|w| w[1] - w[0]).fold(0.0, f64::max)));
        }
    }
    let src = &setup.sources[0];
    let mut v = json!({
        "ran_seconds": r2(ran),
        "dropped": balls.len(),
        "not_dropped_yet": feeder.owed(),
        "input": {
            "from": from,
            "at": p3(src.at),
            "spread": r1(src.spread),
            "balls_per_second": r2(src.rate),
            "batch": src.batch.unwrap_or(1),
            "every_s": r2(crate::ball_run::Feed::of(src).every),
            "balls": src.count,
            "at_once": q.at_once,
        },
        "exits": setup.sinks.iter().map(zone_json).collect::<Vec<_>>(),
        "waiting_zones": setup.bins.iter().map(zone_json).collect::<Vec<_>>(),
        "bins_found": bins_found,
        "ball_radius": r1(radius),
        "summary": {
            "arrived": arrived,
            "fell_out": fell_out,
            "stuck": stuck,
            "resting": resting,
            "moving": rolling,
            "in_the_input": in_input,
        },
        "exit": exit,
        "after": "nothing in the model changed",
    });
    let changed = physics.changed();
    if !changed.is_empty() {
        v["ball_settings"] = json!(changed);
    }
    if rows.len() > LISTED {
        // Those that went wrong first, then the rest in order.
        let bad = |r: &Value| matches!(r["fate"].as_str(), Some("fell_out" | "stuck"));
        let mut keep: Vec<Value> = rows.iter().filter(|r| bad(r)).take(LISTED).cloned().collect();
        let room = LISTED - keep.len();
        keep.extend(rows.iter().filter(|r| !bad(r)).take(room).cloned());
        keep.sort_by_key(|r| r["ball"].as_u64());
        v["balls_note"] =
            json!(format!("{} of {} balls listed: those that fell out or stuck, then the first of the rest", keep.len(), rows.len()));
        rows = keep;
    }
    v["balls"] = json!(rows);
    if stopped_early {
        let took = started.elapsed().as_secs_f64();
        v["note"] = json!(format!(
            "the run took too long to compute and was stopped at {ran:.1} s of {} s, after {took:.0} s of computing ({:.2} model seconds a second):              give compute_seconds (up to {}), fewer balls (balls: 1 tries the mechanism with one) or a shorter run",
            q.seconds,
            ran / took.max(1e-9),
            WALL_MAX.as_secs()
        ));
    }
    Ok(v)
}

#[cfg(test)]
mod tests {
    use super::*;
    use kb_physics::BodyMesh;

    /// A square tray (its floor at y = 0, walls 40 LDU high) on a foot, as the frame's triangles.
    fn tray() -> BodyMesh {
        let mut m = BodyMesh::default();
        let mut quad = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| {
            let base = m.vertices.len() as u32;
            m.vertices.extend([a, b, c, d]);
            m.indices.extend([[base, base + 1, base + 2], [base, base + 2, base + 3]]);
        };
        let (s, h) = (100.0, -40.0);
        quad([-s, 0.0, -s], [s, 0.0, -s], [s, 0.0, s], [-s, 0.0, s]);
        quad([-s, 0.0, -s], [s, 0.0, -s], [s, h, -s], [-s, h, -s]);
        quad([-s, 0.0, s], [s, 0.0, s], [s, h, s], [-s, h, s]);
        quad([-s, 0.0, -s], [-s, 0.0, s], [-s, h, s], [-s, h, -s]);
        quad([s, 0.0, -s], [s, 0.0, s], [s, h, s], [s, h, -s]);
        // A foot under it: the table is 60 LDU below the floor.
        quad([-10.0, 60.0, -10.0], [10.0, 60.0, -10.0], [10.0, 60.0, 10.0], [-10.0, 60.0, 10.0]);
        m
    }

    fn input() -> RunInput {
        let graph = kb_connect::build(&[]);
        let mech = kb_mech::Mechanism::build(&graph, &[], None);
        let mut meshes = vec![BodyMesh::default(); mech.bodies.len().max(1)];
        meshes[mech.ground as usize] = tray();
        RunInput {
            mech,
            meshes,
            radius: 17.74,
            mass_g: 1.5,
            model_setup: None,
            path: "tray.ldr".into(),
            real: None,
            level: false,
            physics: Default::default(),
            model_key: 0,
        }
    }

    /// Ball settings for one run show in the answer; the defaults say nothing.
    #[test]
    fn a_run_takes_ball_settings_of_its_own() {
        let q = BallCheck { seconds: 1.0, at: Some([0.0, -80.0, 0.0]), ..Default::default() };
        let v = run(input(), None, &[], &q).unwrap();
        assert!(v.get("ball_settings").is_none(), "{v}");
        let physics = Some(PhysicsPatch { sub_steps: Some(2), friction: Some(9.0), ..Default::default() });
        let v = run(input(), None, &[], &BallCheck { physics, ..q }).unwrap();
        assert_eq!(v["ball_settings"], json!(["sub_steps 2", "friction 1.5"]), "kept within the range: {v}");
        assert_eq!(v["balls"][0]["fate"], "resting", "{v}");
    }

    /// A ball dropped in the tray comes to rest there; one dropped beside it falls onto the table;
    /// one dropped over an exit box arrives.
    #[test]
    fn balls_rest_fall_out_and_arrive() {
        let q = BallCheck { seconds: 4.0, at: Some([0.0, -80.0, 0.0]), ..Default::default() };
        let v = run(input(), None, &[], &q).unwrap();
        assert_eq!(v["dropped"], 1, "{v}");
        assert_eq!(v["balls"][0]["fate"], "resting", "{v}");
        let y = v["balls"][0]["at"][1].as_f64().unwrap();
        assert!((y + 17.74).abs() < 2.0, "on the floor: {v}");

        let q = BallCheck { seconds: 4.0, at: Some([-300.0, -80.0, 0.0]), ..Default::default() };
        let v = run(input(), None, &[], &q).unwrap();
        assert_eq!(v["summary"]["fell_out"], 1, "{v}");
        assert_eq!(v["balls"][0]["onto"], "the table", "{v}");

        let exit = BoxArg { at: [0.0, -30.0, 0.0], size: [150.0, 60.0, 150.0] };
        let q = BallCheck {
            seconds: 6.0,
            at: Some([0.0, -120.0, 0.0]),
            balls: Some(4),
            rate: Some(2.0),
            exit: Some(exit),
            ..Default::default()
        };
        let v = run(input(), None, &[], &q).unwrap();
        assert_eq!(v["summary"]["arrived"], 4, "{v}");
        let rate = v["exit"]["balls_per_second"].as_f64().unwrap();
        assert!((rate - 2.0).abs() < 0.2, "{v}");
    }

    /// A basket filled at once: every ball is dropped at the start and stays in the tray.
    #[test]
    fn a_basket_is_filled_at_once() {
        let q = BallCheck { seconds: 5.0, at: Some([0.0, -60.0, 0.0]), balls: Some(12), at_once: true, ..Default::default() };
        let v = run(input(), None, &[], &q).unwrap();
        assert_eq!(v["dropped"], 12, "{v}");
        assert_eq!(v["summary"]["fell_out"], 0, "{v}");
        assert!(v["balls"].as_array().unwrap().iter().all(|b| b["dropped_at_s"].as_f64().unwrap() < 0.1), "{v}");
    }

    #[test]
    fn bad_requests_are_refused() {
        let q = BallCheck { seconds: 500.0, at: Some([0.0; 3]), ..Default::default() };
        assert!(run(input(), None, &[], &q).unwrap_err().contains("seconds"));
        let q = BallCheck { seconds: 5.0, at: Some([0.0; 3]), balls: Some(0), ..Default::default() };
        assert!(run(input(), None, &[], &q).unwrap_err().contains("balls"));
    }
}
