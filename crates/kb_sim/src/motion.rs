//! Range of motion: every joint coordinate's extent over the mechanism's cycle, drawn as
//! see-through fans (turning joints) and bands (slides) next to the parts that move.

use crate::conn_view::ConnView;
use glam::{DAffine3, DQuat, DVec3, Vec3};
use kb_mech::Mechanism;
use std::f64::consts::TAU;
use std::time::{Duration, Instant};

/// Driver turns a cycle runs at most before giving up on the mechanism repeating.
const MAX_TURNS: usize = 32;
/// Wall time to find the mechanism's cycle (Hockey Stick Lift: 15 turns, 9 s with collisions).
const BUDGET: Duration = Duration::from_secs(12);

/// How much of the cycle a run covered.
#[derive(Debug, Clone, Copy, Default)]
pub struct Cover {
    /// Driver turns run.
    pub turns: usize,
    /// The mechanism was back at rest after the last turn: the whole cycle was seen.
    pub cycle: bool,
}

/// Drives `mech` from its rest pose in `steps` steps per turn of its first driver, calling
/// `each` after every step, until the whole mechanism is back at rest: a geared-down cycle takes
/// several driver turns. Stops after `MAX_TURNS`, or when another turn would overrun `BUDGET`,
/// always running at least one turn.
pub fn run_cycle(mech: &mut Mechanism, steps: usize, mut each: impl FnMut(&Mechanism)) -> Cover {
    mech.reset();
    let Some(d) = mech.drivers.first().copied() else { return Cover::default() };
    let dt = TAU / steps as f64 / d.speed.abs().max(1e-9);
    let start = Instant::now();
    let mut cover = Cover::default();
    while cover.turns < MAX_TURNS {
        for _ in 0..steps {
            mech.step(dt);
            each(mech);
        }
        cover.turns += 1;
        cover.cycle = back_at_rest(mech);
        let per_turn = start.elapsed() / cover.turns as u32;
        if cover.cycle || start.elapsed() + per_turn > BUDGET {
            break;
        }
    }
    cover
}

/// Every joint coordinate is back where it started: turns by whole revolutions, slides at 0.
/// Within about a degree and a tenth of an LDU: linkage loops drift a little per cycle.
fn back_at_rest(mech: &Mechanism) -> bool {
    const ANGLE: f64 = 0.02;
    const SLIDE: f64 = 0.1;
    let angle_off = |q: f64| q.rem_euclid(TAU).min(TAU - q.rem_euclid(TAU));
    mech.bodies.iter().all(|b| {
        let turned = b.coord.is_none_or(|k| if b.slide.is_some() { mech.q[k].abs() < SLIDE } else { angle_off(mech.q[k]) < ANGLE });
        turned && b.slide_coord.is_none_or(|k| mech.q[k].abs() < SLIDE)
    })
}

/// Lowest and highest value of every joint coordinate over the cycle (radians or LDU, from rest).
#[derive(Debug, Clone, Default)]
pub struct Ranges {
    pub lo: Vec<f64>,
    pub hi: Vec<f64>,
    pub cover: Cover,
}

impl Ranges {
    pub fn measure(mut mech: Mechanism, steps: usize) -> Self {
        let n = mech.q.len();
        let (mut lo, mut hi) = (vec![0.0; n], vec![0.0; n]);
        let cover = run_cycle(&mut mech, steps, |m| {
            for (k, &q) in m.q.iter().enumerate() {
                lo[k] = f64::min(lo[k], q);
                hi[k] = f64::max(hi[k], q);
            }
        });
        Self { lo, hi, cover }
    }
}

/// Smallest swing worth drawing (radians, LDU).
const MIN_ANGLE: f64 = 3.0 * std::f64::consts::PI / 180.0;
const MIN_SLIDE: f64 = 1.0;
/// Fan and band colours (packed sRGB RGBA, alpha for the fill).
const TURN_FILL: [u8; 4] = [255, 170, 40, 60];
const TURN_EDGE: [u8; 4] = [255, 190, 70, 255];
const SLIDE_FILL: [u8; 4] = [60, 200, 255, 60];
const SLIDE_EDGE: [u8; 4] = [90, 215, 255, 255];
/// How far a label sits outside its fan or band (LDU).
const LABEL_GAP: f64 = 8.0;

type Tri = [(Vec3, u32); 3];
type Line = (Vec3, Vec3, u32);

/// A range written next to its fan or band (model space, in the overlay's colour).
#[derive(Debug, Clone)]
pub struct Label {
    pub at: Vec3,
    pub text: String,
    pub colour: [u8; 4],
}

/// See-through triangles, their outlines and the written ranges.
#[derive(Debug, Clone, Default)]
pub struct Overlay {
    pub tris: Vec<Tri>,
    pub lines: Vec<Line>,
    pub labels: Vec<Label>,
}

/// Fans for every body that swings back and forth and bands for slides, placed with the
/// mechanism's current poses (so they ride along on moving parents). Joints that turn all the way
/// round (shafts, gears, cranks) are left out. Each carries its range as a label: degrees
/// swung, or the stroke in LDU and studs.
pub fn overlay(mech: &Mechanism, conn: &ConnView, r: &Ranges) -> Overlay {
    let (mut tris, mut lines, mut labels) = (Vec::new(), Vec::new(), Vec::new());
    let pack = |c: [u8; 4]| u32::from_le_bytes(c);
    for b in &mech.bodies {
        let (Some(parent), Some(k)) = (b.parent, b.coord) else { continue };
        let (lo, hi) = (r.lo[k], r.hi[k]);
        // Rest-pose corners of the body's parts: how far the body reaches.
        let corners: Vec<DVec3> = b
            .parts
            .iter()
            .flat_map(|&p| {
                let part = &conn.parts[p as usize];
                let (a, z) = part.bounds.unwrap_or((DVec3::ZERO, DVec3::ZERO));
                (0..8).map(move |i| {
                    let c = DVec3::new([a.x, z.x][i & 1], [a.y, z.y][(i >> 1) & 1], [a.z, z.z][(i >> 2) & 1]);
                    part.xform.transform_point3(c)
                })
            })
            .collect();
        if corners.is_empty() {
            continue;
        }
        let along = b.slide_coord.map_or(0.0, |s| mech.q[s]);
        match (b.axis, b.slide) {
            (Some(axis), _) if hi - lo >= MIN_ANGLE => {
                let to_world = mech.poses[parent as usize] * DAffine3::from_translation(axis.dir * along);
                let w = |p: DVec3| to_world.transform_point3(p).as_vec3();
                // The fan lies in the plane through the body's centre, out to its farthest corner.
                let centre = axis.point + axis.dir * (b.center - axis.point).dot(axis.dir);
                let radial = |p: DVec3| (p - axis.point).reject_from(axis.dir);
                let Some(tip) = corners.iter().map(|&p| radial(p)).max_by(|x, y| x.length().total_cmp(&y.length())) else { continue };
                if tip.length() < 1.0 {
                    continue;
                }
                let at = |q: f64| centre + DQuat::from_axis_angle(axis.dir, q) * tip;
                if hi - lo >= TAU - MIN_ANGLE {
                    continue;
                }
                let n = (((hi - lo) / 0.05).ceil() as usize).max(2);
                let arc: Vec<DVec3> = (0..=n).map(|i| at(lo + (hi - lo) * i as f64 / n as f64)).collect();
                for s in arc.windows(2) {
                    tris.push([(w(centre), pack(TURN_FILL)), (w(s[0]), pack(TURN_FILL)), (w(s[1]), pack(TURN_FILL))]);
                    lines.push((w(s[0]), w(s[1]), pack(TURN_EDGE)));
                }
                for end in [arc[0], arc[n]] {
                    lines.push((w(centre), w(end), pack(TURN_EDGE)));
                }
                // The rest position, half length.
                lines.push((w(centre), w(centre + tip * 0.5), pack(TURN_EDGE)));
                let mid = at((lo + hi) * 0.5) - centre;
                let text = format!("{:.0}°", (hi - lo).to_degrees());
                labels.push(Label { at: w(centre + mid * (1.0 + LABEL_GAP / mid.length())), text, colour: TURN_EDGE });
            }
            (None, Some(dir)) if hi - lo >= MIN_SLIDE => {
                let to_world = mech.poses[parent as usize];
                let w = |p: DVec3| to_world.transform_point3(p).as_vec3();
                let dir = dir.normalize();
                let (u, v) = dir.any_orthonormal_pair();
                let half = 6.0;
                let (a, z) = (b.center + dir * lo, b.center + dir * hi);
                // Two crossed see-through strips, so the band reads from any side.
                for side in [u, v] {
                    let q = [a - side * half, z - side * half, z + side * half, a + side * half];
                    tris.push([(w(q[0]), pack(SLIDE_FILL)), (w(q[1]), pack(SLIDE_FILL)), (w(q[2]), pack(SLIDE_FILL))]);
                    tris.push([(w(q[0]), pack(SLIDE_FILL)), (w(q[2]), pack(SLIDE_FILL)), (w(q[3]), pack(SLIDE_FILL))]);
                }
                lines.push((w(a), w(z), pack(SLIDE_EDGE)));
                for end in [a, z] {
                    lines.push((w(end - u * half), w(end + u * half), pack(SLIDE_EDGE)));
                }
                let stroke = hi - lo;
                let text = format!("{stroke:.0} LDU ({:.1} studs)", stroke / 20.0);
                labels.push(Label { at: w((a + z) * 0.5 + u * (half + LABEL_GAP)), text, colour: SLIDE_EDGE });
            }
            _ => {}
        }
    }
    Overlay { tris, lines, labels }
}
