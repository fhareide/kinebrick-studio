//! Flexible parts and shock springs following the mechanism (plans `build-helpers.md` B2 and B5,
//! `flex-editing.md` §3.8). Both are one way: they hold nothing back.
//!
//! - A flexible axle (a `CURVE` helper that carries turning) follows the parts its ends and guide
//!   points sit in: when they move, its path is fitted again from where they are and its shape
//!   baked again, at the length its saved shape has.
//! - A hose, pneumatic tube or cable is an elastic rod ([`crate::rod`]) once a part it sits in
//!   (or one near it) moves: it keeps the shape it was saved in, carried along with the parts its
//!   ends and guide points sit in, and bends away from it only as far as a move pushes or pulls
//!   it ([`Rod::carry`]). It has no weight here, and nothing moved it keeps its saved shape
//!   exactly, in Simulate and in Drive mode alike: only *Relax* in Build ([`Relaxing`]) lets it
//!   settle under its weight. Its ends stay straight in their ports and its guide points in parts
//!   stay on them. It keeps out of the collision proxies of parts that have moved
//!   ([`kb_collide::World::push_out`]), so a swinging arm pushes it aside instead of passing
//!   through it (a part at rest never pushes it), and out of the floor. A tube
//!   that can't reach is drawn a little longer, round. It is a picture, not physics: it holds
//!   nothing back.
//! - A shock's cylinder and rod move as bodies of the mechanism, but its spring piece is joined to
//!   neither: it is posed from where the shock's pins are, stretched between them like the helper
//!   poses it in Build.
//!
//! This decides shapes and poses; a front end draws them.

use crate::model::Model;
use crate::rod::{EndRun, Rod};
use glam::{DAffine3, DVec3};
use kb_editor::curve::{Curve, CurveHelper, CurvePath, Guide, PieceMeshes, Size};
use kb_editor::shock::{Follows, Shock};
use kb_ldraw::Library;
use kb_mesh::{BakeSettings, Lod, MeshKey, PartMesh};

/// A curve in the model.
#[derive(Debug, Clone)]
pub struct LiveCurve {
    curve: CurveHelper,
    /// Each anchor's part instance ([`Curve::anchors`]).
    anchors: Vec<usize>,
    /// What sizes it: a cut part, the length of its saved shape.
    size: Size,
    /// The scene instance of its member (the file its shape is written to).
    pub member: usize,
    /// The member's instance transform (the file frame the shape is in).
    frame: DAffine3,
    /// The anchor poses its shape was last made for (`None`: the saved shape).
    shown: Option<Vec<DAffine3>>,
    /// It keeps out of the parts around it (hoses, tubes and cables, not flexible axles).
    avoids: bool,
    /// Its member's graph part (left out of what it keeps out of).
    member_part: Option<u32>,
    /// The bodies' poses it was last made for, while it keeps out of parts.
    bodies: Option<Vec<DAffine3>>,
    /// The handle scale of the shape last made: the next frame's length fit starts there, so
    /// the shape changes smoothly (plan `swept-curves.md`, phase 1).
    k: std::cell::Cell<Option<f64>>,
    /// A hose's, tube's or cable's rod while it is bent.
    rod: Option<Bent>,
    /// Its saved shape when not its layout (the shape Keep pose just saved).
    start: Option<Vec<DVec3>>,
}

/// A hose's, tube's or cable's rod while a move bends it, and the shape it keeps.
#[derive(Debug, Clone)]
struct Bent {
    rod: Rod,
    /// Its saved shape, in the member's frame, at rest.
    saved: CurvePath,
    /// Its ends' and guide points' poses at rest ([`Curve::poses`], the member's frame).
    rest_ends: Vec<DAffine3>,
    rest_guides: Vec<DAffine3>,
    /// What carries it, in order along the saved shape: its ends and its guide points in parts,
    /// each with how far along it is.
    knots: Vec<(f64, Knot)>,
    /// Where the floor stops it (`p · down <= d`, the member's frame): never above where its
    /// saved shape already lies.
    floor_below: f64,
}

/// What carries a bent part along: an end, or a guide point in a part.
#[derive(Debug, Clone, Copy)]
enum Knot {
    End(usize),
    Guide(usize),
}

/// Rod steps a frame (warm from the last frame's shape).
const ROD_STEPS: usize = 20;
/// Rod steps the first frame a move bends it (from its saved shape).
const ROD_FIRST_STEPS: usize = 40;
/// A tube that can't reach is drawn this much longer than the shortest round shape between its
/// ends, so it stays round.
const REACH_SPARE: f64 = 1.10;
/// A part whose rod is further than this off its saved shape anywhere (LDU) has been moved: Keep
/// pose saves it.
const KEPT_MOVED: f64 = 0.5;
/// Past its straight end run, this much more of each end is left where it is, easing into the
/// part it sits on (LDU; a tube's bulged end sits back over its nipple, not along the path).
const END_HELD: f64 = 6.0;
/// What a curve looks like now.
#[derive(Debug)]
pub enum Shape {
    /// The saved shape (its member's own mesh).
    Saved,
    /// Bent to where its anchors are.
    Bent(PartMesh),
}

impl LiveCurve {
    /// Its path for anchors at `local` (in the member's frame), with its handle scale. Never
    /// tighter than its family bends: a part too short to reach, or so nearly too short that its
    /// length would pull it taut with corners at its end runs, is drawn as the shortest round
    /// shape instead (the handles grown until every bend is round), a little stretched, so it
    /// stays on its ends while they move apart (it holds nothing back: a picture, not physics).
    fn lay(&self, local: &[DAffine3]) -> Option<(kb_editor::curve::CurvePath, f64)> {
        let (c, fam) = (&self.curve.curve, &self.curve.family);
        let fitted = c.layout_near(fam, local, self.size, self.k.get());
        if !matches!(self.size, Size::Length(_)) {
            return fitted.ok();
        }
        let round = || c.layout_near(fam, local, Size::Handle(0.0), None).ok();
        match fitted {
            Ok((p, k)) => match round() {
                Some((rp, rk)) if k < rk && rp.length > p.length => Some((rp, rk)),
                _ => Some((p, k)),
            },
            Err(_) => {
                let shortest = c.shortest(fam, local).ok()?;
                (matches!(self.size, Size::Length(l) if l < shortest)).then_some(())?;
                round()
            }
        }
    }

    /// It shows a shape other than the saved one.
    pub fn bent(&self) -> bool {
        self.shown.is_some()
    }

    /// Its member file's name, lower case (what a kept shape goes by).
    pub fn file(&self) -> String {
        self.curve.curve.file.to_ascii_lowercase()
    }

    /// Its rod's shape now (in the member's frame), while a move has taken it off its saved
    /// shape: what Keep pose saves. One that something moved near but that stayed as it was saved
    /// keeps its own points.
    pub fn kept(&self) -> Option<Vec<DVec3>> {
        let b = self.rod.as_ref()?;
        let pts = b.rod.points();
        pts.iter().any(|p| b.saved.distance_to(*p) > KEPT_MOVED).then(|| pts.to_vec())
    }

    /// Its saved shape is `pts` (the shape just kept) instead of its layout, while its ends are
    /// where it was kept.
    pub fn start_from(&mut self, pts: Vec<DVec3>) {
        self.start = Some(pts);
    }

    /// The shape for the mechanism's current pose, when it changed since the last call. A hose,
    /// tube or cable is an elastic rod ([`crate::rod`]) once something moves: it keeps its saved
    /// shape, carried along with the parts its ends and guide points sit in, bending away from it
    /// only as far as the move makes it, and keeps out of the parts around it once the model's
    /// collision world is built, and out of the floor at `floor` (model space, +Y down). Nothing
    /// moved: its saved shape.
    pub fn update(&mut self, model: &Model, lib: &Library, floor: Option<f64>) -> Option<Shape> {
        if !self.avoids {
            return self.update_at(|i| model.loaded.scene.instances[i].xform, |i| model.instance_world(i), lib);
        }
        let rest: Vec<DAffine3> = self.anchors.iter().map(|&i| model.loaded.scene.instances[i].xform).collect();
        let now: Vec<DAffine3> = self.anchors.iter().map(|&i| model.instance_world(i)).collect();
        let poses = model.mech.as_ref().map(|m| m.poses.clone());
        let still = now.iter().zip(&rest).all(|(n, r)| n.abs_diff_eq(*r, 1e-9))
            && poses.as_ref().is_none_or(|p| p.iter().all(|p| p.abs_diff_eq(DAffine3::IDENTITY, 1e-9)));
        if still {
            self.bodies = None;
            self.rod = None;
            return (self.shown.take().is_some()).then_some(Shape::Saved);
        }
        if self.shown.as_ref() == Some(&now) && self.bodies == poses {
            return None;
        }
        // Its ends never come off their ports: where the rod can't be made (or baked), it is laid
        // out between where its ends are now, as a flexible axle is, rather than left showing a
        // shape whose ends have moved on.
        let rod = self.rod_path(model, floor);
        let mesh = match rod.and_then(|p| bake_shape(lib, &self.curve.curve, &self.curve.family, self.curve.meshes.as_ref(), &p)) {
            Some(mesh) => mesh,
            None => {
                self.rod = None;
                self.bake(lib, &now, &rest)?
            }
        };
        self.shown = Some(now);
        self.bodies = poses;
        Some(Shape::Bent(mesh))
    }

    /// The rod carried on to where the anchors are now, keeping its saved shape, as a path in the
    /// member's frame.
    fn rod_path(&mut self, model: &Model, floor: Option<f64>) -> Option<CurvePath> {
        let (c, fam) = (&self.curve.curve, &self.curve.family);
        let inv = self.frame.inverse();
        let local_of = |x: Vec<DAffine3>| -> Vec<DAffine3> { x.into_iter().map(|p| inv * p).collect() };
        let runs = |local: &[DAffine3]| -> Option<[EndRun; 2]> {
            let [(a, da), (b, db)] = c.end_runs(fam, local).ok()?;
            Some([EndRun { at: a, dir: da }, EndRun { at: b, dir: db }])
        };
        let local = local_of(self.anchors.iter().map(|&i| model.instance_world(i)).collect());
        let ends = runs(&local)?;
        let held = fam.straight_end + END_HELD;
        let steps = if self.rod.is_some() { ROD_STEPS } else { ROD_FIRST_STEPS };
        let frame = self.frame;
        let down = (frame.matrix3.transpose() * DVec3::Y).normalize_or(DVec3::Y);
        if self.rod.is_none() {
            let rest = local_of(self.anchors.iter().map(|&i| model.loaded.scene.instances[i].xform).collect());
            let r0 = runs(&rest)?;
            // What Build shows: its layout, or the shape just kept while its ends are where it was
            // kept.
            let mut saved = c.layout(fam, &rest).ok()?;
            if let Some(p) =
                self.start.clone().filter(|p| p.len() >= 2 && p[0].distance(r0[0].at) < 1.0 && p[p.len() - 1].distance(r0[1].at) < 1.0)
            {
                saved = saved.with_points(p);
            }
            let (rest_ends, rest_guides) = c.poses(&rest).ok()?;
            let mut knots = vec![(0.0, Knot::End(0))];
            for (i, (g, x)) in c.guides.iter().zip(&rest_guides).enumerate() {
                if let Guide::Point { on: Some(_), at, .. } = g {
                    knots.push((saved.nearest(x.transform_point3(*at)), Knot::Guide(i)));
                }
            }
            knots.push((saved.length, Knot::End(1)));
            knots.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut rod = Rod::new(saved.points(), saved.length, fam.straight_end, r0);
            // Not pushed out where its ends sit in their parts.
            rod.touch_from = held;
            rod.carry(saved.points());
            let floor_below = saved.points().iter().map(|p| p.dot(down)).fold(f64::MIN, f64::max);
            self.rod = Some(Bent { rod, saved, rest_ends, rest_guides, knots, floor_below });
        }
        let (now_ends, now_guides) = c.poses(&local).ok()?;
        let bent = self.rod.as_mut()?;
        // The saved shape carried along with what it sits in.
        let moves: Vec<(f64, DAffine3, f64)> = bent
            .knots
            .iter()
            .map(|&(s, k)| match k {
                Knot::End(e) => (s, now_ends[e] * bent.rest_ends[e].inverse(), held),
                Knot::Guide(i) => (s, now_guides[i] * bent.rest_guides[i].inverse(), 0.0),
            })
            .collect();
        bent.rod.carry(&carried(&bent.saved, &moves));
        // Its guide points in parts stay on them.
        let pins = c
            .guides
            .iter()
            .zip(&now_guides)
            .filter_map(|(g, x)| match g {
                Guide::Point { on: Some(_), at, .. } => Some(x.transform_point3(*at)),
                _ => None,
            })
            .collect();
        bent.rod.set_pins(pins);
        // Kept out of the parts near it that have moved (not its own member): one at rest never
        // pushes it, so it keeps its saved shape where it runs by or through them.
        let world = model.interference.as_ref().zip(model.mech.as_ref());
        let skip = world.and_then(|(ix, _)| self.member_part.and_then(|p| ix.item_part.iter().position(|&q| q == p))).map(|i| i as u32);
        let r = fam.radius;
        let rod = &mut bent.rod;
        let near: Vec<u32> = match world {
            Some((ix, mech)) => {
                let (mut lo, mut hi) = (DVec3::MAX, DVec3::MIN);
                for p in rod.points().iter().chain([&ends[0].at, &ends[1].at]) {
                    let w = frame.transform_point3(*p);
                    lo = lo.min(w);
                    hi = hi.max(w);
                }
                let pad = DVec3::splat(r + 20.0);
                let moved = |i: u32| mech.poses.get(ix.world.body(i) as usize).is_some_and(|p| !p.abs_diff_eq(DAffine3::IDENTITY, 1e-9));
                ix.world.near(lo - pad, hi + pad, &mech.poses).into_iter().filter(|&i| Some(i) != skip && moved(i)).collect()
            }
            None => Vec::new(),
        };
        // Further apart than it reaches round (its guide points left out): drawn as long as the
        // shortest round shape, a little stretched, or it would be pulled taut with corners
        // where its end runs start.
        let mut free = c.clone();
        free.guides.clear();
        let ends_on = c.ends.iter().filter(|e| e.on.is_some()).count();
        let reach = free.shortest(fam, &local[..ends_on.min(local.len())]).unwrap_or(0.0);
        rod.set_length(bent.saved.length.max(reach * REACH_SPARE));
        let mut collide = |p: DVec3| match world {
            Some((ix, mech)) if !near.is_empty() => {
                inv.transform_point3(ix.world.push_out(frame.transform_point3(p), r, &near, &mech.poses))
            }
            _ => p,
        };
        // Weightless (a part resting on one that swings would be dragged into it), and kept off
        // the floor: its middle a radius above it, never above where its saved shape lies.
        rod.sag = DVec3::ZERO;
        rod.floor = floor.map(|y| (down, (y - r - frame.translation.y).max(bent.floor_below)));
        rod.hold_to(ends, steps, &mut collide);
        Some(bent.saved.with_points(rod.points().to_vec()))
    }

    /// How deep into parts this hose or tube runs now (LDU, the most any of its free middle is
    /// pushed out by): as laid out through its points, and as the rod Simulate draws. `None`
    /// without a collision world.
    pub fn depth_in_parts(&mut self, model: &Model) -> Option<(f64, f64)> {
        let inv = self.frame.inverse();
        let local: Vec<DAffine3> = self.anchors.iter().map(|&i| inv * model.instance_world(i)).collect();
        let (path, _) = self.lay(&local)?;
        let kept = self.rod_path(model, None)?;
        let (ix, mech) = (model.interference.as_ref()?, model.mech.as_ref()?);
        let fam = &self.curve.family;
        let skip = self.member_part.and_then(|p| ix.item_part.iter().position(|&q| q == p)).map(|i| i as u32);
        let near: Vec<u32> = (0..ix.world.len() as u32).filter(|&i| Some(i) != skip).collect();
        let depth = |pts: &[DVec3]| {
            let length: f64 = pts.windows(2).map(|w| w[0].distance(w[1])).sum();
            let mut acc = 0.0;
            let mut most: f64 = 0.0;
            for (k, p) in pts.iter().enumerate() {
                if k > 0 {
                    acc += p.distance(pts[k - 1]);
                }
                let held = fam.straight_end + END_HELD;
                if acc <= held || length - acc <= held {
                    continue;
                }
                let w = self.frame.transform_point3(*p);
                // Pushed out by the tube's radius less a hair: touching does not count.
                let d = ix.world.push_out(w, fam.radius - 1.0, &near, &mech.poses).distance(w);
                most = most.max(d);
            }
            most
        };
        Some((depth(path.points()), depth(kept.points())))
    }

    /// The same, given where instances rest and where they are now (a worker has no model).
    pub fn update_at(&mut self, rest: impl Fn(usize) -> DAffine3, world: impl Fn(usize) -> DAffine3, lib: &Library) -> Option<Shape> {
        let rest: Vec<DAffine3> = self.anchors.iter().map(|&i| rest(i)).collect();
        let now: Vec<DAffine3> = self.anchors.iter().map(|&i| world(i)).collect();
        // Every anchor at rest: the saved shape.
        let wanted = if now.iter().zip(&rest).all(|(n, r)| n.abs_diff_eq(*r, 1e-9)) { None } else { Some(now) };
        if wanted == self.shown {
            return None;
        }
        match wanted {
            None => {
                self.shown = None;
                Some(Shape::Saved)
            }
            Some(p) => {
                let mesh = self.bake(lib, &p, &rest)?;
                self.shown = Some(p);
                Some(Shape::Bent(mesh))
            }
        }
    }

    /// The shape for anchor poses `poses`, baked.
    fn bake(&self, lib: &Library, poses: &[DAffine3], rest: &[DAffine3]) -> Option<PartMesh> {
        // The anchors in the member's frame.
        let inv = self.frame.inverse();
        let local: Vec<DAffine3> = poses.iter().map(|p| inv * *p).collect();
        let (path, k) = self.lay(&local)?;
        self.k.set(Some(k));
        let local_rest: Vec<DAffine3> = rest.iter().map(|p| inv * *p).collect();
        let roll = self.roll(&path, &local, &local_rest);
        let path = path.rolled(roll);
        bake_shape(lib, &self.curve.curve, &self.curve.family, self.curve.meshes.as_ref(), &path)
    }
}

impl LiveCurve {
    /// How far a flexible axle has turned about itself (radians): as far as the part its first
    /// end sits in has turned about the path there (anchors now and at rest, the member's frame).
    /// Anything else that bends along a path doesn't turn.
    fn roll(&self, path: &CurvePath, now: &[DAffine3], rest: &[DAffine3]) -> f64 {
        let ends = &self.curve.curve.ends;
        if !self.curve.family.transmits {
            return 0.0;
        }
        // The first anchor is the first end's part, else the second's.
        let s = match (&ends[0].on, &ends[1].on) {
            (Some(_), _) => 0.0,
            (None, Some(_)) => path.length,
            _ => return 0.0,
        };
        let (Some(n), Some(r)) = (now.first(), rest.first()) else { return 0.0 };
        // Its normal there as laid at rest, carried round as the part turned, against the one laid
        // now (its start faces its part's way across it, which may already turn with the part).
        let Some((at_rest, _)) = self.lay(rest) else { return 0.0 };
        let t = path.frame(s).matrix3.x_axis;
        let want = ((n.matrix3 * r.matrix3.inverse()) * at_rest.frame(s).matrix3.y_axis).reject_from_normalized(t);
        let have = path.frame(s).matrix3.y_axis.reject_from_normalized(t);
        t.dot(have.cross(want)).atan2(have.dot(want))
    }
}

/// The saved shape carried along with its knots' moves (each its distance along the shape, its
/// move since rest and how far either side of it moves with it alone): each point by the moves of
/// the knots either side of it, blended smoothly by how far between them it is. An end's straight
/// run moves with its part alone, so it stays in its port.
fn carried(saved: &CurvePath, moves: &[(f64, DAffine3, f64)]) -> Vec<DVec3> {
    saved
        .points()
        .iter()
        .zip(saved.distances())
        .map(|(p, &s)| {
            let j = moves.partition_point(|m| m.0 <= s).clamp(1, moves.len() - 1);
            let (a, b) = (&moves[j - 1], &moves[j]);
            let (lo, hi) = (a.0 + a.2, b.0 - b.2);
            let t = if hi > lo {
                ((s - lo) / (hi - lo)).clamp(0.0, 1.0)
            } else if s < (a.0 + b.0) * 0.5 {
                0.0
            } else {
                1.0
            };
            let t = t * t * (3.0 - 2.0 * t);
            a.1.transform_point3(*p).lerp(b.1.transform_point3(*p), t)
        })
        .collect()
}

/// Rod steps a frame while *Relax* is held.
pub const RELAX_STEPS: usize = 30;
/// A relaxing part's weight comes in over at least this far past each end's straight run (LDU,
/// and four times how tight it bends easily), so it leaves its port smoothly.
const RELAX_EASE: f64 = 40.0;

/// *Relax* in Build (plan `flex-editing.md`): while it is held, a hose, tube or cable settles as
/// a real one would, from the shape it is laid in: bending as little as it can for its length,
/// a little under its family's weight against its stiffness ([`kb_editor::curve::weight`]), its
/// ends straight in their ports, through its guide points held in parts (free ones let go), onto
/// the parts under it and the floor. Let go, the shape it reached is what is kept.
#[derive(Debug, Clone)]
pub struct Relaxing {
    rod: Rod,
    ends: [EndRun; 2],
    /// Its layout when it started (the path its shape is drawn along).
    path: CurvePath,
    radius: f64,
    /// Its member's graph part (left out of what it keeps out of).
    member_part: Option<u32>,
    /// How far its points moved in the last call (LDU, the most any did).
    pub moved: f64,
}

impl Relaxing {
    /// Curve `h` as laid out for anchors at `poses` (in its file's frame, which is model space for
    /// the main file's), the floor at `floor` (+Y down).
    pub fn new(h: &CurveHelper, poses: &[DAffine3], floor: f64, member_part: Option<u32>) -> Result<Relaxing, String> {
        let (c, fam) = (&h.curve, &h.family);
        if !kb_editor::curve::settles(fam) {
            return Err("a flexible axle keeps the shape it is laid in".into());
        }
        if c.guides.iter().any(|g| matches!(g, Guide::Circle { .. })) {
            return Err("it winds round a circle".into());
        }
        let path = c.layout(fam, poses)?;
        let [(a, da), (b, db)] = c.end_runs(fam, poses)?;
        let ends = [EndRun { at: a, dir: da }, EndRun { at: b, dir: db }];
        let mut rod = Rod::new(path.points(), path.length, fam.straight_end, ends);
        rod.touch_from = fam.straight_end + END_HELD;
        rod.sag = DVec3::Y * kb_editor::curve::weight(fam);
        rod.sag_ease = RELAX_EASE.max(4.0 * fam.min_bend);
        // Its middle a radius above the floor, never above where it already lies.
        let lowest = path.points().iter().map(|p| p.y).fold(f64::MIN, f64::max);
        rod.floor = Some((DVec3::Y, (floor - fam.radius).max(lowest)));
        let (_, guides) = c.poses(poses)?;
        for (g, x) in c.guides.iter().zip(&guides) {
            if let Guide::Point { on: Some(_), at, .. } = g {
                rod.pin_near(x.transform_point3(*at));
            }
        }
        Ok(Relaxing { rod, ends, path, radius: fam.radius, member_part, moved: f64::INFINITY })
    }

    /// `steps` more steps, kept out of `model`'s parts as they are now. Its shape now.
    pub fn step(&mut self, model: &Model, steps: usize) -> CurvePath {
        let world = model.interference.as_ref().zip(model.mech.as_ref());
        let skip = world.and_then(|(ix, _)| self.member_part.and_then(|p| ix.item_part.iter().position(|&q| q == p))).map(|i| i as u32);
        let r = self.radius;
        let near: Vec<u32> = match world {
            Some((ix, mech)) => {
                let (mut lo, mut hi) = (DVec3::MAX, DVec3::MIN);
                for p in self.rod.points() {
                    lo = lo.min(*p);
                    hi = hi.max(*p);
                }
                let pad = DVec3::splat(r + 40.0);
                ix.world.near(lo - pad, hi + pad, &mech.poses).into_iter().filter(|&i| Some(i) != skip).collect()
            }
            None => Vec::new(),
        };
        let mut collide = |p: DVec3| match world {
            Some((ix, mech)) if !near.is_empty() => ix.world.push_out(p, r, &near, &mech.poses),
            _ => p,
        };
        let before = self.rod.points().to_vec();
        self.rod.hold_to(self.ends, steps, &mut collide);
        self.moved = before.iter().zip(self.rod.points()).map(|(a, b)| a.distance(*b)).fold(0.0, f64::max);
        self.path.with_points(self.rod.points().to_vec())
    }

    /// Its shape now.
    pub fn points(&self) -> &[DVec3] {
        self.rod.points()
    }
}

/// The model's curves, one per placed copy: each with its ends' and member's instances.
pub fn find_curves(m: &Model) -> Vec<LiveCurve> {
    let scene = &m.loaded.scene;
    let ids = crate::overrides::ids(scene);
    let line = |origin: crate::overrides::Origin, within: Option<u32>| crate::overrides::instance_in(scene, origin, within);
    let mut out = Vec::new();
    let Some(cat) = m.flex.as_deref() else { return out };
    for h in crate::overrides::placed_helpers(scene, kb_editor::curve::WORD) {
        let Some(curve) = Curve::parse(&h.intent).and_then(|c| CurveHelper::new(c, cat)) else { continue };
        let curve = curve.with_meshes(m.piece_meshes.clone());
        let anchors: Option<Vec<usize>> = curve.curve.anchors().iter().map(|id| line(*ids.get(id.as_str())?, h.within)).collect();
        let Some(anchors) = anchors else { continue };
        let member = h.lines.iter().find_map(|&at| line(at, h.within)).filter(|&k| match scene.instances[k].mesh {
            MeshKey::Doc { doc, file } => scene.docs[doc as usize].files[file as usize]
                .name
                .as_ref()
                .is_some_and(|n| n.to_string().eq_ignore_ascii_case(&curve.curve.file)),
            _ => false,
        });
        let Some(k) = member else { continue };
        let inst = &scene.instances[k];
        let frame = inst.xform;
        let size = match curve.curve.size {
            Size::Handle(_) => {
                let rest: Vec<DAffine3> = anchors.iter().map(|&i| frame.inverse() * scene.instances[i].xform).collect();
                let Ok(path) = curve.curve.layout(&curve.family, &rest) else { continue };
                Size::Length(path.length)
            }
            size => size,
        };
        let avoids = !curve.family.transmits;
        let member_part = m.conn.as_ref().and_then(|c| c.part_of.get(k).copied().flatten());
        out.push(LiveCurve {
            curve,
            anchors,
            size,
            member: k,
            frame,
            shown: None,
            avoids,
            member_part,
            bodies: None,
            k: Default::default(),
            rod: None,
            start: None,
        });
    }
    out
}

/// Curve `c`'s shape along `path` (Simulate, and an end being dragged in Build): its pieces'
/// meshes swept along it ([`kb_editor::curve::sweep`]), or, with a piece not baked, its member's
/// lines baked.
pub fn bake_shape(
    lib: &Library,
    c: &Curve,
    fam: &kb_partdata::flex::PathFamily,
    meshes: Option<&PieceMeshes>,
    path: &kb_editor::curve::CurvePath,
) -> Option<PartMesh> {
    if let Some(mesh) = meshes.and_then(|m| kb_editor::curve::sweep(fam, path, m)) {
        return Some(mesh);
    }
    let mut text = format!("0 FILE {}\n", c.file);
    for l in c.member(fam, path, meshes) {
        text.push_str(&l);
        text.push('\n');
    }
    // Our own donors it is made of (a cable's wire), which no library part draws.
    for (name, lines) in kb_editor::curve::donors_of(fam) {
        text.push_str(&format!("0 FILE {name}\n"));
        for l in lines {
            text.push_str(&l);
            text.push('\n');
        }
    }
    let (doc, _) = kb_ldraw::parse_document(text.as_bytes());
    let file = doc.main()?;
    Some(kb_mesh::bake_file(lib, &doc, file, &BakeSettings { lod: Lod::Normal, ..Default::default() }))
}

/// A shock in the model: its intent, its pins' instances and its stretched pieces' instances.
#[derive(Debug, Clone)]
pub struct LiveShock {
    shock: Shock,
    /// Its pins' instances: one for a hand pump with its knob free.
    pins: Vec<usize>,
    /// A free shock's knob (its first end-B piece's instance): where it slid to is end B.
    knob: Option<usize>,
    /// (piece index, instance) of each stretched piece.
    stretched: Vec<(usize, usize)>,
    /// Posed away from the file.
    moved: bool,
}

impl LiveShock {
    /// Its spring is posed away from the file.
    pub fn moved(&self) -> bool {
        self.moved
    }

    /// The instances of its stretched pieces (the springs).
    pub fn pieces(&self) -> impl Iterator<Item = usize> + '_ {
        self.stretched.iter().map(|&(_, inst)| inst)
    }

    /// Where each stretched piece goes (instance, world transform) for the pins' current poses,
    /// when they moved or came back since the last call.
    pub fn update(&mut self, model: &Model) -> Option<Vec<(usize, DAffine3)>> {
        self.update_at(|i| model.loaded.scene.instances[i].xform, |i| model.instance_world(i))
    }

    /// The same, given where instances rest and where they are now (a worker has no model).
    pub fn update_at(&mut self, rest: impl Fn(usize) -> DAffine3, world: impl Fn(usize) -> DAffine3) -> Option<Vec<(usize, DAffine3)>> {
        let tracked: Vec<usize> = self.pins.iter().copied().chain(self.knob).collect();
        let now: Vec<DAffine3> = tracked.iter().map(|&i| world(i)).collect();
        let rest: Vec<DAffine3> = tracked.iter().map(|&i| rest(i)).collect();
        let still = now.iter().zip(&rest).all(|(n, r)| n.abs_diff_eq(*r, 1e-9));
        if still && !self.moved {
            return None;
        }
        let fit = match self.knob {
            // End B where the knob took it from its rest.
            Some(_) => {
                let b = self.shock.fit(&rest[..1]).ok()?.b;
                self.shock.fit_to(&now[0], (now[1] * rest[1].inverse()).transform_point3(b)).ok()?
            }
            None => self.shock.fit(&now).ok()?,
        };
        let posed = self.shock.posed(&fit);
        self.moved = !still;
        Some(self.stretched.iter().map(|&(k, inst)| (inst, posed[k].1)).collect())
    }
}

/// The model's shocks whose pieces and pins are all there.
pub fn find_shocks(m: &Model) -> Vec<LiveShock> {
    let scene = &m.loaded.scene;
    let ids = crate::overrides::ids(scene);
    let line = |origin: crate::overrides::Origin, within: Option<u32>| crate::overrides::instance_in(scene, origin, within);
    let mut out = Vec::new();
    for h in crate::overrides::placed_helpers(scene, kb_editor::shock::WORD) {
        let Some(shock) = Shock::parse(&h.intent) else { continue };
        let pins: Option<Vec<usize>> = shock.ends.iter().map(|e| line(*ids.get(e.id.as_str())?, h.within)).collect();
        let Some(pins) = pins.filter(|p| matches!(p.len(), 1 | 2)) else { continue };
        let knob = match pins.len() {
            1 => {
                let k = shock.pieces.iter().position(|p| p.follows == Follows::B);
                let Some(inst) = k.and_then(|k| line(*h.lines.get(k)?, h.within)) else { continue };
                Some(inst)
            }
            _ => None,
        };
        let stretched: Option<Vec<(usize, usize)>> = shock
            .pieces
            .iter()
            .enumerate()
            .filter(|(_, p)| matches!(p.follows, Follows::Stretch(_)))
            .map(|(k, _)| Some((k, line(*h.lines.get(k)?, h.within)?)))
            .collect();
        let Some(stretched) = stretched else { continue };
        out.push(LiveShock { shock, pins, knob, stretched, moved: false });
    }
    out
}

/// A string in the model (plan `mechanism-coverage.md` phase 6): laid out again from where its
/// points' parts are, its slack (the mechanism's) sagging.
#[derive(Debug, Clone)]
pub struct LiveString {
    helper: kb_editor::string::StringHelper,
    /// Each point's part instance.
    anchors: Vec<usize>,
    /// The scene instance of its member, and that instance's transform.
    pub member: usize,
    frame: DAffine3,
    /// Its rope in the mechanism.
    rope: Option<usize>,
    /// What it was last drawn for: the anchor poses and its slack (0.1 LDU steps); `None`: the
    /// saved shape.
    shown: Option<(Vec<DAffine3>, i64)>,
}

impl LiveString {
    /// It shows a shape other than the saved one.
    pub fn bent(&self) -> bool {
        self.shown.is_some()
    }

    /// The shape for the mechanism's current pose, when it changed since the last call.
    pub fn update(&mut self, model: &Model) -> Option<Shape> {
        let scene = &model.loaded.scene;
        let rest: Vec<DAffine3> = self.anchors.iter().map(|&i| scene.instances[i].xform).collect();
        let now: Vec<DAffine3> = self.anchors.iter().map(|&i| model.instance_world(i)).collect();
        let inv = self.frame.inverse();
        let local: Vec<DAffine3> = now.iter().map(|p| inv * *p).collect();
        let layout = self.helper.layout(&local).ok()?;
        let slack = match (self.rope, &model.mech) {
            (Some(ri), Some(m)) if ri < m.ropes.len() => m.rope_slack(ri),
            _ if self.helper.wound() => 0.0,
            _ => (self.helper.length - layout.length).max(0.0),
        };
        let rest_slack = if self.helper.wound() {
            0.0
        } else {
            let local_rest: Vec<DAffine3> = rest.iter().map(|p| inv * *p).collect();
            self.helper.layout(&local_rest).map_or(0.0, |l| (self.helper.length - l.length).max(0.0))
        };
        let at_rest = now.iter().zip(&rest).all(|(n, r)| n.abs_diff_eq(*r, 1e-9)) && (slack - rest_slack).abs() < 0.05;
        let wanted = (!at_rest).then(|| (now, (slack * 10.0).round() as i64));
        if wanted == self.shown {
            return None;
        }
        let Some(w) = wanted else {
            self.shown = None;
            return Some(Shape::Saved);
        };
        let path = kb_editor::string::StringHelper::sagged(&layout.path, slack);
        // Its tube straight from the rings, as the member file has it: no LDraw text to bake.
        let mesh = kb_editor::string::StringHelper::mesh(&path);
        self.shown = Some(w);
        Some(Shape::Bent(mesh))
    }
}

/// The model's strings, one per placed copy: each with its points' and member's instances.
pub fn find_strings(m: &Model) -> Vec<LiveString> {
    let scene = &m.loaded.scene;
    let ids = crate::overrides::ids(scene);
    let line = |origin: crate::overrides::Origin, within: Option<u32>| crate::overrides::instance_in(scene, origin, within);
    let mut out = Vec::new();
    for h in crate::overrides::placed_helpers(scene, kb_editor::string::WORD) {
        let Some(helper) = kb_editor::string::StringHelper::parse(&h.intent) else { continue };
        let anchors: Option<Vec<usize>> = helper.points.iter().map(|p| line(*ids.get(p.id.as_str())?, h.within)).collect();
        let Some(anchors) = anchors else { continue };
        let member = h.lines.iter().find_map(|&at| line(at, h.within)).filter(|&k| match scene.instances[k].mesh {
            MeshKey::Doc { doc, file } => scene.docs[doc as usize].files[file as usize]
                .name
                .as_ref()
                .is_some_and(|n| n.to_string().eq_ignore_ascii_case(&helper.file)),
            _ => false,
        });
        let Some(k) = member else { continue };
        let rope = m.mech.as_ref().and_then(|mech| mech.ropes.iter().position(|r| r.file == helper.file.as_str() && r.within == h.within));
        out.push(LiveString { helper, anchors, member: k, frame: scene.instances[k].xform, rope, shown: None });
    }
    out
}

/// A rubber band in the model: laid out again round its pulleys' grooves where they are now (a
/// band spring follows the lever it pulls). Pulleys only turning on their own axes leave it as it
/// is.
#[derive(Debug, Clone)]
pub struct LiveBand {
    band: kb_editor::band::Band,
    /// Each pulley's part instance.
    anchors: Vec<usize>,
    /// The scene instance of its member, and that instance's transform.
    pub member: usize,
    frame: DAffine3,
    /// The groove centres it was last drawn for (0.01 LDU steps); `None`: the saved shape.
    shown: Option<Vec<[i64; 3]>>,
}

impl LiveBand {
    /// It shows a shape other than the saved one.
    pub fn bent(&self) -> bool {
        self.shown.is_some()
    }

    /// The shape for the mechanism's current pose, when it changed since the last call.
    pub fn update(&mut self, model: &Model, lib: &Library) -> Option<Shape> {
        let scene = &model.loaded.scene;
        let inv = self.frame.inverse();
        let key = |poses: &[DAffine3]| -> Vec<[i64; 3]> {
            self.band
                .pulleys
                .iter()
                .zip(poses)
                .map(|(p, x)| (*x).transform_point3(p.at).to_array().map(|v| (v * 100.0).round() as i64))
                .collect()
        };
        let rest: Vec<DAffine3> = self.anchors.iter().map(|&i| inv * scene.instances[i].xform).collect();
        let now: Vec<DAffine3> = self.anchors.iter().map(|&i| inv * model.instance_world(i)).collect();
        let wanted = key(&now);
        let wanted = (wanted != key(&rest)).then_some(wanted);
        if wanted == self.shown {
            return None;
        }
        let Some(w) = wanted else {
            self.shown = None;
            return Some(Shape::Saved);
        };
        let layout = self.band.layout(&now).ok()?;
        let mut text = format!("0 FILE {}\n", self.band.file);
        for l in self.band.member(&layout) {
            text.push_str(&l);
            text.push('\n');
        }
        let (doc, _) = kb_ldraw::parse_document(text.as_bytes());
        let mesh = kb_mesh::bake_file(lib, &doc, doc.main()?, &BakeSettings { lod: Lod::Normal, ..Default::default() });
        self.shown = Some(w);
        Some(Shape::Bent(mesh))
    }
}

/// The model's rubber bands, one per placed copy: each with its pulleys' and member's instances.
pub fn find_bands(m: &Model) -> Vec<LiveBand> {
    let scene = &m.loaded.scene;
    let ids = crate::overrides::ids(scene);
    let line = |origin: crate::overrides::Origin, within: Option<u32>| crate::overrides::instance_in(scene, origin, within);
    let mut out = Vec::new();
    for h in crate::overrides::placed_helpers(scene, kb_editor::band::WORD) {
        let Some(band) = kb_editor::band::Band::parse(&h.intent) else { continue };
        let anchors: Option<Vec<usize>> = band.pulleys.iter().map(|p| line(*ids.get(p.id.as_str())?, h.within)).collect();
        let Some(anchors) = anchors else { continue };
        let member = h.lines.iter().find_map(|&at| line(at, h.within)).filter(|&k| match scene.instances[k].mesh {
            MeshKey::Doc { doc, file } => {
                scene.docs[doc as usize].files[file as usize].name.as_ref().is_some_and(|n| n.to_string().eq_ignore_ascii_case(&band.file))
            }
            _ => false,
        });
        let Some(k) = member else { continue };
        out.push(LiveBand { band, anchors, member: k, frame: scene.instances[k].xform, shown: None });
    }
    out
}

#[cfg(test)]
mod sweep_timing {
    use super::*;
    use kb_editor::curve::{CurveEnd, Hole};

    /// Phase 2 of `swept-curves.md`: a curve's live shape swept from its pieces against its member's
    /// lines baked, on this machine's library. `cargo test -p kb_sim --release sweep_against_bake
    /// -- --ignored --nocapture`.
    #[test]
    #[ignore = "needs the LDraw library"]
    fn sweep_against_bake() {
        let lib = crate::paths::open_library(None).unwrap();
        let cat = kb_partdata::flex::FlexCatalogue::load(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")).unwrap();
        let meshes = crate::model::piece_meshes(&lib, &cat);
        let end = |on: &str, at: DVec3| CurveEnd { on: Some(on.into()), at, axis: -DVec3::Y, hole: Hole::Round, w: 1.0, up: None };
        for family in ["technic_flex_hose", "pneumatic_tube", "pneumatic_tube_bulged", "pf_cable", "technic_axle_flexible"] {
            let fam = cat.get(family).unwrap().path.clone().unwrap();
            let c = Curve {
                family: family.into(),
                part: fam.parts.first().map(|p| p.part.clone().into()).unwrap_or_default(),
                colour: 0,
                size: Size::Length(200.0),
                file: "kb-c1.dat".into(),
                ends: [end("a", DVec3::ZERO), end("b", DVec3::new(60.0, 0.0, 0.0))],
                guides: Vec::new(),
            };
            let Ok(path) = c.layout(&fam, &[DAffine3::IDENTITY; 2]) else {
                println!("{family}: no layout");
                continue;
            };
            let n = 50;
            let t = std::time::Instant::now();
            let mut swept = None;
            for _ in 0..n {
                swept = kb_editor::curve::sweep(&fam, &path, &meshes);
            }
            let ts = t.elapsed() / n;
            let t = std::time::Instant::now();
            let mut baked = None;
            for _ in 0..n {
                baked = bake_shape(&lib, &c, &fam, None, &path);
            }
            let tb = t.elapsed() / n;
            // What Simulate did before: the pieces bent as member lines, parsed and baked.
            let t = std::time::Instant::now();
            let mut bent = None;
            for _ in 0..n {
                let mut text = format!("0 FILE {}\n", c.file);
                for l in c.member(&fam, &path, Some(&meshes)) {
                    text.push_str(&l);
                    text.push('\n');
                }
                for (name, lines) in kb_editor::curve::donors_of(&fam) {
                    text.push_str(&format!("0 FILE {name}\n{}\n", lines.join("\n")));
                }
                let (doc, _) = kb_ldraw::parse_document(text.as_bytes());
                bent = doc.main().map(|f| kb_mesh::bake_file(&lib, &doc, f, &BakeSettings { lod: Lod::Normal, ..Default::default() }));
            }
            let tt = t.elapsed() / n;
            println!("{family}: bent as lines {tt:?} ({} tris)", bent.as_ref().map_or(0, |m| m.triangle_count()));
            let tris = |m: &Option<PartMesh>| m.as_ref().map_or(0, |m| m.triangle_count());
            println!("{family}: sweep {ts:?} ({} tris), bake {tb:?} ({} tris)", tris(&swept), tris(&baked));
        }
    }
}

#[cfg(test)]
mod end_gaps {
    use super::*;

    /// How far each curve's ends are from the holes they sit in while the model plays (LDU).
    /// `KB_MODEL=<file> cargo test -p kb_sim --release end_gaps -- --ignored --nocapture`.
    #[test]
    #[ignore = "needs the LDraw library and a model"]
    fn end_gaps() {
        let lib = crate::paths::open_library(None).unwrap();
        let path = std::env::var("KB_MODEL").unwrap();
        let args = crate::RunArgs { model: Some(path.into()), ..Default::default() };
        let (mut model, _) = crate::export::load_posed(&lib, &args).unwrap();
        model.flex = crate::load_store().flex().cloned().map(std::sync::Arc::new);
        model.ensure_piece_meshes(&lib);
        let mut curves = find_curves(&model);
        println!("{} curves", curves.len());
        model.playing = true;
        for frame in 0..960 {
            model.step(1.0 / 60.0);
            if frame % 60 != 0 {
                continue;
            }
            for (n, c) in curves.iter_mut().enumerate() {
                let _ = c.update(&model, &lib, None);
                let inv = c.frame.inverse();
                let local: Vec<DAffine3> = c.anchors.iter().map(|&i| inv * model.instance_world(i)).collect();
                let (p, _) = match c.lay(&local).ok_or("none") {
                    Ok(x) => x,
                    Err(e) => {
                        let fresh = c.curve.curve.layout_near(&c.curve.family, &local, c.size, None).err();
                        let short = c.curve.curve.shortest(&c.curve.family, &local).ok();
                        println!(
                            "t={:.2} c{n}: no layout: {e} (cold: {fresh:?}; size {:?}, shortest {short:?})",
                            frame as f64 / 60.0,
                            c.size
                        );
                        continue;
                    }
                };
                let mut k = 0;
                let mut gaps = Vec::new();
                for (e, s) in c.curve.curve.ends.iter().zip([0.0, p.length]) {
                    let want = match e.on {
                        Some(_) => {
                            let x = model.instance_world(c.anchors[k]);
                            k += 1;
                            x.transform_point3(e.at)
                        }
                        None => c.frame.transform_point3(e.at),
                    };
                    gaps.push(c.frame.transform_point3(p.point(s)).distance(want));
                }
                let moved: Vec<bool> =
                    c.anchors.iter().map(|&i| !model.instance_world(i).abs_diff_eq(model.loaded.scene.instances[i].xform, 1e-6)).collect();
                println!(
                    "t={:.2} c{n}: end gaps {:.2} {:.2}, anchors moved {moved:?}, bent {}",
                    frame as f64 / 60.0,
                    gaps[0],
                    gaps[1],
                    c.bent()
                );
            }
        }
    }
}

#[cfg(test)]
mod kinks {
    use super::*;

    /// The sharpest turn along `pts` (degrees between chords `step` LDU long either side of a
    /// point), with how far along it is.
    pub(super) fn sharpest(pts: &[DVec3], step: f64) -> (f64, f64) {
        let length: f64 = pts.windows(2).map(|w| w[0].distance(w[1])).sum();
        let at = |s: f64| {
            let mut acc = 0.0;
            for w in pts.windows(2) {
                let d = w[0].distance(w[1]);
                if acc + d >= s && d > 0.0 {
                    return w[0].lerp(w[1], (s - acc) / d);
                }
                acc += d;
            }
            *pts.last().unwrap()
        };
        let mut best = (0.0, 0.0);
        let mut s = step;
        while s + step <= length {
            let (a, b, c) = (at(s - step), at(s), at(s + step));
            let deg = (b - a).normalize_or_zero().angle_between((c - b).normalize_or_zero()).to_degrees();
            if deg > best.0 {
                best = (deg, s);
            }
            s += 0.5;
        }
        best
    }

    /// The sharpest turn of each tube as laid out through its points and as the rod, while the model
    /// plays. `KB_MODEL=<file> cargo test -p kb_sim --release kinks -- --ignored --nocapture`.
    #[test]
    #[ignore = "needs the LDraw library and a model"]
    fn kinks() {
        let lib = crate::paths::open_library(None).unwrap();
        let path = std::env::var("KB_MODEL").unwrap();
        let args = crate::RunArgs { model: Some(path.into()), ..Default::default() };
        let (mut model, _) = crate::export::load_posed(&lib, &args).unwrap();
        model.flex = crate::load_store().flex().cloned().map(std::sync::Arc::new);
        // The parts' Low meshes, for the collision world.
        let cache = kb_mesh::MeshCache::new(Some(&crate::cache_dir()));
        let names = model.loaded.keys.clone();
        let docs = kb_mesh::Scene { docs: model.loaded.scene.docs.clone(), ..Default::default() };
        let got = std::sync::Mutex::new(Vec::new());
        let cancel = std::sync::atomic::AtomicBool::new(false);
        crate::loader::bake_all(&lib, &cache, &docs, &names, kb_mesh::Lod::Low, &cancel, &|i, mesh| {
            got.lock().unwrap().push((i, mesh));
        });
        for (i, mesh) in got.into_inner().unwrap() {
            model.on_mesh(i, kb_mesh::Lod::Low, &mesh);
        }
        let _ = model.check_now();
        let mut curves = find_curves(&model);
        model.playing = true;
        let mut spent = std::time::Duration::ZERO;
        for frame in 0..960 {
            model.step(1.0 / 60.0);
            for (n, c) in curves.iter_mut().enumerate() {
                if !c.avoids {
                    continue;
                }
                let inv = c.frame.inverse();
                let local: Vec<DAffine3> = c.anchors.iter().map(|&i| inv * model.instance_world(i)).collect();
                let t0 = std::time::Instant::now();
                let Some(rod) = c.rod_path(&model, None) else { continue };
                spent += t0.elapsed();
                if frame % 60 != 0 {
                    continue;
                }
                let Some((p, _)) = c.lay(&local) else { continue };
                let (a, b) = (sharpest(p.points(), 2.0), sharpest(rod.points(), 2.0));
                println!(
                    "t={:.1} c{n}: laid {:.0}° at {:.0}, rod {:.0}° at {:.0} (of {:.0}, rod {:.1})",
                    frame as f64 / 60.0,
                    a.0,
                    a.1,
                    b.0,
                    b.1,
                    p.length,
                    rod.length
                );
            }
        }
        println!("rod: {:.2} ms a frame for all tubes", spent.as_secs_f64() * 1e3 / 960.0);
    }
}

#[cfg(test)]
mod stretch_tests {
    use super::*;
    use kb_editor::curve::{CurveEnd, Hole};

    /// A tube cut 100 LDU long in a U between two holes that move 150 apart: it can't reach, so it
    /// is drawn as its shortest round shape, a little stretched, on both its ends (not left
    /// behind) and with no corners.
    #[test]
    fn a_tube_too_short_for_where_its_ends_moved_stretches_to_stay_on_them() {
        let cat = kb_partdata::flex::FlexCatalogue::load(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")).unwrap();
        let end = |on: &str, at: DVec3, axis: DVec3| CurveEnd { on: Some(on.into()), at, axis, hole: Hole::Round, w: 1.0, up: None };
        let c = Curve {
            family: "pneumatic_tube_bulged".into(),
            part: String::new().into(),
            colour: 0,
            size: Size::Length(100.0),
            file: "kb-c1.dat".into(),
            ends: [end("a", DVec3::ZERO, -DVec3::Y), end("b", DVec3::new(60.0, 0.0, 0.0), -DVec3::Y)],
            guides: Vec::new(),
        };
        let curve = CurveHelper::new(c, &cat).unwrap();
        let live = LiveCurve {
            curve,
            anchors: vec![0, 1],
            size: Size::Length(100.0),
            member: 2,
            frame: DAffine3::IDENTITY,
            shown: None,
            avoids: false,
            member_part: None,
            bodies: None,
            k: Default::default(),
            rod: None,
            start: None,
        };
        let fam = &live.curve.family;
        // Where it reaches, its own length.
        let (p, _) = live.lay(&[DAffine3::IDENTITY; 2]).unwrap();
        assert!((p.length - 100.0).abs() < 0.05, "{}", p.length);
        // Pulled 90 further apart: too short, so the shortest round shape, a little longer than the
        // shortest that reaches.
        let apart = [DAffine3::IDENTITY, DAffine3::from_translation(DVec3::new(90.0, 0.0, 0.0))];
        assert!(live.curve.curve.layout_sized(fam, &apart, live.size).is_err());
        let (p, _) = live.lay(&apart).unwrap();
        let shortest = live.curve.curve.shortest(fam, &apart).unwrap();
        assert!(p.length >= shortest - 0.05 && p.length < shortest * 1.25, "{} vs {shortest}", p.length);
        assert!(kinks::sharpest(p.points(), 2.0).0 < 20.0, "round, no corners: {:?}", kinks::sharpest(p.points(), 2.0));
        assert!(p.point(0.0).distance(DVec3::ZERO) < 1e-6);
        assert!(p.point(p.length).distance(DVec3::new(150.0, 0.0, 0.0)) < 1e-3, "{}", p.point(p.length));
    }
}

#[cfg(test)]
mod carry_tests {
    use super::*;
    use kb_editor::curve::{CurveEnd, Hole};

    fn tube() -> (CurveHelper, CurvePath) {
        let cat = kb_partdata::flex::FlexCatalogue::load(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")).unwrap();
        let end = |on: &str, at: DVec3, axis: DVec3| CurveEnd { on: Some(on.into()), at, axis, hole: Hole::Round, w: 1.0, up: None };
        let c = Curve {
            family: "pneumatic_tube_bulged".into(),
            part: String::new().into(),
            colour: 0,
            size: Size::Length(200.0),
            file: "kb-c1.dat".into(),
            ends: [end("a", DVec3::ZERO, -DVec3::Y), end("b", DVec3::new(80.0, 0.0, 0.0), -DVec3::Y)],
            guides: Vec::new(),
        };
        let h = CurveHelper::new(c, &cat).unwrap();
        let path = h.curve.layout(&h.family, &[DAffine3::IDENTITY; 2]).unwrap();
        (h, path)
    }

    #[test]
    fn a_saved_shape_moves_with_both_its_ends_as_one_and_bends_between_when_one_moves() {
        let (h, path) = tube();
        let held = h.family.straight_end + END_HELD;
        // Both ends on one part that turns and moves: the shape goes with it, unchanged.
        let x = DAffine3::from_rotation_y(0.4) * DAffine3::from_translation(DVec3::new(5.0, -20.0, 3.0));
        let both = [(0.0, x, held), (path.length, x, held)];
        let moved = carried(&path, &both);
        for (p, q) in path.points().iter().zip(&moved) {
            assert!(x.transform_point3(*p).distance(*q) < 1e-9);
        }
        // Only the far end's part moves: its straight run goes with it, the near one's stays, and
        // the middle is blended smoothly between.
        let m = DAffine3::from_translation(DVec3::new(0.0, 0.0, 30.0));
        let one = [(0.0, DAffine3::IDENTITY, held), (path.length, m, held)];
        let moved = carried(&path, &one);
        for ((p, q), s) in path.points().iter().zip(&moved).zip(path.distances()) {
            if *s <= held {
                assert!(p.distance(*q) < 1e-9, "near end stays at {s}");
            }
            if *s >= path.length - held {
                assert!((*q - *p).distance(DVec3::new(0.0, 0.0, 30.0)) < 1e-9, "far end moves at {s}");
            }
        }
        // Each step along it changes little (30 spread over about 160 between the runs).
        let most = moved.windows(2).zip(path.points().windows(2)).map(|(m, p)| (m[1] - m[0]).distance(p[1] - p[0])).fold(0.0, f64::max);
        assert!(most < 1.0, "no jump between samples: {most}");
    }
}

#[cfg(test)]
mod axle_roll {
    use super::*;
    use kb_editor::curve::{CurveEnd, Hole};

    /// A helper flexible axle from the first end's part (`up` its way across) to a second.
    fn axle(up: Option<DVec3>) -> LiveCurve {
        let cat = kb_partdata::flex::FlexCatalogue::load(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")).unwrap();
        let family = cat.get("technic_axle_flexible").unwrap().path.clone().unwrap();
        let end = |on: &str, at: DVec3, axis: DVec3| CurveEnd { on: Some(on.into()), at, axis, hole: Hole::Axle, w: 1.0, up };
        let curve = Curve {
            family: "technic_axle_flexible".into(),
            part: family.parts.first().map(|p| p.part.clone().into()).unwrap_or_default(),
            colour: 0,
            size: Size::Length(family.parts.first().map_or(200.0, |p| p.length)),
            file: "kb-c1.dat".into(),
            ends: [end("a", DVec3::ZERO, DVec3::X), end("b", DVec3::new(120.0, 0.0, 60.0), -DVec3::X)],
            guides: Vec::new(),
        };
        LiveCurve {
            curve: CurveHelper { curve, family, meshes: None, kept: None },
            anchors: vec![0, 1],
            size: Size::Length(0.0),
            member: 0,
            frame: DAffine3::IDENTITY,
            shown: None,
            avoids: false,
            member_part: None,
            bodies: None,
            k: std::cell::Cell::new(None),
            rod: None,
            start: None,
        }
    }

    #[test]
    fn a_helper_flex_axle_turns_about_itself_with_the_part_its_first_end_sits_in() {
        // Its part's Y across the axle (the path's start faces it, so turns with it already), and
        // along it (the path's start faces X, then, which also turns): the axle turns once either way.
        for up in [None, Some(DVec3::Z)] {
            let mut c = axle(up);
            c.size = c.curve.curve.size;
            let rest = [DAffine3::IDENTITY; 2];
            for angle in [0.4, -1.2, 2.5] {
                let now = [DAffine3::from_axis_angle(DVec3::X, angle), DAffine3::IDENTITY];
                let (path, _) = c.lay(&now).unwrap();
                let (at_rest, _) = c.lay(&rest).unwrap();
                let drawn = path.clone().rolled(c.roll(&path, &now, &rest));
                let t = drawn.frame(0.0).matrix3.x_axis;
                let want = (now[0].matrix3 * at_rest.frame(0.0).matrix3.y_axis).reject_from_normalized(t).normalize();
                let got = drawn.frame(0.0).matrix3.y_axis;
                assert!(got.distance(want) < 1e-6, "up {up:?}, {angle}: {got} vs {want}");
            }
        }
    }
}
