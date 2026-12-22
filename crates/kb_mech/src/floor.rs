//! Vehicles on a floor (plan `sim-engine.md`, SE9).
//!
//! A model that stands on a floor has no fixed frame: its frame hangs on a root joint of six
//! coordinates (three slides and three turns, on bodies without parts under a world body that
//! stays put), has weight, and is held up by its wheels alone. Each wheel is a disc of its radius
//! and width: the lowest point of each of its two rims may not go under the floor (a one-sided
//! row, like a contact stop's), and where it presses on the floor it grips, along its rolling
//! direction and across it, up to [`TYRE_GRIP`] of what it carries. A driven wheel so pushes the
//! model along, a wheel turned to the side steers it, and a free one rolls.
//!
//! Wheels only: a model with any other part at the floor is left on its stand
//! ([`Mechanism::floor_skids`]). Parts not joined to the frame stay where they are built.
//!
//! On a path (train track laid in the model, or a path drawn on the floor) the vehicle keeps to
//! it, as a train's wheels keep it on its rails: the middle of each wheel set's axle over a line
//! may not leave it across the floor (two-sided rows, coming back to it at [`PATH_RATE`] when off
//! it), a wheel set alone on a bogie or steering part, or alone on the vehicle, is held square
//! across the line, and guided wheels no longer grip sideways (the rails take that). Each wheel
//! set is guided from where it is built, on what it turns with (its axle, its bogie), whatever
//! else touches the floor. It still rolls along by its wheels' grip, and stands on the floor.

use crate::solve::{Row, add};
use crate::{Body, BodyId, Mechanism};
use glam::DVec3;
use kb_connect::{FloorSpec, Line3, PartInst, PathLine};

/// Rubber on a floor: a tyre grips up to this share of the load it carries.
pub const TYRE_GRIP: f64 = 0.9;
/// A part other than a wheel that comes this near the floor (LDU) where the model is built
/// touches it.
const TOUCHING: f64 = 0.5;
/// Rim points further above the floor than this (LDU) are not looked at.
const REACH: f64 = 40.0;
/// A rim under the floor comes back up at this share of its depth per second, at most
/// [`PUSH_MAX`] LDU/s.
const PUSH_RATE: f64 = 10.0;
const PUSH_MAX: f64 = 20.0;
/// A guide off its path comes back at this share of how far off it is per second, at most
/// [`PATH_MAX`] LDU/s.
const PATH_RATE: f64 = 10.0;
const PATH_MAX: f64 = 40.0;
/// A vehicle further than this (LDU, across the floor) from every path where it is built keeps
/// to none.
pub const PATH_REACH: f64 = 60.0;
/// A wheel whose lowest rim is within this of the floor where built (LDU) is down on it: it
/// guides its wheel set.
const ON_FLOOR: f64 = 2.0;
/// How far along a square guide's axle (LDU) the point that holds it square is.
const SQUARE_ARM: f64 = 20.0;

/// The floor a mechanism stands on.
#[derive(Debug, Clone, PartialEq)]
pub struct Floor {
    /// Its height (model space; +Y is down).
    pub y: f64,
    /// The body that stays put, and the bodies of the root joint from it down to the frame (the
    /// frame last).
    pub world: BodyId,
    pub chain: Vec<BodyId>,
    /// The root joint's coordinates: slides along X, Y and Z, then turns about Y, X and Z
    /// through the frame's centre.
    pub root: Vec<usize>,
    pub wheels: Vec<FloorWheel>,
    /// The path the vehicle keeps to, if it was built on one.
    pub path: Option<FloorPath>,
}

/// A vehicle on a path: the lines, and a guide for each wheel set over one of them.
#[derive(Debug, Clone, PartialEq)]
pub struct FloorPath {
    pub lines: Vec<PathLine>,
    pub guides: Vec<PathGuide>,
}

/// One wheel set (the wheels on one axle line) kept on a line, as a train's wheels are by their
/// flanges: the middle of its axle may not leave the line, and, when nothing else on what carries
/// it is guided, its axle stays square across the line.
#[derive(Debug, Clone, PartialEq)]
pub struct PathGuide {
    /// The body the axle's middle is followed on (rest coordinates).
    pub body: BodyId,
    pub point: DVec3,
    /// The axle's direction (rest coordinates of `body`).
    pub axle: DVec3,
    /// Which of [`FloorPath::lines`].
    pub line: usize,
    /// Held square across the line too: the only wheel set on a bogie or steering part, or on
    /// the vehicle.
    pub square: bool,
    /// Its wheels (indices into [`Floor::wheels`]).
    pub wheels: Vec<usize>,
}

impl FloorPath {
    /// Each wheel set within [`PATH_REACH`] of a path where built, guided by the nearest; `None`
    /// when none is. A wheel set is the wheels down on the floor (`floor`, its height) on one axle
    /// line, on one body or each turning on its own about it.
    pub fn find(paths: &[PathLine], wheels: &[FloorWheel], bodies: &[Body], frame: BodyId, floor: f64) -> Option<Self> {
        let mut sets: Vec<Vec<usize>> = Vec::new();
        // Wheels down on the floor only: a gear on the axle beside them, or a disc up in the
        // model, guides nothing.
        let down = |w: &FloorWheel| {
            let radial = (DVec3::Y - w.axis * w.axis.y).normalize_or_zero();
            w.centre.y + radial.y * w.radius > floor - ON_FLOOR
        };
        for (i, w) in wheels.iter().enumerate().filter(|(_, w)| down(w)) {
            let same = |k: &FloorWheel| {
                let d = w.centre - k.centre;
                k.axis.cross(w.axis).length() < 0.02 && (d - k.axis * d.dot(k.axis)).length() < 2.0
            };
            match sets.iter_mut().find(|s| same(&wheels[s[0]])) {
                Some(s) => s.push(i),
                None => sets.push(vec![i]),
            }
        }
        let mut guides = Vec::new();
        let mut carriers = Vec::new();
        for set in sets {
            let first = &wheels[set[0]];
            // Upright wheels only: the axle level.
            if first.axis.y.abs() > 0.5 {
                continue;
            }
            let point = set.iter().map(|&i| wheels[i].centre).sum::<DVec3>() / set.len() as f64;
            let Some((line, _)) = paths
                .iter()
                .enumerate()
                .filter_map(|(k, l)| l.nearest(point).map(|n| (k, n)))
                .filter(|(_, n)| n.distance < PATH_REACH)
                .min_by(|a, b| a.1.distance.total_cmp(&b.1.distance))
            else {
                continue;
            };
            // Wheels on one axle turn with it: the axle's body is guided and its parent carries
            // it. Wheels each turning on a fixed axle are carried by that axle's body.
            let one = set.iter().all(|&i| wheels[i].body == first.body);
            let parent = bodies[first.body as usize].parent.unwrap_or(first.body);
            let (body, carrier) = if one { (first.body, parent) } else { (parent, parent) };
            carriers.push(carrier);
            guides.push(PathGuide { body, point, axle: first.axis, line, square: false, wheels: set });
        }
        if guides.is_empty() {
            return None;
        }
        // Square: a wheel set alone on a bogie or steering part that turns freely, or the only
        // one. (On the frame with others guided elsewhere, those set its heading.)
        let n = guides.len();
        for (i, g) in guides.iter_mut().enumerate() {
            g.square = carriers.iter().filter(|&&c| c == carriers[i]).count() == 1 && (carriers[i] != frame || n == 1);
        }
        Some(Self { lines: paths.to_vec(), guides })
    }

    fn guided(&self, wheel: usize) -> bool {
        self.guides.iter().any(|g| g.wheels.contains(&wheel))
    }
}

/// A wheel on the floor: a disc about `axis` through `centre` (rest coordinates of `body`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FloorWheel {
    pub body: BodyId,
    /// The tyre (graph part).
    pub part: u32,
    pub centre: DVec3,
    pub axis: DVec3,
    pub radius: f64,
    pub half_width: f64,
    /// A tyre (rubber), not a bare wheel or dish.
    pub tyre: bool,
}

/// One rim point's rows: into the floor (`rhs` the fastest it may go down), and along and
/// across the wheel's rolling direction.
pub(crate) struct FloorContact {
    pub normal: Row,
    pub across: [Row; 2],
    /// How much of the normal's push the rows across may carry.
    pub grip: f64,
}

/// Puts the tree of `ground` on the floor `spec`: the root joint's bodies are added and `ground`
/// hung on them. Returns the floor (its coordinates still to be numbered) and the bodies that
/// slide. `Err`: the parts other than wheels that touch the floor (none: no wheel on the frame's
/// assembly); nothing is changed.
pub(crate) fn stand(
    bodies: &mut Vec<Body>,
    order: &mut Vec<BodyId>,
    ground: BodyId,
    spec: &FloorSpec,
    parts: &[PartInst],
    cluster_of: &[u32],
) -> Result<(Floor, Vec<BodyId>), Vec<u32>> {
    let root_of = |mut b: BodyId| {
        while let Some(p) = bodies[b as usize].parent {
            b = p;
        }
        b
    };
    let on_vehicle = |p: u32| root_of(cluster_of[p as usize]) == ground;
    let wheels: Vec<FloorWheel> = spec
        .wheels
        .iter()
        .filter(|w| on_vehicle(w.part))
        .map(|w| FloorWheel {
            body: cluster_of[w.part as usize],
            part: w.part,
            centre: w.axis.point,
            axis: w.axis.dir,
            radius: w.radius,
            half_width: w.half_width,
            tyre: w.tyre,
        })
        .collect();
    if wheels.is_empty() {
        return Err(Vec::new());
    }
    let lowest = |p: &PartInst| {
        let (lo, hi) = p.bounds?;
        (0..8)
            .map(|i| p.xform.transform_point3(DVec3::new([lo.x, hi.x][i & 1], [lo.y, hi.y][(i >> 1) & 1], [lo.z, hi.z][i >> 2])).y)
            .reduce(f64::max)
    };
    let skids: Vec<u32> = (0..parts.len() as u32)
        .filter(|&p| on_vehicle(p) && !wheels.iter().any(|w| w.part == p))
        .filter(|&p| lowest(&parts[p as usize]).is_some_and(|y| y > spec.y - TOUCHING))
        .collect();
    if !skids.is_empty() {
        return Err(skids);
    }
    let path = FloorPath::find(&spec.paths, &wheels, bodies, ground, spec.y);
    let (world, chain, slides) = free_root(bodies, order, ground);
    Ok((Floor { y: spec.y, world, chain, root: Vec::new(), wheels, path }, slides))
}

/// Whether the tree of `root` has a wheel down on the floor `spec` (its lowest rim within
/// [`TOUCHING`] of it).
pub(crate) fn touches(bodies: &[Body], root: BodyId, spec: &FloorSpec, cluster_of: &[u32]) -> bool {
    let root_of = |mut b: BodyId| {
        while let Some(p) = bodies[b as usize].parent {
            b = p;
        }
        b
    };
    spec.wheels
        .iter()
        .filter(|w| root_of(cluster_of[w.part as usize]) == root)
        .filter_map(|w| w.rim_points(DVec3::Y))
        .flatten()
        .any(|p| (p.y - spec.y).abs() < TOUCHING)
}

/// Hangs the tree root `body` on a root joint of six coordinates: a world body that stays put,
/// three bodies without parts sliding along X, Y and Z, two turning about Y and X through
/// `body`'s centre, and `body` turning about Z there. Returns the world body, the six bodies of
/// the joint (`body` last) and those that slide.
pub(crate) fn free_root(bodies: &mut Vec<Body>, order: &mut Vec<BodyId>, ground: BodyId) -> (BodyId, Vec<BodyId>, Vec<BodyId>) {
    let centre = bodies[ground as usize].center;
    let helper = |parent: Option<BodyId>, axis: Option<DVec3>, slide: Option<DVec3>| Body {
        parts: Vec::new(),
        parent,
        coord: None,
        axis: axis.map(|dir| Line3 { point: centre, dir }),
        slide,
        slides: false,
        slide_coord: None,
        center: centre,
        grounded: true,
        assumed: false,
        swing: None,
    };
    let world = bodies.len() as BodyId;
    bodies.push(helper(None, None, None));
    for d in [DVec3::X, DVec3::Y, DVec3::Z] {
        bodies.push(helper(Some(bodies.len() as BodyId - 1), None, Some(d)));
    }
    for d in [DVec3::Y, DVec3::X] {
        bodies.push(helper(Some(bodies.len() as BodyId - 1), Some(d), None));
    }
    let frame = &mut bodies[ground as usize];
    frame.parent = Some(world + 5);
    frame.axis = Some(Line3 { point: centre, dir: DVec3::Z });
    // Parents before children again.
    let depth = |bodies: &[Body], mut z: BodyId| {
        let mut d = 0;
        while let Some(p) = bodies[z as usize].parent {
            z = p;
            d += 1;
        }
        d
    };
    order.extend(world..world + 6);
    order.sort_by_key(|&b| depth(bodies, b));
    let chain: Vec<BodyId> = (world + 1..world + 6).chain([ground]).collect();
    (world, chain, (world + 1..world + 4).collect())
}

impl Mechanism {
    /// Whether `k` is one of the coordinates of a free root joint: a model on a floor's, or a
    /// resting group's.
    pub fn floor_root(&self, k: usize) -> bool {
        self.floors().any(|f| f.root.contains(&k)) || self.rest.groups.iter().any(|g| g.coords.contains(&k))
    }

    /// Everything on the floor: the model, then its other vehicles.
    pub fn floors(&self) -> impl Iterator<Item = &Floor> {
        self.floor.iter().chain(&self.vehicles)
    }

    /// The frame of the vehicle on the floor that body `b` is part of (itself, or what it hangs
    /// from), if any.
    pub fn vehicle_of(&self, b: BodyId) -> Option<BodyId> {
        let mut at = Some(b);
        while let Some(x) = at {
            if self.vehicle_frame(x) {
                return Some(x);
            }
            at = self.bodies[x as usize].parent;
        }
        None
    }

    /// Whether bodies `a` and `b` are parts of one vehicle on the floor (a cart and the bucket
    /// on it).
    pub fn own_vehicle(&self, a: BodyId, b: BodyId) -> bool {
        self.vehicle_of(a).is_some_and(|v| self.vehicle_of(b) == Some(v))
    }

    /// Whether `b` is the frame of something on the floor (the model's or another vehicle's).
    pub fn vehicle_frame(&self, b: BodyId) -> bool {
        self.floors().any(|f| f.chain.last() == Some(&b))
    }

    /// The coordinates the floor ties into one island, per vehicle: its root joint's, and those
    /// between each wheel and its frame.
    pub(crate) fn floor_coords(&self) -> Vec<Vec<usize>> {
        self.floors()
            .map(|f| {
                let mut ks = f.root.clone();
                for w in &f.wheels {
                    let mut b = w.body;
                    while let Some(p) = self.bodies[b as usize].parent {
                        let body = &self.bodies[b as usize];
                        ks.extend([body.coord, body.slide_coord].into_iter().flatten());
                        b = p;
                    }
                }
                ks
            })
            .collect()
    }

    /// Where each wheel's two rims are lowest now (model space), with the wheel's axis there:
    /// the points that can touch the floor. A wheel lying flat has none. (The wheels of every
    /// vehicle, the model's first.)
    pub fn floor_points(&self) -> Vec<(usize, DVec3, DVec3)> {
        let mut out = Vec::new();
        let mut first = 0;
        for f in self.floors() {
            out.extend(self.points_of(f).into_iter().map(|(wi, p, a)| (first + wi, p, a)));
            first += f.wheels.len();
        }
        out
    }

    /// [`Self::floor_points`] of one vehicle (its wheels' indices).
    fn points_of(&self, f: &Floor) -> Vec<(usize, DVec3, DVec3)> {
        let mut out = Vec::new();
        for (wi, w) in f.wheels.iter().enumerate() {
            let pose = &self.poses[w.body as usize];
            let (c, a) = (pose.transform_point3(w.centre), (pose.matrix3 * w.axis).normalize_or_zero());
            let Some(radial) = (DVec3::Y - a * a.y).try_normalize() else { continue };
            for s in [-1.0, 1.0] {
                out.push((wi, c + a * (s * w.half_width) + radial * w.radius, a));
            }
        }
        out
    }

    /// The floor's rows in island `ii`'s contact solve (none unless the root joint is in it): one
    /// set per rim point within reach of the floor.
    pub(crate) fn floor_contacts(&self, ii: usize) -> Vec<FloorContact> {
        let mut out = Vec::new();
        for f in self.floors() {
            if f.root.first().is_some_and(|&k| self.island_of.get(k) == Some(&ii)) {
                out.extend(self.contacts_of(f));
            }
        }
        out
    }

    /// One vehicle's floor rows: its wheels', and its path's.
    fn contacts_of(&self, f: &Floor) -> Vec<FloorContact> {
        let dt = if self.spring_dt > 0.0 { self.spring_dt } else { self.contact_dt };
        let mut out = Vec::new();
        for (wi, p, a) in self.points_of(f) {
            let gap = f.y - p.y;
            if gap > REACH {
                continue;
            }
            let jac = self.point_jacobian(f.wheels[wi].body, p);
            let row = |dir: DVec3, rhs: f64| {
                let mut coefs: Vec<(usize, f64)> = Vec::new();
                for &(k, j) in &jac {
                    add(&mut coefs, k, dir.dot(j));
                }
                coefs.retain(|(_, v)| v.abs() > 1e-12);
                Row { coefs, rhs }
            };
            // Rolling goes across the axis, level with the floor; the side grip along the axis.
            let forward = a.cross(DVec3::Y).normalize_or_zero();
            let side = DVec3::Y.cross(forward);
            let target = if gap >= 0.0 { gap / dt } else { -(-gap * PUSH_RATE).min(PUSH_MAX) };
            let grip = if f.wheels[wi].tyre { TYRE_GRIP } else { crate::contact::RUB };
            // On a path the rails hold a guided wheel sideways, not its grip.
            let across = if f.path.as_ref().is_some_and(|p| p.guided(wi)) { Row { coefs: Vec::new(), rhs: 0.0 } } else { row(side, 0.0) };
            out.push(FloorContact { normal: row(DVec3::Y, target), across: [row(forward, 0.0), across], grip });
        }
        out.extend(self.path_rows(f));
        out
    }

    /// Where each wheel set's guide is now (model space), and its line's nearest point to it
    /// (every vehicle's, the model's first).
    pub fn path_guides(&self) -> Vec<(DVec3, kb_connect::Near)> {
        self.floors()
            .filter_map(|f| f.path.as_ref())
            .flat_map(|path| {
                path.guides.iter().filter_map(|g| {
                    let p = self.poses[g.body as usize].transform_point3(g.point);
                    path.lines[g.line].nearest(p).map(|n| (p, n))
                })
            })
            .collect()
    }

    /// The path's rows: each guide may move across its line only as fast as brings it back on,
    /// and a square one's axle turn only as fast as brings it square (each two one-sided rows,
    /// one each way, that carry no grip).
    fn path_rows(&self, f: &Floor) -> Vec<FloorContact> {
        let Some(path) = f.path.as_ref() else { return Vec::new() };
        let mut out = Vec::new();
        let none = || Row { coefs: Vec::new(), rhs: 0.0 };
        let mut pair = |mut coefs: Vec<(usize, f64)>, target: f64| {
            coefs.retain(|(_, v)| v.abs() > 1e-12);
            let neg = coefs.iter().map(|&(k, v)| (k, -v)).collect();
            out.push(FloorContact { normal: Row { coefs, rhs: target }, across: [none(), none()], grip: 0.0 });
            out.push(FloorContact { normal: Row { coefs: neg, rhs: -target }, across: [none(), none()], grip: 0.0 });
        };
        let along = |coefs: &mut Vec<(usize, f64)>, jac: &[(usize, DVec3)], dir: DVec3, sign: f64| {
            for &(k, j) in jac {
                add(coefs, k, sign * dir.dot(j));
            }
        };
        for g in &path.guides {
            let pose = &self.poses[g.body as usize];
            let p = pose.transform_point3(g.point);
            let Some(near) = path.lines[g.line].nearest(p) else { continue };
            let n = DVec3::Y.cross(near.tangent).normalize_or_zero();
            let off = (DVec3::new(p.x, 0.0, p.z) - near.point).dot(n);
            let jac = self.point_jacobian(g.body, p);
            let mut coefs = Vec::new();
            along(&mut coefs, &jac, n, 1.0);
            pair(coefs, -(off * PATH_RATE).clamp(-PATH_MAX, PATH_MAX));
            if !g.square {
                continue;
            }
            // A point along the axle from its middle moves along the line as fast as turns the
            // axle square across it.
            let Some(a) = (pose.matrix3 * g.axle).with_y(0.0).try_normalize() else { continue };
            let e = a.dot(near.tangent);
            let mut coefs = Vec::new();
            along(&mut coefs, &self.point_jacobian(g.body, p + a * SQUARE_ARM), near.tangent, 1.0);
            along(&mut coefs, &jac, near.tangent, -1.0);
            pair(coefs, -(e * SQUARE_ARM * PATH_RATE).clamp(-PATH_MAX, PATH_MAX));
        }
        out
    }
}
