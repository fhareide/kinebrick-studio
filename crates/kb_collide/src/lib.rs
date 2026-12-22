//! Interference check (S08 §8): finds moving parts that pass through other parts of the model.
//! A diagnostic, not physics: "this crank hits the frame at 140°".
//!
//! - **Proxies** are the parts' triangle meshes (the caller passes the Low LOD bake), with every
//!   vertex moved [`INSET`] LDU inwards along its normal. Parts that merely touch (beams pinned
//!   face to face) therefore never count; only a real overlap of about twice the inset does.
//! - **Pairs** are tested only when they can collide anew: different bodies, not joined or meshing
//!   (the caller passes those as `skip`), with their relative pose changed since rest, and not
//!   already intersecting at rest (the **baseline**, found lazily per pair).
//! - **Broadphase:** a grid of rest AABBs for everything, plus a grid of the moving parts per
//!   check. The narrow phase is parry's TriMesh–TriMesh intersection test, run in parallel.
//! - **Hulls** (plan `sim-engine.md`, SE8): a part whose mesh fills its convex hull but for
//!   its holes for pins and axles and what a ball as thick as an axle bridges (a beam, an axle,
//!   a thin liftarm) also has that hull as a shape, unless its maker says no
//!   ([`Proxy::without_hull`]: gears). Where
//!   two such parts are measured against each other ([`World::touch`], [`World::contacts`]) the
//!   hulls are: their distance and normal are exact and cheap at any range, where two meshes'
//!   nearest triangles give a slanted normal for parts passing each other. Found on first use.

use glam::{DAffine3, DMat3, DQuat, DVec3};
use parry3d_f64::math as pm;
use parry3d_f64::query::PointQuery;
use parry3d_f64::shape::{ConvexPolyhedron, Shape, TriMesh};
use rayon::prelude::*;
use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Mutex, OnceLock};

/// How far proxies are shrunk along their normals (LDU).
pub const INSET: f64 = 0.5;
/// Contact points of one pair this close together (LDU) count as one place they touch.
const SPREAD: f64 = 2.0;
/// Contact points overlapping deeper than this (LDU) come from crossing triangles.
const OVERLAP_NOISE: f64 = 0.05;
/// Contact points at least this far apart (LDU) take their normal from the line between them.
const CLEAR_GAP: f64 = 0.05;
/// Normals this close (cosine) belong to one face of contact.
const SAME_FACE: f64 = 0.9;
/// Pushes out of one part per [`World::push_out`] call.
const PUSHES: usize = 4;
/// A ball of this radius (LDU: an axle's, a little over a pin's) rolled over a part's hull must
/// meet the part before it is [`HULL_NEAR`] into the hull, for the hull to stand for the part:
/// it bridges an axle's grooves and the pockets between a beam's holes, and falls into the gap
/// between a gear's teeth, the band between a bush's flange and its other end, the inside of a
/// bent beam or a frame.
const HULL_BALL: f64 = 8.0;
const HULL_NEAR: f64 = 1.0;
/// Within this of the axis of one of the part's holes for a pin or an axle (LDU: the hole's rim
/// has radius 6.9, shrunk), the hull is not checked: nothing but what is joined there goes in.
const HULL_HOLE: f64 = 7.5;
/// The share of the hull's surface that may be open otherwise.
const HULL_OPEN: f64 = 0.02;
/// Points the hull's surface is sampled at, about.
const HULL_SAMPLES: f64 = 3000.0;
/// Grid cell size for the broadphase (LDU).
const CELL: f64 = 80.0;
/// Parts spanning more cells than this are tested against every moving part instead.
const MAX_CELLS: usize = 512;
/// How far (LDU) a moving part's box may go before the static parts near it are gathered again
/// ([`World::candidates`]).
const NEAR_SLACK: f64 = 16.0;

/// A part's collision proxy in part space.
#[derive(Debug)]
pub struct Proxy {
    mesh: TriMesh,
    lo: DVec3,
    hi: DVec3,
    /// Each triangle's outward normal (part space), from the vertex normals it was built with
    /// (its winding may run either way).
    out: Vec<DVec3>,
    /// Its convex hull, if the mesh fills it ([`Proxy::hull`]).
    hull: OnceLock<Option<ConvexPolyhedron>>,
    /// The axes of its holes for pins and axles (a point and the unit direction, part space).
    holes: Vec<(DVec3, DVec3)>,
}

impl Proxy {
    /// Builds a proxy from a triangle mesh (`normals` per vertex, pointing out), shrunk by `inset`.
    /// `None` for a mesh without triangles.
    pub fn new(positions: &[[f32; 3]], normals: &[[f32; 3]], indices: &[u32], inset: f64) -> Option<Self> {
        Self::transformed(positions, normals, indices, inset, &DAffine3::IDENTITY)
    }

    /// Like [`Proxy::new`], with the vertices placed by `xf` first (for mirrored or scaled parts).
    pub fn transformed(positions: &[[f32; 3]], normals: &[[f32; 3]], indices: &[u32], inset: f64, xf: &DAffine3) -> Option<Self> {
        if indices.len() < 3 || positions.is_empty() {
            return None;
        }
        // Smooth the normals over coincident positions, so creases move inward as one corner.
        let key = |p: DVec3| ((p.x * 100.0).round() as i64, (p.y * 100.0).round() as i64, (p.z * 100.0).round() as i64);
        let normal_m = xf.matrix3.inverse().transpose();
        let placed: Vec<DVec3> = positions.iter().map(|p| xf.transform_point3(DVec3::from(p.map(f64::from)))).collect();
        let mut sum: HashMap<(i64, i64, i64), DVec3> = HashMap::new();
        for (p, n) in placed.iter().zip(normals) {
            let mut n = (normal_m * DVec3::from(n.map(f64::from))).normalize_or_zero();
            if xf.matrix3.determinant() < 0.0 {
                n = -n; // a mirror flips the winding, and with it which side is out
            }
            *sum.entry(key(*p)).or_default() += n;
        }
        let vertices: Vec<pm::Vector> = placed
            .iter()
            .map(|p| {
                let n = sum[&key(*p)].normalize_or_zero();
                let q = *p - n * inset;
                pm::Vector::new(q.x, q.y, q.z)
            })
            .collect();
        let tris: Vec<[u32; 3]> =
            indices.as_chunks::<3>().0.iter().filter(|t| t.iter().all(|&i| (i as usize) < vertices.len())).copied().collect();
        let (mut lo, mut hi) = (DVec3::MAX, DVec3::MIN);
        for v in &vertices {
            let v = DVec3::new(v.x, v.y, v.z);
            lo = lo.min(v);
            hi = hi.max(v);
        }
        // Each triangle's normal, turned to agree with its vertices' (outward) normals.
        let out: Vec<DVec3> = tris
            .iter()
            .map(|t| {
                let v = |i: u32| {
                    let q = vertices[i as usize];
                    DVec3::new(q.x, q.y, q.z)
                };
                let n = (v(t[1]) - v(t[0])).cross(v(t[2]) - v(t[0])).normalize_or_zero();
                let given: DVec3 = t.iter().map(|&i| sum[&key(placed[i as usize])]).sum();
                if n.dot(given) < 0.0 { -n } else { n }
            })
            .collect();
        let mesh = TriMesh::new(vertices, tris).ok()?;
        Some(Self { mesh, lo, hi, out, hull: OnceLock::new(), holes: Vec::new() })
    }

    /// This proxy with the axes of its holes for pins and axles (a point and the direction, in
    /// the proxy's space): the hull may close them.
    pub fn with_holes(self, holes: Vec<(DVec3, DVec3)>) -> Self {
        Self { holes: holes.into_iter().filter_map(|(o, a)| Some((o, a.try_normalize()?))).collect(), hull: OnceLock::new(), ..self }
    }

    /// This proxy, never measured by its hull: a part whose narrow openings matter (a gear's
    /// tooth gaps, which a pawl sits in).
    pub fn without_hull(self) -> Self {
        Self { hull: OnceLock::from(None), ..self }
    }

    /// The part's convex hull as a shape, if its mesh fills it but for narrow openings (module
    /// docs, *Hulls*). Worked out once.
    pub fn hull(&self) -> Option<&ConvexPolyhedron> {
        self.hull.get_or_init(|| self.find_hull()).as_ref()
    }

    fn find_hull(&self) -> Option<ConvexPolyhedron> {
        let (points, tris) = parry3d_f64::transformation::try_convex_hull(self.mesh.vertices()).ok()?;
        let v = |i: u32| {
            let p = points[i as usize];
            DVec3::new(p.x, p.y, p.z)
        };
        let centre = points.iter().map(|p| DVec3::new(p.x, p.y, p.z)).sum::<DVec3>() / points.len() as f64;
        let area: f64 = tris.iter().map(|t| 0.5 * (v(t[1]) - v(t[0])).cross(v(t[2]) - v(t[0])).length()).sum();
        if area <= 0.0 {
            return None;
        }
        // The hull's surface, sampled: a ball rolled over it sinks in nowhere, but over the
        // part's own holes.
        let step = (area / HULL_SAMPLES).sqrt().max(2.5);
        let mut open = 0.0;
        for t in &tris {
            let (a, b, c) = (v(t[0]), v(t[1]), v(t[2]));
            let cross = (b - a).cross(c - a);
            let tri_area = 0.5 * cross.length();
            let Some(mut n) = cross.try_normalize() else { continue };
            if n.dot(a - centre) < 0.0 {
                n = -n;
            }
            // As many points as the triangle's area asks (a hull's faces are fans of slivers),
            // spread evenly over it.
            let k = ((tri_area / (step * step)).ceil() as usize).clamp(1, 4096);
            let share = tri_area / k as f64;
            for i in 0..k {
                let (mut u, mut w) = ((0.5 + i as f64 * 0.754_877_666_2).fract(), (0.5 + i as f64 * 0.569_840_291_0).fract());
                if u + w > 1.0 {
                    (u, w) = (1.0 - u, 1.0 - w);
                }
                let p = a + (b - a) * u + (c - a) * w;
                let ball = p + n * (HULL_BALL - HULL_NEAR);
                let held = self.mesh.distance_to_local_point(pm::Vector::new(ball.x, ball.y, ball.z), false) <= HULL_BALL;
                let hole = || self.holes.iter().any(|&(o, axis)| ((p - o) - axis * (p - o).dot(axis)).length() <= HULL_HOLE);
                if !held && !hole() {
                    open += share;
                }
            }
        }
        if open > HULL_OPEN * area {
            return None;
        }
        ConvexPolyhedron::from_convex_mesh(points, &tris)
    }

    /// A closed axis-aligned box from `lo` to `hi` (part space), shrunk by `inset`: tests and
    /// simple obstacles.
    pub fn cuboid(lo: [f32; 3], hi: [f32; 3], inset: f64) -> Self {
        Self::cuboids(&[(lo, hi)], inset)
    }

    /// Several closed boxes as one shape (they may overlap: an L, a comb), shrunk by `inset`.
    pub fn cuboids(boxes: &[([f32; 3], [f32; 3])], inset: f64) -> Self {
        let (mut pos, mut nrm, mut idx) = (Vec::new(), Vec::new(), Vec::new());
        for &(lo, hi) in boxes {
            Self::push_box(lo, hi, &mut pos, &mut nrm, &mut idx);
        }
        Self::new(&pos, &nrm, &idx, inset).expect("a box has triangles")
    }

    fn push_box(lo: [f32; 3], hi: [f32; 3], pos: &mut Vec<[f32; 3]>, nrm: &mut Vec<[f32; 3]>, idx: &mut Vec<u32>) {
        let c = |x: usize, y: usize, z: usize| [[lo[0], hi[0]][x], [lo[1], hi[1]][y], [lo[2], hi[2]][z]];
        let faces: [([[usize; 3]; 4], [f32; 3]); 6] = [
            ([[0, 0, 0], [0, 1, 0], [0, 1, 1], [0, 0, 1]], [-1.0, 0.0, 0.0]),
            ([[1, 0, 0], [1, 0, 1], [1, 1, 1], [1, 1, 0]], [1.0, 0.0, 0.0]),
            ([[0, 0, 0], [0, 0, 1], [1, 0, 1], [1, 0, 0]], [0.0, -1.0, 0.0]),
            ([[0, 1, 0], [1, 1, 0], [1, 1, 1], [0, 1, 1]], [0.0, 1.0, 0.0]),
            ([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]], [0.0, 0.0, -1.0]),
            ([[0, 0, 1], [0, 1, 1], [1, 1, 1], [1, 0, 1]], [0.0, 0.0, 1.0]),
        ];
        for (quad, n) in faces {
            let base = pos.len() as u32;
            for v in quad {
                pos.push(c(v[0], v[1], v[2]));
                nrm.push(n);
            }
            idx.extend([base, base + 1, base + 2, base, base + 2, base + 3]);
        }
    }
}

/// Where two proxies touch or come closest: a point on each (model space) and the direction from
/// the first towards the second.
#[derive(Debug, Clone, Copy)]
pub struct Touch {
    pub point_a: DVec3,
    pub point_b: DVec3,
    pub normal: DVec3,
    /// Distance apart (LDU; negative: overlapping by that much).
    pub dist: f64,
}

/// One part to check: its proxy, model-space placement, and the body that moves it.
#[derive(Debug, Clone)]
pub struct Item {
    pub proxy: Arc<Proxy>,
    pub xform: DAffine3,
    pub body: u32,
}

/// A rigid placement (rotation + translation) of a proxy, or the proxy was baked in model space.
#[derive(Debug, Clone)]
struct Placed {
    proxy: Arc<Proxy>,
    /// Rest placement: rigid, or identity for a baked proxy.
    rest: DAffine3,
}

/// Item pairs to test again and again at different poses ([`World::first_intersecting`]): each
/// item is placed once per test, however many pairs it is in.
#[derive(Debug, Clone, Default)]
pub struct Pairs {
    /// The pairs, in the order they are tried.
    pairs: Vec<(u32, u32)>,
    /// The items they name, each once, and each pair's two places in it.
    items: Vec<u32>,
    slots: Vec<(usize, usize)>,
}

impl Pairs {
    pub fn new(pairs: &[(u32, u32)]) -> Self {
        let mut items: Vec<u32> = pairs.iter().flat_map(|&(a, b)| [a, b]).collect();
        items.sort_unstable();
        items.dedup();
        let slot = |i: u32| items.binary_search(&i).expect("listed");
        let slots = pairs.iter().map(|&(a, b)| (slot(a), slot(b))).collect();
        Self { pairs: pairs.to_vec(), items, slots }
    }

    pub fn is_empty(&self) -> bool {
        self.pairs.is_empty()
    }
}

/// The parts of a model and what may not be reported.
#[derive(Debug)]
pub struct World {
    items: Vec<Placed>,
    body: Vec<u32>,
    skip: HashSet<(u32, u32)>,
    grid: HashMap<(i32, i32, i32), Vec<u32>>,
    big: Vec<u32>,
    /// How deep each pair's proxies overlap at rest (LDU; 0: apart), found lazily.
    baseline: Mutex<HashMap<(u32, u32), f64, PairHash>>,
    /// Whether each pair's hulls are clear of each other at rest, found lazily.
    hull_rest: Mutex<HashMap<(u32, u32), bool, PairHash>>,
    /// Whether each item has a hull ([`Proxy::hull`]): 0 not asked yet, 1 none, 2 one. (Read
    /// here, the searches need not reach into every part's proxy.)
    has_hull: Vec<std::sync::atomic::AtomicU8>,
    /// Each item's box where it is built ([`World::rest_box`]).
    rest_boxes: Vec<Aabb>,
    /// For each moving item, the region it last gathered static parts in, and the parts (from
    /// the rest grid) whose rest boxes reach into it: a part moves a little each step, and asks
    /// the grid again only once its box leaves the region.
    near_static: Mutex<Vec<Option<Near>>>,
}

/// A quick hash for the maps of item pairs the searches ask hundreds of thousands of times a
/// second (the default hash guards against chosen keys, which item numbers are not).
#[derive(Default, Clone, Copy)]
struct PairHash;

impl std::hash::BuildHasher for PairHash {
    type Hasher = PairHasher;
    fn build_hasher(&self) -> PairHasher {
        PairHasher(0)
    }
}

struct PairHasher(u64);

impl std::hash::Hasher for PairHasher {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, bytes: &[u8]) {
        bytes.iter().for_each(|&b| self.write_u64(u64::from(b)));
    }
    fn write_u32(&mut self, v: u32) {
        self.write_u64(u64::from(v));
    }
    fn write_u64(&mut self, v: u64) {
        self.0 = (self.0.rotate_left(5) ^ v).wrapping_mul(0x517c_c1b7_2722_0a95);
    }
}

/// An axis-aligned box: its low and high corners.
type Aabb = (DVec3, DVec3);

/// A moving item's region and the static items whose rest boxes reach into it, with those boxes
/// ([`World::candidates`]).
type Near = (Aabb, Vec<(u32, Aabb)>);

fn is_rigid(m: &DMat3) -> bool {
    let ortho = m.x_axis.dot(m.y_axis).abs() < 1e-6 && m.y_axis.dot(m.z_axis).abs() < 1e-6 && m.x_axis.dot(m.z_axis).abs() < 1e-6;
    let unit = [m.x_axis, m.y_axis, m.z_axis].iter().all(|c| (c.length() - 1.0).abs() < 1e-6);
    ortho && unit && m.determinant() > 0.0
}

fn pose(xf: &DAffine3) -> pm::Pose {
    let q = DQuat::from_mat3(&xf.matrix3).normalize();
    let t = xf.translation;
    pm::Pose::from_parts(pm::Vector::new(t.x, t.y, t.z), pm::Rotation::from_xyzw(q.x, q.y, q.z, q.w))
}

fn cell_of(p: DVec3) -> (i32, i32, i32) {
    ((p.x / CELL).floor() as i32, (p.y / CELL).floor() as i32, (p.z / CELL).floor() as i32)
}

/// World AABB of a part-space box placed by `xf`.
fn world_box(lo: DVec3, hi: DVec3, xf: &DAffine3) -> (DVec3, DVec3) {
    let c = xf.transform_point3((lo + hi) * 0.5);
    let e = (hi - lo) * 0.5;
    let m = xf.matrix3;
    let ext = DVec3::new(
        m.x_axis.x.abs() * e.x + m.y_axis.x.abs() * e.y + m.z_axis.x.abs() * e.z,
        m.x_axis.y.abs() * e.x + m.y_axis.y.abs() * e.y + m.z_axis.y.abs() * e.z,
        m.x_axis.z.abs() * e.x + m.y_axis.z.abs() * e.y + m.z_axis.z.abs() * e.z,
    );
    (c - ext, c + ext)
}

fn overlap(a: (DVec3, DVec3), b: (DVec3, DVec3)) -> bool {
    a.0.cmple(b.1).all() && b.0.cmple(a.1).all()
}

/// Calls `f` for every grid cell a box covers; false if it covers too many.
fn cells(b: (DVec3, DVec3), mut f: impl FnMut((i32, i32, i32))) -> bool {
    let (c0, c1) = (cell_of(b.0), cell_of(b.1));
    let n = (c1.0 - c0.0 + 1) as usize * (c1.1 - c0.1 + 1) as usize * (c1.2 - c0.2 + 1) as usize;
    if n > MAX_CELLS {
        return false;
    }
    for x in c0.0..=c1.0 {
        for y in c0.1..=c1.1 {
            for z in c0.2..=c1.2 {
                f((x, y, z));
            }
        }
    }
    true
}

impl World {
    /// `skip`: item pairs that touch by design (joined parts, meshing gears).
    pub fn new(
        items: Vec<Item>,
        skip: impl IntoIterator<Item = (u32, u32)>,
        bake: &(dyn Fn(usize, &DAffine3) -> Option<Arc<Proxy>> + Sync),
    ) -> Self {
        let body: Vec<u32> = items.iter().map(|it| it.body).collect();
        let placed: Vec<Placed> = items
            .into_par_iter()
            .enumerate()
            .map(|(i, it)| {
                if is_rigid(&it.xform.matrix3) {
                    Placed { proxy: it.proxy, rest: it.xform }
                } else {
                    // Mirrored or scaled placements get a model-space proxy of their own.
                    match bake(i, &it.xform) {
                        Some(proxy) => Placed { proxy, rest: DAffine3::IDENTITY },
                        None => Placed { proxy: it.proxy, rest: DAffine3::from_translation(it.xform.translation) },
                    }
                }
            })
            .collect();
        let mut grid: HashMap<(i32, i32, i32), Vec<u32>> = HashMap::new();
        let mut big = Vec::new();
        for (i, p) in placed.iter().enumerate() {
            let b = world_box(p.proxy.lo, p.proxy.hi, &p.rest);
            if !cells(b, |c| grid.entry(c).or_default().push(i as u32)) {
                big.push(i as u32);
            }
        }
        let skip = skip.into_iter().map(|(a, b)| (a.min(b), a.max(b))).collect();
        let near_static = Mutex::new(vec![None; placed.len()]);
        let has_hull = (0..placed.len()).map(|_| std::sync::atomic::AtomicU8::new(0)).collect();
        let rest_boxes = placed.iter().map(|p| world_box(p.proxy.lo, p.proxy.hi, &p.rest)).collect();
        Self {
            items: placed,
            body,
            skip,
            grid,
            big,
            baseline: Mutex::new(HashMap::default()),
            hull_rest: Mutex::new(HashMap::default()),
            has_hull,
            rest_boxes,
            near_static,
        }
    }

    /// True if items `a` and `b` are close at rest (their rest boxes overlap): a collision between
    /// them often means a connection the graph did not recognize.
    pub fn close_at_rest(&self, a: u32, b: u32) -> bool {
        let (pa, pb) = (&self.items[a as usize], &self.items[b as usize]);
        overlap(world_box(pa.proxy.lo, pa.proxy.hi, &pa.rest), world_box(pb.proxy.lo, pb.proxy.hi, &pb.rest))
    }

    pub fn len(&self) -> usize {
        self.items.len()
    }

    /// Pairs of items of different bodies that intersect where they are built (not skipped).
    pub fn overlapping_at_rest(&self) -> Vec<(u32, u32)> {
        self.overlapping(false)
    }

    /// Pairs of items that intersect where they are built (not skipped), whatever their bodies:
    /// two parts of one rigid frame cutting into each other too (the overlap check in Build).
    pub fn overlapping_parts_at_rest(&self) -> Vec<(u32, u32)> {
        self.overlapping(true)
    }

    fn overlapping(&self, same_body: bool) -> Vec<(u32, u32)> {
        let mut pairs: HashSet<(u32, u32)> = HashSet::new();
        for v in self.grid.values() {
            for (x, &a) in v.iter().enumerate() {
                for &b in &v[x + 1..] {
                    pairs.insert((a.min(b), a.max(b)));
                }
            }
        }
        for &a in &self.big {
            for b in 0..self.items.len() as u32 {
                if a != b {
                    pairs.insert((a.min(b), a.max(b)));
                }
            }
        }
        let mut out: Vec<(u32, u32)> = pairs
            .into_iter()
            .filter(|&(a, b)| (same_body || self.body[a as usize] != self.body[b as usize]) && !self.skip.contains(&(a, b)))
            .filter(|&(a, b)| overlap(self.rest_box(a), self.rest_box(b)))
            .filter(|&(a, b)| self.intersects(a as usize, b as usize, &self.items[a as usize].rest, &self.items[b as usize].rest))
            .collect();
        out.sort_unstable();
        out
    }

    /// Item `i`'s box where it is built (its body at rest), in model space.
    pub fn rest_box(&self, i: u32) -> (DVec3, DVec3) {
        self.rest_boxes[i as usize]
    }

    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }

    fn placement(&self, i: usize, body_poses: &[DAffine3]) -> DAffine3 {
        body_poses[self.body[i] as usize] * self.items[i].rest
    }

    /// How deep items `a` and `b` cut into each other where they are built (LDU; 0: apart or
    /// only touching): how far one would have to move to clear the other.
    pub fn rest_depth(&self, a: u32, b: u32) -> f64 {
        let (a, b) = (a as usize, b as usize);
        let (pa, pb) = (pose(&self.items[a].rest), pose(&self.items[b].rest));
        let (sa, sb) = self.shapes(a, b);
        parry3d_f64::query::contact(&pa, sa, &pb, sb, 0.0).ok().flatten().map_or(0.0, |c| (-c.dist).max(0.0))
    }

    /// The body that moves item `i`.
    pub fn body(&self, i: u32) -> u32 {
        self.body[i as usize]
    }

    /// Whether item `i` has a hull to be measured by.
    pub fn has_hull(&self, i: u32) -> bool {
        use std::sync::atomic::Ordering::Relaxed;
        match self.has_hull[i as usize].load(Relaxed) {
            0 => {
                let has = self.items[i as usize].proxy.hull().is_some();
                self.has_hull[i as usize].store(if has { 2 } else { 1 }, Relaxed);
                has
            }
            v => v == 2,
        }
    }

    /// Whether items `a` and `b` are measured by their hulls: both fill theirs, and the hulls
    /// are clear of each other where the parts are built. (Parts built into each other's hulls,
    /// a pin in a hole no joint was found for, are measured as meshes, as before.)
    pub fn hulled(&self, a: u32, b: u32) -> bool {
        let (a, b) = (a.min(b), a.max(b));
        if !self.has_hull(a) || !self.has_hull(b) {
            return false;
        }
        // Boxes apart at rest: so are the hulls inside them (most pairs, asked without the map).
        if !overlap(self.rest_box(a), self.rest_box(b)) {
            return true;
        }
        let (ia, ib) = (&self.items[a as usize], &self.items[b as usize]);
        let (Some(ha), Some(hb)) = (ia.proxy.hull(), ib.proxy.hull()) else { return false };
        let known = self.hull_rest.lock().expect("poisoned").get(&(a, b)).copied();
        known.unwrap_or_else(|| {
            let clear = parry3d_f64::query::intersection_test(&pose(&ia.rest), ha, &pose(&ib.rest), hb).is_ok_and(|r| !r.intersecting);
            self.hull_rest.lock().expect("poisoned").insert((a, b), clear);
            clear
        })
    }

    /// The shapes items `a` and `b` are measured against each other by: their hulls
    /// ([`World::hulled`]), else their meshes.
    fn shapes(&self, a: usize, b: usize) -> (&dyn Shape, &dyn Shape) {
        match (self.items[a].proxy.hull(), self.items[b].proxy.hull()) {
            (Some(x), Some(y)) if self.hulled(a as u32, b as u32) => (x, y),
            _ => (&self.items[a].proxy.mesh, &self.items[b].proxy.mesh),
        }
    }

    /// Whether items `a` and `b` intersect at `body_poses`.
    pub fn intersecting(&self, a: u32, b: u32, body_poses: &[DAffine3]) -> bool {
        let (a, b) = (a as usize, b as usize);
        let (pa, pb) = (self.placement(a, body_poses), self.placement(b, body_poses));
        // Boxes apart: the meshes are too (and the mesh test is the costly part of measuring cams).
        let (ia, ib) = (&self.items[a].proxy, &self.items[b].proxy);
        overlap(world_box(ia.lo, ia.hi, &pa), world_box(ib.lo, ib.hi, &pb)) && self.intersects(a, b, &pa, &pb)
    }

    /// The first of `pairs` whose items intersect at `body_poses`, as [`World::intersecting`]
    /// would find going through them in order, placing each of their items once.
    pub fn first_intersecting(&self, pairs: &Pairs, body_poses: &[DAffine3]) -> Option<(u32, u32)> {
        let placed: Vec<(DAffine3, (DVec3, DVec3))> = pairs
            .items
            .iter()
            .map(|&i| {
                let p = self.placement(i as usize, body_poses);
                let x = &self.items[i as usize].proxy;
                (p, world_box(x.lo, x.hi, &p))
            })
            .collect();
        pairs.slots.iter().zip(&pairs.pairs).find_map(|(&(sa, sb), &(a, b))| {
            let ((pa, ba), (pb, bb)) = (&placed[sa], &placed[sb]);
            (overlap(*ba, *bb) && self.intersects(a as usize, b as usize, pa, pb)).then_some((a, b))
        })
    }

    /// Where items `a` and `b` touch at `body_poses`, if they are within `prediction` LDU of each
    /// other. Most telling while they are apart: overlapping triangles give no clear normal.
    pub fn touch(&self, a: u32, b: u32, body_poses: &[DAffine3], prediction: f64) -> Option<Touch> {
        let (a, b) = (a as usize, b as usize);
        let (pa, pb) = (pose(&self.placement(a, body_poses)), pose(&self.placement(b, body_poses)));
        let (sa, sb) = self.shapes(a, b);
        let c = parry3d_f64::query::contact(&pa, sa, &pb, sb, prediction).ok()??;
        let v = |p: pm::Vector| DVec3::new(p.x, p.y, p.z);
        Some(Touch { point_a: v(c.point1), point_b: v(c.point2), normal: v(c.normal1), dist: c.dist })
    }

    /// Every place items `a` and `b` touch at `body_poses` (within `prediction` LDU), as at most
    /// `most` points spread over where they touch: the closest first, then each the farthest from
    /// those already kept. A pin resting across a beam gives one; a lever lying along a catch, or
    /// a pawl touching both flanks of a gap, several.
    pub fn contacts(&self, a: u32, b: u32, body_poses: &[DAffine3], prediction: f64, most: usize) -> Vec<Touch> {
        use parry3d_f64::query::{DefaultQueryDispatcher, PersistentQueryDispatcher};
        let (a, b) = (a as usize, b as usize);
        let (xa, xb) = (self.placement(a, body_poses), self.placement(b, body_poses));
        let rel = pose(&(xa.inverse() * xb));
        let mut manifolds: Vec<parry3d_f64::query::ContactManifold<(), ()>> = Vec::new();
        let mut workspace = None;
        let (sa, sb) = self.shapes(a, b);
        if DefaultQueryDispatcher.contact_manifolds(&rel, sa, sb, prediction, &mut manifolds, &mut workspace).is_err() {
            return self.touch(a as u32, b as u32, body_poses, prediction).into_iter().collect();
        }
        let v = |p: pm::Vector| DVec3::new(p.x, p.y, p.z);
        let mut all: Vec<Touch> = Vec::new();
        for m in &manifolds {
            let normal = xa.matrix3.mul_vec3(v(m.local_n1)).normalize_or_zero();
            if normal == DVec3::ZERO {
                continue;
            }
            for c in m.points.iter().filter(|c| c.dist <= prediction) {
                let point_a = xa.transform_point3(v(c.local_p1));
                let point_b = xb.transform_point3(v(c.local_p2));
                // Apart, the line between the closest points is the normal (a triangle's own
                // normal at an edge or corner can point anywhere).
                let normal = if c.dist > CLEAR_GAP { (point_b - point_a).normalize_or(normal) } else { normal };
                all.push(Touch { point_a, point_b, normal, dist: c.dist });
            }
        }
        // One normal for the pair: the way its closest points face (the line between them, when
        // apart). The other points only steady a part lying along another against rocking; a
        // point whose own normal disagrees is an edge's noise, or a second face the next step
        // finds if it comes closest.
        let Some(main) = self.touch(a as u32, b as u32, body_poses, prediction) else { return Vec::new() };
        let normal = if main.dist > CLEAR_GAP { (main.point_b - main.point_a).normalize_or(main.normal) } else { main.normal };
        let main = Touch { normal, ..main };
        // A point each part's shape cannot hold (a manifold of the other way round) is no contact.
        let inside = |i: usize, xf: &DAffine3, p: DVec3| {
            let (lo, hi) = world_box(self.items[i].proxy.lo, self.items[i].proxy.hi, xf);
            (lo - DVec3::splat(prediction)).cmple(p).all() && p.cmple(hi + DVec3::splat(prediction)).all()
        };
        all.retain(|t| {
            t.dist > -OVERLAP_NOISE
                && t.normal.dot(normal) >= SAME_FACE
                && inside(a, &xa, t.point_a)
                && inside(b, &xb, t.point_b)
                && t.point_a.distance(t.point_b) <= t.dist.abs() + prediction
        });
        let mut kept: Vec<Touch> = vec![main];
        while kept.len() < most {
            let far = all
                .iter()
                .map(|t| (t, kept.iter().map(|k| k.point_a.distance(t.point_a)).fold(f64::INFINITY, f64::min)))
                .filter(|&(_, d)| d > SPREAD)
                .max_by(|x, y| x.1.total_cmp(&y.1));
            match far {
                Some((t, _)) => kept.push(Touch { normal, ..*t }),
                None => break,
            }
        }
        kept
    }

    fn intersects(&self, a: usize, b: usize, pa: &DAffine3, pb: &DAffine3) -> bool {
        parry3d_f64::query::intersection_test(&pose(pa), &self.items[a].proxy.mesh, &pose(pb), &self.items[b].proxy.mesh)
            .is_ok_and(|r| r.intersecting)
    }

    /// The first item, where the items rest, that `proxy` placed rigidly at `xf` cuts into, other
    /// than those `ignore` names: what a part being placed in the editor would overlap. (As for
    /// [`World::check`], it is the surfaces that must cross: a part wholly inside another is not
    /// found.)
    pub fn first_hit(&self, proxy: &Proxy, xf: &DAffine3, ignore: &dyn Fn(u32) -> bool) -> Option<u32> {
        let b = world_box(proxy.lo, proxy.hi, xf);
        let mut near: Vec<u32> = Vec::new();
        if !cells(b, |c| near.extend(self.grid.get(&c).into_iter().flatten())) {
            near = (0..self.items.len() as u32).collect();
        }
        near.extend(&self.big);
        near.sort_unstable();
        near.dedup();
        let at = pose(xf);
        near.into_iter().filter(|&i| !ignore(i)).find(|&i| {
            let it = &self.items[i as usize];
            overlap(b, world_box(it.proxy.lo, it.proxy.hi, &it.rest))
                && parry3d_f64::query::intersection_test(&at, &proxy.mesh, &pose(&it.rest), &it.proxy.mesh).is_ok_and(|r| r.intersecting)
        })
    }

    /// The items whose boxes at `body_poses` reach into the box `lo`..`hi` (model space).
    pub fn near(&self, lo: DVec3, hi: DVec3, body_poses: &[DAffine3]) -> Vec<u32> {
        (0..self.items.len())
            .filter(|&i| {
                let it = &self.items[i];
                overlap((lo, hi), world_box(it.proxy.lo, it.proxy.hi, &self.placement(i, body_poses)))
            })
            .map(|i| i as u32)
            .collect()
    }

    /// How far along the ray from `from` along unit `dir` (model space) the first item at
    /// `body_poses` is, other than those `ignore` names, within `range` (LDU): what a sensor's
    /// eye sees. The proxies are shrunk by [`INSET`], so the distance is that much long.
    pub fn cast_ray(&self, from: DVec3, dir: DVec3, range: f64, body_poses: &[DAffine3], ignore: &dyn Fn(u32) -> bool) -> Option<f64> {
        self.cast_ray_hit(from, dir, range, body_poses, ignore).map(|(t, _)| t)
    }

    /// [`World::cast_ray`], with the item it meets.
    pub fn cast_ray_hit(
        &self,
        from: DVec3,
        dir: DVec3,
        range: f64,
        body_poses: &[DAffine3],
        ignore: &dyn Fn(u32) -> bool,
    ) -> Option<(f64, u32)> {
        use parry3d_f64::query::{Ray, RayCast};
        let to = from + dir * range;
        let mut best: Option<(f64, u32)> = None;
        for i in self.near(from.min(to), from.max(to), body_poses) {
            if ignore(i) {
                continue;
            }
            let inv = self.placement(i as usize, body_poses).inverse();
            let (o, d) = (inv.transform_point3(from), inv.transform_vector3(dir));
            let ray = Ray::new(pm::Vector::new(o.x, o.y, o.z), pm::Vector::new(d.x, d.y, d.z));
            let most = best.map_or(range, |b| b.0);
            if let Some(t) = self.items[i as usize].proxy.mesh.cast_local_ray(&ray, most, true) {
                best = Some((t, i));
            }
        }
        best
    }

    /// A ball of radius `r` at `p` (model space) moved out of items `items` at `body_poses`: from
    /// each it is in or within `r` of, it goes to `r` outside its nearest surface (the side that
    /// surface faces decides which is out). A flexible part's path is kept out of parts this way.
    pub fn push_out(&self, p: DVec3, r: f64, items: &[u32], body_poses: &[DAffine3]) -> DVec3 {
        use parry3d_f64::query::PointQuery;
        let mut p = p;
        // A part with faces inside it (a tank's inner walls) may take a few pushes to leave.
        for &i in items.iter().flat_map(|i| std::iter::repeat_n(i, PUSHES)) {
            let i = i as usize;
            let xf = self.placement(i, body_poses);
            let inv = xf.inverse();
            let local = inv.transform_point3(p);
            let proxy = &self.items[i].proxy;
            if local.cmplt(proxy.lo - DVec3::splat(r)).any() || local.cmpgt(proxy.hi + DVec3::splat(r)).any() {
                continue;
            }
            let (proj, _) = proxy.mesh.project_local_point_and_get_feature(pm::Vector::new(local.x, local.y, local.z));
            let q = DVec3::new(proj.point.x, proj.point.y, proj.point.z);
            let Some(&n) = proxy.out.get(proj.subshape as usize).filter(|n| **n != DVec3::ZERO) else { continue };
            let d = local - q;
            let target = if d.dot(n) < 0.0 {
                // Inside: out through the nearest surface.
                q + n * r
            } else if d.length() < r {
                q + d.normalize_or(n) * r
            } else {
                continue;
            };
            p = xf.transform_point3(target);
        }
        p
    }

    /// Item pairs `(a, b)`, `a < b`, that intersect at `body_poses` (each body's transform relative
    /// to its rest pose) but did not at rest.
    pub fn check(&self, body_poses: &[DAffine3]) -> Vec<(u32, u32)> {
        self.check_moving(body_poses, &|_| true, &|_| true)
    }

    /// Like [`World::check_moving`], also checking pairs that overlap at rest by at most
    /// `shallow` LDU: parts left resting on each other (a pose kept where one leans on another),
    /// not built into each other. A contact solver uses it; it only stops them going deeper.
    /// Only pairs `keep` takes are measured (the mesh test is the costly part: a solver that can
    /// do nothing with a pair says so first).
    pub fn check_moving_shallow(
        &self,
        body_poses: &[DAffine3],
        moved: &(dyn Fn(u32) -> bool + Sync),
        solid: &(dyn Fn(u32) -> bool + Sync),
        shallow: f64,
        keep: &dyn Fn(u32, u32) -> bool,
    ) -> Vec<(u32, u32)> {
        self.check_moving_from(body_poses, moved, solid, shallow, keep)
    }

    /// Like [`World::check`], for a solver checking what its last step moved: only pairs with a
    /// part of a body for which `moved` is true, and only parts of bodies for which `solid` is.
    pub fn check_moving(
        &self,
        body_poses: &[DAffine3],
        moved: &(dyn Fn(u32) -> bool + Sync),
        solid: &(dyn Fn(u32) -> bool + Sync),
    ) -> Vec<(u32, u32)> {
        self.check_moving_from(body_poses, moved, solid, 0.0, &|_, _| true)
    }

    /// Pairs of hulled items that have come within `margin` LDU of each other's boxes at
    /// `body_poses`, one of them on a body for which `moved` is true, both on bodies for which
    /// `solid` is: the pairs a contact solver looks at before they touch (plan `sim-engine.md`,
    /// SE8).
    pub fn near_moving(
        &self,
        body_poses: &[DAffine3],
        moved: &(dyn Fn(u32) -> bool + Sync),
        solid: &(dyn Fn(u32) -> bool + Sync),
        margin: f64,
    ) -> Vec<(u32, u32)> {
        self.near_moving_where(body_poses, moved, solid, margin, &|_, _| true, &|_, _| true)
    }

    /// [`World::near_moving`], of the pairs `keep` says yes to (asked before the costlier hull
    /// test), between bodies `bodies` says yes to (asked of the two bodies, in either order,
    /// before their parts' boxes are compared: the cheapest way to leave pairs out).
    pub fn near_moving_where(
        &self,
        body_poses: &[DAffine3],
        moved: &(dyn Fn(u32) -> bool + Sync),
        solid: &(dyn Fn(u32) -> bool + Sync),
        margin: f64,
        bodies: &dyn Fn(u32, u32) -> bool,
        keep: &dyn Fn(u32, u32) -> bool,
    ) -> Vec<(u32, u32)> {
        let k: Vec<(u32, u32)> =
            self.candidates(body_poses, moved, solid, margin, bodies).into_iter().filter(|&(a, b)| keep(a, b)).collect();
        // Parts met for the first time have their hulls worked out together, on every core
        // (each takes about half a millisecond).
        let mut new: Vec<u32> = k
            .iter()
            .flat_map(|&(a, b)| [a, b])
            .filter(|&i| self.has_hull[i as usize].load(std::sync::atomic::Ordering::Relaxed) == 0)
            .collect();
        new.sort_unstable();
        new.dedup();
        new.par_iter().for_each(|&i| {
            self.has_hull(i);
        });
        k.into_iter().filter(|&(a, b)| self.hulled(a, b)).collect()
    }

    fn check_moving_from(
        &self,
        body_poses: &[DAffine3],
        moved: &(dyn Fn(u32) -> bool + Sync),
        solid: &(dyn Fn(u32) -> bool + Sync),
        shallow: f64,
        keep: &dyn Fn(u32, u32) -> bool,
    ) -> Vec<(u32, u32)> {
        let mut pairs = self.candidates(body_poses, moved, solid, 0.0, &|_, _| true);
        pairs.retain(|&(a, b)| keep(a, b));
        pairs
            .into_par_iter()
            .filter(|&(a, b)| {
                // (Boxes apart where built: the parts were apart there, nothing to look up.)
                let apart_at_rest = !overlap(self.rest_box(a), self.rest_box(b));
                let (a, b) = (a as usize, b as usize);
                let cached =
                    if apart_at_rest { Some(0.0) } else { self.baseline.lock().expect("poisoned").get(&(a as u32, b as u32)).copied() };
                let rest_depth = cached.unwrap_or_else(|| {
                    let d = if self.intersects(a, b, &self.items[a].rest, &self.items[b].rest) {
                        let (pa, pb) = (pose(&self.items[a].rest), pose(&self.items[b].rest));
                        parry3d_f64::query::contact(&pa, &self.items[a].proxy.mesh, &pb, &self.items[b].proxy.mesh, 0.0)
                            .ok()
                            .flatten()
                            .map_or(f64::INFINITY, |c| (-c.dist).max(1e-9))
                    } else {
                        0.0
                    };
                    self.baseline.lock().expect("poisoned").insert((a as u32, b as u32), d);
                    d
                });
                let at_rest = rest_depth > 0.0 && rest_depth > shallow;
                !at_rest && self.intersects(a, b, &self.placement(a, body_poses), &self.placement(b, body_poses))
            })
            .collect()
    }

    /// The pairs of items whose boxes, grown by half of `margin` each, overlap at `body_poses`:
    /// different bodies, not skipped, one of them moved, their relative pose changed since rest.
    /// Sorted.
    fn candidates(
        &self,
        body_poses: &[DAffine3],
        moved: &(dyn Fn(u32) -> bool + Sync),
        solid: &(dyn Fn(u32) -> bool + Sync),
        margin: f64,
        bodies: &dyn Fn(u32, u32) -> bool,
    ) -> Vec<(u32, u32)> {
        let grow = DVec3::splat(0.5 * margin);
        let world_box = |lo: DVec3, hi: DVec3, xf: &DAffine3| {
            let (lo, hi) = world_box(lo, hi, xf);
            (lo - grow, hi + grow)
        };
        // Parts away from their rest pose are found by their placed boxes, the others in the rest
        // grid.
        // (Asked once a body: the search asks again for every part in every cell it meets.)
        let disp: Vec<bool> = body_poses.iter().map(|p| !p.abs_diff_eq(DAffine3::IDENTITY, 1e-9)).collect();
        let solid_b: Vec<bool> = (0..body_poses.len() as u32).map(solid).collect();
        let moved_b: Vec<bool> = (0..body_poses.len() as u32).map(|b| disp[b as usize] && moved(b)).collect();
        let displaced = |b: u32| disp[b as usize];
        let solid_item = |i: u32| solid_b[self.body[i as usize] as usize];
        let moved = |b: u32| moved_b[b as usize];
        let moving: Vec<u32> = (0..self.items.len() as u32).filter(|&i| displaced(self.body[i as usize]) && solid_item(i)).collect();
        if !moving.iter().any(|&i| moved(self.body[i as usize])) {
            return Vec::new();
        }
        // (Boxes by item, for the displaced ones; the search keeps to vectors, sorted, since it
        // gathers thousands of pairs each step.)
        let mut boxes: Vec<Option<(DVec3, DVec3)>> = vec![None; self.items.len()];
        for &i in &moving {
            let p = &self.items[i as usize];
            boxes[i as usize] = Some(world_box(p.proxy.lo, p.proxy.hi, &self.placement(i as usize, body_poses)));
        }
        let mut near_static = self.near_static.lock().expect("poisoned");
        // Boxes of the static parts, placed once each as the search meets them.
        let mut rest_boxes: Vec<Option<(DVec3, DVec3)>> = vec![None; self.items.len()];
        let now = |i: u32| moved(self.body[i as usize]);
        // Candidates: moving parts against the rest grid (static parts), and against each other.
        // Only a pair with a part that moved now can be one: a part displaced earlier that stood
        // still meets nothing it did not meet before. (A grid cell holds many parts whose boxes
        // are apart: the boxes are compared as the pairs are found, before they are sorted.)
        let mut pairs: Vec<(u32, u32)> = Vec::new();
        for &m in &moving {
            let b = boxes[m as usize].expect("a moving item has its box");
            if now(m) {
                let mut add = |o: u32| {
                    if o != m
                        && self.body[o as usize] != self.body[m as usize]
                        && solid_item(o)
                        && bodies(self.body[m as usize], self.body[o as usize])
                    {
                        let ob = *rest_boxes[o as usize].get_or_insert_with(|| {
                            let p = &self.items[o as usize];
                            world_box(p.proxy.lo, p.proxy.hi, &self.placement(o as usize, body_poses))
                        });
                        if overlap(b, ob) {
                            pairs.push((m.min(o), m.max(o)));
                        }
                    }
                };
                let at_rest = |o: &u32| !displaced(self.body[*o as usize]);
                // The static parts near it: gathered again (in a region grown by `NEAR_SLACK`)
                // once its box, grown by the margin the static boxes are, leaves the last region.
                let (lo, hi) = (b.0 - grow, b.1 + grow);
                let near = &mut near_static[m as usize];
                let inside = |r: &(DVec3, DVec3)| r.0.cmple(lo - DVec3::splat(1e-6)).all() && (hi + DVec3::splat(1e-6)).cmple(r.1).all();
                if !near.as_ref().is_some_and(|(r, _)| inside(r)) {
                    let r = (lo - DVec3::splat(NEAR_SLACK), hi + DVec3::splat(NEAR_SLACK));
                    let mut found = Vec::new();
                    if cells(r, |c| found.extend(self.grid.get(&c).into_iter().flatten().copied())) {
                        found.extend(self.big.iter().copied());
                        found.sort_unstable();
                        found.dedup();
                        let found = found
                            .into_iter()
                            .filter(|&o| o != m && self.body[o as usize] != self.body[m as usize])
                            .map(|o| (o, self.rest_box(o)))
                            .filter(|&(_, ob)| overlap(r, ob))
                            .collect();
                        *near = Some((r, found));
                    } else {
                        *near = None;
                    }
                }
                match near {
                    // (A static part's body is where it was built: its box is its rest box.)
                    Some((_, found)) => {
                        for &(o, ob) in found.iter() {
                            if overlap((lo, hi), ob) && at_rest(&o) {
                                add(o);
                            }
                        }
                    }
                    None => (0..self.items.len() as u32).filter(at_rest).for_each(&mut add),
                }
            }
        }
        let both = |a: u32, b: u32| {
            self.body[a as usize] != self.body[b as usize]
                && (now(a) || now(b))
                && bodies(self.body[a as usize], self.body[b as usize])
                && overlap(boxes[a as usize].expect("moving"), boxes[b as usize].expect("moving"))
        };
        // Moving parts against each other: swept along x, in the order their boxes start.
        let mut order: Vec<(f64, u32)> = moving.iter().map(|&m| (boxes[m as usize].expect("moving").0.x, m)).collect();
        order.sort_unstable_by(|x, y| x.0.total_cmp(&y.0));
        for (x, &(_, a)) in order.iter().enumerate() {
            let end = boxes[a as usize].expect("moving").1.x;
            for &(start, b) in &order[x + 1..] {
                if start > end {
                    break;
                }
                if both(a, b) {
                    pairs.push((a.min(b), a.max(b)));
                }
            }
        }
        pairs.sort_unstable();
        pairs.dedup();
        pairs.retain(|&(a, b)| {
            !self.skip.contains(&(a, b)) && {
                // Only a change of relative pose can make a new collision. (A body at rest is
                // where it was built: the other, displaced, has moved against it.)
                let (ba, bb) = (self.body[a as usize], self.body[b as usize]);
                !(displaced(ba) && displaced(bb))
                    || !(body_poses[ba as usize].inverse() * body_poses[bb as usize]).abs_diff_eq(DAffine3::IDENTITY, 1e-9)
            }
        });
        pairs
    }

    /// How far item `i` moved between `before` and `now` (body poses), at most: its box's centre,
    /// and its corners about that.
    pub fn travel(&self, i: u32, before: &[DAffine3], now: &[DAffine3]) -> f64 {
        let b = self.body[i as usize] as usize;
        self.travel_by(i, &before[b], &now[b])
    }

    /// [`World::travel`], with its body's pose `before` and `now`.
    pub fn travel_by(&self, i: u32, before: &DAffine3, now: &DAffine3) -> f64 {
        self.travel_turned(i, before, now, turn_between(before, now))
    }

    /// The most any item on a body for which `moved` is true went from `before` to `now`
    /// ([`World::travel`]), each body's turn worked out once.
    pub fn most_travel(&self, moved: &dyn Fn(u32) -> bool, before: &[DAffine3], now: &[DAffine3]) -> f64 {
        let mut turns: Vec<Option<f64>> = vec![None; now.len()];
        let mut most = 0.0f64;
        for (i, &b) in self.body.iter().enumerate() {
            if !moved(b) {
                continue;
            }
            let b = b as usize;
            let turn = *turns[b].get_or_insert_with(|| turn_between(&before[b], &now[b]));
            most = most.max(self.travel_turned(i as u32, &before[b], &now[b], turn));
        }
        most
    }

    fn travel_turned(&self, i: u32, before: &DAffine3, now: &DAffine3, turn: f64) -> f64 {
        let p = &self.items[i as usize];
        let centre = p.rest.transform_point3(0.5 * (p.proxy.lo + p.proxy.hi));
        now.transform_point3(centre).distance(before.transform_point3(centre)) + turn * 0.5 * (p.proxy.hi - p.proxy.lo).length()
    }
}

/// The angle a pose turned from `before` to `now` (radians, 0 to π).
fn turn_between(before: &DAffine3, now: &DAffine3) -> f64 {
    let turn = DQuat::from_mat3(&(now.matrix3 * before.matrix3.inverse())).normalize().to_axis_angle().1;
    turn.min(std::f64::consts::TAU - turn).abs()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cuboid(lo: [f32; 3], hi: [f32; 3]) -> Proxy {
        Proxy::cuboid(lo, hi, INSET)
    }

    fn world(items: Vec<(Proxy, DVec3, u32)>, skip: Vec<(u32, u32)>) -> World {
        let items =
            items.into_iter().map(|(p, at, body)| Item { proxy: Arc::new(p), xform: DAffine3::from_translation(at), body }).collect();
        World::new(items, skip, &|_, _| None)
    }

    #[test]
    fn touching_parts_are_not_reported_and_crossing_ones_are() {
        // A frame beam, and an arm on body 1 that touches it face to face at rest.
        let w = world(
            vec![
                (cuboid([0.0, 0.0, 0.0], [100.0, 10.0, 20.0]), DVec3::ZERO, 0),
                (cuboid([0.0, 10.0, 0.0], [60.0, 20.0, 20.0]), DVec3::ZERO, 1),
            ],
            vec![],
        );
        let mut poses = vec![DAffine3::IDENTITY; 2];
        // Sliding along the face: still only touching.
        poses[1] = DAffine3::from_translation(DVec3::new(20.0, 0.0, 0.0));
        assert!(w.check(&poses).is_empty(), "touching is not interference");
        // Pushed 3 LDU into the beam: reported.
        poses[1] = DAffine3::from_translation(DVec3::new(20.0, -3.0, 0.0));
        assert_eq!(w.check(&poses), [(0, 1)]);
        // A rotation about the far end swings it through the beam too.
        poses[1] = DAffine3::from_translation(DVec3::new(60.0, 10.0, 0.0))
            * DAffine3::from_rotation_z(0.5)
            * DAffine3::from_translation(DVec3::new(-60.0, -10.0, 0.0));
        assert_eq!(w.check(&poses), [(0, 1)]);
    }

    #[test]
    fn a_ray_sees_the_nearest_part_where_it_is_now_and_not_the_ones_it_ignores() {
        // The sensor's own cart (body 0) and two blocks ahead of it along −X (bodies 1, 2).
        let w = world(
            vec![
                (cuboid([-20.0, 0.0, -10.0], [0.0, 20.0, 10.0]), DVec3::ZERO, 0),
                (cuboid([-120.0, 0.0, -10.0], [-100.0, 20.0, 10.0]), DVec3::ZERO, 1),
                (cuboid([-220.0, 0.0, -10.0], [-200.0, 20.0, 10.0]), DVec3::ZERO, 2),
            ],
            vec![],
        );
        let mut poses = vec![DAffine3::IDENTITY; 3];
        let look = |poses: &[DAffine3], range: f64| w.cast_ray(DVec3::new(10.0, 10.0, 0.0), DVec3::NEG_X, range, poses, &|i| i == 0);
        // The first block's face is 110 away (and the inset up to a half more).
        let d = look(&poses, 250.0).unwrap();
        assert!((d - 110.5).abs() < 0.5, "{d}");
        // It drives off ahead: the second block is seen, and beyond the range nothing.
        poses[1] = DAffine3::from_translation(DVec3::new(0.0, 0.0, 100.0));
        assert!((look(&poses, 250.0).unwrap() - 210.5).abs() < 0.5);
        assert_eq!(look(&poses, 150.0), None);
    }

    #[test]
    fn a_ball_is_pushed_out_of_a_part_through_its_nearest_face_where_the_part_is_now() {
        // A 40 LDU cube on body 0; a tube's point (radius 5).
        let w = world(vec![(cuboid([0.0, 0.0, 0.0], [40.0, 40.0, 40.0]), DVec3::ZERO, 0)], vec![]);
        let rest = [DAffine3::IDENTITY];
        let all = w.near(DVec3::splat(-10.0), DVec3::splat(50.0), &rest);
        assert_eq!(all, [0]);
        // Inside, nearer the top face (y 40): out through it, a radius beyond (the proxy is inset).
        let p = w.push_out(DVec3::new(20.0, 35.0, 20.0), 5.0, &all, &rest);
        // (The inset moves the cube's corners in along their diagonals: its faces end a little
        // under 40 − 0.5.)
        assert!((p - DVec3::new(20.0, 44.7, 20.0)).length() < 0.3, "{p}");
        // Outside but within the radius of the side face (x 40): to the radius off it.
        let p = w.push_out(DVec3::new(42.0, 20.0, 20.0), 5.0, &all, &rest);
        assert!((p.x - 44.7).abs() < 0.3, "{p}");
        // Clear of it: left where it is.
        let q = DVec3::new(60.0, 20.0, 20.0);
        assert_eq!(w.push_out(q, 5.0, &all, &rest), q);
        // Moved by its body: the point it was clear of is now inside, and is pushed out.
        let moved = [DAffine3::from_translation(DVec3::new(30.0, 0.0, 0.0))];
        let p = w.push_out(q, 5.0, &w.near(DVec3::splat(-10.0), DVec3::splat(80.0), &moved), &moved);
        assert!(p.x > 74.4, "{p}");
    }

    #[test]
    fn rest_overlaps_and_skipped_pairs_are_ignored() {
        // Overlapping at rest (built into each other), and a joined pair that crosses when moved.
        let w = world(
            vec![
                (cuboid([0.0, 0.0, 0.0], [100.0, 10.0, 20.0]), DVec3::ZERO, 0),
                (cuboid([0.0, 5.0, 0.0], [60.0, 15.0, 20.0]), DVec3::ZERO, 1),
                (cuboid([200.0, 0.0, 0.0], [260.0, 10.0, 20.0]), DVec3::ZERO, 2),
            ],
            vec![(0, 2)],
        );
        let mut poses = vec![DAffine3::IDENTITY; 3];
        poses[1] = DAffine3::from_translation(DVec3::new(1.0, 0.0, 0.0));
        poses[2] = DAffine3::from_translation(DVec3::new(-130.0, 0.0, 0.0)); // into part 0, clear of part 1
        assert!(w.check(&poses).is_empty());
    }

    #[test]
    fn parts_resting_a_hair_into_each_other_still_stop_going_deeper() {
        // Proxies overlapping about 0.1 LDU where they are built (a pose kept leaning on a part): the
        // interference check leaves them be, a contact solver allowing 0.3 sees them go deeper.
        // Built 5 LDU into each other they count as built so, for both.
        let shallow = cuboid([0.0, 0.0, 0.0], [100.0, 10.0, 20.0]);
        let w = world(
            vec![
                (shallow, DVec3::ZERO, 0),
                // Their proxies (inset along the corners' normals) about 0.1 into each other.
                (cuboid([0.0, 9.3, 0.0], [60.0, 30.0, 20.0]), DVec3::ZERO, 1),
                (cuboid([200.0, 0.0, 0.0], [300.0, 10.0, 20.0]), DVec3::ZERO, 2),
                (cuboid([200.0, 5.0, 0.0], [260.0, 30.0, 20.0]), DVec3::ZERO, 3),
            ],
            vec![],
        );
        let mut poses = vec![DAffine3::IDENTITY; 4];
        poses[1] = DAffine3::from_translation(DVec3::new(0.0, -2.0, 0.0));
        poses[3] = DAffine3::from_translation(DVec3::new(0.0, -2.0, 0.0));
        assert!(w.check(&poses).is_empty(), "the interference check ignores both");
        let found = w.check_moving_shallow(&poses, &|_| true, &|_| true, 0.3, &|_, _| true);
        assert_eq!(found, vec![(0, 1)], "only the resting pair, pushed deeper");
    }

    #[test]
    fn touch_gives_the_gap_and_the_face_normal() {
        // A block 3 LDU above a beam: the proxies, each shrunk by up to the inset (a box's corners
        // move in along their diagonal), are a little further apart. Going down (+Y) the block
        // meets the beam's top face.
        let w = world(
            vec![
                (cuboid([0.0, 0.0, 0.0], [100.0, 10.0, 20.0]), DVec3::ZERO, 0),
                (cuboid([40.0, -23.0, 0.0], [60.0, -3.0, 20.0]), DVec3::ZERO, 1),
            ],
            vec![],
        );
        let poses = vec![DAffine3::IDENTITY; 2];
        let t = w.touch(1, 0, &poses, 10.0).expect("within reach");
        assert!(t.dist > 3.0 && t.dist <= 3.0 + 2.0 * INSET, "{t:?}");
        assert!(t.normal.abs_diff_eq(DVec3::Y, 1e-6), "{t:?}");
        assert!(w.touch(1, 0, &poses, 1.0).is_none());
        assert!(!w.intersecting(0, 1, &poses));
    }

    #[test]
    fn a_shape_that_fills_its_hull_has_it_and_a_bent_or_slotted_one_does_not() {
        assert!(cuboid([0.0, 0.0, 0.0], [100.0, 20.0, 20.0]).hull().is_some(), "a beam");
        assert!(cuboid([0.0, 0.0, 0.0], [100.0, 20.0, 20.0]).without_hull().hull().is_none(), "a part said to have teeth");
        // An L: a ball rolls into its inside corner.
        let bent = Proxy::cuboids(&[([0.0, 0.0, 0.0], [100.0, 20.0, 20.0]), ([0.0, 0.0, 0.0], [20.0, 100.0, 20.0])], INSET);
        assert!(bent.hull().is_none(), "a bent beam");
        // A fork with a slot 30 wide and 30 deep: a part goes in.
        let fork = Proxy::cuboids(
            &[([0.0, 0.0, 0.0], [70.0, 20.0, 20.0]), ([0.0, 20.0, 0.0], [20.0, 50.0, 20.0]), ([50.0, 20.0, 0.0], [70.0, 50.0, 20.0])],
            INSET,
        );
        assert!(fork.hull().is_none(), "a fork");
        // A groove 4 wide and 3 deep along a bar (an axle's): a ball as thick as an axle bridges it.
        let grooved = Proxy::cuboids(
            &[([0.0, 0.0, 0.0], [100.0, 10.0, 12.0]), ([0.0, 10.0, 0.0], [100.0, 13.0, 4.0]), ([0.0, 10.0, 8.0], [100.0, 13.0, 12.0])],
            INSET,
        );
        assert!(grooved.hull().is_some(), "a grooved bar");
        // A hole 20 across right through a plate: closed only where the part's data names it.
        let ring = |holes: Vec<(DVec3, DVec3)>| {
            Proxy::cuboids(
                &[
                    ([0.0, 0.0, 0.0], [50.0, 10.0, 15.0]),
                    ([0.0, 0.0, 35.0], [50.0, 10.0, 50.0]),
                    ([0.0, 0.0, 15.0], [15.0, 10.0, 35.0]),
                    ([35.0, 0.0, 15.0], [50.0, 10.0, 35.0]),
                ],
                INSET,
            )
            .with_holes(holes)
        };
        assert!(ring(Vec::new()).hull().is_none(), "an opening the data does not name");
        assert!(ring(vec![(DVec3::new(25.0, 0.0, 25.0), DVec3::Y)]).hull().is_some(), "a hole for a pin");
    }

    #[test]
    fn hulls_side_by_side_face_each_other_squarely_and_are_found_as_they_come_near() {
        // Two beams side by side, a stud apart along Z, the second half a beam higher: where
        // they are nearest is anywhere on the facing sides, and the normal is across the gap.
        let w = world(
            vec![
                (cuboid([0.0, 0.0, 0.0], [100.0, 20.0, 20.0]), DVec3::ZERO, 0),
                (cuboid([40.0, -10.0, 40.0], [60.0, 10.0, 60.0]), DVec3::ZERO, 1),
            ],
            vec![],
        );
        assert!(w.hulled(0, 1));
        let rest = vec![DAffine3::IDENTITY; 2];
        let t = w.touch(0, 1, &rest, 30.0).expect("within reach");
        assert!(t.normal.abs_diff_eq(DVec3::Z, 1e-9), "{t:?}");
        assert!(t.dist > 20.0 && t.dist <= 20.0 + 2.0 * INSET, "{t:?}");
        // The second comes 15 nearer: within 8 of the first, not within 4. (A pair is looked at
        // only once one of its bodies has moved.)
        let near = vec![DAffine3::IDENTITY, DAffine3::from_translation(DVec3::new(0.0, 0.0, -15.0))];
        let all = |_: u32| true;
        assert_eq!(w.near_moving(&near, &all, &all, 8.0), vec![(0, 1)]);
        assert!(w.near_moving(&near, &all, &all, 4.0).is_empty());
        assert!(w.near_moving(&rest, &all, &all, 30.0).is_empty(), "nothing has moved");
        assert!((w.travel(1, &rest, &near) - 15.0).abs() < 1e-9);
        assert!((w.most_travel(&|b| b == 1, &rest, &near) - 15.0).abs() < 1e-9);
        assert_eq!(w.most_travel(&|_| false, &rest, &near), 0.0);
        // Bodies left out are left out, whichever way round they are asked.
        let yes = |_: u32, _: u32| true;
        assert_eq!(w.near_moving_where(&near, &all, &all, 8.0, &yes, &yes), vec![(0, 1)]);
        assert!(w.near_moving_where(&near, &all, &all, 8.0, &|a, b| (a, b) != (0, 1) && (a, b) != (1, 0), &yes).is_empty());
    }

    #[test]
    fn a_part_being_placed_finds_what_it_cuts_into() {
        // Two fixed beams side by side; a block placed across the first, then beside both.
        let w = world(
            vec![
                (cuboid([0.0, 0.0, 0.0], [100.0, 10.0, 20.0]), DVec3::ZERO, 0),
                (cuboid([0.0, 0.0, 40.0], [100.0, 10.0, 60.0]), DVec3::ZERO, 0),
            ],
            vec![],
        );
        let block = cuboid([-5.0, -5.0, -5.0], [5.0, 5.0, 5.0]);
        let at = |x: f64, y: f64, z: f64| DAffine3::from_translation(DVec3::new(x, y, z));
        assert_eq!(w.first_hit(&block, &at(50.0, 0.0, 0.0), &|_| false), Some(0));
        assert_eq!(w.first_hit(&block, &at(50.0, 0.0, 40.0), &|_| false), Some(1));
        assert_eq!(w.first_hit(&block, &at(50.0, 0.0, 30.0), &|_| false), None, "between them");
        // Resting on top (touching) is not cutting in.
        assert_eq!(w.first_hit(&block, &at(50.0, -5.0, 10.0), &|_| false), None);
        assert_eq!(w.first_hit(&block, &at(50.0, 0.0, 0.0), &|i| i == 0), None, "ignored");
    }

    #[test]
    fn the_first_of_a_list_of_pairs_to_intersect_is_the_one_the_pairs_alone_give() {
        // A block (body 1) slid along X past two fixed beams (body 0), 40 apart.
        let w = world(
            vec![
                (cuboid([0.0, 0.0, 0.0], [10.0, 10.0, 10.0]), DVec3::ZERO, 0),
                (cuboid([40.0, 0.0, 0.0], [50.0, 10.0, 10.0]), DVec3::ZERO, 0),
                (cuboid([-30.0, 0.0, 0.0], [-20.0, 10.0, 10.0]), DVec3::ZERO, 1),
            ],
            vec![],
        );
        let pairs = [(1, 2), (0, 2)];
        let tested = Pairs::new(&pairs);
        for x in (0..90).map(f64::from) {
            let poses = [DAffine3::IDENTITY, DAffine3::from_translation(DVec3::new(x, 0.0, 0.0))];
            let one_by_one = pairs.iter().copied().find(|&(a, b)| w.intersecting(a, b, &poses));
            assert_eq!(w.first_intersecting(&tested, &poses), one_by_one, "at {x}");
        }
        let poses = |x: f64| [DAffine3::IDENTITY, DAffine3::from_translation(DVec3::new(x, 0.0, 0.0))];
        assert_eq!(w.first_intersecting(&tested, &poses(25.0)), Some((0, 2)));
        assert_eq!(w.first_intersecting(&tested, &poses(65.0)), Some((1, 2)));
        assert_eq!(w.first_intersecting(&tested, &poses(45.0)), None, "between them");
    }
}
