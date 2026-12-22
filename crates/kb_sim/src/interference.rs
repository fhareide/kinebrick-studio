//! Interference check in the app (S08 §8): the collision world built from the model's Low LOD
//! meshes, a sweep through the mechanism's cycle, and single checks for the live mode. Both run on
//! worker threads; Studio's model view owns the jobs and the hits.

use crate::conn_view::ConnView;
use crate::loader::LoadedScene;
use glam::{DAffine3, DVec3};
use kb_collide::{INSET, Item, Proxy, World};
use kb_connect::PartInst;
use kb_mech::Mechanism;
use kb_mesh::PartMesh;
use rayon::prelude::*;
use std::collections::HashSet;
use std::sync::Arc;

use crate::motion::run_cycle;

/// Triangles of a Low LOD mesh, kept for building collision proxies.
#[derive(Debug)]
pub struct LowMesh {
    positions: Vec<[f32; 3]>,
    normals: Vec<[f32; 3]>,
    indices: Vec<u32>,
}

impl LowMesh {
    pub fn from_mesh(m: &PartMesh) -> Self {
        Self {
            positions: m.vertices.iter().map(|v| v.pos).collect(),
            normals: m.vertices.iter().map(|v| v.normal).collect(),
            indices: m.indices.clone(),
        }
    }

    /// Vertex positions and triangle indices (part space).
    pub fn triangles(&self) -> (&[[f32; 3]], &[u32]) {
        (&self.positions, &self.indices)
    }

    /// Vertex normals (part space, pointing out).
    pub fn normals(&self) -> &[[f32; 3]] {
        &self.normals
    }

    /// Its collision proxy in part space (the editor's overlap check places it).
    pub fn proxy_at_rest(&self) -> Option<Proxy> {
        self.proxy(&DAffine3::IDENTITY)
    }

    fn proxy(&self, xf: &DAffine3) -> Option<Proxy> {
        Proxy::transformed(&self.positions, &self.normals, &self.indices, INSET, xf)
    }
}

/// Two parts that passed through each other.
#[derive(Debug, Clone)]
pub struct Hit {
    /// Graph part indices.
    pub a: u32,
    pub b: u32,
    /// Simulation time of the first hit (s).
    pub t: f64,
    /// The first driver's angle at the hit (degrees from the rest pose), if any.
    pub angle_deg: Option<f64>,
    /// The mechanism's coordinates at the hit, to show that pose.
    pub q: Vec<f64>,
    /// The two parts already touch in the model (often a connection that was not recognized).
    pub close_at_rest: bool,
}

/// Two parts that cut into each other where they are built (the overlap check in Build).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Overlap {
    /// Graph parts: `a` the one shown as glass (the pin of an unseated pin, else the smaller by
    /// its box).
    pub a: u32,
    pub b: u32,
    /// How deep they cut into each other (LDU).
    pub depth: f64,
    /// `a` is a pin or axle that goes into a hole of `b` without being joined to it: pushed in
    /// too far, the wrong way round, or sideways. Found however shallow.
    pub unseated: bool,
    /// `a` is joined to `b`, but its collar is inside a hole of `b` (`depth`: how far along it):
    /// pushed in only part way, or too far. Comes with `unseated`.
    pub collar: bool,
}

/// Overlaps shallower than this are left out (LDU): the Low LOD proxies are a little off the
/// real shapes, so parts that only touch (a pneumatic part's ends, chain links round a sprocket)
/// come out a few LDU deep. An unseated pin is found however shallow.
pub const OVERLAP_MIN_DEPTH: f64 = 3.0;

/// A cylinder no thicker than this is a bar or a bar's hole (LDU).
const BAR_RADIUS: f64 = 5.0;

/// A pin's or an axle's thickest section, a pin's collar (LDU): thicker male cylinders are
/// something else (a beam's body that clips take).
const PIN_RADIUS: f64 = 8.0;

/// A collar may lie this far into a hole (LDU) before it counts: a hole whose countersink is
/// left out of its data takes half a collar.
const COLLAR_INTO: f64 = 3.5;

/// A cylinder in model space: its start, unit direction and sections (from, to, radius) along it.
type Spans = (DVec3, DVec3, Vec<(f64, f64, f64)>);

fn spans(p: &PartInst, gender: kb_partdata::Gender) -> Vec<Spans> {
    p.data
        .conns
        .iter()
        .filter_map(|c| {
            let kb_partdata::ConnKind::Cyl { gender: g, sections, .. } = &c.kind else { return None };
            if *g != gender {
                return None;
            }
            let along = p.xform.transform_vector3(c.axis);
            let scale = along.length();
            let mut at = 0.0;
            let spans = sections
                .iter()
                .map(|s| {
                    let from = at;
                    at += s.length * scale;
                    (from, at, s.radius)
                })
                .collect();
            Some((p.xform.transform_point3(c.origin), along / scale, spans))
        })
        .collect()
}

/// How far along a hole of `female` a collar of a pin or axle of `male` lies (LDU), at least
/// [`COLLAR_INTO`]: a section wider than the hole there, on the hole's own line.
fn collar_in_hole(male: &PartInst, female: &PartInst) -> Option<f64> {
    use kb_partdata::Gender;
    let holes = spans(female, Gender::Female);
    let mut most: f64 = 0.0;
    for (m0, md, sections) in spans(male, Gender::Male) {
        // Pins and axles, not bars, nor the bodies clips take.
        let widest = sections.iter().map(|s| s.2).fold(0.0, f64::max);
        if widest <= BAR_RADIUS || widest > PIN_RADIUS {
            continue;
        }
        for (h0, hd, hole) in &holes {
            let off = *h0 - m0;
            if md.dot(*hd).abs() < 0.995 || (off - md * off.dot(md)).length() > 1.0 {
                continue;
            }
            // The hole's sections as distances along the male.
            let (start, sign) = (off.dot(md), md.dot(*hd).signum());
            for &(a, b, wide) in &sections {
                let inside: f64 = hole
                    .iter()
                    // A pin's or axle's hole only, not the bar hole down a pin or under a stud.
                    .filter(|h| h.2 > BAR_RADIUS && wide > h.2 + 1.0)
                    .map(|h| {
                        let (x, y) = (start + sign * h.0, start + sign * h.1);
                        (b.min(x.max(y)) - a.max(x.min(y))).max(0.0)
                    })
                    .sum();
                most = most.max(inside);
            }
        }
    }
    (most >= COLLAR_INTO).then_some(most)
}

/// The nearest distance between segments `p0 + s·d0` (s in 0..=1) and `p1 + t·d1`.
fn segment_distance(p0: DVec3, d0: DVec3, p1: DVec3, d1: DVec3) -> f64 {
    let r = p0 - p1;
    let (a, e, f) = (d0.dot(d0), d1.dot(d1), d1.dot(r));
    let (c, b) = (d0.dot(r), d0.dot(d1));
    let denom = a * e - b * b;
    let mut s = if denom > 1e-9 { ((b * f - c * e) / denom).clamp(0.0, 1.0) } else { 0.0 };
    let mut t = (b * s + f) / e;
    if t < 0.0 {
        t = 0.0;
        s = (-c / a).clamp(0.0, 1.0);
    } else if t > 1.0 {
        t = 1.0;
        s = ((b - c) / a).clamp(0.0, 1.0);
    }
    (p0 + d0 * s).distance(p1 + d1 * t)
}

/// Whether a pin or axle of `male` goes into a hole of `female`: its line passes through the
/// hole, along it (pushed in too far, or the wrong way round) or across it (in sideways).
/// Called only for parts that cut into each other and are not joined.
fn in_a_hole(male: &PartInst, female: &PartInst) -> bool {
    use kb_partdata::{ConnKind, Gender};
    // Each pin- or axle-sized cylinder: its start, its end and its thickest radius. Not the bar
    // hole through a pin (two pins meeting in one hole lie along each other's), nor bars.
    let cyls = |p: &PartInst, g: Gender| -> Vec<(DVec3, DVec3, f64)> {
        p.data
            .conns
            .iter()
            .filter_map(|c| {
                let ConnKind::Cyl { gender, sections, .. } = &c.kind else { return None };
                let r = sections.iter().map(|s| s.radius).fold(0.0, f64::max);
                let size = r > BAR_RADIUS && (g == Gender::Female || r <= PIN_RADIUS);
                (*gender == g && size).then(|| {
                    let o = p.xform.transform_point3(c.origin);
                    (o, p.xform.transform_point3(c.origin + c.axis * c.length()), r)
                })
            })
            .collect()
    };
    let holes = cyls(female, Gender::Female);
    cyls(male, Gender::Male).iter().any(|&(m0, m1, _)| holes.iter().any(|&(h0, h1, r)| segment_distance(m0, m1 - m0, h0, h1 - h0) < r))
}

impl Interference {
    /// The parts that cut into each other where they are built, at least
    /// [`OVERLAP_MIN_DEPTH`] deep, and the pins and axles that go into a hole of a part they cut into
    /// without being joined to it (`parts`: the graph's parts). Parts of one rigid frame count
    /// too, but never two that are joined (a pin in its hole) or that mesh.
    ///
    /// `joined`: the joints, where a pin's collar is looked for inside its hole.
    pub fn overlaps(&self, parts: &[PartInst], joined: &[(u32, u32)]) -> Vec<Overlap> {
        let size = |i: u32| {
            let (lo, hi) = self.world.rest_box(i);
            let d = hi - lo;
            d.x * d.y * d.z
        };
        let mut found: Vec<Overlap> = self
            .world
            .overlapping_parts_at_rest()
            .into_iter()
            .filter_map(|(i, j)| {
                let (pi, pj) = (self.item_part[i as usize], self.item_part[j as usize]);
                let depth = self.world.rest_depth(i, j);
                let part = |p: u32| parts.get(p as usize);
                let pin = |m: u32, f: u32| part(m).zip(part(f)).is_some_and(|(m, f)| in_a_hole(m, f));
                if pin(pi, pj) {
                    return Some(Overlap { a: pi, b: pj, depth, unseated: true, collar: false });
                }
                if pin(pj, pi) {
                    return Some(Overlap { a: pj, b: pi, depth, unseated: true, collar: false });
                }
                let (a, b) = if size(i) <= size(j) { (pi, pj) } else { (pj, pi) };
                (depth >= OVERLAP_MIN_DEPTH).then_some(Overlap { a, b, depth, unseated: false, collar: false })
            })
            .collect();
        for &(a, b) in joined {
            for (m, f) in [(a, b), (b, a)] {
                let Some((male, female)) = parts.get(m as usize).zip(parts.get(f as usize)) else { continue };
                if let Some(depth) = collar_in_hole(male, female)
                    && !found.iter().any(|o| (o.a, o.b) == (m, f))
                {
                    found.push(Overlap { a: m, b: f, depth, unseated: true, collar: true });
                }
            }
        }
        found
    }
}

/// The collision world of a model, shared with worker threads.
#[derive(Debug, Clone)]
pub struct Interference {
    pub world: Arc<World>,
    /// Graph part of each world item.
    pub item_part: Arc<Vec<u32>>,
}

/// What building the collision world needs, gathered cheaply on the UI thread so the heavy part
/// ([`WorldInput::build`]) can run on a worker.
#[derive(Debug)]
pub struct WorldInput {
    low: Vec<Option<Arc<LowMesh>>>,
    /// Per graph part: its mesh key, placement and body.
    part_key: Vec<usize>,
    xforms: Vec<DAffine3>,
    bodies: Vec<u32>,
    /// Graph part pairs that touch by design.
    skip: Vec<(u32, u32)>,
    /// Only these graph parts go into the world (`None`: all).
    only: Option<Vec<bool>>,
    /// Per mesh key: a part with teeth (a gear, a worm, a rack), measured by its mesh only.
    toothed: Vec<bool>,
    /// Per mesh key: the axes of the part's holes for pins and axles (part space).
    holes: Vec<Vec<(glam::DVec3, glam::DVec3)>>,
}

impl WorldInput {
    /// Parts joined by a joint, meshing as gears, or a universal joint's cross with its ends touch
    /// by design and are never reported against each other.
    pub fn gather(low: &[Option<Arc<LowMesh>>], loaded: &LoadedScene, conn: &ConnView) -> Self {
        let mut skip: Vec<(u32, u32)> = conn.graph.joints.iter().map(|j| (j.a, j.b)).collect();
        skip.extend(conn.graph.meshes.iter().map(|m| (m.a.0, m.b.0)));
        // A sprocket's teeth sit between the links of the chain or tread round it (57520 in a
        // 57518 tread), and a tread's links in each other: by design, as gears in mesh.
        for c in &conn.graph.conveyors {
            for w in c.wheels.iter().filter_map(|w| w.part) {
                skip.extend(c.links.iter().map(|&l| (w, l)));
            }
            skip.extend(c.links.windows(2).map(|p| (p[0], p[1])));
            if c.closed
                && let (Some(&first), Some(&last)) = (c.links.first(), c.links.last())
            {
                skip.push((last, first));
            }
        }
        // A universal joint's centre cross rides with one end (an approximation), so it would
        // seem to cut through the other end's fork: never report it against the ends it sits in.
        let centres = |kind: fn(&kb_partdata::FeatureR) -> Option<glam::DVec3>| -> Vec<(u32, glam::DVec3)> {
            conn.parts
                .iter()
                .enumerate()
                .flat_map(|(p, part)| part.data.features.iter().filter_map(kind).map(move |c| (p as u32, part.xform.transform_point3(c))))
                .collect()
        };
        let crosses = centres(|f| match f {
            kb_partdata::FeatureR::UJointCross { center, .. } => Some(*center),
            _ => None,
        });
        let ends = centres(|f| match f {
            kb_partdata::FeatureR::UJoint { center, .. } => Some(*center),
            _ => None,
        });
        for &(c, cc) in &crosses {
            for &(e, ec) in &ends {
                if cc.distance(ec) < 2.0 {
                    skip.push((c, e));
                }
            }
        }
        let part_key: Vec<usize> = conn.inst_of.iter().map(|&i| loaded.instance_key[i as usize] as usize).collect();
        let mut toothed = vec![false; low.len()];
        let mut holes: Vec<Vec<(glam::DVec3, glam::DVec3)>> = vec![Vec::new(); low.len()];
        for (part, &key) in conn.parts.iter().zip(&part_key) {
            if let Some(h) = holes.get_mut(key).filter(|h| h.is_empty()) {
                h.extend(part.data.conns.iter().filter_map(|c| match c.kind {
                    kb_partdata::ConnKind::Cyl { gender: kb_partdata::Gender::Female, .. } => Some((c.origin, c.axis)),
                    _ => None,
                }));
            }
            let teeth = |f: &kb_partdata::FeatureR| {
                matches!(f, kb_partdata::FeatureR::Gear { .. } | kb_partdata::FeatureR::Worm { .. } | kb_partdata::FeatureR::Rack { .. })
            };
            if part.data.features.iter().any(teeth)
                && let Some(t) = toothed.get_mut(key)
            {
                *t = true;
            }
        }
        Self {
            toothed,
            holes,
            low: low.to_vec(),
            part_key,
            xforms: conn.parts.iter().map(|p| p.xform).collect(),
            bodies: conn.graph.cluster_of.clone(),
            skip,
            only: None,
        }
    }

    /// Keeps only the graph parts in `parts` (a small world for the solver's contact stops).
    pub fn only(mut self, parts: &[u32]) -> Self {
        let mut keep = vec![false; self.part_key.len()];
        for &p in parts {
            if let Some(k) = keep.get_mut(p as usize) {
                *k = true;
            }
        }
        self.only = Some(keep);
        self
    }

    /// Builds proxies for every graph part with a Low LOD mesh (in parallel).
    pub fn build(self) -> Interference {
        // Only the meshes some kept part uses.
        let wanted: Vec<bool> = {
            let mut w = vec![self.only.is_none(); self.low.len()];
            if let Some(keep) = &self.only {
                for (p, &key) in self.part_key.iter().enumerate() {
                    if keep[p] && key < w.len() {
                        w[key] = true;
                    }
                }
            }
            w
        };
        let proxies: Vec<Option<Arc<Proxy>>> = self
            .low
            .par_iter()
            .enumerate()
            .map(|(k, m)| {
                let proxy = m.as_ref().filter(|_| wanted[k]).and_then(|m| m.proxy(&DAffine3::IDENTITY))?;
                Some(Arc::new(if self.toothed[k] { proxy.without_hull() } else { proxy.with_holes(self.holes[k].clone()) }))
            })
            .collect();
        let mut items = Vec::new();
        let mut item_part = Vec::new();
        let mut item_of = vec![u32::MAX; self.part_key.len()];
        for (p, &key) in self.part_key.iter().enumerate() {
            if self.only.as_ref().is_some_and(|keep| !keep[p]) {
                continue;
            }
            let Some(proxy) = proxies.get(key).cloned().flatten() else { continue };
            item_of[p] = items.len() as u32;
            items.push(Item { proxy, xform: self.xforms[p], body: self.bodies[p] });
            item_part.push(p as u32);
        }
        let item = |p: u32| Some(item_of[p as usize]).filter(|&i| i != u32::MAX);
        let skip: Vec<(u32, u32)> = self.skip.iter().filter_map(|&(a, b)| Some((item(a)?, item(b)?))).collect();
        // Mirrored or scaled placements: a proxy baked in model space.
        let bake = |i: usize, xf: &DAffine3| {
            let key = self.part_key[item_part[i] as usize];
            let proxy = self.low.get(key).cloned().flatten().and_then(|m| m.proxy(xf))?;
            let holes = self.holes[key].iter().map(|&(o, a)| (xf.transform_point3(o), xf.matrix3 * a)).collect();
            Some(Arc::new(if self.toothed[key] { proxy.without_hull() } else { proxy.with_holes(holes) }))
        };
        let world = World::new(items, skip, &bake);
        Interference { world: Arc::new(world), item_part: Arc::new(item_part) }
    }
}

/// The solver's contact stops for the part `pairs` a model names (`CONTACT` lines): a collision
/// world of just those parts, built on this thread from the Low LOD meshes in the mesh cache
/// (headless: `--report`).
pub fn contact_collider(
    lib: &kb_ldraw::Library,
    cache: &kb_mesh::MeshCache,
    loaded: &LoadedScene,
    conn: &ConnView,
    pairs: &[(u32, u32)],
) -> kb_mech::Collider {
    let settings = kb_mesh::BakeSettings { lod: kb_mesh::Lod::Low, ..Default::default() };
    let mut wanted = vec![false; loaded.keys.len()];
    for &(a, b) in pairs {
        for p in [a, b] {
            if let Some(&inst) = conn.inst_of.get(p as usize) {
                wanted[loaded.instance_key[inst as usize] as usize] = true;
            }
        }
    }
    let low: Vec<Option<Arc<LowMesh>>> = loaded
        .keys
        .par_iter()
        .enumerate()
        .map(|(k, key)| match key {
            kb_mesh::MeshKey::Library(n) if wanted[k] => cache.get(lib, n, &settings).map(|m| Arc::new(LowMesh::from_mesh(&m))),
            _ => None,
        })
        .collect();
    collider_from(&low, loaded, conn, pairs)
}

/// The solver's contact stops for the part `pairs`, from Low LOD meshes already at hand.
pub fn collider_from(low: &[Option<Arc<LowMesh>>], loaded: &LoadedScene, conn: &ConnView, pairs: &[(u32, u32)]) -> kb_mech::Collider {
    let parts: Vec<u32> = pairs.iter().flat_map(|&(a, b)| [a, b]).collect();
    let ix = WorldInput::gather(low, loaded, conn).only(&parts).build();
    kb_mech::Collider {
        world: ix.world,
        item_part: ix.item_part,
        pairs: pairs.to_vec(),
        all: false,
        skip: Vec::new(),
        own_only: Vec::new(),
        gears: spur_gears(conn),
    }
}

/// Live contacts (real physics): every part stops against every other it would run into, less
/// parts joined to each other and gears in mesh, plus the model's `CONTACT` `pairs`. The parts
/// the model leaves out (`NOCONTACTS`) stop only against their own vehicle's parts (a bucket on
/// its cart) and their named pairs.
pub fn collider_all(low: &[Option<Arc<LowMesh>>], loaded: &LoadedScene, conn: &ConnView, pairs: &[(u32, u32)]) -> kb_mech::Collider {
    // (Track a vehicle keeps to is its path, not something to run into.)
    let track = conn.graph.floor.as_ref().map_or(&[][..], |f| &f.track_parts[..]);
    let input = WorldInput::gather(low, loaded, conn);
    let ix = if track.is_empty() {
        input.build()
    } else {
        let named: Vec<u32> = pairs.iter().flat_map(|&(a, b)| [a, b]).collect();
        let keep: Vec<u32> = (0..conn.inst_of.len() as u32).filter(|p| !track.contains(p) || named.contains(p)).collect();
        input.only(&keep).build()
    };
    let mut own_only = conn.overrides.no_contacts.clone();
    own_only.sort_unstable();
    own_only.dedup();
    // (Parts that overlap where they are built never count: the world compares with that.)
    let skip = never_stop(conn);
    kb_mech::Collider {
        world: ix.world,
        item_part: ix.item_part,
        pairs: pairs.to_vec(),
        all: true,
        skip,
        own_only,
        gears: spur_gears(conn),
    }
}

/// The spur gears of the model: graph part, centre and axis where built (model space).
fn spur_gears(conn: &ConnView) -> Vec<(u32, glam::DVec3, glam::DVec3)> {
    conn.parts
        .iter()
        .enumerate()
        .flat_map(|(p, part)| {
            part.data.features.iter().filter_map(move |f| match f {
                kb_partdata::FeatureR::Gear {
                    kind: kb_partdata::GearKind::Spur | kb_partdata::GearKind::DoubleBevel,
                    center,
                    axis,
                    ..
                } => Some((p as u32, part.xform.transform_point3(*center), (part.xform.matrix3 * *axis).normalize_or_zero())),
                _ => None,
            })
        })
        .collect()
}

/// [`collider_all`] with the Low LOD meshes taken from the mesh cache (headless).
pub fn contact_collider_all(
    lib: &kb_ldraw::Library,
    cache: &kb_mesh::MeshCache,
    loaded: &LoadedScene,
    conn: &ConnView,
    pairs: &[(u32, u32)],
) -> kb_mech::Collider {
    let settings = kb_mesh::BakeSettings { lod: kb_mesh::Lod::Low, ..Default::default() };
    let low: Vec<Option<Arc<LowMesh>>> = loaded
        .keys
        .par_iter()
        .map(|key| match key {
            kb_mesh::MeshKey::Library(n) => cache.get(lib, n, &settings).map(|m| Arc::new(LowMesh::from_mesh(&m))),
            _ => None,
        })
        .collect();
    collider_all(&low, loaded, conn, pairs)
}

/// Graph part pairs that never stop each other, smaller first and sorted: parts a joint joins
/// (they fit into each other by design), gears in mesh, and pairs the model switches off.
fn never_stop(conn: &ConnView) -> Vec<(u32, u32)> {
    let g = &conn.graph;
    let pair = |a: u32, b: u32| (a.min(b), a.max(b));
    let mut out: Vec<(u32, u32)> = g.joints.iter().map(|j| pair(j.a, j.b)).collect();
    out.extend(g.meshes.iter().map(|m| pair(m.a.0, m.b.0)));
    out.extend(g.racks.iter().flat_map(|r| r.racks.iter().map(move |k| pair(r.gear.0, k.0))));
    out.extend(conn.overrides.contacts_off.iter().map(|&(a, b)| pair(a, b)));
    out.sort_unstable();
    out.dedup();
    out
}

impl Interference {
    /// Hits at the mechanism's current pose.
    pub fn check(&self, mech: &Mechanism) -> Vec<Hit> {
        let angle = first_driver_angle(mech);
        self.world
            .check(&mech.poses)
            .into_iter()
            .map(|(a, b)| Hit {
                a: self.item_part[a as usize],
                b: self.item_part[b as usize],
                t: mech.t,
                angle_deg: angle,
                q: mech.q.clone(),
                close_at_rest: self.world.close_at_rest(a, b),
            })
            .collect()
    }

    /// Drives `mech` through its cycle (see [`run_cycle`]) in `steps` steps per driver turn and
    /// returns the first hit of every pair.
    pub fn sweep(&self, mut mech: Mechanism, steps: usize) -> Sweep {
        // The sweep finds where parts would pass through each other, so nothing stops them here.
        mech.set_collider(None);
        let mut seen = HashSet::new();
        let mut hits = Vec::new();
        let cover = run_cycle(&mut mech, steps, |m| {
            for h in self.check(m) {
                if seen.insert((h.a, h.b)) {
                    hits.push(h);
                }
            }
        });
        Sweep { hits, turns: cover.turns, cycle: cover.cycle }
    }
}

impl Interference {
    /// Plays one loop of `timeline` from the rest pose, checking every `every` seconds, and
    /// returns the first hit of every pair (with its time on the timeline).
    pub fn sweep_timeline(&self, mut mech: Mechanism, timeline: &crate::timeline::Timeline, every: f64) -> Sweep {
        mech.set_collider(None);
        mech.reset();
        let mut seen = HashSet::new();
        let mut hits = Vec::new();
        let dt = 1.0 / 240.0;
        let mut next = 0.0;
        while mech.t <= timeline.length + 1e-9 {
            if mech.t >= next - 1e-9 {
                for h in self.check(&mech) {
                    if seen.insert((h.a, h.b)) {
                        hits.push(h);
                    }
                }
                next += every;
            }
            let t = mech.t;
            timeline.apply(&mut mech, None, t);
            mech.step(dt);
        }
        Sweep { hits, turns: 0, cycle: true }
    }
}

/// The hits of a sweep and how much of the mechanism's cycle it covered.
#[derive(Debug, Clone, Default)]
pub struct Sweep {
    pub hits: Vec<Hit>,
    /// Driver turns swept.
    pub turns: usize,
    /// The mechanism was back at rest after the last turn: the whole cycle was checked.
    pub cycle: bool,
}

/// The first driver's angle from the rest pose (degrees).
fn first_driver_angle(mech: &Mechanism) -> Option<f64> {
    let d = mech.drivers.first()?;
    let k = mech.bodies[d.body as usize].coord?;
    Some(mech.q[k].to_degrees())
}
