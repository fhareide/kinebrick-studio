//! Welding, crease-aware smooth normals and final vertex assembly (S02 §2).

use crate::{CondVertex, PartMesh, Vertex, vflags};
use glam::DVec3;
use kb_ldraw::{ColorCode, ColourTable, EdgeColour};
use kb_math::det::Det;
use std::collections::{HashMap, HashSet};
use std::hash::{BuildHasherDefault, Hasher};

/// FxHash (as used by rustc): much faster than SipHash for small integer keys. Not DoS
/// resistant, which does not matter for mesh welding.
#[derive(Default, Clone, Copy)]
struct Fx(u64);

impl Hasher for Fx {
    fn write(&mut self, bytes: &[u8]) {
        for c in bytes.chunks(8) {
            let mut b = [0u8; 8];
            b[..c.len()].copy_from_slice(c);
            self.write_u64(u64::from_le_bytes(b));
        }
    }
    fn write_u64(&mut self, i: u64) {
        self.0 = (self.0.rotate_left(5) ^ i).wrapping_mul(0x51_7c_c1_b7_27_22_0a_95);
    }
    fn write_u32(&mut self, i: u32) {
        self.write_u64(u64::from(i));
    }
    fn write_i64(&mut self, i: i64) {
        self.write_u64(i as u64);
    }
    fn write_i32(&mut self, i: i32) {
        self.write_u64(u64::from(i as u32));
    }
    fn write_usize(&mut self, i: usize) {
        self.write_u64(i as u64);
    }
    fn finish(&self) -> u64 {
        self.0
    }
}

type FxMap<K, V> = HashMap<K, V, BuildHasherDefault<Fx>>;
type FxSet<K> = HashSet<K, BuildHasherDefault<Fx>>;

/// Colour of a face or line before resolution against the colour table.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub(crate) enum Slot {
    Main,
    Edge,
    Code(ColorCode),
    EdgeOf(ColorCode),
}

pub(crate) struct RawTri {
    pub p: [DVec3; 3],
    pub slot: Slot,
    pub two_sided: bool,
}

#[derive(Default)]
pub(crate) struct RawMesh {
    pub tris: Vec<RawTri>,
    pub lines: Vec<(DVec3, DVec3, Slot)>,
    pub cond: Vec<([DVec3; 4], Slot)>,
}

/// Unknown colours render magenta so they are easy to spot.
const MISSING_RGBA: u32 = 0xFFFF00FF;

fn pack(r: u8, g: u8, b: u8, a: u8) -> u32 {
    u32::from_le_bytes([r, g, b, a])
}

fn resolve(slot: Slot, colours: &ColourTable) -> (u32, u32) {
    match slot {
        Slot::Main => (0, vflags::INHERIT_MAIN),
        Slot::Edge => (0, vflags::INHERIT_EDGE),
        Slot::Code(c) => (colours.rgba(c).map_or(MISSING_RGBA, |[r, g, b, a]| pack(r, g, b, a)), 0),
        Slot::EdgeOf(c) => {
            let rgba = match colours.get(c).map(|d| d.edge) {
                Some(EdgeColour::Rgb([r, g, b])) => pack(r, g, b, 255),
                Some(EdgeColour::Code(e)) => colours.rgba(ColorCode(e)).map_or(MISSING_RGBA, |[r, g, b, _]| pack(r, g, b, 255)),
                None => pack(0x33, 0x33, 0x33, 255),
            };
            (rgba, 0)
        }
    }
}

type QPos = (i64, i64, i64);

fn quantize(p: DVec3) -> QPos {
    ((p.x * 1000.0).round() as i64, (p.y * 1000.0).round() as i64, (p.z * 1000.0).round() as i64)
}

fn find(p: &mut [usize], mut x: usize) -> usize {
    while p[x] != x {
        p[x] = p[p[x]];
        x = p[x];
    }
    x
}

pub(crate) fn build_mesh(raw: &RawMesh, colours: &ColourTable, crease_deg: f64) -> PartMesh {
    let cos_crease = crease_deg.to_radians().dcos();

    // 1. Weld positions.
    let mut vid: FxMap<QPos, u32> = FxMap::default();
    let mut positions: Vec<DVec3> = Vec::new();
    let mut weld = |p: DVec3| -> u32 {
        *vid.entry(quantize(p)).or_insert_with(|| {
            positions.push(p);
            (positions.len() - 1) as u32
        })
    };
    struct Face {
        v: [u32; 3],
        n: DVec3,
        slot: Slot,
        two_sided: bool,
    }
    let mut faces = Vec::with_capacity(raw.tris.len());
    for t in &raw.tris {
        let v = t.p.map(&mut weld);
        if v[0] == v[1] || v[1] == v[2] || v[0] == v[2] {
            continue; // degenerate after welding
        }
        let n = (t.p[1] - t.p[0]).cross(t.p[2] - t.p[0]);
        if n.length_squared() < 1e-14 {
            continue;
        }
        faces.push(Face { v, n: n.normalize(), slot: t.slot, two_sided: t.two_sided });
    }

    // 2. Hard edges from type-2 lines.
    let hard: FxSet<(u32, u32)> = raw
        .lines
        .iter()
        .filter_map(|(a, b, _)| {
            let (a, b) = (*vid.get(&quantize(*a))?, *vid.get(&quantize(*b))?);
            Some((a.min(b), a.max(b)))
        })
        .collect();

    // 3. Incident corners per vertex, as a compressed (CSR) list.
    let mut start = vec![0u32; positions.len() + 1];
    for f in &faces {
        for &v in &f.v {
            start[v as usize + 1] += 1;
        }
    }
    for i in 0..positions.len() {
        start[i + 1] += start[i];
    }
    let mut fill = start.clone();
    let mut corners = vec![(0u32, 0u8); faces.len() * 3];
    for (fi, f) in faces.iter().enumerate() {
        for (ci, &v) in f.v.iter().enumerate() {
            corners[fill[v as usize] as usize] = (fi as u32, ci as u8);
            fill[v as usize] += 1;
        }
    }

    // 4. Smoothing groups per vertex: incident faces joined across soft shared edges.
    let mut corner_normal = vec![[DVec3::ZERO; 3]; faces.len()];
    let mut uf: Vec<usize> = Vec::new();
    let mut sums: Vec<DVec3> = Vec::new();
    for v in 0..positions.len() {
        let inc = &corners[start[v] as usize..start[v + 1] as usize];
        let v = v as u32;
        uf.clear();
        uf.extend(0..inc.len());
        for i in 0..inc.len() {
            for j in i + 1..inc.len() {
                let (fa, fb) = (&faces[inc[i].0 as usize], &faces[inc[j].0 as usize]);
                if fa.n.dot(fb.n) < cos_crease {
                    continue;
                }
                let shared = fa.v.iter().find(|&&w| w != v && fb.v.contains(&w));
                let Some(&w) = shared else { continue };
                if hard.contains(&(v.min(w), v.max(w))) {
                    continue;
                }
                let (ra, rb) = (find(&mut uf, i), find(&mut uf, j));
                uf[ra] = rb;
            }
        }
        sums.clear();
        sums.resize(inc.len(), DVec3::ZERO);
        let corner_angle = |f: &Face, c: usize| {
            let p = |k: usize| positions[f.v[k] as usize];
            let (a, b) = (p((c + 1) % 3) - p(c), p((c + 2) % 3) - p(c));
            a.angle_between(b)
        };
        for (k, &(fi, ci)) in inc.iter().enumerate() {
            let f = &faces[fi as usize];
            let root = find(&mut uf, k);
            sums[root] += f.n * corner_angle(f, ci as usize);
        }
        for (k, &(fi, ci)) in inc.iter().enumerate() {
            let n = sums[find(&mut uf, k)].normalize_or(faces[fi as usize].n);
            corner_normal[fi as usize][ci as usize] = n;
        }
    }

    // 5. Assemble deduplicated vertices.
    let mut mesh = PartMesh::default();
    // (welded position, quantized normal, colour, flags) → output vertex
    type CornerKey = (u32, (i32, i32, i32), u32, u32);
    let mut dedup: FxMap<CornerKey, u32> = FxMap::default();
    let mut emit = |mesh: &mut PartMesh, v: u32, n: DVec3, rgba: u32, flags: u32| -> u32 {
        let nq = ((n.x * 1000.0) as i32, (n.y * 1000.0) as i32, (n.z * 1000.0) as i32);
        *dedup.entry((v, nq, rgba, flags)).or_insert_with(|| {
            mesh.vertices.push(Vertex { pos: positions[v as usize].as_vec3().into(), normal: n.as_vec3().into(), color: rgba, flags });
            (mesh.vertices.len() - 1) as u32
        })
    };
    // Faces in a translucent fixed colour go last, so the opaque rest can be drawn with depth writes.
    let mut translucent = Vec::new();
    for (fi, f) in faces.iter().enumerate() {
        let (rgba, flags) = resolve(f.slot, colours);
        let mut tri: Vec<u32> = std::array::from_fn::<u32, 3, _>(|c| emit(&mut mesh, f.v[c], corner_normal[fi][c], rgba, flags)).into();
        if f.two_sided {
            let back: [u32; 3] = std::array::from_fn(|c| emit(&mut mesh, f.v[c], -corner_normal[fi][c], rgba, flags));
            tri.extend_from_slice(&[back[0], back[2], back[1]]);
        }
        let out = if flags == 0 && (rgba >> 24) < 255 { &mut translucent } else { &mut mesh.indices };
        out.extend(tri);
    }
    mesh.translucent_indices = translucent.len() as u32;
    mesh.indices.extend(translucent);
    for (a, b, slot) in &raw.lines {
        let (color, flags) = resolve(*slot, colours);
        for p in [a, b] {
            mesh.edges.push(Vertex { pos: p.as_vec3().into(), normal: [0.0; 3], color, flags });
        }
    }
    for (p, slot) in &raw.cond {
        let (color, flags) = resolve(*slot, colours);
        let f = |v: DVec3| -> [f32; 3] { v.as_vec3().into() };
        mesh.cond_edges.push(CondVertex { pos: f(p[0]), other: f(p[1]), ctrl_a: f(p[2]), ctrl_b: f(p[3]), color, flags });
        mesh.cond_edges.push(CondVertex { pos: f(p[1]), other: f(p[0]), ctrl_a: f(p[2]), ctrl_b: f(p[3]), color, flags });
    }
    mesh.compute_bounds();
    mesh
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tri(a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> RawTri {
        RawTri { p: [a.into(), b.into(), c.into()], slot: Slot::Main, two_sided: false }
    }

    /// Two faces of a cube corner meeting at 90°, and a gentle 10° fold.
    #[test]
    fn creases_split_normals_and_soft_folds_smooth() {
        let colours = ColourTable::default();
        let sharp = RawMesh {
            tris: vec![tri([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]), tri([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0])],
            ..Default::default()
        };
        let m = build_mesh(&sharp, &colours, 60.0);
        assert_eq!(m.vertices.len(), 6, "90° edge keeps separate normals");

        let z = 10f64.to_radians().dsin();
        let soft = RawMesh {
            tris: vec![tri([0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]), tri([0.0, 0.0, 0.0], [0.0, z, -1.0], [1.0, 0.0, 0.0])],
            ..Default::default()
        };
        let m = build_mesh(&soft, &colours, 60.0);
        assert_eq!(m.vertices.len(), 4, "shared edge vertices are smoothed and shared");

        // The same fold with an edge line on it stays hard.
        let mut hard = soft;
        hard.lines.push((DVec3::ZERO, DVec3::X, Slot::Edge));
        let m = build_mesh(&hard, &colours, 60.0);
        assert_eq!(m.vertices.len(), 6);
    }
}
