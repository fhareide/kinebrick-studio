//! The live shape of a flexible part (plan `swept-curves.md`, phase 2): its pieces' baked meshes
//! bent along the path straight into one mesh, with no LDraw text to write, parse and bake.
//!
//! A stretched body (a tube, hose or cable) is bent in short pieces, [`RING`] apart, each turned
//! with the path's smooth frame ([`CurvePath::smooth_frame`]), so neighbouring pieces share their
//! rings and the tube shades round a bend without facets. A pitched body's pieces (a flexible
//! axle's segments) are bent the same way; the end pieces (plugs, fittings, end caps) are rigid
//! and placed as they are in the member file.

use super::{CurvePath, PieceMeshes};
use glam::{DAffine3, DVec3};
use kb_mesh::{CondVertex, PartMesh, Vertex};
use kb_partdata::flex::{PathFamily, Piece};

/// A stretched body is bent in pieces this long (LDU): its rings are this far apart.
pub const RING: f64 = 2.0;

/// The part along `path`, in its member's frame, from its pieces' baked `meshes`. `None` when a
/// piece's mesh is missing (draw it from the member's lines instead).
pub fn sweep(fam: &PathFamily, path: &CurvePath, meshes: &PieceMeshes) -> Option<PartMesh> {
    let mut out = Out::default();
    for p in fam.pieces(path.length, RING) {
        let mesh = (meshes.0)(&p.file)?;
        if p.len > 0.0 {
            out.bent(&mesh, path, &p);
        } else {
            out.placed(&mesh, path.frame(p.s) * p.local);
        }
    }
    Some(out.finish())
}

/// A mesh being put together: opaque and translucent faces kept apart (translucent go last).
#[derive(Default)]
struct Out {
    vertices: Vec<Vertex>,
    opaque: Vec<u32>,
    translucent: Vec<u32>,
    edges: Vec<Vertex>,
    cond: Vec<CondVertex>,
    missing: Vec<String>,
}

fn f3(v: [f32; 3]) -> DVec3 {
    DVec3::new(f64::from(v[0]), f64::from(v[1]), f64::from(v[2]))
}

fn to3(v: DVec3) -> [f32; 3] {
    v.as_vec3().into()
}

impl Out {
    /// `mesh`'s faces with each vertex moved by `pos` and its normal by `normal`, wound the other
    /// way when `flip`.
    fn faces(&mut self, mesh: &PartMesh, pos: impl Fn(DVec3) -> DVec3, normal: impl Fn(DVec3, DVec3) -> DVec3, flip: bool) {
        let base = self.vertices.len() as u32;
        self.vertices.extend(mesh.vertices.iter().map(|v| {
            let p = f3(v.pos);
            Vertex { pos: to3(pos(p)), normal: to3(normal(p, f3(v.normal))), ..*v }
        }));
        let split = mesh.indices.len() - mesh.translucent_indices as usize;
        for (k, t) in mesh.indices.as_chunks::<3>().0.iter().enumerate() {
            let t = if flip { [t[0], t[2], t[1]] } else { *t };
            let to = if k * 3 < split { &mut self.opaque } else { &mut self.translucent };
            to.extend(t.map(|i| base + i));
        }
        self.missing.extend(mesh.missing.iter().cloned());
    }

    /// A rigid piece placed by `x`.
    fn placed(&mut self, mesh: &PartMesh, x: DAffine3) {
        let nx = x.matrix3.inverse().transpose();
        let flip = x.matrix3.determinant() < 0.0;
        self.faces(mesh, |p| x.transform_point3(p), |_, n| (nx * n).normalize_or_zero(), flip);
        let at = |v: &Vertex| Vertex { pos: to3(x.transform_point3(f3(v.pos))), ..*v };
        self.edges.extend(mesh.edges.iter().map(at));
        self.cond.extend(mesh.cond_edges.iter().map(|c| CondVertex {
            pos: to3(x.transform_point3(f3(c.pos))),
            other: to3(x.transform_point3(f3(c.other))),
            ctrl_a: to3(x.transform_point3(f3(c.ctrl_a))),
            ctrl_b: to3(x.transform_point3(f3(c.ctrl_b))),
            ..*c
        }));
    }

    /// Body piece `p` bent along `path`: a point `x` along the run in the piece goes to the
    /// path's smooth frame `p.s + x` along, across it as it was. Edges and conditional lines
    /// across the run at the piece's ends are left out, so the body has no rings where its
    /// pieces meet.
    fn bent(&mut self, mesh: &PartMesh, path: &CurvePath, p: &Piece) {
        let local = p.local;
        let nl = local.matrix3.inverse().transpose();
        let flip = local.matrix3.determinant() < 0.0;
        // A piece's points lie on a few rings across the run (its two ends, for a tube): each
        // ring's frame is found once.
        let frames = std::cell::RefCell::new(Vec::<(f64, DAffine3)>::with_capacity(4));
        let at = |q: DVec3| -> (DAffine3, DVec3) {
            let q = local.transform_point3(q);
            let mut fs = frames.borrow_mut();
            let f = match fs.iter().find(|(x, _)| (x - q.x).abs() < 1e-6) {
                Some((_, f)) => *f,
                None => {
                    let f = path.smooth_frame(p.s + q.x);
                    fs.push((q.x, f));
                    f
                }
            };
            (f, q)
        };
        let pos = |v: DVec3| {
            let (f, q) = at(v);
            f.transform_point3(DVec3::new(0.0, q.y, q.z))
        };
        self.faces(mesh, pos, |v, n| (at(v).0.matrix3 * (nl * n)).normalize_or_zero(), flip);
        let run = |v: DVec3| local.transform_point3(v).x;
        let at_joint = |a: DVec3, b: DVec3| [0.0, p.len].iter().any(|&x| (run(a) - x).abs() < 1e-3 && (run(b) - x).abs() < 1e-3);
        for e in mesh.edges.as_chunks::<2>().0 {
            let (a, b) = (f3(e[0].pos), f3(e[1].pos));
            if !at_joint(a, b) {
                self.edges.push(Vertex { pos: to3(pos(a)), ..e[0] });
                self.edges.push(Vertex { pos: to3(pos(b)), ..e[1] });
            }
        }
        for c in mesh.cond_edges.as_chunks::<2>().0 {
            let (a, b) = (f3(c[0].pos), f3(c[0].other));
            if at_joint(a, b) {
                continue;
            }
            let (pa, pb) = (to3(pos(a)), to3(pos(b)));
            let (ca, cb) = (to3(pos(f3(c[0].ctrl_a))), to3(pos(f3(c[0].ctrl_b))));
            self.cond.push(CondVertex { pos: pa, other: pb, ctrl_a: ca, ctrl_b: cb, ..c[0] });
            self.cond.push(CondVertex { pos: pb, other: pa, ctrl_a: ca, ctrl_b: cb, ..c[1] });
        }
    }

    fn finish(self) -> PartMesh {
        let translucent_indices = self.translucent.len() as u32;
        let mut indices = self.opaque;
        indices.extend(self.translucent);
        let mut missing = self.missing;
        missing.sort_unstable();
        missing.dedup();
        let mut m = PartMesh {
            vertices: self.vertices,
            indices,
            edges: self.edges,
            cond_edges: self.cond,
            translucent_indices,
            missing,
            ..Default::default()
        };
        m.compute_bounds();
        m
    }
}
