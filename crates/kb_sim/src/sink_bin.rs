//! The bin a ball run's sink is shown as ([`kb_physics::SinkBin`]): the standard bin that comes
//! with the app (`data/bins/gbc-bin.ldr`) or a model of the builder's own. Its inside is found as
//! the input bins are, and the sink box takes its size.

use glam::{DAffine3, DVec3};
use kb_ldraw::{ColorCode, Library, PartName};
use kb_mesh::{BakeSettings, Lod, MeshCache, MeshKey};
use kb_partdata::PartDataStore;
use kb_physics::{BodyMesh, SinkBin, Zone};
use std::path::{Path, PathBuf};

/// A bin model, ready to place.
#[derive(Debug, Clone)]
pub struct BinModel {
    pub parts: Vec<(PartName, ColorCode, DAffine3)>,
    /// Its inside, in its own coordinates (LDU, −Y up).
    pub inside: Zone,
    /// Its lowest point (largest Y) and its footprint (X, Z corners).
    pub bottom: f64,
    pub lo: [f64; 2],
    pub hi: [f64; 2],
}

/// The file of `bin`: the app's own, or the builder's (a relative name: beside the model).
pub fn path(bin: &SinkBin, model: &Path) -> Option<PathBuf> {
    match &bin.file {
        None => Some(crate::conn_view::find_data_dir()?.join("bins").join("gbc-bin.ldr")),
        Some(f) => {
            let f = PathBuf::from(f);
            Some(if f.is_relative() { model.parent()?.join(f) } else { f })
        }
    }
}

/// How `file` is named in a setup for `model`: by its name alone when it is beside the model.
pub fn name_for(file: &Path, model: &Path) -> String {
    match (file.parent(), model.parent(), file.file_name()) {
        (Some(a), Some(b), Some(name)) if a == b => name.to_string_lossy().into_owned(),
        _ => file.to_string_lossy().into_owned(),
    }
}

pub fn load(lib: &Library, cache: &MeshCache, store: &PartDataStore, path: &Path) -> Result<BinModel, String> {
    let name = || path.file_name().map_or_else(String::new, |f| f.to_string_lossy().into_owned());
    let loaded = crate::loader::load_scene(lib, store, path).map_err(|e| format!("{}: {e}", name()))?;
    let settings = BakeSettings { lod: Lod::Low, ..Default::default() };
    let mut mesh = BodyMesh::default();
    let mut parts = Vec::new();
    for inst in &loaded.scene.instances {
        let MeshKey::Library(part) = &inst.mesh else { continue };
        let xform = inst.xform;
        parts.push((part.clone(), inst.color, xform));
        let Some(m) = cache.get(lib, part, &settings) else { continue };
        let base = mesh.vertices.len() as u32;
        mesh.vertices.extend(m.vertices.iter().map(|v| xform.transform_point3(DVec3::from(v.pos.map(f64::from))).to_array()));
        mesh.indices.extend(m.indices.as_chunks::<3>().0.iter().map(|t| t.map(|i| base + i)));
    }
    if mesh.vertices.is_empty() {
        return Err(format!("{}: no parts to show as a bin", name()));
    }
    let all = mesh.vertices.iter().map(|&v| DVec3::from(v));
    let (lo, hi) = all.fold((DVec3::MAX, DVec3::MIN), |(a, b), v| (a.min(v), b.max(v)));
    let inside = kb_physics::find_bins(&mesh, &crate::balls::standard()).first().map_or(
        // No inside found (not a bin of the standard's kind): its box, less a wall and a floor.
        Zone { lo: [lo.x + 20.0, lo.y, lo.z + 20.0], hi: [hi.x - 20.0, hi.y - 16.0, hi.z - 20.0] },
        |b| Zone { lo: [b.lo[0], b.rim_y, b.lo[1]], hi: [b.hi[0], b.floor_y, b.hi[1]] },
    );
    Ok(BinModel { parts, inside, bottom: hi.y, lo: [lo.x, lo.z], hi: [hi.x, hi.z] })
}

impl BinModel {
    /// Where the bin goes for `sink`: its inside floor on the sink's floor, under its middle.
    pub fn offset(&self, sink: &Zone) -> DVec3 {
        let (a, b) = (self.inside.center(), sink.center());
        DVec3::new(b[0] - a[0], sink.hi[1] - self.inside.hi[1], b[2] - a[2])
    }

    /// The sink of its inside's size, with the middle and floor of `around`.
    pub fn fitted(&self, around: &Zone) -> Zone {
        let size = [0, 1, 2].map(|k| self.inside.hi[k] - self.inside.lo[k]);
        let c = around.center();
        Zone {
            lo: [c[0] - size[0] * 0.5, around.hi[1] - size[1], c[2] - size[2] * 0.5],
            hi: [c[0] + size[0] * 0.5, around.hi[1], c[2] + size[2] * 0.5],
        }
    }

    /// Whether the bin under `sink` has a wall (or its floor) through the module's parts (`meshes`,
    /// at rest). A part reaching in from above, over the rim, is not an overlap.
    pub fn overlaps(&self, meshes: &[BodyMesh], sink: &Zone) -> bool {
        let walls = self.walls(self.offset(sink));
        let around = walls.iter().fold((DVec3::MAX, DVec3::MIN), |(a, b), w| (a.min(w.0), b.max(w.1)));
        hits(&triangles_in(meshes, around), &walls)
    }

    /// The sink of this bin standing on the table under `at` (X, Z): the nearest place, up to ten
    /// studs away, where no wall goes through the module. `false`: there is none, and it is at `at`.
    pub fn sink_at(&self, meshes: &[BodyMesh], bottom: f64, at: [f64; 2]) -> (Zone, bool) {
        const STEPS: i32 = 10;
        let floor = bottom - (self.bottom - self.inside.hi[1]);
        let sink = |c: [f64; 2]| self.fitted(&Zone { lo: [c[0], floor, c[1]], hi: [c[0], floor, c[1]] });
        // The triangles anywhere a wall could be, once.
        let reach = f64::from(STEPS) * 20.0;
        let (mut lo, mut hi) = (DVec3::MAX, DVec3::MIN);
        for (a, b) in self.walls(self.offset(&sink(at))) {
            (lo, hi) = (lo.min(a), hi.max(b));
        }
        let around = triangles_in(meshes, (lo - DVec3::new(reach, 0.0, reach), hi + DVec3::new(reach, 0.0, reach)));
        let mut moves: Vec<(i32, i32)> = (-STEPS..=STEPS).flat_map(|x| (-STEPS..=STEPS).map(move |z| (x, z))).collect();
        moves.sort_by_key(|&(x, z)| x * x + z * z);
        let clear = moves
            .into_iter()
            .map(|(x, z)| sink([at[0] + f64::from(x) * 20.0, at[1] + f64::from(z) * 20.0]))
            .find(|s| !hits(&around, &self.walls(self.offset(s))));
        clear.map_or_else(|| (sink(at), false), |s| (s, true))
    }

    /// The four walls and the floor of the bin moved by `offset`, as boxes (low and high corners),
    /// each a little small so that touching is not overlapping.
    fn walls(&self, offset: DVec3) -> [(DVec3, DVec3); 5] {
        const TOUCH: f64 = 0.5;
        let (i, rim, base) = (&self.inside, self.inside.lo[1], self.bottom);
        let slab = |x: [f64; 2], y: [f64; 2], z: [f64; 2]| {
            let (a, b) = (DVec3::new(x[0], y[0], z[0]), DVec3::new(x[1], y[1], z[1]));
            (a + offset + DVec3::splat(TOUCH), b + offset - DVec3::splat(TOUCH))
        };
        let (x, z, y) = ([self.lo[0], self.hi[0]], [self.lo[1], self.hi[1]], [rim, base]);
        [
            slab([x[0], i.lo[0]], y, z),
            slab([i.hi[0], x[1]], y, z),
            slab(x, y, [z[0], i.lo[2]]),
            slab(x, y, [i.hi[2], z[1]]),
            slab(x, [i.hi[1], base], z),
        ]
    }
}

type Triangle = [DVec3; 3];

/// The triangles whose bounds reach into the box.
fn triangles_in(meshes: &[BodyMesh], (lo, hi): (DVec3, DVec3)) -> Vec<Triangle> {
    meshes
        .iter()
        .flat_map(|m| m.indices.iter().map(|t| t.map(|i| DVec3::from(m.vertices[i as usize]))))
        .filter(|t| {
            let (a, b) = (t[0].min(t[1]).min(t[2]), t[0].max(t[1]).max(t[2]));
            a.cmple(hi).all() && b.cmpge(lo).all()
        })
        .collect()
}

fn hits(triangles: &[Triangle], boxes: &[(DVec3, DVec3)]) -> bool {
    boxes.iter().filter(|(lo, hi)| lo.cmple(*hi).all()).any(|&(lo, hi)| triangles.iter().any(|t| crosses(t, lo, hi)))
}

/// Whether the triangle and the box share a point (separating axes: the box's, the triangle's
/// normal and the nine edge crosses).
fn crosses(t: &Triangle, lo: DVec3, hi: DVec3) -> bool {
    let (c, half) = ((lo + hi) * 0.5, (hi - lo) * 0.5);
    let v = t.map(|p| p - c);
    let (a, b) = (v[0].min(v[1]).min(v[2]), v[0].max(v[1]).max(v[2]));
    if a.cmpgt(half).any() || b.cmplt(-half).any() {
        return false;
    }
    let apart = |axis: DVec3| {
        let p = v.map(|q| q.dot(axis));
        let r = half.dot(axis.abs());
        p[0].min(p[1]).min(p[2]) > r || p[0].max(p[1]).max(p[2]) < -r
    };
    let edges = [v[1] - v[0], v[2] - v[1], v[0] - v[2]];
    !apart(edges[0].cross(edges[1])) && !edges.iter().any(|&e| [DVec3::X, DVec3::Y, DVec3::Z].iter().any(|&u| apart(u.cross(e))))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A bin 200 × 200 outside, 160 × 160 inside, 240 tall on a floor 16 thick.
    fn bin() -> BinModel {
        let inside = Zone { lo: [-80.0, -240.0, -80.0], hi: [80.0, -16.0, 80.0] };
        BinModel { parts: Vec::new(), inside, bottom: 0.0, lo: [-100.0, -100.0], hi: [100.0, 100.0] }
    }

    /// A thin upright post: two triangles from `y[0]` to `y[1]` at `x`, `z`.
    fn post(x: f64, z: f64, y: [f64; 2]) -> Vec<BodyMesh> {
        let vertices = vec![[x - 5.0, y[0], z], [x + 5.0, y[0], z], [x + 5.0, y[1], z], [x - 5.0, y[1], z]];
        vec![BodyMesh { vertices, indices: vec![[0, 1, 2], [0, 2, 3]] }]
    }

    #[test]
    fn walls_stay_clear_of_the_module() {
        let bin = bin();
        let (empty, clear) = bin.sink_at(&[], 0.0, [0.0, 0.0]);
        assert!(clear);
        assert_eq!((empty.lo, empty.hi), ([-80.0, -240.0, -80.0], [80.0, -16.0, 80.0]));
        // A post through the rim's height and far over it, where a wall would be.
        let tall = post(90.0, 0.0, [0.0, -600.0]);
        assert!(bin.overlaps(&tall, &empty));
        let (moved, clear) = bin.sink_at(&tall, 0.0, [0.0, 0.0]);
        assert!(clear && !bin.overlaps(&tall, &moved) && moved.center() != empty.center());
        // A chute's end inside the bin, coming from above, is not in a wall.
        assert!(!bin.overlaps(&post(0.0, 0.0, [-100.0, -400.0]), &empty));
        // Nor is one passing over the rim.
        assert!(!bin.overlaps(&post(90.0, 0.0, [-260.0, -400.0]), &empty));
    }
}
