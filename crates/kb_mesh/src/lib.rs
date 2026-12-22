//! Mesh baking (spec: `docs/specs/S02-mesh-baking.md`).
//!
//! - [`bake`]: flattens an LDraw part's reference tree into one colour-agnostic [`PartMesh`]
//!   (BFC-correct CCW triangles, smooth normals with creases, edge and conditional lines).
//! - [`MeshCache`]: disk cache of baked meshes keyed by library state and bake settings.
//! - [`flatten_scene`]: turns a model (`.ldr`/`.mpd`) into a flat list of part instances.

mod bake;
mod cache;
mod scene;
mod smooth;

pub use bake::{BakeSettings, bake, bake_file};
pub use cache::MeshCache;
pub use scene::{MeshKey, Placement, Scene, SceneInstance, flatten_scene, flatten_scene_with, reflatten_scene};

pub mod diff;
pub mod edit;

use bytemuck::{Pod, Zeroable};
use glam::Vec3;
use serde::{Deserialize, Serialize};

/// Level of detail, chosen by primitive substitution (S02 §3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Lod {
    /// High-resolution primitives (`p/48/`) where available.
    High,
    /// The primitives as referenced.
    Normal,
    /// Low-resolution primitives (`p/8/`) where available, no conditional lines.
    Low,
}

impl Lod {
    pub const ALL: [Lod; 3] = [Lod::High, Lod::Normal, Lod::Low];
}

/// Vertex colour flags.
pub mod vflags {
    /// Use the instance's main colour (LDraw colour 16).
    pub const INHERIT_MAIN: u32 = 1;
    /// Use the instance's edge colour (LDraw colour 24).
    pub const INHERIT_EDGE: u32 = 2;
}

/// A mesh vertex in part space (LDU). 32 bytes.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Pod, Zeroable)]
pub struct Vertex {
    pub pos: [f32; 3],
    pub normal: [f32; 3],
    /// Fixed RGBA8 (sRGB) colour, used when `flags` has no inherit bit.
    pub color: u32,
    pub flags: u32,
}

/// A conditional line vertex: this end, the other end, and both control points. 56 bytes.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Pod, Zeroable)]
pub struct CondVertex {
    pub pos: [f32; 3],
    pub other: [f32; 3],
    pub ctrl_a: [f32; 3],
    pub ctrl_b: [f32; 3],
    pub color: u32,
    pub flags: u32,
}

/// A baked part: triangles, edge lines and conditional lines in part space.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct PartMesh {
    #[serde(with = "pod_vec")]
    pub vertices: Vec<Vertex>,
    /// Triangle list, CCW front faces.
    pub indices: Vec<u32>,
    /// Edge lines (type 2): pairs of vertices.
    #[serde(with = "pod_vec")]
    pub edges: Vec<Vertex>,
    /// Conditional lines (type 5): pairs of vertices.
    #[serde(with = "pod_vec")]
    pub cond_edges: Vec<CondVertex>,
    pub bounds_min: [f32; 3],
    pub bounds_max: [f32; 3],
    /// Bounding sphere (centre, radius) in part space.
    pub sphere: ([f32; 3], f32),
    /// How many of the last `indices` are faces in a translucent fixed colour (they follow all
    /// opaque faces).
    pub translucent_indices: u32,
    /// Subfiles that could not be found while baking.
    pub missing: Vec<String>,
}

impl PartMesh {
    pub fn triangle_count(&self) -> usize {
        self.indices.len() / 3
    }

    /// True if any face has a translucent fixed colour.
    pub fn has_translucent_fixed(&self) -> bool {
        self.translucent_indices > 0
    }

    pub fn compute_bounds(&mut self) {
        let pts = self.vertices.iter().map(|v| v.pos).chain(self.edges.iter().map(|v| v.pos));
        let (mut lo, mut hi) = (Vec3::splat(f32::MAX), Vec3::splat(f32::MIN));
        let mut any = false;
        for p in pts {
            let p = Vec3::from(p);
            lo = lo.min(p);
            hi = hi.max(p);
            any = true;
        }
        if !any {
            (lo, hi) = (Vec3::ZERO, Vec3::ZERO);
        }
        let c = (lo + hi) * 0.5;
        let r = self.vertices.iter().map(|v| Vec3::from(v.pos).distance(c)).fold(0.0f32, f32::max);
        let r = self.edges.iter().map(|v| Vec3::from(v.pos).distance(c)).fold(r, f32::max);
        self.bounds_min = lo.into();
        self.bounds_max = hi.into();
        self.sphere = (c.into(), r);
    }
}

/// Serializes `Vec<T: Pod>` as raw bytes (much faster than element-wise serde for caches).
mod pod_vec {
    use bytemuck::Pod;
    use serde::{Deserialize, Deserializer, Serializer};

    pub fn serialize<S: Serializer, T: Pod>(v: &[T], s: S) -> Result<S::Ok, S::Error> {
        s.serialize_bytes(bytemuck::cast_slice(v))
    }

    pub fn deserialize<'de, D: Deserializer<'de>, T: Pod>(d: D) -> Result<Vec<T>, D::Error> {
        let bytes: &[u8] = <&[u8]>::deserialize(d)?;
        if !bytes.len().is_multiple_of(std::mem::size_of::<T>()) {
            return Err(serde::de::Error::custom("pod vec length mismatch"));
        }
        // `pod_collect_to_vec` copies, so source alignment does not matter.
        Ok(bytemuck::pod_collect_to_vec(bytes))
    }
}
