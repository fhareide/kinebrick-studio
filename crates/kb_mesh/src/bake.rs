//! Flattening a part's reference tree into raw triangles and lines (S02 §1), then smoothing.

use crate::smooth::{RawMesh, RawTri, Slot, build_mesh};
use crate::{Lod, PartMesh};
use glam::{DAffine3, DVec3};
use kb_ldraw::{BfcCmd, ColorCode, Document, FileKind, LdFile, Library, Line, Meta, PartName, Winding};

/// How a part is baked. Part of the cache key.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BakeSettings {
    pub lod: Lod,
    /// Faces meeting at a larger angle than this get a hard (unsmoothed) edge.
    pub crease_angle_deg: f64,
}

impl Default for BakeSettings {
    fn default() -> Self {
        Self { lod: Lod::Normal, crease_angle_deg: 60.0 }
    }
}

impl BakeSettings {
    /// Bumped whenever baking output changes.
    pub const VERSION: u32 = 2;

    pub fn cache_tag(&self) -> String {
        format!("v{}-{:?}-c{}", Self::VERSION, self.lod, self.crease_angle_deg)
    }
}

const MAX_DEPTH: u32 = 48;

/// Bakes a library part.
pub fn bake(lib: &Library, part: &PartName, settings: &BakeSettings) -> Option<PartMesh> {
    let doc = lib.load(part).ok()?;
    let file = doc.main()?;
    Some(bake_file(lib, &doc, file, settings))
}

/// Bakes one file of a document (used for parts embedded in MPD models). References resolve
/// against the document's embedded files first, then the library.
pub fn bake_file(lib: &Library, doc: &Document, file: &LdFile, settings: &BakeSettings) -> PartMesh {
    let mut b = Baker { lib, settings, raw: RawMesh::default(), missing: Vec::new() };
    b.walk(Some(doc), file, DAffine3::IDENTITY, Slot::Main, false, true, 0);
    let mut mesh = build_mesh(&b.raw, lib.colours(), settings.crease_angle_deg);
    b.missing.sort();
    b.missing.dedup();
    mesh.missing = b.missing;
    mesh
}

struct Baker<'a> {
    lib: &'a Library,
    settings: &'a BakeSettings,
    raw: RawMesh,
    missing: Vec<String>,
}

impl Baker<'_> {
    /// Resolves the colour of a line inside a file drawn with context colour `ctx`.
    fn colour(ctx: Slot, c: ColorCode) -> Slot {
        match (c, ctx) {
            (ColorCode::MAIN, _) => ctx,
            (ColorCode::EDGE, Slot::Main) => Slot::Edge,
            (ColorCode::EDGE, Slot::Code(p)) => Slot::EdgeOf(p),
            (ColorCode::EDGE, other) => other,
            (c, _) => Slot::Code(c),
        }
    }

    /// Picks the LOD variant of a primitive reference (`48/` or `8/`) when one exists.
    fn lod_name(&self, name: &PartName) -> PartName {
        let prefix = match self.settings.lod {
            Lod::High => "48/",
            Lod::Low => "8/",
            Lod::Normal => return name.clone(),
        };
        let is_primitive = self.lib.entry(name).is_some_and(|e| e.kind == FileKind::Primitive);
        if is_primitive {
            let alt = PartName::new(&format!("{prefix}{}", name.as_str()));
            if self.lib.entry(&alt).is_some() {
                return alt;
            }
        }
        name.clone()
    }

    #[allow(clippy::too_many_arguments)]
    fn walk(&mut self, doc: Option<&Document>, file: &LdFile, xf: DAffine3, ctx: Slot, invert: bool, cull_ok: bool, depth: u32) {
        if depth > MAX_DEPTH {
            return;
        }
        let certified = matches!(file.header.bfc, Some(BfcCmd::Certify(_)));
        let mut winding = match file.header.bfc {
            Some(BfcCmd::Certify(Some(Winding::Cw))) => Winding::Cw,
            _ => Winding::Ccw,
        };
        let mut clip = true;
        let mut invert_next = false;
        let mirrored = xf.matrix3.determinant() < 0.0;
        for e in &file.lines {
            match &e.line {
                Line::Meta(Meta::Bfc(cmd)) => match *cmd {
                    BfcCmd::Winding(w) => winding = w,
                    BfcCmd::Clip(w) => {
                        clip = true;
                        if let Some(w) = w {
                            winding = w;
                        }
                    }
                    BfcCmd::NoClip => clip = false,
                    BfcCmd::InvertNext => invert_next = true,
                    BfcCmd::Certify(_) | BfcCmd::NoCertify => {}
                },
                Line::Ref { color, xform, file: name } => {
                    let child_invert = invert ^ std::mem::take(&mut invert_next);
                    let child_xf = xf * *xform;
                    let child_ctx = Self::colour(ctx, *color);
                    let child_cull = cull_ok && certified && clip;
                    // Embedded files (MPD parts) first, then the library.
                    if let Some(sub) = doc.and_then(|d| d.embedded(name)) {
                        self.walk(doc, sub, child_xf, child_ctx, child_invert, child_cull, depth + 1);
                        continue;
                    }
                    let resolved = self.lod_name(name);
                    match self.lib.load(&resolved) {
                        Ok(sub_doc) => {
                            if let Some(sub) = sub_doc.main() {
                                self.walk(Some(&sub_doc), sub, child_xf, child_ctx, child_invert, child_cull, depth + 1);
                            }
                        }
                        Err(_) => self.missing.push(name.to_string()),
                    }
                }
                Line::Tri { color, v } => {
                    self.face(&xf, &[v[0], v[1], v[2]], Self::colour(ctx, *color), winding, invert, mirrored, cull_ok && certified && clip)
                }
                Line::Quad { color, v } => {
                    let slot = Self::colour(ctx, *color);
                    let two = cull_ok && certified && clip;
                    self.face(&xf, &[v[0], v[1], v[2]], slot, winding, invert, mirrored, two);
                    self.face(&xf, &[v[0], v[2], v[3]], slot, winding, invert, mirrored, two);
                }
                Line::Line { color, v } => {
                    let slot = Self::colour(ctx, *color);
                    self.raw.lines.push((xf.transform_point3(v[0]), xf.transform_point3(v[1]), slot));
                }
                Line::CondLine { color, v, ctrl } if self.settings.lod != Lod::Low => {
                    let p = [v[0], v[1], ctrl[0], ctrl[1]].map(|p| xf.transform_point3(p));
                    self.raw.cond.push((p, Self::colour(ctx, *color)));
                }
                _ => {}
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn face(&mut self, xf: &DAffine3, v: &[DVec3; 3], slot: Slot, winding: Winding, invert: bool, mirrored: bool, cullable: bool) {
        let mut p = v.map(|p| xf.transform_point3(p));
        // Effective winding: the file's winding, flipped by INVERTNEXT and by mirrored transforms.
        let cw = (winding == Winding::Cw) ^ invert ^ mirrored;
        if cw {
            p.swap(1, 2);
        }
        self.raw.tris.push(RawTri { p, slot, two_sided: !cullable });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kb_ldraw::{LibraryConfig, LibraryRoot, RootKind, RootSource};

    fn lib_with(files: &[(&str, &str)]) -> (tempfile::TempDir, Library) {
        let dir = tempfile::tempdir().unwrap();
        for (rel, text) in files {
            let p = dir.path().join(rel);
            std::fs::create_dir_all(p.parent().unwrap()).unwrap();
            std::fs::write(p, text).unwrap();
        }
        std::fs::write(
            dir.path().join("LDConfig.ldr"),
            "0 !COLOUR Black CODE 0 VALUE #1B2A34 EDGE #808080\n0 !COLOUR Red CODE 4 VALUE #C91A09 EDGE #333333\n0 !COLOUR Trans_Clear CODE 47 VALUE #FCFCFC EDGE #C3C3C3 ALPHA 128\n",
        )
        .unwrap();
        let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Dir(dir.path().into()), kind: RootKind::Official }] };
        let lib = Library::open(cfg, None).unwrap();
        (dir, lib)
    }

    fn normal_of(m: &PartMesh, tri: usize) -> DVec3 {
        let p = |i: usize| DVec3::from(m.vertices[m.indices[tri * 3 + i] as usize].pos.map(f64::from));
        (p(1) - p(0)).cross(p(2) - p(0)).normalize()
    }

    // A unit quad in the XZ plane wound CCW when seen from −Y (LDraw "up").
    const QUAD: &str = "0 BFC CERTIFY CCW\n4 16 0 0 0 0 0 1 1 0 1 1 0 0\n";

    #[test]
    fn winding_follows_bfc_invertnext_and_mirroring() {
        let (_d, lib) = lib_with(&[
            ("p/q.dat", QUAD),
            ("parts/plain.dat", "0 BFC CERTIFY CCW\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 q.dat\n"),
            ("parts/inv.dat", "0 BFC CERTIFY CCW\n0 BFC INVERTNEXT\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 q.dat\n"),
            ("parts/mir.dat", "0 BFC CERTIFY CCW\n1 16 0 0 0 1 0 0 0 -1 0 0 0 1 q.dat\n"),
            ("parts/cw.dat", "0 BFC CERTIFY CW\n4 16 0 0 0 0 0 1 1 0 1 1 0 0\n"),
            ("parts/cw_ref.dat", "0 BFC CERTIFY CW\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 q.dat\n"),
        ]);
        let s = BakeSettings::default();
        let n = |name: &str| normal_of(&bake(&lib, &name.into(), &s).unwrap(), 0);
        let base = n("plain.dat");
        assert!(base.y.abs() > 0.99);
        assert!(n("inv.dat").dot(base) < -0.99, "INVERTNEXT flips");
        assert!(n("cw.dat").dot(base) < -0.99, "the same vertices declared CW face the other way");
        assert!(n("cw_ref.dat").dot(base) > 0.99, "winding is local to each file: a CW parent does not flip a CCW child");
        // Mirroring Y flips the geometry *and* the winding, so the face still points outward
        // relative to the mirrored geometry: its normal is the mirror image of the original.
        assert!(n("mir.dat").dot(base) < -0.99);
    }

    #[test]
    fn uncertified_faces_are_two_sided_and_colours_inherit() {
        let (_d, lib) = lib_with(&[
            ("parts/u.dat", "3 4 0 0 0 1 0 0 0 0 1\n3 16 0 0 0 1 0 0 0 0 -1\n2 24 0 0 0 1 0 0\n"),
            ("parts/wrap.dat", "0 BFC CERTIFY CCW\n1 47 0 0 0 1 0 0 0 1 0 0 0 1 u.dat\n"),
        ]);
        let m = bake(&lib, &"u.dat".into(), &BakeSettings::default()).unwrap();
        assert_eq!(m.triangle_count(), 4, "two triangles, each emitted both ways");
        let red = 0xC9 | (0x1A << 8) | (0x09 << 16) | (0xFF << 24);
        assert!(m.vertices.iter().any(|v| v.color == red && v.flags == 0));
        assert!(m.vertices.iter().any(|v| v.flags == crate::vflags::INHERIT_MAIN));
        assert_eq!(m.edges.len(), 2);
        assert_eq!(m.edges[0].flags, crate::vflags::INHERIT_EDGE);

        let w = bake(&lib, &"wrap.dat".into(), &BakeSettings::default()).unwrap();
        assert!(w.has_translucent_fixed(), "16 inside a trans-clear reference resolves to trans-clear");
        assert!(w.edges.iter().all(|v| v.flags == 0), "24 resolves to the edge colour of 47");
    }

    #[test]
    fn translucent_faces_come_after_opaque_ones() {
        let (_d, lib) = lib_with(&[(
            "parts/window.dat",
            "0 BFC CERTIFY CCW\n3 47 0 0 0 1 0 0 0 0 1\n3 16 0 1 0 1 1 0 0 1 1\n4 4 0 2 0 1 2 0 1 2 1 0 2 1\n",
        )]);
        let m = bake(&lib, &"window.dat".into(), &BakeSettings::default()).unwrap();
        assert_eq!(m.translucent_indices, 3);
        let alpha = |k: usize| m.vertices[m.indices[k] as usize].color >> 24;
        let opaque = m.indices.len() - 3;
        assert!((0..opaque).all(|k| m.vertices[m.indices[k] as usize].flags != 0 || alpha(k) == 255));
        assert!((opaque..m.indices.len()).all(|k| alpha(k) < 255));
    }

    #[test]
    fn lod_substitutes_primitives_and_reports_missing() {
        let (_d, lib) = lib_with(&[
            ("p/c.dat", "0 BFC CERTIFY CCW\n3 16 0 0 0 1 0 0 0 0 1\n"),
            ("p/8/c.dat", "0 BFC CERTIFY CCW\n"),
            ("parts/x.dat", "0 BFC CERTIFY CCW\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 c.dat\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 nope.dat\n"),
        ]);
        let normal = bake(&lib, &"x.dat".into(), &BakeSettings::default()).unwrap();
        let low = bake(&lib, &"x.dat".into(), &BakeSettings { lod: Lod::Low, ..Default::default() }).unwrap();
        assert_eq!(normal.triangle_count(), 1);
        assert_eq!(low.triangle_count(), 0);
        assert_eq!(normal.missing, ["nope.dat"]);
    }
}
