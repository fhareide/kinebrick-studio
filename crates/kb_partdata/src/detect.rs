//! Connectors proposed from a part's geometry, for parts whose holes, pins and bars are drawn with
//! plain cylinder primitives (`4-4cyli.dat`, `1-4cylo.dat`, ...) instead of the Technic
//! primitives that carry data (`peghole.dat`, `connect.dat`, ...).
//!
//! The part is walked through its subparts (not into primitives that have data of their own:
//! what they give is inherited already). Each cylinder primitive is a unit cylinder (radius 1,
//! y = 0..1) placed by its matrix: radius from its X column, length and direction from its Y
//! column. They all face outward (`cyli`, `cylo` and `cylc` alike: a bar); drawn inverted
//! (`BFC INVERTNEXT`) they face inward (a hole). Pieces of one circle (four
//! `1-4cyli`) are joined; full circles of a known size become sections:
//!
//! | radius | inside | outside |
//! |---|---|---|
//! | 4 | bar hole (female) | bar (male) |
//! | 6 | round hole (female) | pin shaft (male) |
//! | 8 | counterbore (female) | |
//!
//! and sections in line, touching, of one gender become one connector. Proposals the part already
//! has a connector for (same line, overlapping, same gender) are left out.

use crate::PartDataStore;
use crate::schema::{Connector, Gender, SecKind, Section, Shape};
use glam::{DAffine3, DVec3};
use kb_ldraw::{BfcCmd, Library, Line, Meta, PartName};

const MAX_DEPTH: u32 = 12;

/// A cylinder primitive placed in the part.
#[derive(Debug, Clone, Copy)]
struct Piece {
    origin: DVec3,
    /// Unit direction and length (y = 0..1 of the primitive).
    axis: DVec3,
    length: f64,
    radius: f64,
    inside: bool,
    /// Share of a full circle (`1-4` = 0.25).
    share: f64,
}

/// `4-4cyli` → share 1.0, `1-4cylo` → 0.25. `None` for anything else.
fn cylinder(name: &PartName) -> Option<f64> {
    let stem = name.stem().to_ascii_lowercase();
    let (n, rest) = stem.split_once('-')?;
    let d_len = rest.find(|c: char| !c.is_ascii_digit())?;
    let (d, kind) = rest.split_at(d_len);
    let (n, d) = (n.parse::<f64>().ok()?, d.parse::<f64>().ok()?);
    if !matches!(kind, "cyli" | "cyli2" | "cylo" | "cyl" | "cylc" | "cylc2" | "cylc3") {
        return None;
    }
    (d > 0.0 && n > 0.0).then_some((n / d).min(1.0))
}

fn walk(lib: &Library, store: &PartDataStore, name: &PartName, x: DAffine3, invert: bool, depth: u32, out: &mut Vec<Piece>) {
    let Ok(doc) = lib.load(name) else { return };
    let Some(file) = doc.main() else { return };
    let mut invert_next = false;
    for e in &file.lines {
        match &e.line {
            Line::Meta(Meta::Bfc(BfcCmd::InvertNext)) => invert_next = true,
            Line::Ref { xform, file: child, .. } => {
                let inv = invert ^ std::mem::take(&mut invert_next);
                let m = x * *xform;
                if let Some(share) = cylinder(child) {
                    let (ax, ay) = (m.matrix3.x_axis, m.matrix3.y_axis);
                    let (r, len) = (ax.length(), ay.length());
                    // Round only: the X and Z columns the same length.
                    if len > 1e-6 && (m.matrix3.z_axis.length() - r).abs() < 0.05 {
                        out.push(Piece { origin: m.translation, axis: ay / len, length: len, radius: r, inside: inv, share });
                    }
                } else if depth < MAX_DEPTH && store.get(child).is_none() {
                    walk(lib, store, child, m, inv, depth + 1, out);
                }
            }
            _ => {}
        }
    }
}

/// A full cylinder: pieces of one circle joined.
#[derive(Debug, Clone, Copy)]
struct Full {
    start: DVec3,
    axis: DVec3,
    length: f64,
    radius: f64,
    gender: Gender,
}

fn same(a: f64, b: f64) -> bool {
    (a - b).abs() < 0.05
}

/// The known sizes: (gender, radius).
fn classify(radius: f64, inside: bool) -> Option<Gender> {
    match (radius, inside) {
        (r, true) if same(r, 4.0) || same(r, 6.0) || same(r, 8.0) => Some(Gender::Female),
        (r, false) if same(r, 4.0) || same(r, 6.0) => Some(Gender::Male),
        _ => None,
    }
}

/// An axis direction pointing the canonical way (its largest component positive), so both ends of
/// a hole drawn from either side line up.
fn canonical(a: DVec3) -> DVec3 {
    let m = if a.x.abs() >= a.y.abs() && a.x.abs() >= a.z.abs() {
        a.x
    } else if a.y.abs() >= a.z.abs() {
        a.y
    } else {
        a.z
    };
    if m < 0.0 { -a } else { a }
}

fn join_circles(pieces: &[Piece]) -> Vec<Full> {
    let mut groups: Vec<(Piece, f64)> = Vec::new();
    for p in pieces {
        let axis = canonical(p.axis);
        // Start at the end the canonical axis starts from.
        let start = if axis.dot(p.axis) > 0.0 { p.origin } else { p.origin + p.axis * p.length };
        let q = Piece { origin: start, axis, ..*p };
        match groups.iter_mut().find(|(g, _)| {
            g.inside == q.inside
                && same(g.radius, q.radius)
                && same(g.length, q.length)
                && g.axis.dot(q.axis) > 0.999
                && g.origin.distance(q.origin) < 0.1
        }) {
            Some((_, share)) => *share += q.share,
            None => groups.push((q, q.share)),
        }
    }
    groups
        .into_iter()
        .filter(|(_, share)| *share > 0.74)
        .filter_map(|(p, _)| {
            Some(Full { start: p.origin, axis: p.axis, length: p.length, radius: p.radius, gender: classify(p.radius, p.inside)? })
        })
        .collect()
}

/// Joins cylinders in line, touching, of one gender into connectors (sections in order).
fn chains(mut fulls: Vec<Full>) -> Vec<(DVec3, DVec3, Gender, Vec<Section>)> {
    let mut out = Vec::new();
    while let Some(first) = fulls.pop() {
        let (axis, gender) = (first.axis, first.gender);
        let on_line = |f: &Full| f.gender == gender && f.axis.dot(axis) > 0.999 && (f.start - first.start).reject_from(axis).length() < 0.1;
        let mut line: Vec<Full> = vec![first];
        let mut rest = Vec::new();
        for f in fulls.drain(..) {
            if on_line(&f) { line.push(f) } else { rest.push(f) }
        }
        fulls = rest;
        line.sort_by(|a, b| (a.start - first.start).dot(axis).total_cmp(&(b.start - first.start).dot(axis)));
        // Contiguous runs; a gap starts a new connector. A thinner and a wider section over the
        // same span (a hole's bore inside its counterbore) keep the thinner.
        let mut start = line[0].start;
        let mut at = (line[0].start - first.start).dot(axis);
        let mut secs: Vec<Section> = Vec::new();
        for f in &line {
            let t = (f.start - first.start).dot(axis);
            if t > at + 0.5 && !secs.is_empty() {
                out.push((start, axis, gender, std::mem::take(&mut secs)));
                start = f.start;
            }
            if t < at - 0.5 {
                // Overlaps what is there: only a narrower one replaces it.
                if let Some(last) = secs.last_mut()
                    && f.radius < last.radius
                    && same(t + f.length, at)
                {
                    last.radius = f.radius;
                }
                continue;
            }
            secs.push(Section { kind: SecKind::Round, radius: f.radius, length: f.length });
            at = t + f.length;
        }
        if !secs.is_empty() {
            out.push((start, axis, gender, secs));
        }
    }
    out
}

/// Connectors proposed from `name`'s plain cylinders that it does not have yet.
pub fn detect(lib: &Library, store: &PartDataStore, name: &PartName) -> Vec<Connector> {
    let mut pieces = Vec::new();
    walk(lib, store, name, DAffine3::IDENTITY, false, 0, &mut pieces);
    let have = store.resolve(lib, name);
    let covered = |start: DVec3, axis: DVec3, gender: Gender, len: f64| {
        have.conns.iter().any(|c| {
            let crate::ConnKind::Cyl { gender: g, .. } = &c.kind else { return false };
            if *g != gender || c.axis.dot(axis).abs() < 0.99 || (c.origin - start).reject_from(axis).length() > 1.0 {
                return false;
            }
            let (a0, a1) = {
                let t = (c.origin - start).dot(axis);
                let u = t + c.axis.dot(axis) * c.length();
                (t.min(u), t.max(u))
            };
            a1 > 0.5 && a0 < len - 0.5
        })
    };
    chains(join_circles(&pieces))
        .into_iter()
        .filter(|(start, axis, gender, secs)| !covered(*start, *axis, *gender, secs.iter().map(|s| s.length).sum()))
        .enumerate()
        .map(|(i, (start, axis, gender, sections))| Connector {
            id: format!("det{i}").into(),
            pos: start.to_array(),
            axis: axis.to_array(),
            shape: Shape::Cyl { gender, sections, caps: (false, false), friction: false },
            grid: None,
            scale: Default::default(),
            gender_by_winding: false,
            group: None,
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use kb_ldraw::{LibraryConfig, LibraryRoot, RootKind, RootSource};

    fn lib(files: &[(&str, &str)]) -> (tempfile::TempDir, Library) {
        let dir = tempfile::tempdir().unwrap();
        for (rel, text) in files {
            let p = dir.path().join(rel);
            std::fs::create_dir_all(p.parent().unwrap()).unwrap();
            std::fs::write(p, text).unwrap();
        }
        let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Dir(dir.path().into()), kind: RootKind::Official }] };
        (dir, Library::open(cfg, None).unwrap())
    }

    #[test]
    fn names_of_cylinder_primitives() {
        assert_eq!(cylinder(&"4-4cyli.dat".into()), Some(1.0));
        assert_eq!(cylinder(&"1-4cylo.dat".into()), Some(0.25));
        assert_eq!(cylinder(&"48/4-4cylc.dat".into()), Some(1.0));
        assert_eq!(cylinder(&"4-4cyls.dat".into()), None);
        assert_eq!(cylinder(&"stud.dat".into()), None);
    }

    #[test]
    fn a_plate_hole_from_plain_cylinders_and_a_bar() {
        let (_d, l) = lib(&[
            ("p/4-4cyli.dat", "0 Cylinder Inside 1.0\n"),
            ("p/1-4cyli.dat", "0 Cylinder Inside 0.25\n"),
            ("p/4-4cylo.dat", "0 Cylinder Outside 1.0\n"),
            // A hole through y = 0..8 (cylinders drawn inverted): r6 bore over y 0..4 as four
            // quarters, r8 counterbore y 4..8; and a 4 LDU bar along X at y = -10, x = 0..40.
            (
                "parts/plate.dat",
                "0 Plate\n\
                 0 BFC INVERTNEXT\n1 16 0 0 0 6 0 0 0 4 0 0 0 6 1-4cyli.dat\n\
                 0 BFC INVERTNEXT\n1 16 0 0 0 0 0 6 0 4 0 -6 0 0 1-4cyli.dat\n\
                 0 BFC INVERTNEXT\n1 16 0 0 0 -6 0 0 0 4 0 0 0 -6 1-4cyli.dat\n\
                 0 BFC INVERTNEXT\n1 16 0 0 0 0 0 -6 0 4 0 6 0 0 1-4cyli.dat\n\
                 0 BFC INVERTNEXT\n1 16 0 4 0 8 0 0 0 4 0 0 0 8 4-4cyli.dat\n\
                 1 16 0 -10 0 0 40 0 4 0 0 0 0 4 4-4cylo.dat\n",
            ),
        ]);
        let store = PartDataStore::default();
        let found = detect(&l, &store, &"plate.dat".into());
        assert_eq!(found.len(), 2, "{found:?}");
        let hole = found.iter().find(|c| matches!(c.shape, Shape::Cyl { gender: Gender::Female, .. })).unwrap();
        let Shape::Cyl { sections, .. } = &hole.shape else { unreachable!() };
        assert_eq!(sections.iter().map(|s| (s.radius, s.length)).collect::<Vec<_>>(), vec![(6.0, 4.0), (8.0, 4.0)]);
        assert_eq!(hole.axis, [0.0, 1.0, 0.0]);
        let bar = found.iter().find(|c| matches!(c.shape, Shape::Cyl { gender: Gender::Male, .. })).unwrap();
        // The bar runs along X; the canonical direction is +X from its x = 0 end.
        assert_eq!(bar.axis, [1.0, 0.0, 0.0]);
        assert!((DVec3::from(bar.pos) - DVec3::new(0.0, -10.0, 0.0)).length() < 1e-9, "{:?}", bar.pos);
    }

    #[test]
    fn what_the_part_has_already_is_not_proposed() {
        let (_d, l) = lib(&[
            ("p/4-4cyli.dat", "0 Cylinder Inside 1.0\n"),
            ("parts/p.dat", "0 P\n0 BFC INVERTNEXT\n1 16 0 0 0 6 0 0 0 20 0 0 0 6 4-4cyli.dat\n"),
        ]);
        let have: crate::PartData = ron::from_str(
            "(schema: 1, connectors: [(id: \"h\", shape: Cyl(gender: Female, sections: [(kind: Round, radius: 6, length: 20)]))])",
        )
        .unwrap();
        let store = PartDataStore::from_entries([(PartName::new("p.dat"), have)]);
        assert!(detect(&l, &store, &"p.dat".into()).is_empty());
    }
}
