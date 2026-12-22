//! Comparing two flattened models part by part (plan: `docs/plans/model-diff.md`).
//!
//! Instances are matched in model space, so a flattened copy and a submodel-structured original
//! still pair up. Matched instances are then grouped into [`Change`]s, one per edited line or
//! moved submodel placement.

use crate::{MeshKey, Scene};
use glam::{DAffine3, DMat3, DQuat, DVec3};
use kb_ldraw::{ColorCode, Library, PartName};
use kb_math::det::Det;
use std::collections::{BTreeMap, HashMap};

#[derive(Debug, Clone, Copy)]
pub struct DiffOptions {
    /// Largest translation (LDU) still counted as "unchanged".
    pub tol_pos: f64,
    /// Largest rotation-matrix entry difference still counted as "unchanged".
    pub tol_rot: f64,
    /// Instances further apart than this (LDU) are never paired.
    pub max_move: f64,
}

impl Default for DiffOptions {
    fn default() -> Self {
        Self { tol_pos: 0.01, tol_rot: 1e-3, max_move: 100.0 }
    }
}

/// A matched pair of instances (indices into `a.instances` and `b.instances`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pair {
    pub a: u32,
    pub b: u32,
    pub moved: bool,
    pub recoloured: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum ChangeKind {
    Moved,
    Recoloured,
    Swapped,
    Added,
    Removed,
}

impl ChangeKind {
    pub fn label(self) -> &'static str {
        match self {
            ChangeKind::Moved => "moved",
            ChangeKind::Recoloured => "recoloured",
            ChangeKind::Swapped => "swapped",
            ChangeKind::Added => "added",
            ChangeKind::Removed => "removed",
        }
    }
}

/// Where one side of a change comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// A submodel placement (index into [`Scene::placements`]) that holds exactly the change's
    /// instances.
    Placement(u32),
    /// The single line (document, file, line index) that placed every instance of the change, and
    /// the placement it sits in.
    Line((u32, u32, u32), Option<u32>),
    /// Several lines.
    Lines,
}

/// One reported change: a group of instances that changed together.
#[derive(Debug, Clone)]
pub struct Change {
    pub kind: ChangeKind,
    /// Instances in A (empty for added).
    pub a: Vec<u32>,
    /// Instances in B (empty for removed).
    pub b: Vec<u32>,
    pub source_a: Option<Source>,
    pub source_b: Option<Source>,
    /// Moved: how far the group's anchor (placement origin, or the part's origin) moved (LDU).
    pub offset: DVec3,
    /// Moved: rotation angle (degrees) and axis (model space).
    pub rotation: (f64, DVec3),
    /// Recoloured: old and new colour.
    pub colours: Option<(ColorCode, ColorCode)>,
}

#[derive(Debug, Clone, Default)]
pub struct ModelDiff {
    /// Matched instances (unchanged, moved and/or recoloured).
    pub pairs: Vec<Pair>,
    /// Different parts at the same transform: (A instance, B instance).
    pub swapped: Vec<(u32, u32)>,
    pub removed: Vec<u32>,
    pub added: Vec<u32>,
    pub changes: Vec<Change>,
}

impl ModelDiff {
    pub fn unchanged(&self) -> usize {
        self.pairs.iter().filter(|p| !p.moved && !p.recoloured).count()
    }

    pub fn count(&self, kind: ChangeKind) -> usize {
        self.changes.iter().filter(|c| c.kind == kind).count()
    }
}

/// The name a part compares by: library parts through their `~Moved to` chain, document parts by
/// their file name.
pub fn part_name(lib: &Library, scene: &Scene, key: &MeshKey) -> PartName {
    match key {
        MeshKey::Library(n) => {
            let mut n = n.clone();
            for _ in 0..8 {
                match lib.entry(&n).and_then(|e| e.moved_to.clone()) {
                    Some(m) => n = m,
                    None => break,
                }
            }
            n
        }
        MeshKey::Doc { doc, file } => {
            scene.doc_file(*doc, *file).and_then(|(_, f)| f.name.clone()).unwrap_or_else(|| PartName::new(&format!("doc{doc}/file{file}")))
        }
    }
}

/// `file:line` for a placing line (1-based line number in its document).
pub fn line_label(scene: &Scene, (doc, file, line): (u32, u32, u32)) -> String {
    let Some((d, f)) = scene.doc_file(doc, file) else { return "?".into() };
    let name = match &f.name {
        Some(n) => n.to_string(),
        None => scene.paths.get(doc as usize).and_then(|p| p.as_ref()).and_then(|p| p.file_name()).map_or_else(
            || d.files.first().and_then(|f| f.name.as_ref()).map_or("model".into(), ToString::to_string),
            |n| n.to_string_lossy().into_owned(),
        ),
    };
    let number = f.lines.get(line as usize).map_or(0, |e| e.number);
    format!("{name}:{number}")
}

/// Compares model `a` (before) with model `b` (after).
pub fn diff_scenes(lib: &Library, a: &Scene, b: &Scene, opts: &DiffOptions) -> ModelDiff {
    let names_a: Vec<PartName> = a.instances.iter().map(|i| part_name(lib, a, &i.mesh)).collect();
    let names_b: Vec<PartName> = b.instances.iter().map(|i| part_name(lib, b, &i.mesh)).collect();
    let mut by_name: BTreeMap<&PartName, (Vec<u32>, Vec<u32>)> = BTreeMap::new();
    for (i, n) in names_a.iter().enumerate() {
        by_name.entry(n).or_default().0.push(i as u32);
    }
    for (i, n) in names_b.iter().enumerate() {
        by_name.entry(n).or_default().1.push(i as u32);
    }

    let mut d = ModelDiff::default();
    let mut used_a = vec![false; a.instances.len()];
    let mut used_b = vec![false; b.instances.len()];
    for (ia, ib) in by_name.values() {
        let mut cand: Vec<(f64, u32, u32)> = Vec::new();
        for &i in ia {
            let xa = &a.instances[i as usize].xform;
            for &j in ib {
                let xb = &b.instances[j as usize].xform;
                let dist = xa.translation.distance(xb.translation);
                if dist > opts.max_move {
                    continue;
                }
                let colour = if a.instances[i as usize].color == b.instances[j as usize].color { 0.0 } else { 1e-6 };
                cand.push((dist + 0.1 * rotation_between(xa.matrix3, xb.matrix3) + colour, i, j));
            }
        }
        cand.sort_by(|p, q| p.0.total_cmp(&q.0).then(p.1.cmp(&q.1)).then(p.2.cmp(&q.2)));
        for (_, i, j) in cand {
            if used_a[i as usize] || used_b[j as usize] {
                continue;
            }
            used_a[i as usize] = true;
            used_b[j as usize] = true;
            let (ia, ib) = (&a.instances[i as usize], &b.instances[j as usize]);
            let moved = !same_xform(&ia.xform, &ib.xform, opts);
            d.pairs.push(Pair { a: i, b: j, moved, recoloured: ia.color != ib.color });
        }
    }
    d.pairs.sort_by_key(|p| (p.b, p.a));

    // Leftovers: different parts at the same transform are swaps.
    let left_a: Vec<u32> = (0..a.instances.len() as u32).filter(|&i| !used_a[i as usize]).collect();
    let left_b: Vec<u32> = (0..b.instances.len() as u32).filter(|&j| !used_b[j as usize]).collect();
    for &i in &left_a {
        let xa = &a.instances[i as usize].xform;
        let hit = left_b.iter().copied().find(|&j| !used_b[j as usize] && same_xform(xa, &b.instances[j as usize].xform, opts));
        if let Some(j) = hit {
            used_a[i as usize] = true;
            used_b[j as usize] = true;
            d.swapped.push((i, j));
        }
    }
    d.removed = left_a.into_iter().filter(|&i| !used_a[i as usize]).collect();
    d.added = left_b.into_iter().filter(|&j| !used_b[j as usize]).collect();

    d.changes = group_changes(a, b, &d, opts);
    d
}

fn same_xform(p: &DAffine3, q: &DAffine3, opts: &DiffOptions) -> bool {
    p.translation.distance(q.translation) <= opts.tol_pos && max_entry_diff(p.matrix3, q.matrix3) <= opts.tol_rot
}

fn max_entry_diff(p: DMat3, q: DMat3) -> f64 {
    (p - q).to_cols_array().iter().fold(0.0, |m, v| m.max(v.abs()))
}

/// Angle (degrees) of the rotation taking `p` to `q`.
fn rotation_between(p: DMat3, q: DMat3) -> f64 {
    let r = q * p.transpose();
    let c = ((r.x_axis.x + r.y_axis.y + r.z_axis.z - 1.0) / 2.0).clamp(-1.0, 1.0);
    c.dacos().to_degrees()
}

/// Model-space delta that takes the A instance to the B instance.
fn delta(a: &Scene, b: &Scene, p: &Pair) -> DAffine3 {
    b.instances[p.b as usize].xform * a.instances[p.a as usize].xform.inverse()
}

/// For each placement, every instance under it (directly or in nested placements).
fn descendants(s: &Scene) -> Vec<Vec<u32>> {
    let mut out = vec![Vec::new(); s.placements.len()];
    for (i, inst) in s.instances.iter().enumerate() {
        let mut p = inst.parent;
        while let Some(pi) = p {
            out[pi as usize].push(i as u32);
            p = s.placements[pi as usize].parent;
        }
    }
    out
}

/// The placement chain of an instance, innermost first.
fn chain(s: &Scene, inst: u32) -> Vec<u32> {
    let mut out = Vec::new();
    let mut p = s.instances[inst as usize].parent;
    while let Some(pi) = p {
        out.push(pi);
        p = s.placements[pi as usize].parent;
    }
    out
}

/// The outermost placement in `chain` (innermost first) for which `ok` holds, given that `ok`
/// failing for a placement means it fails for all its ancestors.
fn outermost(chain: &[u32], ok: &dyn Fn(u32) -> bool) -> Option<u32> {
    let mut best = None;
    for &p in chain {
        if !ok(p) {
            break;
        }
        best = Some(p);
    }
    best
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
enum GroupKey {
    PlacementB(u32),
    PlacementA(u32),
    /// A line plus the placement it sits in (each placed copy of a submodel is its own group).
    LineB((u32, u32, u32), Option<u32>),
    LineA((u32, u32, u32), Option<u32>),
}

fn group_changes(a: &Scene, b: &Scene, d: &ModelDiff, opts: &DiffOptions) -> Vec<Change> {
    let desc_a = descendants(a);
    let desc_b = descendants(b);
    let pair_of_a: HashMap<u32, usize> = d.pairs.iter().enumerate().map(|(k, p)| (p.a, k)).collect();
    let pair_of_b: HashMap<u32, usize> = d.pairs.iter().enumerate().map(|(k, p)| (p.b, k)).collect();
    let deltas: Vec<DAffine3> = d.pairs.iter().map(|p| delta(a, b, p)).collect();
    let group_tol = DiffOptions { tol_pos: opts.tol_pos * 2.0, ..*opts };
    let same_delta = |p: &DAffine3, q: &DAffine3| same_xform(p, q, &group_tol);

    // Placements under which every instance moved by one delta.
    let uniform = |desc: &[u32], pair_of: &HashMap<u32, usize>| -> Option<DAffine3> {
        let mut first: Option<DAffine3> = None;
        for i in desc {
            let k = *pair_of.get(i)?;
            if !d.pairs[k].moved {
                return None;
            }
            match &first {
                None => first = Some(deltas[k]),
                Some(f) if same_delta(f, &deltas[k]) => {}
                Some(_) => return None,
            }
        }
        first
    };
    let uni_b: Vec<Option<DAffine3>> = desc_b.iter().map(|ds| uniform(ds, &pair_of_b)).collect();
    let uni_a: Vec<Option<DAffine3>> = desc_a.iter().map(|ds| uniform(ds, &pair_of_a)).collect();

    let mut groups: BTreeMap<(ChangeKind, GroupKey), (Vec<u32>, Vec<u32>)> = BTreeMap::new();
    let mut push = |kind, key, ia: Option<u32>, ib: Option<u32>| {
        let g = groups.entry((kind, key)).or_default();
        g.0.extend(ia);
        g.1.extend(ib);
    };
    let line_b = |j: u32| GroupKey::LineB(b.instances[j as usize].origin, b.instances[j as usize].parent);
    let line_a = |i: u32| GroupKey::LineA(a.instances[i as usize].origin, a.instances[i as usize].parent);

    for (k, p) in d.pairs.iter().enumerate() {
        if p.moved {
            let ok_b = |pl: u32| uni_b[pl as usize].is_some_and(|u| same_delta(&u, &deltas[k]));
            let ok_a = |pl: u32| uni_a[pl as usize].is_some_and(|u| same_delta(&u, &deltas[k]));
            let key = match outermost(&chain(b, p.b), &ok_b) {
                Some(pl) => GroupKey::PlacementB(pl),
                None => outermost(&chain(a, p.a), &ok_a).map_or_else(|| line_b(p.b), GroupKey::PlacementA),
            };
            push(ChangeKind::Moved, key, Some(p.a), Some(p.b));
        }
        if p.recoloured {
            push(ChangeKind::Recoloured, line_b(p.b), Some(p.a), Some(p.b));
        }
    }
    for &(i, j) in &d.swapped {
        push(ChangeKind::Swapped, line_b(j), Some(i), Some(j));
    }
    let added: std::collections::HashSet<u32> = d.added.iter().copied().collect();
    let removed: std::collections::HashSet<u32> = d.removed.iter().copied().collect();
    for &j in &d.added {
        let ok = |pl: u32| desc_b[pl as usize].iter().all(|x| added.contains(x));
        let key = outermost(&chain(b, j), &ok).map_or_else(|| line_b(j), GroupKey::PlacementB);
        push(ChangeKind::Added, key, None, Some(j));
    }
    for &i in &d.removed {
        let ok = |pl: u32| desc_a[pl as usize].iter().all(|x| removed.contains(x));
        let key = outermost(&chain(a, i), &ok).map_or_else(|| line_a(i), GroupKey::PlacementA);
        push(ChangeKind::Removed, key, Some(i), None);
    }

    let mut out: Vec<Change> = groups
        .into_iter()
        .map(|((kind, key), (ia, ib))| {
            let mut c = Change {
                kind,
                source_a: (!ia.is_empty()).then(|| source(a, &desc_a, &ia)),
                source_b: (!ib.is_empty()).then(|| source(b, &desc_b, &ib)),
                a: ia,
                b: ib,
                offset: DVec3::ZERO,
                rotation: (0.0, DVec3::ZERO),
                colours: None,
            };
            if kind == ChangeKind::Moved {
                let k = pair_of_b[&c.b[0]];
                let dx = deltas[k];
                // The anchor is the placement's origin, or the first part's origin.
                let (old, new) = match key {
                    GroupKey::PlacementB(pl) => {
                        let t = b.placements[pl as usize].xform.translation;
                        (dx.inverse().transform_point3(t), t)
                    }
                    GroupKey::PlacementA(pl) => {
                        let t = a.placements[pl as usize].xform.translation;
                        (t, dx.transform_point3(t))
                    }
                    _ => (a.instances[c.a[0] as usize].xform.translation, b.instances[c.b[0] as usize].xform.translation),
                };
                c.offset = new - old;
                c.rotation = axis_angle(dx.matrix3);
            }
            if kind == ChangeKind::Recoloured {
                c.colours = Some((a.instances[c.a[0] as usize].color, b.instances[c.b[0] as usize].color));
            }
            c
        })
        .collect();
    // Stable report order: kind, then where it is in B (or A).
    out.sort_by_key(|c| {
        let first = |s: &Scene, v: &[u32]| v.first().map(|&i| s.instances[i as usize].origin);
        (c.kind, first(b, &c.b), first(a, &c.a))
    });
    out
}

fn axis_angle(m: DMat3) -> (f64, DVec3) {
    let angle = rotation_between(DMat3::IDENTITY, m);
    if angle < 1e-6 {
        return (0.0, DVec3::ZERO);
    }
    let (axis, _) = DQuat::from_mat3(&m).normalize().to_axis_angle();
    (angle, axis)
}

/// Where a group of instances comes from in `s`.
fn source(s: &Scene, desc: &[Vec<u32>], insts: &[u32]) -> Source {
    let set: std::collections::HashSet<u32> = insts.iter().copied().collect();
    // Outermost placement holding exactly these instances.
    let ch = chain(s, insts[0]);
    for &p in ch.iter().rev() {
        let ds = &desc[p as usize];
        if ds.len() == set.len() && ds.iter().all(|i| set.contains(i)) {
            return Source::Placement(p);
        }
    }
    let (o, parent) = (s.instances[insts[0] as usize].origin, s.instances[insts[0] as usize].parent);
    let same = insts.iter().all(|&i| s.instances[i as usize].origin == o && s.instances[i as usize].parent == parent);
    if same { Source::Line(o, parent) } else { Source::Lines }
}

/// `file:line`, followed by ` in <placing line>` when the file is placed more than once (so the
/// copies can be told apart).
fn placed_label(s: &Scene, origin: (u32, u32, u32), parent: Option<u32>) -> String {
    let label = line_label(s, origin);
    let Some(p) = parent else { return label };
    let file = s.placements[p as usize].file;
    if s.placements.iter().filter(|q| q.file == file).count() < 2 {
        return label;
    }
    format!("{label} in {}", placed_label(s, s.placements[p as usize].origin, s.placements[p as usize].parent))
}

impl Source {
    /// `file:line` of the placing line, or `N lines`.
    pub fn label(&self, s: &Scene, n: usize) -> String {
        match *self {
            Source::Placement(p) => placed_label(s, s.placements[p as usize].origin, s.placements[p as usize].parent),
            Source::Line(o, parent) => placed_label(s, o, parent),
            Source::Lines => format!("{n} lines"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::flatten_scene;
    use kb_ldraw::{LibraryConfig, LibraryRoot, RootKind, RootSource, parse_document};
    use std::sync::Arc;

    fn lib() -> (tempfile::TempDir, Library) {
        let dir = tempfile::tempdir().unwrap();
        let w = |rel: &str, t: &str| {
            let p = dir.path().join(rel);
            std::fs::create_dir_all(p.parent().unwrap()).unwrap();
            std::fs::write(p, t).unwrap();
        };
        for n in ["3001", "3002", "3673"] {
            w(&format!("parts/{n}.dat"), &format!("0 Part {n}\n0 !LDRAW_ORG Part\n3 16 0 0 0 1 0 0 0 0 1\n"));
        }
        w("parts/old.dat", "0 ~Moved to 3001\n0 !LDRAW_ORG Part\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\n");
        let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Dir(dir.path().into()), kind: RootKind::Official }] };
        let lib = Library::open(cfg, None).unwrap();
        (dir, lib)
    }

    fn scene(lib: &Library, text: &str) -> Scene {
        let (doc, _) = parse_document(text.as_bytes());
        flatten_scene(lib, Arc::new(doc), None)
    }

    fn run(a: &str, b: &str) -> (Scene, Scene, ModelDiff) {
        let (_dir, lib) = lib();
        let (sa, sb) = (scene(&lib, a), scene(&lib, b));
        let d = diff_scenes(&lib, &sa, &sb, &DiffOptions::default());
        (sa, sb, d)
    }

    fn kinds(d: &ModelDiff) -> Vec<(ChangeKind, usize, usize)> {
        d.changes.iter().map(|c| (c.kind, c.a.len(), c.b.len())).collect()
    }

    const MODEL: &str =
        "0 Model\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\n1 4 40 0 0 1 0 0 0 1 0 0 0 1 3001.dat\n1 1 0 -24 0 1 0 0 0 1 0 0 0 1 3002.dat\n";

    #[test]
    fn identical_models_have_no_changes() {
        let (_, _, d) = run(MODEL, MODEL);
        assert!(d.changes.is_empty());
        assert_eq!(d.unchanged(), 3);
    }

    #[test]
    fn moved_part_reports_offset_and_line() {
        let b = MODEL.replace("1 4 40 0 0 1 0 0 0 1 0 0 0 1", "1 4 40 -2 0 0 0 1 0 1 0 -1 0 0");
        let (sa, sb, d) = run(MODEL, &b);
        assert_eq!(kinds(&d), [(ChangeKind::Moved, 1, 1)]);
        let c = &d.changes[0];
        assert!((c.offset - DVec3::new(0.0, -2.0, 0.0)).length() < 1e-9);
        assert!((c.rotation.0 - 90.0).abs() < 1e-9);
        assert_eq!(c.source_a.unwrap().label(&sa, 1), "model:3");
        assert_eq!(c.source_b.unwrap().label(&sb, 1), "model:3");
    }

    #[test]
    fn recolour_add_remove_swap() {
        let b = "0 Model\n1 14 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\n1 1 0 -24 0 1 0 0 0 1 0 0 0 1 3673.dat\n1 2 500 -48 0 1 0 0 0 1 0 0 0 1 3002.dat\n";
        let (_, _, d) = run(MODEL, b);
        assert_eq!(
            kinds(&d),
            [(ChangeKind::Recoloured, 1, 1), (ChangeKind::Swapped, 1, 1), (ChangeKind::Added, 0, 1), (ChangeKind::Removed, 1, 0)]
        );
        assert_eq!(d.changes[0].colours, Some((ColorCode(4), ColorCode(14))));
    }

    #[test]
    fn moved_to_alias_matches_its_target() {
        let b = MODEL.replace("40 0 0 1 0 0 0 1 0 0 0 1 3001.dat", "40 0 0 1 0 0 0 1 0 0 0 1 old.dat");
        let (_, _, d) = run(MODEL, &b);
        assert!(d.changes.is_empty(), "{:?}", d.changes);
    }

    #[test]
    fn repeated_identical_parts_pair_deterministically() {
        // A row of identical bricks shifted by one brick: two pairings tie per brick; only the
        // ends change, and the result is the same every run.
        let row = |x0: i32| (0..5).map(|k| format!("1 4 {} 0 0 1 0 0 0 1 0 0 0 1 3001.dat\n", x0 + 40 * k)).collect::<String>();
        let a = format!("0 Row\n{}", row(0));
        let b = format!("0 Row\n{}", row(20));
        let (_, _, d1) = run(&a, &b);
        let (_, _, d2) = run(&a, &b);
        assert_eq!(d1.pairs, d2.pairs);
        assert_eq!(d1.pairs.len(), 5);
        assert!(d1.pairs.iter().all(|p| p.moved));
    }

    #[test]
    fn moved_submodel_is_one_change_against_flat_copy_both_ways() {
        let mpd = "0 FILE main.ldr\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 3002.dat\n1 16 100 -1 0 1 0 0 0 1 0 0 0 1 sub.ldr\n0 NOFILE\n0 FILE sub.ldr\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\n1 4 0 -24 0 1 0 0 0 1 0 0 0 1 3001.dat\n1 1 0 -48 0 1 0 0 0 1 0 0 0 1 3673.dat\n0 NOFILE\n";
        let flat = "0 Flat\n1 71 0 0 0 1 0 0 0 1 0 0 0 1 3002.dat\n1 4 100 0 0 1 0 0 0 1 0 0 0 1 3001.dat\n1 4 100 -24 0 1 0 0 0 1 0 0 0 1 3001.dat\n1 1 100 -48 0 1 0 0 0 1 0 0 0 1 3673.dat\n";
        for (a, b) in [(flat, mpd), (mpd, flat)] {
            let (sa, sb, d) = run(a, b);
            assert_eq!(d.changes.len(), 1, "{:?}", d.changes);
            let c = &d.changes[0];
            assert_eq!((c.kind, c.a.len(), c.b.len()), (ChangeKind::Moved, 3, 3));
            assert!((c.offset.y.abs() - 1.0).abs() < 1e-9 && c.offset.x == 0.0);
            let src = if a == flat { c.source_b.unwrap().label(&sb, 3) } else { c.source_a.unwrap().label(&sa, 3) };
            assert_eq!(src, "main.ldr:3");
        }
    }

    #[test]
    fn added_submodel_is_one_change() {
        let mpd = "0 FILE main.ldr\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 3002.dat\n1 16 100 0 0 1 0 0 0 1 0 0 0 1 sub.ldr\n0 NOFILE\n0 FILE sub.ldr\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\n1 4 0 -24 0 1 0 0 0 1 0 0 0 1 3001.dat\n0 NOFILE\n";
        let a = "0 FILE main.ldr\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 3002.dat\n0 NOFILE\n";
        let (_, sb, d) = run(a, mpd);
        assert_eq!(kinds(&d), [(ChangeKind::Added, 0, 2)]);
        assert_eq!(d.changes[0].source_b, Some(Source::Placement(0)));
        assert_eq!(d.changes[0].source_b.unwrap().label(&sb, 2), "main.ldr:3");
    }
}
