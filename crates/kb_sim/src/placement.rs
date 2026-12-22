//! Placement check in the app (P4S T9): snap proposals from `kb_connect`, turned into line edits
//! of the loaded model (`kb_mesh::edit`), with the lines a proposal would rewrite and what else
//! those lines move.

use crate::conn_view::ConnView;
use glam::{DAffine3, DVec3};
use kb_mesh::Scene;
use kb_mesh::edit::{LineEdit, Origin, nosnap_lines};
use std::collections::{BTreeMap, BTreeSet};

/// One proposed move (or several identical ones in copies of a shared submodel), ready to
/// preview and accept.
#[derive(Debug, Clone)]
pub struct Proposal {
    /// Scene instances that move, and by how much (model space, LDU). One entry per copy.
    pub moves: Vec<(Vec<usize>, DVec3)>,
    /// Scene instances it snaps onto (to highlight).
    pub onto: Vec<usize>,
    /// The rewritten lines.
    pub edits: Vec<LineEdit>,
    /// "6632 Technic Beam 3 x 0.5 Liftarm: 2.0 LDU onto 4519 Technic Axle 3".
    pub title: String,
    /// Move, lines rewritten, copies and parts dragged along.
    pub detail: String,
    /// The near misses it closes: "4519 … in 6632 …: axes 2.00 LDU apart".
    pub misses: Vec<String>,
    /// The edits also move parts outside the body, a submodel used more than once where not
    /// every copy asks for the move, or the move pulls an exact contact apart: only accepted one
    /// at a time, after reading the warnings.
    pub caution: bool,
    /// Why it needs caution, one sentence each.
    pub warnings: Vec<String>,
    /// How many identical proposals this row stands for (copies of a shared submodel that all
    /// need the same line edit).
    pub count: usize,
    /// The check's own proposals this row stands for (indices into
    /// [`kb_connect::PlacementCheck::proposals`]), and the ones they were fitted after.
    pub sources: Vec<usize>,
    pub after: Vec<usize>,
    /// Not a near miss: an axle whose stop sits inside a part ([`buried_stops`]), moved out.
    pub stop: bool,
}

impl Proposal {
    /// Every moving instance.
    pub fn insts(&self) -> impl Iterator<Item = usize> + '_ {
        self.moves.iter().flat_map(|(i, _)| i.iter().copied())
    }

    /// The largest move (LDU).
    pub fn size(&self) -> f64 {
        self.moves.iter().map(|m| m.1.length()).fold(0.0, f64::max)
    }
}

/// The result of a placement check.
#[derive(Debug, Clone, Default)]
pub struct Check {
    pub proposals: Vec<Proposal>,
    /// Near misses found (all of them, fixed or not).
    pub misses: usize,
    /// Near misses no proposal closes.
    pub unresolved: usize,
    /// Proposals left out because their lines are marked `NOSNAP`.
    pub skipped: usize,
    /// Unresolved near misses that can be joined where they are.
    pub joins: Vec<Join>,
}

impl Check {
    /// The proposals that need no care (what *Accept all safe* and `--snap-all` take), less any
    /// fitted after a move that is not among them: a body moved onto another that stays where
    /// it is would land beside it.
    pub fn safe(&self) -> Vec<Proposal> {
        let mut ok: Vec<bool> = self.proposals.iter().map(|p| !p.caution).collect();
        loop {
            let made: BTreeSet<usize> =
                self.proposals.iter().zip(&ok).filter(|(_, ok)| **ok).flat_map(|(p, _)| p.sources.iter().copied()).collect();
            let mut changed = false;
            for (p, ok) in self.proposals.iter().zip(&mut ok) {
                if *ok && p.after.iter().any(|a| !made.contains(a)) {
                    *ok = false;
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        self.proposals.iter().zip(ok).filter(|(_, ok)| *ok).map(|(p, _)| p.clone()).collect()
    }
}

/// A near miss no small move closes (a pin a little off its hole where a linkage closes, or a
/// model built with some slop), with the connection *Connect to…* would make for it. Joined as
/// it is, nothing moves: the joint takes the axis as the parts stand.
#[derive(Debug, Clone)]
pub struct Join {
    /// "3673 Technic Pin in 3701 Technic Brick 1 x 4 with Holes: axes 0.75 LDU apart".
    pub title: String,
    pub fix: crate::problems::Fix,
}

/// "2780 Technic Pin with Friction and Slots" for every graph part.
pub fn part_names(scene: &Scene, conn: &ConnView, lib: &kb_ldraw::Library) -> Vec<String> {
    conn.inst_of
        .iter()
        .map(|&i| match &scene.instances[i as usize].mesh {
            kb_mesh::MeshKey::Library(n) => {
                let d = lib.entry(n).map(|e| e.description.to_string()).unwrap_or_default();
                format!("{} {}", n.stem(), d.split_whitespace().collect::<Vec<_>>().join(" "))
            }
            kb_mesh::MeshKey::Doc { doc, file } => {
                scene.doc_file(*doc, *file).and_then(|(_, f)| f.name.as_ref()).map_or_else(|| "embedded part".into(), |n| n.to_string())
            }
        })
        .collect()
}

/// Source line numbers (1-based) of the lines a set of edits rewrites, as `file:line`.
pub fn edit_lines(scene: &Scene, edits: &[LineEdit]) -> Vec<String> {
    edits
        .iter()
        .map(|e| {
            let (d, f, l) = e.origin;
            let file = scene.docs[d as usize].files.get(f as usize);
            let number = file.and_then(|f| f.lines.get(l as usize)).map_or(0, |e| e.number);
            let fname = file.and_then(|f| f.name.as_ref()).map_or_else(|| "main".to_string(), |n| n.to_string());
            format!("{fname}:{number}")
        })
        .collect()
}

/// The edits for a set of accepted proposals: moves of the same instance add up, so proposals
/// that move the same line give one edit.
pub fn accepted_edits(scene: &Scene, accepted: &[&Proposal]) -> Vec<LineEdit> {
    let moves: Vec<(&[usize], DVec3)> = accepted.iter().flat_map(|p| p.moves.iter().map(|(i, t)| (i.as_slice(), *t))).collect();
    kb_mesh::edit::edits_for_moves(scene, &moves)
}

/// Runs the check on a loaded model. `name` describes a graph part ("2780 Technic Pin ...").
pub fn check(scene: &Scene, conn: &ConnView, name: &dyn Fn(u32) -> String) -> Check {
    rows(kb_connect::placement_check(&conn.parts, &conn.graph), scene, conn, name)
}

/// Turns the near misses and proposals of a check (run elsewhere, e.g. on a worker thread) into
/// rows of line edits for this model.
pub fn rows(pc: kb_connect::PlacementCheck, scene: &Scene, conn: &ConnView, name: &dyn Fn(u32) -> String) -> Check {
    let lines = kb_mesh::edit::Lines::new(scene);
    let nosnap = nosnap_lines(&scene.docs);
    // Lines on an instance's placing chain (its own and every submodel line above it).
    let chain = |i: usize| -> Vec<Origin> {
        let inst = &scene.instances[i];
        let mut out = vec![inst.origin];
        let mut p = inst.parent;
        while let Some(pi) = p {
            out.push(scene.placements[pi as usize].origin);
            p = scene.placements[pi as usize].parent;
        }
        out
    };
    let mut out = Check { misses: pc.misses.len(), unresolved: pc.unresolved.len(), ..Default::default() };
    let miss_text = |m: &kb_connect::NearMiss| {
        format!(
            "{} in {}: axes {:.2} LDU apart{}",
            name(m.male),
            name(m.female),
            m.offset.length(),
            if m.angle_deg > 0.05 { format!(", {:.1}° out of parallel", m.angle_deg) } else { String::new() }
        )
    };
    // Bodies already joined to each other (a joint the geometry gives, or an edited one) need no
    // second joint.
    let cluster = |p: u32| conn.graph.cluster_of[p as usize];
    let joined: BTreeSet<(u32, u32)> = conn.graph.relations.iter().map(|&(a, b, _)| (a.min(b), a.max(b))).collect();
    for &i in &pc.unresolved {
        let m = &pc.misses[i];
        let (a, b) = (cluster(m.male), cluster(m.female));
        if joined.contains(&(a.min(b), a.max(b))) || out.joins.iter().any(|j| (j.fix.a, j.fix.b) == (m.male, m.female)) {
            continue;
        }
        let Some((change, crate::connect_to::Basis::SharedAxis, why)) = crate::connect_to::propose(conn, m.male, m.female) else {
            continue;
        };
        let label = format!("Connect {} to {}: {why}", name(m.male), name(m.female));
        out.joins.push(Join { title: miss_text(m), fix: crate::problems::Fix { label, a: m.male, b: m.female, change } });
    }
    // Identical line edits (copies of a shared submodel) become one row.
    type Key = Vec<(Origin, [i64; 3])>;
    let mut rows: BTreeMap<Key, Proposal> = BTreeMap::new();
    let mut dragged_of: BTreeMap<Key, BTreeSet<usize>> = BTreeMap::new();
    for (pi, p) in pc.proposals.iter().enumerate() {
        let insts: Vec<usize> = p.parts.iter().map(|&g| conn.inst_of[g as usize] as usize).collect();
        if insts.iter().any(|&i| chain(i).iter().any(|o| nosnap.contains(o))) {
            out.skipped += 1;
            continue;
        }
        let edits = lines.edits(scene, &insts, DAffine3::from_translation(p.delta));
        let key: Key = edits
            .iter()
            .map(|e| (e.origin, [e.xform.translation.x, e.xform.translation.y, e.xform.translation.z].map(|v| (v * 1e4).round() as i64)))
            .collect();
        let dragged = dragged_of.entry(key.clone()).or_default();
        dragged.extend(edits.iter().flat_map(|e| e.drags.iter().copied()));
        let onto: Vec<usize> = p.onto.iter().map(|&g| conn.inst_of[g as usize] as usize).collect();
        if let Some(row) = rows.get_mut(&key) {
            row.moves.push((insts, p.delta));
            row.onto.extend(onto);
            row.count += 1;
            row.sources.push(pi);
            row.after.extend(&p.after);
            continue;
        }
        let body = if p.parts.len() == 1 { name(p.parts[0]) } else { format!("{} and {} more parts", name(p.parts[0]), p.parts.len() - 1) };
        let title = format!("{body}: {:.1} LDU onto {}", p.delta.length(), p.onto.first().map_or_else(String::new, |&g| name(g)));
        let misses = p.fixes.iter().map(|&i| miss_text(&pc.misses[i])).collect();
        let mut detail = format!(
            "Move ({:+.2}, {:+.2}, {:+.2}) LDU; closes {} near miss{}",
            p.delta.x,
            p.delta.y,
            p.delta.z,
            p.fixes.len(),
            if p.fixes.len() == 1 { "" } else { "es" }
        );
        let mut warnings = Vec::new();
        if !p.carried.is_empty() {
            let gears: usize = p.carried.iter().map(|&c| conn.graph.clusters[c as usize].parts.len()).sum();
            detail += &format!(
                "; carries {gears} part{} along on {} axle{} to keep the gears in mesh",
                if gears == 1 { "" } else { "s" },
                p.carried.len(),
                if p.carried.len() == 1 { "" } else { "s" }
            );
        }
        match p.breaks {
            Some(b) if b.kind == kb_connect::BreakKind::Mesh => {
                detail += "; opens 1";
                warnings.push(format!(
                    "This pulls {} out of mesh with {} ({:.2} LDU), and the other gear cannot follow. The gears are placed two ways; check which one is right.",
                    name(b.male),
                    name(b.female),
                    b.apart
                ));
            }
            Some(b) => {
                detail += "; opens 1";
                warnings.push(format!(
                    "This pulls {} out of {}: they end up {:.2} LDU apart. The body is placed two ways; check which one is right.",
                    name(b.male),
                    name(b.female),
                    b.apart
                ));
            }
            None => {}
        }
        rows.insert(
            key,
            Proposal {
                moves: vec![(insts, p.delta)],
                onto,
                edits,
                title,
                detail,
                misses,
                caution: false,
                warnings,
                count: 1,
                sources: vec![pi],
                after: p.after.clone(),
                stop: false,
            },
        );
    }
    for (key, mut row) in rows {
        // Parts dragged along that are themselves moved by another copy are not dragged.
        let moving: BTreeSet<usize> = row.insts().collect();
        let dragged: BTreeSet<usize> = dragged_of[&key].difference(&moving).copied().collect();
        let copies = row.edits.iter().map(|e| e.copies).max().unwrap_or(1);
        let n = row.edits.len();
        row.detail += &format!("; rewrites {n} line{}", if n == 1 { "" } else { "s" });
        if row.count > 1 {
            row.detail += &format!("; the same fix in {} copies of a submodel", row.count);
            row.title = format!("{} (×{})", row.title, row.count);
        }
        if !dragged.is_empty() {
            row.detail +=
                &format!("; also moves {} other part{} placed by the same line", dragged.len(), if dragged.len() == 1 { "" } else { "s" });
        }
        if copies > row.count {
            row.detail += &format!("; the line is in a submodel used {copies} times, so all {copies} copies move");
        }
        if !dragged.is_empty() || copies > row.count {
            row.warnings.push("This also moves parts outside the snapping body. Check the preview.".into());
        }
        row.caution = !row.warnings.is_empty();
        out.proposals.push(row);
    }
    out.proposals.sort_by(|a, b| a.caution.cmp(&b.caution).then(b.count.cmp(&a.count)).then(b.size().total_cmp(&a.size())));
    out
}

/// Axles whose stop sits inside a part ([`kb_connect::buried_stops`]), each as the move that
/// brings the stop out: against the face of the hole, or flush in its recess. Lines marked
/// `NOSNAP` are left alone.
pub fn buried_stops(scene: &Scene, conn: &ConnView, name: &dyn Fn(u32) -> String) -> Vec<Proposal> {
    let found = kb_connect::buried_stops(&conn.parts);
    if found.is_empty() {
        return Vec::new();
    }
    let lines = kb_mesh::edit::Lines::new(scene);
    let nosnap = nosnap_lines(&scene.docs);
    let mut out: Vec<Proposal> = Vec::new();
    for b in found {
        let (inst, onto) = (conn.inst_of[b.axle as usize] as usize, conn.inst_of[b.inside as usize] as usize);
        if nosnap.contains(&scene.instances[inst].origin) {
            continue;
        }
        let edits = lines.edits(scene, &[inst], DAffine3::from_translation(b.delta));
        // Copies of a shared submodel ask for the same line edit: one row.
        if out.iter().any(|p| p.edits.iter().map(|e| e.origin).eq(edits.iter().map(|e| e.origin))) {
            continue;
        }
        let dragged = edits.iter().map(|e| e.drags.len()).sum::<usize>();
        let mut warnings = Vec::new();
        if dragged > 0 {
            warnings.push("This also moves other parts placed by the same line. Check the preview.".to_string());
        }
        out.push(Proposal {
            moves: vec![(vec![inst], b.delta)],
            onto: vec![onto],
            edits,
            title: format!("{} in {}", name(b.axle), name(b.inside)),
            detail: format!("Move ({:+.2}, {:+.2}, {:+.2}) LDU along the axle", b.delta.x, b.delta.y, b.delta.z),
            misses: Vec::new(),
            caution: !warnings.is_empty(),
            warnings,
            count: 1,
            sources: Vec::new(),
            after: Vec::new(),
            stop: true,
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn row(sources: &[usize], after: &[usize], caution: bool) -> Proposal {
        Proposal {
            moves: Vec::new(),
            onto: Vec::new(),
            edits: Vec::new(),
            title: String::new(),
            detail: String::new(),
            misses: Vec::new(),
            caution,
            warnings: Vec::new(),
            count: sources.len(),
            sources: sources.to_vec(),
            after: after.to_vec(),
            stop: false,
        }
    }

    #[test]
    fn a_safe_move_fitted_after_one_that_needs_care_is_not_safe() {
        // 0 is safe; 1 needs care; 2 was fitted after 1 moved its body; 3 after 2; 4 after 0.
        let check = Check {
            proposals: vec![
                row(&[0], &[], false),
                row(&[1], &[], true),
                row(&[2], &[1], false),
                row(&[3], &[2], false),
                row(&[4, 5], &[0], false),
            ],
            ..Default::default()
        };
        let safe: Vec<Vec<usize>> = check.safe().into_iter().map(|p| p.sources).collect();
        assert_eq!(safe, vec![vec![0], vec![4, 5]]);
        // Nor one fitted after a move left out for `NOSNAP` (it is in no row at all).
        let check = Check { proposals: vec![row(&[1], &[0], false)], ..Default::default() };
        assert!(check.safe().is_empty());
    }
}
