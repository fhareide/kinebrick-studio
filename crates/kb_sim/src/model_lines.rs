//! The model's lines as the Parts and Source panes see them: which parts a line places, which lines
//! a selection is, the build steps of a file, and a text edit turned into line commands.

use kb_editor::{At, EditDoc, EditError, Tx};
use kb_ldraw::{Library, Line, Meta, PartName};
use kb_mesh::Scene;
use std::collections::{BTreeSet, HashMap};

/// The instances line `at` places: its own part, or every part of the submodel it places (each
/// use of a submodel file's line places a part).
pub fn instances_of_line(scene: &Scene, at: At) -> Vec<usize> {
    (0..scene.instances.len())
        .filter(|&i| {
            let inst = &scene.instances[i];
            if inst.origin == at {
                return true;
            }
            let mut p = inst.parent;
            while let Some(pi) = p {
                let pl = &scene.placements[pi as usize];
                if pl.origin == at {
                    return true;
                }
                p = pl.parent;
            }
            false
        })
        .collect()
}

/// Every line that places one of `insts`: their own lines and the submodel lines above them.
pub fn lines_of_instances(scene: &Scene, insts: impl IntoIterator<Item = usize>) -> BTreeSet<At> {
    let mut out = BTreeSet::new();
    for i in insts {
        placing_lines(scene, i, |at| {
            out.insert(at);
        });
    }
    out
}

/// Calls `f` with each line that places instance `i`: its own and the submodel lines above it.
fn placing_lines(scene: &Scene, i: usize, mut f: impl FnMut(At)) {
    let Some(inst) = scene.instances.get(i) else { return };
    f(inst.origin);
    let mut p = inst.parent;
    while let Some(pi) = p {
        let pl = &scene.placements[pi as usize];
        f(pl.origin);
        p = pl.parent;
    }
}

/// For each line that places a part of `hidden`: how many parts it places and how many of them
/// are hidden. Lines not in it have none hidden.
pub fn hidden_by_line(scene: &Scene, hidden: &BTreeSet<usize>) -> HashMap<At, (u32, u32)> {
    let mut out: HashMap<At, (u32, u32)> = lines_of_instances(scene, hidden.iter().copied()).into_iter().map(|at| (at, (0, 0))).collect();
    if !out.is_empty() {
        for i in 0..scene.instances.len() {
            let off = u32::from(hidden.contains(&i));
            placing_lines(scene, i, |at| {
                if let Some((all, hid)) = out.get_mut(&at) {
                    *all += 1;
                    *hid += off;
                }
            });
        }
    }
    out
}

/// A file's lines split at `0 STEP` / `0 ROTSTEP`: each step's line indices (the step line ends
/// its step). A file ending in a step line has an empty last step: new parts go there.
pub fn steps(doc: &EditDoc, d: u32, f: u32) -> Vec<Vec<u32>> {
    let mut out = vec![Vec::new()];
    for l in 0..doc.file_len(d, f).unwrap_or(0) {
        let Some(e) = doc.entry((d, f, l)) else { break };
        out.last_mut().expect("never empty").push(l);
        if matches!(e.line, Line::Meta(Meta::Step | Meta::RotStep(_))) {
            out.push(Vec::new());
        }
    }
    out
}

/// A file's text, one string per line.
pub fn file_lines(doc: &EditDoc, d: u32, f: u32) -> Vec<String> {
    (0..doc.file_len(d, f).unwrap_or(0)).map(|l| doc.text((d, f, l)).unwrap_or_default()).collect()
}

/// Old lines `old.0..old.1` became new lines `new.0..new.1`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Hunk {
    pub old: (usize, usize),
    pub new: (usize, usize),
}

/// The changed runs between two texts (by line; common lines are kept as they are).
pub fn diff_lines(old: &[String], new: &[String]) -> Vec<Hunk> {
    // Common head and tail first: a typical edit touches a few lines of a long file.
    let head = old.iter().zip(new).take_while(|(a, b)| a == b).count();
    let tail = old[head..].iter().rev().zip(new[head..].iter().rev()).take_while(|(a, b)| a == b).count();
    let (a, b) = (&old[head..old.len() - tail], &new[head..new.len() - tail]);
    if a.is_empty() && b.is_empty() {
        return Vec::new();
    }
    // Longest common subsequence of the middle (small after trimming; a pasted file falls back to
    // one hunk past a size where the table would be big).
    if a.len() * b.len() > 4_000_000 {
        return vec![Hunk { old: (head, head + a.len()), new: (head, head + b.len()) }];
    }
    let (n, m) = (a.len(), b.len());
    let mut lcs = vec![0u32; (n + 1) * (m + 1)];
    let at = |i: usize, j: usize| i * (m + 1) + j;
    for i in (0..n).rev() {
        for j in (0..m).rev() {
            lcs[at(i, j)] = if a[i] == b[j] { lcs[at(i + 1, j + 1)] + 1 } else { lcs[at(i + 1, j)].max(lcs[at(i, j + 1)]) };
        }
    }
    let mut hunks = Vec::new();
    let (mut i, mut j) = (0, 0);
    let mut open: Option<(usize, usize)> = None;
    let mut close = |open: &mut Option<(usize, usize)>, i: usize, j: usize| {
        if let Some((oi, oj)) = open.take() {
            hunks.push(Hunk { old: (head + oi, head + i), new: (head + oj, head + j) });
        }
    };
    while i < n || j < m {
        if i < n && j < m && a[i] == b[j] {
            close(&mut open, i, j);
            i += 1;
            j += 1;
            continue;
        }
        open.get_or_insert((i, j));
        if j < m && (i == n || lcs[at(i, j + 1)] >= lcs[at(i + 1, j)]) {
            j += 1;
        } else {
            i += 1;
        }
    }
    close(&mut open, i, j);
    hunks
}

/// Why a text can't be applied: the line (0-based, in the new text) and the reason.
#[derive(Debug, Clone, PartialEq)]
pub struct TextError {
    pub line: usize,
    pub message: String,
}

/// Checks the changed lines of a file's new text: every line parses, part lines name parts the
/// library or the model has, and the lines that start and end an MPD file stay as they are.
pub fn check(doc: &EditDoc, lib: &Library, d: u32, old: &[String], new: &[String], hunks: &[Hunk]) -> Result<(), TextError> {
    let file_meta = |t: &str| matches!(kb_ldraw::parse_line(t, 0, &mut Vec::new()), Line::Meta(Meta::File(_) | Meta::NoFile));
    let models: Vec<PartName> =
        doc.docs().get(d as usize).map_or(Vec::new(), |doc| doc.files.iter().filter_map(|f| f.name.clone()).collect());
    for h in hunks {
        if let Some(i) = (h.old.0..h.old.1).find(|&i| file_meta(&old[i])) {
            // The line is kept if the new text has it at the matching place.
            let k = h.new.0 + (i - h.old.0);
            if k >= h.new.1 || new[k] != old[i] {
                return Err(TextError {
                    line: k.min(new.len().saturating_sub(1)),
                    message: format!("“{}” starts or ends a submodel: it can't be changed or removed here", old[i].trim()),
                });
            }
        }
        for (k, text) in new.iter().enumerate().take(h.new.1).skip(h.new.0) {
            let mut diags = Vec::new();
            match kb_ldraw::parse_line(text, k as u32 + 1, &mut diags) {
                Line::Raw(_) => {
                    let why = diags.first().map_or("not an LDraw line".to_string(), |d| d.message.to_string());
                    return Err(TextError { line: k, message: why });
                }
                Line::Meta(Meta::File(_) | Meta::NoFile) if !(h.old.0..h.old.1).any(|i| old[i] == *text) => {
                    return Err(TextError { line: k, message: "submodels can't be added here: use a new file line elsewhere".into() });
                }
                Line::Ref { file, .. } if lib.entry(&file).is_none() && !models.contains(&file) => {
                    return Err(TextError { line: k, message: format!("no part or submodel named {file}") });
                }
                _ => {}
            }
        }
    }
    Ok(())
}

/// What a line is for pairing old and new lines in a hunk: a part line by the part it places (so
/// editing its position or colour keeps the line's identity), anything else by its text.
fn pairing_key(text: &str) -> String {
    match kb_ldraw::parse_line(text, 0, &mut Vec::new()) {
        Line::Ref { file, .. } => format!("1 {file}"),
        _ => text.trim().to_string(),
    }
}

/// One step of a hunk, in file order: an old line kept (replaced by a new one), removed, or a new
/// line inserted.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Step {
    Pair(usize, usize),
    Remove(usize),
    Insert(usize),
}

/// Aligns a hunk's old and new lines by [`pairing_key`] (longest common subsequence).
fn align(old: &[String], new: &[String]) -> Vec<Step> {
    let (a, b): (Vec<String>, Vec<String>) = (old.iter().map(|t| pairing_key(t)).collect(), new.iter().map(|t| pairing_key(t)).collect());
    let (n, m) = (a.len(), b.len());
    let mut lcs = vec![0u32; (n + 1) * (m + 1)];
    let at = |i: usize, j: usize| i * (m + 1) + j;
    for i in (0..n).rev() {
        for j in (0..m).rev() {
            lcs[at(i, j)] = if a[i] == b[j] { lcs[at(i + 1, j + 1)] + 1 } else { lcs[at(i + 1, j)].max(lcs[at(i, j + 1)]) };
        }
    }
    let (mut i, mut j, mut steps) = (0, 0, Vec::new());
    while i < n || j < m {
        if i < n && j < m && a[i] == b[j] {
            steps.push(Step::Pair(i, j));
            i += 1;
            j += 1;
        } else if j < m && (i == n || lcs[at(i, j + 1)] >= lcs[at(i + 1, j)]) {
            steps.push(Step::Insert(j));
            j += 1;
        } else {
            steps.push(Step::Remove(i));
            i += 1;
        }
    }
    steps
}

/// Turns the hunks into commands on file `(d, f)`. In each hunk, old and new lines placing the
/// same part are paired and the old line is replaced (it keeps its identity, so the part stays
/// selected); the rest is inserted or removed. Steps go last to first so line numbers hold.
pub fn apply(tx: &mut Tx, (d, f): (u32, u32), new: &[String], hunks: &[Hunk]) -> Result<(), EditError> {
    for h in hunks.iter().rev() {
        let old: Vec<String> = (h.old.0..h.old.1).map(|l| tx.doc().text((d, f, l as u32)).unwrap_or_default()).collect();
        let fresh = &new[h.new.0..h.new.1];
        let steps = align(&old, fresh);
        for &step in steps.iter().rev() {
            match step {
                Step::Pair(i, j) if old[i] != fresh[j] => tx.replace((d, f, (h.old.0 + i) as u32), fresh[j].clone())?,
                Step::Pair(..) => {}
                Step::Remove(i) => tx.remove((d, f, (h.old.0 + i) as u32), 1)?,
                Step::Insert(j) => {
                    // Before the first old line after it (inserts at one place go last to first).
                    let before = old_before(&steps, j);
                    tx.insert((d, f, (h.old.0 + before) as u32), [fresh[j].clone()])?;
                }
            }
        }
    }
    Ok(())
}

/// How many of the hunk's old lines come before new line `j` in the alignment.
fn old_before(steps: &[Step], j: usize) -> usize {
    let mut count = 0;
    for s in steps {
        match *s {
            Step::Insert(k) if k == j => return count,
            Step::Pair(..) | Step::Remove(_) => count += 1,
            _ => {}
        }
    }
    count
}

#[cfg(test)]
mod tests {
    use super::*;

    fn s(v: &[&str]) -> Vec<String> {
        v.iter().map(|x| x.to_string()).collect()
    }

    /// Applies the hunks to `old` the way [`apply`] does to a file.
    fn replay(old: &[String], new: &[String], hunks: &[Hunk]) -> Vec<String> {
        let mut out = old.to_vec();
        for h in hunks.iter().rev() {
            out.splice(h.old.0..h.old.1, new[h.new.0..h.new.1].iter().cloned());
        }
        out
    }

    #[test]
    fn no_change_no_hunks() {
        let a = s(&["a", "b"]);
        assert!(diff_lines(&a, &a).is_empty());
    }

    #[test]
    fn one_changed_line_is_one_replace() {
        let (a, b) = (s(&["a", "b", "c"]), s(&["a", "B", "c"]));
        assert_eq!(diff_lines(&a, &b), vec![Hunk { old: (1, 2), new: (1, 2) }]);
    }

    #[test]
    fn inserts_and_removals_round_trip() {
        let cases = [
            (s(&["a", "b", "c"]), s(&["a", "x", "b", "c", "y"])),
            (s(&["a", "b", "c", "d"]), s(&["b", "d"])),
            (s(&[]), s(&["a"])),
            (s(&["a"]), s(&[])),
            (s(&["a", "b", "a", "b"]), s(&["b", "a", "b", "a"])),
            (s(&["1", "2", "3", "4", "5"]), s(&["1", "x", "3", "y", "5", "6"])),
        ];
        for (a, b) in cases {
            let h = diff_lines(&a, &b);
            assert_eq!(replay(&a, &b, &h), b, "{a:?} -> {b:?}: {h:?}");
        }
    }

    #[test]
    fn text_edits_apply_as_one_undo_entry() {
        let text = "0 Model\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 3002.dat\n0 STEP\n";
        let (doc, _) = kb_ldraw::parse_document(text.as_bytes());
        let mut ed = kb_editor::Editor::new(EditDoc::new(vec![std::sync::Arc::new(doc)]));
        let old = file_lines(ed.doc(), 0, 0);
        let id = ed.doc().line_id((0, 0, 2));
        let mut new = old.clone();
        new[2] = "1 4 20 0 0 1 0 0 0 1 0 0 0 1 3002.dat".into();
        new.remove(1);
        new.insert(3, "0 // a note".into());
        let hunks = diff_lines(&old, &new);
        ed.run("Edit text", |tx| apply(tx, (0, 0), &new, &hunks)).unwrap();
        assert_eq!(file_lines(ed.doc(), 0, 0), new);
        // The moved part kept its identity.
        assert_eq!(ed.doc().line_id((0, 0, 1)), id);
        ed.undo().unwrap();
        assert_eq!(file_lines(ed.doc(), 0, 0), old);
    }

    #[test]
    fn steps_split_at_step_lines() {
        let text = "0 Model\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\n0 STEP\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\n0 STEP\n";
        let (doc, _) = kb_ldraw::parse_document(text.as_bytes());
        let ed = EditDoc::new(vec![std::sync::Arc::new(doc)]);
        assert_eq!(steps(&ed, 0, 0), vec![vec![0, 1, 2], vec![3, 4], vec![]]);
    }
}
