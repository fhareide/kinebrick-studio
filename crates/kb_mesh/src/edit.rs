//! Placement edits (S13, pulled forward for the placement check, P4S T9.1): rigid moves of part
//! instances turned into rewritten type-1 lines, written back with every other byte unchanged.
//!
//! A move is given in model space (`new = delta * old`). Each moved instance is edited through the
//! highest placing line whose whole contents move with it: the submodel line when a submodel
//! moves as a whole (the steps of a stair lifter), otherwise the part's own line. The new line
//! keeps the line's own frame: `L' = L · W⁻¹ · delta · W`, with `W` the model-space transform of
//! what the line places.

use crate::{Scene, scene::Placement};
use glam::DAffine3;
use kb_ldraw::{Document, Line, LineEntry, Meta, parse_document, write_document};
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// A placing line: (document, file, line index).
pub type Origin = (u32, u32, u32);

/// One rewritten type-1 line.
#[derive(Debug, Clone, PartialEq)]
pub struct LineEdit {
    pub origin: Origin,
    /// The line's new transform (in its file's frame).
    pub xform: DAffine3,
    /// How many times the file holding the line is placed: above 1, the edit moves every copy.
    pub copies: usize,
    /// Instances the line places that were not asked to move (they move too).
    pub drags: Vec<usize>,
}

/// What a line places: a part instance (several for a split assembly) or a submodel.
#[derive(Debug, Clone, Copy)]
enum Placed {
    Instances,
    Submodel,
}

/// One use of a line: the line, and the submodel placement it sits in. A line inside a submodel
/// used several times has one use per copy (each with its own transform and contents).
type Use = (Origin, Option<u32>);

/// The model-space transform of what a line use places, and the instances under it.
#[derive(Debug)]
struct LineInfo {
    world: DAffine3,
    placed: Placed,
    under: Vec<usize>,
}

fn line_infos(scene: &Scene) -> HashMap<Use, LineInfo> {
    let mut out: HashMap<Use, LineInfo> = HashMap::new();
    // Instances under each placement, transitively.
    let mut under: Vec<Vec<usize>> = vec![Vec::new(); scene.placements.len()];
    for (i, inst) in scene.instances.iter().enumerate() {
        let mut p = inst.parent;
        while let Some(pi) = p {
            under[pi as usize].push(i);
            p = scene.placements[pi as usize].parent;
        }
        let e = out.entry((inst.origin, inst.parent)).or_insert_with(|| LineInfo {
            world: piece_line_world(scene, i),
            placed: Placed::Instances,
            under: Vec::new(),
        });
        e.under.push(i);
    }
    for (pi, Placement { origin, parent, xform, .. }) in scene.placements.iter().enumerate() {
        out.insert((*origin, *parent), LineInfo { world: *xform, placed: Placed::Submodel, under: std::mem::take(&mut under[pi]) });
    }
    out
}

/// The model-space transform of the line that placed instance `i`. For a piece of a split
/// assembly this is the assembly line, not the piece: parent transform · line transform.
fn piece_line_world(scene: &Scene, i: usize) -> DAffine3 {
    let inst = &scene.instances[i];
    let parent = inst.parent.map_or(DAffine3::IDENTITY, |p| scene.placements[p as usize].xform);
    match line_xform(scene, inst.origin) {
        Some(l) => parent * l,
        None => inst.xform,
    }
}

fn line_xform(scene: &Scene, (d, f, l): Origin) -> Option<DAffine3> {
    match &scene.docs.get(d as usize)?.files.get(f as usize)?.lines.get(l as usize)?.line {
        Line::Ref { xform, .. } => Some(*xform),
        _ => None,
    }
}

/// How many times each (document, file) is placed (the top-level model counts once).
fn copies_of(scene: &Scene, (d, f, _): Origin) -> usize {
    if (d, f) == (0, 0) {
        return 1;
    }
    scene.placements.iter().filter(|p| p.file == (d, f)).count().max(1)
}

/// The line edits that move instances `moved` by `delta` (model space). Moving parts in one copy
/// of a shared submodel edits the submodel's line, which moves every copy (see `copies`).
pub fn line_edits(scene: &Scene, moved: &[usize], delta: DAffine3) -> Vec<LineEdit> {
    Lines::new(scene).edits(scene, moved, delta)
}

/// Every line use of a scene, indexed once for many [`Lines::edits`] calls.
#[derive(Debug)]
pub struct Lines(HashMap<Use, LineInfo>);

impl Lines {
    pub fn new(scene: &Scene) -> Self {
        Self(line_infos(scene))
    }

    /// See [`line_edits`].
    pub fn edits(&self, scene: &Scene, moved: &[usize], delta: DAffine3) -> Vec<LineEdit> {
        edits_with(&self.0, scene, moved, delta)
    }
}

fn edits_with(infos: &HashMap<Use, LineInfo>, scene: &Scene, moved: &[usize], delta: DAffine3) -> Vec<LineEdit> {
    let set: BTreeSet<usize> = moved.iter().copied().collect();
    let mut chosen: BTreeSet<Use> = BTreeSet::new();
    for &i in &set {
        // The highest placement on the instance's chain whose whole contents move.
        let inst = &scene.instances[i];
        let mut key = (inst.origin, inst.parent);
        let mut p = inst.parent;
        while let Some(pi) = p {
            let pl = &scene.placements[pi as usize];
            let k = (pl.origin, pl.parent);
            if infos[&k].under.iter().all(|u| set.contains(u)) {
                key = k;
            }
            p = pl.parent;
        }
        chosen.insert(key);
    }
    // Drop uses inside a chosen submodel (its line already moves them).
    let inside = |k: &Use| {
        let first = infos[k].under.first().copied();
        chosen.iter().any(|c| c != k && matches!(infos[c].placed, Placed::Submodel) && first.is_some_and(|f| infos[c].under.contains(&f)))
    };
    chosen
        .iter()
        .filter(|k| !inside(k))
        .filter_map(|k| {
            let info = &infos[k];
            let l = line_xform(scene, k.0)?;
            let xform = l * info.world.inverse() * delta * info.world;
            let drags = info.under.iter().copied().filter(|u| !set.contains(u)).collect();
            Some(LineEdit { origin: k.0, xform, copies: copies_of(scene, k.0), drags })
        })
        .collect()
}

/// The line edits for several translations at once: moves of the same instance add up first, so
/// two accepted proposals that both move a line give one edit.
pub fn edits_for_moves(scene: &Scene, moves: &[(&[usize], glam::DVec3)]) -> Vec<LineEdit> {
    let mut total: BTreeMap<usize, glam::DVec3> = BTreeMap::new();
    for (insts, t) in moves {
        for &i in *insts {
            *total.entry(i).or_default() += *t;
        }
    }
    // Instances with the same total move go together (rounded to 1e-6 LDU).
    let mut groups: BTreeMap<(i64, i64, i64), Vec<usize>> = BTreeMap::new();
    for (i, t) in &total {
        let key = ((t.x * 1e6).round() as i64, (t.y * 1e6).round() as i64, (t.z * 1e6).round() as i64);
        groups.entry(key).or_default().push(*i);
    }
    let lines = Lines::new(scene);
    groups
        .into_iter()
        .filter(|(k, _)| *k != (0, 0, 0))
        .flat_map(|((x, y, z), insts)| {
            let t = glam::DVec3::new(x as f64, y as f64, z as f64) / 1e6;
            lines.edits(scene, &insts, DAffine3::from_translation(t))
        })
        .collect()
}

/// Accepted moves and skips, collected before they are written.
#[derive(Debug, Clone, Default)]
pub struct PendingEdits {
    /// New transform per line.
    pub lines: BTreeMap<Origin, DAffine3>,
    /// Lines to mark `0 !KINEBRICK NOSNAP` (the placement check leaves them alone).
    pub nosnap: BTreeSet<Origin>,
    /// Lines to name with `0 !KINEBRICK ID <id>` (overrides refer to parts by these ids).
    pub ids: BTreeMap<Origin, String>,
    /// The model's connection overrides, each the text after `0 !KINEBRICK ` (`JOINT a=p1 b=p2 ...`).
    /// When set, they replace every `JOINT`, `MESH`, `RATIO` and `GROUND` line of the main file,
    /// written at its end.
    pub connections: Option<Vec<String>>,
}

/// The `!KINEBRICK` commands that are connection overrides (rewritten as one set).
pub const CONNECTION_COMMANDS: [&str; 19] = [
    "REST",
    "FLOOR",
    "PATH",
    "JOINT",
    "MESH",
    "RATIO",
    "GROUND",
    "COLLIDE",
    "CAM",
    "CONTACT",
    "LIMIT",
    "GRAVITY",
    "CLUTCH",
    "CONTACTS",
    "TEETH",
    "INTERFERENCE",
    "WEIGHT",
    "NOCONTACTS",
    "PLAY",
];

/// True for a `0 !KINEBRICK` line that is a connection override.
pub fn is_connection(line: &Line) -> bool {
    matches!(line, Line::Meta(Meta::Kinebrick(t)) if t.split_whitespace().next().is_some_and(|w| CONNECTION_COMMANDS.iter().any(|c| w.eq_ignore_ascii_case(c))))
}

impl PendingEdits {
    pub fn is_empty(&self) -> bool {
        self.lines.is_empty() && self.nosnap.is_empty() && self.ids.is_empty() && self.connections.is_none()
    }

    pub fn add(&mut self, edits: &[LineEdit]) {
        for e in edits {
            self.lines.insert(e.origin, e.xform);
        }
    }

    /// The edited documents (index → new document); unchanged documents are left out.
    pub fn apply(&self, scene: &Scene) -> BTreeMap<u32, Document> {
        let mut out: BTreeMap<u32, Document> = BTreeMap::new();
        let doc = |out: &mut BTreeMap<u32, Document>, d: u32| -> Option<()> {
            let src = scene.docs.get(d as usize)?;
            out.entry(d).or_insert_with(|| Document::clone(src));
            Some(())
        };
        for (&(d, f, l), &xform) in &self.lines {
            if doc(&mut out, d).is_none() {
                continue;
            }
            let Some(doc) = out.get_mut(&d) else { continue };
            let source = doc.source.clone();
            let Some(e) = doc.files.get_mut(f as usize).and_then(|f| f.lines.get_mut(l as usize)) else { continue };
            let original = e.span.and_then(|(s, end)| std::str::from_utf8(&source[s as usize..end as usize]).ok());
            match (original.and_then(|o| restyle(o, &xform)), e.line.clone()) {
                (Some(text), _) => e.set(Line::Raw(text.into())),
                (None, Line::Ref { color, file, .. }) => e.set(Line::Ref { color, xform, file }),
                _ => {}
            }
        }
        // Insert NOSNAP and ID lines last, from the bottom up, so earlier indices stay valid.
        let inserts: BTreeSet<Origin> = self.nosnap.iter().chain(self.ids.keys()).copied().collect();
        for &(d, f, l) in inserts.iter().rev() {
            if doc(&mut out, d).is_none() {
                continue;
            }
            let Some(file) = out.get_mut(&d).and_then(|doc| doc.files.get_mut(f as usize)) else { continue };
            let Some(eol) = file.lines.get(l as usize).map(|e| e.eol) else { continue };
            let mut metas = Vec::new();
            if self.nosnap.contains(&(d, f, l)) {
                metas.push("NOSNAP".to_string());
            }
            if let Some(id) = self.ids.get(&(d, f, l)) {
                metas.push(format!("ID {id}"));
            }
            for text in metas.into_iter().rev() {
                let mut entry = LineEntry::new(Line::Meta(Meta::Kinebrick(text.into())));
                entry.eol = eol;
                file.lines.insert(l as usize, entry);
            }
        }
        // The connection overrides replace the old set, at the end of the main file.
        if let Some(lines) = &self.connections
            && doc(&mut out, 0).is_some()
            && let Some(file) = out.get_mut(&0).and_then(|doc| doc.files.get_mut(0))
        {
            file.lines.retain(|e| !is_connection(&e.line));
            // After the last line with content (an MPD's main file ends with `0 NOFILE`: before it).
            let nofile = |e: &LineEntry| matches!(&e.line, Line::Meta(Meta::NoFile));
            // Lines after the `0 NOFILE` (a lone `0` before the next `0 FILE`) are outside the file.
            let inside = file.lines.iter().position(nofile).unwrap_or(file.lines.len());
            let end = file.lines[..inside].iter().rposition(|e| !matches!(e.line, Line::Empty)).map_or(0, |i| i + 1);
            let eol = file.lines.first().map(|e| e.eol).unwrap_or_default();
            for (k, text) in lines.iter().enumerate() {
                let mut entry = LineEntry::new(Line::Meta(Meta::Kinebrick(text.as_str().into())));
                entry.eol = eol;
                file.lines.insert(end + k, entry);
            }
        }
        out
    }

    /// Like [`PendingEdits::apply`], but each edited document is written out and read back, so
    /// it flattens and takes further edits like one loaded from disk.
    pub fn apply_reparsed(&self, scene: &Scene) -> BTreeMap<u32, Arc<Document>> {
        self.apply(scene).into_iter().map(|(d, doc)| (d, Arc::new(parse_document(&write_document(&doc)).0))).collect()
    }

    /// Writes the edits. `main_to`: where the opened model goes (its own path to save in place).
    /// Edited referenced files are written in place, so they need `in_place`; a copy of the main
    /// model alone cannot carry them. Returns the files written.
    pub fn save(&self, scene: &Scene, main_to: &Path, in_place: bool) -> Result<Vec<PathBuf>, String> {
        let edited = self.apply(scene);
        write_docs(scene, edited.iter().map(|(&d, doc)| (d, doc)), main_to, in_place)
    }
}

/// Writes documents of `scene` (index, contents) to their files: document 0 to `main_to`, the
/// others in place, which needs `in_place` (a copy of the main model alone cannot carry them).
/// Returns the files written.
pub fn write_docs<'a>(
    scene: &Scene,
    docs: impl IntoIterator<Item = (u32, &'a Document)>,
    main_to: &Path,
    in_place: bool,
) -> Result<Vec<PathBuf>, String> {
    write_files(&docs_to_write(scene, docs, main_to, in_place)?)
}

/// What [`write_docs`] would write: each file and its bytes, nothing written yet (so the writing
/// can happen elsewhere, off a thread that must not wait on the disk).
pub fn docs_to_write<'a>(
    scene: &Scene,
    docs: impl IntoIterator<Item = (u32, &'a Document)>,
    main_to: &Path,
    in_place: bool,
) -> Result<Vec<(PathBuf, Vec<u8>)>, String> {
    let docs: Vec<(u32, &Document)> = docs.into_iter().collect();
    let others: Vec<u32> = docs.iter().map(|(d, _)| *d).filter(|&d| d != 0).collect();
    if !others.is_empty() && !in_place {
        let names: Vec<String> =
            others.iter().filter_map(|&d| scene.paths.get(d as usize).cloned().flatten()).map(|p| p.display().to_string()).collect();
        return Err(format!("the edits change referenced files too ({}); save in place instead", names.join(", ")));
    }
    let mut out = Vec::new();
    for (d, doc) in docs {
        let path = if d == 0 {
            main_to.to_path_buf()
        } else {
            scene.paths.get(d as usize).cloned().flatten().ok_or_else(|| format!("document {d} has no file to write to"))?
        };
        out.push((path, write_document(doc)));
    }
    Ok(out)
}

/// The `!KINEBRICK` format version this build writes (S13 §1.1):
/// `0 !KINEBRICK VERSION 1 library=2025-03`.
pub const FORMAT_VERSION: u32 = 1;

/// The command word (uppercase) and the rest of a `!KINEBRICK` line.
fn kinebrick(e: &LineEntry) -> Option<(String, &str)> {
    let Line::Meta(Meta::Kinebrick(t)) = &e.line else { return None };
    let mut words = t.splitn(2, char::is_whitespace);
    Some((words.next()?.to_ascii_uppercase(), words.next().unwrap_or("").trim()))
}

/// The format version a document says (its main file's `VERSION` line). A file without one is
/// version 1: saved before the line existed, or by another tool.
pub fn format_version(doc: &Document) -> u32 {
    let Some(file) = doc.main() else { return 1 };
    file.lines
        .iter()
        .filter_map(kinebrick)
        .find(|(cmd, _)| cmd == "VERSION")
        .and_then(|(_, rest)| rest.split_whitespace().next()?.parse().ok())
        .unwrap_or(1)
}

/// Every word in the `!KINEBRICK` lines of `docs` other than `ID` lines (`a=p4,p5` gives `a`,
/// `p4`, `p5`): an `ID` whose id is not among them names a part nothing refers to.
pub fn named_ids<'a>(docs: impl IntoIterator<Item = &'a Document>) -> std::collections::HashSet<String> {
    let mut out = std::collections::HashSet::new();
    for doc in docs {
        for e in doc.files.iter().flat_map(|f| &f.lines) {
            if let Some((cmd, rest)) = kinebrick(e).filter(|(cmd, _)| cmd != "ID") {
                out.insert(cmd);
                out.extend(
                    rest.split(|c: char| c.is_whitespace() || matches!(c, '=' | ',' | ':' | '"'))
                        .filter(|w| !w.is_empty())
                        .map(str::to_string),
                );
            }
        }
    }
    out
}

/// `doc` as it is written (S13 §1.1), or `None` when that is how it is. As few `!KINEBRICK` lines
/// as the model needs:
/// - `ID` lines whose id nothing names (`named`, [`named_ids`] over the whole model) are left out:
///   an override or helper that used it is gone;
/// - a document left with other `!KINEBRICK` lines says `0 !KINEBRICK VERSION n library=…` in its
///   main file, after the header: `n` this build's format (or the file's, when newer: an older
///   build never makes a newer file look older), `library` the official library's release the
///   parts were placed with ([`kb_ldraw::Library::update`]; the file's own when unknown). A
///   document with none has no such line: it is plain LDraw.
pub fn for_saving(doc: &Document, named: &std::collections::HashSet<String>, library: Option<&str>) -> Option<Document> {
    let mut out = doc.clone();
    let mut changed = false;
    let old = format_version(doc);
    let mut old_library = None;
    for file in &mut out.files {
        let before = file.lines.len();
        file.lines.retain(|e| match kinebrick(e) {
            Some((cmd, rest)) if cmd == "ID" => rest.split_whitespace().next().is_none_or(|id| named.contains(id)),
            _ => true,
        });
        changed |= file.lines.len() != before;
        changed |= stamp_ids(&mut file.lines);
    }
    changed |= drop_unused_generated(&mut out);
    let others = out.files.iter().flat_map(|f| &f.lines).filter_map(kinebrick).any(|(cmd, _)| cmd != "VERSION");
    let lines = &mut out.files.first_mut()?.lines;
    let at = lines.iter().position(|e| kinebrick(e).is_some_and(|(cmd, _)| cmd == "VERSION"));
    if let Some(i) = at {
        old_library =
            kinebrick(&lines[i]).and_then(|(_, rest)| rest.split_whitespace().find_map(|w| w.strip_prefix("library=").map(str::to_string)));
    }
    let want = others.then(|| {
        let library = library.map(str::to_string).or(old_library);
        format!("VERSION {}{}", old.max(FORMAT_VERSION), library.map(|l| format!(" library={l}")).unwrap_or_default())
    });
    match (at, want) {
        (Some(i), None) => {
            lines.remove(i);
            changed = true;
        }
        (Some(i), Some(w)) if !kinebrick(&lines[i]).is_some_and(|(cmd, rest)| format!("{cmd} {rest}") == w) => {
            let eol = lines[i].eol;
            lines[i] = LineEntry::new(Line::Meta(Meta::Kinebrick(w.into())));
            lines[i].eol = eol;
            changed = true;
        }
        (None, Some(w)) => {
            let mut e = LineEntry::new(Line::Meta(Meta::Kinebrick(w.into())));
            e.eol = lines.first().map(|e| e.eol).unwrap_or_default();
            lines.insert(header_end(lines), e);
            changed = true;
        }
        _ => {}
    }
    changed.then_some(out)
}

/// `doc` with no `0 !KINEBRICK` line, for other LDraw programs (File › Export clean LDraw…, plan
/// `ldraw-roundtrip.md` R6). What the helpers generated stays as plain parts, with the members
/// they place; members nothing places any more go.
pub fn without_kinebrick(doc: &Document) -> Document {
    let mut out = doc.clone();
    out.preamble.retain(|e| kinebrick(e).is_none());
    for f in &mut out.files {
        f.lines.retain(|e| kinebrick(e).is_none());
    }
    drop_unused_generated(&mut out);
    out
}

/// Leaves out the members a helper wrote (`0 FILE kb-…`) that no line of the document places any
/// more: what another program left when it dropped the helper's lines. True when one went.
fn drop_unused_generated(doc: &mut Document) -> bool {
    let mut changed = false;
    loop {
        let used: std::collections::HashSet<&kb_ldraw::PartName> = doc.files.iter().flat_map(|f| f.refs().map(|(_, _, n)| n)).collect();
        let unused: Vec<usize> = (1..doc.files.len())
            .filter(|&i| doc.files[i].name.as_ref().is_some_and(|n| n.as_str().starts_with("kb-") && !used.contains(n)))
            .collect();
        if unused.is_empty() {
            return changed;
        }
        for i in unused.into_iter().rev() {
            doc.files.remove(i);
        }
        changed = true;
    }
}

/// Writes onto each `ID` line what it stands on (`of=… at=…`, [`kb_ldraw::ids::fingerprint`]),
/// so a file another program reordered can be put right when read. True when a line changed.
fn stamp_ids(lines: &mut [LineEntry]) -> bool {
    let mut changed = false;
    // Inside a helper's generated block nothing changes: its hash is over those lines.
    let mut generated = false;
    for i in 0..lines.len() {
        let Some((cmd, rest)) = kinebrick(&lines[i]) else { continue };
        if cmd == "GENERATED" {
            generated = rest.split_whitespace().next().is_some_and(|w| w.eq_ignore_ascii_case("BEGIN"));
        }
        if cmd != "ID" || generated {
            continue;
        }
        // The part line it names: the next one, unless another id comes first.
        let part = lines[i + 1..].iter().find_map(|e| match &e.line {
            Line::Ref { xform, file, .. } => Some(Some((xform, file))),
            _ if kinebrick(e).is_some_and(|(c, _)| c == "ID") => Some(None),
            _ => None,
        });
        let Some(Some((xform, file))) = part else { continue };
        let Line::Meta(Meta::Kinebrick(text)) = &lines[i].line else { continue };
        let want = kb_ldraw::ids::with_fingerprint(text, &kb_ldraw::ids::fingerprint(file, xform));
        if *text != want {
            let eol = lines[i].eol;
            lines[i] = LineEntry::new(Line::Meta(Meta::Kinebrick(want.into())));
            lines[i].eol = eol;
            changed = true;
        }
    }
    changed
}

/// Where a file's header ends: after its `0 FILE`, title, `Name:`, `Author:`, `!LDRAW_ORG`,
/// `!LICENSE`, `!CATEGORY`, `!KEYWORDS`, `!HISTORY`, `!HELP` and `BFC` lines at the top.
fn header_end(lines: &[LineEntry]) -> usize {
    let mut titled = false;
    for (i, e) in lines.iter().enumerate() {
        let header = match &e.line {
            Line::Comment(_) if !titled => {
                titled = true;
                true
            }
            Line::Meta(
                Meta::File(_)
                | Meta::Name(_)
                | Meta::Author(_)
                | Meta::LdrawOrg(_)
                | Meta::License(_)
                | Meta::Category(_)
                | Meta::Keywords(_)
                | Meta::History(_)
                | Meta::Help(_)
                | Meta::Bfc(_),
            ) => true,
            _ => false,
        };
        if !header {
            return i;
        }
    }
    lines.len()
}

/// Writes files (from [`docs_to_write`]); returns their paths.
pub fn write_files(files: &[(PathBuf, Vec<u8>)]) -> Result<Vec<PathBuf>, String> {
    let mut written = Vec::new();
    for (path, bytes) in files {
        std::fs::write(path, bytes).map_err(|e| format!("{}: {e}", path.display()))?;
        written.push(path.clone());
    }
    Ok(written)
}

/// A type-1 line rewritten with a new transform in the original's style: the colour and the file
/// name (with whatever spacing follows) stay as written; the twelve numbers use the original's
/// count of decimals when they all share one (`20.000000`), compact form otherwise.
pub fn restyle(original: &str, xform: &DAffine3) -> Option<String> {
    // Byte ranges of the first 14 tokens: `1`, colour, 12 numbers.
    let mut tokens: Vec<(usize, usize)> = Vec::new();
    let mut start = None;
    for (i, ch) in original.char_indices() {
        match (ch.is_whitespace(), start) {
            (false, None) => start = Some(i),
            (true, Some(s)) => {
                tokens.push((s, i));
                start = None;
                if tokens.len() == 14 {
                    break;
                }
            }
            _ => {}
        }
    }
    if tokens.len() < 14 || &original[tokens[0].0..tokens[0].1] != "1" {
        return None;
    }
    let decimals: Vec<Option<usize>> = tokens[2..14].iter().map(|&(s, e)| original[s..e].split_once('.').map(|(_, f)| f.len())).collect();
    let same = decimals.first().copied().flatten().filter(|d| decimals.iter().all(|x| *x == Some(*d)));
    let nums: Vec<String> = kb_math::affine_to_ldraw(xform)
        .iter()
        .map(|&v| match same {
            Some(d) => {
                let v = if v.abs() < 0.5 * 10f64.powi(-(d as i32)) { 0.0 } else { v };
                format!("{v:.d$}")
            }
            None => kb_ldraw::fmt_num(v),
        })
        .collect();
    let colour = &original[tokens[1].0..tokens[1].1];
    Some(format!("1 {colour} {}{}", nums.join(" "), &original[tokens[13].1..]))
}

/// Lines marked `0 !KINEBRICK NOSNAP` (the next type-1 line after the meta).
pub fn nosnap_lines(docs: &[Arc<Document>]) -> BTreeSet<Origin> {
    let mut out = BTreeSet::new();
    for (di, doc) in docs.iter().enumerate() {
        for (fi, file) in doc.files.iter().enumerate() {
            let mut pending = false;
            for (li, e) in file.lines.iter().enumerate() {
                match &e.line {
                    Line::Meta(Meta::Kinebrick(t)) if t.split_whitespace().next().is_some_and(|w| w.eq_ignore_ascii_case("NOSNAP")) => {
                        pending = true
                    }
                    Line::Ref { .. } if pending => {
                        out.insert((di as u32, fi as u32, li as u32));
                        pending = false;
                    }
                    _ => {}
                }
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::flatten_scene;
    use glam::DVec3;
    use kb_ldraw::{Library, LibraryConfig, LibraryRoot, RootKind, RootSource, parse_document};

    fn lib() -> (tempfile::TempDir, Library) {
        let dir = tempfile::tempdir().unwrap();
        let parts = dir.path().join("parts");
        std::fs::create_dir_all(&parts).unwrap();
        std::fs::write(parts.join("a.dat"), "0 A\r\n0 !LDRAW_ORG Part\r\n3 16 0 0 0 1 0 0 0 1 0\r\n").unwrap();
        let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Dir(dir.path().into()), kind: RootKind::Official }] };
        let l = Library::open(cfg, None).unwrap();
        (dir, l)
    }

    const MPD: &str = "0 FILE main.ldr\r\n0 Main\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n1 16   100 0 0  0 0 1 0 1 0 -1 0 0   step.ldr\r\n0 NOFILE\r\n0 FILE step.ldr\r\n0 Step\r\n1 4 10 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n1 4 30 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 NOFILE\r\n";

    fn scene(l: &Library, text: &str) -> Scene {
        let (doc, _) = parse_document(text.as_bytes());
        flatten_scene(l, Arc::new(doc), None)
    }

    fn written(s: &Scene, p: &PendingEdits) -> String {
        String::from_utf8(write_document(&p.apply(s)[&0])).unwrap()
    }

    #[test]
    fn ids_survive_a_program_that_reorders_parts() {
        // Saved by Kinebrick: two copies of one part, the second grounded.
        let a = "1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n";
        let b = "1 16 40 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n";
        let text = format!(
            "0 Main\r\n0 !KINEBRICK ID p1\r\n{a}0 !KINEBRICK ID p2\r\n{b}0 !KINEBRICK JOINT a=p1 b=p2 kind=turn\r\n0 !KINEBRICK GROUND p2\r\n"
        );
        let (doc, _) = parse_document(text.as_bytes());
        let saved = String::from_utf8(write_document(&for_saving(&doc, &named_ids([&doc]), None).unwrap())).unwrap();
        // LeoCAD after a step change: comment lines keep their places, the parts swap.
        let (i, j) = (saved.find(a).unwrap(), saved.find(b).unwrap());
        let mut moved = saved.clone();
        moved.replace_range(j..j + b.len(), a);
        moved.replace_range(i..i + a.len(), b);
        let (read, legacy) = kb_ldraw::upgrade_legacy(moved.into_bytes());
        let read = String::from_utf8(read).unwrap();
        assert_eq!(legacy.ids.len(), 2, "{read}");
        assert!(
            read.contains(&format!("ID p1 of=a.dat at=0,0,0\r\n{a}")) && read.contains(&format!("ID p2 of=a.dat at=40,0,0\r\n{b}")),
            "{read}"
        );
        // Read again as written: nothing to put right.
        assert!(kb_ldraw::upgrade_legacy(saved.into_bytes()).1.ids.is_empty());
    }

    #[test]
    fn a_clean_export_has_no_kinebrick_line() {
        let text = "0 FILE main.ldr\r\n0 Main\r\n0 !KINEBRICK VERSION 1\r\n0 !KINEBRICK ID p1 of=a.dat at=0,0,0\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 !KINEBRICK BAND BEGIN id=b1\r\n0 !KINEBRICK GENERATED BEGIN hash=1\r\n1 0 0 0 0 1 0 0 0 1 0 0 0 1 kb-b1.dat\r\n0 !KINEBRICK GENERATED END\r\n0 !KINEBRICK BAND END\r\n0 !KINEBRICK GROUND p1\r\n0 NOFILE\r\n0 FILE kb-b1.dat\r\n0 !LDRAW_ORG Unofficial_Part\r\n3 16 0 0 0 1 0 0 0 1 0\r\n0 NOFILE\r\n";
        let out = String::from_utf8(write_document(&without_kinebrick(&parse_document(text.as_bytes()).0))).unwrap();
        assert_eq!(
            out,
            "0 FILE main.ldr\r\n0 Main\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n1 0 0 0 0 1 0 0 0 1 0 0 0 1 kb-b1.dat\r\n0 NOFILE\r\n0 FILE kb-b1.dat\r\n0 !LDRAW_ORG Unofficial_Part\r\n3 16 0 0 0 1 0 0 0 1 0\r\n0 NOFILE\r\n"
        );
    }

    #[test]
    fn generated_members_nothing_places_are_left_out() {
        let save = |text: &str| {
            let (doc, _) = parse_document(text.as_bytes());
            for_saving(&doc, &named_ids([&doc]), None).map(|d| String::from_utf8(write_document(&d)).unwrap())
        };
        let member = |n: &str| format!("0 FILE {n}\r\n0 !LDRAW_ORG Unofficial_Part\r\n3 16 0 0 0 1 0 0 0 1 0\r\n0 NOFILE\r\n");
        // kb-b1 is placed; kb-b2 lost its helper elsewhere; own.dat is the user's, kept.
        let text = format!(
            "0 FILE main.ldr\r\n1 0 0 0 0 1 0 0 0 1 0 0 0 1 kb-b1.dat\r\n0 NOFILE\r\n{}{}{}",
            member("kb-b1.dat"),
            member("kb-b2.dat"),
            member("own.dat")
        );
        let out = save(&text).unwrap();
        assert!(out.contains("0 FILE kb-b1.dat") && !out.contains("kb-b2") && out.contains("0 FILE own.dat"), "{out}");
        assert_eq!(save(&out), None);
    }

    #[test]
    fn saving_writes_as_few_kinebrick_lines_as_the_model_needs() {
        let save = |text: &str, lib: Option<&str>| {
            let (doc, _) = parse_document(text.as_bytes());
            let named = named_ids([&doc]);
            for_saving(&doc, &named, lib).map(|d| String::from_utf8(write_document(&d)).unwrap())
        };
        let part = "1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n";
        // Plain LDraw stays plain.
        assert_eq!(save(&format!("0 Crane\r\n0 Name: crane.ldr\r\n{part}"), Some("2025-03")), None);
        // An id nothing names any more goes; with nothing else left, so does the version.
        let stale = format!("0 Crane\r\n0 !KINEBRICK VERSION 1 library=2025-03\r\n0 !KINEBRICK ID p1\r\n{part}");
        assert_eq!(save(&stale, Some("2025-03")).unwrap(), format!("0 Crane\r\n{part}"));
        // Kinebrick lines: the version after the header (title, Name, Author); named ids kept.
        let ids = format!("0 !KINEBRICK ID p1\r\n{part}0 !KINEBRICK ID p2\r\n{part}0 !KINEBRICK ID p3\r\n{part}");
        let contact = format!("0 Crane\r\n0 Name: crane.ldr\r\n0 Author: Me\r\n\r\n{ids}0 !KINEBRICK CONTACT a=p1,p2 b=p9\r\n");
        let out = save(&contact, Some("2025-03")).unwrap();
        let head = "0 Crane\r\n0 Name: crane.ldr\r\n0 Author: Me\r\n0 !KINEBRICK VERSION 1 library=2025-03\r\n\r\n";
        assert!(out.starts_with(head), "{out}");
        // Each id says what it stands on, so another program's reordering can be put right.
        assert!(
            out.contains("ID p1 of=a.dat at=0,0,0\r\n") && out.contains("ID p2 of=a.dat at=0,0,0\r\n") && !out.contains("ID p3"),
            "{out}"
        );
        // Saved again: nothing to do (an unknown library keeps the file's); a newer library
        // changes the line in place.
        assert_eq!(save(&out, Some("2025-03")), None);
        assert_eq!(save(&out, None), None);
        assert!(save(&out, Some("2025-06")).unwrap().contains("Me\r\n0 !KINEBRICK VERSION 1 library=2025-06\r\n\r\n"));
        // An MPD: inside the main file, after its FILE and title.
        let mpd = save(&MPD.replace("0 Main\r\n", "0 Main\r\n0 !KINEBRICK NOSNAP\r\n"), None).unwrap();
        assert!(mpd.starts_with("0 FILE main.ldr\r\n0 Main\r\n0 !KINEBRICK VERSION 1\r\n0 !KINEBRICK NOSNAP"), "{mpd}");
        // A newer file keeps its number.
        let newer = "0 X\r\n0 !KINEBRICK VERSION 3 library=2025-03\r\n0 !KINEBRICK FREEZE p1\r\n";
        assert_eq!(format_version(&parse_document(newer.as_bytes()).0), 3);
        assert_eq!(save(newer, Some("2025-03")), None);
    }

    #[test]
    fn one_moved_part_rewrites_only_its_line() {
        let (_d, l) = lib();
        let s = scene(&l, MPD);
        let up = DAffine3::from_translation(DVec3::new(0.0, -2.0, 0.0));
        let e = line_edits(&s, &[0], up);
        assert_eq!(e.len(), 1);
        assert_eq!(e[0].origin, (0, 0, 2));
        let mut p = PendingEdits::default();
        p.add(&e);
        let out = written(&s, &p);
        assert_eq!(out, MPD.replace("1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat", "1 16 0 -2 0 1 0 0 0 1 0 0 0 1 a.dat"));
    }

    #[test]
    fn a_whole_submodel_moves_by_its_own_line() {
        let (_d, l) = lib();
        let s = scene(&l, MPD);
        // The step's two parts are instances 1 and 2; its line is rotated, so a model-space move
        // along X is a move along the line's own frame.
        let e = line_edits(&s, &[1, 2], DAffine3::from_translation(DVec3::new(0.0, -0.8, 0.0)));
        assert_eq!(e.len(), 1);
        assert_eq!(e[0].origin, (0, 0, 3));
        assert!(e[0].drags.is_empty());
        let mut p = PendingEdits::default();
        p.add(&e);
        let out = written(&s, &p);
        assert!(out.contains("1 16 100 -0.8 0 0 0 1 0 1 0 -1 0 0   step.ldr\r\n"), "{out}");
        // Everything else is byte-identical, including the odd spacing nowhere else.
        assert_eq!(out.lines().count(), MPD.lines().count());
    }

    #[test]
    fn a_part_inside_a_submodel_moves_in_the_submodel_frame() {
        let (_d, l) = lib();
        let s = scene(&l, MPD);
        // Instance 1 sits at step-local (10, 0, 0); the step is turned 90° about Y, so model X is
        // step-local Z (or −Z): a model move of +1 in X changes the line's z.
        let e = line_edits(&s, &[1], DAffine3::from_translation(DVec3::X));
        assert_eq!(e.len(), 1);
        assert_eq!(e[0].origin, (0, 1, 2));
        let moved = s.placements[0].xform * e[0].xform;
        assert!(moved.translation.distance(s.instances[1].xform.translation + DVec3::X) < 1e-9);
    }

    #[test]
    fn a_rewritten_line_keeps_the_files_number_style() {
        let line = "1 71 20.000000 -100.000000 10.000000 -1.000000 0.000000 0.000000 0.000000 1.000000 0.000000 0.000000 0.000000 -1.000000 4519.dat";
        let (doc, _) = parse_document(line.as_bytes());
        let Line::Ref { xform, .. } = doc.files[0].lines[0].line else { panic!() };
        let moved = DAffine3::from_translation(DVec3::new(0.0, -2.0, 0.0)) * xform;
        assert_eq!(
            restyle(line, &moved).unwrap(),
            "1 71 20.000000 -102.000000 10.000000 -1.000000 0.000000 0.000000 0.000000 1.000000 0.000000 0.000000 0.000000 -1.000000 4519.dat"
        );
        // A file name with spaces stays whole.
        let sub = "1 16 -60.000080 2.837480 20.000050 1.000000 0.000000 0.000000 0.000000 1.000000 0.000000 0.000000 0.000000 1.000000 submodel group 12";
        let (doc, _) = parse_document(sub.as_bytes());
        let Line::Ref { xform, .. } = doc.files[0].lines[0].line else { panic!() };
        let moved = DAffine3::from_translation(DVec3::new(0.0, -0.8, 0.0)) * xform;
        assert!(restyle(sub, &moved).unwrap().ends_with(
            " 2.037480 20.000050 1.000000 0.000000 0.000000 0.000000 1.000000 0.000000 0.000000 0.000000 1.000000 submodel group 12"
        ));
    }

    #[test]
    fn a_part_in_a_shared_submodel_edits_one_line_for_every_copy() {
        let (_d, l) = lib();
        // The step is placed twice, the second copy turned 180° about Y.
        let twice = MPD.replace("0 NOFILE\r\n0 FILE step.ldr", "1 16 -100 0 0 -1 0 0 0 1 0 0 0 -1 step.ldr\r\n0 NOFILE\r\n0 FILE step.ldr");
        let s = scene(&l, &twice);
        let first_copy: Vec<usize> = (0..s.instances.len()).filter(|&i| s.instances[i].parent == Some(0)).collect();
        let second_copy: Vec<usize> = (0..s.instances.len()).filter(|&i| s.instances[i].parent == Some(1)).collect();
        // One part of each copy, moved the same way in each copy's own frame.
        let up = DAffine3::from_translation(DVec3::new(0.0, -1.0, 0.0));
        let a = line_edits(&s, &first_copy[..1], up);
        let b = line_edits(&s, &second_copy[..1], up);
        assert_eq!(a.len(), 1);
        assert_eq!((a[0].origin, a[0].copies), ((0, 1, 2), 2));
        assert!(a[0].drags.is_empty(), "other copies are not dragged: {:?}", a[0].drags);
        assert_eq!(a[0].origin, b[0].origin);
        assert!((a[0].xform.translation - b[0].xform.translation).length() < 1e-9, "both copies ask for the same line");
    }

    #[test]
    fn moves_of_the_same_part_combine() {
        let (_d, l) = lib();
        let s = scene(&l, MPD);
        let e = edits_for_moves(&s, &[(&[0], DVec3::new(0.0, -2.0, 0.0)), (&[0], DVec3::new(0.0, 1.0, 0.0))]);
        assert_eq!(e.len(), 1);
        assert!((e[0].xform.translation - DVec3::new(0.0, -1.0, 0.0)).length() < 1e-12);
    }

    #[test]
    fn applied_edits_reflatten_and_take_further_edits() {
        let (_d, l) = lib();
        let s = scene(&l, MPD);
        let mut p = PendingEdits::default();
        p.add(&line_edits(&s, &[1], DAffine3::from_translation(DVec3::X)));
        p.nosnap.insert((0, 0, 2));
        let mut docs = s.docs.clone();
        for (d, doc) in p.apply_reparsed(&s) {
            docs[d as usize] = doc;
        }
        let moved = crate::reflatten_scene(&l, docs, s.paths.clone(), &|_| false);
        // Same instances in the same order; only the edited one moved.
        assert_eq!(moved.instances.len(), s.instances.len());
        for (i, (a, b)) in s.instances.iter().zip(&moved.instances).enumerate() {
            assert_eq!(a.mesh, b.mesh);
            let want = if i == 1 { a.xform.translation + DVec3::X } else { a.xform.translation };
            assert!(b.xform.translation.distance(want) < 1e-9, "instance {i}: {:?}", b.xform.translation);
        }
        // A second edit on the edited scene stacks onto the first.
        let mut q = PendingEdits::default();
        q.add(&line_edits(&moved, &[1], DAffine3::from_translation(DVec3::X)));
        let again = String::from_utf8(write_document(&q.apply(&moved)[&0])).unwrap();
        let (doc, _) = parse_document(again.as_bytes());
        let twice = flatten_scene(&l, Arc::new(doc), None);
        assert!(twice.instances[1].xform.translation.distance(s.instances[1].xform.translation + 2.0 * DVec3::X) < 1e-9);
        assert!(again.contains("0 !KINEBRICK NOSNAP\r\n1 16 0 0 0"), "{again:?}");
    }

    #[test]
    fn ids_and_connection_overrides_are_written_and_replaced() {
        let (_d, l) = lib();
        let s = scene(&l, MPD);
        let mut p = PendingEdits::default();
        p.ids.insert((0, 0, 2), "p1".into());
        p.ids.insert((0, 1, 3), "p2".into());
        p.nosnap.insert((0, 1, 3));
        p.connections = Some(vec!["JOINT a=p1 b=p2 kind=turn".into(), "GROUND p1".into()]);
        let out = written(&s, &p);
        assert!(out.contains("0 !KINEBRICK ID p1\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n"), "{out}");
        assert!(out.contains("0 !KINEBRICK NOSNAP\r\n0 !KINEBRICK ID p2\r\n1 4 30 0 0"), "{out}");
        // At the end of the main file, before its NOFILE.
        assert!(
            out.contains("step.ldr\r\n0 !KINEBRICK JOINT a=p1 b=p2 kind=turn\r\n0 !KINEBRICK GROUND p1\r\n0 NOFILE\r\n0 FILE step.ldr"),
            "{out}"
        );
        // Everything else is unchanged.
        let rest: Vec<&str> = out.lines().filter(|l| !l.starts_with("0 !KINEBRICK")).collect();
        assert_eq!(rest, MPD.lines().collect::<Vec<_>>());
        // A new set replaces the old one; an empty set removes them.
        let (doc, _) = parse_document(out.as_bytes());
        let s2 = flatten_scene(&l, Arc::new(doc), None);
        let q = PendingEdits { connections: Some(vec!["JOINT a=p1 b=p2 kind=none".into()]), ..Default::default() };
        let again = written(&s2, &q);
        assert_eq!(again.matches("!KINEBRICK JOINT").count(), 1);
        assert!(again.contains("kind=none") && !again.contains("GROUND"), "{again}");
        assert!(again.contains("0 !KINEBRICK ID p1"), "ids stay");
        let none = PendingEdits { connections: Some(Vec::new()), ..Default::default() };
        assert!(!written(&s2, &none).contains("JOINT"));
    }

    #[test]
    fn nosnap_marks_the_next_line_and_round_trips() {
        let (_d, l) = lib();
        let s = scene(&l, MPD);
        let mut p = PendingEdits::default();
        p.nosnap.insert((0, 0, 3));
        let out = written(&s, &p);
        assert!(out.contains("0 !KINEBRICK NOSNAP\r\n1 16   100 0 0"), "{out}");
        let (doc, _) = parse_document(out.as_bytes());
        assert_eq!(nosnap_lines(&[Arc::new(doc)]), BTreeSet::from([(0, 0, 4)]));
    }
}
