//! Helpers (plan `build-helpers.md` §3.1): parts a tool generates from an intent, kept in the file
//! as plain LDraw between markers so other tools still see them.
//!
//! ```text
//! 0 !KINEBRICK FLEX BEGIN id=f3
//! 0 !KINEBRICK FLEX wrap=p12 side=in            (intent: the helper's own words)
//! 0 !KINEBRICK GENERATED BEGIN hash=9c1e…       (do not edit)
//! 1 0 … 3711.dat
//! 0 !KINEBRICK GENERATED END
//! 0 !KINEBRICK FLEX END
//! ```
//!
//! - A **block** is the generated part lines between `GENERATED BEGIN` and `GENERATED END`, with
//!   the helper wrapped round it (a bare generated block, with no wrapper, is a block too).
//! - The `hash` is over the generated lines. A block whose lines still match it is **intact**: its
//!   parts select as one and edits in this app keep it stamped. A block edited elsewhere is not
//!   intact; its parts are plain parts until the helper regenerates them.
//! - Edits move whole intact blocks; [`crate::Editor`] restamps them in the same undo entry.
//! - Anchors are parts named by `!KINEBRICK ID` lines in the helper's file. When an anchor moves,
//!   [`follow_anchors`] regenerates its helpers.
//! - Bent parts come as embedded MPD members (`0 FILE kb-…`), referenced from the block and
//!   rewritten with it.

use crate::doc::{At, ChangeSet, EditDoc, EditError, LineId};
use crate::history::Tx;
use crate::lines::transform;
use glam::DAffine3;
use kb_ldraw::{Line, Meta, format_line};
use smol_str::SmolStr;
use std::collections::{BTreeSet, HashSet};

/// A part or helper id (`p12`, `f1`), for crates that don't use `smol_str` themselves.
pub type IdStr = SmolStr;

/// The marker word of the generated block.
pub const GENERATED: &str = "GENERATED";
/// Embedded files a helper writes start with this (`kb-f3-0.dat`).
pub const FILE_PREFIX: &str = "kb-";

/// One helper's lines in a file.
#[derive(Debug, Clone, PartialEq)]
pub struct Block {
    /// (document, file).
    pub file: (u32, u32),
    /// Every line of the helper, `start..end`: its wrapper, or the generated block alone.
    pub span: (u32, u32),
    /// The `GENERATED BEGIN` and `GENERATED END` lines.
    pub begin: u32,
    pub end: u32,
    /// The wrapper's word (`FLEX`); empty for a bare block.
    pub word: SmolStr,
    pub id: Option<SmolStr>,
    pub hash: Option<u64>,
}

impl Block {
    /// The block's part lines (type 1, between its markers).
    pub fn part_lines(&self, doc: &EditDoc) -> Vec<At> {
        let (d, f) = self.file;
        (self.begin + 1..self.end)
            .map(|l| (d, f, l))
            .filter(|&at| doc.entry(at).is_some_and(|e| matches!(e.line, Line::Ref { .. })))
            .collect()
    }

    /// The generated lines still match the stamp.
    pub fn intact(&self, doc: &EditDoc) -> bool {
        self.hash.is_some_and(|h| h == content_hash(doc, self))
    }

    /// The wrapper's intent lines (outside the generated block), each without `!KINEBRICK <WORD> `.
    pub fn intent(&self, doc: &EditDoc) -> Vec<String> {
        let (d, f) = self.file;
        (self.span.0 + 1..self.span.1.saturating_sub(1))
            .filter(|&l| l < self.begin || l > self.end)
            .filter_map(|l| match &doc.entry((d, f, l))?.line {
                Line::Meta(Meta::Kinebrick(t)) => {
                    let (w, rest) = t.split_once(char::is_whitespace).unwrap_or((t, ""));
                    w.eq_ignore_ascii_case(&self.word).then(|| rest.trim().to_string())
                }
                _ => None,
            })
            .collect()
    }

    /// The `kb-` MPD members the block's parts reference, and those they reference in turn (our
    /// own donors a cable's member is made of), each after the members that use it.
    pub fn subfiles(&self, doc: &EditDoc) -> Vec<SmolStr> {
        let mut names: Vec<SmolStr> = self
            .part_lines(doc)
            .into_iter()
            .filter_map(|at| match &doc.entry(at)?.line {
                Line::Ref { file, .. } if file.as_str().starts_with(FILE_PREFIX) => Some(SmolStr::new(file.as_str())),
                _ => None,
            })
            .collect();
        names.sort();
        names.dedup();
        let d = self.file.0;
        let mut k = 0;
        while k < names.len() {
            let inner: Vec<SmolStr> = doc
                .file_named(d, &names[k])
                .and_then(|f| doc.docs()[d as usize].files.get(f as usize))
                .map(|f| {
                    f.lines
                        .iter()
                        .filter_map(|e| match &e.line {
                            Line::Ref { file, .. } if file.as_str().starts_with(FILE_PREFIX) => Some(SmolStr::new(file.as_str())),
                            _ => None,
                        })
                        .collect()
                })
                .unwrap_or_default();
            for n in inner {
                if !names.iter().any(|m| m.eq_ignore_ascii_case(&n)) {
                    names.push(n);
                }
            }
            k += 1;
        }
        names
    }
}

/// `(word, rest)` of a `!KINEBRICK` line.
fn words(line: &Line) -> Option<(&str, &str)> {
    let Line::Meta(Meta::Kinebrick(t)) = line else { return None };
    let t = t.trim();
    Some(t.split_once(char::is_whitespace).map_or((t, ""), |(w, r)| (w, r.trim())))
}

/// `key=value` of a marker's arguments.
fn arg<'a>(rest: &'a str, key: &str) -> Option<&'a str> {
    rest.split_whitespace().filter_map(|t| t.split_once('=')).find(|(k, _)| k.eq_ignore_ascii_case(key)).map(|(_, v)| v)
}

/// `Some(rest after BEGIN)` for `<word> BEGIN …`, the same for `END`.
fn marker<'a>(rest: &'a str, what: &str) -> Option<&'a str> {
    let (w, r) = rest.split_once(char::is_whitespace).unwrap_or((rest, ""));
    w.eq_ignore_ascii_case(what).then_some(r)
}

/// Every helper block in file (`d`, `f`), in file order. Unclosed markers are ignored.
pub fn blocks(doc: &EditDoc, d: u32, f: u32) -> Vec<Block> {
    let Some(n) = doc.file_len(d, f) else { return Vec::new() };
    let mut out = Vec::new();
    // The open wrapper: (word, line, id), and its generated block once closed.
    let mut wrap: Option<(SmolStr, u32, Option<SmolStr>)> = None;
    let mut inner: Option<Block> = None;
    // The open generated block: (line, hash).
    let mut gen_open: Option<(u32, Option<u64>, Option<SmolStr>)> = None;
    for l in 0..n {
        let Some((w, rest)) = doc.entry((d, f, l)).and_then(|e| words(&e.line)) else { continue };
        if w.eq_ignore_ascii_case(GENERATED) {
            if let Some(a) = marker(rest, "BEGIN") {
                let hash = arg(a, "hash").and_then(|h| u64::from_str_radix(h, 16).ok());
                gen_open = Some((l, hash, arg(a, "id").map(SmolStr::new)));
            } else if marker(rest, "END").is_some()
                && let Some((begin, hash, id)) = gen_open.take()
            {
                let b = Block { file: (d, f), span: (begin, l + 1), begin, end: l, word: SmolStr::default(), id, hash };
                match &wrap {
                    Some(_) => inner = Some(b),
                    None => out.push(b),
                }
            }
        } else if gen_open.is_none() {
            if let Some(a) = marker(rest, "BEGIN") {
                wrap = Some((SmolStr::new(w.to_ascii_uppercase()), l, arg(a, "id").map(SmolStr::new)));
                inner = None;
            } else if marker(rest, "END").is_some() && wrap.as_ref().is_some_and(|(ww, _, _)| ww.eq_ignore_ascii_case(w)) {
                let (word, start, id) = wrap.take().expect("open wrapper");
                if let Some(b) = inner.take() {
                    out.push(Block { span: (start, l + 1), word, id: id.or(b.id), ..b });
                }
            }
        }
    }
    out
}

/// Helper markers in file (`d`, `f`) that [`blocks`] ignores, as (line, marker text): a `BEGIN`
/// never closed or an `END` with no `BEGIN`. Another program
/// that dropped or reordered lines leaves these.
pub fn stray_markers(doc: &EditDoc, d: u32, f: u32) -> Vec<(u32, String)> {
    let Some(n) = doc.file_len(d, f) else { return Vec::new() };
    let mut out = Vec::new();
    let mut wrap: Option<(u32, SmolStr)> = None;
    let mut gen_open: Option<u32> = None;
    let text = |l: u32, w: &str, what: &str| (l, format!("{} {what}", w.to_ascii_uppercase()));
    for l in 0..n {
        let Some((w, rest)) = doc.entry((d, f, l)).and_then(|e| words(&e.line)) else { continue };
        let (begin, end) = (marker(rest, "BEGIN").is_some(), marker(rest, "END").is_some());
        if w.eq_ignore_ascii_case(GENERATED) {
            if begin {
                if let Some(o) = gen_open.replace(l) {
                    out.push(text(o, w, "BEGIN"));
                }
            } else if end && gen_open.take().is_none() {
                out.push(text(l, w, "END"));
            }
        } else if gen_open.is_none() && (begin || end) {
            if begin {
                if let Some((o, ow)) = wrap.replace((l, SmolStr::new(w))) {
                    out.push(text(o, &ow, "BEGIN"));
                }
            } else {
                match wrap.take() {
                    Some((_, ow)) if ow.eq_ignore_ascii_case(w) => {}
                    other => {
                        wrap = other;
                        out.push(text(l, w, "END"));
                    }
                }
            }
        }
    }
    out.extend(gen_open.map(|o| text(o, GENERATED, "BEGIN")));
    out.extend(wrap.map(|(o, w)| text(o, &w, "BEGIN")));
    out.sort();
    out
}

/// The block whose generated lines hold `at`.
pub fn block_at(doc: &EditDoc, at: At) -> Option<Block> {
    blocks(doc, at.0, at.1).into_iter().find(|b| b.begin < at.2 && at.2 < b.end)
}

/// FNV-1a over the generated lines, each formatted canonically (so a line's spacing doesn't
/// count, only what it says).
pub fn content_hash(doc: &EditDoc, b: &Block) -> u64 {
    let (d, f) = b.file;
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for l in b.begin + 1..b.end {
        let Some(e) = doc.entry((d, f, l)) else { continue };
        if matches!(e.line, Line::Empty) {
            continue;
        }
        for byte in format_line(&e.line).bytes().chain(*b"\n") {
            h ^= u64::from(byte);
            h = h.wrapping_mul(0x0100_0000_01b3);
        }
    }
    h
}

fn begin_line(b: &Block, hash: u64) -> String {
    match (&b.id, b.word.is_empty()) {
        (Some(id), true) => format!("0 !KINEBRICK {GENERATED} BEGIN id={id} hash={hash:016x}"),
        _ => format!("0 !KINEBRICK {GENERATED} BEGIN hash={hash:016x}"),
    }
}

/// Rewrites the block's `BEGIN` line with the hash of its lines as they are now.
pub fn stamp(tx: &mut Tx, b: &Block) -> Result<(), EditError> {
    let hash = content_hash(tx.doc(), b);
    if b.hash == Some(hash) {
        return Ok(());
    }
    tx.replace((b.file.0, b.file.1, b.begin), begin_line(b, hash))
}

/// The `BEGIN` lines of every intact block in document `d`.
pub fn intact_blocks(doc: &EditDoc, d: u32) -> HashSet<LineId> {
    let files = doc.docs().get(d as usize).map_or(0, |x| x.files.len() as u32);
    (0..files)
        .flat_map(|f| blocks(doc, d, f))
        .filter(|b| b.intact(doc))
        .filter_map(|b| doc.line_id((b.file.0, b.file.1, b.begin)))
        .collect()
}

/// Restamps the blocks of document `d` that were intact before an edit (`before`) and no longer
/// match: this app moved or recoloured their parts, which keeps them the helper's.
pub fn restamp(tx: &mut Tx, d: u32, before: &HashSet<LineId>) -> Result<(), EditError> {
    let files = tx.doc().docs().get(d as usize).map_or(0, |x| x.files.len() as u32);
    for f in 0..files {
        for b in blocks(tx.doc(), d, f) {
            let was = tx.doc().line_id((d, f, b.begin)).is_some_and(|id| before.contains(&id));
            if was && !b.intact(tx.doc()) {
                stamp(tx, &b)?;
            }
        }
    }
    Ok(())
}

/// Expands lines inside intact blocks to every part line of their block (a click on one link
/// selects the chain).
pub fn group_lines(doc: &EditDoc, lines: &BTreeSet<At>) -> BTreeSet<At> {
    let mut out = lines.clone();
    let files: BTreeSet<(u32, u32)> = lines.iter().map(|&(d, f, _)| (d, f)).collect();
    for (d, f) in files {
        for b in blocks(doc, d, f) {
            if b.intact(doc) && lines.iter().any(|&(dd, ff, l)| (dd, ff) == (d, f) && b.begin < l && l < b.end) {
                out.extend(b.part_lines(doc));
            }
        }
    }
    out
}

/// The helper words of flexible parts: a hose, tube, cable or flexible axle, a rubber band, a
/// chain or tread, a string. They are shaped by what they are on, so never moved as a whole.
pub const FLEXIBLE: [&str; 4] = [crate::curve::WORD, crate::band::WORD, crate::chain::WORD, crate::string::WORD];

/// `lines` without the part lines of flexible parts' helpers ([`FLEXIBLE`]).
pub fn without_flexible(doc: &EditDoc, lines: &BTreeSet<At>) -> BTreeSet<At> {
    let files: BTreeSet<(u32, u32)> = lines.iter().map(|&(d, f, _)| (d, f)).collect();
    let mut out = lines.clone();
    for (d, f) in files {
        for b in blocks(doc, d, f) {
            if FLEXIBLE.iter().any(|w| b.word.eq_ignore_ascii_case(w)) {
                out.retain(|&(dd, ff, l)| !((dd, ff) == (d, f) && b.begin < l && l < b.end));
            }
        }
    }
    out
}

/// Turns a helper's parts into plain parts: its markers and intent lines go, the parts (and the
/// `ID`/`NOSNAP` lines above them) stay. Its embedded files stay too, as ordinary parts.
pub fn detach(tx: &mut Tx, b: &Block) -> Result<(), EditError> {
    let (d, f) = b.file;
    for l in (b.span.0..b.span.1).rev() {
        let gone = tx
            .doc()
            .entry((d, f, l))
            .and_then(|e| words(&e.line))
            .is_some_and(|(w, _)| !w.eq_ignore_ascii_case("ID") && !w.eq_ignore_ascii_case("NOSNAP"));
        if gone {
            tx.remove((d, f, l), 1)?;
        }
    }
    Ok(())
}

/// Removes a helper: all its lines and the embedded files only it used.
pub fn remove(tx: &mut Tx, b: &Block) -> Result<(), EditError> {
    let files = b.subfiles(tx.doc());
    let (d, f) = b.file;
    tx.remove((d, f, b.span.0), b.span.1 - b.span.0)?;
    remove_unused_files(tx, d, &files)
}

/// Removes the named `kb-` members of document `d` that no line references any more.
pub fn remove_unused_files(tx: &mut Tx, d: u32, names: &[SmolStr]) -> Result<(), EditError> {
    for name in names {
        let used = tx.doc().docs()[d as usize]
            .files
            .iter()
            .flat_map(|file| &file.lines)
            .any(|e| matches!(&e.line, Line::Ref { file, .. } if file.as_str().eq_ignore_ascii_case(name)));
        if !used && let Some(k) = tx.doc().file_named(d, name) {
            tx.remove_file(d, k)?;
        }
    }
    Ok(())
}

/// What a helper generates.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Generated {
    /// Part lines (type 1), in the helper's file frame.
    pub lines: Vec<String>,
    /// Embedded members: (name starting with [`FILE_PREFIX`], its lines after `0 FILE`).
    pub files: Vec<(String, Vec<String>)>,
}

/// A helper kind's intent, read from its lines. Each kind (chain, band, hose, spring) implements
/// it; the editor only writes, finds and regenerates.
pub trait Helper {
    /// The wrapper's word (`FLEX`).
    fn word(&self) -> &str;
    /// The intent lines, each without `!KINEBRICK <WORD> `.
    fn intent(&self) -> Vec<String>;
    /// Part ids (`!KINEBRICK ID`) whose poses the parts depend on.
    fn anchors(&self) -> Vec<SmolStr>;
    /// The parts, given each anchor's transform (in [`Helper::anchors`] order, in the helper's
    /// file frame).
    fn generate(&self, anchors: &[DAffine3]) -> Result<Generated, String>;
    /// The helper with its generated parts kept where an edit moved them (`parts`: their
    /// transforms, in its lines' order), its anchors at `anchors`; `None` when its parts follow
    /// its anchors alone (the edit's move is laid out again from them).
    fn moved_to(&self, _parts: &[DAffine3], _anchors: &[DAffine3]) -> Option<Box<dyn Helper>> {
        None
    }
}

/// Reads a kind's intent lines (with whatever data it needs, such as the flex families).
pub type ParseFn = std::sync::Arc<dyn Fn(&[String]) -> Option<Box<dyn Helper>> + Send + Sync>;

/// The helper kinds the app knows, by wrapper word.
#[derive(Default, Clone)]
pub struct Kinds(Vec<(&'static str, ParseFn)>);

impl std::fmt::Debug for Kinds {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_list().entries(self.0.iter().map(|(w, _)| w)).finish()
    }
}

impl Kinds {
    pub fn with(mut self, word: &'static str, parse: impl Fn(&[String]) -> Option<Box<dyn Helper>> + Send + Sync + 'static) -> Self {
        self.0.push((word, std::sync::Arc::new(parse)));
        self
    }

    /// The helper a block holds, when its kind is known and its intent reads.
    pub fn helper(&self, doc: &EditDoc, b: &Block) -> Option<Box<dyn Helper>> {
        let parse = &self.0.iter().find(|(w, _)| w.eq_ignore_ascii_case(&b.word))?.1;
        parse(&b.intent(doc))
    }
}

/// The line placing part `id` in file (`d`, `f`): the part line after its `!KINEBRICK ID` line.
pub fn find_id(doc: &EditDoc, d: u32, f: u32, id: &str) -> Option<At> {
    // `s3.0`: helper `s3`'s first generated part (a tube's end on a fitted cylinder's body).
    if let Some((helper, k)) = piece_id(id) {
        let b = blocks(doc, d, f).into_iter().find(|b| b.id.as_deref() == Some(helper))?;
        return b.part_lines(doc).get(k).copied();
    }
    let n = doc.file_len(d, f)?;
    let mut pending = false;
    for l in 0..n {
        match &doc.entry((d, f, l))?.line {
            Line::Ref { .. } if pending => return Some((d, f, l)),
            Line::Ref { .. } => {}
            line => {
                if let Some((w, rest)) = words(line)
                    && w.eq_ignore_ascii_case("ID")
                {
                    pending = rest.split_whitespace().next() == Some(id);
                }
            }
        }
    }
    None
}

/// A generated piece's id, `<helper id>.<n>` (its `n`th part line), split; `None` for a plain id.
pub fn piece_id(id: &str) -> Option<(&str, usize)> {
    let (helper, k) = id.rsplit_once('.')?;
    Some((helper, k.parse().ok()?)).filter(|(h, _)| !h.is_empty())
}

/// Part `at`'s id, giving it one (`!KINEBRICK ID pN`, the first N free in the document) when it has
/// none. Returns the id and where the part line is now.
pub fn ensure_id(tx: &mut Tx, at: At) -> Result<(SmolStr, At), EditError> {
    let (d, f, l) = at;
    if !matches!(tx.doc().entry(at).map(|e| &e.line), Some(Line::Ref { .. })) {
        return Err(EditError::NotRef(l));
    }
    // A part a helper generated (a cable's member) goes by its piece id, `c1.0`: an id line in
    // the generated block would be lost when it is made again.
    if let Some(b) = block_at(tx.doc(), at)
        && let Some(id) = b.id.as_deref()
        && let Some(k) = b.part_lines(tx.doc()).iter().position(|&p| p == at)
    {
        return Ok((SmolStr::new(format!("{id}.{k}")), at));
    }
    let mut k = l;
    while k > 0 {
        match tx.doc().entry((d, f, k - 1)).and_then(|e| words(&e.line)) {
            Some((w, rest)) if w.eq_ignore_ascii_case("ID") => {
                if let Some(id) = rest.split_whitespace().next() {
                    return Ok((SmolStr::new(id), at));
                }
            }
            Some((w, _)) if w.eq_ignore_ascii_case("NOSNAP") => {}
            _ => break,
        }
        k -= 1;
    }
    let taken: HashSet<String> = tx.doc().docs()[d as usize]
        .files
        .iter()
        .flat_map(|file| &file.lines)
        .filter_map(|e| {
            words(&e.line).filter(|(w, _)| w.eq_ignore_ascii_case("ID")).and_then(|(_, r)| r.split_whitespace().next().map(str::to_string))
        })
        .collect();
    let id = (1..).map(|n| format!("p{n}")).find(|s| !taken.contains(s)).expect("a free id");
    tx.insert((d, f, l), [format!("0 !KINEBRICK ID {id}")])?;
    Ok((SmolStr::new(id), (d, f, l + 1)))
}

/// Submodels nested deeper than this are not searched for an id.
const MAX_NESTING: u32 = 16;

/// The lines leading from file (`d`, `f`) to part `id`: its own line when it is in that file,
/// else the placements of the submodels it is in (outermost first) and its line in its own file.
/// A helper can so reach a part inside a submodel it places (a tube from a valve on a panel to a
/// cylinder on an arm, each a submodel). A submodel placed more than once: its first placement,
/// as the simulation takes an id's first copy.
pub fn find_path(doc: &EditDoc, d: u32, f: u32, id: &str) -> Option<Vec<At>> {
    fn go(doc: &EditDoc, d: u32, f: u32, id: &str, depth: u32) -> Option<Vec<At>> {
        if let Some(at) = find_id(doc, d, f, id) {
            return Some(vec![at]);
        }
        if depth >= MAX_NESTING {
            return None;
        }
        let n = doc.file_len(d, f)?;
        (0..n).find_map(|l| {
            let Line::Ref { file, .. } = &doc.entry((d, f, l))?.line else { return None };
            // Generated members hold no ids.
            if file.as_str().starts_with(FILE_PREFIX) {
                return None;
            }
            let sub = doc.file_named(d, file.as_str()).filter(|&s| s != f)?;
            let mut path = go(doc, d, sub, id, depth + 1)?;
            path.insert(0, (d, f, l));
            Some(path)
        })
    }
    go(doc, d, f, id, 0)
}

/// Part `id`'s transform in file (`d`, `f`)'s frame, through the submodels it is in
/// ([`find_path`]).
pub fn id_pose(doc: &EditDoc, d: u32, f: u32, id: &str) -> Result<DAffine3, EditError> {
    let path = find_path(doc, d, f, id).ok_or_else(|| EditError::Helper(format!("no part has id {id}")))?;
    path.iter().try_fold(DAffine3::IDENTITY, |x, &at| Ok(x * transform(doc, at)?))
}

/// Each of `h`'s anchors' transform (in [`Helper::anchors`] order, in file (`d`, `f`)'s frame);
/// an anchor may be in a submodel the file places.
pub fn anchor_poses(doc: &EditDoc, d: u32, f: u32, h: &dyn Helper) -> Result<Vec<DAffine3>, EditError> {
    h.anchors().iter().map(|id| id_pose(doc, d, f, id)).collect()
}

/// Writes the embedded members, replacing members of the same name.
fn write_files(tx: &mut Tx, d: u32, files: &[(String, Vec<String>)]) -> Result<(), EditError> {
    for (name, lines) in files {
        if !name.starts_with(FILE_PREFIX) {
            return Err(EditError::Helper(format!("generated file {name} must start with {FILE_PREFIX}")));
        }
        if let Some(k) = tx.doc().file_named(d, name) {
            tx.remove_file(d, k)?;
        }
        let n = tx.doc().docs()[d as usize].files.len() as u32;
        tx.insert_file(d, n, name, lines)?;
    }
    Ok(())
}

/// Inserts helper `h` with id `id` before line `l` of file (`d`, `f`), generating its parts.
/// Returns its block.
pub fn insert(tx: &mut Tx, (d, f): (u32, u32), l: u32, id: &str, h: &dyn Helper) -> Result<Block, EditError> {
    let g = h.generate(&anchor_poses(tx.doc(), d, f, h)?).map_err(EditError::Helper)?;
    let word = h.word().to_ascii_uppercase();
    let mut lines = vec![format!("0 !KINEBRICK {word} BEGIN id={id}")];
    lines.extend(h.intent().iter().map(|t| format!("0 !KINEBRICK {word} {t}")));
    let begin = l + lines.len() as u32;
    lines.push(format!("0 !KINEBRICK {GENERATED} BEGIN"));
    lines.extend(g.lines.iter().cloned());
    let end = l + lines.len() as u32;
    lines.push(format!("0 !KINEBRICK {GENERATED} END"));
    lines.push(format!("0 !KINEBRICK {word} END"));
    let span = (l, l + lines.len() as u32);
    tx.insert((d, f, l), lines)?;
    let b = Block { file: (d, f), span, begin, end, word: word.into(), id: Some(id.into()), hash: None };
    stamp(tx, &b)?;
    write_files(tx, d, &g.files)?;
    Ok(Block { hash: Some(content_hash(tx.doc(), &b)), ..b })
}

/// Rewrites helper `b` from a changed intent `h` (same id, same place). Returns the new block.
pub fn replace(tx: &mut Tx, b: &Block, h: &dyn Helper) -> Result<Block, EditError> {
    let id = b.id.clone().unwrap_or_else(|| SmolStr::new("h"));
    let files = b.subfiles(tx.doc());
    let (d, f) = b.file;
    tx.remove((d, f, b.span.0), b.span.1 - b.span.0)?;
    let nb = insert(tx, b.file, b.span.0, &id, h)?;
    remove_unused_files(tx, d, &files)?;
    Ok(nb)
}

/// A helper id not used by another helper in document `d`: `prefix` and the first free number.
pub fn free_id(doc: &EditDoc, d: u32, prefix: &str) -> SmolStr {
    let files = doc.docs().get(d as usize).map_or(0, |x| x.files.len() as u32);
    let taken: HashSet<SmolStr> = (0..files).flat_map(|f| blocks(doc, d, f)).filter_map(|b| b.id).collect();
    (1..).map(|n| SmolStr::new(format!("{prefix}{n}"))).find(|s| !taken.contains(s)).expect("a free id")
}

/// The block with helper id `id` in document `d`.
pub fn find_block(doc: &EditDoc, d: u32, id: &str) -> Option<Block> {
    let files = doc.docs().get(d as usize).map_or(0, |x| x.files.len() as u32);
    (0..files).flat_map(|f| blocks(doc, d, f)).find(|b| b.id.as_deref() == Some(id))
}

/// Generates block `b`'s parts again from `h` (its anchors as they are now) and restamps it.
pub fn regenerate(tx: &mut Tx, b: &Block, h: &dyn Helper) -> Result<(), EditError> {
    let (d, f) = b.file;
    let g = h.generate(&anchor_poses(tx.doc(), d, f, h)?).map_err(EditError::Helper)?;
    let old_files = b.subfiles(tx.doc());
    if b.end > b.begin + 1 {
        tx.remove((d, f, b.begin + 1), b.end - b.begin - 1)?;
    }
    tx.insert((d, f, b.begin + 1), g.lines.iter().cloned())?;
    let nb = Block {
        end: b.begin + 1 + g.lines.len() as u32,
        span: (b.span.0, b.span.1 + g.lines.len() as u32 + b.begin + 1 - b.end),
        ..b.clone()
    };
    stamp(tx, &nb)?;
    write_files(tx, d, &g.files)?;
    let gone: Vec<SmolStr> = old_files.into_iter().filter(|n| !g.files.iter().any(|(m, _)| m.eq_ignore_ascii_case(n))).collect();
    remove_unused_files(tx, d, &gone)
}

/// Regenerates every helper of kind `word` (all documents and files) that was intact when the
/// transaction began and that `pick` takes. Returns how many.
pub fn regenerate_where(tx: &mut Tx, kinds: &Kinds, word: &str, pick: impl Fn(&EditDoc, &Block) -> bool) -> Result<usize, EditError> {
    let mut done = 0;
    for d in 0..tx.doc().docs().len() as u32 {
        for f in 0..tx.doc().docs()[d as usize].files.len() as u32 {
            // Regenerating shifts later blocks: go from the bottom up.
            for b in blocks(tx.doc(), d, f).into_iter().rev() {
                if !b.word.eq_ignore_ascii_case(word) || !tx.was_intact(&b) || !pick(tx.doc(), &b) {
                    continue;
                }
                let Some(h) = kinds.helper(tx.doc(), &b) else { continue };
                regenerate(tx, &b, h.as_ref())?;
                done += 1;
            }
        }
    }
    Ok(done)
}

/// Regenerates the helpers of document `d` that were intact when the transaction began and
/// whose anchors moved in `changes`. Returns how many were regenerated. Helpers of unknown kinds
/// stay as they are.
pub fn follow_anchors(tx: &mut Tx, kinds: &Kinds, d: u32, changes: &ChangeSet) -> Result<usize, EditError> {
    if changes.moved.is_empty() {
        return Ok(0);
    }
    let files = tx.doc().docs().get(d as usize).map_or(0, |x| x.files.len() as u32);
    let mut done = 0;
    for f in 0..files {
        // Regenerating shifts later blocks: go from the bottom up.
        for b in blocks(tx.doc(), d, f).into_iter().rev() {
            // Intact when the edit began: the edit may have moved its parts with its anchors
            // (a whole pose kept from Simulate), and the helper lays them out again.
            if !tx.was_intact(&b) {
                continue;
            }
            let Some(h) = kinds.helper(tx.doc(), &b) else { continue };
            let moved = h
                .anchors()
                .iter()
                // Through a submodel: its placement moving moves the anchor too.
                .any(|id| {
                    find_path(tx.doc(), d, f, id)
                        .is_some_and(|path| path.iter().filter_map(|&at| tx.doc().line_id(at)).any(|lid| changes.moved.contains(&lid)))
                });
            if moved {
                regenerate(tx, &b, h.as_ref())?;
                done += 1;
                continue;
            }
            // Its own parts moved, its anchors not: it takes the new place if it can (a shock slid
            // along its pins).
            let parts = b.part_lines(tx.doc());
            let ids: Vec<_> = parts.iter().filter_map(|&at| tx.doc().line_id(at)).collect();
            if ids.iter().any(|lid| changes.moved.contains(lid)) {
                let poses: Vec<DAffine3> = parts.iter().map(|&at| crate::lines::transform(tx.doc(), at)).collect::<Result<_, _>>()?;
                if let Some(nh) = h.moved_to(&poses, &anchor_poses(tx.doc(), d, f, h.as_ref())?) {
                    replace(tx, &b, nh.as_ref())?;
                    done += 1;
                }
            }
        }
    }
    Ok(done)
}
