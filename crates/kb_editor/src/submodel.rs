//! Making and releasing submodels: selected lines become a new MPD member placed where they were,
//! and a placed submodel goes back to loose lines. Every part stays where it is, so what the
//! geometry connects stays connected, and `!KINEBRICK ID` lines travel with their parts, so what
//! the overrides name does too.
//!
//! Releasing one copy of a repeated submodel leaves the file for the other copies. Its parts get
//! new ids (`p1-2`) then, as an id names one line: the overrides between them are repeated for the
//! new ids, and one to a part outside (it goes to the nearest copy) follows when that was this copy.
//! [`ops::make_unique`] treats its new file the same way.
//!
//! Helpers go whole, with every part they run on: a helper finds its anchors in its own file. Their
//! intent is relative to those parts, so it stays as it is but for a curve's free guides, and their
//! generated lines move with the rest and are stamped again. A copy that leaves a repeated file
//! gets its helpers' ids and embedded members of its own too, as they would overwrite each other.

use crate::curve;
use crate::doc::{At, EditDoc, EditError, LineId};
use crate::helpers;
use crate::history::Tx;
use crate::lines::transform;
use crate::ops::{self, header_line, is_attached, kinebrick_word};
use glam::{DAffine3, DVec3};
use kb_ldraw::{ColorCode, Line, Meta, PartName, format_line, parse_line};
use kb_mesh::edit::restyle;
use kb_mesh::{Placement, Scene};
use std::collections::{BTreeMap, BTreeSet, HashMap};

/// What [`release`] did.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Released {
    /// The new part lines.
    pub lines: Vec<LineId>,
    /// Lines still placing a submodel that was released: the copies that stay.
    pub kept: usize,
}

/// The file name a typed name stands for (`arm` gives `arm.ldr`). `None` when it can't be one.
pub fn file_name(text: &str) -> Option<String> {
    let name = text.trim();
    if name.is_empty() || name.contains(['/', '\\', '"', '\r', '\n']) {
        return None;
    }
    let lower = name.to_ascii_lowercase();
    Some(if lower.ends_with(".ldr") || lower.ends_with(".mpd") { name.to_string() } else { format!("{name}.ldr") })
}

/// The first of `submodel-1.ldr`, `submodel-2.ldr`, … free in document `d`; `taken` also rules out
/// names used elsewhere (a local file beside the model, which a member of that name would hide).
pub fn free_name(doc: &EditDoc, d: u32, taken: &dyn Fn(&str) -> bool) -> String {
    (1..).map(|k| format!("submodel-{k}.ldr")).find(|n| doc.file_named(d, n).is_none() && !taken(n)).expect("some name is free")
}

/// The first line of a part: the metas attached above it.
fn attached_start(doc: &EditDoc, (d, f, l): At) -> u32 {
    let mut first = l;
    while first > 0 && doc.entry((d, f, first - 1)).is_some_and(|e| is_attached(&e.line)) {
        first -= 1;
    }
    first
}

/// The words of a `!KINEBRICK` line where an id can stand (`a=p1,p2 b=p3:2`).
fn is_gap(c: char) -> bool {
    c.is_whitespace() || matches!(c, '=' | ',' | ':' | '"')
}

fn id_words(t: &str) -> impl Iterator<Item = &str> {
    t.split(is_gap).filter(|w| !w.is_empty())
}

/// `!KINEBRICK` text `t` with the ids in `map` renamed, the rest as written.
fn respell(t: &str, map: &BTreeMap<String, String>) -> String {
    let mut out = String::with_capacity(t.len());
    for piece in t.split_inclusive(is_gap) {
        let word = piece.strip_suffix(is_gap).unwrap_or(piece);
        out.push_str(map.get(word).map_or(word, String::as_str));
        out.push_str(&piece[word.len()..]);
    }
    out
}

/// A part line at `xform`, in the number style of `original` when that keeps its place.
fn ref_text(original: &str, color: ColorCode, xform: DAffine3, file: &PartName, same_colour: bool) -> String {
    let close = |x: &DAffine3| (x.translation - xform.translation).abs().max_element() < 1e-6 && x.matrix3.abs_diff_eq(xform.matrix3, 1e-6);
    let kept = restyle(original, &xform)
        .filter(|t| same_colour && matches!(parse_line(t, 0, &mut Vec::new()), Line::Ref { xform, .. } if close(&xform)));
    kept.unwrap_or_else(|| format_line(&Line::Ref { color, xform, file: file.clone() }))
}

/// Why `lines` can't become a submodel. `None` when they can.
pub fn check_make(doc: &EditDoc, lines: &BTreeSet<At>) -> Option<String> {
    let &(d, f, _) = lines.iter().next()?;
    if lines.iter().any(|&(dd, ff, _)| (dd, ff) != (d, f)) {
        return Some("The selection is in more than one submodel.".to_string());
    }
    if d as usize >= doc.docs().len() {
        return Some("A model from the parts library can't be changed.".to_string());
    }
    None
}

/// The lines helper `b` runs on: the parts its intent names, of `ids` (a file's).
fn anchors(doc: &EditDoc, b: &helpers::Block, ids: &HashMap<String, At>) -> Vec<At> {
    b.intent(doc).iter().flat_map(|t| id_words(t).filter_map(|w| ids.get(w).copied()).collect::<Vec<_>>()).collect()
}

/// A helper among `lines` goes whole: a helper of the app (with its wrapper, or intact), when one
/// of its parts or anchors is in them.
fn goes(doc: &EditDoc, b: &helpers::Block, lines: &BTreeSet<At>, ids: &HashMap<String, At>) -> bool {
    let parts = (!b.word.is_empty() || b.intact(doc)) && b.part_lines(doc).iter().any(|at| lines.contains(at));
    parts || (!b.word.is_empty() && anchors(doc, b, ids).iter().any(|at| lines.contains(at)))
}

/// Every `ID` of file (`d`, `f`): id → its part line.
fn file_ids(doc: &EditDoc, d: u32, f: u32) -> HashMap<String, At> {
    let mut out = HashMap::new();
    let mut pending = None;
    for l in 0..doc.file_len(d, f).unwrap_or(0) {
        let Some(e) = doc.entry((d, f, l)) else { break };
        match kinebrick_word(&e.line) {
            Some((w, Some(id))) if w.eq_ignore_ascii_case("ID") => pending = Some(id.to_string()),
            _ if matches!(e.line, Line::Ref { .. }) => {
                if let Some(id) = pending.take() {
                    out.insert(id, (d, f, l));
                }
            }
            _ => {}
        }
    }
    out
}

/// `lines` with what must go with them: the whole of each helper they touch, and every part it
/// runs on, which may touch another helper.
pub fn with_helpers(doc: &EditDoc, lines: &BTreeSet<At>) -> BTreeSet<At> {
    let mut out = lines.clone();
    let Some(&(d, f, _)) = lines.iter().next() else { return out };
    let ids = file_ids(doc, d, f);
    let blocks = helpers::blocks(doc, d, f);
    loop {
        let before = out.len();
        for b in &blocks {
            if goes(doc, b, &out, &ids) {
                out.extend(b.part_lines(doc));
                out.extend(anchors(doc, b, &ids));
            }
        }
        if out.len() == before {
            return out;
        }
    }
}

/// The intent lines of curve `b` as they read once `x` moves its file's frame (line → text after
/// `!KINEBRICK`): what isn't on a part is in that frame.
fn moved_intent(doc: &EditDoc, b: &helpers::Block, x: DAffine3) -> BTreeMap<u32, String> {
    let (d, f) = b.file;
    let Some(c) = (b.word.eq_ignore_ascii_case(curve::WORD)).then(|| curve::Curve::parse(&b.intent(doc))).flatten() else {
        return BTreeMap::new();
    };
    let lines: Vec<u32> = (b.span.0 + 1..b.span.1.saturating_sub(1))
        .filter(|&l| l < b.begin || l > b.end)
        .filter(|&l| doc.entry((d, f, l)).is_some_and(|e| matches!(&e.line, Line::Meta(Meta::Kinebrick(_)))))
        .collect();
    let text = c.moved(x).intent();
    if lines.len() != text.len() {
        return BTreeMap::new();
    }
    lines.into_iter().zip(text).map(|(l, t)| (l, format!("{} {t}", b.word))).collect()
}

/// Stamps the blocks of file (`d`, `f`) from line `from` on that were `intact` before they moved.
fn stamp_moved(tx: &mut Tx, (d, f): (u32, u32), from: u32, intact: &[bool]) -> Result<(), EditError> {
    let moved = helpers::blocks(tx.doc(), d, f).into_iter().filter(|b| b.span.0 >= from);
    for (b, _) in moved.zip(intact).filter(|(_, was)| **was).collect::<Vec<_>>() {
        helpers::stamp(tx, &b)?;
    }
    Ok(())
}

/// Moves `lines` (all of one file) with the metas attached above them, and [`with_helpers`], into
/// a new MPD member `name`, and places it where the first of them was, in colour 16: colours stay
/// as they are. Its origin is the middle of the lines' places, in whole LDU, so their numbers stay
/// simple. The document is made MPD content first if it is a plain file. Returns the placing line.
pub fn make(tx: &mut Tx, scene: &Scene, lines: &BTreeSet<At>, name: &str) -> Result<LineId, EditError> {
    if let Some(why) = check_make(tx.doc(), lines) {
        return Err(EditError::Submodel(why));
    }
    let &(d, f, _) = lines.iter().next().ok_or(EditError::Submodel("Select parts first.".to_string()))?;
    let lines = with_helpers(tx.doc(), lines);
    let ids = file_ids(tx.doc(), d, f);
    let blocks: Vec<helpers::Block> = helpers::blocks(tx.doc(), d, f).into_iter().filter(|b| goes(tx.doc(), b, &lines, &ids)).collect();
    let generated = |at: &&At| !blocks.iter().any(|b| b.begin < at.2 && at.2 < b.end);
    // A helper's parts say nothing of where the model's are; a member's line stands at nothing.
    let chosen: Vec<&At> = lines.iter().filter(generated).collect();
    let from = if chosen.is_empty() { lines.iter().collect() } else { chosen };
    let places: Vec<DVec3> = from.iter().map(|&&at| Ok(transform(tx.doc(), at)?.translation)).collect::<Result<_, EditError>>()?;
    let lo = places.iter().fold(DVec3::INFINITY, |a, &b| a.min(b));
    let hi = places.iter().fold(DVec3::NEG_INFINITY, |a, &b| a.max(b));
    let origin = ((lo + hi) * 0.5).round();
    let shift = DAffine3::from_translation(-origin);

    let stem = name.rsplit_once('.').map_or(name, |(s, _)| s);
    let mut body = vec![format!("0 {stem}"), format!("0 Name: {name}")];
    let mut moved: BTreeSet<u32> = BTreeSet::new();
    for &at in &lines {
        moved.extend(attached_start(tx.doc(), at)..=at.2);
    }
    let mut intent = BTreeMap::new();
    for b in &blocks {
        moved.extend(b.span.0..b.span.1);
        intent.extend(moved_intent(tx.doc(), b, shift));
    }
    for &l in &moved {
        match (tx.doc().entry((d, f, l)).map(|e| e.line.clone()), intent.get(&l)) {
            (_, Some(t)) => body.push(format!("0 !KINEBRICK {t}")),
            (Some(Line::Ref { color, xform, file }), _) => {
                body.push(ref_text(tx.doc().text((d, f, l)).unwrap_or_default().trim_end(), color, shift * xform, &file, true));
            }
            _ => body.push(tx.doc().text((d, f, l)).unwrap_or_default().trim().to_string()),
        }
    }
    let intact: Vec<bool> = blocks.iter().map(|b| b.intact(tx.doc())).collect();

    // Turning the document into MPD content puts a `0 FILE` line above the lines.
    let before = tx.doc().file_len(d, f).unwrap_or(0);
    let model = ops::model_name(tx, scene, d);
    tx.make_mpd(d, &model)?;
    let down = tx.doc().file_len(d, f).unwrap_or(0) - before;
    let n = tx.doc().docs()[d as usize].files.len() as u32;
    tx.insert_file(d, n, name, &body)?;
    stamp_moved(tx, (d, n), 0, &intact)?;
    // From the bottom up, so the lines above keep their indices.
    for &l in moved.iter().rev() {
        tx.remove((d, f, l + down), 1)?;
    }
    let top = moved.first().map_or(0, |l| l + down);
    let placing = Line::Ref { color: ColorCode::MAIN, xform: DAffine3::from_translation(origin), file: PartName::new(name) };
    tx.insert((d, f, top), [format_line(&placing)])?;
    tx.doc().line_id((d, f, top)).ok_or(EditError::NoLine(d, f, top))
}

/// Why `placements` can't be released: a library model, a helper's own file, or (from another
/// document) a submodel with members the placing file can't see. `None` when they can.
pub fn check_release(doc: &EditDoc, scene: &Scene, placements: &[u32]) -> Option<String> {
    for &p in placements {
        let pl = scene.placements.get(p as usize)?;
        let (sd, sf) = pl.file;
        if sd as usize >= doc.docs().len() {
            return Some("A model from the parts library can't be released.".to_string());
        }
        if helpers::block_at(doc, pl.origin).is_some() {
            return Some("A helper's own file can't be released.".to_string());
        }
        if sd != pl.origin.0 {
            let inside = doc.docs()[sd as usize].files[sf as usize].lines.iter().find_map(|e| match &e.line {
                Line::Ref { file, .. } => doc.file_named(sd, file.as_str()).map(|_| file.to_string()),
                _ => None,
            });
            if let Some(name) = inside {
                return Some(format!("{name} is inside this submodel's own file, so it can't be released here."));
            }
        }
    }
    None
}

/// Every `ID` in the scene's documents: id → the part line it names.
pub(crate) fn id_lines(scene: &Scene) -> HashMap<String, At> {
    let mut out = HashMap::new();
    for (d, doc) in scene.docs.iter().enumerate() {
        for (f, file) in doc.files.iter().enumerate() {
            let mut pending = None;
            for (l, e) in file.lines.iter().enumerate() {
                match kinebrick_word(&e.line) {
                    Some((w, Some(id))) if w.eq_ignore_ascii_case("ID") => pending = Some(id.to_string()),
                    _ if matches!(e.line, Line::Ref { .. }) => {
                        if let Some(id) = pending.take() {
                            out.insert(id, (d as u32, f as u32, l as u32));
                        }
                    }
                    _ => {}
                }
            }
        }
    }
    out
}

/// True when the copy of line `line` nearest to what `other` places is in placement `p`, or in
/// another placement of `p`'s line: a line in a repeated file is many placements, and all of them
/// change with it.
fn nearest_is(scene: &Scene, p: u32, line: At, other: At) -> bool {
    let Some(to) = scene.instances.iter().find(|i| i.origin == other).map(|i| i.xform.translation) else { return false };
    let d = |x: DVec3| x.distance_squared(to);
    let near = scene.instances.iter().filter(|i| i.origin == line).min_by(|a, b| d(a.xform.translation).total_cmp(&d(b.xform.translation)));
    let origin = scene.placements[p as usize].origin;
    let mut q = near.and_then(|i| i.parent);
    while let Some(qi) = q {
        if scene.placements[qi as usize].origin == origin {
            return true;
        }
        q = scene.placements[qi as usize].parent;
    }
    false
}

/// New names for what a copy of file (`d`, `f`) can't share, old → new: the ids of its `ID` lines
/// (`p1-2`), none of them in `used`, and its helpers' ids and embedded members.
pub(crate) fn new_ids(doc: &EditDoc, (d, f): (u32, u32), used: &mut BTreeSet<String>) -> BTreeMap<String, String> {
    let names: Vec<String> = (0..doc.file_len(d, f).unwrap_or(0))
        .filter_map(|l| match kinebrick_word(&doc.entry((d, f, l))?.line)? {
            (w, Some(id)) if w.eq_ignore_ascii_case("ID") => Some(id.to_string()),
            _ => None,
        })
        .collect();
    let mut out: BTreeMap<String, String> = names
        .into_iter()
        .map(|id| {
            let new = (2..).map(|n| format!("{id}-{n}")).find(|n| !used.contains(n)).expect("a free id");
            used.insert(new.clone());
            (id, new)
        })
        .collect();
    for b in helpers::blocks(doc, d, f) {
        if let Some(id) = &b.id {
            let new = (2..).map(|n| format!("{id}-{n}")).find(|n| !used.contains(n) && helpers::find_block(doc, d, n).is_none());
            let new = new.expect("a free id");
            used.insert(new.clone());
            out.insert(id.to_string(), new);
        }
        for name in b.subfiles(doc) {
            let (stem, ext) = name.rsplit_once('.').unwrap_or((&name, "dat"));
            let new = (2..).map(|n| format!("{stem}-{n}.{ext}")).find(|n| !used.contains(n) && doc.file_named(d, n).is_none());
            let new = new.expect("a free name");
            used.insert(new.clone());
            out.insert(name.to_string(), new);
        }
    }
    out
}

/// A copy of each embedded member of document `d` under its new name in `map`.
pub(crate) fn copy_members(tx: &mut Tx, d: u32, map: &BTreeMap<String, String>) -> Result<(), EditError> {
    for (old, new) in map {
        let Some(k) = tx.doc().file_named(d, old) else { continue };
        let lines: Vec<String> = (0..tx.doc().file_len(d, k).unwrap_or(0))
            .filter(|&l| !matches!(tx.doc().entry((d, k, l)).map(|e| &e.line), Some(Line::Meta(Meta::File(_) | Meta::NoFile))))
            .map(|l| tx.doc().text((d, k, l)).unwrap_or_default().trim_end().to_string())
            .collect();
        let n = tx.doc().docs()[d as usize].files.len() as u32;
        tx.insert_file(d, n, new, &lines)?;
    }
    Ok(())
}

/// What a `!KINEBRICK` line does when a copy takes new ids.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Fate {
    /// It names no part.
    Unnamed,
    /// It is among them alone: the copy needs its own.
    Repeat,
    /// It takes the new ids.
    Over,
    /// It is for another copy, or names only parts outside: one line does, wherever it stands.
    Stays,
}

/// The fate of `!KINEBRICK` text `t` for a copy with new ids (`map`, old → new). With copies left
/// (`left`: this copy's placement) a line among the ids alone is repeated for the new ones, and a
/// line to a part outside goes over when this copy was the nearest; with none left the lines just
/// take the new ids. A line naming only parts outside stays either way.
pub(crate) fn fate(scene: &Scene, ids: &HashMap<String, At>, map: &BTreeMap<String, String>, left: Option<u32>, t: &str) -> Fate {
    let outside = id_words(t).skip(1).find(|w| !map.contains_key(*w) && ids.contains_key(*w));
    let Some(ours) = id_words(t).skip(1).find(|w| map.contains_key(*w)) else {
        return if outside.is_some() { Fate::Stays } else { Fate::Unnamed };
    };
    match (left, outside) {
        (None, _) => Fate::Over,
        (Some(_), None) => Fate::Repeat,
        (Some(p), Some(o)) if ids.get(ours).is_some_and(|&at| nearest_is(scene, p, at, ids[o])) => Fate::Over,
        _ => Fate::Stays,
    }
}

/// The `!KINEBRICK` line of text `t` with the new ids of `map`.
pub(crate) fn renamed(t: &str, map: &BTreeMap<String, String>) -> String {
    format!("0 !KINEBRICK {}", respell(t, map))
}

/// A copy given new ids (`map`, old → new): the `!KINEBRICK` lines naming the old ones, outside
/// helpers, follow by their [`fate`]. `done`: a file whose lines were already seen to.
pub(crate) fn follow_ids(
    tx: &mut Tx,
    scene: &Scene,
    ids: &HashMap<String, At>,
    map: &BTreeMap<String, String>,
    left: Option<u32>,
    done: Option<(u32, u32)>,
) -> Result<(), EditError> {
    for d in 0..tx.doc().docs().len() as u32 {
        for f in 0..tx.doc().docs()[d as usize].files.len() as u32 {
            if done == Some((d, f)) {
                continue;
            }
            let spans: Vec<(u32, u32)> = helpers::blocks(tx.doc(), d, f).iter().map(|b| b.span).collect();
            for l in (0..tx.doc().file_len(d, f).unwrap_or(0)).rev() {
                if spans.iter().any(|&(a, b)| (a..b).contains(&l)) {
                    continue;
                }
                let Some(e) = tx.doc().entry((d, f, l)).filter(|e| !is_attached(&e.line)) else { continue };
                let Line::Meta(Meta::Kinebrick(t)) = e.line.clone() else { continue };
                match fate(scene, ids, map, left, &t) {
                    Fate::Over => tx.replace((d, f, l), renamed(&t, map))?,
                    Fate::Repeat => tx.insert((d, f, l + 1), [renamed(&t, map)])?,
                    Fate::Unnamed | Fate::Stays => {}
                }
            }
        }
    }
    Ok(())
}

/// One copy being released: its placement, and its new ids if it needs them.
struct Follow {
    p: u32,
    map: BTreeMap<String, String>,
    copies_left: bool,
}

/// The lines replacing placing line `pl` (at `xform`, in `color`): the file's parts in the line's
/// frame with their attached metas and its helpers; the other `!KINEBRICK` lines of the file when
/// they go with it (`carry`). `nosnap`: the placing line was marked, which held for all its parts.
fn released_lines(
    doc: &EditDoc,
    pl: &Placement,
    (color, xform): (ColorCode, DAffine3),
    map: &BTreeMap<String, String>,
    nosnap: bool,
    carry: bool,
) -> Vec<String> {
    let (sd, sf) = pl.file;
    let blocks = helpers::blocks(doc, sd, sf);
    let intent: BTreeMap<u32, String> = blocks.iter().flat_map(|b| moved_intent(doc, b, xform)).collect();
    let mut out = Vec::new();
    let mut marked = false;
    for l in 0..doc.file_len(sd, sf).unwrap_or(0) {
        let at = (sd, sf, l);
        let text = doc.text(at).unwrap_or_default();
        let text = text.trim();
        let helper = blocks.iter().any(|b| (b.span.0..b.span.1).contains(&l));
        match doc.entry(at).map(|e| &e.line) {
            Some(Line::Ref { color: c, xform: x, file }) => {
                let own = *c != ColorCode::MAIN;
                if nosnap && !marked && !helper {
                    out.push("0 !KINEBRICK NOSNAP".to_string());
                }
                marked = false;
                let new = map.get(file.as_str()).map(|n| PartName::new(n));
                let same = (own || color == ColorCode::MAIN) && new.is_none();
                out.push(ref_text(text, if own { *c } else { color }, xform * *x, new.as_ref().unwrap_or(file), same));
            }
            Some(Line::Meta(Meta::Kinebrick(t)))
                if helper
                    && !matches!(t.split_whitespace().next(), Some(w) if w.eq_ignore_ascii_case("ID") || w.eq_ignore_ascii_case("NOSNAP")) =>
            {
                out.push(renamed(intent.get(&l).map_or(t.as_str(), String::as_str), map));
            }
            Some(line @ Line::Meta(Meta::Kinebrick(_))) => match kinebrick_word(line) {
                Some((w, _)) if w.eq_ignore_ascii_case("NOSNAP") => {
                    marked = true;
                    out.push(text.to_string());
                }
                Some((w, Some(id))) if w.eq_ignore_ascii_case("ID") => {
                    out.push(format!("0 !KINEBRICK ID {}", map.get(id).map_or(id, String::as_str)));
                }
                _ if carry && !header_line(text) => out.push(text.to_string()),
                _ => {}
            },
            _ => {}
        }
    }
    out
}

/// Puts the parts of `placements` (lines of one file) where the placing lines were, in that file's
/// frame, at the places they have now. A file no line places any more goes, when it is a member of
/// the placing document; copies placed by other lines stay linked to it. Returns the new lines.
pub fn release(tx: &mut Tx, scene: &Scene, placements: &[u32]) -> Result<Released, EditError> {
    if let Some(why) = check_release(tx.doc(), scene, placements) {
        return Err(EditError::Submodel(why));
    }
    // How many lines place each file (a line in a repeated file is many placements).
    let lines: BTreeSet<((u32, u32), At)> = scene.placements.iter().map(|p| (p.file, p.origin)).collect();
    let mut left: HashMap<(u32, u32), usize> = HashMap::new();
    for (file, _) in &lines {
        *left.entry(*file).or_default() += 1;
    }
    let ids = id_lines(scene);
    let mut used: BTreeSet<String> = ids.keys().cloned().collect();
    // From the bottom up, so the lines above keep their indices.
    let mut order: Vec<u32> = placements.to_vec();
    order.sort_by_key(|&p| std::cmp::Reverse(scene.placements[p as usize].origin));
    order.dedup_by_key(|p| scene.placements[*p as usize].origin);

    let mut out = Released::default();
    let mut follows = Vec::new();
    let mut gone = Vec::new();
    for &p in &order {
        let pl = &scene.placements[p as usize];
        let (sd, sf) = pl.file;
        let count = left.get_mut(&pl.file).ok_or(EditError::NoFile(sd, sf))?;
        *count = count.saturating_sub(1);
        let copies_left = *count > 0;
        let member = sd == pl.origin.0 && sf > 0;
        // The file stays: its parts keep their ids, the released ones take new ids.
        let map = if copies_left || !member { new_ids(tx.doc(), pl.file, &mut used) } else { BTreeMap::new() };
        let (d, f, l) = pl.origin;
        let Some(Line::Ref { color, xform, .. }) = tx.doc().entry(pl.origin).map(|e| e.line.clone()) else {
            return Err(EditError::NotRef(l));
        };
        let top = attached_start(tx.doc(), pl.origin);
        let nosnap = (top..l).any(|k| {
            tx.doc().entry((d, f, k)).and_then(|e| kinebrick_word(&e.line)).is_some_and(|(w, _)| w.eq_ignore_ascii_case("NOSNAP"))
        });
        let new = released_lines(tx.doc(), pl, (color, xform), &map, nosnap, !copies_left && member);
        let intact: Vec<bool> = helpers::blocks(tx.doc(), sd, sf).iter().map(|b| b.intact(tx.doc())).collect();
        let n = new.len() as u32;
        tx.remove((d, f, top), l - top + 1)?;
        tx.insert((d, f, top), new)?;
        stamp_moved(tx, (d, f), top, &intact)?;
        copy_members(tx, sd, &map)?;
        for k in top..top + n {
            if matches!(tx.doc().entry((d, f, k)).map(|e| &e.line), Some(Line::Ref { .. })) {
                out.lines.extend(tx.doc().line_id((d, f, k)));
            }
        }
        if !map.is_empty() {
            follows.push(Follow { p, map, copies_left });
        }
        if !copies_left && member {
            let name = tx.doc().docs()[sd as usize].files[sf as usize].name.as_ref().map(|n| n.as_str().to_string());
            gone.extend(name.map(|n| (sd, n)));
        }
    }
    out.kept = order.iter().map(|&p| scene.placements[p as usize].file).collect::<BTreeSet<_>>().iter().map(|f| left[f]).sum();
    for x in &follows {
        follow_ids(tx, scene, &ids, &x.map, x.copies_left.then_some(x.p), None)?;
    }
    // By name, last: members after a removed one change index.
    for (d, name) in gone {
        if let Some(k) = tx.doc().file_named(d, &name) {
            tx.remove_file(d, k)?;
        }
    }
    Ok(out)
}
