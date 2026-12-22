//! Whole-part operations: which lines a selection edits, delete, copy and paste.
//!
//! Outside a submodel, a selected part edits as its outermost placing line (decision 11 of the
//! editor plan): picking any part of a placed submodel deletes or copies the whole placement.
//! Inside an entered submodel (a placement), it edits as the line one level below it instead.

use crate::doc::{At, EditDoc, EditError, LineId};
use crate::helpers;
use crate::history::Tx;
use crate::lines::{set_transform, transform};
use crate::submodel;
use glam::{DAffine3, DVec3};
use kb_ldraw::{Line, Meta, parse_line};
use kb_mesh::Scene;
use kb_mesh::edit::is_connection;
use std::collections::{BTreeSet, HashMap};

/// The line each instance edits as: its outermost placing line.
pub fn unit_line(scene: &Scene, inst: usize) -> At {
    unit_line_in(scene, inst, None).expect("every instance is in the model")
}

/// The line `inst` edits as inside placement `within` (`None`: the model itself): the line one
/// level below it on the instance's chain of placements. `None` when `inst` is not in `within`.
pub fn unit_line_in(scene: &Scene, inst: usize, within: Option<u32>) -> Option<At> {
    let i = &scene.instances[inst];
    let mut at = i.origin;
    let mut p = i.parent;
    while p != within {
        let pl = &scene.placements[p? as usize];
        at = pl.origin;
        p = pl.parent;
    }
    Some(at)
}

/// The placement directly below `within` that holds `inst`: the submodel a double-click on it
/// enters. `None` when `inst` is a part of `within` itself (or not in it).
pub fn child_placement(scene: &Scene, inst: usize, within: Option<u32>) -> Option<u32> {
    let mut child = None;
    let mut p = scene.instances[inst].parent;
    while p != within {
        let pi = p?;
        child = Some(pi);
        p = scene.placements[pi as usize].parent;
    }
    child
}

/// The level a click that takes only the clicked part edits at: the innermost placement holding
/// `inst` whose file, and every file above it, is the model's own (documents below `own_docs`);
/// a library model stays whole. `None`: the part is a line of the model itself.
pub fn part_level(scene: &Scene, inst: usize, own_docs: usize) -> Option<u32> {
    let mut chain = Vec::new();
    let mut p = scene.instances[inst].parent;
    while let Some(pi) = p {
        chain.push(pi);
        p = scene.placements[pi as usize].parent;
    }
    chain.into_iter().rev().take_while(|&pi| (scene.placements[pi as usize].file.0 as usize) < own_docs).last()
}

/// What a click on `inst` selects, before helper blocks are grouped: the level it edits at and
/// the instances placed by the clicked line there. `whole`: the submodel placed one level below
/// `within` (a submodel copy moves as one); else just the part, at [`part_level`]. `None` when
/// `inst` is outside `within` and the click takes whole submodels.
pub fn click_pick(scene: &Scene, inst: usize, within: Option<u32>, whole: bool, own_docs: usize) -> Option<(Option<u32>, Vec<usize>)> {
    let level = if whole { within } else { part_level(scene, inst, own_docs) };
    let lines: BTreeSet<At> = [unit_line_in(scene, inst, level)?].into();
    Some((level, instances_of_in(scene, &lines, level)))
}

/// The innermost placement that holds every one of `levels` (each a placement, or `None`: the
/// model itself); `None` when that is the model itself or `levels` is empty. Several parts
/// taken at once (L, box) are edited at this level: one level, as for a single click.
pub fn common_level(scene: &Scene, levels: impl IntoIterator<Item = Option<u32>>) -> Option<u32> {
    let chain = |l: Option<u32>| {
        let mut c = Vec::new();
        let mut p = l;
        while let Some(pi) = p {
            c.push(pi);
            p = scene.placements[pi as usize].parent;
        }
        c.reverse();
        c
    };
    let mut levels = levels.into_iter();
    let mut common = chain(levels.next()?);
    for l in levels {
        let c = chain(l);
        let same = common.iter().zip(&c).take_while(|(a, b)| a == b).count();
        common.truncate(same);
    }
    common.last().copied()
}

/// What taking the parts `insts` together selects, with only the parts taken (no whole
/// submodels at `within`): the level that is ([`common_level`] of their [`part_level`]s, never
/// above `within`) and the instances placed there by the lines they edit as. A part deeper than
/// that level brings its submodel there. `None` when an instance is outside `within`.
pub fn parts_pick(scene: &Scene, insts: &BTreeSet<usize>, within: Option<u32>, own_docs: usize) -> Option<(Option<u32>, Vec<usize>)> {
    if insts.is_empty() {
        return Some((within, Vec::new()));
    }
    let level = common_level(scene, insts.iter().map(|&i| part_level(scene, i, own_docs)));
    let level = match (level, within) {
        (Some(l), Some(w)) if placement_in(scene, l, w) => Some(l),
        (_, Some(w)) => Some(w),
        (l, None) => l,
    };
    let lines: BTreeSet<At> = insts.iter().map(|&i| unit_line_in(scene, i, level)).collect::<Option<_>>()?;
    Some((level, instances_of_in(scene, &lines, level)))
}

/// True when placement `p` is `within` or sits inside it.
pub fn placement_in(scene: &Scene, p: u32, within: u32) -> bool {
    let mut q = Some(p);
    while let Some(qi) = q {
        if qi == within {
            return true;
        }
        q = scene.placements[qi as usize].parent;
    }
    false
}

/// The lines a set of instances edits as.
pub fn unit_lines(scene: &Scene, insts: impl IntoIterator<Item = usize>) -> BTreeSet<At> {
    unit_lines_in(scene, insts, None)
}

/// The lines a set of instances edits as inside `within`; instances outside it are left out.
pub fn unit_lines_in(scene: &Scene, insts: impl IntoIterator<Item = usize>, within: Option<u32>) -> BTreeSet<At> {
    insts.into_iter().filter_map(|i| unit_line_in(scene, i, within)).collect()
}

/// Every instance that edits as one of `lines` (a submodel placement brings all its parts).
pub fn instances_of(scene: &Scene, lines: &BTreeSet<At>) -> Vec<usize> {
    instances_of_in(scene, lines, None)
}

/// Every instance inside `within` that edits as one of `lines` there. The other copies of an
/// entered submodel place the same lines but are not among them.
pub fn instances_of_in(scene: &Scene, lines: &BTreeSet<At>, within: Option<u32>) -> Vec<usize> {
    (0..scene.instances.len()).filter(|&i| unit_line_in(scene, i, within).is_some_and(|at| lines.contains(&at))).collect()
}

/// How many placements show file `file` (`d`, `f`): the copies an edit inside it changes.
pub fn copies(scene: &Scene, file: (u32, u32)) -> usize {
    scene.placements.iter().filter(|p| p.file == file).count()
}

/// Gives placement `p` a file of its own, a copy of the submodel it shows, so edits inside it no
/// longer change the other copies. The copy goes into the document of the placing line (made
/// MPD content first if it is a plain file), named after the original (`wheel-2.ldr`); the
/// placing line then names it. As an id names one line its parts get new ids (`p1-2`), and the
/// overrides follow as for a released copy: those in the file go with the copy they are for.
/// Returns the new file's name.
pub fn make_unique(tx: &mut Tx, scene: &Scene, p: u32) -> Result<String, EditError> {
    let pl = scene.placements.get(p as usize).ok_or(EditError::Helper(format!("no placement {p}")))?;
    let (pd, _, _) = pl.origin;
    let (sd, sf) = pl.file;
    let old = tx.doc().docs().get(sd as usize).and_then(|d| d.files.get(sf as usize)).ok_or(EditError::NoFile(sd, sf))?;
    let base = match &old.name {
        Some(n) => n.to_string(),
        None => scene
            .paths
            .get(sd as usize)
            .cloned()
            .flatten()
            .and_then(|p| Some(p.file_name()?.to_string_lossy().into_owned()))
            .unwrap_or_else(|| "submodel.ldr".into()),
    };
    let (stem, ext) = match base.rsplit_once('.') {
        Some((s, e)) if !e.contains(['/', '\\']) => (s.to_string(), format!(".{e}")),
        _ => (base.clone(), ".ldr".to_string()),
    };
    let taken = |name: &str, tx: &Tx| tx.doc().file_named(pd, name).is_some() || name.eq_ignore_ascii_case(&base);
    let name = (2..).map(|k| format!("{stem}-{k}{ext}")).find(|n| !taken(n, tx)).expect("some name is free");
    let ids = submodel::id_lines(scene);
    let map = submodel::new_ids(tx.doc(), pl.file, &mut ids.keys().cloned().collect());
    let left = scene.placements.iter().any(|q| q.file == pl.file && q.origin != pl.origin).then_some(p);
    let blocks = helpers::blocks(tx.doc(), sd, sf);
    let mut lines = Vec::new();
    // Overrides that leave the original file for the copy.
    let mut moved = Vec::new();
    for l in 0..tx.doc().file_len(sd, sf).unwrap_or(0) {
        let Some(e) = tx.doc().entry((sd, sf, l)) else { break };
        let text = || tx.doc().text((sd, sf, l)).unwrap_or_default().trim_end().to_string();
        match &e.line {
            Line::Meta(Meta::File(_) | Meta::NoFile) => {}
            Line::Meta(Meta::Name(_)) => lines.push(format!("0 Name: {name}")),
            Line::Meta(Meta::Kinebrick(t)) => {
                let block = blocks.iter().find(|b| (b.span.0..b.span.1).contains(&l));
                // A helper goes whole, its generated lines as stamped.
                match submodel::fate(scene, &ids, &map, left, t) {
                    submodel::Fate::Unnamed => lines.push(text()),
                    _ if block.is_some_and(|b| b.begin < l && l < b.end) => lines.push(text()),
                    submodel::Fate::Stays if block.is_none() => {}
                    f => {
                        if f == submodel::Fate::Over && block.is_none() && !is_attached(&e.line) {
                            moved.push(l);
                        }
                        lines.push(submodel::renamed(t, &map));
                    }
                }
            }
            Line::Ref { color, xform, file } if map.contains_key(file.as_str()) => {
                let file = kb_ldraw::PartName::new(&map[file.as_str()]);
                lines.push(kb_ldraw::format_line(&Line::Ref { color: *color, xform: *xform, file }));
            }
            _ => lines.push(text()),
        }
    }
    let intact: Vec<bool> = blocks.iter().map(|b| b.intact(tx.doc())).collect();
    let model = model_name(tx, scene, pd);
    // Turning the document into MPD content puts a `0 FILE` line above the placing line.
    let id = tx.doc().line_id(pl.origin).ok_or(EditError::NoLine(pl.origin.0, pl.origin.1, pl.origin.2))?;
    tx.make_mpd(pd, &model)?;
    let n = tx.doc().docs()[pd as usize].files.len() as u32;
    tx.insert_file(pd, n, &name, &lines)?;
    for (b, _) in helpers::blocks(tx.doc(), pd, n).into_iter().zip(&intact).filter(|(_, was)| **was) {
        helpers::stamp(tx, &b)?;
    }
    submodel::copy_members(tx, sd, &map)?;
    let at = tx.doc().find(id).ok_or(EditError::NoLine(pl.origin.0, pl.origin.1, pl.origin.2))?;
    let Some(Line::Ref { color, xform, .. }) = tx.doc().entry(at).map(|e| e.line.clone()) else {
        return Err(EditError::NoLine(at.0, at.1, at.2));
    };
    let file = kb_ldraw::PartName::new(&name);
    tx.replace(at, kb_ldraw::format_line(&Line::Ref { color, xform, file }))?;
    for &l in moved.iter().rev() {
        tx.remove((sd, sf, l), 1)?;
    }
    submodel::follow_ids(tx, scene, &ids, &map, left, Some((sd, sf)))?;
    Ok(name)
}

/// The name document `d`'s first file goes by as MPD content.
pub(crate) fn model_name(tx: &Tx, scene: &Scene, d: u32) -> String {
    match &tx.doc().docs()[d as usize].files[0].name {
        Some(n) => n.to_string(),
        None => scene
            .paths
            .get(d as usize)
            .cloned()
            .flatten()
            .and_then(|p| Some(p.file_name()?.to_string_lossy().into_owned()))
            .unwrap_or_else(|| "model.ldr".into()),
    }
}

pub(crate) fn kinebrick_word(line: &Line) -> Option<(&str, Option<&str>)> {
    let Line::Meta(Meta::Kinebrick(t)) = line else { return None };
    let mut w = t.split_whitespace();
    Some((w.next()?, w.next()))
}

/// True for the metas that belong to the part line after them (`!KINEBRICK ID`, `!KINEBRICK NOSNAP`).
pub(crate) fn is_attached(line: &Line) -> bool {
    kinebrick_word(line).is_some_and(|(w, _)| w.eq_ignore_ascii_case("ID") || w.eq_ignore_ascii_case("NOSNAP"))
}

/// True when a connection override names part `id` (`a=p1`, `b=p1:2`, `GROUND p1`).
fn mentions(text: &str, id: &str) -> bool {
    text.split_whitespace().skip(1).any(|tok| {
        let v = tok.split_once('=').map_or(tok, |(_, v)| v);
        v.split(':').next() == Some(id)
    })
}

/// Deletes part lines with the metas attached above them; connection overrides that name a
/// deleted part's id go too. A helper whose generated parts are all among `lines` goes whole: its
/// markers, its intent and the embedded files only it used.
pub fn delete(tx: &mut Tx, lines: &BTreeSet<At>) -> Result<(), EditError> {
    let files: BTreeSet<(u32, u32)> = lines.iter().map(|&(d, f, _)| (d, f)).collect();
    let whole: Vec<helpers::Block> = files
        .into_iter()
        .flat_map(|(d, f)| helpers::blocks(tx.doc(), d, f))
        .filter(|b| {
            let parts = b.part_lines(tx.doc());
            !parts.is_empty() && parts.iter().all(|at| lines.contains(at))
        })
        .collect();
    let mut lines = lines.clone();
    let mut subfiles: Vec<(u32, smol_str::SmolStr)> = Vec::new();
    for b in &whole {
        lines.retain(|&(d, f, l)| (d, f) != b.file || l < b.span.0 || l >= b.span.1);
        subfiles.extend(b.subfiles(tx.doc()).into_iter().map(|n| (b.file.0, n)));
    }
    // Lines and helpers from the bottom up, so the ones above keep their indices.
    let mut spans: Vec<(At, u32)> = whole.iter().map(|b| ((b.file.0, b.file.1, b.span.0), b.span.1 - b.span.0)).collect();
    spans.sort();
    let mut ids = Vec::new();
    let mut take_spans = |tx: &mut Tx, above: At| -> Result<(), EditError> {
        while let Some(&(at, n)) = spans.last().filter(|(at, _)| *at > above) {
            tx.remove(at, n)?;
            spans.pop();
        }
        Ok(())
    };
    for &(d, f, l) in lines.iter().rev() {
        take_spans(tx, (d, f, l))?;
        let mut first = l;
        while first > 0 && tx.doc().entry((d, f, first - 1)).is_some_and(|e| is_attached(&e.line)) {
            first -= 1;
            if let Some((w, Some(id))) = kinebrick_word(&tx.doc().entry((d, f, first)).expect("attached line").line)
                && w.eq_ignore_ascii_case("ID")
            {
                ids.push(id.to_string());
            }
        }
        tx.remove((d, f, first), l - first + 1)?;
    }
    take_spans(tx, (0, 0, 0))?;
    if let Some(&(at, n)) = spans.first() {
        // A helper at the very top of the first file.
        tx.remove(at, n)?;
    }
    for d in subfiles.iter().map(|(d, _)| *d).collect::<BTreeSet<u32>>() {
        let names: Vec<smol_str::SmolStr> = subfiles.iter().filter(|(dd, _)| *dd == d).map(|(_, n)| n.clone()).collect();
        helpers::remove_unused_files(tx, d, &names)?;
    }
    if ids.is_empty() {
        return Ok(());
    }
    let n = tx.doc().file_len(0, 0).unwrap_or(0);
    for l in (0..n).rev() {
        let gone = tx.doc().entry((0, 0, l)).is_some_and(|e| {
            is_connection(&e.line) && matches!(&e.line, Line::Meta(Meta::Kinebrick(t)) if ids.iter().any(|id| mentions(t, id)))
        });
        if gone {
            tx.remove((0, 0, l), 1)?;
        }
    }
    Ok(())
}

/// The text of part lines, in file order: what Copy puts on the clipboard.
pub fn copy_text(doc: &EditDoc, lines: &BTreeSet<At>) -> Vec<String> {
    lines.iter().filter_map(|&at| doc.text(at)).map(|t| t.trim().to_string()).collect()
}

/// The part lines in clipboard text (from this app or another LDraw editor); other lines are
/// ignored.
pub fn part_lines(text: &str) -> Vec<String> {
    text.lines().map(str::trim).filter(|t| matches!(parse_line(t, 0, &mut Vec::new()), Line::Ref { .. })).map(str::to_string).collect()
}

/// Inserts part lines at the end of file (`d`, `f`), each moved by `offset` (in the file's frame).
/// Returns the new lines' ids.
pub fn paste(tx: &mut Tx, (d, f): (u32, u32), lines: &[String], offset: DVec3) -> Result<Vec<LineId>, EditError> {
    let end = tx.doc().end_of(d, f).ok_or(EditError::NoLine(d, f, 0))?;
    let parts = part_lines(&lines.join("\n"));
    tx.insert((d, f, end), parts.iter().cloned())?;
    let mut ids = Vec::new();
    for k in 0..parts.len() as u32 {
        let at = (d, f, end + k);
        if offset != DVec3::ZERO {
            let x = transform(tx.doc(), at)?;
            let cmd = set_transform(tx.doc(), at, DAffine3::from_translation(offset) * x)?;
            tx.apply(cmd)?;
        }
        ids.extend(tx.doc().line_id(at));
    }
    Ok(ids)
}

/// A model to append (File › Append model): its main file's lines, and the files it needs that
/// are not library parts (its MPD members and the local files beside it), by name.
#[derive(Debug, Clone, Default)]
pub struct Appended {
    /// Its file name, for the comment above its lines.
    pub name: String,
    pub main: Vec<String>,
    pub files: Vec<(String, Vec<String>)>,
}

/// Header lines that belong to the appended file, not to the model it joins.
pub(crate) fn header_line(t: &str) -> bool {
    let w: Vec<&str> = t.split_whitespace().take(3).collect();
    match w.as_slice() {
        ["0", "Name:" | "Author:" | "!LICENSE" | "!LDRAW_ORG" | "!HISTORY" | "BFC" | "!CATEGORY" | "!KEYWORDS", ..] => true,
        ["0", "!KINEBRICK", k, ..] => k.eq_ignore_ascii_case("VERSION") || k.eq_ignore_ascii_case("LIBRARY"),
        _ => false,
    }
}

/// `!KINEBRICK` line `t` with the ids in `map` renamed (`ID p1`, `a=p1`, `b=p1:2`, `GROUND p1`).
fn rename_ids(t: &str, map: &HashMap<String, String>) -> String {
    t.split_whitespace()
        .map(|tok| {
            let (key, val) = tok.split_once('=').map_or((None, tok), |(k, v)| (Some(k), v));
            let (id, rest) = val.split_once(':').map_or((val, None), |(i, r)| (i, Some(r)));
            let id = map.get(id).map_or(id, String::as_str);
            let mut s = key.map_or_else(String::new, |k| format!("{k}="));
            s.push_str(id);
            if let Some(r) = rest {
                s.push(':');
                s.push_str(r);
            }
            s
        })
        .collect::<Vec<_>>()
        .join(" ")
}

/// Appends model `a` to the end of the main file, at its own place: its lines (less its header)
/// under a comment naming it, and the files it needs as MPD members (the model is made MPD content
/// first, as `model`). A member name the model already has, or `taken` reports (a local file
/// beside the model, which a member of that name would hide), is numbered (`arm-2.ldr`) and the
/// lines placing it follow; so are its ids that the model uses already (`p1-2`). Returns the new
/// main-file lines' ids.
pub fn append(tx: &mut Tx, model: &str, a: &Appended, taken: &dyn Fn(&str) -> bool) -> Result<Vec<LineId>, EditError> {
    // Members: a free name each.
    let mut names: HashMap<String, String> = HashMap::new();
    for (name, _) in &a.files {
        let (stem, ext) = name.rsplit_once('.').map_or((name.as_str(), ""), |(s, e)| (s, e));
        let free = |n: &str, names: &HashMap<String, String>| {
            tx.doc().file_named(0, n).is_none() && !taken(n) && !names.values().any(|v| v.eq_ignore_ascii_case(n))
        };
        let new = if free(name, &names) {
            name.clone()
        } else {
            (2..)
                .map(|k| if ext.is_empty() { format!("{stem}-{k}") } else { format!("{stem}-{k}.{ext}") })
                .find(|n| free(n, &names))
                .expect("a free name")
        };
        names.insert(name.to_ascii_lowercase(), new);
    }
    let refile = |t: &str| -> String {
        match parse_line(t, 0, &mut Vec::new()) {
            Line::Ref { color, xform, file } => match names.get(&file.as_str().to_ascii_lowercase()) {
                Some(n) if !n.eq_ignore_ascii_case(file.as_str()) => {
                    kb_ldraw::format_line(&Line::Ref { color, xform, file: kb_ldraw::PartName::new(n) })
                }
                _ => t.to_string(),
            },
            _ => t.to_string(),
        }
    };
    // Ids the model has already.
    let mut used: BTreeSet<String> = BTreeSet::new();
    for l in 0..tx.doc().file_len(0, 0).unwrap_or(0) {
        if let Some(Line::Meta(Meta::Kinebrick(t))) = tx.doc().entry((0, 0, l)).map(|e| &e.line) {
            let mut w = t.split_whitespace();
            if w.next().is_some_and(|k| k.eq_ignore_ascii_case("ID"))
                && let Some(id) = w.next()
            {
                used.insert(id.to_string());
            }
        }
    }
    let mut ids: HashMap<String, String> = HashMap::new();
    for t in &a.main {
        let w: Vec<&str> = t.split_whitespace().collect();
        if let ["0", "!KINEBRICK", k, id, ..] = w.as_slice()
            && k.eq_ignore_ascii_case("ID")
            && used.contains(*id)
        {
            let new = (2..).map(|n| format!("{id}-{n}")).find(|n| !used.contains(n)).expect("a free id");
            used.insert(new.clone());
            ids.insert(id.to_string(), new);
        }
    }
    let mut first = true;
    let mut main = vec![String::new(), format!("0 // Appended: {}", a.name)];
    for t in &a.main {
        let t = t.trim_end();
        // Its description line (the first, a plain comment) and its header stay behind.
        if std::mem::take(&mut first) && t.starts_with("0 ") && !t.starts_with("0 !") && !header_line(t) {
            main.push(format!("0 // {}", t[2..].trim()));
            continue;
        }
        if header_line(t) {
            continue;
        }
        main.push(if t.starts_with("0 !KINEBRICK") { rename_ids(t, &ids) } else { refile(t) });
    }
    if !a.files.is_empty() {
        tx.make_mpd(0, model)?;
        for (name, lines) in &a.files {
            let n = tx.doc().docs()[0].files.len() as u32;
            let lines: Vec<String> = lines.iter().map(|t| refile(t)).collect();
            tx.insert_file(0, n, &names[&name.to_ascii_lowercase()], &lines)?;
        }
    }
    let end = tx.doc().end_of(0, 0).ok_or(EditError::NoLine(0, 0, 0))?;
    let n = main.len() as u32;
    tx.insert((0, 0, end), main)?;
    Ok((0..n).filter_map(|k| tx.doc().line_id((0, 0, end + k))).collect())
}
