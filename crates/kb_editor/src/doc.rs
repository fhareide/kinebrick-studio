//! The documents being edited, and the line commands that change them.
//!
//! An edit inserts, removes or replaces lines of a file; everything else stays byte-identical.
//! New text is appended to the document's source and the line's span points at it, so the writer
//! copies it verbatim (a moved line keeps the style it was given) and lines taken out and put back
//! keep their original bytes. Every line carries a [`LineId`] that is stable for the session.

use kb_ldraw::{Document, Eol, LdFile, Line, LineEntry, Meta, parse_document, parse_line};
use smol_str::SmolStr;
use std::collections::BTreeSet;
use std::sync::Arc;

/// A line's identity for the session: kept while the line moves, changes or shifts in its file.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct LineId(pub u64);

/// A line address: (document, file, line index in the file).
pub type At = (u32, u32, u32);

#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum EditError {
    #[error("no line {2} in file {1} of document {0}")]
    NoLine(u32, u32, u32),
    #[error("a new line holds a line break: {0:?}")]
    LineBreak(String),
    #[error("lines that start or end an MPD file can't be inserted, changed or removed: {0:?}")]
    FileMeta(String),
    #[error("line {2} of file {1} is outside the file's `0 FILE` and `0 NOFILE`")]
    OutsideFile(u32, u32, u32),
    #[error("line {0} is not a part reference")]
    NotRef(u32),
    #[error("document {0} is not an MPD: embedded files need one")]
    NotMpd(u32),
    #[error("no file {1} in document {0}")]
    NoFile(u32, u32),
    #[error("a file goes after the model and after a terminated line")]
    FileOrder,
    #[error("helper: {0}")]
    Helper(String),
    #[error("{0}")]
    Submodel(String),
}

/// A line to insert or put in place of another.
#[derive(Debug, Clone, PartialEq)]
pub enum NewLine {
    /// New text, parsed when applied.
    Text(SmolStr),
    /// A line taken out earlier, put back as it was (its bytes and its id).
    Kept(LineEntry, LineId),
}

impl NewLine {
    pub fn text(t: impl Into<SmolStr>) -> Self {
        NewLine::Text(t.into())
    }
}

/// A file to insert into an MPD.
#[derive(Debug, Clone)]
pub enum NewFile {
    /// A new member: its `0 FILE` name and the lines after that line.
    Text { name: SmolStr, lines: Vec<SmolStr> },
    /// A member taken out earlier, put back as it was (its bytes and its line ids).
    Kept(Box<LdFile>, Vec<LineId>),
}

impl PartialEq for NewFile {
    /// A kept file is the same file when it has the same line ids (ids are never reused).
    fn eq(&self, o: &Self) -> bool {
        match (self, o) {
            (NewFile::Text { name: a, lines: x }, NewFile::Text { name: b, lines: y }) => a == b && x == y,
            (NewFile::Kept(_, a), NewFile::Kept(_, b)) => a == b,
            _ => false,
        }
    }
}

/// One change to one file. Applying a command gives the commands that undo it exactly.
#[derive(Debug, Clone, PartialEq)]
pub enum Command {
    /// Inserts lines before line `at.2` (the file's length appends).
    InsertLines { at: At, lines: Vec<NewLine> },
    /// Removes `count` lines from `at`.
    RemoveLines { at: At, count: u32 },
    /// Replaces the line at `at`; the line keeps its id.
    ReplaceLine { at: At, line: NewLine },
    /// Sets a line's line ending (kept when a line is appended after a file's unterminated last
    /// line, so undoing the append gives the original bytes).
    SetEol { at: At, eol: Eol },
    /// Inserts an MPD member as file `f` of document `d` (the file count appends).
    InsertFile { d: u32, f: u32, file: NewFile },
    /// Removes file `f` of document `d` (not the first: that is the model).
    RemoveFile { d: u32, f: u32 },
    /// Turns a plain document into MPD content: its one file gets a `0 FILE <name>` line (the
    /// line taken out earlier, when undoing [`Command::MakePlain`]), so members can follow it.
    MakeMpd { d: u32, name: SmolStr, kept: Option<(LineEntry, LineId)> },
    /// Turns MPD content with one member back into a plain document (its `0 FILE` line goes).
    MakePlain { d: u32 },
}

/// What the view shows after a hide step was undone or redone, as scene instance indices.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct HiddenSet {
    pub hidden: BTreeSet<usize>,
    /// The parts to select again (empty: the selection stays).
    pub select: BTreeSet<usize>,
}

/// What a set of commands changed, by line.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ChangeSet {
    /// Part references inserted (or put back).
    pub added: BTreeSet<LineId>,
    /// Part references removed.
    pub removed: BTreeSet<LineId>,
    /// Part references whose transform changed.
    pub moved: BTreeSet<LineId>,
    /// Part references whose colour changed.
    pub recoloured: BTreeSet<LineId>,
    /// Any other line changed (`!KINEBRICK` intent and overrides, comments, metas).
    pub intent: bool,
    /// MPD members came or went (a helper's embedded files).
    pub files: bool,
    /// A hide step was undone or redone: no line changed, the view takes this.
    pub hidden: Option<HiddenSet>,
}

impl ChangeSet {
    pub fn is_empty(&self) -> bool {
        self.added.is_empty()
            && self.removed.is_empty()
            && self.moved.is_empty()
            && self.recoloured.is_empty()
            && !self.intent
            && !self.files
            && self.hidden.is_none()
    }

    /// True when parts came or went (or were swapped for other parts), or files did.
    pub fn structural(&self) -> bool {
        !self.added.is_empty() || !self.removed.is_empty() || self.files
    }

    pub fn merge(&mut self, o: ChangeSet) {
        self.added.extend(o.added);
        self.removed.extend(o.removed);
        self.moved.extend(o.moved);
        self.recoloured.extend(o.recoloured);
        self.intent |= o.intent;
        self.files |= o.files;
        self.hidden = o.hidden.or(self.hidden.take());
    }

    fn line_in(&mut self, id: LineId, line: &Line) {
        match line {
            Line::Ref { .. } => {
                self.added.insert(id);
            }
            Line::Empty => {}
            _ => self.intent = true,
        }
    }

    fn line_out(&mut self, id: LineId, line: &Line) {
        match line {
            Line::Ref { .. } => {
                self.removed.insert(id);
            }
            Line::Empty => {}
            _ => self.intent = true,
        }
    }

    fn replaced(&mut self, id: LineId, old: &Line, new: &Line) {
        match (old, new) {
            (Line::Ref { color: c0, xform: x0, file: f0 }, Line::Ref { color: c1, xform: x1, file: f1 }) if f0 == f1 => {
                if x0 != x1 {
                    self.moved.insert(id);
                }
                if c0 != c1 {
                    self.recoloured.insert(id);
                }
            }
            _ if old == new => {}
            _ => {
                self.line_out(id, old);
                self.line_in(id, new);
            }
        }
    }
}

/// The loaded documents (the model and the files it references), with a stable id per line.
#[derive(Debug, Clone)]
pub struct EditDoc {
    docs: Vec<Arc<Document>>,
    /// Per document, per file, one id per line.
    ids: Vec<Vec<Vec<LineId>>>,
    next: u64,
}

impl EditDoc {
    pub fn new(docs: Vec<Arc<Document>>) -> Self {
        let mut next = 0;
        let ids = docs
            .iter()
            .map(|d| {
                d.files
                    .iter()
                    .map(|f| {
                        (0..f.lines.len())
                            .map(|_| {
                                next += 1;
                                LineId(next)
                            })
                            .collect()
                    })
                    .collect()
            })
            .collect();
        Self { docs, ids, next }
    }

    pub fn docs(&self) -> &[Arc<Document>] {
        &self.docs
    }

    pub fn entry(&self, (d, f, l): At) -> Option<&LineEntry> {
        self.docs.get(d as usize)?.files.get(f as usize)?.lines.get(l as usize)
    }

    pub fn line_id(&self, (d, f, l): At) -> Option<LineId> {
        self.ids.get(d as usize)?.get(f as usize)?.get(l as usize).copied()
    }

    /// Where a line is now.
    pub fn find(&self, id: LineId) -> Option<At> {
        for (d, files) in self.ids.iter().enumerate() {
            for (f, lines) in files.iter().enumerate() {
                if let Some(l) = lines.iter().position(|&x| x == id) {
                    return Some((d as u32, f as u32, l as u32));
                }
            }
        }
        None
    }

    /// The text of a line as it would be written.
    pub fn text(&self, at: At) -> Option<String> {
        let e = self.entry(at)?;
        let src = &self.docs[at.0 as usize].source;
        Some(match e.span {
            Some((s, end)) => String::from_utf8_lossy(&src[s as usize..end as usize]).into_owned(),
            None => kb_ldraw::format_line(&e.line),
        })
    }

    /// The file of document `d` with `0 FILE` name `name` (any case).
    pub fn file_named(&self, d: u32, name: &str) -> Option<u32> {
        let doc = self.docs.get(d as usize)?;
        doc.files.iter().position(|f| f.name.as_ref().is_some_and(|n| n.as_str().eq_ignore_ascii_case(name))).map(|k| k as u32)
    }

    pub fn file_len(&self, d: u32, f: u32) -> Option<u32> {
        Some(self.docs.get(d as usize)?.files.get(f as usize)?.lines.len() as u32)
    }

    /// Where new lines go in a file (decision 10 of the editor plan): after its last line with
    /// content, before the app's connection overrides at its end and an MPD's `0 NOFILE`.
    pub fn end_of(&self, d: u32, f: u32) -> Option<u32> {
        let lines = &self.docs.get(d as usize)?.files.get(f as usize)?.lines;
        // Lines after an MPD file's `0 NOFILE` (a lone `0` before the next `0 FILE`, say) are
        // outside the file: new lines never go after them.
        let lines = &lines[..lines.iter().position(|e| matches!(e.line, Line::Meta(Meta::NoFile))).unwrap_or(lines.len())];
        let tail = |e: &LineEntry| match &e.line {
            Line::Empty | Line::Meta(Meta::NoFile) => true,
            l => kb_mesh::edit::is_connection(l),
        };
        Some(lines.iter().rposition(|e| !tail(e)).map_or(0, |i| i + 1) as u32)
    }

    /// Applies one command. Returns the commands that undo it (applied in order) and what changed.
    pub fn apply(&mut self, cmd: &Command) -> Result<(Vec<Command>, ChangeSet), EditError> {
        let mut changes = ChangeSet::default();
        let inverse = match *cmd {
            Command::InsertLines { at: (d, f, l), ref lines } => {
                let len = self.file_len(d, f).ok_or(EditError::NoLine(d, f, l))?;
                if l > len {
                    return Err(EditError::NoLine(d, f, l));
                }
                self.check_inside(d, f, l)?;
                let mut inverse = Vec::new();
                // Appending after an unterminated last line: that line gets an ending and the
                // last new line takes over the missing one.
                let mut last_eol = None;
                if l == len && l > 0 {
                    let prev = (d, f, l - 1);
                    if self.entry(prev).is_some_and(|e| e.eol == Eol::None) && !lines.is_empty() {
                        let eol = self.typical_eol(d);
                        self.file_mut(d, f).lines[l as usize - 1].eol = eol;
                        inverse.push(Command::SetEol { at: prev, eol: Eol::None });
                        last_eol = Some(Eol::None);
                    }
                }
                let eol = self.eol_near(d, f, l);
                let mut made = Vec::with_capacity(lines.len());
                for nl in lines {
                    made.push(self.make(d, nl, eol)?);
                }
                if let (Some(e), Some(last)) = (last_eol, made.last_mut()) {
                    last.0.eol = e;
                }
                for (k, (entry, id)) in made.into_iter().enumerate() {
                    changes.line_in(id, &entry.line);
                    self.file_mut(d, f).lines.insert(l as usize + k, entry);
                    self.ids[d as usize][f as usize].insert(l as usize + k, id);
                }
                inverse.insert(0, Command::RemoveLines { at: (d, f, l), count: lines.len() as u32 });
                inverse
            }
            Command::RemoveLines { at: (d, f, l), count } => {
                let len = self.file_len(d, f).ok_or(EditError::NoLine(d, f, l))?;
                if l + count > len {
                    return Err(EditError::NoLine(d, f, l + count - 1));
                }
                let range = l as usize..(l + count) as usize;
                for k in range.clone() {
                    self.check_not_boundary((d, f, k as u32))?;
                }
                let entries: Vec<LineEntry> = self.file_mut(d, f).lines.drain(range.clone()).collect();
                let ids: Vec<LineId> = self.ids[d as usize][f as usize].drain(range).collect();
                for (e, &id) in entries.iter().zip(&ids) {
                    changes.line_out(id, &e.line);
                }
                let kept = entries.into_iter().zip(ids).map(|(e, id)| NewLine::Kept(e, id)).collect();
                vec![Command::InsertLines { at: (d, f, l), lines: kept }]
            }
            Command::ReplaceLine { at: (d, f, l), ref line } => {
                let old = self.entry((d, f, l)).ok_or(EditError::NoLine(d, f, l))?.clone();
                self.check_not_boundary((d, f, l))?;
                let old_id = self.ids[d as usize][f as usize][l as usize];
                let (mut entry, _) = self.make(d, line, old.eol)?;
                if matches!(line, NewLine::Text(_)) {
                    entry.eol = old.eol;
                    entry.number = old.number;
                }
                changes.replaced(old_id, &old.line, &entry.line);
                self.file_mut(d, f).lines[l as usize] = entry;
                vec![Command::ReplaceLine { at: (d, f, l), line: NewLine::Kept(old, old_id) }]
            }
            Command::SetEol { at: (d, f, l), eol } => {
                let old = self.entry((d, f, l)).ok_or(EditError::NoLine(d, f, l))?.eol;
                self.file_mut(d, f).lines[l as usize].eol = eol;
                vec![Command::SetEol { at: (d, f, l), eol: old }]
            }
            Command::InsertFile { d, f, ref file } => self.insert_file(d, f, file, &mut changes)?,
            Command::MakeMpd { d, ref name, ref kept } => {
                let doc = self.docs.get(d as usize).ok_or(EditError::NoFile(d, 0))?;
                if doc.is_mpd || doc.files.len() != 1 {
                    return Err(EditError::FileOrder);
                }
                let (entry, id) = match kept {
                    Some((e, id)) => (e.clone(), *id),
                    None => {
                        let eol = self.typical_eol(d);
                        let text = format!("0 FILE {name}");
                        let doc = Arc::make_mut(&mut self.docs[d as usize]);
                        let start = doc.source.len() as u32;
                        let mut src = Vec::with_capacity(doc.source.len() + text.len());
                        src.extend_from_slice(&doc.source);
                        src.extend_from_slice(text.as_bytes());
                        doc.source = src.into();
                        self.next += 1;
                        let line = Line::Meta(Meta::File(name.clone()));
                        (LineEntry { line, span: Some((start, start + text.len() as u32)), eol, number: 0 }, LineId(self.next))
                    }
                };
                let doc = Arc::make_mut(&mut self.docs[d as usize]);
                doc.is_mpd = true;
                doc.files[0].name = Some(kb_ldraw::PartName::new(name));
                doc.files[0].lines.insert(0, entry);
                self.ids[d as usize][0].insert(0, id);
                changes.files = true;
                vec![Command::MakePlain { d }]
            }
            Command::MakePlain { d } => {
                let doc = self.docs.get(d as usize).ok_or(EditError::NoFile(d, 0))?;
                let starts = doc.files.first().and_then(|f| f.lines.first()).is_some_and(|e| matches!(e.line, Line::Meta(Meta::File(_))));
                if !doc.is_mpd || doc.files.len() != 1 || !starts {
                    return Err(EditError::FileOrder);
                }
                let name = doc.files[0].name.as_ref().map_or_else(SmolStr::default, |n| SmolStr::new(n.as_str()));
                let doc = Arc::make_mut(&mut self.docs[d as usize]);
                let entry = doc.files[0].lines.remove(0);
                doc.files[0].name = None;
                doc.is_mpd = false;
                let id = self.ids[d as usize][0].remove(0);
                changes.files = true;
                vec![Command::MakeMpd { d, name, kept: Some((entry, id)) }]
            }
            Command::RemoveFile { d, f } => {
                let n = self.docs.get(d as usize).map_or(0, |x| x.files.len() as u32);
                if f == 0 || f >= n {
                    return Err(EditError::NoFile(d, f));
                }
                let ld = Arc::make_mut(&mut self.docs[d as usize]).files.remove(f as usize);
                let ids = self.ids[d as usize].remove(f as usize);
                changes.files = true;
                vec![Command::InsertFile { d, f, file: NewFile::Kept(Box::new(ld), ids) }]
            }
        };
        Ok((inverse, changes))
    }

    /// Applies commands in order, all or none. Returns the commands that undo them all.
    pub fn apply_all(&mut self, cmds: &[Command]) -> Result<(Vec<Command>, ChangeSet), EditError> {
        let mut inverse: Vec<Vec<Command>> = Vec::new();
        let mut changes = ChangeSet::default();
        for c in cmds {
            match self.apply(c) {
                Ok((inv, ch)) => {
                    inverse.push(inv);
                    changes.merge(ch);
                }
                Err(e) => {
                    for inv in inverse.iter().rev() {
                        for c in inv {
                            self.apply(c).expect("an inverse command applies");
                        }
                    }
                    return Err(e);
                }
            }
        }
        Ok((inverse.into_iter().rev().flatten().collect(), changes))
    }

    /// [`Command::InsertFile`]: new text is appended to the document's source, ending in
    /// `0 NOFILE`, with the document's line endings.
    fn insert_file(&mut self, d: u32, f: u32, file: &NewFile, changes: &mut ChangeSet) -> Result<Vec<Command>, EditError> {
        let doc = self.docs.get(d as usize).ok_or(EditError::NoFile(d, f))?;
        if !doc.is_mpd {
            return Err(EditError::NotMpd(d));
        }
        let n = doc.files.len() as u32;
        if f == 0 || f > n {
            return Err(EditError::NoFile(d, f));
        }
        if f < n && doc.files[f as usize - 1].lines.last().is_some_and(|e| e.eol == Eol::None) {
            return Err(EditError::FileOrder);
        }
        let mut inverse = vec![Command::RemoveFile { d, f }];
        // Appending after an unterminated last line: that line gets an ending.
        let last = (d, n - 1, self.file_len(d, n - 1).unwrap_or(0).saturating_sub(1));
        if f == n && self.entry(last).is_some_and(|e| e.eol == Eol::None) {
            let eol = self.typical_eol(d);
            self.file_mut(d, n - 1).lines[last.2 as usize].eol = eol;
            inverse.push(Command::SetEol { at: last, eol: Eol::None });
        }
        let (ld, ids) = match file {
            NewFile::Kept(ld, ids) => ((**ld).clone(), ids.clone()),
            NewFile::Text { name, lines } => {
                if let Some(t) = lines.iter().find(|t| t.contains(['\r', '\n'])) {
                    return Err(EditError::LineBreak(t.to_string()));
                }
                let eol = String::from_utf8_lossy(self.typical_eol(d).as_bytes()).into_owned();
                let mut text = format!("0 FILE {name}{eol}");
                for t in lines {
                    text.push_str(t);
                    text.push_str(&eol);
                }
                text.push_str("0 NOFILE");
                text.push_str(&eol);
                let mut ld = parse_document(text.as_bytes()).0.files.into_iter().next().ok_or(EditError::NoFile(d, f))?;
                let doc = Arc::make_mut(&mut self.docs[d as usize]);
                let base = doc.source.len() as u32;
                for e in &mut ld.lines {
                    e.span = e.span.map(|(s, x)| (s + base, x + base));
                    e.number = 0;
                }
                let mut src = Vec::with_capacity(doc.source.len() + text.len());
                src.extend_from_slice(&doc.source);
                src.extend_from_slice(text.as_bytes());
                doc.source = src.into();
                let ids = (0..ld.lines.len())
                    .map(|_| {
                        self.next += 1;
                        LineId(self.next)
                    })
                    .collect();
                (ld, ids)
            }
        };
        Arc::make_mut(&mut self.docs[d as usize]).files.insert(f as usize, ld);
        self.ids[d as usize].insert(f as usize, ids);
        changes.files = true;
        Ok(inverse)
    }

    /// A `0 FILE` or `0 NOFILE` line stays where it is (the file's structure depends on it).
    fn check_not_boundary(&self, at: At) -> Result<(), EditError> {
        match self.entry(at) {
            Some(e) if matches!(e.line, Line::Meta(Meta::File(_) | Meta::NoFile)) => {
                Err(EditError::FileMeta(self.text(at).unwrap_or_default()))
            }
            _ => Ok(()),
        }
    }

    /// Lines inserted at `l` must land inside the file: after its `0 FILE`, before its `0 NOFILE`.
    fn check_inside(&self, d: u32, f: u32, l: u32) -> Result<(), EditError> {
        let lines = &self.docs[d as usize].files[f as usize].lines;
        let starts = lines.first().is_some_and(|e| matches!(e.line, Line::Meta(Meta::File(_))));
        let ended = lines[..l as usize].iter().any(|e| matches!(e.line, Line::Meta(Meta::NoFile)));
        if (starts && l == 0) || ended { Err(EditError::OutsideFile(d, f, l)) } else { Ok(()) }
    }

    fn file_mut(&mut self, d: u32, f: u32) -> &mut kb_ldraw::LdFile {
        &mut Arc::make_mut(&mut self.docs[d as usize]).files[f as usize]
    }

    /// The document's usual line ending (its first line's).
    fn typical_eol(&self, d: u32) -> Eol {
        let doc = &self.docs[d as usize];
        doc.preamble.iter().chain(doc.files.iter().flat_map(|f| &f.lines)).map(|e| e.eol).find(|&e| e != Eol::None).unwrap_or_default()
    }

    /// The line ending for lines inserted at `l`: the line before's, or the one after's.
    fn eol_near(&self, d: u32, f: u32, l: u32) -> Eol {
        let before = l.checked_sub(1).and_then(|p| self.entry((d, f, p))).map(|e| e.eol);
        let after = self.entry((d, f, l)).map(|e| e.eol);
        [before, after].into_iter().flatten().find(|&e| e != Eol::None).unwrap_or_else(|| self.typical_eol(d))
    }

    /// A line entry for `nl`: new text is appended to the document's source.
    fn make(&mut self, d: u32, nl: &NewLine, eol: Eol) -> Result<(LineEntry, LineId), EditError> {
        match nl {
            NewLine::Kept(e, id) => Ok((e.clone(), *id)),
            NewLine::Text(t) => {
                if t.contains(['\r', '\n']) {
                    return Err(EditError::LineBreak(t.to_string()));
                }
                let line = parse_line(t, 0, &mut Vec::new());
                if matches!(line, Line::Meta(Meta::File(_) | Meta::NoFile)) {
                    return Err(EditError::FileMeta(t.to_string()));
                }
                let doc = Arc::make_mut(&mut self.docs[d as usize]);
                let start = doc.source.len() as u32;
                let mut src = Vec::with_capacity(doc.source.len() + t.len());
                src.extend_from_slice(&doc.source);
                src.extend_from_slice(t.as_bytes());
                doc.source = src.into();
                self.next += 1;
                Ok((LineEntry { line, span: Some((start, start + t.len() as u32)), eol, number: 0 }, LineId(self.next)))
            }
        }
    }
}
