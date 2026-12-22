//! One undo stack for every edit. A continuous drag is one entry: its steps share a merge key and
//! fold into the entry on top until [`Editor::seal`]. Hiding parts is on the stack too
//! ([`Editor::hide_step`]), though it changes no line.

use crate::doc::{At, ChangeSet, Command, EditDoc, EditError, HiddenSet, LineId, NewFile, NewLine};
use crate::helpers;
use kb_ldraw::write_document;
use smol_str::SmolStr;
use std::collections::{BTreeSet, HashSet};
use std::sync::Arc;

#[derive(Debug, Clone)]
struct Entry {
    label: String,
    /// The commands as applied (redo applies them again).
    forward: Vec<Command>,
    /// The commands that undo them, in order.
    inverse: Vec<Command>,
    /// Steps with this key fold into this entry while it is open.
    merge: Option<u64>,
    /// A hide step (it has no commands).
    hide: Option<HideStep>,
}

/// The hidden parts around a hide. Instance indices hold: the stack only reaches this entry with
/// the documents as they were when it was made.
#[derive(Debug, Clone)]
struct HideStep {
    before: BTreeSet<usize>,
    after: BTreeSet<usize>,
    /// The parts it took out of the selection.
    deselected: BTreeSet<usize>,
}

/// A transaction being built: commands applied one by one, reading the documents in between.
#[derive(Debug)]
pub struct Tx<'a> {
    doc: &'a mut EditDoc,
    /// Per document, the helper blocks intact when the transaction began.
    intact: &'a [HashSet<LineId>],
    forward: Vec<Command>,
    inverse: Vec<Vec<Command>>,
    changes: ChangeSet,
}

impl Tx<'_> {
    pub fn doc(&self) -> &EditDoc {
        self.doc
    }

    /// True when helper block `b` was intact when the transaction began, or was written by it
    /// (and still matches its stamp): the helper's, though this transaction may have moved its
    /// parts.
    pub fn was_intact(&self, b: &helpers::Block) -> bool {
        let id = self.doc.line_id((b.file.0, b.file.1, b.begin));
        id.is_some_and(|id| self.intact.get(b.file.0 as usize).is_some_and(|s| s.contains(&id))) || b.intact(self.doc)
    }

    pub fn apply(&mut self, cmd: Command) -> Result<(), EditError> {
        let (inv, ch) = self.doc.apply(&cmd)?;
        self.forward.push(cmd);
        self.inverse.push(inv);
        self.changes.merge(ch);
        Ok(())
    }

    pub fn insert(&mut self, at: At, lines: impl IntoIterator<Item = String>) -> Result<(), EditError> {
        self.apply(Command::InsertLines { at, lines: lines.into_iter().map(NewLine::text).collect() })
    }

    pub fn remove(&mut self, at: At, count: u32) -> Result<(), EditError> {
        self.apply(Command::RemoveLines { at, count })
    }

    pub fn replace(&mut self, at: At, text: String) -> Result<(), EditError> {
        self.apply(Command::ReplaceLine { at, line: NewLine::text(text) })
    }

    /// Inserts an MPD member `name` (its lines after `0 FILE`) as file `f` of document `d`.
    pub fn insert_file(&mut self, d: u32, f: u32, name: &str, lines: &[String]) -> Result<(), EditError> {
        let lines = lines.iter().map(SmolStr::new).collect();
        self.apply(Command::InsertFile { d, f, file: NewFile::Text { name: name.into(), lines } })
    }

    pub fn remove_file(&mut self, d: u32, f: u32) -> Result<(), EditError> {
        self.apply(Command::RemoveFile { d, f })
    }

    /// Makes plain document `d` MPD content, its file named `name`, so members can follow; does
    /// nothing to one that is MPD already.
    pub fn make_mpd(&mut self, d: u32, name: &str) -> Result<(), EditError> {
        if self.doc.docs().get(d as usize).is_none_or(|x| x.is_mpd) {
            return Ok(());
        }
        self.apply(Command::MakeMpd { d, name: name.into(), kept: None })
    }

    /// What the transaction has changed so far.
    pub fn changes(&self) -> &ChangeSet {
        &self.changes
    }

    fn rollback(&mut self) {
        for inv in self.inverse.iter().rev() {
            for c in inv {
                self.doc.apply(c).expect("an inverse command applies");
            }
        }
    }
}

/// The documents, their undo stack, and which documents differ from the files on disk.
#[derive(Debug, Clone)]
pub struct Editor {
    doc: EditDoc,
    undo: Vec<Entry>,
    redo: Vec<Entry>,
    /// The top entry takes further steps with its merge key.
    open: bool,
    /// Each document's bytes as last saved (or loaded).
    saved: Vec<Arc<[u8]>>,
    edited: BTreeSet<u32>,
    /// Per document, the `GENERATED BEGIN` lines of its intact helper blocks.
    intact: Vec<HashSet<LineId>>,
}

impl Editor {
    pub fn new(doc: EditDoc) -> Self {
        // An unmodified document writes back its source byte for byte.
        let saved = doc.docs().iter().map(|d| d.source.clone()).collect();
        let intact = (0..doc.docs().len() as u32).map(|d| helpers::intact_blocks(&doc, d)).collect();
        Self { doc, undo: Vec::new(), redo: Vec::new(), open: false, saved, edited: BTreeSet::new(), intact }
    }

    /// True when the helper block starting at `begin` was intact after the last edit.
    pub fn is_intact(&self, d: u32, begin: LineId) -> bool {
        self.intact.get(d as usize).is_some_and(|s| s.contains(&begin))
    }

    pub fn doc(&self) -> &EditDoc {
        &self.doc
    }

    pub fn docs(&self) -> &[Arc<kb_ldraw::Document>] {
        self.doc.docs()
    }

    /// Runs `f` as one undo entry, all or none.
    pub fn run(&mut self, label: &str, f: impl FnOnce(&mut Tx) -> Result<(), EditError>) -> Result<ChangeSet, EditError> {
        self.run_inner(label, None, f)
    }

    /// Like [`Editor::run`], but folds into the entry on top when it has the same `key` and is
    /// still open (one drag, many steps).
    pub fn run_merged(&mut self, label: &str, key: u64, f: impl FnOnce(&mut Tx) -> Result<(), EditError>) -> Result<ChangeSet, EditError> {
        self.run_inner(label, Some(key), f)
    }

    /// Ends the open entry: the next step starts a new one.
    pub fn seal(&mut self) {
        self.open = false;
    }

    fn run_inner(
        &mut self,
        label: &str,
        merge: Option<u64>,
        f: impl FnOnce(&mut Tx) -> Result<(), EditError>,
    ) -> Result<ChangeSet, EditError> {
        let mut tx =
            Tx { doc: &mut self.doc, intact: &self.intact, forward: Vec::new(), inverse: Vec::new(), changes: ChangeSet::default() };
        // Helper blocks this app keeps whole stay stamped through the edit.
        let res = f(&mut tx).and_then(|()| {
            for d in touched_docs(&tx.forward) {
                let before = tx.intact.get(d as usize).cloned().unwrap_or_default();
                helpers::restamp(&mut tx, d, &before)?;
            }
            Ok(())
        });
        if let Err(e) = res {
            tx.rollback();
            return Err(e);
        }
        let Tx { forward, inverse, changes, .. } = tx;
        if forward.is_empty() {
            return Ok(changes);
        }
        let inverse: Vec<Command> = inverse.into_iter().rev().flatten().collect();
        let touched = forward.clone();
        self.redo.clear();
        match self.undo.last_mut() {
            Some(top) if self.open && merge.is_some() && top.merge == merge => {
                top.forward.extend(forward);
                let older = std::mem::replace(&mut top.inverse, inverse);
                top.inverse.extend(older);
            }
            _ => self.undo.push(Entry { label: label.to_string(), forward, inverse, merge, hide: None }),
        }
        self.open = merge.is_some();
        self.refresh_edited(&touched);
        Ok(changes)
    }

    /// Puts a change of the hidden parts on the stack, as one undo entry. It leaves the documents
    /// and what counts as edited alone; like any step it clears redo.
    pub fn hide_step(&mut self, label: &str, before: BTreeSet<usize>, after: BTreeSet<usize>, deselected: BTreeSet<usize>) {
        self.redo.clear();
        self.open = false;
        let hide = Some(HideStep { before, after, deselected });
        self.undo.push(Entry { label: label.to_string(), forward: Vec::new(), inverse: Vec::new(), merge: None, hide });
    }

    /// True when Undo would put back a hide, not an edit.
    pub fn hide_on_top(&self) -> bool {
        self.undo.last().is_some_and(|e| e.hide.is_some())
    }

    /// Entries on the undo stack (edits and hides).
    pub fn undo_depth(&self) -> usize {
        self.undo.len()
    }

    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }

    /// True when there is an edit to undo, below any hide steps.
    pub fn can_undo_edit(&self) -> bool {
        self.undo.iter().any(|e| e.hide.is_none())
    }

    pub fn can_redo(&self) -> bool {
        !self.redo.is_empty()
    }

    /// What Undo would put back, e.g. `Move`.
    pub fn undo_label(&self) -> Option<&str> {
        self.undo.last().map(|e| e.label.as_str())
    }

    /// Names the entry on top anew (a helper an agent added is its step, not the builder's).
    pub fn relabel(&mut self, label: &str) {
        if let Some(e) = self.undo.last_mut() {
            e.label = label.to_string();
        }
    }

    pub fn redo_label(&self) -> Option<&str> {
        self.redo.last().map(|e| e.label.as_str())
    }

    /// Steps back one entry. `None` when there is nothing to undo.
    pub fn undo(&mut self) -> Option<ChangeSet> {
        let e = self.undo.pop()?;
        self.open = false;
        let (forward, mut changes) = self.doc.apply_all(&e.inverse).expect("undo applies");
        changes.hidden = e.hide.as_ref().map(|h| HiddenSet { hidden: h.before.clone(), select: h.deselected.clone() });
        // Applying the inverse gives commands that redo with the same line ids and bytes.
        self.refresh_edited(&forward);
        self.redo.push(Entry { forward, inverse: e.inverse, ..e });
        Some(changes)
    }

    pub fn redo(&mut self) -> Option<ChangeSet> {
        let e = self.redo.pop()?;
        self.open = false;
        let (inverse, mut changes) = self.doc.apply_all(&e.forward).expect("redo applies");
        changes.hidden = e.hide.as_ref().map(|h| HiddenSet { hidden: h.after.clone(), select: BTreeSet::new() });
        self.refresh_edited(&e.forward);
        self.undo.push(Entry { inverse, ..e });
        Some(changes)
    }

    /// Documents that differ from what was last saved (or loaded).
    pub fn edited(&self) -> &BTreeSet<u32> {
        &self.edited
    }

    /// Document `d`'s file holds `bytes`, not what was loaded (a recovered autosave): it counts as
    /// edited until saved.
    pub fn set_saved(&mut self, d: u32, bytes: Arc<[u8]>) {
        let Some(s) = self.saved.get_mut(d as usize) else { return };
        *s = bytes;
        if *write_document(&self.doc.docs()[d as usize]) == *self.saved[d as usize] {
            self.edited.remove(&d);
        } else {
            self.edited.insert(d);
        }
    }

    /// The edited documents now match their files (the undo stack is kept).
    pub fn mark_saved(&mut self) {
        for &d in &self.edited {
            self.saved[d as usize] = write_document(&self.doc.docs()[d as usize]).into();
        }
        self.edited.clear();
    }

    /// Compares the documents `cmds` touched with their saved bytes, and finds their intact
    /// helper blocks again.
    fn refresh_edited(&mut self, cmds: &[Command]) {
        for d in touched_docs(cmds) {
            if *write_document(&self.doc.docs()[d as usize]) == *self.saved[d as usize] {
                self.edited.remove(&d);
            } else {
                self.edited.insert(d);
            }
            if let Some(s) = self.intact.get_mut(d as usize) {
                *s = helpers::intact_blocks(&self.doc, d);
            }
        }
    }
}

/// The documents `cmds` change.
fn touched_docs(cmds: &[Command]) -> BTreeSet<u32> {
    cmds.iter()
        .map(|c| match c {
            Command::InsertLines { at, .. }
            | Command::RemoveLines { at, .. }
            | Command::ReplaceLine { at, .. }
            | Command::SetEol { at, .. } => at.0,
            Command::InsertFile { d, .. } | Command::RemoveFile { d, .. } | Command::MakeMpd { d, .. } | Command::MakePlain { d } => *d,
        })
        .collect()
}
