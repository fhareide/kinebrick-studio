//! The Source pane: a file of the model as LDraw text, editable. Typing applies itself once the
//! text has been still for a moment and every changed line is valid (it parses, its part exists,
//! the lines that start and end a submodel stay); until then the first problem is shown on its
//! line and nothing changes. Each stretch of typing is one undo entry.
//!
//! The text cursor selects the part on its line; parts selected elsewhere are highlighted, and
//! the text scrolls to them.

use crate::help::HelpExt;
use crate::model_lines::{self, Hunk, TextError};
use crate::theme;
use crate::view::{ModelView, SelectMode};
use kb_editor::At;
use kb_ldraw::{Library, Line, Meta};
use std::collections::BTreeSet;
use std::time::{Duration, Instant};

/// How long the text stays still before it is applied.
const SETTLE: Duration = Duration::from_millis(600);

/// A checked edit of one file, to run as an undo entry merged under `key`.
#[derive(Debug)]
pub struct Apply {
    pub file: (u32, u32),
    pub lines: Vec<String>,
    pub hunks: Vec<Hunk>,
    pub key: u64,
}

#[derive(Debug, Default)]
pub struct Actions {
    pub apply: Option<Apply>,
    /// Typing stopped (the field lost focus): the next edit is a new undo entry.
    pub seal: bool,
    /// The cursor moved onto a part line: select what it places.
    pub select: Option<(Vec<At>, SelectMode)>,
}

/// The pane's state between frames.
#[derive(Debug, Default)]
pub struct SourceUi {
    file: (u32, u32),
    /// The model and its revision the text was taken from.
    model: Option<Instant>,
    revision: u64,
    text: String,
    /// The file's lines as the text was taken (what edits are diffed against).
    base: Vec<String>,
    edited_at: Option<Instant>,
    error: Option<TextError>,
    cursor_line: Option<usize>,
    /// The selected lines of this file last frame (the text scrolls when they change).
    shown_selection: BTreeSet<u32>,
    /// The undo entry typing folds into (a new one after each pause in focus).
    key: u64,
    note: Option<String>,
    /// Applying the text failed (the model refused a command): shown until the text changes.
    failed: Option<String>,
}

impl SourceUi {
    /// The model refused the last apply: the text stays as typed, with why.
    pub fn failed(&mut self, why: String) {
        self.failed = Some(why);
        self.edited_at = Some(Instant::now());
    }

    fn dirty(&self) -> bool {
        self.edited_at.is_some()
    }

    /// Takes the text from the model again when it changed (another edit, undo, another model).
    /// Unapplied typing is carried over when the lines it changed did not change meanwhile.
    fn sync(&mut self, m: &ModelView) {
        let fresh = self.model != Some(m.started);
        if fresh || m.model.editor.doc().file_len(self.file.0, self.file.1).is_none() {
            self.file = (0, 0);
        }
        if !fresh && self.revision == m.model.revision && !self.base.is_empty() {
            return;
        }
        let lines = model_lines::file_lines(m.model.editor.doc(), self.file.0, self.file.1);
        let mut text = lines.join("\n");
        if self.dirty() && !fresh {
            let mine: Vec<String> = self.text.split('\n').map(str::to_string).collect();
            let hunks = model_lines::diff_lines(&self.base, &mine);
            let kept = lines.len() == self.base.len() && hunks.iter().all(|h| (h.old.0..h.old.1).all(|i| lines[i] == self.base[i]));
            if kept {
                let mut merged = lines.clone();
                for h in hunks.iter().rev() {
                    merged.splice(h.old.0..h.old.1, mine[h.new.0..h.new.1].iter().cloned());
                }
                text = merged.join("\n");
            } else {
                self.edited_at = None;
                self.error = None;
                self.failed = None;
                self.note = Some("The model changed under the unapplied text; it was dropped.".into());
            }
        }
        if !self.dirty() {
            self.error = None;
        }
        self.text = text;
        self.base = lines;
        self.model = Some(m.started);
        self.revision = m.model.revision;
    }

    fn set_file(&mut self, file: (u32, u32)) {
        if file != self.file {
            self.file = file;
            self.base.clear();
            self.edited_at = None;
            self.error = None;
            self.shown_selection.clear();
        }
    }
}

/// The files the pane can show: each model file of each document (an MPD's submodels too).
fn files(m: &ModelView) -> Vec<((u32, u32), String)> {
    let mut out = Vec::new();
    for (d, doc) in m.model.editor.docs().iter().enumerate() {
        let doc_name =
            m.model.loaded.scene.paths.get(d).cloned().flatten().and_then(|p| p.file_name().map(|n| n.to_string_lossy().into_owned()));
        for (f, file) in doc.files.iter().enumerate() {
            let name = file
                .name
                .as_ref()
                .map(|n| n.to_string())
                .or_else(|| doc_name.clone())
                .unwrap_or_else(|| if d == 0 { "Model".into() } else { format!("File {}", d + 1) });
            out.push(((d as u32, f as u32), name));
        }
    }
    out
}

pub fn pane(ui: &mut egui::Ui, st: &mut SourceUi, m: &ModelView, lib: &Library, act: &mut Actions) {
    st.sync(m);
    let files = files(m);
    let selected: BTreeSet<At> = model_lines::lines_of_instances(&m.model.loaded.scene, m.selection.iter().copied());
    let in_file: BTreeSet<u32> = selected.iter().filter(|a| (a.0, a.1) == st.file).map(|a| a.2).collect();

    ui.horizontal(|ui| {
        if files.len() > 1 {
            let current = files.iter().find(|(k, _)| *k == st.file).map_or("?", |(_, n)| n.as_str()).to_string();
            let mut pick = None;
            egui::ComboBox::from_id_salt("source_file").selected_text(current).show_ui(ui, |ui| {
                for (k, name) in &files {
                    if ui.selectable_label(*k == st.file, name).clicked() {
                        pick = Some(*k);
                    }
                }
            });
            if let Some(k) = pick {
                st.set_file(k);
                st.sync(m);
            }
        }
        let can_apply = st.dirty() && st.error.is_none();
        if ui.add_enabled(can_apply, egui::Button::new("Apply")).help("source-pane").clicked() {
            st.edited_at = Some(Instant::now() - SETTLE);
            st.failed = None;
        }
        if ui.add_enabled(st.dirty(), egui::Button::new("Revert")).on_hover_text("Throw away what was typed since the last apply").clicked()
        {
            st.edited_at = None;
            st.error = None;
            st.failed = None;
            st.text = st.base.join("\n");
        }
    });
    match (&st.error, st.dirty()) {
        (None, true) if st.failed.is_some() => {
            ui.colored_label(theme::P.error, format!("Could not apply: {}", st.failed.as_deref().unwrap_or_default()));
        }
        (Some(e), _) => {
            ui.colored_label(theme::P.error, format!("Line {}: {}", e.line + 1, e.message));
        }
        (None, true) => {
            ui.weak("Applies when you pause typing.");
        }
        (None, false) => match &st.note {
            Some(n) => {
                ui.colored_label(theme::P.warn, n);
            }
            None => {
                ui.weak("Edit the lines: changes apply as you type. The cursor selects its part.");
            }
        },
    }

    let error_line = st.error.as_ref().map(|e| e.line);
    let dirty = st.dirty();
    let mut layouter = |ui: &egui::Ui, text: &dyn egui::TextBuffer, _wrap: f32| {
        let mut job = egui::text::LayoutJob::default();
        let font = egui::FontId::monospace(12.5);
        for (i, line) in text.as_str().split('\n').enumerate() {
            let parsed = kb_ldraw::parse_line(line, 0, &mut Vec::new());
            let colour = match parsed {
                Line::Ref { .. } => theme::P.text,
                Line::Meta(Meta::Step | Meta::RotStep(_) | Meta::File(_) | Meta::NoFile) => theme::P.accent_hover,
                Line::Raw(_) => theme::P.error,
                _ => theme::P.text_weak,
            };
            let background = if error_line == Some(i) {
                theme::P.error.gamma_multiply(0.25)
            } else if !dirty && in_file.contains(&(i as u32)) {
                theme::P.accent_bg
            } else {
                egui::Color32::TRANSPARENT
            };
            let sep = if i == 0 { "" } else { "\n" };
            job.append(sep, 0.0, egui::TextFormat { font_id: font.clone(), color: colour, ..Default::default() });
            job.append(line, 0.0, egui::TextFormat { font_id: font.clone(), color: colour, background, ..Default::default() });
        }
        job.wrap.max_width = f32::INFINITY;
        ui.fonts_mut(|f| f.layout_job(job))
    };

    let id = ui.scope_id().with("source_text");
    let focused = ui.memory(|mem| mem.has_focus(id));
    if focused && ui.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND, egui::Key::Enter)) && st.dirty() {
        st.edited_at = Some(Instant::now() - SETTLE);
    }
    let out = egui::ScrollArea::both().id_salt("source_scroll").auto_shrink([false, false]).show(ui, |ui| {
        let edit = egui::TextEdit::multiline(&mut st.text)
            .id(id)
            .code_editor()
            .desired_width(f32::INFINITY)
            .desired_rows(20)
            .lock_focus(true)
            .layouter(&mut layouter);
        let out = edit.show(ui);
        // Parts selected elsewhere: bring their first line into view.
        if in_file != st.shown_selection {
            if let Some(&first) = in_file.first()
                && !dirty
                && let Some(row) = out.galley.rows.get(first as usize)
                && st.cursor_line != Some(first as usize)
            {
                // The line's left end: the text scrolls down to it, never sideways.
                let r = row.rect().translate(out.galley_pos.to_vec2());
                ui.scroll_to_rect(egui::Rect::from_min_max(r.min, egui::pos2(r.min.x, r.max.y)), Some(egui::Align::Center));
            }
            st.shown_selection = in_file.clone();
        }
        out
    });
    let out = out.inner;
    let resp = &out.response.response;

    if resp.changed() {
        st.edited_at = Some(Instant::now());
        st.note = None;
        st.failed = None;
    }
    if resp.lost_focus() {
        act.seal = true;
        st.key = st.key.wrapping_add(1);
    }
    if st.dirty() {
        let lines: Vec<String> = st.text.replace('\r', "").split('\n').map(str::to_string).collect();
        let hunks = model_lines::diff_lines(&st.base, &lines);
        st.error = model_lines::check(m.model.editor.doc(), lib, st.file.0, &st.base, &lines, &hunks).err();
        if hunks.is_empty() {
            st.edited_at = None;
        } else if st.error.is_none()
            && st.failed.is_none()
            && let Some(t) = st.edited_at
        {
            if t.elapsed() >= SETTLE {
                act.apply = Some(Apply { file: st.file, lines, hunks, key: 0x534f_5552_4345_0000 ^ st.key });
                // The model's next revision brings the applied text back as the base.
                st.edited_at = None;
            } else {
                ui.ctx().request_repaint_after(SETTLE - t.elapsed());
            }
        }
    }

    // The cursor's line selects its part (only while the text is the model's).
    let line = out.cursor_range.map(|c| st.text.chars().take(c.primary.index.into()).filter(|&ch| ch == '\n').count());
    if line != st.cursor_line {
        st.cursor_line = line;
        if resp.has_focus()
            && !st.dirty()
            && let Some(l) = line
            && !in_file.contains(&(l as u32))
        {
            let at = (st.file.0, st.file.1, l as u32);
            if matches!(m.model.editor.doc().entry(at).map(|e| &e.line), Some(Line::Ref { .. })) {
                act.select = Some((vec![at], SelectMode::Replace));
            }
        }
    }
}
