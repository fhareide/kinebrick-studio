//! The app's messages: the latest shows on the status bar along the bottom of the window, the
//! recent ones in the Console pane (Window › Console, or a click on the status bar's message).
//! Messages are not drawn over the view.

use std::collections::VecDeque;
use std::time::Instant;

use crate::help::HelpExt;
use crate::{kit, theme};

/// How many messages the Console keeps; older ones are dropped.
pub const KEEP: usize = 500;

/// A message is new this long: the status bar shows it in full colour, then dimmed.
pub const FRESH_SECS: f32 = 6.0;

/// How a message reads: a note, something to check, or something that failed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    Info,
    Warning,
    Error,
}

impl Level {
    /// The level a message's text says: "Could not …" failed, "Still saving …" is a warning.
    pub fn of(text: &str) -> Self {
        let t = text.trim_start();
        let lower = t.to_lowercase();
        const ERRORS: [&str; 5] = ["could not", "can't", "cannot", "failed", "error"];
        const WARNINGS: [&str; 6] = ["still ", "nothing to ", "no part data", "no ldraw library", "warning", "parts missing"];
        if ERRORS.iter().any(|e| lower.starts_with(e)) || lower.contains(": no such ") || lower.contains(" failed:") {
            Level::Error
        } else if WARNINGS.iter().any(|w| lower.starts_with(w)) {
            Level::Warning
        } else {
            Level::Info
        }
    }

    pub fn icon(self) -> &'static str {
        match self {
            Level::Info => kit::icon::INFO,
            Level::Warning => kit::icon::WARNING,
            Level::Error => kit::icon::ERROR,
        }
    }

    pub fn colour(self) -> egui::Color32 {
        match self {
            Level::Info => theme::P.icon,
            Level::Warning => theme::P.warn,
            Level::Error => theme::P.error,
        }
    }
}

/// One message: when it came (local time, `HH:MM:SS`), its level and text.
#[derive(Clone, Debug, PartialEq)]
pub struct Entry {
    pub time: String,
    pub at: Instant,
    pub level: Level,
    pub text: String,
}

/// The recent messages, oldest first, at most [`KEEP`].
#[derive(Default)]
pub struct Log {
    entries: VecDeque<Entry>,
    /// The last message seen in the app's `message`, so each is logged once.
    last: Option<String>,
}

impl Log {
    /// Logs `text` at the level it reads as, now.
    pub fn push(&mut self, text: &str) {
        let time = chrono::Local::now().format("%H:%M:%S").to_string();
        self.push_at(time, Level::of(text), text);
    }

    pub fn push_at(&mut self, time: String, level: Level, text: &str) {
        if self.entries.len() == KEEP {
            self.entries.pop_front();
        }
        self.entries.push_back(Entry { time, at: Instant::now(), level, text: text.to_string() });
    }

    /// Logs the app's current message when it changed since the last call (a message set again
    /// after another, or after none, is logged again).
    pub fn follow(&mut self, message: Option<&String>) {
        if message != self.last.as_ref() {
            if let Some(m) = message {
                self.push(m);
            }
            self.last = message.cloned();
        }
    }

    pub fn entries(&self) -> impl DoubleEndedIterator<Item = &Entry> + ExactSizeIterator {
        self.entries.iter()
    }

    pub fn latest(&self) -> Option<&Entry> {
        self.entries.back()
    }

    pub fn clear(&mut self) {
        self.entries.clear();
    }
}

/// The latest message on the status bar, at most `width` wide: its level's icon and the text
/// on one line (the whole text on hover). Returns whether it was clicked (opens the Console).
pub fn status(ui: &mut egui::Ui, e: &Entry, width: f32) -> bool {
    let fresh = e.at.elapsed().as_secs_f32() < FRESH_SECS;
    let colour = match (e.level, fresh) {
        (Level::Info, true) => theme::P.text,
        (Level::Info, false) => theme::P.text_weak,
        (l, _) => l.colour(),
    };
    let text = egui::RichText::new(format!("{}  {}", e.level.icon(), e.text)).color(colour);
    ui.scope(|ui| {
        ui.set_max_width(width);
        ui.add(egui::Label::new(text).truncate().sense(egui::Sense::click()))
            .on_hover_text(format!("{}  {}\nClick: open the Console", e.time, e.text))
            .on_hover_cursor(egui::CursorIcon::PointingHand)
            .help("messages")
            .clicked()
    })
    .inner
}

/// The Console pane: the messages with their time, newest last, and Clear.
pub fn pane(ui: &mut egui::Ui, log: &mut Log) {
    ui.horizontal(|ui| {
        let n = log.entries.len();
        ui.weak(if n == 1 { "1 message".to_string() } else { format!("{n} messages") });
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if ui
                .add_enabled(!log.entries.is_empty(), egui::Button::new("Clear"))
                .on_hover_text("Clear the list")
                .help("messages")
                .clicked()
            {
                log.clear();
            }
        });
    });
    ui.separator();
    if log.entries.is_empty() {
        ui.weak("No messages yet. What the app reports shows here, the latest also on the status bar.");
        return;
    }
    egui::ScrollArea::vertical().auto_shrink(false).stick_to_bottom(true).show(ui, |ui| {
        for e in log.entries() {
            ui.horizontal_top(|ui| {
                ui.label(egui::RichText::new(&e.time).monospace().color(theme::P.text_weak));
                ui.label(egui::RichText::new(e.level.icon()).color(e.level.colour()));
                let text = egui::RichText::new(&e.text);
                let text = if e.level == Level::Info { text } else { text.color(e.level.colour()) };
                ui.add(egui::Label::new(text).wrap());
            });
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn levels_from_the_text() {
        assert_eq!(Level::of("Could not save the settings: denied"), Level::Error);
        assert_eq!(Level::of("Can't swing this part: welded."), Level::Error);
        assert_eq!(Level::of("--select 12: no such part"), Level::Error);
        assert_eq!(Level::of("Still saving: try again in a moment."), Level::Warning);
        assert_eq!(Level::of("Nothing to save."), Level::Warning);
        assert_eq!(Level::of("No part data found (data/ folder); connectivity is disabled."), Level::Warning);
        assert_eq!(Level::of("Saved model.ldr"), Level::Info);
        assert_eq!(Level::of("Grid: 1 stud"), Level::Info);
    }

    #[test]
    fn keeps_the_last_ones() {
        let mut log = Log::default();
        for i in 0..KEEP + 10 {
            log.push_at("12:00:00".into(), Level::Info, &format!("m{i}"));
        }
        assert_eq!(log.entries().len(), KEEP);
        assert_eq!(log.entries().next().unwrap().text, "m10");
        assert_eq!(log.latest().unwrap().text, format!("m{}", KEEP + 9));
        log.clear();
        assert!(log.latest().is_none());
    }

    #[test]
    fn follows_the_message_once_each() {
        let mut log = Log::default();
        let a = Some("Saved a.ldr".to_string());
        log.follow(a.as_ref());
        log.follow(a.as_ref());
        assert_eq!(log.entries().len(), 1);
        log.follow(None);
        log.follow(a.as_ref());
        assert_eq!(log.entries().len(), 2);
        log.follow(Some(&"Could not save: full".to_string()));
        assert_eq!(log.latest().unwrap().level, Level::Error);
        assert_eq!(log.entries().len(), 3);
    }
}
