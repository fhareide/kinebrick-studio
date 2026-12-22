//! What a tutorial's video draws over the app (`docs/plans/tutorials.md` §4), only while one is
//! recorded: a cursor that travels to what an action points at and shows its clicks, the keys
//! pressed as keycaps, the step's caption as a lower third, and the title and end cards.
//!
//! Time is the recorded clock (`clip_record`), passed in as `now` (seconds), so every animation
//! plays at the video's speed however long a frame took to draw.

use crate::keymap::{Cmd, Keymap};
use crate::theme;
use egui::{Color32, FontId, Pos2, Rect, Stroke, pos2, vec2};

/// How long a keycap stays, and how long it takes to fade (seconds).
const BADGE_SECS: f64 = 1.6;
const BADGE_FADE: f64 = 0.35;
/// Keycaps shown at once (the oldest go first).
const BADGES_MAX: usize = 6;
/// A click's ripple: how long and how wide (seconds, points).
const RIPPLE_SECS: f64 = 0.45;
const RIPPLE_R: f32 = 26.0;
/// The cursor's travel: points a second, and the shortest and longest trip (seconds).
const TRAVEL_SPEED: f32 = 1400.0;
const TRAVEL_MIN: f64 = 0.3;
const TRAVEL_MAX: f64 = 0.75;
/// A card's time on screen and its fade (seconds).
pub const CARD_SECS: f64 = 2.6;
const CARD_FADE: f64 = 0.35;

/// The title card before the first step, or the end card after the last.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Card {
    Start,
    End,
}

/// What an action does with the pointer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Click {
    /// Only goes there (a hover).
    None,
    Single,
    Double,
}

#[derive(Default)]
pub struct Overlay {
    pub title: String,
    pub summary: String,
    pub caption: Option<String>,
    /// Where the cursor is (points); none until the first frame placed it.
    cursor: Option<Pos2>,
    /// A trip under way: from, to, start, length (seconds).
    travel: Option<(Pos2, Pos2, f64, f64)>,
    ripples: Vec<(Pos2, f64)>,
    badges: Vec<(String, f64)>,
    card: Option<(Card, f64)>,
    /// The labelled controls in the last frame and where they are (points), for `ui:`.
    widgets: Vec<(String, Rect)>,
    /// No cursor drawn (a showcase shot).
    no_cursor: bool,
}

fn smooth(t: f64) -> f32 {
    let t = t.clamp(0.0, 1.0) as f32;
    t * t * (3.0 - 2.0 * t)
}

impl Overlay {
    pub fn new(title: &str, summary: &str) -> Self {
        Self { title: title.to_string(), summary: summary.to_string(), ..Default::default() }
    }

    /// With `hide`, the cursor is never drawn.
    pub fn without_cursor(mut self, hide: bool) -> Self {
        self.no_cursor = hide;
        self
    }

    /// The cursor's place now (points).
    fn cursor_at(&self, now: f64) -> Option<Pos2> {
        match self.travel {
            Some((from, to, t0, len)) if now < t0 + len => Some(from.lerp(to, smooth((now - t0) / len))),
            Some((_, to, _, _)) => Some(to),
            None => self.cursor,
        }
    }

    /// Starts a trip to `to`; returns how long it takes (0 when already there).
    pub fn travel_to(&mut self, to: Pos2, now: f64, view: Rect) -> f64 {
        let from = self.cursor_at(now).unwrap_or(view.center());
        let d = from.distance(to);
        if d < 2.0 {
            self.cursor = Some(to);
            self.travel = None;
            return 0.0;
        }
        let len = (f64::from(d / TRAVEL_SPEED)).clamp(TRAVEL_MIN, TRAVEL_MAX);
        self.travel = Some((from, to, now, len));
        self.cursor = Some(to);
        len
    }

    /// The cursor clicks where it is.
    pub fn click(&mut self, kind: Click, now: f64) {
        let Some(at) = self.cursor else { return };
        match kind {
            Click::None => {}
            Click::Single => self.ripples.push((at, now)),
            Click::Double => {
                self.ripples.push((at, now));
                self.ripples.push((at, now + 0.12));
            }
        }
    }

    pub fn key(&mut self, label: String, now: f64) {
        self.badges.push((label, now));
        let n = self.badges.len();
        if n > BADGES_MAX {
            self.badges.drain(..n - BADGES_MAX);
        }
    }

    pub fn card(&mut self, card: Card, now: f64) {
        self.card = Some((card, now));
    }

    /// A labelled control's middle (points), from the last frame: the exact label first, then one
    /// that starts with it.
    pub fn widget(&self, label: &str) -> Option<Pos2> {
        self.widget_rect(label).map(|r| r.center())
    }

    /// The bounds of the control `widget` finds.
    pub fn widget_rect(&self, label: &str) -> Option<Rect> {
        let label = label.trim();
        let exact = self.widgets.iter().find(|(l, _)| l == label);
        let start = || self.widgets.iter().find(|(l, _)| l.starts_with(label));
        exact.or_else(start).map(|(_, r)| *r)
    }

    /// Reads the labelled controls out of a frame's AccessKit update.
    pub fn read_widgets(&mut self, out: &egui::PlatformOutput) {
        let Some(update) = &out.accesskit_update else { return };
        self.widgets = update
            .nodes
            .iter()
            .filter_map(|(_, n)| {
                let label = n.label().or_else(|| n.value())?.trim().to_string();
                let b = n.bounds()?;
                (!label.is_empty() && b.x1 > b.x0)
                    .then(|| (label, Rect::from_min_max(pos2(b.x0 as f32, b.y0 as f32), pos2(b.x1 as f32, b.y1 as f32))))
            })
            .collect();
    }

    /// Looks in `r` (the Tutorial editor's pane) last: a step's `ui:Simulate` is the app's
    /// Simulate, not a step the editor shows by that name.
    pub fn last_in(&mut self, r: egui::Rect) {
        self.widgets.sort_by_key(|(_, w)| r.contains_rect(*w));
    }

    /// Forgets the controls inside `r` (the guided tour's own card).
    pub fn drop_widgets_in(&mut self, r: Rect) {
        self.widgets.retain(|(_, w)| !r.contains_rect(*w));
    }

    /// Draws it all over the viewport `view` (points).
    pub fn draw(&mut self, ctx: &egui::Context, view: Rect, now: f64) {
        self.ripples.retain(|(_, t)| now - t < RIPPLE_SECS);
        self.badges.retain(|(_, t)| now - t < BADGE_SECS);
        let painter = ctx.layer_painter(egui::LayerId::new(egui::Order::Tooltip, egui::Id::unique("tutorial overlay")));
        self.draw_caption(&painter, view);
        self.draw_badges(&painter, view, now);
        for &(at, t) in &self.ripples {
            let k = ((now - t) / RIPPLE_SECS).clamp(0.0, 1.0) as f32;
            if now >= t {
                let a = ((1.0 - k) * 220.0) as u8;
                painter.circle_stroke(at, 6.0 + k * RIPPLE_R, Stroke::new(3.0, Color32::from_rgba_unmultiplied(255, 255, 255, a)));
                painter.circle_filled(at, 6.0 + k * RIPPLE_R * 0.5, Color32::from_rgba_unmultiplied(255, 255, 255, a / 4));
            }
        }
        if self.cursor.is_none() {
            self.cursor = Some(view.center());
        }
        if let Some(at) = self.cursor_at(now).filter(|_| !self.no_cursor) {
            draw_cursor(&painter, at);
        }
        self.draw_card(&painter, view, now);
    }

    /// The thumbnail's frame: no cursor, keys or caption; the view darkened toward the bottom and
    /// the title over it, inside the 16:9 part of `view` the thumbnail is cut from.
    pub fn draw_thumbnail(&self, ctx: &egui::Context, view: Rect) {
        let painter = ctx.layer_painter(egui::LayerId::new(egui::Order::Tooltip, egui::Id::unique("tutorial thumbnail")));
        let size = if view.width() * 9.0 > view.height() * 16.0 {
            vec2(view.height() * 16.0 / 9.0, view.height())
        } else {
            vec2(view.width(), view.width() * 9.0 / 16.0)
        };
        let cut = Rect::from_center_size(view.center(), size);
        // A shade from clear at 40% down to dark at the bottom.
        let top = cut.top() + cut.height() * 0.4;
        let mut mesh = egui::Mesh::default();
        let (clear, dark) = (Color32::from_black_alpha(0), Color32::from_black_alpha(225));
        for (p, c) in
            [(pos2(cut.left(), top), clear), (pos2(cut.right(), top), clear), (cut.right_bottom(), dark), (cut.left_bottom(), dark)]
        {
            mesh.colored_vertex(p, c);
        }
        mesh.add_triangle(0, 1, 2);
        mesh.add_triangle(0, 2, 3);
        painter.add(mesh);
        // "Kinebrick Studio: select, move and hide parts": the app small above, the rest big.
        let (kicker, big) = match self.title.split_once(": ") {
            Some((a, b)) => (a, b),
            None => ("Kinebrick Studio", self.title.as_str()),
        };
        let margin = cut.width() * 0.06;
        // It stands alone here: a capital first letter ("select, move" → "Select, move").
        let mut chars = big.chars();
        let big: String = chars.next().map(|c| c.to_uppercase().chain(chars).collect()).unwrap_or_default();
        let big = painter.layout(big, FontId::new(cut.height() * 0.11, theme::strong()), Color32::WHITE, cut.width() * 0.8);
        let kicker = painter.layout_no_wrap(kicker.to_uppercase(), FontId::new(cut.height() * 0.045, theme::strong()), theme::P.accent);
        let big_top = cut.bottom() - margin * 0.8 - big.size().y;
        let kicker_top = big_top - kicker.size().y - cut.height() * 0.02;
        painter.galley(pos2(cut.left() + margin, kicker_top), kicker, theme::P.accent);
        painter.galley(pos2(cut.left() + margin, big_top), big, Color32::WHITE);
    }

    fn draw_caption(&self, painter: &egui::Painter, view: Rect) {
        let Some(text) = self.caption.as_deref().filter(|t| !t.is_empty()) else { return };
        let galley = painter.layout_no_wrap(text.to_string(), FontId::new(26.0, theme::strong()), theme::P.overlay_label);
        let pad = vec2(18.0, 10.0);
        // Clear of the axes in the view's corner.
        let min = pos2(view.left() + 84.0, view.bottom() - 24.0 - galley.size().y - 2.0 * pad.y);
        let rect = Rect::from_min_size(min, galley.size() + 2.0 * pad);
        painter.rect(rect, 6.0, theme::P.overlay_bg, Stroke::new(1.0, theme::P.border), egui::StrokeKind::Inside);
        painter.galley(rect.min + pad, galley, theme::P.overlay_label);
    }

    fn draw_badges(&self, painter: &egui::Painter, view: Rect, now: f64) {
        let font = FontId::new(24.0, theme::strong());
        let caps: Vec<_> = self
            .badges
            .iter()
            .map(|(label, t)| {
                let fade = ((BADGE_SECS - (now - t)) / BADGE_FADE).clamp(0.0, 1.0) as f32;
                (painter.layout_no_wrap(label.clone(), font.clone(), theme::P.text), fade)
            })
            .collect();
        let pad = vec2(14.0, 8.0);
        let gap = 10.0;
        let width: f32 = caps.iter().map(|(g, _)| g.size().x + 2.0 * pad.x).sum::<f32>() + gap * caps.len().saturating_sub(1) as f32;
        let mut x = view.right() - 24.0 - width;
        for (g, fade) in caps {
            let size = g.size() + 2.0 * pad;
            let rect = Rect::from_min_size(pos2(x, view.bottom() - 24.0 - size.y), size);
            let a = |c: Color32| c.gamma_multiply(fade);
            // A keycap: a darker lip under the face.
            painter.rect_filled(rect.translate(vec2(0.0, 3.0)), 6.0, a(theme::P.border));
            painter.rect(rect, 6.0, a(theme::P.raised), Stroke::new(1.5, a(theme::P.border)), egui::StrokeKind::Inside);
            painter.galley(rect.min + pad, g, a(theme::P.text));
            x += size.x + gap;
        }
    }

    fn draw_card(&self, painter: &egui::Painter, view: Rect, now: f64) {
        let Some((card, t0)) = self.card else { return };
        let age = now - t0;
        if !(0.0..CARD_SECS).contains(&age) {
            return;
        }
        let fade = (age / CARD_FADE).min((CARD_SECS - age) / CARD_FADE).clamp(0.0, 1.0) as f32;
        painter.rect_filled(view, 0.0, Color32::from_black_alpha((215.0 * fade) as u8));
        // The title card has the summary under the title; the end card the title alone.
        let small = match card {
            Card::Start => self.summary.as_str(),
            Card::End => "",
        };
        let white = Color32::WHITE.gamma_multiply(fade);
        let centred = |text: &str, font: FontId, colour: Color32, width: f32| {
            let mut job = egui::text::LayoutJob::simple(text.to_string(), font, colour, width);
            job.halign = egui::Align::Center;
            painter.layout_job(job)
        };
        let title = centred(&self.title, FontId::new(44.0, theme::strong()), white, view.width() * 0.8);
        let sub = centred(small, FontId::proportional(22.0), Color32::from_gray(200).gamma_multiply(fade), view.width() * 0.6);
        let gap = if small.is_empty() { 0.0 } else { 18.0 };
        let h = title.size().y + gap + sub.size().y;
        let (cx, top) = (view.center().x, view.center().y - h / 2.0);
        let line_y = top + title.size().y + 9.0;
        painter.line_segment([pos2(cx - 40.0, line_y), pos2(cx + 40.0, line_y)], Stroke::new(3.0, theme::P.accent.gamma_multiply(fade)));
        // A centred job's rows sit around x = 0: it is drawn at the middle.
        let sub_top = top + title.size().y + gap;
        painter.galley(pos2(cx, top), title, white);
        painter.galley(pos2(cx, sub_top), sub, white);
    }
}

/// An arrow pointer with its tip at `at`: white with a dark edge, as a system cursor.
fn draw_cursor(painter: &egui::Painter, at: Pos2) {
    let s = 1.35;
    let pts: Vec<Pos2> = [(0.0, 0.0), (0.0, 17.0), (4.2, 13.2), (7.0, 19.6), (9.6, 18.5), (6.9, 12.3), (12.2, 12.3)]
        .iter()
        .map(|&(x, y)| at + vec2(x * s, y * s))
        .collect();
    let shadow: Vec<Pos2> = pts.iter().map(|p| *p + vec2(1.5, 2.0)).collect();
    painter.add(egui::Shape::convex_polygon(shadow, Color32::from_black_alpha(70), Stroke::NONE));
    // Not convex at the tail's notch: drawn as the head and the tail.
    let head = vec![pts[0], pts[1], pts[2], pts[5], pts[6]];
    let tail = vec![pts[2], pts[3], pts[4], pts[5]];
    for part in [head, tail] {
        painter.add(egui::Shape::convex_polygon(part, Color32::WHITE, Stroke::NONE));
    }
    let mut outline = pts.clone();
    outline.push(pts[0]);
    painter.add(egui::Shape::line(outline, Stroke::new(1.4, Color32::from_gray(20))));
}

/// The scripted verbs that stand for a keymap command, as the command's key would do it. The
/// video shows the command's key for them, and recording a step (`step_log`) writes the command's
/// key as its verb.
pub const CMD_VERBS: &[(&str, Cmd)] = &[
    ("g", Cmd::Grab),
    ("hide", Cmd::HideSelected),
    ("unhide", Cmd::ShowHidden),
    ("hide-others", Cmd::HideOthers),
    ("undo", Cmd::Undo),
    ("redo", Cmd::Redo),
    ("none", Cmd::SelectNone),
    ("links", Cmd::EditConnections),
    ("ask-submodel", Cmd::MakeSubmodel),
    ("release-submodel", Cmd::ReleaseSubmodel),
    ("play", Cmd::Play),
];

/// The keys a scripted action stands for, as the video shows them (the default keymap's).
pub fn keys_of(action: &str) -> Vec<String> {
    let keys = Keymap::default();
    let cmd = |c: Cmd| keys.label(c).into_iter().collect::<Vec<_>>();
    let (verb, arg) = action.split_once(':').unwrap_or((action, ""));
    if let Some((_, c)) = CMD_VERBS.iter().find(|(v, _)| *v == action) {
        return cmd(*c);
    }
    match (verb, arg) {
        ("leave", "") => cmd(Cmd::SelectNone),
        ("taxis", n) => ["X", "Y", "Z"].get(n.trim().parse::<usize>().unwrap_or(9)).map(|s| vec![s.to_string()]).unwrap_or_default(),
        ("ttype", v) | ("type", v) if !v.is_empty() => vec![v.to_string()],
        ("tkeep", "") => vec!["Enter".into()],
        ("press", k) if !k.is_empty() => vec![k.to_string()],
        _ => Vec::new(),
    }
}

/// How an action uses the pointer (where to is found by the caller).
pub fn click_of(action: &str) -> Click {
    let verb = action.split_once(':').map_or(action, |(v, _)| v);
    match verb {
        "select" | "click" | "shiftclick" | "ctrlclick" | "ui" | "chainclick" | "linkmenu" => Click::Single,
        "enter" | "dblclick" => Click::Double,
        _ => Click::None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn actions_show_their_keys() {
        assert_eq!(keys_of("g"), vec!["G".to_string()]);
        assert_eq!(keys_of("taxis:1"), vec!["Y".to_string()]);
        assert_eq!(keys_of("ttype:-16"), vec!["-16".to_string()]);
        assert_eq!(keys_of("hide-others"), vec!["Shift+H".to_string()]);
        assert_eq!(keys_of("press:Shift+L"), vec!["Shift+L".to_string()]);
        assert!(keys_of("select:5").is_empty());
        assert_eq!(click_of("enter:4"), Click::Double);
        assert_eq!(click_of("hover:3;4"), Click::None);
    }

    #[test]
    fn the_cursor_travels_and_arrives() {
        let mut o = Overlay::default();
        let view = Rect::from_min_size(Pos2::ZERO, vec2(1000.0, 600.0));
        let len = o.travel_to(pos2(100.0, 100.0), 0.0, view);
        assert!((TRAVEL_MIN..=TRAVEL_MAX).contains(&len));
        let mid = o.cursor_at(len / 2.0).unwrap();
        assert!(mid.x > 100.0 && mid.x < 500.0, "{mid:?}");
        assert_eq!(o.cursor_at(len + 0.01), Some(pos2(100.0, 100.0)));
        assert_eq!(o.travel_to(pos2(100.5, 100.0), 1.0, view), 0.0, "already there");
    }
}
