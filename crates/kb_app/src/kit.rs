//! The pane kit: the widgets the side panes are built from (plan `pane-kit.md`, mockups in
//! Claude Design, signed off 2026-11-07). Colours, sizes, spacing and radii are the tokens in
//! `theme.rs`; icons are Phosphor (`icon`).
//!
//! Most pieces are single egui widgets that paint themselves. Three are layouts, and those use
//! taffy (`egui_taffy`): the property grid ([`props`]), toolbars ([`bar`]) and wrapping chips
//! ([`chips`]). Long lists never go into taffy: rows are plain widgets in the pane's scroll area.
//! `KB_PLAIN_LAYOUT=1` lays the three out with plain egui instead, to compare frame times.

use crate::theme::{self, P, radius, size, space};
use egui::{Align, Color32, CornerRadius, FontFamily, FontId, Layout, Response, Sense, Stroke, StrokeKind, Ui, Vec2, pos2, vec2};
use egui_taffy::taffy::prelude::{auto, fr, length, minmax, percent};
use egui_taffy::{TuiBuilderLogic, taffy, tui};
use std::sync::atomic::{AtomicBool, Ordering};

/// Phosphor icons (regular) the panes use.
pub mod icon {
    pub const TRASH: &str = "\u{E4A6}";
    pub const COPY: &str = "\u{E1CA}";
    pub const DUPLICATE: &str = "\u{ED4A}";
    pub const EYE: &str = "\u{E220}";
    pub const CUBE: &str = "\u{E1DA}";
    pub const MORE: &str = "\u{E1FE}";
    pub const WARNING: &str = "\u{E4E0}";
    pub const ERROR: &str = "\u{E4E2}";
    pub const INFO: &str = "\u{E2CE}";
    pub const PULSE: &str = "\u{E000}";
    pub const CHECK: &str = "\u{E182}";
    pub const CHECK_CIRCLE: &str = "\u{E184}";
    pub const PLAY: &str = "\u{E3D0}";
    pub const SEARCH: &str = "\u{E30C}";
    pub const UNDO: &str = "\u{E038}";
    pub const CODE: &str = "\u{E1BC}";
    pub const LINK: &str = "\u{E2E2}";
    pub const LINK_SIMPLE: &str = "\u{E2E6}";
    pub const EYE_SLASH: &str = "\u{E224}";
    pub const CARET_RIGHT: &str = "\u{E13A}";
    pub const CARET_DOWN: &str = "\u{E136}";
    pub const PLUS: &str = "\u{E3D4}";
    pub const X: &str = "\u{E4F6}";
    pub const ANCHOR: &str = "\u{E5D8}";
    pub const FILE_PLUS: &str = "\u{E236}";
    pub const FOLDER_OPEN: &str = "\u{E256}";
    pub const FLOPPY_DISK: &str = "\u{E248}";
    pub const REDO: &str = "\u{E036}";
    pub const GEAR: &str = "\u{E272}";
    pub const RECENT: &str = "\u{E1A0}";
    pub const DIFF: &str = "\u{E27C}";
    pub const KEYBOARD: &str = "\u{E2D8}";
    pub const BOOK: &str = "\u{E0E6}";
    pub const BUG: &str = "\u{E5F4}";
    pub const ZOOM_IN: &str = "\u{E310}";
    pub const ZOOM_OUT: &str = "\u{E30E}";
    pub const FRAME: &str = "\u{E626}";
    pub const DRIVE: &str = "\u{E9AC}";
    pub const IMAGE: &str = "\u{E2CA}";
    pub const EXPORT: &str = "\u{EAF0}";
    pub const APPEND: &str = "\u{E61E}";
    pub const LAYOUT: &str = "\u{E464}";
    pub const RECORD: &str = "\u{E3EE}";
    pub const STOP: &str = "\u{E46C}";
    pub const ARROW_UP: &str = "\u{E08E}";
    pub const ARROW_DOWN: &str = "\u{E03E}";
    pub const ARROW_RIGHT: &str = "\u{E06C}";
    pub const VIDEO_CAMERA: &str = "\u{E4DA}";
    pub const SLIDERS: &str = "\u{E434}";
    pub const PALETTE: &str = "\u{E6C8}";
    pub const HAMMER: &str = "\u{E80E}";
    pub const BOOKS: &str = "\u{E758}";
    pub const DATABASE: &str = "\u{E1DE}";
    pub const ROBOT: &str = "\u{E762}";
}

static PLAIN: AtomicBool = AtomicBool::new(false);

/// Reads `KB_PLAIN_LAYOUT` (1: the layouts use plain egui, not taffy). Called once at start.
pub fn init() {
    PLAIN.store(std::env::var("KB_PLAIN_LAYOUT").is_ok_and(|v| v == "1"), Ordering::Relaxed);
}

/// The layouts use plain egui (for measuring what taffy costs).
pub fn plain_layout() -> bool {
    PLAIN.load(Ordering::Relaxed)
}

pub(crate) fn font(sz: f32) -> FontId {
    FontId::proportional(sz)
}

pub(crate) fn strong(sz: f32) -> FontId {
    FontId::new(sz, theme::strong())
}

pub(crate) fn mono(sz: f32) -> FontId {
    FontId::new(sz, FontFamily::Monospace)
}

/// Faded when the widget's ui is disabled.
fn on(ui: &Ui, c: Color32) -> Color32 {
    if ui.is_enabled() { c } else { c.gamma_multiply(0.45) }
}

// ---------------------------------------------------------------------------------------------
// Text blocks

/// A pane's title: the name (wrapping), a grey line under it, and `right` (icon buttons) beside.
pub fn title(ui: &mut Ui, name: &str, sub: &str, right: impl FnOnce(&mut Ui)) {
    // A little air above it (under the pane's tabs) and between its two lines.
    ui.add_space(space::L);
    ui.horizontal_top(|ui| {
        ui.with_layout(Layout::right_to_left(Align::Min), |ui| {
            right(ui);
            ui.with_layout(Layout::top_down(Align::Min), |ui| {
                ui.spacing_mut().item_spacing.y = space::S;
                ui.add(egui::Label::new(egui::RichText::new(name).font(strong(size::TITLE))).wrap());
                if !sub.is_empty() {
                    ui.add(egui::Label::new(egui::RichText::new(sub).size(size::SMALL).color(P.text_weak)).wrap());
                }
            });
        });
    });
}

/// A card's heading, with an optional coloured dot before it.
pub fn heading(ui: &mut Ui, dot: Option<Dot>, text: &str) {
    ui.horizontal(|ui| {
        if let Some(d) = dot {
            let (r, _) = ui.allocate_exact_size(vec2(8.0, 8.0), Sense::hover());
            d.paint(ui, r.center(), 1.0);
        }
        ui.add(egui::Label::new(egui::RichText::new(text).font(strong(size::HEADING))).wrap());
    });
}

/// A section header: CAPITALS in grey, an optional count after it, and `right` at the far end.
pub fn section(ui: &mut Ui, text: &str, count: Option<&str>, right: impl FnOnce(&mut Ui)) -> Response {
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = space::M;
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            right(ui);
            ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
                // A long title is cut short; its count stays.
                let n = count.map(|n| egui::RichText::new(format!("· {n}")).size(size::CAPS).color(P.text_weak));
                let nw = n.as_ref().map_or(0.0, |n| {
                    let g = egui::WidgetText::from(n.clone()).into_galley(
                        ui,
                        Some(egui::TextWrapMode::Extend),
                        f32::INFINITY,
                        egui::TextStyle::Body,
                    );
                    g.size().x + space::M
                });
                let title = egui::RichText::new(text.to_uppercase()).font(strong(size::CAPS)).color(P.text_weak).extra_letter_spacing(0.6);
                let head = ui
                    .allocate_ui_with_layout(
                        vec2((ui.available_width() - nw).max(20.0), 16.0),
                        Layout::left_to_right(Align::Center),
                        |ui| ui.add(egui::Label::new(title).truncate()),
                    )
                    .inner;
                if let Some(n) = n {
                    ui.label(n);
                }
                head
            })
            .inner
        })
        .inner
    })
    .inner
}

/// Plain body text that wraps, in a colour.
pub fn text(ui: &mut Ui, s: impl Into<String>, colour: Color32) -> Response {
    ui.add(egui::Label::new(egui::RichText::new(s.into()).color(colour)).wrap())
}

/// A short grey line (12 pt) with an optional icon before it.
pub fn hint(ui: &mut Ui, ic: Option<&str>, s: &str) -> Response {
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = space::M;
        if let Some(i) = ic {
            ui.label(egui::RichText::new(i).size(14.0).color(P.text_weak));
        }
        ui.add(egui::Label::new(egui::RichText::new(s).size(size::LABEL).color(P.text_weak)).wrap())
    })
    .inner
}

/// A hint at the foot of a pane, under a line.
pub fn footer(ui: &mut Ui, ic: Option<&str>, s: &str) {
    ui.add_space(space::S);
    ui.separator();
    hint(ui, ic, s);
}

/// The empty state: a faint icon, a line saying what to do, and a grey line under it.
pub fn empty(ui: &mut Ui, ic: &str, what: &str, more: &str) {
    ui.add_space(space::XXL);
    ui.vertical_centered(|ui| {
        ui.spacing_mut().item_spacing.y = space::M;
        ui.label(egui::RichText::new(ic).size(28.0).color(P.text_faint));
        ui.label(egui::RichText::new(what).strong());
        if !more.is_empty() {
            ui.add(egui::Label::new(egui::RichText::new(more).size(12.5).color(P.text_weak)).wrap());
        }
    });
    ui.add_space(space::XXL);
}

/// Monospace lines on a sunken plate (developer details).
pub fn dev_block(ui: &mut Ui, lines: &[String]) {
    egui::Frame::new()
        .fill(P.sunken)
        .stroke(Stroke::new(1.0, P.border_weak))
        .corner_radius(radius::NOTE)
        .inner_margin(egui::Margin::symmetric(10, 8))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.spacing_mut().item_spacing.y = 0.0;
            for l in lines {
                ui.add(egui::Label::new(egui::RichText::new(l).font(mono(11.0)).color(P.text_weak)).wrap());
            }
        });
}

// ---------------------------------------------------------------------------------------------
// Containers

/// A card: card fill, a weak border (the accent's dim green when selected), padding 12 × 10.
pub fn card<R>(ui: &mut Ui, selected: bool, add: impl FnOnce(&mut Ui) -> R) -> egui::InnerResponse<R> {
    egui::Frame::new()
        .fill(P.card)
        .stroke(Stroke::new(1.0, if selected { P.accent_dim } else { P.border_weak }))
        .corner_radius(radius::CARD)
        .inner_margin(egui::Margin::symmetric(12, 10))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.spacing_mut().item_spacing.y = space::L;
            add(ui)
        })
}

/// A fold's tick box.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tick {
    /// No box: the fold only opens and closes.
    None,
    On,
    Off,
    /// Shown ticked or not, and not to be changed here (the tip says why).
    Locked(bool),
}

/// A fold: a card with a header that opens and closes it, and a tick box in the header that
/// switches what it is about on and off. The header says what holds now (`summary`), so a closed
/// fold still reads; `tag` marks a value set by hand.
pub struct Fold<'a> {
    id: egui::Id,
    title: &'a str,
    summary: &'a str,
    tick: Tick,
    tip: &'a str,
    dot: Option<Dot>,
    tag: Option<&'a str>,
    open: bool,
    /// The help topic its header shows on hover, and F1 opens.
    topic: Option<&'a str>,
}

/// Opens the fold made with `id_salt`, and brings it into sight the next time it is drawn.
pub fn open_fold(ctx: &egui::Context, id_salt: impl std::hash::Hash + std::fmt::Debug) {
    let id = egui::Id::unique(("fold", id_salt));
    ctx.data_mut(|d| {
        d.insert_temp(id, true);
        d.insert_temp(id.with("reveal"), true);
    });
}

/// What a fold's header did this frame.
pub struct FoldResp {
    /// The tick box was clicked: what it is now.
    pub ticked: Option<bool>,
    pub header: Response,
    /// Whether it is open, and what names it.
    pub open: bool,
    pub id: egui::Id,
}

impl<'a> Fold<'a> {
    pub fn new(id_salt: impl std::hash::Hash + std::fmt::Debug, title: &'a str) -> Self {
        Self {
            id: egui::Id::unique(("fold", id_salt)),
            title,
            summary: "",
            tick: Tick::None,
            tip: "",
            dot: None,
            tag: None,
            open: false,
            topic: None,
        }
    }

    pub fn summary(mut self, s: &'a str) -> Self {
        self.summary = s;
        self
    }

    /// The tick box, and what hovering it says.
    pub fn tick(mut self, t: Tick, tip: &'a str) -> Self {
        self.tick = t;
        self.tip = tip;
        self
    }

    pub fn dot(mut self, d: Dot) -> Self {
        self.dot = Some(d);
        self
    }

    pub fn tag(mut self, t: Option<&'a str>) -> Self {
        self.tag = t;
        self
    }

    /// The help topic for its header ([`crate::help::HelpExt`]).
    /// Open the first time it is drawn (a click closes it as usual).
    pub fn open(mut self) -> Self {
        self.open = true;
        self
    }

    pub fn topic(mut self, t: &'a str) -> Self {
        self.topic = Some(t);
        self
    }

    pub fn show(self, ui: &mut Ui, body: impl FnOnce(&mut Ui)) -> FoldResp {
        let mut open = ui.data(|d| d.get_temp::<bool>(self.id)).unwrap_or(self.open);
        let mut ticked = None;
        let on = !matches!(self.tick, Tick::Off | Tick::Locked(false));
        let header = egui::Frame::new()
            .fill(P.card)
            .stroke(Stroke::new(1.0, P.border_weak))
            .corner_radius(radius::CARD)
            .show(ui, |ui| {
                let w = ui.available_width();
                ui.set_width(w);
                ui.spacing_mut().item_spacing.y = 0.0;
                let (rect, header) = ui.allocate_exact_size(vec2(w, 30.0), Sense::click());
                let header = match self.topic {
                    Some(t) => crate::help::HelpExt::help(header, t),
                    None => header,
                };
                header.widget_info(|| egui::WidgetInfo::selected(egui::Role::Button, ui.is_enabled(), open, self.title));
                if ui.data_mut(|d| d.remove_temp::<bool>(self.id.with("reveal"))).is_some() {
                    header.scroll_to_me(Some(Align::TOP));
                }
                let mid = rect.center().y;
                let mut x = rect.left() + 10.0;
                let caret = pos2(x + 5.0, mid);
                x += 10.0 + space::M;
                // The tick box, over the header: a click on it does not open the fold.
                let box_rect = egui::Rect::from_center_size(pos2(x + 7.0, mid), vec2(14.0, 14.0));
                let tick = (self.tick != Tick::None).then(|| {
                    let r = ui.interact(box_rect.expand(4.0), self.id.with("tick"), Sense::click());
                    x += 14.0 + space::L;
                    if self.tip.is_empty() { r } else { r.on_hover_text(self.tip) }
                });
                if let Some(t) = &tick
                    && t.clicked()
                {
                    match self.tick {
                        Tick::On => ticked = Some(false),
                        Tick::Off => ticked = Some(true),
                        Tick::None | Tick::Locked(_) => {}
                    }
                } else if header.clicked() {
                    open = !open;
                    ui.data_mut(|d| d.insert_temp(self.id, open));
                }
                if ui.is_rect_visible(rect) {
                    let p = ui.painter();
                    if header.hovered() || tick.as_ref().is_some_and(|t| t.hovered()) {
                        p.rect_filled(rect.shrink(1.0), radius::CARD, P.raised);
                    }
                    p.text(
                        caret,
                        egui::Align2::CENTER_CENTER,
                        if open { icon::CARET_DOWN } else { icon::CARET_RIGHT },
                        font(12.0),
                        P.text_weak,
                    );
                    if let Some(t) = &tick {
                        let locked = matches!(self.tick, Tick::Locked(_));
                        let line = match (locked, t.hovered()) {
                            (true, _) => P.border,
                            (false, true) => P.text,
                            (false, false) => P.text_faint,
                        };
                        if on {
                            let fill = if locked { P.accent_dim } else { P.accent };
                            p.rect_filled(box_rect, radius::TAG, fill);
                            p.text(box_rect.center(), egui::Align2::CENTER_CENTER, icon::CHECK, font(11.0), P.on_accent);
                        } else {
                            p.rect_stroke(box_rect, radius::TAG, Stroke::new(1.5, line), StrokeKind::Inside);
                        }
                    }
                    if let Some(d) = self.dot {
                        d.paint(ui, pos2(x + 4.0, mid), if on { 1.0 } else { 0.5 });
                        x += 8.0 + space::M;
                    }
                    let p = ui.painter();
                    let title = p.layout_no_wrap(self.title.to_owned(), strong(size::BODY), if on { P.text } else { P.text_weak });
                    let title_w = title.size().x;
                    p.galley(pos2(x, mid - title.size().y / 2.0), title, P.text);
                    x += title_w + space::L;
                    // From the right: the tag, then what holds now, cut to what is left.
                    let mut right = rect.right() - 10.0;
                    if let Some(t) = self.tag {
                        let g = p.layout_no_wrap(t.to_owned(), font(11.0), P.accent);
                        let r = egui::Rect::from_min_size(pos2(right - g.size().x - 12.0, mid - 8.0), vec2(g.size().x + 12.0, 16.0));
                        p.rect_filled(r, radius::TAG, P.accent_bg);
                        p.galley(pos2(r.left() + 6.0, mid - g.size().y / 2.0), g, P.accent);
                        right = r.left() - space::M;
                    }
                    if !self.summary.is_empty() && right - x > 24.0 {
                        let g = one_line(ui, self.summary, font(size::LABEL), P.text_weak, right - x);
                        ui.painter().galley(pos2(right - g.size().x, mid - g.size().y / 2.0), g, P.text_weak);
                    }
                }
                if open {
                    let (line, _) = ui.allocate_exact_size(vec2(w, 1.0), Sense::hover());
                    ui.painter().rect_filled(line, 0.0, P.border_weak);
                    egui::Frame::new().inner_margin(egui::Margin::symmetric(12, 10)).show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        ui.spacing_mut().item_spacing.y = space::L;
                        body(ui);
                    });
                }
                header
            })
            .inner;
        let header = if one_line(ui, self.summary, font(size::LABEL), P.text_weak, 1.0e4).size().x > header.rect.width() * 0.5 {
            header.on_hover_text(self.summary)
        } else {
            header
        };
        FoldResp { ticked, header, open, id: self.id }
    }
}

/// How a note, chip or tag is coloured.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tone {
    Plain,
    Ok,
    Warn,
    Error,
}

impl Tone {
    /// (fill, line, text, icon)
    fn colours(self) -> (Color32, Color32, Color32, Color32) {
        match self {
            Tone::Plain => (P.raised, P.border, P.text, P.text_weak),
            Tone::Ok => (P.ok_bg, P.ok_line, Color32::from_rgb(0xc8, 0xec, 0xc8), P.ok),
            Tone::Warn => (P.warn_bg, P.warn_line, Color32::from_rgb(0xf2, 0xd7, 0x9b), P.warn),
            Tone::Error => (P.error_bg, P.error_line, Color32::from_rgb(0xff, 0xc4, 0xbd), P.error),
        }
    }

    fn icon(self) -> &'static str {
        match self {
            Tone::Plain => icon::INFO,
            Tone::Ok => icon::CHECK,
            Tone::Warn => icon::WARNING,
            Tone::Error => icon::ERROR,
        }
    }
}

/// A note: a tinted plate with an icon and wrapping text, and an optional action at its end (a
/// small ghost button, such as Undo). Returns the note and the action.
pub fn note(ui: &mut Ui, tone: Tone, s: &str, action: Option<&str>) -> (Response, Option<Response>) {
    let (fill, line, text, ic) = tone.colours();
    let inner = egui::Frame::new()
        .fill(fill)
        .stroke(Stroke::new(1.0, line))
        .corner_radius(radius::NOTE)
        .inner_margin(egui::Margin::symmetric(10, 7))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.with_layout(Layout::right_to_left(Align::Min), |ui| {
                let act = action.map(|a| ui.add(Btn::ghost(a).small()));
                ui.with_layout(Layout::left_to_right(Align::Min), |ui| {
                    ui.spacing_mut().item_spacing.x = space::L;
                    ui.label(egui::RichText::new(tone.icon()).size(15.0).color(ic));
                    ui.add(egui::Label::new(egui::RichText::new(s).size(12.5).color(text)).wrap());
                });
                act
            })
            .inner
        });
    (inner.response, inner.inner)
}

// ---------------------------------------------------------------------------------------------
// Buttons

/// What a [`Btn`] looks like.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Look {
    /// Lime fill: at most one in a pane section.
    Primary,
    Secondary,
    /// No fill until hovered.
    Ghost,
    /// A ghost in red (Remove).
    Danger,
}

/// A button: primary, secondary, ghost or danger, with an optional icon before the text and a key
/// after it. `selected` makes it a toggle that is on.
#[derive(Debug, Clone)]
pub struct Btn<'a> {
    text: &'a str,
    look: Look,
    icon: Option<&'a str>,
    key: Option<&'a str>,
    small: bool,
    selected: bool,
}

impl<'a> Btn<'a> {
    fn new(text: &'a str, look: Look) -> Self {
        Self { text, look, icon: None, key: None, small: false, selected: false }
    }

    pub fn primary(text: &'a str) -> Self {
        Self::new(text, Look::Primary)
    }

    pub fn secondary(text: &'a str) -> Self {
        Self::new(text, Look::Secondary)
    }

    pub fn ghost(text: &'a str) -> Self {
        Self::new(text, Look::Ghost)
    }

    pub fn danger(text: &'a str) -> Self {
        Self::new(text, Look::Danger)
    }

    /// A toggle: secondary at rest, the accent's green when on.
    pub fn toggle(text: &'a str, on: bool) -> Self {
        Self { selected: on, ..Self::new(text, Look::Secondary) }
    }

    pub fn icon(mut self, i: &'a str) -> Self {
        self.icon = Some(i);
        self
    }

    pub fn key(mut self, k: &'a str) -> Self {
        self.key = Some(k);
        self
    }

    /// 24 points tall instead of 28.
    pub fn small(mut self) -> Self {
        self.small = true;
        self
    }
}

impl egui::Widget for Btn<'_> {
    fn ui(self, ui: &mut Ui) -> Response {
        let (h, pad) = match (self.small, self.look) {
            (true, Look::Ghost | Look::Danger) => (24.0, 6.0),
            (true, _) => (24.0, 10.0),
            (false, Look::Ghost | Look::Danger) => (28.0, 8.0),
            (false, _) => (28.0, 12.0),
        };
        let sz = if self.small { 12.5 } else { size::BODY };
        let f = if self.look == Look::Primary { strong(sz) } else { font(sz) };
        let painter = ui.painter();
        let text = painter.layout_no_wrap(self.text.to_owned(), f, Color32::PLACEHOLDER);
        let ic = self.icon.map(|i| painter.layout_no_wrap(i.to_owned(), font(15.0), Color32::PLACEHOLDER));
        let key = self.key.map(|k| painter.layout_no_wrap(k.to_owned(), mono(10.5), Color32::PLACEHOLDER));
        let gap = space::M;
        let mut w = 2.0 * pad + text.size().x;
        if let Some(i) = &ic {
            w += i.size().x + gap;
        }
        if let Some(k) = &key {
            w += k.size().x + 8.0 + gap;
        }
        let (rect, resp) = ui.allocate_exact_size(vec2(w, h), Sense::click());
        resp.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, ui.is_enabled(), self.text));
        if !ui.is_rect_visible(rect) {
            return resp;
        }
        let hot = resp.hovered() && ui.is_enabled();
        let down = resp.is_pointer_button_down_on();
        let (fill, line, fg) = match self.look {
            _ if self.selected => (P.accent_bg, P.accent_dim, P.accent_hover),
            Look::Primary if down => (Color32::from_rgb(0xa3, 0xdb, 0x42), Color32::TRANSPARENT, P.on_accent),
            Look::Primary if hot => (P.accent_hover, Color32::TRANSPARENT, P.on_accent),
            Look::Primary => (P.accent, Color32::TRANSPARENT, P.on_accent),
            Look::Secondary if down => (P.accent_bg, P.accent, P.text),
            Look::Secondary if hot => (P.raised_hover, Color32::from_rgb(0x4a, 0x4a, 0x4a), P.text),
            Look::Secondary => (P.raised, P.border, P.text),
            Look::Ghost if hot => (P.raised, Color32::TRANSPARENT, Color32::WHITE),
            Look::Ghost => (Color32::TRANSPARENT, Color32::TRANSPARENT, Color32::from_rgb(0xd3, 0xd3, 0xcd)),
            Look::Danger if hot => (P.raised, Color32::TRANSPARENT, P.error),
            Look::Danger => (Color32::TRANSPARENT, Color32::TRANSPARENT, Color32::from_rgb(0xff, 0x8a, 0x7e)),
        };
        let (fill, line, fg) = (on(ui, fill), on(ui, line), on(ui, fg));
        let p = ui.painter();
        p.rect(rect, radius::CONTROL, fill, Stroke::new(1.0, line), StrokeKind::Inside);
        let mut x = rect.left() + pad;
        let mid = rect.center().y;
        if let Some(i) = ic {
            let iw = i.size().x;
            p.galley(pos2(x, mid - i.size().y / 2.0), i, fg);
            x += iw + gap;
        }
        let tw = text.size().x;
        p.galley(pos2(x, mid - text.size().y / 2.0), text, fg);
        x += tw + gap;
        if let Some(k) = key {
            let r = egui::Rect::from_min_size(pos2(x, mid - 8.0), vec2(k.size().x + 8.0, 16.0));
            let (kl, kt) = if self.look == Look::Primary {
                (Color32::from_rgb(0x5f, 0x7f, 0x25), Color32::from_rgb(0x2b, 0x3a, 0x10))
            } else {
                (Color32::from_rgb(0x4a, 0x4a, 0x4a), P.text_weak)
            };
            p.rect_stroke(r, radius::TAG, Stroke::new(1.0, on(ui, kl)), StrokeKind::Inside);
            p.galley(pos2(r.left() + 4.0, mid - k.size().y / 2.0), k, on(ui, kt));
        }
        resp
    }
}

/// A square icon button (28 points) with a tooltip.
#[derive(Debug, Clone, Copy)]
pub struct IconBtn<'a> {
    icon: &'a str,
    tip: &'a str,
    danger: bool,
}

impl<'a> IconBtn<'a> {
    pub fn new(icon: &'a str, tip: &'a str) -> Self {
        Self { icon, tip, danger: false }
    }

    /// Red when hovered (Delete).
    pub fn danger(mut self) -> Self {
        self.danger = true;
        self
    }
}

impl egui::Widget for IconBtn<'_> {
    fn ui(self, ui: &mut Ui) -> Response {
        let (rect, resp) = ui.allocate_exact_size(Vec2::splat(28.0), Sense::click());
        resp.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, ui.is_enabled(), self.tip));
        if ui.is_rect_visible(rect) {
            let hot = resp.hovered() && ui.is_enabled();
            let (fill, fg) = match () {
                _ if !ui.is_enabled() => (Color32::TRANSPARENT, Color32::from_rgb(0x55, 0x55, 0x4f)),
                _ if hot && self.danger => (P.raised, P.error),
                _ if hot => (P.raised, Color32::WHITE),
                _ => (Color32::TRANSPARENT, P.icon),
            };
            ui.painter().rect_filled(rect, radius::CONTROL, fill);
            ui.painter().text(rect.center(), egui::Align2::CENTER_CENTER, self.icon, font(16.0), fg);
        }
        resp.on_hover_text(self.tip)
    }
}

// ---------------------------------------------------------------------------------------------
// Dots, chips, segmented controls

/// A list dot: filled in a kind's colour, or a ring (a removed link).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Dot {
    Fill(Color32),
    Ring(Color32),
}

impl Dot {
    fn paint(self, ui: &Ui, c: egui::Pos2, alpha: f32) {
        match self {
            Dot::Fill(col) => {
                ui.painter().circle_filled(c, 4.0, col.gamma_multiply(alpha));
            }
            Dot::Ring(col) => {
                ui.painter().circle_stroke(c, 3.25, Stroke::new(1.5, col.gamma_multiply(alpha)));
            }
        }
    }
}

/// A chip: a pill with an optional dot. A filter chip turns off (grey) and back on; a status chip
/// is tinted ok or warn and is not clicked.
#[derive(Debug, Clone)]
pub struct Chip {
    pub text: String,
    pub dot: Option<Dot>,
    pub on: bool,
    pub tone: Tone,
    pub tip: Option<String>,
    /// Says something rather than filters: not clicked.
    pub passive: bool,
}

impl Chip {
    /// A filter, on or off.
    pub fn filter(text: impl Into<String>, dot: Option<Dot>, on: bool) -> Self {
        Self { text: text.into(), dot, on, tone: Tone::Plain, tip: None, passive: false }
    }

    /// A status: tinted, not a control.
    pub fn status(text: impl Into<String>, tone: Tone) -> Self {
        let dot = match tone {
            Tone::Ok => Some(Dot::Fill(P.ok)),
            Tone::Warn => Some(Dot::Fill(P.warn)),
            Tone::Error => Some(Dot::Fill(P.error)),
            Tone::Plain => None,
        };
        Self { text: text.into(), dot, on: true, tone, tip: None, passive: true }
    }

    pub fn tip(mut self, t: impl Into<String>) -> Self {
        self.tip = Some(t.into());
        self
    }
}

impl egui::Widget for &Chip {
    fn ui(self, ui: &mut Ui) -> Response {
        let colour = match self.tone {
            Tone::Plain if !self.on => P.text_weak,
            Tone::Plain => P.text,
            Tone::Ok => P.ok,
            Tone::Warn => P.warn,
            Tone::Error => P.error,
        };
        let g = ui.painter().layout_no_wrap(self.text.clone(), font(size::LABEL), colour);
        let dot_w = if self.dot.is_some() { 8.0 + 5.0 } else { 0.0 };
        let sense = if self.passive { Sense::hover() } else { Sense::click() };
        let (rect, resp) = ui.allocate_exact_size(vec2(16.0 + dot_w + g.size().x, 22.0), sense);
        if ui.is_rect_visible(rect) {
            let (fill, line) = match self.tone {
                Tone::Ok => (P.ok_bg, P.ok_line),
                Tone::Warn => (P.warn_bg, P.warn_line),
                Tone::Error => (P.error_bg, P.error_line),
                Tone::Plain if resp.hovered() && sense.senses_click() => (P.raised, P.border),
                Tone::Plain if self.on => (Color32::TRANSPARENT, P.border),
                Tone::Plain => (Color32::TRANSPARENT, Color32::from_rgb(0x2c, 0x2c, 0x2c)),
            };
            ui.painter().rect(rect, CornerRadius::same(11), fill, Stroke::new(1.0, line), StrokeKind::Inside);
            let mut x = rect.left() + 8.0;
            if let Some(d) = self.dot {
                d.paint(ui, pos2(x + 4.0, rect.center().y), if self.on { 1.0 } else { 0.35 });
                x += dot_w;
            }
            ui.painter().galley(pos2(x, rect.center().y - g.size().y / 2.0), g, colour);
        }
        match &self.tip {
            Some(t) => resp.on_hover_text(t),
            None => resp,
        }
    }
}

/// A segmented control: one of `options` chosen, each with an optional warn badge (a count).
/// `fill` stretches it across the pane (the tab strip); otherwise each part fits its text.
/// Returns the option clicked.
pub fn segmented(
    ui: &mut Ui,
    id_salt: impl std::hash::Hash + std::fmt::Debug,
    options: &[(&str, Option<String>)],
    chosen: usize,
    fill: bool,
) -> Option<usize> {
    let h = if fill { 24.0 } else { 22.0 };
    let sz = if fill { 12.5 } else { size::LABEL };
    let id = ui.scope_id().with(id_salt);
    let texts: Vec<_> = options
        .iter()
        .map(|(t, b)| {
            let g = ui.painter().layout_no_wrap((*t).to_owned(), font(sz), Color32::PLACEHOLDER);
            let badge = b.as_ref().map(|b| ui.painter().layout_no_wrap(b.clone(), strong(10.5), P.warn));
            (g, badge)
        })
        .collect();
    let natural: Vec<f32> = texts.iter().map(|(g, b)| g.size().x + 20.0 + b.as_ref().map_or(0.0, |b| b.size().x + 15.0)).collect();
    let inner_w = if fill { ui.available_width() - 4.0 } else { natural.iter().sum::<f32>() + 2.0 * (options.len() as f32 - 1.0) };
    let (outer, _) = ui.allocate_exact_size(vec2(inner_w + 4.0, h + 4.0), Sense::hover());
    ui.painter().rect(outer, radius::NOTE, P.sunken, Stroke::new(1.0, P.border_weak), StrokeKind::Inside);
    let each = (inner_w - 2.0 * (options.len() as f32 - 1.0)) / options.len() as f32;
    let mut x = outer.left() + 2.0;
    let mut clicked = None;
    for (i, (g, badge)) in texts.into_iter().enumerate() {
        let w = if fill { each } else { natural[i] };
        let r = egui::Rect::from_min_size(pos2(x, outer.top() + 2.0), vec2(w, h));
        let resp = ui.interact(r, id.with(i), Sense::click());
        resp.widget_info(|| egui::WidgetInfo::selected(egui::Role::Tab, ui.is_enabled(), i == chosen, options[i].0));
        let (bg, fg) = match () {
            _ if i == chosen => (P.raised_hover, P.text),
            _ if resp.hovered() => (Color32::from_rgb(0x23, 0x23, 0x23), Color32::from_rgb(0xd3, 0xd3, 0xcd)),
            _ => (Color32::TRANSPARENT, P.text_weak),
        };
        ui.painter().rect_filled(r, radius::TAG, on(ui, bg));
        let bw = badge.as_ref().map_or(0.0, |b| b.size().x + 15.0);
        let tx = r.center().x - (g.size().x + bw) / 2.0;
        let gw = g.size().x;
        ui.painter().galley(pos2(tx, r.center().y - g.size().y / 2.0), g, on(ui, fg));
        if let Some(b) = badge {
            let br = egui::Rect::from_min_size(pos2(tx + gw + 5.0, r.center().y - 7.5), vec2(b.size().x + 10.0, 15.0));
            ui.painter().rect_filled(br, CornerRadius::same(8), P.warn_bg);
            ui.painter().galley(pos2(br.left() + 5.0, br.center().y - b.size().y / 2.0), b, P.warn);
        }
        if resp.clicked() {
            clicked = Some(i);
        }
        x += w + 2.0;
    }
    clicked
}

// ---------------------------------------------------------------------------------------------
// Rows

/// What stands at the end of a list row.
#[derive(Debug, Clone)]
pub enum Trailing {
    /// Numbers that line up (ratios, ranges).
    Mono(String, Option<Color32>),
    Tag(String, Tone),
}

/// A list row: a dot, the text (wrapping), and an optional trailing value. Hover lights it;
/// selected is the accent's dark green. `strong` is bold ("yours"), `weak` grey ("found").
#[derive(Debug, Clone)]
pub struct Row<'a> {
    text: &'a str,
    dot: Option<Dot>,
    selected: bool,
    strong: bool,
    weak: bool,
    trailing: Option<Trailing>,
}

impl<'a> Row<'a> {
    pub fn new(text: &'a str) -> Self {
        Self { text, dot: None, selected: false, strong: false, weak: false, trailing: None }
    }

    pub fn dot(mut self, d: Dot) -> Self {
        self.dot = Some(d);
        self
    }

    pub fn selected(mut self, s: bool) -> Self {
        self.selected = s;
        self
    }

    pub fn strong(mut self, s: bool) -> Self {
        self.strong = s;
        self
    }

    pub fn weak(mut self, w: bool) -> Self {
        self.weak = w;
        self
    }

    pub fn trailing(mut self, t: Trailing) -> Self {
        self.trailing = Some(t);
        self
    }
}

impl egui::Widget for Row<'_> {
    fn ui(self, ui: &mut Ui) -> Response {
        let w = ui.available_width();
        let fg = match () {
            _ if self.selected => Color32::from_rgb(0xf2, 0xff, 0xe0),
            _ if self.weak => Color32::from_rgb(0xb4, 0xb4, 0xae),
            _ => P.text,
        };
        let trail = self.trailing.as_ref().map(|t| match t {
            Trailing::Mono(s, c) => {
                let c = c.unwrap_or(if self.selected { Color32::from_rgb(0xc8, 0xdc, 0xa8) } else { P.text_weak });
                (ui.painter().layout_no_wrap(s.clone(), mono(size::MONO), c), None)
            }
            Trailing::Tag(s, tone) => (ui.painter().layout_no_wrap(s.clone(), font(11.0), Tone::colours(*tone).3), Some(*tone)),
        });
        let trail_w = trail.as_ref().map_or(0.0, |(g, tag)| g.size().x + if tag.is_some() { 12.0 } else { 0.0 });
        let left = 8.0 + if self.dot.is_some() { 8.0 + space::L } else { 0.0 };
        // A wide trailing value (a limit's range) goes on a line of its own under the text, so the
        // text keeps the width it needs.
        let below = trail_w > (w - left - 8.0) * 0.45;
        let text_w = if below || trail.is_none() { w - left - 8.0 } else { w - left - 8.0 - trail_w - space::L };
        let f = if self.strong { strong(size::BODY) } else { font(size::BODY) };
        let g = one_line(ui, self.text, f, fg, text_w.max(40.0));
        let cut = g.elided;
        let trail_h = if below { trail.as_ref().map_or(0.0, |(t, _)| t.size().y + 2.0) } else { 0.0 };
        let h = 26.0 + trail_h;
        let (rect, resp) = ui.allocate_exact_size(vec2(w, h), Sense::click());
        resp.widget_info(|| egui::WidgetInfo::selected(egui::Role::ListItem, ui.is_enabled(), self.selected, self.text));
        let resp = if cut { resp.on_hover_text(self.text) } else { resp };
        if ui.is_rect_visible(rect) {
            let bg = match () {
                _ if self.selected => P.accent_bg,
                _ if resp.hovered() => P.raised,
                _ => Color32::TRANSPARENT,
            };
            ui.painter().rect_filled(rect, radius::CONTROL, bg);
            let mid = rect.top() + 13.0;
            if let Some(d) = self.dot {
                d.paint(ui, pos2(rect.left() + 12.0, mid), 1.0);
            }
            ui.painter().galley(pos2(rect.left() + left, mid - g.size().y / 2.0), g, fg);
            if let Some((t, tag)) = trail {
                let tw = t.size().x + if tag.is_some() { 12.0 } else { 0.0 };
                let (x, y) = if below { (rect.left() + left, mid + 9.0 + t.size().y / 2.0) } else { (rect.right() - 8.0 - tw, mid) };
                match tag {
                    Some(tone) => {
                        let r = egui::Rect::from_min_size(pos2(x, y - 8.0), vec2(tw, 16.0));
                        ui.painter().rect_filled(r, radius::TAG, Tone::colours(tone).0);
                        ui.painter().galley(pos2(r.left() + 6.0, y - t.size().y / 2.0), t, P.text);
                    }
                    None => ui.painter().galley(pos2(x, y - t.size().y / 2.0), t, P.text),
                }
            }
        }
        resp
    }
}

/// `text` on one line, cut with an ellipsis at `width`.
fn one_line(ui: &Ui, text: &str, f: FontId, colour: Color32, width: f32) -> std::sync::Arc<egui::Galley> {
    let mut job = egui::text::LayoutJob::simple(text.to_owned(), f, colour, width);
    job.wrap.max_rows = 1;
    job.wrap.break_anywhere = true;
    ui.fonts_mut(|fonts| fonts.layout_job(job))
}

/// A two-line row with an icon: a title and a grey line under it (problems in Checks).
pub fn row2(ui: &mut Ui, ic: &str, ic_colour: Color32, title: &str, detail: &str, selected: bool) -> Response {
    let w = ui.available_width();
    let wrap = (w - 38.0).max(40.0);
    let fg = if selected { Color32::from_rgb(0xf2, 0xff, 0xe0) } else { P.text };
    let t = ui.painter().layout(title.to_owned(), font(size::BODY), fg, wrap);
    let d = (!detail.is_empty()).then(|| ui.painter().layout(detail.to_owned(), font(size::SMALL), P.text_weak, wrap));
    let h = 10.0 + t.size().y + d.as_ref().map_or(0.0, |d| d.size().y + 1.0);
    let (rect, resp) = ui.allocate_exact_size(vec2(w, h), Sense::click());
    if ui.is_rect_visible(rect) {
        let bg = if selected {
            P.accent_bg
        } else if resp.hovered() {
            P.raised
        } else {
            Color32::TRANSPARENT
        };
        ui.painter().rect_filled(rect, radius::CONTROL, bg);
        ui.painter().text(pos2(rect.left() + 15.0, rect.top() + 5.0 + 9.0), egui::Align2::CENTER_CENTER, ic, font(14.0), ic_colour);
        let th = t.size().y;
        ui.painter().galley(pos2(rect.left() + 30.0, rect.top() + 5.0), t, fg);
        if let Some(d) = d {
            ui.painter().galley(pos2(rect.left() + 30.0, rect.top() + 6.0 + th), d, P.text_weak);
        }
    }
    resp
}

/// A choice in a list of options: a radio, its name, and what it means under it.
pub fn option(ui: &mut Ui, chosen: bool, name: &str, meaning: &str) -> Response {
    let w = ui.available_width();
    let n = ui.painter().layout(name.to_owned(), font(size::BODY), P.text, w - 40.0);
    let m = ui.painter().layout(meaning.to_owned(), font(size::SMALL), P.text_weak, w - 40.0);
    let h = n.size().y + m.size().y + 10.0;
    let (rect, resp) = ui.allocate_exact_size(vec2(w, h), Sense::click());
    resp.widget_info(|| egui::WidgetInfo::selected(egui::Role::RadioButton, ui.is_enabled(), chosen, name));
    if ui.is_rect_visible(rect) {
        let bg = if chosen {
            P.accent_bg
        } else if resp.hovered() {
            P.raised
        } else {
            Color32::TRANSPARENT
        };
        ui.painter().rect_filled(rect, radius::CONTROL, bg);
        let c = pos2(rect.left() + 15.0, rect.top() + 5.0 + n.size().y / 2.0);
        ui.painter().circle_stroke(c, 6.25, Stroke::new(1.5, if chosen { P.accent } else { P.text_faint }));
        if chosen {
            ui.painter().circle_filled(c, 3.0, P.accent);
        }
        let nh = n.size().y;
        ui.painter().galley(pos2(rect.left() + 30.0, rect.top() + 5.0), n, P.text);
        ui.painter().galley(pos2(rect.left() + 30.0, rect.top() + 5.0 + nh), m, P.text_weak);
    }
    resp
}

/// A search field: a magnifier and a frameless text field on a sunken plate (the accent round it
/// while typing).
pub fn search(ui: &mut Ui, text: &mut String, hint: &str) -> Response {
    let id = ui.scope_id().with(("kit-search", hint));
    let focused = ui.memory(|m| m.has_focus(id));
    // A control's height (28), every part on its middle line: laid out by hand, as egui's rows
    // put a text field's line a little above an icon label's.
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), 28.0), Sense::hover());
    let p = ui.painter();
    p.rect(rect, radius::CONTROL, P.sunken, Stroke::new(1.0, if focused { P.accent } else { P.border_weak }), StrokeKind::Inside);
    let mid = rect.center().y;
    p.text(pos2(rect.left() + 8.0 + 7.0, mid), egui::Align2::CENTER_CENTER, icon::SEARCH, font(14.0), P.text_weak);
    let clear = !text.is_empty();
    let left = rect.left() + 8.0 + 14.0 + space::M;
    let right = rect.right() - if clear { 28.0 } else { 8.0 };
    // The field is one text line tall, centred.
    let line = ui.fonts_mut(|f| f.row_height(&font(size::BODY)));
    let field = egui::Rect::from_min_max(pos2(left, mid - line / 2.0), pos2(right.max(left + 20.0), mid + line / 2.0));
    let r = ui.put(
        field,
        egui::TextEdit::singleline(text)
            .id(id)
            .frame(egui::Frame::NONE)
            .margin(egui::Margin::ZERO)
            .font(font(size::BODY))
            .hint_text(egui::RichText::new(hint).color(P.text_weak))
            .desired_width(field.width()),
    );
    if clear {
        let at = egui::Rect::from_center_size(pos2(rect.right() - 14.0, mid), vec2(20.0, 20.0));
        let x = ui.interact(at, id.with("clear"), Sense::click());
        let c = if x.hovered() { P.text } else { P.text_weak };
        ui.painter().text(at.center(), egui::Align2::CENTER_CENTER, icon::X, font(13.0), c);
        if x.on_hover_cursor(egui::CursorIcon::PointingHand).on_hover_text("Clear").clicked() {
            text.clear();
        }
    }
    r
}

// ---------------------------------------------------------------------------------------------
// Menus

/// A menu row's height.
pub const MENU_ROW: f32 = 26.0;

/// What a menu row's icon column holds besides an icon.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Mark {
    None,
    Check(bool),
    Radio(bool),
}

/// A menu row (style guide › Menus): a 16-point icon column (an icon, a check or a radio), the
/// label, weak text after it, and a right-aligned key or a submenu's `›`. Disabled rows say why on
/// hover. Every menu, popup and dropdown uses it, so they look alike.
#[must_use]
pub struct MenuItem<'a> {
    label: String,
    icon: Option<&'a str>,
    mark: Mark,
    key: Option<String>,
    weak: Option<String>,
    enabled: bool,
    why: Option<String>,
    danger: bool,
    sub: bool,
    tip: Option<String>,
}

impl<'a> MenuItem<'a> {
    pub fn new(label: impl Into<String>) -> Self {
        Self {
            label: label.into(),
            icon: None,
            mark: Mark::None,
            key: None,
            weak: None,
            enabled: true,
            why: None,
            danger: false,
            sub: false,
            tip: None,
        }
    }

    pub fn icon(mut self, icon: &'a str) -> Self {
        self.icon = Some(icon);
        self
    }

    /// A toggle: a check in the icon column while on.
    pub fn check(mut self, on: bool) -> Self {
        self.mark = Mark::Check(on);
        self
    }

    /// One of a group: a ring, with a dot while chosen.
    pub fn radio(mut self, on: bool) -> Self {
        self.mark = Mark::Radio(on);
        self
    }

    /// The key that does the same (none when empty).
    pub fn key(mut self, key: impl Into<String>) -> Self {
        let k = key.into();
        self.key = (!k.is_empty()).then_some(k);
        self
    }

    /// Weak text after the label (an Open recent file's folder).
    pub fn weak(mut self, text: impl Into<String>) -> Self {
        self.weak = Some(text.into());
        self
    }

    pub fn enabled(mut self, on: bool) -> Self {
        self.enabled = on;
        self
    }

    /// Why it is disabled, shown on hover while it is.
    pub fn why(mut self, why: impl Into<String>) -> Self {
        self.why = Some(why.into());
        self
    }

    /// In the error tone (Delete).
    pub fn danger(mut self) -> Self {
        self.danger = true;
        self
    }

    pub fn tip(mut self, tip: impl Into<String>) -> Self {
        self.tip = Some(tip.into());
        self
    }

    fn sub(mut self) -> Self {
        self.sub = true;
        self
    }

    pub fn show(self, ui: &mut Ui) -> Response {
        let label_font = font(size::BODY);
        let fg = match () {
            _ if !self.enabled => P.text_faint,
            _ if self.danger => P.error,
            _ => P.text,
        };
        let weak_c = if self.enabled { P.text_weak } else { P.text_faint };
        let label = ui.painter().layout_no_wrap(self.label.clone(), label_font, fg);
        let weak = self.weak.as_ref().map(|w| ui.painter().layout_no_wrap(w.clone(), font(size::LABEL), weak_c));
        let key = self.key.as_ref().map(|k| ui.painter().layout_no_wrap(k.clone(), mono(11.0), weak_c));
        let pad = 8.0;
        let lead = 16.0 + pad;
        let right_w = match (&key, self.sub) {
            (_, true) => 24.0 + 12.0,
            (Some(k), _) => 24.0 + k.size().x,
            _ => 0.0,
        };
        let weak_w = weak.as_ref().map_or(0.0, |w| 6.0 + w.size().x.min(260.0));
        let want = vec2(pad + lead + label.size().x + weak_w + right_w + pad, MENU_ROW);
        let sense = if self.enabled { Sense::click() } else { Sense::hover() };
        let resp = ui.allocate_response(want, sense);
        let checked = match self.mark {
            Mark::Check(on) | Mark::Radio(on) => Some(on),
            Mark::None => None,
        };
        resp.widget_info(|| match checked {
            Some(on) => egui::WidgetInfo::selected(egui::Role::MenuItemCheckBox, self.enabled, on, &self.label),
            None => egui::WidgetInfo::labeled(egui::Role::MenuItem, self.enabled, &self.label),
        });
        let rect = resp.rect;
        if ui.is_rect_visible(rect) {
            let p = ui.painter();
            let open = self.sub && egui::Popup::is_id_open(ui.ctx(), egui::containers::menu::SubMenu::id_from_widget_id(resp.id));
            if self.enabled && (resp.hovered() || resp.has_focus() || open) {
                p.rect_filled(rect, radius::CONTROL, P.raised_hover);
            }
            let mid = rect.center().y;
            let ic = pos2(rect.left() + pad + 8.0, mid);
            let ic_c = if self.enabled { if self.danger { P.error } else { P.icon } } else { P.text_faint };
            match self.mark {
                Mark::Check(true) => {
                    p.text(ic, egui::Align2::CENTER_CENTER, icon::CHECK, font(15.0), if self.enabled { P.accent } else { P.text_faint });
                }
                Mark::Radio(on) => {
                    let c = if self.enabled { if on { P.accent } else { P.text_weak } } else { P.text_faint };
                    p.circle_stroke(ic, 5.5, Stroke::new(1.2, c));
                    if on {
                        p.circle_filled(ic, 2.8, c);
                    }
                }
                Mark::Check(false) | Mark::None => {
                    if let Some(i) = self.icon {
                        p.text(ic, egui::Align2::CENTER_CENTER, i, font(16.0), ic_c);
                    }
                }
            }
            let x = rect.left() + pad + lead;
            let lw = label.size().x;
            p.galley(pos2(x, mid - label.size().y / 2.0), label, fg);
            if let Some(w) = weak {
                let room = (rect.right() - pad - right_w - (x + lw + 6.0)).max(0.0);
                let clip = egui::Rect::from_min_max(pos2(x + lw + 6.0, rect.top()), pos2(x + lw + 6.0 + room, rect.bottom()));
                p.with_clip_rect(clip).galley(pos2(clip.left(), mid - w.size().y / 2.0), w, weak_c);
            }
            if self.sub {
                p.text(pos2(rect.right() - pad - 6.0, mid), egui::Align2::CENTER_CENTER, icon::CARET_RIGHT, font(12.0), weak_c);
            } else if let Some(k) = key {
                p.galley(pos2(rect.right() - pad - k.size().x, mid - k.size().y / 2.0), k, weak_c);
            }
        }
        let resp = match (&self.why, self.enabled) {
            (Some(why), false) => resp.on_hover_text(why),
            _ => resp,
        };
        match self.tip {
            Some(t) if self.enabled => resp.on_hover_text(t),
            _ => resp,
        }
    }

    /// A row that opens a submenu on hover (or arrow right), drawn with `content`.
    pub fn submenu<R>(self, ui: &mut Ui, content: impl FnOnce(&mut Ui) -> R) -> Response {
        let enabled = self.enabled;
        let resp = self.sub().show(ui);
        if enabled {
            egui::containers::menu::SubMenu::new().show(ui, &resp, |ui| {
                menu_setup(ui);
                content(ui)
            });
        }
        resp
    }
}

/// Call first in a menu: rows touch, choices stay grey, and the menu is at least 200 wide.
pub fn menu_setup(ui: &mut Ui) {
    theme::plain_menu(ui);
    ui.spacing_mut().item_spacing.y = 0.0;
    ui.set_min_width(200.0);
}

/// A caps title over a group of menu rows.
pub fn menu_header(ui: &mut Ui, text: &str) {
    let g = ui.painter().layout_no_wrap(text.to_uppercase(), strong(11.0), P.text_weak);
    let rect = ui.allocate_response(vec2(g.size().x + 16.0, 22.0), Sense::hover()).rect;
    ui.painter().galley(pos2(rect.left() + 8.0, rect.bottom() - 3.0 - g.size().y), g, P.text_weak);
}

/// The line between groups of menu rows.
pub fn menu_sep(ui: &mut Ui) {
    let rect = ui.allocate_response(vec2(0.0, 9.0), Sense::hover()).rect;
    ui.painter().hline((rect.left() + 6.0)..=(rect.right() - 6.0), rect.center().y, Stroke::new(1.0, P.border_weak));
}

// ---------------------------------------------------------------------------------------------
// Dialogs (style guide › Dialogs)

/// A dialog's frame: `panel` fill, radius 8, a border and the popup shadow. Menus and popups
/// keep the `card` fill of `window_fill`; dialogs and tool windows sit a step lower.
pub fn dialog_frame() -> egui::Frame {
    egui::Frame::new()
        .fill(P.panel)
        .corner_radius(8.0)
        .stroke(Stroke::new(1.0, P.border))
        .inner_margin(egui::Margin::same(16))
        .shadow(egui::Shadow { offset: [0, 8], blur: 24, spread: 0, color: Color32::from_black_alpha(140) })
}

/// A tool window's frame (Render, Manual, Snap tuning…): the dialog's look with a tighter margin,
/// for `egui::Window::frame`.
pub fn window_frame() -> egui::Frame {
    dialog_frame().inner_margin(egui::Margin::same(12))
}

/// Keeps the keyboard on `edit` (a dialog's or a search's one field), asking only when it lacks
/// it. Each ask restarts the input method (IME), and on Windows asking every frame floods the
/// window with messages until it stops drawing (typing shows up seconds later).
pub fn hold_focus(edit: &egui::Response) {
    if !edit.has_focus() {
        edit.request_focus();
    }
}

/// A dialog's title: 15 points, semibold, a question or a name.
pub fn dialog_title(ui: &mut Ui, text: &str) {
    ui.add(egui::Label::new(egui::RichText::new(text).font(strong(size::TITLE)).color(P.text)).wrap());
    ui.add_space(space::L);
}

/// What was chosen in a [`DialogButtons`] row this frame.
pub struct Answer {
    /// Cancel, or Esc.
    pub cancel: bool,
    /// The primary, or Enter.
    pub confirm: bool,
    /// The button on the left, if there is one.
    pub left: bool,
    /// The primary's response (for a hover card).
    pub primary: Response,
}

/// A dialog's button row: an optional button on the left, then Cancel (ghost) and the primary
/// (named by its verb, never "OK") on the right. Enter confirms and Esc cancels, except that
/// Enter never confirms a destructive (danger) primary.
pub struct DialogButtons<'a> {
    primary: Btn<'a>,
    cancel: &'a str,
    left: Option<Btn<'a>>,
    enabled: bool,
    enter: bool,
    esc: bool,
}

impl<'a> DialogButtons<'a> {
    pub fn new(primary: Btn<'a>) -> Self {
        let enter = primary.look != Look::Danger;
        Self { primary, cancel: "Cancel", left: None, enabled: true, enter, esc: true }
    }

    /// Cancel under another name ("Later", "Close").
    pub fn cancel(mut self, label: &'a str) -> Self {
        self.cancel = label;
        self
    }

    pub fn left(mut self, b: Btn<'a>) -> Self {
        self.left = Some(b);
        self
    }

    /// Whether the primary can be chosen now.
    pub fn enabled(mut self, on: bool) -> Self {
        self.enabled = on;
        self
    }

    /// Enter doesn't confirm (a dialog whose fields take Enter themselves).
    pub fn no_enter(mut self) -> Self {
        self.enter = false;
        self
    }

    /// Esc isn't Cancel here (the caller handles it).
    #[allow(dead_code)] // The kit's: no dialog handles Esc itself now.
    pub fn no_esc(mut self) -> Self {
        self.esc = false;
        self
    }

    pub fn show(self, ui: &mut Ui) -> Answer {
        ui.add_space(space::XXL);
        let (enter, esc) = ui.input(|i| (i.key_pressed(egui::Key::Enter), i.key_pressed(egui::Key::Escape)));
        let mut a = None;
        let mut left = false;
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = space::L;
            if let Some(b) = self.left {
                left = ui.add(b).clicked();
            }
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                let primary = ui.add_enabled(self.enabled, self.primary);
                let cancel = ui.add(Btn::ghost(self.cancel)).clicked() || (self.esc && esc);
                let confirm = self.enabled && (primary.clicked() || (self.enter && enter));
                a = Some(Answer { cancel, confirm, left, primary });
            });
        });
        let mut a = a.expect("the row ran");
        a.left = left;
        a
    }
}

// ---------------------------------------------------------------------------------------------
// Trees

/// What a row's eye shows of the parts under it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Eye {
    Shown,
    /// Some shown, some hidden.
    Mixed,
    Hidden,
}

/// What stands before a tree row's name.
#[derive(Debug, Clone, Copy)]
pub enum Lead<'a> {
    None,
    Icon(&'a str),
    Dot(Dot),
    /// The warning icon, in the warn colour (a group of parts that need a look).
    Warn,
    /// A part's colour (RGBA; a transparent one shows over a checker).
    Swatch([u8; 4]),
}

/// The height of a tree row (rows stand 1 apart).
pub const TREE_ROW: f32 = 24.0;

/// A row of a tree (the Parts pane): an indent, a chevron when it opens, an icon or a dot, its
/// name on one line, a count, weak text at the end, a warning, and an eye at the right end (on
/// hover, and always when something under it is hidden).
#[derive(Debug, Clone)]
pub struct TreeRow<'a> {
    pub name: &'a str,
    pub depth: usize,
    /// `Some(open)` for a row that opens.
    pub open: Option<bool>,
    pub lead: Lead<'a>,
    pub strong: bool,
    pub italic: bool,
    pub count: Option<String>,
    pub trailing: Option<String>,
    pub warn: bool,
    pub eye: Option<Eye>,
    pub selected: bool,
    /// A byte range of `name` to mark (a search match).
    pub mark: Option<(usize, usize)>,
    pub tip: Option<String>,
}

/// What a tree row's click hit.
#[derive(Debug)]
pub struct TreeResp {
    pub row: Response,
    pub toggle: bool,
    pub eye: bool,
}

impl<'a> TreeRow<'a> {
    pub fn new(name: &'a str) -> Self {
        Self {
            name,
            depth: 0,
            open: None,
            lead: Lead::None,
            strong: false,
            italic: false,
            count: None,
            trailing: None,
            warn: false,
            eye: None,
            selected: false,
            mark: None,
            tip: None,
        }
    }

    pub fn show(self, ui: &mut Ui) -> TreeResp {
        let w = ui.available_width();
        let (rect, resp) = ui.allocate_exact_size(vec2(w, TREE_ROW), Sense::click());
        resp.widget_info(|| egui::WidgetInfo::selected(egui::Role::TreeItem, ui.is_enabled(), self.selected, self.name));
        let mid = rect.center().y;
        let x0 = rect.left() + 4.0 + 14.0 * self.depth.min(12) as f32;
        let chevron = egui::Rect::from_center_size(pos2(x0 + 6.0, mid), vec2(18.0, TREE_ROW));
        let eye_rect = egui::Rect::from_center_size(pos2(rect.right() - 13.0, mid), vec2(22.0, TREE_ROW));
        let pointer = resp.interact_pointer_pos().or(resp.hover_pos());
        let on_chevron = self.open.is_some() && pointer.is_some_and(|p| chevron.contains(p));
        let on_eye = self.eye.is_some() && pointer.is_some_and(|p| eye_rect.contains(p));
        let toggle = resp.clicked() && on_chevron;
        let eye = resp.clicked() && on_eye;
        let hidden = self.eye == Some(Eye::Hidden);
        if ui.is_rect_visible(rect) {
            let p = ui.painter();
            let bg = match () {
                _ if self.selected => P.accent_bg,
                _ if resp.hovered() => P.raised,
                _ => Color32::TRANSPARENT,
            };
            p.rect_filled(rect, radius::CONTROL, bg);
            let fg = match () {
                _ if hidden => P.text_faint,
                _ if self.selected => Color32::from_rgb(0xf2, 0xff, 0xe0),
                _ => P.text,
            };
            let weak = if self.selected { Color32::from_rgb(0xc8, 0xdc, 0xa8) } else { P.text_weak };
            if let Some(open) = self.open {
                let c = if on_chevron && resp.hovered() { Color32::WHITE } else { weak };
                let ic = if open { icon::CARET_DOWN } else { icon::CARET_RIGHT };
                p.text(pos2(x0 + 6.0, mid), egui::Align2::CENTER_CENTER, ic, font(11.0), c);
            }
            let mut x = x0 + 16.0;
            match self.lead {
                Lead::None => {}
                Lead::Icon(ic) => {
                    p.text(pos2(x + 7.0, mid), egui::Align2::CENTER_CENTER, ic, font(14.0), if hidden { P.text_faint } else { weak });
                    x += 20.0;
                }
                Lead::Dot(d) => {
                    d.paint(ui, pos2(x + 4.0, mid), if hidden { 0.4 } else { 1.0 });
                    x += 14.0;
                }
                Lead::Warn => {
                    p.text(pos2(x + 7.0, mid), egui::Align2::CENTER_CENTER, icon::WARNING, font(14.0), P.warn);
                    x += 20.0;
                }
                Lead::Swatch(rgba) => {
                    paint_swatch(p, egui::Rect::from_center_size(pos2(x + 5.0, mid), vec2(10.0, 10.0)), rgba, hidden, self.selected);
                    x += 16.0;
                }
            }
            // The right end: the eye, a warning, then the trailing text.
            let mut right = rect.right() - 4.0;
            if let Some(state) = self.eye {
                if resp.hovered() || state != Eye::Shown {
                    let c = match state {
                        _ if on_eye && resp.hovered() => P.accent,
                        Eye::Hidden => P.text_weak,
                        Eye::Mixed => P.text_faint,
                        Eye::Shown => P.icon,
                    };
                    let ic = if state == Eye::Hidden { icon::EYE_SLASH } else { icon::EYE };
                    p.text(eye_rect.center(), egui::Align2::CENTER_CENTER, ic, font(14.0), c);
                }
                right = eye_rect.left();
            }
            if self.warn {
                p.text(pos2(right - 8.0, mid), egui::Align2::CENTER_CENTER, icon::WARNING, font(13.0), P.warn);
                right -= 18.0;
            }
            // The name comes first (up to 90 of it), then the count; the trailing text gets what is
            // left, or is left out.
            let count = self.count.as_ref().map(|c| p.layout_no_wrap(c.clone(), font(size::LABEL), weak));
            let count_w = count.as_ref().map_or(0.0, |g| g.size().x + space::M);
            let f = if self.strong { strong(size::BODY) } else { font(size::BODY) };
            if let Some(t) = &self.trailing {
                let natural = p.layout_no_wrap(self.name.to_string(), f.clone(), fg).size().x;
                let room = (right - x - count_w - natural.min(90.0) - 2.0 * space::S).min((right - x) * 0.45);
                if room >= 60.0 {
                    let g = one_line(ui, t, font(size::LABEL), weak, room);
                    right -= g.size().x + space::S;
                    p.galley(pos2(right, mid - g.size().y / 2.0), g, weak);
                    right -= space::S;
                }
            }
            let name_w = (right - x - count_w).max(24.0);
            let g = name_galley(ui, self.name, f, fg, name_w, self.italic, self.mark);
            let gw = g.size().x;
            p.galley(pos2(x, mid - g.size().y / 2.0), g, fg);
            if let Some(c) = count {
                p.galley(pos2(x + gw + space::M, mid - c.size().y / 2.0), c, weak);
            }
        }
        let tip = match () {
            _ if on_eye => Some(if hidden { "Show".to_string() } else { "Hide".to_string() }),
            _ if on_chevron => None,
            _ => self.tip,
        };
        let row = match tip {
            Some(t) => resp.on_hover_text(t),
            None => resp,
        };
        let row = if on_eye || on_chevron { row.on_hover_cursor(egui::CursorIcon::PointingHand) } else { row };
        TreeResp { row, toggle, eye }
    }
}

/// A part colour's swatch: a transparent colour over a checker, a ring so black and white show on
/// the pane (light when selected), faint when hidden.
fn paint_swatch(p: &egui::Painter, r: egui::Rect, [cr, cg, cb, ca]: [u8; 4], hidden: bool, selected: bool) {
    let fade = |c: Color32| if hidden { c.gamma_multiply(0.35) } else { c };
    let round = egui::CornerRadius::same(2);
    if ca < 255 {
        p.rect_filled(r, round, fade(Color32::from_rgb(0xd8, 0xe6, 0xee)));
        let h = r.width() / 2.0;
        for (dx, dy) in [(0.0, 0.0), (h, h)] {
            let q = egui::Rect::from_min_size(r.min + vec2(dx, dy), vec2(h, h));
            p.rect_filled(q, 0.0, fade(Color32::from_rgb(0x8f, 0xa3, 0xad)));
        }
    }
    let a = if ca < 255 { ca.max(110) } else { 255 };
    p.rect_filled(r, round, fade(Color32::from_rgba_unmultiplied(cr, cg, cb, a)));
    let ring = if selected { Color32::from_rgb(0xf2, 0xff, 0xe0) } else { Color32::from_rgb(0x5a, 0x5a, 0x5a) };
    p.rect_stroke(r, round, egui::Stroke::new(1.0, fade(ring)), egui::StrokeKind::Outside);
}

/// A tree row's name on one line, cut with an ellipsis: italic, or with a range marked.
fn name_galley(
    ui: &Ui,
    text: &str,
    f: FontId,
    colour: Color32,
    width: f32,
    italic: bool,
    mark: Option<(usize, usize)>,
) -> std::sync::Arc<egui::Galley> {
    let fmt =
        |bg: Color32, c: Color32| egui::TextFormat { font_id: f.clone(), color: c, italics: italic, background: bg, ..Default::default() };
    let mut job = egui::text::LayoutJob::default();
    match mark.filter(|&(a, b)| a < b && b <= text.len() && text.is_char_boundary(a) && text.is_char_boundary(b)) {
        Some((a, b)) => {
            job.append(&text[..a], 0.0, fmt(Color32::TRANSPARENT, colour));
            job.append(&text[a..b], 0.0, fmt(P.accent_dim, Color32::from_rgb(0xf2, 0xff, 0xe0)));
            job.append(&text[b..], 0.0, fmt(Color32::TRANSPARENT, colour));
        }
        None => job.append(text, 0.0, fmt(Color32::TRANSPARENT, colour)),
    }
    job.wrap.max_width = width;
    job.wrap.max_rows = 1;
    job.wrap.break_anywhere = true;
    ui.fonts_mut(|fonts| fonts.layout_job(job))
}

// ---------------------------------------------------------------------------------------------
// Layouts (taffy)

/// A property's value.
#[derive(Debug, Clone)]
pub enum Val {
    Text(String),
    /// Grey ("free").
    Weak(String),
    /// Numbers that line up.
    Mono(String),
    /// Text in a colour (warn, ok).
    Tone(String, Color32),
    /// A colour swatch, then its name.
    Swatch(Color32, String),
}

fn value(ui: &mut Ui, v: Val) {
    let rich = |s: String| egui::RichText::new(s);
    match v {
        Val::Text(s) => {
            ui.add(egui::Label::new(rich(s)).wrap());
        }
        Val::Weak(s) => {
            ui.add(egui::Label::new(rich(s).color(P.text_weak)).wrap());
        }
        Val::Mono(s) => {
            ui.add(egui::Label::new(rich(s).font(mono(size::MONO))).wrap());
        }
        Val::Tone(s, c) => {
            ui.add(egui::Label::new(rich(s).color(c)).wrap());
        }
        Val::Swatch(c, s) => {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = space::M;
                let (r, _) = ui.allocate_exact_size(vec2(10.0, 10.0), Sense::hover());
                ui.painter().rect(r, 2, c, Stroke::new(1.0, Color32::from_rgb(0x4a, 0x4a, 0x4a)), StrokeKind::Inside);
                ui.add(egui::Label::new(rich(s)).wrap());
            });
        }
    }
}

fn prop_label(ui: &mut Ui, l: &str) {
    ui.add(egui::Label::new(egui::RichText::new(l).size(size::LABEL).color(P.text_weak)).wrap());
}

/// Width of the property grid's label column.
const LABEL_W: f32 = 84.0;

/// The property grid: labels in grey on the left (84 points), values on the right, wrapping.
pub fn props(ui: &mut Ui, id_salt: impl std::hash::Hash + std::fmt::Debug, rows: Vec<(&str, Val)>) {
    if plain_layout() {
        ui.spacing_mut().item_spacing.y = 7.0;
        for (l, v) in rows {
            ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing.x = space::XL;
                ui.allocate_ui_with_layout(vec2(LABEL_W, 16.0), Layout::top_down(Align::Min), |ui| {
                    ui.set_width(LABEL_W);
                    prop_label(ui, l);
                });
                ui.vertical(|ui| value(ui, v));
            });
        }
        return;
    }
    tui(ui, ui.scope_id().with(id_salt))
        .reserve_available_width()
        .style(taffy::Style {
            display: taffy::Display::Grid,
            grid_template_columns: vec![length(LABEL_W), minmax(length(0.0), fr(1.0))],
            gap: taffy::Size { width: length(space::XL), height: length(7.0) },
            size: taffy::Size { width: percent(1.0), height: auto() },
            align_items: taffy::AlignItems::START,
            ..Default::default()
        })
        .show(|tui| {
            for (l, v) in rows {
                tui.style(taffy::Style { padding: taffy::Rect { top: length(1.0), ..taffy::Rect::zero() }, ..Default::default() })
                    .ui(|ui| prop_label(ui, l));
                tui.style(taffy::Style { min_size: taffy::Size { width: length(0.0), height: auto() }, ..Default::default() })
                    .ui(|ui| value(ui, v));
            }
        });
}

/// A toolbar: `left` from the left, `right` against the right edge (in order), centred on one
/// line; on a narrow pane `right` wraps under `left`.
pub fn bar(ui: &mut Ui, id_salt: impl std::hash::Hash + std::fmt::Debug, left: impl FnOnce(&mut Ui), right: impl FnOnce(&mut Ui)) {
    if plain_layout() {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = space::S;
            left(ui);
            ui.with_layout(Layout::right_to_left(Align::Center), right);
        });
        return;
    }
    let row = || Layout::left_to_right(Align::Center);
    tui(ui, ui.scope_id().with(id_salt))
        .reserve_available_width()
        .style(taffy::Style {
            flex_direction: taffy::FlexDirection::Row,
            flex_wrap: taffy::FlexWrap::Wrap,
            align_items: taffy::AlignItems::CENTER,
            gap: length(space::S),
            size: taffy::Size { width: percent(1.0), height: auto() },
            ..Default::default()
        })
        .show(|tui| {
            tui.egui_layout(row()).ui(|ui| {
                ui.spacing_mut().item_spacing.x = space::S;
                left(ui);
            });
            tui.style(taffy::Style { flex_grow: 1.0, ..Default::default() }).add_empty();
            tui.egui_layout(row()).ui(|ui| {
                ui.spacing_mut().item_spacing.x = space::S;
                right(ui);
            });
        });
}

/// Chips in rows that wrap. Returns the one clicked.
pub fn chips(ui: &mut Ui, id_salt: impl std::hash::Hash + std::fmt::Debug, items: &[Chip]) -> Option<usize> {
    let mut clicked = None;
    if plain_layout() {
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = vec2(5.0, 5.0);
            for (i, c) in items.iter().enumerate() {
                if ui.add(c).clicked() {
                    clicked = Some(i);
                }
            }
        });
        return clicked;
    }
    tui(ui, ui.scope_id().with(id_salt))
        .reserve_available_width()
        .style(taffy::Style {
            flex_direction: taffy::FlexDirection::Row,
            flex_wrap: taffy::FlexWrap::Wrap,
            gap: length(5.0),
            size: taffy::Size { width: percent(1.0), height: auto() },
            ..Default::default()
        })
        .show(|tui| {
            for (i, c) in items.iter().enumerate() {
                if tui.ui(|ui| ui.add(c)).clicked() {
                    clicked = Some(i);
                }
            }
        });
    clicked
}

/// Space between a pane's sections.
pub fn gap(ui: &mut Ui) {
    ui.add_space(14.0 - ui.spacing().item_spacing.y);
}
