//! Help: rich tooltips and the manual, from `data/help/help.ron`, with clips the app records of
//! itself (`data/help/clips.ron` → `data/help/clips/<id>.gif`, see [`crate::clip_record`]).
//!
//! A control that has a topic shows it on hover in two stages, as Photoshop's tooltips do: first
//! its name, key and one line; held still a moment longer, the card grows to the topic's looping
//! clip, what it needs and the keys it takes. F1 over it opens the manual at its page; F1
//! elsewhere opens the manual. Settings › Help turns the rich stage off.
//!
//! The help is static data read once; what changes (the keys, the clips playing, the manual's
//! page) is kept in one global, so any pane can call [`HelpExt::help`] without passing state.

use crate::theme;
use serde::Deserialize;
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::{Arc, Mutex, OnceLock};

/// How long the pointer rests before the card grows to the rich stage (seconds).
const RICH_AFTER: f64 = 1.1;
/// A hover that stopped this long ago starts over (seconds).
const HOVER_GAP: f64 = 0.25;
/// The card's width (points) and its clip's height.
const CARD_W: f32 = 340.0;
/// The longest line of page text (points).
const TEXT_W: f32 = 620.0;
/// The manual's page: the room round it, its text and line height, and the gaps before a section,
/// under its heading, between blocks and between list items.
const PAGE_PAD: f32 = 40.0;
const PAGE_TEXT: f32 = 14.0;
const PAGE_LINE: f32 = 22.0;
const GAP_SECTION: f32 = 32.0;
const GAP_HEADING: f32 = 10.0;
const GAP_BLOCK: f32 = 14.0;
const GAP_ITEM: f32 = 10.0;
/// The manual's page list.
const NAV_W: f32 = 212.0;
/// Keys listed on a card (the page has them all).
const CARD_KEYS: usize = 4;
/// Clips kept decoded at once.
const CLIP_CACHE: usize = 3;
/// The topic generated from the keymap.
pub const SHORTCUTS: &str = "shortcuts";

/// One page of the manual, and what a control with it shows on hover.
#[derive(Debug, Clone, Deserialize)]
pub struct Topic {
    pub id: String,
    pub section: String,
    pub title: String,
    /// A keymap command (`add_flex_axle`): its key, as the user has set it, is shown.
    #[serde(default)]
    pub cmd: Option<String>,
    /// One line: what it does.
    pub summary: String,
    /// What has to be selected or set up first.
    #[serde(default)]
    pub needs: Option<String>,
    /// The keys it takes while it runs: (keys, what they do).
    #[serde(default)]
    pub keys: Vec<(String, String)>,
    /// Its clip (`data/help/clips/<clip>.gif`).
    #[serde(default)]
    pub clip: Option<String>,
    /// The manual page: blocks split by blank lines; `## ` a heading, `- ` bullets, `1. ` steps,
    /// `> ` a note; `**bold**` and `` `key` `` inline.
    #[serde(default)]
    pub body: String,
    #[serde(default)]
    pub related: Vec<String>,
}

#[derive(Debug, Clone, Default, Deserialize)]
pub struct Book {
    /// The manual's sections, in order.
    pub sections: Vec<String>,
    pub topics: Vec<Topic>,
}

impl Book {
    pub fn topic(&self, id: &str) -> Option<&Topic> {
        self.topics.iter().find(|t| t.id == id)
    }
}

/// How a clip is recorded: the model, the UI actions run on it (`--ui-actions`, plus `wait:S`,
/// `caption:text` and `camera:yaw;pitch;zoom`), and how long it runs on after them.
#[derive(Debug, Clone, Deserialize)]
pub struct ClipSpec {
    pub id: String,
    /// Under `data/help/models/`.
    pub model: String,
    pub actions: Vec<String>,
    /// Seconds recorded after the last action.
    #[serde(default = "default_tail")]
    pub tail: f64,
    /// Open in Simulate.
    #[serde(default)]
    pub simulate: bool,
}

fn default_tail() -> f64 {
    1.2
}

/// `data/help`, beside the part data.
pub fn dir() -> Option<PathBuf> {
    crate::conn_view::find_data_dir().map(|d| d.join("help"))
}

/// The manual (empty when `data/help/help.ron` is missing or bad; the error is printed once).
pub fn book() -> &'static Book {
    static BOOK: OnceLock<Book> = OnceLock::new();
    BOOK.get_or_init(|| {
        let Some(path) = dir().map(|d| d.join("help.ron")) else { return Book::default() };
        match std::fs::read_to_string(&path).map_err(|e| e.to_string()).and_then(|s| ron::from_str(&s).map_err(|e| e.to_string())) {
            Ok(b) => b,
            Err(e) => {
                eprintln!("help: {}: {e}", path.display());
                Book::default()
            }
        }
    })
}

/// The clip recipes (`data/help/clips.ron`).
pub fn clip_specs() -> Result<Vec<ClipSpec>, String> {
    clip_specs_in(&dir().ok_or("no data folder")?)
}

/// The clip recipes in this help folder.
pub fn clip_specs_in(help: &std::path::Path) -> Result<Vec<ClipSpec>, String> {
    let path = help.join("clips.ron");
    let text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    ron::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))
}

/// A command's row for the shortcuts page and its key: (id, group, label, keys).
pub type KeyRow = (&'static str, &'static str, &'static str, String);

#[derive(Default)]
struct State {
    /// The keymap as the user has it, by command id.
    keys: Vec<KeyRow>,
    rich: bool,
    /// The control hovered last, when its hover started and when it was last seen.
    hover: Option<(egui::Id, f64, f64)>,
    clips: Vec<(String, Player)>,
    manual: Manual,
}

#[derive(Default)]
struct Manual {
    open: bool,
    topic: String,
    query: String,
    /// The page to scroll back to the top for.
    scrolled_for: String,
}

fn state() -> std::sync::MutexGuard<'static, State> {
    static STATE: OnceLock<Mutex<State>> = OnceLock::new();
    STATE.get_or_init(|| Mutex::new(State { rich: true, ..Default::default() })).lock().unwrap_or_else(|e| e.into_inner())
}

/// Called each frame before the UI: the keys to show and whether cards grow rich.
pub fn set_frame(keys: &crate::keymap::Keymap, rich: bool) {
    let mut s = state();
    s.rich = rich;
    s.keys = crate::keymap::Cmd::ALL.iter().map(|&c| (c.id(), c.group(), c.label(), keys.labels(c))).collect();
}

/// A command's key as the user has it ("" when it has none).
fn key_of(s: &State, cmd: &str) -> String {
    s.keys.iter().find(|k| k.0 == cmd).map(|k| k.3.clone()).unwrap_or_default()
}

/// Opens the manual, at a topic (`None`: where it was, or the first page).
pub fn open(topic: Option<&str>) {
    let mut s = state();
    s.manual.open = true;
    if let Some(t) = topic {
        s.manual.topic = t.to_string();
    }
}

pub trait HelpExt {
    /// The topic's card on hover (in place of a plain tooltip), and F1 for its page.
    fn help(self, topic: &str) -> Self;
}

impl HelpExt for egui::Response {
    fn help(self, topic: &str) -> Self {
        let Some(t) = book().topic(topic) else { return self };
        let ctx = self.ctx.clone();
        let now = ctx.input(|i| i.time);
        let hovered = self.hovered() || (!self.enabled() && self.contains_pointer());
        let mut held = 0.0;
        if hovered {
            let mut s = state();
            let start = match s.hover {
                Some((id, start, seen)) if id == self.id && now - seen < HOVER_GAP => start,
                _ => now,
            };
            s.hover = Some((self.id, start, now));
            held = now - start;
            drop(s);
            if ctx.input(|i| i.key_pressed(egui::Key::F1)) {
                open(Some(topic));
            }
        }
        let show = |ui: &mut egui::Ui| card(ui, t, held);
        if self.enabled() { self.on_hover_ui(show) } else { self.on_disabled_hover_ui(show) }
    }
}

/// The hover card: the quick stage, and the rich one once the pointer has rested.
fn card(ui: &mut egui::Ui, t: &Topic, held: f64) {
    let (rich, key) = {
        let s = state();
        (s.rich, t.cmd.as_deref().map(|c| key_of(&s, c)).unwrap_or_default())
    };
    let shift = ui.input(|i| i.modifiers.shift);
    let grown = rich && (held >= RICH_AFTER || shift);
    if rich && !grown {
        ui.ctx().request_repaint_after(std::time::Duration::from_secs_f64((RICH_AFTER - held).max(0.02)));
    }
    ui.set_width(if grown { CARD_W } else { 280.0 });
    ui.horizontal(|ui| {
        ui.label(egui::RichText::new(&t.title).family(theme::strong()).color(theme::P.text));
        if !key.is_empty() {
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| key_chip(ui, &key));
        }
    });
    if grown && let Some(c) = &t.clip {
        clip(ui, c, CARD_W);
    }
    ui.label(&t.summary);
    if !grown {
        return;
    }
    if let Some(n) = &t.needs {
        ui.label(egui::RichText::new(n).small().color(theme::P.text_weak));
    }
    if !t.keys.is_empty() {
        ui.separator();
        egui::Grid::new(("help card keys", &t.id)).num_columns(2).spacing([8.0, 3.0]).show(ui, |ui| {
            for (k, what) in t.keys.iter().take(CARD_KEYS) {
                key_chip(ui, k);
                ui.label(egui::RichText::new(what).small().color(theme::P.text_weak));
                ui.end_row();
            }
        });
    }
    ui.horizontal(|ui| {
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(egui::RichText::new("F1  Learn more").small().color(theme::P.accent_hover));
        });
    });
}

/// A key as a raised chip.
pub fn key_chip(ui: &mut egui::Ui, key: &str) {
    let text = egui::RichText::new(key).monospace().size(11.5).color(theme::P.text);
    egui::Frame::new()
        .fill(theme::P.raised)
        .stroke(egui::Stroke::new(1.0, theme::P.border))
        .corner_radius(3.0)
        .inner_margin(egui::Margin::symmetric(5, 1))
        .show(ui, |ui| ui.label(text));
}

// ---------------------------------------------------------------------------------------------
// Clips

/// A looping GIF, decoded a frame at a time as it plays (only the file's bytes and one frame are
/// kept), shown through one texture.
struct Player {
    bytes: Arc<[u8]>,
    decoder: Option<gif::Decoder<std::io::Cursor<Arc<[u8]>>>>,
    size: [usize; 2],
    canvas: Vec<u8>,
    /// When the next frame is due (egui time).
    next_at: f64,
    texture: Option<egui::TextureHandle>,
    dirty: bool,
}

impl Player {
    fn load(id: &str) -> Option<Self> {
        let path = dir()?.join("clips").join(format!("{id}.gif"));
        let bytes: Arc<[u8]> = std::fs::read(path).ok()?.into();
        let d = Self::decoder(&bytes)?;
        let size = [d.width() as usize, d.height() as usize];
        Some(Self { bytes, decoder: Some(d), size, canvas: vec![0; size[0] * size[1] * 4], next_at: 0.0, texture: None, dirty: true })
    }

    fn decoder(bytes: &Arc<[u8]>) -> Option<gif::Decoder<std::io::Cursor<Arc<[u8]>>>> {
        let mut o = gif::DecodeOptions::new();
        o.set_color_output(gif::ColorOutput::RGBA);
        o.read_info(std::io::Cursor::new(bytes.clone())).ok()
    }

    /// Draws the frames due by `now`; returns how long until the next one.
    fn advance(&mut self, now: f64) -> f64 {
        // Not shown for a while: carry on from here rather than catching up.
        if now - self.next_at > 1.0 {
            self.next_at = now;
        }
        while now >= self.next_at {
            let delay = self.next_frame();
            self.next_at += delay.max(0.02);
        }
        self.next_at - now
    }

    /// Composites the next frame onto the canvas (from the start at the end); its delay.
    fn next_frame(&mut self) -> f64 {
        for _ in 0..2 {
            let Some(d) = self.decoder.as_mut() else { return 1.0 };
            match d.read_next_frame() {
                Ok(Some(f)) => {
                    let (fw, left, top) = (f.width as usize, f.left as usize, f.top as usize);
                    for (row, line) in f.buffer.chunks_exact(fw * 4).enumerate() {
                        let y = top + row;
                        if y >= self.size[1] {
                            break;
                        }
                        for (x, px) in line.as_chunks::<4>().0.iter().enumerate() {
                            let x = left + x;
                            if x < self.size[0] && px[3] != 0 {
                                let o = (y * self.size[0] + x) * 4;
                                self.canvas[o..o + 4].copy_from_slice(px);
                            }
                        }
                    }
                    self.dirty = true;
                    return f64::from(f.delay) / 100.0;
                }
                _ => self.decoder = Self::decoder(&self.bytes),
            }
        }
        1.0
    }

    fn texture(&mut self, ctx: &egui::Context, id: &str) -> &egui::TextureHandle {
        let image = || egui::ColorImage::from_rgba_unmultiplied(self.size, &self.canvas);
        if self.texture.is_none() {
            self.texture = Some(ctx.load_texture(format!("clip {id}"), image(), egui::TextureOptions::LINEAR));
            self.dirty = false;
        } else if self.dirty {
            let img = image();
            if let Some(t) = self.texture.as_mut() {
                t.set(img, egui::TextureOptions::LINEAR);
            }
            self.dirty = false;
        }
        self.texture.as_ref().expect("made above")
    }
}

/// Plays clip `id` at `width` (16:9 until it has loaded), or a placeholder when it has not been
/// recorded.
pub fn clip(ui: &mut egui::Ui, id: &str, width: f32) {
    let now = ui.input(|i| i.time);
    let mut s = state();
    if !s.clips.iter().any(|(c, _)| c == id) {
        let Some(p) = Player::load(id) else {
            drop(s);
            let (rect, _) = ui.allocate_exact_size(egui::vec2(width, width * 9.0 / 16.0), egui::Sense::hover());
            ui.painter().rect_filled(rect, 6.0, theme::P.sunken);
            ui.painter().text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                "Clip not recorded yet",
                egui::FontId::proportional(12.0),
                theme::P.text_weak,
            );
            return;
        };
        s.clips.insert(0, (id.to_string(), p));
        s.clips.truncate(CLIP_CACHE);
    }
    let p = &mut s.clips.iter_mut().find(|(c, _)| c == id).expect("loaded above").1;
    let wait = p.advance(now);
    let size = egui::vec2(width, width * p.size[1] as f32 / p.size[0].max(1) as f32);
    let tex = p.texture(ui.ctx(), id).id();
    drop(s);
    ui.ctx().request_repaint_after(std::time::Duration::from_secs_f64(wait));
    ui.add(egui::Image::new((tex, size)).corner_radius(6.0));
}

// ---------------------------------------------------------------------------------------------
// The manual

/// The manual window, while open.
pub fn manual(ctx: &egui::Context) {
    let mut s = state();
    let mut open = s.manual.open;
    if !open {
        return;
    }
    let b = book();
    if b.topic(&s.manual.topic).is_none() && s.manual.topic != SHORTCUTS {
        s.manual.topic = b.topics.first().map(|t| t.id.clone()).unwrap_or_default();
    }
    let mut query = s.manual.query.clone();
    let current = s.manual.topic.clone();
    let rescroll = s.manual.scrolled_for != current;
    s.manual.scrolled_for = current.clone();
    let keys = s.keys.clone();
    drop(s);
    let mut go: Option<String> = None;
    egui::Window::new("Manual")
        .frame(crate::kit::window_frame())
        .id(egui::Id::unique("help manual"))
        .open(&mut open)
        // Over the view's floating bars (the tool strip, the context bar).
        .order(egui::Order::Foreground)
        .default_size(egui::vec2(960.0, 700.0).min(ctx.content_rect().size() - egui::vec2(48.0, 96.0)))
        .min_size([560.0, 360.0])
        .collapsible(false)
        .show(ctx, |ui| {
            // The list stands on a darker ground, out to the window's edges.
            let pad = 12.0;
            let all = ui.available_rect_before_wrap();
            let ground = egui::Rect::from_min_max(all.min - egui::vec2(pad, pad), egui::pos2(all.left() + NAV_W + pad, all.bottom() + pad));
            let painter = ui.painter().with_clip_rect(ground.expand(1.0));
            painter.rect_filled(ground, egui::CornerRadius { sw: 8, ..Default::default() }, theme::P.nav);
            painter.vline(ground.right(), ground.y_range(), egui::Stroke::new(1.0, theme::P.border_weak));
            ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing.x = 0.0;
                ui.vertical(|ui| {
                    ui.set_width(NAV_W);
                    crate::kit::search(ui, &mut query, "Search the manual");
                    ui.add_space(10.0);
                    // Framed in the ground's colour, which the list fades into where it is cut off.
                    egui::Frame::new().fill(theme::P.nav).show(ui, |ui| {
                        egui::ScrollArea::vertical().id_salt("help nav").auto_shrink([false, false]).show(ui, |ui| {
                            nav(ui, b, &query, &current, &mut go);
                        });
                    });
                });
                ui.add_space(pad + 1.0);
                let mut area = egui::ScrollArea::vertical().id_salt("help page").auto_shrink([false, false]);
                if rescroll {
                    area = area.vertical_scroll_offset(0.0);
                }
                area.show(ui, |ui| {
                    // Less room beside the text in a narrow window.
                    let side = if ui.available_width() < 480.0 { 20.0 } else { PAGE_PAD };
                    ui.horizontal_top(|ui| {
                        ui.add_space(side);
                        ui.vertical(|ui| {
                            ui.set_max_width((ui.available_width() - side).min(TEXT_W));
                            ui.spacing_mut().item_spacing.y = 0.0;
                            ui.add_space(16.0);
                            if current == SHORTCUTS {
                                shortcuts_page(ui, &keys);
                            } else if let Some(t) = b.topic(&current) {
                                page(ui, b, t, &keys, &mut go);
                            } else {
                                ui.weak("The manual's pages (data/help/help.ron) were not found.");
                            }
                            ui.add_space(PAGE_PAD);
                        });
                    });
                });
            });
        });
    let mut s = state();
    s.manual.open = open;
    s.manual.query = query;
    if let Some(g) = go {
        s.manual.topic = g;
    }
}

/// The page list by section, filtered by the search.
fn nav(ui: &mut egui::Ui, b: &Book, query: &str, current: &str, go: &mut Option<String>) {
    let q = query.trim().to_lowercase();
    let hit = |t: &Topic| {
        q.is_empty() || t.title.to_lowercase().contains(&q) || t.summary.to_lowercase().contains(&q) || t.body.to_lowercase().contains(&q)
    };
    ui.spacing_mut().item_spacing.y = 2.0;
    for section in &b.sections {
        let topics: Vec<&Topic> = b.topics.iter().filter(|t| &t.section == section && hit(t)).collect();
        let extra = section == "Reference" && (q.is_empty() || "keyboard shortcuts".contains(&q));
        if topics.is_empty() && !extra {
            continue;
        }
        ui.add_space(8.0);
        let (rect, _) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 22.0), egui::Sense::hover());
        let font = egui::FontId::new(theme::size::SMALL, theme::strong());
        ui.painter().text(rect.left_center() + egui::vec2(NAV_IN, 0.0), egui::Align2::LEFT_CENTER, section, font, theme::P.text_weak);
        for t in topics {
            if nav_row(ui, &t.title, t.id == current) {
                *go = Some(t.id.clone());
            }
        }
        if extra && nav_row(ui, "Keyboard shortcuts", current == SHORTCUTS) {
            *go = Some(SHORTCUTS.to_string());
        }
        ui.add_space(8.0);
    }
}

/// The page list's text, in from its rows' edges.
const NAV_IN: f32 = 10.0;

/// A row of the page list, as wide as the list. True when clicked.
fn nav_row(ui: &mut egui::Ui, title: &str, current: bool) -> bool {
    let (rect, r) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 30.0), egui::Sense::click());
    r.widget_info(|| egui::WidgetInfo::selected(egui::Role::Button, true, current, title));
    if ui.is_rect_visible(rect) {
        let lit = r.hovered() || r.has_focus();
        let fill = if current { Some(theme::P.accent_bg) } else { lit.then_some(theme::P.raised) };
        if let Some(fill) = fill {
            ui.painter().rect_filled(rect, 5.0, fill);
        }
        let colour = if current { theme::P.accent } else { theme::P.text };
        let font = egui::FontId::proportional(theme::size::BODY);
        let painter = ui.painter().with_clip_rect(rect.shrink2(egui::vec2(4.0, 0.0)).intersect(ui.clip_rect()));
        painter.text(rect.left_center() + egui::vec2(NAV_IN, 0.0), egui::Align2::LEFT_CENTER, title, font, colour);
    }
    r.clicked()
}

/// Wrapped text of one look, `line` points a line.
fn text(ui: &mut egui::Ui, text: &str, font: egui::FontId, line: f32, color: egui::Color32) {
    let format = egui::TextFormat { font_id: font, color, line_height: Some(line), valign: egui::Align::Center, ..Default::default() };
    let mut job = egui::text::LayoutJob::single_section(text.to_owned(), format);
    job.wrap.max_width = ui.available_width().min(TEXT_W);
    let text = ui.fonts_mut(|f| f.layout_job(job));
    ui.label(text);
}

/// A page's top: its section, its title with its key, and what it is about.
fn page_top(ui: &mut egui::Ui, section: &str, title: &str, key: Option<&str>, summary: &str) {
    text(ui, section, egui::FontId::proportional(12.0), 16.0, theme::P.text_weak);
    ui.add_space(8.0);
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 12.0;
        ui.label(egui::RichText::new(title).size(26.0).family(theme::strong()).color(theme::P.text));
        if let Some(k) = key {
            key_chip(ui, k);
        }
    });
    ui.add_space(8.0);
    text(ui, summary, egui::FontId::proportional(15.5), 25.0, theme::P.icon);
}

/// Keys and what they do, in two columns.
fn key_grid(ui: &mut egui::Ui, id: impl std::hash::Hash + std::fmt::Debug, rows: impl Fn(&mut egui::Ui)) {
    egui::Grid::new(id).num_columns(2).spacing([20.0, 10.0]).show(ui, |ui| rows(ui));
}

fn page(ui: &mut egui::Ui, b: &Book, t: &Topic, keys: &[KeyRow], go: &mut Option<String>) {
    let key = t.cmd.as_deref().and_then(|c| keys.iter().find(|k| k.0 == c)).map(|k| k.3.as_str()).filter(|k| !k.is_empty());
    page_top(ui, &t.section, &t.title, key, &t.summary);
    if let Some(c) = &t.clip {
        ui.add_space(24.0);
        clip(ui, c, ui.available_width());
    }
    if let Some(n) = &t.needs {
        ui.add_space(24.0);
        note(ui, "Before you start", n, theme::P.accent_bg, theme::P.accent_dim, theme::P.accent);
    }
    if !t.keys.is_empty() {
        heading(ui, "Keys while it runs");
        key_grid(ui, ("help keys", &t.id), |ui| {
            for (k, what) in &t.keys {
                key_chip(ui, k);
                ui.label(what);
                ui.end_row();
            }
        });
    }
    body(ui, &t.body);
    let related: Vec<&Topic> = t.related.iter().filter_map(|r| b.topic(r)).collect();
    if !related.is_empty() {
        ui.add_space(GAP_SECTION);
        let (rule, _) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 1.0), egui::Sense::hover());
        ui.painter().rect_filled(rule, 0.0, theme::P.border_weak);
        ui.add_space(20.0);
        text(ui, "Related", egui::FontId::new(theme::size::BODY, theme::strong()), 18.0, theme::P.text_weak);
        ui.add_space(12.0);
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = egui::vec2(8.0, 8.0);
            for r in related {
                if ui.add(crate::kit::Btn::secondary(&r.title)).on_hover_text(&r.summary).clicked() {
                    *go = Some(r.id.clone());
                }
            }
        });
    }
}

fn heading(ui: &mut egui::Ui, title: &str) {
    ui.add_space(GAP_SECTION);
    text(ui, title, egui::FontId::new(17.0, theme::strong()), 24.0, theme::P.text);
    ui.add_space(GAP_HEADING);
}

fn note(ui: &mut egui::Ui, title: &str, body: &str, fill: egui::Color32, line: egui::Color32, accent: egui::Color32) {
    let frame = egui::Frame::new().fill(fill).stroke(egui::Stroke::new(1.0, line)).corner_radius(6.0);
    frame.inner_margin(egui::Margin::symmetric(16, 14)).show(ui, |ui| {
        ui.set_width(ui.available_width());
        text(ui, title, egui::FontId::new(theme::size::BODY, theme::strong()), 20.0, accent);
        ui.add_space(4.0);
        inline(ui, body);
    });
}

/// A block of code (a program, a model line) as written, its indents kept.
fn code_block(ui: &mut egui::Ui, block: &str) {
    let code: Vec<&str> = block.lines().filter(|l| !l.trim_start().starts_with("```")).collect();
    egui::Frame::new().fill(theme::P.raised).corner_radius(6.0).inner_margin(egui::Margin::symmetric(16, 14)).show(ui, |ui| {
        ui.set_width(ui.available_width().min(TEXT_W));
        text(ui, &code.join("\n"), egui::FontId::monospace(12.5), 20.0, theme::P.text);
    });
}

/// The page text: headings, steps, bullets, notes, code blocks (```) and paragraphs.
fn body(ui: &mut egui::Ui, text: &str) {
    let mut headed = false;
    for block in text.split("\n\n").map(str::trim).filter(|b| !b.is_empty()) {
        // A heading takes its own line; what follows it is a block of its own.
        // (Right under a heading, the heading's own gap is enough.)
        if !block.starts_with("## ") && !std::mem::take(&mut headed) {
            ui.add_space(GAP_BLOCK);
        }
        let block = match block.strip_prefix("## ") {
            Some(rest) => {
                let (h, rest) = rest.split_once('\n').unwrap_or((rest, ""));
                heading(ui, h.trim());
                rest.trim()
            }
            None => block,
        };
        if block.is_empty() {
            headed = true;
            continue;
        }
        if block.starts_with("```") {
            code_block(ui, block);
            continue;
        }
        let lines: Vec<&str> = block.lines().map(str::trim).collect();
        if block.starts_with("> ") {
            let n = lines.iter().map(|l| l.trim_start_matches('>').trim()).collect::<Vec<_>>().join(" ");
            note(ui, "Note", &n, theme::P.warn_bg, theme::P.warn_line, theme::P.warn);
        } else if lines[0].starts_with("- ") {
            for (n, l) in items(&lines, |l| l.strip_prefix("- ")).iter().enumerate() {
                item(ui, n, l, 17.0, |ui, rect| {
                    ui.painter().circle_filled(egui::pos2(rect.left() + 3.0, rect.center().y), 2.5, theme::P.accent);
                });
            }
        } else if step_text(lines[0]).is_some() {
            for (n, l) in items(&lines, step_text).iter().enumerate() {
                item(ui, n, l, 26.0, |ui, rect| {
                    let font = egui::FontId::new(PAGE_TEXT, theme::strong());
                    ui.painter().text(rect.left_center(), egui::Align2::LEFT_CENTER, format!("{}.", n + 1), font, theme::P.accent);
                });
            }
        } else {
            inline(ui, &lines.join(" "));
        }
    }
}

/// List item `n`: its mark on the first line, its text `indent` in from it.
fn item(ui: &mut egui::Ui, n: usize, text: &str, indent: f32, mark: impl FnOnce(&egui::Ui, egui::Rect)) {
    if n > 0 {
        ui.add_space(GAP_ITEM);
    }
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 0.0;
        let (rect, _) = ui.allocate_exact_size(egui::vec2(indent, PAGE_LINE), egui::Sense::hover());
        mark(ui, rect);
        inline(ui, text);
    });
}

/// `1. text` → `text`.
fn step_text(l: &str) -> Option<&str> {
    let (n, rest) = l.split_once(". ")?;
    n.chars().all(|c| c.is_ascii_digit()).then_some(rest)
}

/// List items: a line the marker starts, with the lines after it that continue it.
fn items<'a>(lines: &[&'a str], start: impl Fn(&'a str) -> Option<&'a str>) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for l in lines {
        match start(l) {
            Some(t) => out.push(t.to_string()),
            None => match out.last_mut() {
                Some(last) => {
                    last.push(' ');
                    last.push_str(l);
                }
                None => out.push(l.to_string()),
            },
        }
    }
    out
}

/// Wrapped text with `**bold**` and `` `keys` ``.
fn inline(ui: &mut egui::Ui, text: &str) {
    let mut job = egui::text::LayoutJob::default();
    let plain = egui::TextFormat {
        font_id: egui::FontId::proportional(PAGE_TEXT),
        color: theme::P.text,
        line_height: Some(PAGE_LINE),
        valign: egui::Align::Center,
        ..Default::default()
    };
    let bold = egui::TextFormat { font_id: egui::FontId::new(PAGE_TEXT, theme::strong()), ..plain.clone() };
    let code = egui::TextFormat { font_id: egui::FontId::monospace(PAGE_TEXT - 1.0), background: theme::P.raised, ..plain.clone() };
    let mut rest = text;
    while !rest.is_empty() {
        let next = [rest.find("**").map(|i| (i, "**")), rest.find('`').map(|i| (i, "`"))].into_iter().flatten().min_by_key(|(i, _)| *i);
        let Some((i, mark)) = next else {
            job.append(rest, 0.0, plain.clone());
            break;
        };
        job.append(&rest[..i], 0.0, plain.clone());
        let after = &rest[i + mark.len()..];
        match after.find(mark) {
            Some(j) => {
                let fmt = if mark == "**" { bold.clone() } else { code.clone() };
                job.append(&after[..j], 0.0, fmt);
                rest = &after[j + mark.len()..];
            }
            None => {
                job.append(&rest[i..], 0.0, plain.clone());
                break;
            }
        }
    }
    job.wrap.max_width = ui.available_width().min(TEXT_W);
    // Laid out here: a label lays a job out again its own way, which beside a bullet is on one
    // line, however wide.
    let text = ui.fonts_mut(|f| f.layout_job(job));
    ui.label(text);
}

/// Every command and its key, by group, as the keymap has them now.
fn shortcuts_page(ui: &mut egui::Ui, keys: &[KeyRow]) {
    page_top(
        ui,
        "Reference",
        "Keyboard shortcuts",
        None,
        "Every command and its key as you have set them. Change them in Edit › Settings › Keys.",
    );
    let mut groups: Vec<&str> = Vec::new();
    for k in keys {
        if !groups.contains(&k.1) {
            groups.push(k.1);
        }
    }
    let by_group: HashMap<&str, Vec<&KeyRow>> = groups.iter().map(|g| (*g, keys.iter().filter(|k| k.1 == *g).collect())).collect();
    for g in groups {
        heading(ui, g);
        egui::Grid::new(("help shortcuts", g)).num_columns(2).spacing([20.0, 10.0]).min_col_width(260.0).show(ui, |ui| {
            for k in &by_group[g] {
                ui.label(k.2);
                if k.3.is_empty() {
                    ui.weak("none");
                } else {
                    key_chip(ui, &k.3);
                }
                ui.end_row();
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_shipped_manual_reads_and_links_up() {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data/help/help.ron");
        let b: Book = ron::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
        let ids: Vec<&str> = b.topics.iter().map(|t| t.id.as_str()).collect();
        for t in &b.topics {
            assert!(b.sections.contains(&t.section), "{}: no section {}", t.id, t.section);
            assert_eq!(ids.iter().filter(|i| **i == t.id).count(), 1, "{} twice", t.id);
            for r in &t.related {
                assert!(ids.contains(&r.as_str()), "{}: related {r} is no topic", t.id);
            }
            if let Some(c) = &t.cmd {
                assert!(crate::keymap::Cmd::from_id(c).is_some(), "{}: no command {c}", t.id);
            }
        }
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data/help/clips.ron");
        let clips: Vec<ClipSpec> = ron::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
        for t in &b.topics {
            if let Some(c) = &t.clip {
                assert!(clips.iter().any(|s| &s.id == c), "{}: clip {c} has no recipe", t.id);
            }
        }
    }

    #[test]
    fn steps_and_items_read() {
        assert_eq!(step_text("12. Press J"), Some("Press J"));
        assert_eq!(step_text("Mr. Smith"), None);
        assert_eq!(items(&["- one", "more", "- two"], |l| l.strip_prefix("- ")), vec!["one more".to_string(), "two".to_string()]);
    }
}
