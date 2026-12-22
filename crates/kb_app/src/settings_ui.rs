//! The Settings window (Claude Design board "Settings · sidebar window, pages, search"): a
//! sidebar of pages in three groups under a search field, the open page's sections of rows (a
//! label, one line on what it does, the control at the right), and Reset page, Cancel and Save
//! at the foot. It edits a draft, saved and applied with Save; Appearance applies at once, as the
//! View menu does, so its choices are never held back.

use crate::help::HelpExt;
use crate::kit::{self, icon};
use crate::theme::{P, radius, size, space};
use crate::{UiActions, keymap, library_ui, live, rendered, settings};
use egui::{Align, Color32, Layout, Response, Sense, Stroke, Ui, pos2, vec2};

/// A page of the window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Page {
    General,
    Appearance,
    Keys,
    Building,
    Library,
    PartData,
    Compare,
    Balls,
    Agents,
    Developer,
}

/// The ball-run helpers' switch: its label and what it does.
pub const BALL_HELPERS: (&str, &str) = (
    "Show ball-run helpers",
    "While balls run, draw the input (green), the sink (blue), the drop area (red) and the other bins (yellow). Off, they show only while you place the input and sink.",
);

/// The pages in sidebar order: (page, group, name, icon, what it is for).
const PAGES: [(Page, &str, &str, &str, &str); 10] = [
    (Page::General, "App", "General", icon::SLIDERS, "How the app starts and how much its hover cards show."),
    (
        Page::Appearance,
        "App",
        "Appearance",
        icon::PALETTE,
        "The UI's size and how the 3D view draws. These apply at once, as in the View menu.",
    ),
    (Page::Keys, "App", "Keys", icon::KEYBOARD, "Click a key to set another; Esc stops setting it."),
    (Page::Building, "Models", "Building", icon::HAMMER, "How parts drop, snap and select while you build."),
    (Page::Library, "Models", "Parts library", icon::BOOKS, "The LDraw parts, each a folder or a zip, and any extra parts of your own."),
    (Page::PartData, "Models", "Part data", icon::DATABASE, "Where the connectors of a part come from."),
    (Page::Compare, "Models", "Compare", icon::DIFF, "File › Compare with…: how two versions of a model are matched."),
    (
        Page::Balls,
        "Models",
        "Ball simulation",
        icon::PULSE,
        "How Simulate balls runs the balls: how finely it steps them and what they are made of. Every run takes them: a Fast video's and an agent's too.",
    ),
    (Page::Agents, "Advanced", "Agents", icon::ROBOT, "AI agents, such as Claude Code, that look at the open model and help set it up."),
    (Page::Developer, "Advanced", "Developer", icon::CODE, "Tools for working on Kinebrick itself."),
];

impl Page {
    fn name(self) -> &'static str {
        PAGES.iter().find(|p| p.0 == self).map_or("", |p| p.2)
    }

    /// From a page's name or its first word, any case (`--settings-page`).
    pub fn parse(s: &str) -> Option<Page> {
        let s = s.to_lowercase();
        PAGES
            .iter()
            .find(|p| {
                p.2.to_lowercase() == s || p.2.to_lowercase().split(' ').next() == Some(&s) || format!("{:?}", p.0).to_lowercase() == s
            })
            .map(|p| p.0)
    }

    /// Whether `a` and `b` differ on this page (its dot in the sidebar).
    fn changed(self, a: &settings::Settings, b: &settings::Settings) -> bool {
        match self {
            Page::General => a.splash != b.splash || a.rich_tooltips != b.rich_tooltips || a.update_check != b.update_check,
            Page::Appearance => false,
            Page::Keys => a.keys != b.keys,
            Page::Building => a.overlap != b.overlap || a.select_parts != b.select_parts || a.convert_on_open != b.convert_on_open,
            Page::Library => a.library != b.library,
            Page::PartData => a.ldcad_shadow != b.ldcad_shadow,
            Page::Compare => a.diff != b.diff,
            Page::Balls => a.balls != b.balls || a.ball_helpers != b.ball_helpers,
            Page::Agents => a.agents != b.agents,
            Page::Developer => a.developer != b.developer,
        }
    }

    /// Puts this page back to the defaults (Appearance through `act`, as it applies at once).
    fn reset(self, s: &mut settings::Settings, act: &mut UiActions) {
        let d = settings::Settings::default();
        match self {
            Page::General => {
                s.splash = d.splash;
                s.rich_tooltips = d.rich_tooltips;
                s.update_check = d.update_check;
            }
            Page::Appearance => {
                act.set_ui_scale = Some(d.ui_scale);
                act.set_background = Some(d.background);
                act.set_world = Some(d.world.clone());
                act.set_anti_aliasing = Some(d.anti_aliasing);
                act.set_dim_outside = Some(d.dim_outside);
                act.set_context_bar = Some(d.context_bar);
                // One edge width a frame: the build view's now, the Rendered view's below.
                act.set_edge_width = Some((false, d.edge_width));
                if (s.rendered_edge_width - d.rendered_edge_width).abs() > 0.001 {
                    s.rendered_edge_width = d.rendered_edge_width;
                    act.set_edge_width = Some((true, d.rendered_edge_width));
                }
            }
            Page::Keys => s.keys = d.keys,
            Page::Building => {
                s.overlap = d.overlap;
                s.select_parts = d.select_parts;
                s.convert_on_open = d.convert_on_open;
            }
            Page::Library => s.library = d.library,
            Page::PartData => s.ldcad_shadow = d.ldcad_shadow,
            Page::Compare => s.diff = d.diff,
            Page::Balls => {
                s.balls = d.balls;
                s.ball_helpers = d.ball_helpers;
            }
            Page::Agents => s.agents = d.agents,
            Page::Developer => s.developer = d.developer,
        }
    }
}

/// Every setting a search finds: (page, its label as shown, other words it goes by).
const ITEMS: &[(Page, &str, &str)] = &[
    (Page::General, "Splash screen", "start-up startup splash card full window none about"),
    (Page::General, "Rich tooltips", "help hover cards clips tooltips shift"),
    (Page::General, "Check for updates when the app opens", "update updates new version release upgrade github online"),
    (Page::Appearance, "UI size", "zoom scale bigger smaller interface"),
    (Page::Appearance, "Background", "colour color 3d view"),
    (Page::Appearance, "World map", "rendered view hdri lighting reflections"),
    (Page::Appearance, "Smooth edges", "anti-aliasing antialiasing msaa jagged"),
    (Page::Appearance, "Edge width", "line width edges outlines build view"),
    (Page::Appearance, "Edge width in the Rendered view", "line width edges outlines rendered"),
    (Page::Appearance, "Dim the rest in a submodel", "submodel fade dim"),
    (Page::Appearance, "Context bar", "selection bar actions toolbar"),
    (Page::Building, "Overlap check", "overlap collide drop slide fit"),
    (Page::Building, "Grid", "snap step angle stud toolbar"),
    (Page::Building, "A click selects only the part", "select submodel click q"),
    (Page::Building, "Convert what a model only draws when it opens", "pneumatic ldcad shock actuator cylinder open convert"),
    (Page::Library, "LDraw library", "ldraw official complete.zip folder download parts"),
    (Page::Library, "Unofficial parts", "parts tracker ldrawunf download"),
    (Page::Library, "Extra parts", "custom folder zip dat own"),
    (Page::PartData, "Use LDCad's shadow library", "ldcad shadow connectors connector data"),
    (Page::Compare, "Largest move", "diff compare move ldu studs versions"),
    (Page::Balls, "Sub-steps", "balls physics substeps simulation accuracy tunnelling"),
    (Page::Balls, "Solver iterations", "balls physics solver iterations piles stable"),
    (Page::Balls, "Contact margin", "balls physics contact prediction distance collision margin"),
    (Page::Balls, "Friction", "balls physics friction grip slide roll"),
    (Page::Balls, "Bounciness", "balls physics restitution bounce bouncy"),
    (Page::Balls, "Air drag", "balls physics damping drag air slow"),
    (Page::Balls, "Speed limit", "balls physics max speed velocity cap fly off"),
    (Page::Balls, "Keep balls in the sink", "balls sink fill pile keep goal exit"),
    (Page::Balls, "Keep balls on the floor", "balls floor table escaped spilled keep settle"),
    (Page::Balls, "Freeze balls at rest", "balls freeze rest static fixed settle cheap"),
    (Page::Balls, "Show ball-run helpers", "balls helpers sink input drop area bins markers boxes hide show"),
    (Page::Agents, "Let agents reach this window", "agents ai claude code mcp"),
    (Page::Developer, "Developer mode", "snap tuning connector editor debug"),
];

/// Whether `label` (one of [`ITEMS`]) is shown while searching for `filter` (lower case).
fn shows(filter: &str, label: &str) -> bool {
    filter.is_empty()
        || ITEMS.iter().filter(|i| i.1 == label).any(|i| {
            let text = format!("{} {}", i.1, i.2).to_lowercase();
            filter.split_whitespace().all(|w| text.contains(w))
        })
}

/// How many settings on `page` match `filter`.
fn count(page: Page, filter: &str) -> usize {
    if page == Page::Keys {
        return keymap::Cmd::ALL.iter().filter(|c| keymap::matches(**c, filter)).count();
    }
    ITEMS.iter().filter(|i| i.0 == page && shows(filter, i.1)).count()
}

fn page_id() -> egui::Id {
    egui::Id::unique("settings page")
}

fn search_id() -> egui::Id {
    egui::Id::unique("settings search")
}

/// Opens the window on `page` next time it shows (and remembers it for the run).
pub fn goto(ctx: &egui::Context, page: Page) {
    ctx.data_mut(|d| d.insert_temp(page_id(), page));
}

/// The window opens with its search cleared (and on the page it was last on).
pub fn opened(ctx: &egui::Context, search: Option<&str>) {
    ctx.data_mut(|d| d.insert_temp(search_id(), search.unwrap_or_default().to_string()));
}

/// The window, while `draft` holds the settings being edited. `saved` is what is in use (for the
/// dots of the pages that differ).
pub fn window(
    ui: &Ui,
    draft: &mut Option<settings::Settings>,
    saved: Option<&settings::Settings>,
    library: &mut library_ui::LibraryUi,
    ldcad_note: Option<&str>,
    act: &mut UiActions,
) {
    let Some(s) = draft else { return };
    let mut close = false;
    let mut capturing = false;
    let ctx = ui.ctx().clone();
    let mut page: Page = ctx.data(|d| d.get_temp(page_id())).unwrap_or(Page::General);
    let mut search: String = ctx.data(|d| d.get_temp(search_id())).unwrap_or_default();
    let frame = kit::dialog_frame().inner_margin(egui::Margin::ZERO);
    let modal = egui::Modal::new(egui::Id::unique("settings")).frame(frame).show(&ctx, |ui| {
        const W: f32 = 780.0;
        const SIDE: f32 = 200.0;
        let height = (ctx.content_rect().height() * 0.9).min(560.0);
        let body = height - 40.0 - 52.0 - 2.0;
        ui.set_width(W);
        ui.spacing_mut().item_spacing = vec2(0.0, 0.0);
        title_row(ui, &mut close);
        let line = |ui: &mut Ui| {
            let (r, _) = ui.allocate_exact_size(vec2(W, 1.0), Sense::hover());
            ui.painter().rect_filled(r, 0.0, P.border_weak);
        };
        line(ui);
        let filter = search.trim().to_lowercase();
        ui.horizontal_top(|ui| {
            ui.spacing_mut().item_spacing = vec2(0.0, 0.0);
            egui::Frame::new().fill(P.bg).inner_margin(egui::Margin::symmetric(8, 10)).show(ui, |ui| {
                ui.set_width(SIDE - 16.0);
                ui.set_height(body - 20.0);
                ui.vertical(|ui| sidebar(ui, &mut page, &mut search, s, saved));
            });
            let (r, _) = ui.allocate_exact_size(vec2(1.0, body), Sense::hover());
            ui.painter().rect_filled(r, 0.0, P.border_weak);
            ui.allocate_ui_with_layout(vec2(W - SIDE - 1.0, body), Layout::top_down(Align::Min), |ui| {
                ui.set_height(body);
                egui::ScrollArea::vertical().id_salt(("settings page", page.name())).auto_shrink([false, false]).show(ui, |ui| {
                    egui::Frame::new().inner_margin(egui::Margin { left: 20, right: 20, top: 16, bottom: 16 }).show(ui, |ui| {
                        ui.set_width(W - SIDE - 1.0 - 40.0);
                        ui.spacing_mut().item_spacing = vec2(space::L, space::M);
                        if let Some(e) = &library.error {
                            kit::note(ui, kit::Tone::Error, e, None);
                            ui.add_space(space::XL);
                        }
                        page_head(ui, page);
                        let p = Pager { filter: &filter, act: &mut *act };
                        capturing = draw_page(ui, page, s, library, ldcad_note, p);
                        elsewhere(ui, page, &filter, &mut page_switch(&ctx));
                    });
                });
            });
        });
        line(ui);
        let a = footer(ui, page, library.opening());
        act.save_settings |= a.save;
        close |= a.cancel;
        if a.reset {
            page.reset(s, act);
        }
    });
    // A Show in the matches elsewhere, or a search that left the page with nothing on it.
    if let Some(p) = ctx.data(|d| d.get_temp::<Page>(egui::Id::unique("settings goto"))) {
        page = p;
        ctx.data_mut(|d| d.remove::<Page>(egui::Id::unique("settings goto")));
    }
    ctx.data_mut(|d| {
        d.insert_temp(page_id(), page);
        d.insert_temp(search_id(), search);
    });
    // Esc while a key is being set only stops setting it.
    if close || (modal.should_close() && !act.save_settings && !capturing) {
        *draft = None;
    }
}

/// Asks for `page` to open next frame.
fn page_switch(ctx: &egui::Context) -> impl FnMut(Page) + '_ {
    move |p| {
        ctx.data_mut(|d| d.insert_temp(egui::Id::unique("settings goto"), p));
    }
}

/// The title row: 40 tall, the name and a close button.
fn title_row(ui: &mut Ui, close: &mut bool) {
    let (r, _) = ui.allocate_exact_size(vec2(ui.available_width(), 40.0), Sense::hover());
    ui.painter().text(pos2(r.left() + 16.0, r.center().y), egui::Align2::LEFT_CENTER, "Settings", kit::strong(size::TITLE), P.text);
    let x = egui::Rect::from_center_size(pos2(r.right() - 8.0 - 14.0, r.center().y), vec2(28.0, 28.0));
    if ui.put(x, kit::IconBtn::new(icon::X, "Close (Esc): throws the changes away")).clicked() {
        *close = true;
    }
}

/// The sidebar: the search field, then the pages under their groups.
fn sidebar(ui: &mut Ui, page: &mut Page, search: &mut String, s: &settings::Settings, saved: Option<&settings::Settings>) {
    let r = kit::search(ui, search, "Find a setting");
    let filter_now = search.trim().to_lowercase();
    // A search that leaves the open page empty moves to the first page with a match; so does Enter.
    let enter = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
    if !filter_now.is_empty()
        && (count(*page, &filter_now) == 0 || enter)
        && let Some(p) = PAGES.iter().map(|p| p.0).find(|p| count(*p, &filter_now) > 0)
    {
        *page = p;
    }
    ui.add_space(space::S);
    let mut group = "";
    for &(p, g, name, ic, _) in &PAGES {
        if g != group {
            group = g;
            ui.add_space(if p == PAGES[0].0 { space::M } else { space::XL });
            let caps = egui::RichText::new(g.to_uppercase()).font(kit::strong(size::CAPS)).color(P.text_weak).extra_letter_spacing(0.6);
            ui.horizontal(|ui| {
                ui.add_space(8.0);
                ui.label(caps);
            });
            ui.add_space(space::S);
        }
        let n = (!filter_now.is_empty()).then(|| count(p, &filter_now));
        let dot = saved.is_some_and(|saved| p.changed(s, saved));
        let resp = side_item(ui, name, ic, *page == p, n == Some(0), n, dot);
        if resp.clicked() {
            *page = p;
        }
        ui.add_space(1.0);
    }
}

/// A sidebar row: 28 tall, an icon, the name, and at the end a count (while searching) or the
/// accent dot of a page with changes.
fn side_item(ui: &mut Ui, name: &str, ic: &str, on: bool, dim: bool, n: Option<usize>, dot: bool) -> Response {
    let (r, resp) = ui.allocate_exact_size(vec2(ui.available_width(), 28.0), Sense::click());
    resp.widget_info(|| egui::WidgetInfo::selected(egui::Role::Tab, true, on, name));
    if ui.is_rect_visible(r) {
        let p = ui.painter();
        let bg = if on {
            P.accent_bg
        } else if resp.hovered() {
            P.raised
        } else {
            Color32::TRANSPARENT
        };
        p.rect_filled(r, radius::CONTROL, bg);
        let (ic_c, text_c) = match () {
            _ if on => (P.accent, Color32::from_rgb(0xf2, 0xf2, 0xec)),
            _ if dim => (P.text_faint, P.text_faint),
            _ if resp.hovered() => (Color32::WHITE, P.text),
            _ => (P.icon, Color32::from_rgb(0xd3, 0xd3, 0xcd)),
        };
        p.text(pos2(r.left() + 16.0, r.center().y), egui::Align2::CENTER_CENTER, ic, kit::font(16.0), ic_c);
        p.text(pos2(r.left() + 32.0, r.center().y), egui::Align2::LEFT_CENTER, name, kit::font(size::BODY), text_c);
        if let Some(n) = n.filter(|n| *n > 0) {
            p.text(pos2(r.right() - 8.0, r.center().y), egui::Align2::RIGHT_CENTER, n.to_string(), kit::mono(11.0), P.text_weak);
        } else if dot {
            p.circle_filled(pos2(r.right() - 11.0, r.center().y), 3.0, P.accent);
        }
    }
    let tip = if dot { format!("{name}: changed, not saved yet") } else { name.to_string() };
    resp.on_hover_cursor(egui::CursorIcon::PointingHand).on_hover_text(tip)
}

/// A page's title and what it is for.
fn page_head(ui: &mut Ui, page: Page) {
    let sub = PAGES.iter().find(|p| p.0 == page).map_or("", |p| p.4);
    ui.add(egui::Label::new(egui::RichText::new(page.name()).font(kit::strong(size::TITLE)).color(P.text)));
    ui.add_space(-2.0);
    ui.add(egui::Label::new(egui::RichText::new(sub).size(size::LABEL).color(P.text_weak)).wrap());
    ui.add_space(space::XL);
}

/// What a page draws with: the search, and the actions.
struct Pager<'a> {
    filter: &'a str,
    act: &'a mut UiActions,
}

impl Pager<'_> {
    /// A section: its caps header over a card of rows; left out when none of `labels` match.
    fn section(&mut self, ui: &mut Ui, title: &str, labels: &[&str], body: impl FnOnce(&mut Ui, &mut Rows)) {
        if !labels.iter().any(|l| shows(self.filter, l)) {
            return;
        }
        kit::section(ui, title, None, |_| {});
        ui.add_space(space::S);
        egui::Frame::new().fill(P.card).stroke(Stroke::new(1.0, P.border_weak)).corner_radius(radius::CARD).show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.spacing_mut().item_spacing.y = 0.0;
            let mut rows = Rows { filter: self.filter, n: 0 };
            body(ui, &mut rows);
        });
        ui.add_space(14.0);
    }
}

/// The rows of one card.
struct Rows<'a> {
    filter: &'a str,
    n: usize,
}

impl Rows<'_> {
    /// A row: `label` and one weak line of `desc` at the left, `control` at the right; a line
    /// above every row but the first. Left out when the search doesn't find `label`.
    fn row(&mut self, ui: &mut Ui, label: &str, desc: &str, topic: Option<&str>, control: impl FnOnce(&mut Ui)) {
        if !shows(self.filter, label) {
            return;
        }
        if self.n > 0 {
            let y = ui.cursor().top();
            ui.painter().hline(ui.max_rect().x_range(), y, Stroke::new(1.0, P.border_weak));
        }
        self.n += 1;
        egui::Frame::new().inner_margin(egui::Margin::symmetric(12, 9)).show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = space::XXL;
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    control(ui);
                    ui.with_layout(Layout::top_down(Align::Min), |ui| {
                        ui.spacing_mut().item_spacing.y = 2.0;
                        let l = ui.add(egui::Label::new(egui::RichText::new(label).size(size::BODY).color(P.text)).wrap());
                        if let Some(t) = topic {
                            l.help(t);
                        }
                        if !desc.is_empty() {
                            ui.add(egui::Label::new(egui::RichText::new(desc).size(size::SMALL).color(P.text_weak)).wrap());
                        }
                    });
                });
            });
        });
    }
}

/// An on/off switch: 32 × 18, the accent when on.
fn switch(ui: &mut Ui, on: &mut bool, what: &str) -> Response {
    let (r, mut resp) = ui.allocate_exact_size(vec2(32.0, 18.0), Sense::click());
    resp.widget_info(|| egui::WidgetInfo::selected(egui::Role::Switch, ui.is_enabled(), *on, what));
    if resp.clicked() {
        *on = !*on;
        resp.mark_changed();
    }
    if ui.is_rect_visible(r) {
        let t = ui.ctx().animate_bool_responsive(resp.id, *on);
        let p = ui.painter();
        let (fill, line) = if *on { (P.accent, P.accent) } else { (P.sunken, Color32::from_rgb(0x4a, 0x4a, 0x4a)) };
        let fill = if resp.hovered() && !*on { P.raised } else { fill };
        p.rect(r, 9.0, fill, Stroke::new(1.0, line), egui::StrokeKind::Inside);
        let x = egui::lerp((r.left() + 9.0)..=(r.right() - 9.0), t);
        let knob = if *on { P.on_accent } else { P.text_weak };
        p.circle_filled(pos2(x, r.center().y), 6.0, knob);
    }
    resp.on_hover_cursor(egui::CursorIcon::PointingHand)
}

/// A dropdown of `options` (value, name), the chosen one shown; returns the value picked.
fn dropdown<T: PartialEq + Clone>(ui: &mut Ui, id: &str, now: &T, options: &[(T, String)]) -> Option<T> {
    let shown = options.iter().find(|o| &o.0 == now).map_or_else(String::new, |o| o.1.clone());
    let mut picked = None;
    egui::ComboBox::from_id_salt(id).selected_text(shown).width(130.0).show_ui(ui, |ui| {
        for (v, name) in options {
            if ui.selectable_label(v == now, name).clicked() {
                picked = Some(v.clone());
            }
        }
    });
    picked
}

/// Draws `page`; returns whether a key is being set (Keys).
fn draw_page(
    ui: &mut Ui,
    page: Page,
    s: &mut settings::Settings,
    library: &mut library_ui::LibraryUi,
    ldcad_note: Option<&str>,
    mut p: Pager,
) -> bool {
    match page {
        Page::General => {
            p.section(ui, "Start-up", &["Splash screen"], |ui, rows| {
                rows.row(
                    ui,
                    "Splash screen",
                    "Card: in the middle, the app dimmed round it. Help › About shows the card either way.",
                    None,
                    |ui| {
                        let opts = [settings::SplashStyle::Card, settings::SplashStyle::Full, settings::SplashStyle::Off];
                        let chosen = opts.iter().position(|o| *o == s.splash).unwrap_or(0);
                        let names = [("Card", None), ("Full window", None), ("None", None)];
                        if let Some(i) = kit::segmented(ui, "splash", &names, chosen, false) {
                            s.splash = opts[i];
                        }
                    },
                );
            });
            p.section(ui, "Help", &["Rich tooltips"], |ui, rows| {
                rows.row(
                    ui,
                    "Rich tooltips",
                    "Rest the pointer on a control a moment longer and its card grows to a clip, what it needs and its keys. Shift shows it at once.",
                    None,
                    |ui| {
                        switch(ui, &mut s.rich_tooltips, "Rich tooltips");
                    },
                );
            });
            p.section(ui, "Updates", &["Check for updates when the app opens"], |ui, rows| {
                rows.row(
                    ui,
                    "Check for updates when the app opens",
                    "At most once a day, Kinebrick asks GitHub for the latest release. Nothing about you or your models is sent. Help › Check for updates asks at any time.",
                    Some("updates"),
                    |ui| {
                        switch(ui, &mut s.update_check, "Check for updates when the app opens");
                    },
                );
            });
        }
        Page::Appearance => appearance(ui, s, &mut p),
        Page::Keys => {
            let capturing = keymap::editor(ui, &mut s.keys, p.filter);
            if p.filter.is_empty() && ui.add(kit::Btn::secondary("All keys to the default").small()).clicked() {
                s.keys = keymap::Keymap::default();
            }
            return capturing;
        }
        Page::Building => {
            p.section(ui, "Placing", &["Overlap check", "Grid"], |ui, rows| {
                rows.row(
                    ui,
                    "Overlap check",
                    "A drop that would cut into a part slides to the next stop along its connection that fits; red if nothing near fits.",
                    Some("overlap"),
                    |ui| {
                        switch(ui, &mut s.overlap, "Overlap check");
                    },
                );
                rows.row(ui, "Grid", "What moves and turns land on. Set it with the toolbar's Grid button.", None, |ui| {
                    ui.label(egui::RichText::new(s.grid.label()).font(kit::mono(size::MONO)).color(P.text));
                });
            });
            p.section(ui, "Selecting", &["A click selects only the part"], |ui, rows| {
                rows.row(
                    ui,
                    "A click selects only the part",
                    "Off, a click on a part of a submodel selects the whole submodel, so a copy moves as one. The Select tool's toggle, Q.",
                    None,
                    |ui| {
                        switch(ui, &mut s.select_parts, "A click selects only the part");
                    },
                );
            });
            p.section(ui, "Opening models", &["Convert what a model only draws when it opens"], |ui, rows| {
                rows.row(
                    ui,
                    "Convert what a model only draws when it opens",
                    "LDCad pneumatics become ones that run; shocks, actuators and cylinders drawn as loose pieces become whole; LDCad flexible axles become editable ones. Off, Mechanics › Checks offers them.",
                    None,
                    |ui| {
                        switch(ui, &mut s.convert_on_open, "Convert on open");
                    },
                );
            });
        }
        Page::Library => {
            if ["LDraw library", "Unofficial parts", "Extra parts"].iter().any(|l| shows(p.filter, l)) {
                kit::card(ui, false, |ui| {
                    library.section(ui, &mut s.library, &mut p.act.library);
                })
                .response
                .help("parts-library");
            }
        }
        Page::PartData => {
            p.section(ui, "Connectors", &["Use LDCad's shadow library"], |ui, rows| {
                let mut desc = "LDCad's connector data (CC BY-SA 4.0), kept with the app. A part LDCad has data for uses it, unless our own data fixes that part.".to_string();
                if let Some(n) = ldcad_note {
                    desc = format!("{desc}\n{n}");
                }
                rows.row(ui, "Use LDCad's shadow library", &desc, None, |ui| {
                    switch(ui, &mut s.ldcad_shadow, "Use LDCad's shadow library");
                });
            });
        }
        Page::Compare => {
            p.section(ui, "Matching", &["Largest move"], |ui, rows| {
                let desc = format!(
                    "A part that moved further than this between the two versions shows as removed and added. {:.0} LDU = {:.1} studs; default {:.0}.",
                    s.diff.max_move,
                    s.diff.max_move / 20.0,
                    settings::DiffSettings::default().max_move
                );
                rows.row(ui, "Largest move", &desc, Some("compare"), |ui| {
                    ui.add(egui::DragValue::new(&mut s.diff.max_move).speed(1.0).range(1.0..=10_000.0).suffix(" LDU"));
                });
            });
        }
        Page::Agents => {
            p.section(ui, "This window", &["Let agents reach this window"], |ui, rows| {
                rows.row(
                    ui,
                    "Let agents reach this window",
                    "An agent can look at the open model, check it and suggest changes, each one undo step.",
                    Some("agents"),
                    |ui| {
                        switch(ui, &mut s.agents, "Let agents reach this window");
                    },
                );
                if s.agents {
                    rows.row(
                        ui,
                        "Let agents reach this window",
                        "Run the command once in a terminal to add Kinebrick to Claude Code.",
                        None,
                        |ui| {
                            if ui.add(kit::Btn::secondary("Copy the command").small()).help("agents").clicked() {
                                ui.ctx().copy_text(live::agent_command());
                            }
                        },
                    );
                }
            });
        }
        Page::Balls => {
            let labels = crate::ball_settings_ui::ROWS.map(|r| r.0);
            p.section(ui, "Stepping", &labels[..3], |ui, rows| {
                for (i, (label, desc)) in crate::ball_settings_ui::ROWS.iter().enumerate().take(3) {
                    rows.row(ui, label, desc, Some("ball-settings"), |ui| {
                        crate::ball_settings_ui::control(ui, i, &mut s.balls, 140.0);
                    });
                }
            });
            p.section(ui, "Balls", &labels[3..], |ui, rows| {
                for (i, (label, desc)) in crate::ball_settings_ui::ROWS.iter().enumerate().skip(3) {
                    rows.row(ui, label, desc, Some("ball-settings"), |ui| {
                        crate::ball_settings_ui::control(ui, i, &mut s.balls, 140.0);
                    });
                }
            });
            let keep = crate::ball_settings_ui::KEEP_ROWS.map(|r| r.0);
            p.section(ui, "Where balls end up", &keep, |ui, rows| {
                for (i, (label, desc)) in crate::ball_settings_ui::KEEP_ROWS.iter().enumerate() {
                    rows.row(ui, label, desc, Some("ball-keep"), |ui| {
                        let on = match i {
                            0 => &mut s.balls.keep_in_sink,
                            1 => &mut s.balls.keep_on_floor,
                            _ => &mut s.balls.freeze_at_rest,
                        };
                        switch(ui, on, label);
                    });
                }
            });
            p.section(ui, "While balls run", &[BALL_HELPERS.0], |ui, rows| {
                rows.row(ui, BALL_HELPERS.0, BALL_HELPERS.1, Some("ball-helpers"), |ui| {
                    switch(ui, &mut s.ball_helpers, BALL_HELPERS.0);
                });
            });
        }
        Page::Developer => {
            p.section(ui, "Tools", &["Developer mode"], |ui, rows| {
                rows.row(
                    ui,
                    "Developer mode",
                    "Snap tuning in the top bar (snapping's distances and weights), and the connector editor (View menu, and Edit connectors on a selected part).",
                    Some("connector-editor"),
                    |ui| {
                        switch(ui, &mut s.developer, "Developer mode");
                    },
                );
            });
        }
    }
    false
}

/// Settings › Appearance: what the View menu sets, applied at once (through `act`).
fn appearance(ui: &mut Ui, s: &mut settings::Settings, p: &mut Pager) {
    let mut set_ui_scale = None;
    let mut set_background = None;
    let mut set_world = None;
    let mut set_aa = None;
    let mut set_edge = None;
    let mut set_dim = None;
    let mut set_bar = None;
    p.section(ui, "Interface", &["UI size", "Context bar"], |ui, rows| {
        rows.row(ui, "UI size", "The whole UI, on top of the screen's own scale. Also Ctrl+Plus and Ctrl+Minus.", None, |ui| {
            let opts: Vec<(i32, String)> =
                settings::UI_SCALES.iter().map(|v| ((v * 100.0).round() as i32, format!("{:.0}%", v * 100.0))).collect();
            if let Some(v) = dropdown(ui, "ui size", &((s.ui_scale * 100.0).round() as i32), &opts) {
                set_ui_scale = Some(v as f32 / 100.0);
            }
        });
        rows.row(ui, "Context bar", "In Build, the bar of actions by the selection.", Some("context-bar"), |ui| {
            let mut on = s.context_bar;
            if switch(ui, &mut on, "Context bar").changed() {
                set_bar = Some(on);
            }
        });
    });
    p.section(
        ui,
        "3D view",
        &["Background", "Smooth edges", "Edge width", "Edge width in the Rendered view", "Dim the rest in a submodel"],
        |ui, rows| {
            rows.row(ui, "Background", "Behind the model in the build view.", Some("view-camera"), |ui| {
                let mut c = s.background;
                if egui::widgets::color_picker::color_edit_button_srgb(ui, &mut c).changed() {
                    set_background = Some(c);
                }
                ui.add_space(space::L);
                for (c, name) in settings::BACKGROUNDS.iter().rev() {
                    let (r, resp) = ui.allocate_exact_size(vec2(18.0, 18.0), Sense::click());
                    ui.painter().rect_filled(r, 3.0, Color32::from_rgb(c[0], c[1], c[2]));
                    let stroke = if *c == s.background { P.accent } else { P.border };
                    ui.painter().rect_stroke(r, 3.0, Stroke::new(1.0, stroke), egui::StrokeKind::Inside);
                    if resp.on_hover_text(*name).clicked() {
                        set_background = Some(*c);
                    }
                    ui.add_space(space::M);
                }
            });
            rows.row(ui, "Smooth edges", "Anti-aliasing: edges drawn without steps. Off is faster on a slow graphics card.", None, |ui| {
                let mut on = s.anti_aliasing;
                if switch(ui, &mut on, "Smooth edges").changed() {
                    set_aa = Some(on);
                }
            });
            let widths: Vec<(i32, String)> =
                (2..=8).map(|h| (h * 5, if h % 2 == 0 { format!("{} px", h / 2) } else { format!("{:.1} px", h as f32 / 2.0) })).collect();
            rows.row(ui, "Edge width", "The part edges in the build view.", None, |ui| {
                if let Some(v) = dropdown(ui, "edge width", &((s.edge_width * 10.0).round() as i32), &widths) {
                    set_edge = Some((false, v as f32 / 10.0));
                }
            });
            rows.row(ui, "Edge width in the Rendered view", "The part edges when View › Rendered is on.", None, |ui| {
                if let Some(v) = dropdown(ui, "rendered edge width", &((s.rendered_edge_width * 10.0).round() as i32), &widths) {
                    set_edge = Some((true, v as f32 / 10.0));
                }
            });
            rows.row(
                ui,
                "Dim the rest in a submodel",
                "While editing inside a submodel, the rest of the model is faded (and still can't be picked).",
                Some("submodels"),
                |ui| {
                    let mut on = s.dim_outside;
                    if switch(ui, &mut on, "Dim the rest in a submodel").changed() {
                        set_dim = Some(on);
                    }
                },
            );
        },
    );
    p.section(ui, "Rendered view", &["World map"], |ui, rows| {
        rows.row(ui, "World map", "The surroundings that light and reflect in View › Rendered.", None, |ui| {
            let opts: Vec<(String, String)> = rendered::WORLDS.iter().map(|(n, _)| (n.to_string(), n.to_string())).collect();
            if let Some(w) = dropdown(ui, "world", &s.world, &opts) {
                set_world = Some(w);
            }
        });
    });
    // Shown at once here; the app saves and applies them as from the View menu.
    let act = &mut *p.act;
    if let Some(v) = set_ui_scale {
        s.ui_scale = v;
        act.set_ui_scale = Some(v);
    }
    if let Some(c) = set_background {
        s.background = c;
        act.set_background = Some(c);
    }
    if let Some(w) = set_world {
        s.world = w.clone();
        act.set_world = Some(w);
    }
    if let Some(on) = set_aa {
        s.anti_aliasing = on;
        act.set_anti_aliasing = Some(on);
    }
    if let Some((rendered, w)) = set_edge {
        *(if rendered { &mut s.rendered_edge_width } else { &mut s.edge_width }) = w;
        act.set_edge_width = Some((rendered, w));
    }
    if let Some(on) = set_dim {
        s.dim_outside = on;
        act.set_dim_outside = Some(on);
    }
    if let Some(on) = set_bar {
        s.context_bar = on;
        act.set_context_bar = Some(on);
    }
}

/// While searching: what matches on the other pages, each with Show.
fn elsewhere(ui: &mut Ui, page: Page, filter: &str, goto: &mut impl FnMut(Page)) {
    if filter.is_empty() {
        return;
    }
    let mut found: Vec<(Page, String)> = ITEMS
        .iter()
        .filter(|i| i.0 != page && i.0 != Page::Keys && shows(filter, i.1))
        .map(|i| (i.0, format!("{} › {}", i.0.name(), i.1)))
        .collect();
    let keys = count(Page::Keys, filter);
    if page != Page::Keys && keys > 0 {
        found.push((Page::Keys, format!("Keys › {keys} command{}", if keys == 1 { "" } else { "s" })));
    }
    if found.is_empty() {
        return;
    }
    kit::section(ui, "On other pages", Some(&found.len().to_string()), |_| {});
    ui.add_space(space::S);
    egui::Frame::new().stroke(Stroke::new(1.0, P.border)).corner_radius(radius::CARD).inner_margin(egui::Margin::symmetric(12, 6)).show(
        ui,
        |ui| {
            ui.set_width(ui.available_width());
            for (p, text) in found {
                ui.allocate_ui_with_layout(vec2(ui.available_width(), 26.0), Layout::right_to_left(Align::Center), |ui| {
                    if ui.add(kit::Btn::ghost("Show").small()).clicked() {
                        goto(p);
                    }
                    ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
                        ui.add(egui::Label::new(egui::RichText::new(text).color(P.text_weak)).truncate());
                    });
                });
            }
        },
    );
}

/// What the footer's buttons did.
struct Foot {
    save: bool,
    cancel: bool,
    reset: bool,
}

/// The footer: Reset page and the file the page saves to at the left, Cancel and Save at the
/// right. Esc is the modal's (it only stops setting a key while one is set); Enter belongs to the
/// fields.
fn footer(ui: &mut Ui, page: Page, opening: bool) -> Foot {
    let mut f = Foot { save: false, cancel: false, reset: false };
    let (r, _) = ui.allocate_exact_size(vec2(ui.available_width(), 52.0), Sense::hover());
    let inner = r.shrink2(vec2(16.0, 12.0));
    ui.scope_builder(egui::UiBuilder::new().max_rect(inner).layout(Layout::left_to_right(Align::Center)), |ui| {
        ui.spacing_mut().item_spacing.x = space::L;
        f.reset = ui
            .add(kit::Btn::ghost("Reset page"))
            .on_hover_text(format!("Puts {} back to its defaults (nothing is saved until Save)", page.name()))
            .clicked();
        let path = if page == Page::Keys { keymap::path() } else { settings::path() };
        let name = path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
        ui.label(egui::RichText::new(name).font(kit::mono(11.5)).color(P.text_faint)).on_hover_text(format!("Saved in {}", path.display()));
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            let save = ui.add_enabled(!opening, kit::Btn::primary("Save"));
            let save = if opening { save.on_disabled_hover_text("Reading the new parts library…") } else { save };
            f.save = save.clicked();
            f.cancel = ui.add(kit::Btn::ghost("Cancel")).clicked();
        });
    });
    f
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pages_are_found_by_name_or_first_word() {
        assert_eq!(Page::parse("Parts library"), Some(Page::Library));
        assert_eq!(Page::parse("parts"), Some(Page::Library));
        assert_eq!(Page::parse("KEYS"), Some(Page::Keys));
        assert_eq!(Page::parse("partdata"), Some(Page::PartData));
        assert_eq!(Page::parse("nowhere"), None);
    }

    #[test]
    fn search_finds_settings_by_label_and_other_words() {
        assert!(shows("", "Grid"));
        assert!(shows("zoom", "UI size"));
        assert!(shows("ldcad shadow", "Use LDCad's shadow library"));
        assert!(!shows("zoom", "Grid"));
        assert_eq!(count(Page::Appearance, "edge"), 3, "smooth edges and both widths");
        assert_eq!(count(Page::Developer, "grid"), 0);
        assert!(count(Page::Keys, "grid") > 0);
    }

    #[test]
    fn every_row_label_is_searchable() {
        // Each label a page draws is in ITEMS (else a search would hide it for good).
        for p in PAGES.iter().map(|p| p.0).filter(|p| *p != Page::Keys) {
            assert!(count(p, "") > 0, "{p:?} has no searchable settings");
        }
    }
}
