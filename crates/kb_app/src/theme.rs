//! How the app looks: one dark theme built from named colour tokens, the bundled fonts and the
//! spacing, type and radius scales: the tokens of the pane kit (`kit.rs`). The structure is shared with the FS25 editor
//! (`fs25_editor/crates/editor-app/src/theme.rs`); the colours are Kinebrick's own, from its logo.
//! Panels take colours from [`P`] instead of hard-coding them.

use egui::{Color32, CornerRadius, FontData, FontDefinitions, FontFamily, FontId, Margin, Shadow, Stroke, TextStyle, Visuals};
use std::sync::Arc;

/// The colour tokens.
pub struct Palette {
    /// Behind the panes: tab bars and the gaps between panes.
    pub bg: Color32,
    /// Panels and pane bodies.
    pub panel: Color32,
    /// A list beside a page (the manual's), between the panel and what is behind it.
    pub nav: Color32,
    /// Buttons, fields and other controls at rest.
    pub raised: Color32,
    pub raised_hover: Color32,
    /// Text fields (darker than panels).
    pub sunken: Color32,
    pub border: Color32,
    pub text: Color32,
    pub text_weak: Color32,
    /// Selection, keyboard focus and primary buttons.
    pub accent: Color32,
    pub accent_hover: Color32,
    /// Selected rows and text selection behind the text.
    pub accent_bg: Color32,
    /// Text on an accent fill (the lime is light, so dark text).
    pub on_accent: Color32,
    /// Things that go well (turning trains, accepted fixes).
    pub ok: Color32,
    pub warn: Color32,
    /// Behind a warning note (the manual's notes).
    pub warn_bg: Color32,
    pub error: Color32,
    /// Text drawn over the 3D view, and the dark plate behind it.
    pub overlay_label: Color32,
    pub overlay_bg: Color32,
    /// Model diff: parts added, removed (drawn as ghosts), moved, and recoloured or swapped.
    pub diff_added: Color32,
    pub diff_removed: Color32,
    pub diff_moved: Color32,
    pub diff_changed: Color32,
    /// Running backward (the Play tab's knobs); forward is the accent. The `_dim` pair are the
    /// knobs' scales.
    pub reverse: Color32,
    pub reverse_dim: Color32,
    pub accent_dim: Color32,
    /// Cards inside a pane (a step up from the panel), and the weaker border round them.
    pub card: Color32,
    pub border_weak: Color32,
    /// Icons at rest, and the faintest grey (decoration only: too dim for text).
    pub icon: Color32,
    pub text_faint: Color32,
    /// Behind and round status notes and chips.
    pub ok_bg: Color32,
    pub ok_line: Color32,
    pub warn_line: Color32,
    pub error_bg: Color32,
    pub error_line: Color32,
}

/// Kinebrick's palette: the logo's charcoal greys and its lime as the one accent.
pub const P: Palette = Palette {
    bg: Color32::from_rgb(0x16, 0x16, 0x16),
    panel: Color32::from_rgb(0x1f, 0x1f, 0x1f),
    nav: Color32::from_rgb(0x1a, 0x1a, 0x1a),
    raised: Color32::from_rgb(0x2a, 0x2a, 0x2a),
    raised_hover: Color32::from_rgb(0x34, 0x34, 0x34),
    sunken: Color32::from_rgb(0x14, 0x14, 0x14),
    border: Color32::from_rgb(0x36, 0x36, 0x36),
    text: Color32::from_rgb(0xe6, 0xe6, 0xe1),
    text_weak: Color32::from_rgb(0x9d, 0x9d, 0x96),
    accent: Color32::from_rgb(0xb6, 0xf2, 0x4e),
    accent_hover: Color32::from_rgb(0xcc, 0xff, 0x7a),
    accent_bg: Color32::from_rgb(0x2f, 0x3a, 0x1d),
    on_accent: Color32::from_rgb(0x14, 0x14, 0x14),
    ok: Color32::from_rgb(0x8c, 0xe0, 0x8c),
    warn: Color32::from_rgb(0xf5, 0xb8, 0x41),
    warn_bg: Color32::from_rgb(0x2a, 0x24, 0x16),
    error: Color32::from_rgb(0xff, 0x6a, 0x5c),
    overlay_label: Color32::from_rgb(0xec, 0xee, 0xf2),
    overlay_bg: Color32::from_rgba_premultiplied(0x11, 0x12, 0x14, 0xc8),
    diff_added: Color32::from_rgb(0x5c, 0xd0, 0x6a),
    diff_removed: Color32::from_rgb(0xef, 0x5b, 0x5b),
    diff_moved: Color32::from_rgb(0x4c, 0x8d, 0xff),
    diff_changed: Color32::from_rgb(0xe6, 0xa2, 0x3c),
    reverse: Color32::from_rgb(0x7a, 0xa7, 0xff),
    reverse_dim: Color32::from_rgb(0x3d, 0x5a, 0x8a),
    accent_dim: Color32::from_rgb(0x4d, 0x6a, 0x24),
    card: Color32::from_rgb(0x25, 0x25, 0x25),
    border_weak: Color32::from_rgb(0x30, 0x30, 0x30),
    icon: Color32::from_rgb(0xc9, 0xc9, 0xc3),
    text_faint: Color32::from_rgb(0x6f, 0x6f, 0x69),
    ok_bg: Color32::from_rgb(0x1d, 0x2a, 0x1d),
    ok_line: Color32::from_rgb(0x2f, 0x4a, 0x2f),
    warn_line: Color32::from_rgb(0x4a, 0x3a, 0x17),
    error_bg: Color32::from_rgb(0x2e, 0x1c, 0x1a),
    error_line: Color32::from_rgb(0x5a, 0x2a, 0x24),
};

/// The colours of link kinds: list dots in the Mechanics pane and markers in the view.
#[derive(Debug)]
pub struct Kinds {
    pub turn: Color32,
    pub slide: Color32,
    /// Gears and chains.
    pub gear: Color32,
    pub ratio: Color32,
    pub cam: Color32,
    pub rigid: Color32,
    /// A removed link: drawn as a ring, not a dot.
    pub removed: Color32,
}

pub const K: Kinds = Kinds {
    turn: Color32::from_rgb(0x4f, 0x9c, 0xf0),
    slide: Color32::from_rgb(0x4c, 0xc3, 0x8a),
    gear: Color32::from_rgb(0xf0, 0xa0, 0x4f),
    ratio: Color32::from_rgb(0xb4, 0x8c, 0xf2),
    cam: Color32::from_rgb(0xef, 0x7f, 0xb4),
    rigid: Color32::from_rgb(0x8a, 0x92, 0x9c),
    removed: Color32::from_rgb(0xe5, 0x53, 0x4b),
};

/// The type scale (points). Body is egui's Body style; the rest are for the pane kit.
pub mod size {
    /// A pane's title (the selected part).
    pub const TITLE: f32 = 15.0;
    /// A card's heading.
    pub const HEADING: f32 = 14.0;
    pub const BODY: f32 = 13.0;
    /// Property labels and short notes.
    pub const LABEL: f32 = 12.0;
    pub const SMALL: f32 = 11.5;
    /// Section headers, in capitals.
    pub const CAPS: f32 = 11.0;
    pub const MONO: f32 = 12.0;
}

/// The spacing scale (points).
pub mod space {
    pub const S: f32 = 4.0;
    pub const M: f32 = 6.0;
    pub const L: f32 = 8.0;
    pub const XL: f32 = 12.0;
    pub const XXL: f32 = 16.0;
}

/// Corner radii (points): tags, controls, notes, cards. Chips are pills.
pub mod radius {
    pub const TAG: u8 = 3;
    pub const CONTROL: u8 = 4;
    pub const NOTE: u8 = 5;
    pub const CARD: u8 = 6;
}

/// The family for headings (Inter SemiBold).
pub fn strong() -> FontFamily {
    FontFamily::Name("strong".into())
}

/// Menus stay grey: chosen entries (open panes, Drive mode) get a neutral fill and plain text
/// instead of the accent. Called first thing in a menu.
pub fn plain_menu(ui: &mut egui::Ui) {
    let s = &mut ui.visuals_mut().selection;
    s.bg_fill = P.raised;
    s.stroke = Stroke::new(1.0, P.text);
}

/// The base step of egui's own spacing, and its corner radius.
const SPACE: f32 = space::S;
const RADIUS: u8 = radius::CONTROL;

/// Installs the theme, fonts and style. Called once at start.
pub fn install(ctx: &egui::Context) {
    ctx.set_fonts(fonts());
    // Dark whatever the system uses.
    ctx.set_theme(egui::ThemePreference::Dark);
    ctx.set_visuals_of(egui::Theme::Dark, visuals());
    ctx.style_mut_of(egui::Theme::Dark, |style| {
        style.text_styles = [
            (TextStyle::Small, FontId::proportional(11.5)),
            (TextStyle::Body, FontId::proportional(size::BODY)),
            (TextStyle::Button, FontId::proportional(size::BODY)),
            (TextStyle::Monospace, FontId::monospace(13.0)),
            (TextStyle::Heading, FontId::new(16.0, strong())),
        ]
        .into();
        let s = &mut style.spacing;
        s.item_spacing = egui::vec2(1.5 * SPACE, SPACE);
        s.button_padding = egui::vec2(2.0 * SPACE, SPACE);
        s.interact_size.y = 24.0;
        s.window_margin = Margin::same(12);
        s.menu_margin = Margin::same(4);
        s.indent = 16.0;
        s.icon_spacing = SPACE + 1.0;
        s.combo_height = 300.0;
    });
}

fn visuals() -> Visuals {
    let mut v = Visuals::dark();
    let radius = CornerRadius::same(RADIUS);
    v.override_text_color = None;
    v.weak_text_color = Some(P.text_weak);
    v.hyperlink_color = P.accent_hover;
    v.faint_bg_color = Color32::from_rgb(0x23, 0x23, 0x23);
    v.extreme_bg_color = P.sunken;
    v.text_edit_bg_color = Some(P.sunken);
    v.code_bg_color = P.sunken;
    v.warn_fg_color = P.warn;
    v.error_fg_color = P.error;
    v.panel_fill = P.panel;
    // Menus, popups and tooltips are cards (style guide › Menus); dialogs set `panel` themselves.
    v.window_fill = P.card;
    v.window_stroke = Stroke::new(1.0, P.border);
    v.window_corner_radius = CornerRadius::same(2 * RADIUS);
    v.menu_corner_radius = CornerRadius::same(RADIUS + 2);
    v.window_shadow = Shadow { offset: [0, 8], blur: 24, spread: 0, color: Color32::from_black_alpha(140) };
    v.popup_shadow = Shadow { offset: [0, 8], blur: 24, spread: 0, color: Color32::from_black_alpha(115) };
    v.selection.bg_fill = P.accent_bg;
    v.selection.stroke = Stroke::new(1.0, P.accent_hover);
    v.text_cursor.stroke = Stroke::new(2.0, P.accent_hover);
    v.striped = true;
    v.indent_has_left_vline = true;
    v.collapsing_header_frame = false;
    v.slider_trailing_fill = true;

    let w = &mut v.widgets;
    w.noninteractive.bg_fill = P.panel;
    w.noninteractive.weak_bg_fill = P.panel;
    w.noninteractive.bg_stroke = Stroke::new(1.0, P.border);
    w.noninteractive.fg_stroke = Stroke::new(1.0, P.text);
    w.noninteractive.corner_radius = radius;
    for (state, fill, stroke, text) in [
        (&mut w.inactive, P.raised, P.raised, P.text),
        (&mut w.hovered, P.raised_hover, P.raised_hover, Color32::WHITE),
        (&mut w.active, P.accent_bg, P.accent, Color32::WHITE),
        (&mut w.open, P.raised_hover, P.border, P.text),
    ] {
        state.bg_fill = fill;
        state.weak_bg_fill = fill;
        state.bg_stroke = Stroke::new(1.0, stroke);
        state.fg_stroke = Stroke::new(1.0, text);
        state.corner_radius = radius;
        state.expansion = 0.0;
    }
    v
}

fn fonts() -> FontDefinitions {
    let mut fonts = FontDefinitions::default();
    let mut add = |name: &str, data: &'static [u8]| {
        fonts.font_data.insert(name.to_owned(), Arc::new(FontData::from_static(data)));
    };
    add("inter", include_bytes!("../assets/fonts/Inter-Regular.ttf"));
    add("inter-semibold", include_bytes!("../assets/fonts/Inter-SemiBold.ttf"));
    add("jetbrains-mono", include_bytes!("../assets/fonts/JetBrainsMono-Regular.ttf"));
    // Phosphor icons (regular), on private-use code points (`kit::icon`).
    add("phosphor", include_bytes!("../assets/fonts/Phosphor-Regular.ttf"));
    // In front of egui's own fonts, which stay as fallbacks (symbols such as ✔ ✖ ⚠).
    let front = |fonts: &mut FontDefinitions, family: FontFamily, names: &[&str]| {
        let list = fonts.families.entry(family).or_default();
        for (i, n) in names.iter().enumerate() {
            list.insert(i, (*n).to_owned());
        }
    };
    front(&mut fonts, FontFamily::Proportional, &["inter"]);
    front(&mut fonts, FontFamily::Monospace, &["jetbrains-mono"]);
    // Headings: SemiBold, then the proportional list for anything it lacks.
    let mut strong_list = vec!["inter-semibold".to_owned()];
    strong_list.extend(fonts.families[&FontFamily::Proportional].iter().cloned());
    fonts.families.insert(strong(), strong_list);
    // First: Inter and egui's icon font have glyphs on some of the same code points. The vendored
    // Phosphor is subset to private-use code points, so it covers nothing else.
    for family in [FontFamily::Proportional, FontFamily::Monospace, strong()] {
        fonts.families.entry(family).or_default().insert(0, "phosphor".to_owned());
    }
    fonts
}
