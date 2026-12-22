//! User settings, saved as RON in the platform config folder and edited in the Settings dialog.

use serde::{Deserialize, Serialize};
use std::path::PathBuf;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    /// The LDraw library, the unofficial parts (what is left open is found on this machine) and
    /// the extra parts.
    pub library: kb_ldraw::LibraryChoice,
    pub diff: DiffSettings,
    /// The part palette's colour, recent parts and favourites.
    pub palette: crate::palette_ui::PaletteSettings,
    /// The Render window's choices.
    pub render: crate::render::RenderPrefs,
    /// How balls are simulated (the Balls tab and Settings › Ball simulation).
    pub balls: kb_physics::BallPhysics,
    /// While balls run, the ball-run helpers (input, sink, drop area, bins) are drawn; off, they
    /// show only while the input and sink are being placed.
    pub ball_helpers: bool,
    /// How snapping reaches and weighs (adjustable live in developer mode).
    pub snap: kb_editor::snap::SnapOptions,
    /// Developer mode: the Snap tuning window (in the top bar).
    pub developer: bool,
    /// Use LDCad's shadow library (the copy in `data/ldcad-shadow`): a part LDCad has data for
    /// or for what the part references takes LDCad's connectors unless our own data fixes it
    /// (`kb_partdata::PartDataStore::ldcad_for`).
    pub ldcad_shadow: bool,
    /// Build: the bar of actions by the selection (View menu).
    pub context_bar: bool,
    /// The 3D view's background, sRGB (View menu).
    pub background: [u8; 3],
    /// Inside a submodel, the rest of the model is dimmed (View menu); off, it shows as usual.
    pub dim_outside: bool,
    /// The Rendered view's world map (View menu).
    pub world: String,
    /// The Rendered view's floor and backdrop, sRGB (View › Rendered look); Fast renders take
    /// them too.
    pub floor: [u8; 3],
    pub backdrop: [u8; 3],
    /// Behind the model the light's own map (a photo's, say) instead of the backdrop colour.
    pub backdrop_map: bool,
    /// The floor only catches the model's shadows, over the backdrop.
    pub shadow_catcher: bool,
    /// The 3D view's edges are smoothed (View menu).
    pub anti_aliasing: bool,
    /// How early the Auto level of detail steps down from high (View menu).
    pub auto_quality: AutoQuality,
    /// The part edges' width in points, in the build view and in the Rendered view (View menu).
    pub edge_width: f32,
    pub rendered_edge_width: f32,
    /// The beta notice was closed once (it shows at the first start).
    pub beta_seen: bool,
    /// Build: the grid moves and turns land on (the toolbar's Grid button).
    pub grid: kb_editor::grid::Grid,
    /// Build: a drop that would cut into a part slides to a pose that fits (decision 12).
    pub overlap: bool,
    /// Build: a click selects only the clicked part, not its whole submodel (the Select tool's
    /// toggle).
    pub select_parts: bool,
    /// Opening a model converts what it only draws: loose shock, actuator and pneumatic pieces
    /// become whole, and LDCad pneumatics run (each one undo step).
    pub convert_on_open: bool,
    /// The keymap: saved in its own file, `keymap.ron` (only the keys changed).
    #[serde(skip)]
    pub keys: crate::keymap::Keymap,
    /// Models opened or saved lately, newest first (File › Open recent).
    pub recent: Vec<PathBuf>,
    /// The splash at start (and how Help › About shows it).
    pub splash: SplashStyle,
    /// Hover cards grow to their clip and keys when the pointer rests (`crate::help`).
    pub rich_tooltips: bool,
    /// The size of the whole UI, on top of the screen's own scale (View menu, Ctrl+Plus and
    /// Ctrl+Minus): below 1 fits more on a small screen.
    pub ui_scale: f32,
    /// Agents may reach the open window through `--mcp` (`crate::live`).
    pub agents: bool,
    /// The app asks GitHub for the latest release when it opens, at most once a day
    /// (`crate::update`).
    pub update_check: bool,
    /// When the last check that got an answer was (seconds since 1970), and the version the
    /// user chose to skip (a check at start doesn't offer it again).
    pub update_checked: u64,
    pub update_skip: String,
}

/// The UI sizes the keys step through.
pub const UI_SCALES: [f32; 12] = [0.5, 0.6, 0.67, 0.75, 0.8, 0.9, 1.0, 1.1, 1.25, 1.5, 1.75, 2.0];

/// The next UI size up (`up`) or down from `now`, which need not be one of [`UI_SCALES`]; at the
/// end, the end.
pub fn ui_scale_step(now: f32, up: bool) -> f32 {
    let next = if up { UI_SCALES.iter().find(|&&s| s > now + 0.001) } else { UI_SCALES.iter().rev().find(|&&s| s < now - 0.001) };
    next.copied().unwrap_or(if up { UI_SCALES[UI_SCALES.len() - 1] } else { UI_SCALES[0] })
}

#[cfg(test)]
#[test]
fn the_ui_size_steps_and_stops_at_the_ends() {
    assert_eq!(ui_scale_step(1.0, true), 1.1);
    assert_eq!(ui_scale_step(1.0, false), 0.9);
    assert_eq!(ui_scale_step(0.95, false), 0.9, "between steps: the next one down");
    assert_eq!(ui_scale_step(2.0, true), 2.0);
    assert_eq!(ui_scale_step(0.5, false), 0.5);
    assert_eq!(ui_scale_clamped(9.0), 2.0);
    assert_eq!(ui_scale_clamped(f32::NAN), 1.0);
}

/// A saved UI size, kept within [`UI_SCALES`] (a hand-edited file can't make the UI vanish).
pub fn ui_scale_clamped(s: f32) -> f32 {
    if s.is_finite() { s.clamp(UI_SCALES[0], UI_SCALES[UI_SCALES.len() - 1]) } else { 1.0 }
}

/// How the splash screen is drawn.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum SplashStyle {
    /// A card in the middle of the window, the app dimmed round it.
    #[default]
    Card,
    /// Over the whole window.
    Full,
    /// None at start (About still shows the card).
    Off,
}

/// The 3D view's background unless changed: the renderer's dark slate.
pub const DEFAULT_BACKGROUND: [u8; 3] = [41, 43, 48];

/// The View menu's ready-made backgrounds.
pub const BACKGROUNDS: [([u8; 3], &str); 6] = [
    (DEFAULT_BACKGROUND, "Slate (default)"),
    ([16, 16, 18], "Black"),
    ([88, 92, 100], "Mid grey"),
    ([200, 204, 210], "Light grey"),
    ([255, 255, 255], "White"),
    ([46, 62, 92], "Blue"),
];

/// The Rendered view's floor and backdrop unless changed: the renderer's light grey floor and
/// studio grey backdrop ([`kb_render::FLOOR`], [`kb_render::BACKDROP`] in sRGB).
pub const DEFAULT_FLOOR: [u8; 3] = [231, 231, 231];
pub const DEFAULT_BACKDROP: [u8; 3] = [173, 173, 173];

/// View › Rendered look's ready-made floors and backdrops.
pub const FLOORS: [([u8; 3], &str); 6] = [
    (DEFAULT_FLOOR, "Light grey (default)"),
    ([250, 250, 250], "White"),
    ([140, 142, 146], "Mid grey"),
    ([52, 54, 58], "Dark grey"),
    ([150, 110, 72], "Wood"),
    ([70, 110, 160], "Blue"),
];
pub const BACKDROPS: [([u8; 3], &str); 6] = [
    (DEFAULT_BACKDROP, "Studio grey (default)"),
    ([255, 255, 255], "White"),
    ([96, 98, 104], "Dark grey"),
    ([12, 12, 14], "Black"),
    ([120, 160, 210], "Sky blue"),
    ([46, 62, 92], "Night blue"),
];

/// An sRGB colour in linear light, as the renderer takes it.
pub fn linear(c: [u8; 3]) -> [f32; 3] {
    c.map(|v| {
        let v = f32::from(v) / 255.0;
        if v <= 0.04045 { v / 12.92 } else { ((v + 0.055) / 1.055).powf(2.4) }
    })
}

#[cfg(test)]
#[test]
fn the_default_floor_and_backdrop_are_the_renderers() {
    for (srgb, lin) in [(DEFAULT_FLOOR, kb_render::FLOOR), (DEFAULT_BACKDROP, kb_render::BACKDROP)] {
        for (a, b) in linear(srgb).iter().zip(lin) {
            assert!((a - b).abs() < 0.004, "{srgb:?} is {a}, not {b}");
        }
    }
}

/// How many models File › Open recent lists.
const RECENT: usize = 10;

impl Default for Settings {
    fn default() -> Self {
        Self {
            library: Default::default(),
            diff: Default::default(),
            palette: Default::default(),
            render: Default::default(),
            balls: Default::default(),
            ball_helpers: false,
            snap: Default::default(),
            developer: false,
            ldcad_shadow: true,
            context_bar: true,
            background: DEFAULT_BACKGROUND,
            dim_outside: true,
            world: crate::rendered::WORLDS[0].0.to_string(),
            floor: DEFAULT_FLOOR,
            backdrop: DEFAULT_BACKDROP,
            backdrop_map: false,
            shadow_catcher: false,
            anti_aliasing: true,
            auto_quality: AutoQuality::default(),
            edge_width: 1.0,
            rendered_edge_width: 1.0,
            beta_seen: false,
            grid: Default::default(),
            overlap: true,
            select_parts: false,
            convert_on_open: true,
            keys: Default::default(),
            recent: Vec::new(),
            splash: SplashStyle::default(),
            rich_tooltips: true,
            ui_scale: 1.0,
            agents: false,
            update_check: true,
            update_checked: 0,
            update_skip: String::new(),
        }
    }
}

impl Settings {
    /// Puts `path` first in the recent models (once; the oldest drop off past [`RECENT`]).
    pub fn note_recent(&mut self, path: &std::path::Path) {
        let path = std::path::absolute(path).unwrap_or_else(|_| path.to_path_buf());
        self.recent.retain(|p| !same_file(p, &path));
        self.recent.insert(0, path);
        self.recent.truncate(RECENT);
    }

    /// Takes what applies at once from `live` (the View menu's choices, which Settings ›
    /// Appearance also sets, and the recent models): a draft saved later keeps them as they are
    /// now.
    pub fn keep_live(&mut self, live: &Settings) {
        self.ui_scale = live.ui_scale;
        self.background = live.background;
        self.world = live.world.clone();
        self.floor = live.floor;
        self.backdrop = live.backdrop;
        self.backdrop_map = live.backdrop_map;
        self.shadow_catcher = live.shadow_catcher;
        self.anti_aliasing = live.anti_aliasing;
        self.auto_quality = live.auto_quality;
        self.edge_width = live.edge_width;
        self.rendered_edge_width = live.rendered_edge_width;
        self.dim_outside = live.dim_outside;
        self.context_bar = live.context_bar;
        self.recent = live.recent.clone();
        self.update_checked = live.update_checked;
        self.update_skip = live.update_skip.clone();
    }
}

/// How long the Auto level of detail keeps parts in high detail.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum AutoQuality {
    High,
    #[default]
    Medium,
    Low,
}

impl AutoQuality {
    /// A part this many pixels in radius or more is drawn in high detail. Past about 120 the
    /// facets of a 16-sided hole or stud begin to show.
    pub fn high_px(self) -> f32 {
        match self {
            Self::High => 120.0,
            Self::Medium => 200.0,
            Self::Low => 400.0,
        }
    }
}

/// Paths naming the same file (Windows paths ignore case).
pub fn same_file(a: &std::path::Path, b: &std::path::Path) -> bool {
    if cfg!(windows) { a.as_os_str().eq_ignore_ascii_case(b.as_os_str()) } else { a == b }
}

/// Model diff matching (see `kb_mesh::diff::DiffOptions`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct DiffSettings {
    /// Parts further apart than this (LDU) are never paired: they show as removed + added.
    pub max_move: f64,
}

impl Default for DiffSettings {
    fn default() -> Self {
        Self { max_move: kb_mesh::diff::DiffOptions::default().max_move }
    }
}

impl DiffSettings {
    pub fn options(&self) -> kb_mesh::diff::DiffOptions {
        kb_mesh::diff::DiffOptions { max_move: self.max_move, ..Default::default() }
    }
}

/// Writes `text` to `p` whole: into a file beside it, then moved over it, so another window
/// reading it at the same moment sees the old file or the new one, never a half-written one.
pub fn write_whole(p: &std::path::Path, text: &str) -> Result<(), String> {
    let tmp = p.with_extension(format!("tmp-{}", std::process::id()));
    std::fs::write(&tmp, text).map_err(|e| format!("{}: {e}", tmp.display()))?;
    // Windows refuses the move while another window has the file open to read it: a moment later
    // it is free.
    let mut last = None;
    for _ in 0..20 {
        match std::fs::rename(&tmp, p) {
            Ok(()) => return Ok(()),
            Err(e) => last = Some(e),
        }
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    let _ = std::fs::remove_file(&tmp);
    Err(format!("{}: {}", p.display(), last.map_or_else(String::new, |e| e.to_string())))
}

/// Where settings live: `settings.ron` in the config folder ([`kb_sim::paths::config_dir`]).
pub fn path() -> PathBuf {
    kb_sim::paths::config_dir().join("settings.ron")
}

impl Settings {
    /// The saved settings and keymap, or the defaults (with a warning if a file is unreadable).
    pub fn load() -> Self {
        Self::load_read().0
    }

    /// [`Settings::load`], and whether they were read from the file (not the defaults, which name
    /// no library: what is swept at the start must not go by them).
    pub fn load_read() -> (Self, bool) {
        let (s, read) = Self::load_file();
        (Self { keys: crate::keymap::Keymap::load(), ..s }, read)
    }

    fn load_file() -> (Self, bool) {
        let p = path();
        match std::fs::read_to_string(&p) {
            Ok(text) => match ron::from_str(&text) {
                Ok(s) => (s, true),
                Err(e) => {
                    eprintln!("settings: {}: {e}; using defaults", p.display());
                    (Self::default(), false)
                }
            },
            Err(_) => (Self::default(), false),
        }
    }

    pub fn save(&self) -> Result<(), String> {
        let p = path();
        let text = ron::ser::to_string_pretty(self, ron::ser::PrettyConfig::default()).map_err(|e| e.to_string())?;
        if let Some(dir) = p.parent() {
            std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        }
        write_whole(&p, &text)?;
        self.keys.save()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_whole_write_replaces_the_file_and_leaves_nothing_beside_it() {
        let dir = std::env::temp_dir().join(format!("kb-write-whole-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join("settings.ron");
        write_whole(&p, "first").unwrap();
        write_whole(&p, "second").unwrap();
        assert_eq!(std::fs::read_to_string(&p).unwrap(), "second");
        assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 1);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn recent_models_are_newest_first_once_and_capped() {
        let mut s = Settings::default();
        for i in 0..12 {
            s.note_recent(std::path::Path::new(&format!("m{i}.ldr")));
        }
        s.note_recent(std::path::Path::new("m5.ldr"));
        let names: Vec<String> = s.recent.iter().map(|p| p.file_name().unwrap().to_string_lossy().into_owned()).collect();
        assert_eq!(names.len(), RECENT);
        assert_eq!(names[..3], ["m5.ldr", "m11.ldr", "m10.ldr"]);
        assert_eq!(names.iter().filter(|n| *n == "m5.ldr").count(), 1);
        assert!(s.recent.iter().all(|p| p.is_absolute()));
    }

    #[test]
    fn round_trips_and_fills_missing_fields() {
        let s = Settings { diff: DiffSettings { max_move: 250.0 }, ..Default::default() };
        let text = ron::ser::to_string_pretty(&s, ron::ser::PrettyConfig::default()).unwrap();
        assert_eq!(ron::from_str::<Settings>(&text).unwrap(), s);
        assert_eq!(ron::from_str::<Settings>("()").unwrap(), Settings::default());
        assert_eq!(ron::from_str::<Settings>("(diff: ())").unwrap().diff.max_move, 100.0);
    }

    #[test]
    fn the_chosen_libraries_round_trip_and_old_files_leave_them_open() {
        let library = kb_ldraw::LibraryChoice {
            official: Some(PathBuf::from("G:/LDraw libraries/complete.zip")),
            unofficial: Some(PathBuf::from("/home/me/ldraw/Unofficial")),
            extra: vec![PathBuf::from("D:/My parts"), PathBuf::from("/media/usb/pack.zip")],
        };
        let s = Settings { library: library.clone(), ..Default::default() };
        let text = ron::ser::to_string_pretty(&s, ron::ser::PrettyConfig::default()).unwrap();
        assert_eq!(ron::from_str::<Settings>(&text).unwrap().library, library);
        assert_eq!(ron::from_str::<Settings>("(library: (official: None))").unwrap().library, Default::default());
        assert_eq!(ron::from_str::<Settings>("(developer: true)").unwrap().library, Default::default());
    }
}
