//! The Palette pane (editor plan E2): a category list, a search box and a grid of part thumbnails,
//! with the colour strip at its right end.

use crate::bin_resolve::{PartLinks, Resolver};
use crate::common_colours::CommonColours;
use crate::help::HelpExt;
use crate::palette_sources::Found;
use crate::thumbs::{Angle, Badges, TILE, ThumbKey};
use crate::view::ModelView;
use kb_editor::palette::{KINEBRICK, Node, PaletteIndex, PaletteRules, SHAPE};
use kb_editor::partbin::PartBin;
use kb_ldraw::{ColorCode, Library, PartName};
use kb_mesh::MeshKey;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::Arc;
use std::sync::mpsc::{Receiver, channel};

/// The lists above the category tree.
pub const RECENT: &str = "Recent";
pub const FAVOURITES: &str = "Favourites";
pub const IN_MODEL: &str = "In this model";
/// The first name of a parts bin's path (then the bin's name).
pub const BINS: &str = "Parts bins";
/// The lists that are not categories of a sorting.
const SPECIAL: [&str; 4] = [RECENT, FAVOURITES, IN_MODEL, BINS];

/// Search results shown at most.
const SEARCH_LIMIT: usize = 300;
/// A tile with its padding.
/// The tile sizes the Size slider offers (pixels; thumbnails are rendered at [`TILE`], so they stay
/// sharp up to it and soften a little above).
pub const TILE_MIN: u32 = 32;
pub const TILE_MAX: u32 = 96;

/// A grid cell for tiles of `settings.tile` pixels.
fn cell(settings: &PaletteSettings) -> f32 {
    settings.tile.clamp(TILE_MIN, TILE_MAX) as f32 + 10.0
}

/// The index, and the outside sortings on their way.
type IndexJob = (PaletteIndex, Receiver<Found>);

/// The palette's saved choices (in `settings.ron`).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct PaletteSettings {
    /// The colour new parts get.
    pub colour: u32,
    /// Recently used colours, newest first.
    pub colours: Vec<u32>,
    /// Recently added parts (file names), newest first.
    pub recent: Vec<String>,
    pub favourites: Vec<String>,
    /// Tiles show, and new parts get, each part's most common colour (where known).
    pub common_colours: bool,
    /// Categories and search list common parts first (each tier in its usual order).
    pub common_first: bool,
    /// The colour picker lists only the colours the selected part comes in.
    pub made_colours_only: bool,
    /// The sorting of the category tree (a [`kb_editor::palette::Sorting`] id).
    pub sorting: String,
    /// Thumbnail angles set for parts (file name → turns about X, Y, Z in degrees).
    pub angles: std::collections::BTreeMap<String, Angle>,
    /// Imported parts bins (LDCad `.pbg`), in import order.
    pub bins: Vec<PartBin>,
    /// A bin's tiles count down: what it holds less what the model already uses.
    pub bin_deplete: bool,
    /// Parts to use for bin parts the library lacks (file name → file name), for every bin.
    pub overrides: std::collections::BTreeMap<String, String>,
    /// The tiles' size (pixels, [`TILE_MIN`] to [`TILE_MAX`]): smaller fits more on a small
    /// screen.
    pub tile: u32,
    /// Printed and stickered parts are left out (the plain part is there).
    pub hide_decorated: bool,
    /// Bin parts the user chose to leave missing (file names): listed, but not asked about again.
    pub left_missing: Vec<String>,
}

impl Default for PaletteSettings {
    fn default() -> Self {
        // Light bluish grey, Technic's most common colour.
        Self {
            colour: 71,
            colours: vec![71, 0, 15, 4, 1, 14],
            recent: Vec::new(),
            favourites: Vec::new(),
            common_colours: false,
            common_first: false,
            made_colours_only: false,
            sorting: KINEBRICK.to_string(),
            angles: Default::default(),
            bins: Vec::new(),
            bin_deplete: false,
            overrides: Default::default(),
            tile: TILE,
            hide_decorated: false,
            left_missing: Vec::new(),
        }
    }
}

/// Parts the usual view can't show, with the turn that does. A gear ring quarter is flat and thin.
const DEFAULT_ANGLES: [(&str, Angle); 1] = [("24121.dat", [-90, 0, 0])];

/// The thumbnail angle of a part nobody has set one for.
fn default_angle(name: &PartName) -> Angle {
    let name = name.to_string();
    DEFAULT_ANGLES.iter().find(|(part, _)| *part == name).map_or([0; 3], |(_, angle)| *angle)
}

impl PaletteSettings {
    pub fn used_part(&mut self, name: &PartName) {
        let n = name.to_string();
        self.recent.retain(|r| *r != n);
        self.recent.insert(0, n);
        self.recent.truncate(30);
    }

    pub fn used_colour(&mut self, c: ColorCode) {
        self.colour = c.0;
        self.colours.retain(|&x| x != c.0);
        self.colours.insert(0, c.0);
        self.colours.truncate(14);
    }

    pub fn toggle_favourite(&mut self, name: &PartName) {
        let n = name.to_string();
        if let Some(i) = self.favourites.iter().position(|f| *f == n) {
            self.favourites.remove(i);
        } else {
            self.favourites.push(n);
        }
    }

    /// The thumbnail angle of `name` (none set: [`default_angle`]).
    pub fn angle(&self, name: &PartName) -> Angle {
        self.angles.get(&name.to_string()).copied().unwrap_or_else(|| default_angle(name))
    }

    /// Sets (or, at the default, forgets) the thumbnail angle of `name`.
    pub fn set_angle(&mut self, name: &PartName, angle: Angle) {
        if angle == default_angle(name) {
            self.angles.remove(&name.to_string());
        } else {
            self.angles.insert(name.to_string(), angle);
        }
    }

    pub fn is_favourite(&self, name: &PartName) -> bool {
        self.favourites.iter().any(|f| PartName::new(f) == *name)
    }

    /// Adds `bin`, replacing one of the same name (a re-import).
    pub fn add_bin(&mut self, bin: PartBin) {
        match self.bins.iter_mut().find(|b| b.name == bin.name) {
            Some(b) => *b = bin,
            None => self.bins.push(bin),
        }
    }

    pub fn remove_bin(&mut self, name: &str) {
        self.bins.retain(|b| b.name != name);
    }

    /// The part to use for the missing `part`, while the library has it.
    pub fn part_override(&self, part: &PartName, lib: &Library) -> Option<PartName> {
        override_for(&self.overrides, part, lib)
    }

    /// Remembers an answer for the missing `part`: what to use instead, or none to leave it missing.
    pub fn resolve_part(&mut self, part: &PartName, to: Option<&PartName>) {
        let key = part.to_string();
        self.left_missing.retain(|p| *p != key);
        match to {
            Some(to) => {
                self.overrides.insert(key, to.to_string());
            }
            None => {
                self.overrides.remove(&key);
                self.left_missing.push(key);
            }
        }
    }
}

/// The library part `name` is: itself, or where it moved to. None if the library lacks it.
pub fn library_name(lib: &Library, name: &PartName) -> Option<PartName> {
    let name = lib.entry(name)?.moved_to.clone().unwrap_or_else(|| name.clone());
    lib.entry(&name).is_some().then_some(name)
}

fn override_for(overrides: &BTreeMap<String, String>, part: &PartName, lib: &Library) -> Option<PartName> {
    overrides.get(&part.to_string()).and_then(|to| library_name(lib, &PartName::new(to)))
}

/// What a bin's warning says for `n` missing parts.
pub fn missing_note(n: usize) -> String {
    if n == 1 { "1 part of this bin isn't in the library".to_string() } else { format!("{n} parts of this bin aren't in the library") }
}

/// A parts bin as the grid shows it: its library parts with the colour each has most of and how
/// many it holds, and the names the library lacks.
#[derive(Debug, Default)]
pub struct BinView {
    pub parts: Vec<PartName>,
    pub colour: HashMap<PartName, ColorCode>,
    pub count: HashMap<PartName, u32>,
    pub missing: Vec<String>,
    /// The numbers of the bin that each part stands in for.
    pub stand_ins: HashMap<PartName, Vec<String>>,
}

impl BinView {
    /// Moved parts are listed as the part they moved to. A part the library lacks is listed as its
    /// override, in the bin's colours and counts; a part the library has ignores any override.
    pub fn of(bin: &PartBin, lib: &Library, overrides: &BTreeMap<String, String>) -> Self {
        let mut v = Self::default();
        let mut bin = bin.clone();
        for item in &mut bin.items {
            let name = PartName::new(&item.part);
            if library_name(lib, &name).is_some() {
                continue;
            }
            if let Some(to) = override_for(overrides, &name, lib) {
                let stands_in = v.stand_ins.entry(to.clone()).or_default();
                if !stands_in.iter().any(|s| s == name.stem()) {
                    stands_in.push(name.stem().to_string());
                }
                item.part = to.to_string();
            }
        }
        for (part, colour, count) in bin.parts() {
            let Some(name) = library_name(lib, &PartName::new(&part)) else {
                v.missing.push(part);
                continue;
            };
            *v.count.entry(name.clone()).or_default() += count;
            if let Some(c) = colour {
                v.colour.entry(name.clone()).or_insert(ColorCode(c));
            }
            if !v.parts.contains(&name) {
                v.parts.push(name);
            }
        }
        v
    }
}

/// What the dock asks for this frame.
#[derive(Debug, Default)]
pub struct Actions {
    /// Browsing: this part was clicked.
    pub look: Option<PartName>,
    /// Show this part in its category (`--ui-actions reveal:part`; a tile's menu does it at once).
    pub show_in_category: Option<PartName>,
    /// Pick this part up: it follows the cursor until a click places it (a click on a tile), or
    /// until it is let go over the view (`drag`: dragged out of the palette).
    pub place: Option<PartName>,
    pub drag: bool,
    /// Add this part at the model's origin (the tile's menu).
    pub add: Option<PartName>,
    /// The selected parts become this part (Alt+click on a tile, or its menu). One part is put
    /// in its place joined as it was, keeping its colour; several become it in the palette's
    /// colour where they are.
    pub replace: Option<PartName>,
    pub favourite: Option<PartName>,
    /// A colour was picked: new parts get it, and so does the new part on the pointer, or else
    /// the selection is recoloured.
    pub colour: Option<ColorCode>,
    /// The Most common colour box changed.
    pub common_colours: Option<bool>,
    /// The Common first box changed.
    pub common_first: Option<bool>,
    /// The Only colours it comes in box changed.
    pub made_colours_only: Option<bool>,
    /// The Size slider moved (tile pixels).
    pub tile: Option<u32>,
    /// The Hide decorated box changed.
    pub hide_decorated: Option<bool>,
    /// Sort by: use this sorting.
    pub sorting: Option<String>,
    /// A part's thumbnail angle changed.
    pub angle: Option<(PartName, Angle)>,
    /// Tiles on screen without a thumbnail.
    pub wanted: Vec<ThumbKey>,
    /// Import an LDCad parts bin (`.pbg`): the app asks for the file.
    pub import_bin: bool,
    /// Import this parts bin without asking (`--ui-actions import-bin:file`).
    pub import_path: Option<std::path::PathBuf>,
    /// Forget this parts bin.
    pub remove_bin: Option<String>,
    /// The Count down box changed.
    pub bin_deplete: Option<bool>,
    /// Open the Resolve missing parts window for this bin.
    pub resolve_bin: Option<String>,
    /// Remember these answers: each missing part with what to use, or none to leave it missing.
    pub resolved: Option<Vec<(PartName, Option<PartName>)>>,
    /// Open the Resolve missing parts window for the open model's missing parts.
    pub resolve_model: bool,
    /// Swap the open model's missing parts: each with what to use, or none to leave it missing.
    pub resolved_model: Option<Vec<(PartName, Option<PartName>)>>,
    /// Put the library's new numbers in the open model for the parts it has moved.
    pub update_moved: bool,
}

/// The dock's state between frames.
#[derive(Default)]
pub struct PaletteUi {
    index: Option<Arc<PaletteIndex>>,
    job: Option<Receiver<Result<IndexJob, String>>>,
    /// Sortings from outside data, on their way.
    sources: Option<Receiver<Found>>,
    pub error: Option<String>,
    /// The chosen list: a special list's name, or a path in the tree.
    pub path: Vec<String>,
    /// Each sorting's category when it was left (this session).
    opened: std::collections::HashMap<String, Vec<String>>,
    pub query: String,
    results: Option<(String, Vec<PartName>)>,
    pub textures: HashMap<ThumbKey, egui::TextureHandle>,
    /// The part last clicked (on the cursor while placing).
    pub chosen: Option<PartName>,
    /// The palette only picks a part to look at (the connector editor): no placing and no
    /// colours. With the part it shows now, marked.
    pub browse: Option<Option<PartName>>,
    /// The colour dropdown's filter.
    colour_filter: String,
    /// Each part's most common colour (Rebrickable), loading on a worker.
    common: Option<Arc<CommonColours>>,
    common_job: Option<Receiver<Result<CommonColours, String>>>,
    common_error: Option<String>,
    /// The part whose thumbnail angle is being edited.
    pub angle_edit: Option<PartName>,
    /// The list shown, ordered common first: for which list (and option), and the parts.
    ordered: Option<(String, Vec<PartName>)>,
    /// The chosen parts bin as shown: its name and items when read, and the view.
    bin: Option<(String, usize, Arc<BinView>)>,
    /// Open the Parts bins list next frame (a bin was just imported).
    reveal_bins: bool,
    /// How many of each library part the model uses (filled while a bin counts down).
    used: HashMap<PartName, u32>,
    /// The Resolve missing parts window, while open.
    pub resolver: Option<Resolver>,
    /// Rebrickable's links between part numbers, loading on a worker once a window asks.
    pub links: Option<Arc<PartLinks>>,
    links_job: Option<Receiver<Result<PartLinks, String>>>,
    /// The background thumbnail pass, while it runs: tiles made, of all.
    pub progress: Option<(usize, usize)>,
    /// What the last background list was made for (it is made again when this changes).
    background_for: u64,
    /// Scroll the grid to this part (Show in category).
    reveal: Option<PartName>,
    /// Frames left to open the category tree down to the chosen category and scroll to it.
    reveal_tree: u8,
    /// Show in category, asked for before the categories were sorted.
    pending_reveal: Option<PartName>,
}

impl std::fmt::Debug for PaletteUi {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PaletteUi").field("path", &self.path).field("query", &self.query).finish()
    }
}

impl PaletteUi {
    /// Forgets what came from the old library: the lists build again, where the user was stays.
    pub fn library_changed(&mut self) {
        *self = Self {
            path: std::mem::take(&mut self.path),
            opened: std::mem::take(&mut self.opened),
            query: std::mem::take(&mut self.query),
            chosen: self.chosen.take(),
            colour_filter: std::mem::take(&mut self.colour_filter),
            links: self.links.take(),
            ..Default::default()
        };
    }

    /// Reads the bin shown again: its overrides or items changed.
    pub fn bin_changed(&mut self) {
        self.bin = None;
    }

    /// Opens the Resolve missing parts window for bin `name`, if there is anything to ask (`all`:
    /// the answers given before too), and loads the Rebrickable data for it.
    pub fn open_resolver(&mut self, name: &str, settings: &PaletteSettings, lib: &Library, all: bool) {
        let Some(bin) = settings.bins.iter().find(|b| b.name == name) else { return };
        self.resolver = Resolver::new(bin, settings, lib, all);
        if self.resolver.is_some() && self.links.is_none() && self.links_job.is_none() {
            self.links_job = Some(crate::bin_resolve::spawn(crate::cache_dir()));
        }
    }

    /// Opens the Resolve missing parts window for the open model's missing parts (`name`: its
    /// file name), and loads the Rebrickable data for it.
    pub fn open_model_resolver(&mut self, name: &str, missing: &crate::missing_parts::Info, settings: &PaletteSettings, lib: &Library) {
        self.resolver = Resolver::for_model(name, missing, settings, lib);
        if self.resolver.is_some() && self.links.is_none() && self.links_job.is_none() {
            self.links_job = Some(crate::bin_resolve::spawn(crate::cache_dir()));
        }
    }

    /// The Rebrickable data is still on its way.
    pub fn links_loading(&self) -> bool {
        self.links_job.is_some()
    }

    /// Starts building the index on a worker (once); the sortings from outside data follow.
    pub fn ensure_index(&mut self, lib: &Arc<Library>, cache: std::path::PathBuf) {
        if self.index.is_some() || self.job.is_some() || self.error.is_some() {
            return;
        }
        let lib = lib.clone();
        let (tx, rx) = channel();
        std::thread::spawn(move || {
            let dir = crate::conn_view::find_data_dir().ok_or_else(|| "no data/ folder (set KB_DATA)".to_string());
            let index = dir.and_then(|d| {
                let rules = PaletteRules::load(&d.join("palette.ron"))?;
                let mut index = PaletteIndex::build(&lib, &rules);
                index.add_rules(&lib, SHAPE, "By shape", &PaletteRules::load(&d.join("palette-shape.ron"))?);
                index.missing = crate::palette_sources::expected();
                let sources = crate::palette_sources::spawn(lib.clone(), rules.hide, cache, d);
                Ok((index, sources))
            });
            let _ = tx.send(index);
        });
        self.job = Some(rx);
        if self.path.is_empty() {
            self.path = vec!["Beams".into()];
        }
    }

    /// Rebrickable's part colours, once loaded.
    pub fn common(&self) -> Option<&CommonColours> {
        self.common.as_deref()
    }

    /// Starts loading the parts' most common colours on a worker (once).
    pub fn ensure_common(&mut self, lib: &Arc<Library>, cache: std::path::PathBuf) {
        if self.common.is_none() && self.common_job.is_none() && self.common_error.is_none() {
            self.common_job = Some(CommonColours::spawn(lib.clone(), cache));
        }
    }

    /// Shows the parts bin `name`, opening the list of bins.
    pub fn show_bin(&mut self, name: &str) {
        self.path = vec![BINS.to_string(), name.to_string()];
        self.query.clear();
        self.reveal_bins = true;
    }

    /// The parts bin shown (none while searching).
    pub fn current_bin(&self) -> Option<&BinView> {
        let (name, _, v) = self.bin.as_ref()?;
        (self.query.trim().is_empty() && self.path.first().is_some_and(|p| p == BINS) && self.path.get(1) == Some(name)).then_some(&**v)
    }

    /// The colour `name` shows and is added in: its colour in the parts bin shown, else its most
    /// common colour with that option on (when known), else the chosen colour.
    pub fn colour_for(&self, settings: &PaletteSettings, name: &PartName) -> ColorCode {
        if let Some(c) = self.current_bin().and_then(|b| b.colour.get(name)) {
            return *c;
        }
        let common = settings.common_colours.then(|| self.common.as_ref().and_then(|c| c.get(name))).flatten();
        common.unwrap_or(ColorCode(settings.colour))
    }

    pub fn poll(&mut self) {
        if let Some(rx) = &self.links_job
            && let Ok(r) = rx.try_recv()
        {
            self.links_job = None;
            match r {
                Ok(l) => self.links = Some(Arc::new(l)),
                Err(e) => eprintln!("parts bins: {e}"),
            }
        }
        if let Some(rx) = &self.common_job
            && let Ok(r) = rx.try_recv()
        {
            self.common_job = None;
            match r {
                Ok(c) => self.common = Some(Arc::new(c)),
                Err(e) => {
                    eprintln!("common colours: {e}");
                    self.common_error = Some(e);
                }
            }
        }
        if let Some(rx) = &self.job
            && let Ok(r) = rx.try_recv()
        {
            self.job = None;
            match r {
                Ok((ix, sources)) => {
                    self.index = Some(Arc::new(ix));
                    self.sources = Some(sources);
                }
                Err(e) => self.error = Some(e),
            }
        }
        // Sortings from outside data join the list as they are ready.
        if let (Some(rx), Some(index)) = (&self.sources, &mut self.index) {
            while let Ok(found) = rx.try_recv() {
                let ix = Arc::make_mut(index);
                match found {
                    Found::Sorting(s) => ix.add(s),
                    Found::Missing(name, why) => {
                        if let Some(m) = ix.missing.iter_mut().find(|(n, _)| n == name) {
                            m.1 = why;
                        }
                    }
                }
            }
        }
    }

    /// Every tile the palette can show, in the colour and at the angle it shows in: Recent and
    /// Favourites first, then the parts of the sorting's categories in reading order (no bins, no
    /// search). `None` while the categories are still being sorted, and when nothing changed since
    /// the last list.
    pub fn background_keys(&mut self, lib: &Library, settings: &PaletteSettings) -> Option<Vec<ThumbKey>> {
        use std::hash::{Hash, Hasher};
        let ix = self.index.clone()?;
        let sorting = ix.sorting(&settings.sorting)?;
        let common = self.common.clone().filter(|_| settings.common_colours);
        let mut h = std::collections::hash_map::DefaultHasher::new();
        (&sorting.id, sorting.nodes.len(), settings.colour, common.is_some(), settings.hide_decorated).hash(&mut h);
        (&settings.angles, &settings.recent, &settings.favourites).hash(&mut h);
        let key = h.finish();
        if key == self.background_for {
            return None;
        }
        self.background_for = key;
        let keep = |n: &PartName| {
            lib.entry(n)
                .is_some_and(|e| kb_editor::palette::is_placeable(e) && !(settings.hide_decorated && kb_editor::palette::is_decorated(e)))
        };
        let names = settings
            .recent
            .iter()
            .chain(&settings.favourites)
            .map(|n| PartName::new(n))
            .chain(sorting.nodes.iter().flat_map(|n| n.parts.iter().cloned()));
        let mut seen = HashSet::new();
        Some(
            names
                .filter(|n| keep(n) && seen.insert(n.clone()))
                .map(|n| {
                    let colour = common.as_ref().and_then(|c| c.get(&n)).unwrap_or(ColorCode(settings.colour));
                    let angle = settings.angle(&n);
                    (n, colour, angle)
                })
                .collect(),
        )
    }

    /// The part's category in the sorting shown (the deepest holding it).
    pub fn category_of(&self, settings: &PaletteSettings, name: &PartName) -> Option<Vec<String>> {
        self.index.as_ref().and_then(|ix| ix.sorting(&settings.sorting)).and_then(|s| category_of(&s.nodes, name))
    }

    /// Opens the part's category, the tree open down to it and the grid scrolled to the part,
    /// which is marked. False if no category holds it. Before the categories are sorted, it is
    /// done once they are.
    pub fn show_in_category(&mut self, settings: &PaletteSettings, name: &PartName) -> bool {
        if self.index.is_none() && self.error.is_none() {
            self.pending_reveal = Some(name.clone());
            return true;
        }
        let Some(path) = self.category_of(settings, name) else { return false };
        self.path = path;
        self.query.clear();
        self.chosen = Some(name.clone());
        self.reveal = Some(name.clone());
        self.reveal_tree = 20;
        true
    }

    /// The part's category as the menus name it ("Beams › Straight").
    pub fn category_label(&self, settings: &PaletteSettings, name: &PartName) -> Option<String> {
        self.category_of(settings, name).map(|p| category_text(&p))
    }

    /// The parts the grid shows.
    fn parts(&mut self, lib: &Library, settings: &PaletteSettings, model: Option<&ModelView>) -> Vec<PartName> {
        let mut listed = self.listed(lib, settings, model);
        // Printed and stickered parts left out, if asked.
        if settings.hide_decorated {
            listed.retain(|n| !lib.entry(n).is_some_and(kb_editor::palette::is_decorated));
        }
        // Common first: categories and search only (Recent, Favourites and the model's parts keep
        // their own order), stable so each tier keeps size or relevance order.
        let q = self.query.trim();
        let special = q.is_empty() && self.path.first().is_some_and(|p| p == RECENT || p == FAVOURITES || p == IN_MODEL || p == BINS);
        let Some(common) = self.common.clone().filter(|_| settings.common_first && !special) else { return listed };
        let key = format!("{q}\u{1}{}\u{1}{}\u{1}{}", settings.sorting, self.path.join("/"), settings.hide_decorated);
        if self.ordered.as_ref().is_none_or(|(k, v)| *k != key || v.len() != listed.len()) {
            let mut v = listed;
            v.sort_by_cached_key(|n| common.tier(n));
            self.ordered = Some((key, v));
        }
        self.ordered.as_ref().map(|(_, v)| v.clone()).unwrap_or_default()
    }

    /// The parts of the chosen list or the search, in their own order.
    fn listed(&mut self, lib: &Library, settings: &PaletteSettings, model: Option<&ModelView>) -> Vec<PartName> {
        let q = self.query.trim();
        if !q.is_empty() {
            if self.results.as_ref().is_none_or(|(k, _)| k != q) {
                self.results = Some((q.to_string(), kb_editor::palette::search(lib, q, SEARCH_LIMIT)));
            }
            return self.results.as_ref().map(|(_, r)| r.clone()).unwrap_or_default();
        }
        // A part's pieces (`~` subparts: a shock's cylinder, rod and spring) are not offered.
        let placeable = |n: &PartName| lib.entry(n).is_none_or(kb_editor::palette::is_placeable);
        match self.path.first().map(String::as_str) {
            Some(RECENT) => settings.recent.iter().map(|n| PartName::new(n)).filter(placeable).collect(),
            Some(FAVOURITES) => settings.favourites.iter().map(|n| PartName::new(n)).filter(placeable).collect(),
            Some(IN_MODEL) => {
                let mut v: Vec<PartName> = model
                    .map(|m| {
                        let loaded = &m.model.loaded;
                        let parts = loaded.keys.iter().filter_map(|k| if let MeshKey::Library(n) = k { Some(n.clone()) } else { None });
                        // A complete part drawn from its pieces (a shock) is listed by its own name.
                        let shocks = kb_sim::overrides::placed_helpers(&loaded.scene, kb_editor::shock::WORD)
                            .into_iter()
                            .filter_map(|h| kb_editor::shock::Shock::parse(&h.intent))
                            .map(|s| PartName::new(&format!("{}.dat", s.part)));
                        parts.chain(shocks).filter(placeable).collect()
                    })
                    .unwrap_or_default();
                v.sort();
                v.dedup();
                v
            }
            Some(BINS) => {
                let Some(bin) = self.path.get(1).and_then(|n| settings.bins.iter().find(|b| b.name == *n)) else { return Vec::new() };
                if self.bin.as_ref().is_none_or(|(n, len, _)| *n != bin.name || *len != bin.items.len()) {
                    self.bin = Some((bin.name.clone(), bin.items.len(), Arc::new(BinView::of(bin, lib, &settings.overrides))));
                }
                self.bin.as_ref().map(|(_, _, v)| v.parts.clone()).unwrap_or_default()
            }
            _ => self.index.as_ref().and_then(|ix| ix.node(&settings.sorting, &self.path)).map(|n| n.parts.clone()).unwrap_or_default(),
        }
    }
}

/// The dock.
/// `badges`: what to mark on the tiles.
pub fn pane(
    ui: &mut egui::Ui,
    pal: &mut PaletteUi,
    settings: &PaletteSettings,
    lib: &Library,
    model: Option<&ModelView>,
    badges: &Badges,
    act: &mut Actions,
) {
    if pal.index.is_some()
        && let Some(n) = pal.pending_reveal.take()
    {
        pal.show_in_category(settings, &n);
    }
    let h = ui.available_height();
    ui.horizontal_top(|ui| {
        // Categories.
        ui.allocate_ui_with_layout(egui::vec2(200.0, h), egui::Layout::top_down(egui::Align::Min), |ui| {
            category_list(ui, pal, settings, act);
        });
        ui.separator();
        // Search and the grid.
        let colours = if pal.browse.is_some() { 0.0 } else { 190.0 };
        let grid_w = (ui.available_width() - colours).max(cell(settings) * 2.0);
        ui.allocate_ui_with_layout(egui::vec2(grid_w, h), egui::Layout::top_down(egui::Align::Min), |ui| {
            ui.horizontal(|ui| {
                // The kit's search field (its × clears it), as wide as fits beside the slider.
                let w = (ui.available_width() - 100.0 - if pal.progress.is_some() { 40.0 } else { 0.0 }).clamp(140.0, 300.0);
                ui.allocate_ui(egui::vec2(w, 28.0), |ui| crate::kit::search(ui, &mut pal.query, "Search: 3648, beam 7, 1x9, !thin"));
                // The tiles' size: smaller fits more on a small screen.
                let mut size = settings.tile.clamp(TILE_MIN, TILE_MAX);
                ui.spacing_mut().slider_width = 70.0;
                let slider = egui::Slider::new(&mut size, TILE_MIN..=TILE_MAX).show_value(false);
                if ui.add(slider).on_hover_text("Thumbnail size").changed() {
                    act.tile = Some(size);
                }
                // The background pass making every part's thumbnail.
                if let Some((ready, total)) = pal.progress {
                    ui.weak(format!("{}%", ready * 100 / total.max(1)))
                        .on_hover_text(format!(
                            "Making thumbnails in the background: {ready} of {total}. They are kept on disk, so this happens once per colour."
                        ))
                        .help("palette");
                }
            });
            let parts = pal.parts(lib, settings, model);
            pal.used.clear();
            if settings.bin_deplete
                && pal.current_bin().is_some()
                && let Some(m) = model
            {
                for &k in &m.model.loaded.instance_key {
                    if let Some(MeshKey::Library(n)) = m.model.loaded.keys.get(k as usize) {
                        *pal.used.entry(n.clone()).or_default() += 1;
                    }
                }
            }
            if let Some(b) = pal.current_bin().filter(|b| !b.missing.is_empty()) {
                let shown: Vec<&str> = b.missing.iter().take(40).map(String::as_str).collect();
                let more =
                    if b.missing.len() > shown.len() { format!(" and {} more", b.missing.len() - shown.len()) } else { String::new() };
                let list = format!("{}{more}", shown.join(", "));
                ui.horizontal(|ui| {
                    ui.colored_label(crate::theme::P.warn, missing_note(b.missing.len())).on_hover_text(list);
                    if ui.small_button("Resolve…").on_hover_text("Choose parts to use instead").help("parts-bins").clicked() {
                        act.resolve_bin = pal.path.get(1).cloned();
                    }
                });
            }
            grid(ui, pal, settings, lib, &parts, badges, act);
        });
        if pal.browse.is_none() {
            ui.separator();
            colour_strip(ui, pal, settings, lib, model, act);
        }
    });
    angle_window(ui, pal, settings, lib, act);
}

/// The thumbnail angle window (from a tile's menu): the part's preview, its turns about X, Y and
/// Z, a flip (half turn) and quarter turns per axis, and Reset.
fn angle_window(ui: &egui::Ui, pal: &mut PaletteUi, settings: &PaletteSettings, lib: &Library, act: &mut Actions) {
    let Some(name) = pal.angle_edit.clone() else { return };
    let mut open = true;
    let mut angle = act.angle.as_ref().filter(|(n, _)| *n == name).map_or_else(|| settings.angle(&name), |(_, a)| *a);
    let before = angle;
    let title = lib.entry(&name).map_or_else(|| name.to_string(), |e| format!("{} {}", name.stem(), e.description));
    egui::Window::new("Thumbnail angle")
        .id(egui::Id::unique("palette_angle"))
        .frame(crate::kit::window_frame())
        .open(&mut open)
        .resizable(false)
        .collapsible(false)
        .show(ui.ctx(), |ui| {
            ui.label(title);
            let key = (name.clone(), pal.colour_for(settings, &name), angle);
            let (rect, _) = ui.allocate_exact_size(egui::vec2(128.0, 128.0), egui::Sense::hover());
            ui.painter().rect_filled(rect, 4.0, ui.visuals().extreme_bg_color);
            match pal.textures.get(&key) {
                Some(t) => {
                    ui.painter().image(
                        t.id(),
                        rect.shrink(4.0),
                        egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
                        egui::Color32::WHITE,
                    );
                }
                None => {
                    act.wanted.push(key);
                    ui.painter().text(
                        rect.center(),
                        egui::Align2::CENTER_CENTER,
                        "…",
                        egui::FontId::proportional(20.0),
                        ui.visuals().weak_text_color(),
                    );
                }
            }
            egui::Grid::new("palette_angle_axes").num_columns(5).spacing([6.0, 4.0]).show(ui, |ui| {
                for (k, axis) in ["X", "Y", "Z"].into_iter().enumerate() {
                    ui.label(axis);
                    let mut v = i32::from(angle[k]);
                    if ui.add(egui::DragValue::new(&mut v).range(-360..=360).suffix("°").speed(1.0)).changed() {
                        angle[k] = v as i16;
                    }
                    if ui.small_button("−90°").clicked() {
                        angle[k] -= 90;
                    }
                    if ui.small_button("+90°").clicked() {
                        angle[k] += 90;
                    }
                    if ui.small_button("Flip").on_hover_text(format!("A half turn about {axis}")).clicked() {
                        angle[k] += 180;
                    }
                    ui.end_row();
                }
            });
            // Kept in −180..180: the same view has one name (and one cached tile).
            angle = angle.map(|d| ((i32::from(d) + 540).rem_euclid(360) - 180) as i16);
            ui.horizontal(|ui| {
                if ui.add_enabled(angle != default_angle(&name), egui::Button::new("Reset")).clicked() {
                    angle = default_angle(&name);
                }
                ui.weak("Saved for this part, in every colour.");
            });
        });
    if angle != before {
        act.angle = Some((name, angle));
    }
    if !open {
        pal.angle_edit = None;
    }
}

fn category_list(ui: &mut egui::Ui, pal: &mut PaletteUi, settings: &PaletteSettings, act: &mut Actions) {
    let searching = !pal.query.trim().is_empty();
    let mut chosen = None;
    let index = pal.index.clone();
    if let Some(ix) = &index
        && let Some(sorting) = ix.sorting(&settings.sorting)
    {
        let on_tree = !pal.path.first().is_some_and(|p| SPECIAL.contains(&p.as_str()));
        // A category that isn't in this sorting (the first start with a saved sorting).
        if on_tree
            && ix.node(&sorting.id, &pal.path).is_none()
            && let Some(n) = sorting.nodes.first()
        {
            pal.path = vec![n.name.clone()];
        }
        ui.horizontal(|ui| {
            ui.label("Sort by");
            egui::ComboBox::from_id_salt("palette_sorting")
                .selected_text(&sorting.name)
                .show_ui(ui, |ui| {
                    for s in &ix.sortings {
                        if ui.selectable_label(s.id == sorting.id, &s.name).clicked() && s.id != sorting.id {
                            act.sorting = Some(s.id.clone());
                            // Back to where this sorting was left, else to its first category.
                            if on_tree {
                                pal.opened.insert(sorting.id.clone(), pal.path.clone());
                                chosen = pal.opened.get(&s.id).cloned().or_else(|| s.nodes.first().map(|n| vec![n.name.clone()]));
                            }
                        }
                    }
                    // The ones that aren't here say why.
                    for (name, why) in &ix.missing {
                        ui.add_enabled_ui(false, |ui| ui.selectable_label(false, name)).inner.on_disabled_hover_text(why);
                    }
                })
                .response
                .help("palette");
        });
        if !sorting.credit.is_empty() {
            ui.weak(egui::RichText::new(&sorting.credit).small());
        }
        let mut hide = settings.hide_decorated;
        if ui.checkbox(&mut hide, "Hide decorated").on_hover_text("Leave out printed and stickered parts (the plain parts stay)").changed()
        {
            act.hide_decorated = Some(hide);
        }
        ui.separator();
    }
    for special in [RECENT, FAVOURITES, IN_MODEL] {
        let on = !searching && pal.path.first().is_some_and(|p| p == special);
        if ui.selectable_label(on, special).clicked() {
            pal.path = vec![special.to_string()];
            pal.query.clear();
        }
    }
    ui.separator();
    // What is above stays put; the bins and the categories scroll.
    egui::ScrollArea::vertical().id_salt("palette_tree").auto_shrink([false, false]).show(ui, |ui| {
        bin_list(ui, pal, settings, act, searching);
        ui.separator();
        if let Some(e) = &pal.error {
            ui.colored_label(crate::theme::P.error, format!("Categories: {e}"));
            return;
        }
        let Some(ix) = pal.index.clone() else {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.weak("sorting the library…");
            });
            return;
        };
        let Some(sorting) = ix.sorting(&settings.sorting) else { return };
        let reveal = pal.reveal_tree > 0;
        for n in &sorting.nodes {
            tree_node(ui, n, &mut Vec::new(), &pal.path, (searching, reveal), &mut chosen);
        }
    });
    pal.reveal_tree = pal.reveal_tree.saturating_sub(1);
    if let Some(p) = chosen {
        pal.path = p;
        pal.query.clear();
    }
}

/// The imported parts bins, and Import.
fn bin_list(ui: &mut egui::Ui, pal: &mut PaletteUi, settings: &PaletteSettings, act: &mut Actions, searching: bool) {
    let id = ui.make_persistent_id("palette_bins");
    let open = pal.path.first().is_some_and(|p| p == BINS);
    let mut state = egui::collapsing_header::CollapsingState::load_with_default_open(ui.ctx(), id, open);
    if std::mem::take(&mut pal.reveal_bins) {
        state.set_open(true);
    }
    state
        .show_header(ui, |ui| {
            ui.label(format!("{BINS} ({})", settings.bins.len()));
            if ui.small_button("Import…").help("parts-bins").clicked() {
                act.import_bin = true;
            }
        })
        .body(|ui| {
            if settings.bins.is_empty() {
                ui.weak("None yet: Import… reads an LDCad .pbg.");
            } else {
                let mut on = settings.bin_deplete;
                if ui
                    .checkbox(&mut on, "Count down")
                    .on_hover_text("Tiles show how many are left: what the bin holds less what the model uses (in any colour)")
                    .changed()
                {
                    act.bin_deplete = Some(on);
                }
            }
            for b in &settings.bins {
                let path = vec![BINS.to_string(), b.name.clone()];
                let on = !searching && pal.path == path;
                let resp = ui.selectable_label(on, &b.name).on_hover_text(format!(
                    "{} lines, {} pieces · Tiles show each part in its colour in the bin · Right-click: more",
                    b.items.len(),
                    b.items.iter().map(|i| i.count.unwrap_or(1)).sum::<u32>()
                ));
                if resp.clicked() {
                    pal.path = path;
                    pal.query.clear();
                }
                resp.context_menu(|ui| {
                    if ui.button("Resolve missing parts…").help("parts-bins").clicked() {
                        act.resolve_bin = Some(b.name.clone());
                        ui.close();
                    }
                    if ui.button("Remove this bin").clicked() {
                        act.remove_bin = Some(b.name.clone());
                        ui.close();
                    }
                });
            }
        });
}

/// A category and, open, its children. `reveal`: open down to the current category and scroll to
/// it (Show in category).
fn tree_node(
    ui: &mut egui::Ui,
    n: &Node,
    prefix: &mut Vec<String>,
    current: &[String],
    (searching, reveal): (bool, bool),
    chosen: &mut Option<Vec<String>>,
) {
    prefix.push(n.name.clone());
    let on = !searching && current == prefix.as_slice();
    let label = format!("{} ({})", n.name, n.parts.len());
    let row = |ui: &mut egui::Ui, chosen: &mut Option<Vec<String>>, prefix: &[String]| {
        let resp = ui.selectable_label(on, label.as_str());
        if reveal && on {
            resp.scroll_to_me(Some(egui::Align::Center));
        }
        if resp.clicked() {
            *chosen = Some(prefix.to_vec());
        }
    };
    if n.children.is_empty() {
        row(ui, chosen, prefix);
    } else {
        let open = current.starts_with(prefix);
        let id = ui.make_persistent_id(("palette_node", prefix.join("/")));
        let mut state = egui::collapsing_header::CollapsingState::load_with_default_open(ui.ctx(), id, open);
        if reveal && open {
            state.set_open(true);
        }
        state.show_header(ui, |ui| row(ui, chosen, prefix)).body(|ui| {
            for k in &n.children {
                tree_node(ui, k, prefix, current, (searching, reveal), chosen);
            }
        });
    }
    prefix.pop();
}

fn grid(
    ui: &mut egui::Ui,
    pal: &mut PaletteUi,
    settings: &PaletteSettings,
    lib: &Library,
    parts: &[PartName],
    badges: &Badges,
    act: &mut Actions,
) {
    if parts.is_empty() {
        // Take the grid's whole place, so the panes beside it keep where they are.
        let size = ui.available_size();
        ui.allocate_ui(size, |ui| {
            ui.set_min_size(size);
            ui.weak(if pal.query.trim().is_empty() { "Nothing here yet." } else { "No parts match." });
        });
        return;
    }
    let cell = cell(settings);
    let per_row = ((ui.available_width() / cell).floor() as usize).max(1);
    let rows = parts.len().div_ceil(per_row);
    let mut area = egui::ScrollArea::vertical().id_salt("palette_grid").auto_shrink([false, false]);
    // Show in category: the part's row in the middle.
    if let Some(n) = pal.reveal.take()
        && let Some(i) = parts.iter().position(|p| *p == n)
    {
        let row_h = cell + ui.spacing().item_spacing.y;
        area = area.vertical_scroll_offset(((i / per_row) as f32 * row_h - (ui.available_height() - row_h) / 2.0).max(0.0));
    }
    area.show_rows(ui, cell, rows, |ui, range| {
        for r in range {
            ui.horizontal(|ui| {
                for name in parts.iter().skip(r * per_row).take(per_row) {
                    let colour = pal.colour_for(settings, name);
                    tile(ui, pal, settings, lib, name, colour, badges, act);
                }
            });
        }
    });
}

#[allow(clippy::too_many_arguments)]
fn tile(
    ui: &mut egui::Ui,
    pal: &mut PaletteUi,
    settings: &PaletteSettings,
    lib: &Library,
    name: &PartName,
    colour: ColorCode,
    badges: &Badges,
    act: &mut Actions,
) {
    let no_conns = badges.no_connectors.contains(name);
    let automatic = badges.automatic.contains(name);
    let key = (name.clone(), colour, settings.angle(name));
    let side = cell(settings) - 4.0;
    let (rect, resp) = ui.allocate_exact_size(egui::vec2(side, side), egui::Sense::click_and_drag());
    let chosen = pal.browse.as_ref().map_or(pal.chosen.as_ref(), Option::as_ref) == Some(name);
    let p = ui.painter();
    let bg = if chosen {
        crate::theme::P.accent.gamma_multiply(0.35)
    } else if resp.hovered() {
        ui.visuals().widgets.hovered.weak_bg_fill
    } else {
        ui.visuals().extreme_bg_color
    };
    p.rect_filled(rect, 4.0, bg);
    let img = rect.shrink(5.0);
    match pal.textures.get(&key) {
        Some(t) => {
            p.image(t.id(), img, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), egui::Color32::WHITE);
        }
        None => {
            act.wanted.push(key);
            p.text(
                img.center(),
                egui::Align2::CENTER_CENTER,
                name.stem(),
                egui::FontId::proportional(10.0),
                ui.visuals().weak_text_color(),
            );
        }
    }
    // A favourite: a dot top right. No connectors: a struck-through ring top left. Connectors
    // worked out, none of LDCad's: a warning triangle there.
    if settings.is_favourite(name) {
        p.circle_filled(rect.right_top() + egui::vec2(-7.0, 7.0), 3.5, crate::theme::P.warn);
    }
    if no_conns {
        let c = rect.left_top() + egui::vec2(8.0, 8.0);
        let s = egui::Stroke::new(1.3, crate::theme::P.text_weak);
        p.circle_stroke(c, 4.5, s);
        p.line_segment([c + egui::vec2(-3.5, 3.5), c + egui::vec2(3.5, -3.5)], s);
    }
    if automatic {
        let c = rect.left_top() + egui::vec2(8.0, 8.0);
        let corners = vec![c + egui::vec2(0.0, -5.0), c + egui::vec2(5.0, 4.0), c + egui::vec2(-5.0, 4.0)];
        p.add(egui::Shape::convex_polygon(corners, crate::theme::P.warn, egui::Stroke::NONE));
    }
    // In a parts bin: how many it holds (counting down: how many are left), bottom right; none left
    // is weak, more used than held is a warning.
    let count = pal.current_bin().and_then(|b| b.count.get(name).copied());
    let stands_in = pal.current_bin().and_then(|b| b.stand_ins.get(name)).map(|s| s.join(", "));
    let used = if settings.bin_deplete { pal.used.get(name).copied().unwrap_or(0) } else { 0 };
    if let Some(n) = count {
        let left = i64::from(n) - i64::from(used);
        let colour = match left {
            ..0 => crate::theme::P.warn,
            0 => ui.visuals().weak_text_color(),
            _ => ui.visuals().strong_text_color(),
        };
        p.text(
            rect.right_bottom() + egui::vec2(-4.0, -3.0),
            egui::Align2::RIGHT_BOTTOM,
            format!("×{left}"),
            egui::FontId::proportional(11.0),
            colour,
        );
    }
    let desc = lib.entry(name).map(|e| e.description.to_string()).unwrap_or_default();
    // Its name for screen readers and for `--ui-actions ui:<label>` (a tutorial's click on it).
    // LDraw pads names with spaces ("Technic Gear  8 Tooth"): one space each here.
    resp.widget_info(|| {
        let said = desc.split_whitespace().collect::<Vec<_>>().join(" ");
        egui::WidgetInfo::labeled(
            egui::Role::Button,
            true,
            if said.is_empty() { name.stem().to_string() } else { format!("{said} ({})", name.stem()) },
        )
    });
    let resp = resp.on_hover_ui(|ui| {
        ui.strong(name.stem());
        ui.label(&desc);
        if no_conns {
            ui.weak("No connection data (struck-through ring): it won't snap or join a mechanism.");
        }
        if automatic {
            ui.colored_label(crate::theme::P.warn, crate::AUTOMATIC_NOTE);
        }
        if settings.is_favourite(name) {
            ui.weak("A favourite (the dot).");
        }
        if let Some(n) = count {
            ui.weak(format!("{n} in this bin, shown and added in the colour it has most of."));
            if settings.bin_deplete {
                ui.weak(format!("{used} in the model, {} left.", i64::from(n) - i64::from(used)));
            }
        }
        if let Some(s) = &stands_in {
            ui.weak(format!("Stands in for {s}, which the library lacks."));
        }
        ui.weak(if pal.browse.is_some() {
            "Click: look at its connectors · Right-click: more"
        } else {
            "Drag it into the view, or click it and then click in the view (Esc drops it) · Over the selected part: replace it · Alt+click: replace the selected parts with it · Right-click: more"
        });
    });
    let browsing = pal.browse.is_some();
    if browsing {
        if resp.clicked() {
            act.look = Some(name.clone());
        }
    } else if resp.clicked() && ui.input(|i| i.modifiers.alt) {
        act.replace = Some(name.clone());
    } else if resp.clicked() {
        pal.chosen = Some(name.clone());
        act.place = Some(name.clone());
    }
    if !browsing && resp.drag_started() {
        pal.chosen = Some(name.clone());
        act.place = Some(name.clone());
        act.drag = true;
    }
    if !browsing && resp.dragged() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::Grabbing);
    }
    resp.context_menu(|ui| {
        if !browsing && ui.button("Add at the origin").clicked() {
            act.add = Some(name.clone());
            ui.close();
        }
        if !browsing
            && ui
                .button("Replace selected with this")
                .on_hover_text(
                    "One selected part: this part in its place, joined to what it was joined to; its colour and links stay (Shift+R with this part chosen). Several: each becomes this part, in the palette's colour, where it is (Alt+click)",
                )
                .clicked()
        {
            act.replace = Some(name.clone());
            ui.close();
        }
        // From a search or a list: to the part's own category, with it shown.
        let in_tree = pal.query.trim().is_empty() && !pal.path.first().is_some_and(|p| SPECIAL.contains(&p.as_str()));
        if !in_tree
            && let Some(path) = pal.category_of(settings, name)
            && ui
                .button(format!("Show in {}", category_text(&path)))
                .on_hover_text("Open the part's category, with it shown")
                .help("palette")
                .clicked()
        {
            pal.show_in_category(settings, name);
            ui.close();
        }
        if ui.button("Thumbnail angle…").clicked() {
            pal.angle_edit = Some(name.clone());
            ui.close();
        }
        let fav = if settings.is_favourite(name) { "Remove from favourites" } else { "Add to favourites" };
        if ui.button(fav).clicked() {
            act.favourite = Some(name.clone());
            ui.close();
        }
    });
}

/// A category path as the menus name it: "Beams › Straight".
pub fn category_text(path: &[String]) -> String {
    path.join(" › ")
}

/// A part's *Show in palette* menu item (the Parts pane's rows, the view's right-click menu), the
/// category it opens beside it (`None`: not known yet, or in none of this sorting).
pub fn reveal_item(ui: &mut egui::Ui, category: Option<&str>) -> bool {
    let mut item = crate::kit::MenuItem::new("Show in palette")
        .tip("Open the parts palette at the part's category, with the part marked and scrolled into view");
    if let Some(c) = category {
        item = item.weak(c);
    }
    item.show(ui).help("palette").clicked()
}

/// The path of the deepest category of `nodes` holding `name` (the first in reading order).
fn category_of(nodes: &[Node], name: &PartName) -> Option<Vec<String>> {
    let n = nodes.iter().find(|n| n.parts.contains(name))?;
    let mut path = vec![n.name.clone()];
    path.extend(category_of(&n.children, name).unwrap_or_default());
    Some(path)
}

fn swatch(ui: &mut egui::Ui, lib: &Library, code: u32, size: f32, current: bool) -> egui::Response {
    let (rect, resp) = ui.allocate_exact_size(egui::vec2(size, size), egui::Sense::click());
    let t = lib.colours();
    let [r, g, b, a] = t.rgba(ColorCode(code)).unwrap_or([255, 0, 255, 255]);
    let fill = egui::Color32::from_rgba_unmultiplied(r, g, b, a.max(110));
    ui.painter().rect_filled(rect, 3.0, fill);
    let stroke = if current {
        egui::Stroke::new(2.0, ui.visuals().strong_text_color())
    } else {
        egui::Stroke::new(1.0, ui.visuals().weak_text_color())
    };
    ui.painter().rect_stroke(rect, 3.0, stroke, egui::StrokeKind::Inside);
    let name = t.get(ColorCode(code)).map_or_else(|| code.to_string(), |d| d.name.replace('_', " "));
    resp.on_hover_text(format!("{name} ({code})"))
}

/// The colours the selected part comes in (the new parts on the pointer, else the parts selected
/// in the model, else the palette's last clicked part), with what was asked about: `None` when there is no such part, or
/// Rebrickable's data doesn't know it. Several parts: the colours every one comes in.
fn made_colours(pal: &PaletteUi, lib: &Library, model: Option<&ModelView>) -> Option<(String, std::collections::BTreeSet<u32>)> {
    let cc = pal.common.as_deref()?;
    let mut names: std::collections::BTreeSet<PartName> = std::collections::BTreeSet::new();
    if let Some(m) = model {
        names.extend(m.placing_new_parts());
        let selected = if names.is_empty() { Some(&m.selection) } else { None };
        let scene = &m.model.loaded.scene;
        for inst in selected.into_iter().flatten().filter_map(|&i| scene.instances.get(i)) {
            match (&inst.assembly, &inst.mesh) {
                (Some(a), _) => names.insert(a.clone()),
                (None, MeshKey::Library(n)) => names.insert(n.clone()),
                _ => false,
            };
        }
    }
    if names.is_empty() {
        names.extend(pal.chosen.clone());
    }
    let known: Vec<(&PartName, &[ColorCode])> = names.iter().filter_map(|n| Some((n, cc.colours(n)?))).collect();
    let ((first, colours), rest) = known.split_first()?;
    let mut set: std::collections::BTreeSet<u32> = colours.iter().map(|c| c.0).collect();
    for (_, c) in rest {
        set.retain(|x| c.binary_search(&ColorCode(*x)).is_ok());
    }
    let what = if rest.is_empty() { crate::parts_ui::label(lib, first) } else { format!("the {} selected parts", known.len()) };
    Some((what, set))
}

fn colour_strip(
    ui: &mut egui::Ui,
    pal: &mut PaletteUi,
    settings: &PaletteSettings,
    lib: &Library,
    model: Option<&ModelView>,
    act: &mut Actions,
) {
    let made = if settings.made_colours_only { made_colours(pal, lib, model) } else { None };
    let keep = |c: u32| made.as_ref().is_none_or(|(_, s)| s.contains(&c));
    ui.vertical(|ui| {
        ui.set_width(176.0);
        ui.horizontal(|ui| {
            swatch(ui, lib, settings.colour, 26.0, true);
            ui.vertical(|ui| {
                ui.strong("Colour");
                colour_dropdown(ui, pal, settings.colour, lib, made.as_ref(), act);
            });
        });
        ui.weak("Click: new parts get it; selected parts take it.");
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = egui::vec2(3.0, 3.0);
            for &c in settings.colours.iter().filter(|&&c| keep(c)) {
                if swatch(ui, lib, c, 18.0, c == settings.colour).clicked() {
                    act.colour = Some(ColorCode(c));
                }
            }
        });
        let mut only = settings.made_colours_only;
        let tip = match (&pal.common, &pal.common_error, &made) {
            (_, _, Some((what, set))) => format!("Listing the {} colours {what} comes in (as sets on Rebrickable hold it)", set.len()),
            (Some(_), ..) if only => "Select a part (or click one in the palette) to list only the colours it comes in. Rebrickable may not know it.".to_string(),
            (Some(_), ..) => "List only the colours the selected part comes in (as sets on Rebrickable hold it)".to_string(),
            (None, Some(e), _) => format!("Rebrickable's part colours could not be loaded: {e}"),
            (None, None, _) => "Loading Rebrickable's part colours…".to_string(),
        };
        let boxed = ui.add_enabled(pal.common.is_some(), egui::Checkbox::new(&mut only, "Only colours it comes in"));
        if boxed.on_hover_text(&tip).on_disabled_hover_text(&tip).help("palette-colours").changed() {
            act.made_colours_only = Some(only);
        }
        let mut common = settings.common_colours;
        let tip = match (&pal.common, &pal.common_error) {
            (Some(c), _) => format!(
                "Show and add each part in the colour it most often comes in, counted over every set on Rebrickable ({} parts known). Parts it does not know use the colour above.",
                c.len()
            ),
            (None, Some(e)) => format!("Rebrickable's part colours could not be loaded: {e}"),
            (None, None) => "Loading Rebrickable's part colours…".to_string(),
        };
        if ui.add_enabled(pal.common.is_some(), egui::Checkbox::new(&mut common, "Most common colour")).on_hover_text(&tip).on_disabled_hover_text(&tip).changed() {
            act.common_colours = Some(common);
        }
        let mut first = settings.common_first;
        let tip = if pal.common.is_some() {
            "List common parts first (by how many pieces all sets on Rebrickable hold): common, then occasional, then rare, each still in size order (search: best match first)"
        } else {
            "Waiting for Rebrickable's part counts…"
        };
        if ui.add_enabled(pal.common.is_some(), egui::Checkbox::new(&mut first, "Common first")).on_hover_text(tip).on_disabled_hover_text(tip).changed() {
            act.common_first = Some(first);
        }
    });
}

/// Every colour by name in a dropdown, grouped by hue (and finish), with a filter on top.
/// `made`: list only these colours (Only colours it comes in), for the part named.
fn colour_dropdown(
    ui: &mut egui::Ui,
    pal: &mut PaletteUi,
    current: u32,
    lib: &Library,
    made: Option<&(String, std::collections::BTreeSet<u32>)>,
    act: &mut Actions,
) {
    let t = lib.colours();
    let pretty = |name: &str| name.replace('_', " ");
    let label = t.get(ColorCode(current)).map_or_else(|| current.to_string(), |d| pretty(&d.name));
    egui::ComboBox::from_id_salt("palette_colour")
        .selected_text(label)
        .width(140.0)
        .height(420.0)
        .show_ui(ui, |ui| {
            ui.set_min_width(220.0);
            ui.add(egui::TextEdit::singleline(&mut pal.colour_filter).hint_text("Filter colours").desired_width(f32::INFINITY));
            if let Some((what, set)) = made {
                ui.weak(format!("The {} colours {what} comes in", set.len()));
            }
            let filter = pal.colour_filter.to_lowercase();
            let mut groups: Vec<Vec<(String, u32)>> = vec![Vec::new(); ColourGroup::ALL.len()];
            let made = |c: u32| made.is_none_or(|(_, s)| s.contains(&c));
            for d in t.iter().filter(|d| d.code != 16 && d.code != 24 && d.code < 10_000 && made(d.code)) {
                let name = pretty(&d.name);
                if filter.is_empty() || name.to_lowercase().contains(&filter) || d.code.to_string() == filter {
                    groups[colour_group(d) as usize].push((name, d.code));
                }
            }
            for (g, mut list) in ColourGroup::ALL.iter().zip(groups) {
                if list.is_empty() {
                    continue;
                }
                list.sort();
                ui.add_space(4.0);
                ui.label(egui::RichText::new(g.label()).small().strong());
                for (name, c) in list {
                    ui.horizontal(|ui| {
                        ui.spacing_mut().item_spacing.x = 6.0;
                        let picked = swatch(ui, lib, c, 14.0, c == current).clicked();
                        if picked | ui.selectable_label(c == current, &name).clicked() {
                            act.colour = Some(ColorCode(c));
                            ui.close();
                        }
                    });
                }
            }
        })
        .response
        .on_hover_text("Every LDraw colour by name, grouped by colour");
}

/// Where a colour is listed in the dropdown.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ColourGroup {
    Neutral,
    Red,
    Orange,
    Yellow,
    Brown,
    Green,
    Blue,
    Purple,
    Transparent,
    Metallic,
    Special,
}

impl ColourGroup {
    const ALL: [ColourGroup; 11] = [
        Self::Neutral,
        Self::Red,
        Self::Orange,
        Self::Yellow,
        Self::Brown,
        Self::Green,
        Self::Blue,
        Self::Purple,
        Self::Transparent,
        Self::Metallic,
        Self::Special,
    ];

    fn label(self) -> &'static str {
        match self {
            Self::Neutral => "Black, grey and white",
            Self::Red => "Reds",
            Self::Orange => "Oranges",
            Self::Yellow => "Yellows",
            Self::Brown => "Browns and tans",
            Self::Green => "Greens",
            Self::Blue => "Blues",
            Self::Purple => "Purples and pinks",
            Self::Transparent => "Transparent",
            Self::Metallic => "Metallic, chrome and pearl",
            Self::Special => "Glitter, speckle and rubber",
        }
    }
}

/// Finish first (see-through, metal, glitter), then the hue of the colour's RGB.
fn colour_group(d: &kb_ldraw::ColourDef) -> ColourGroup {
    use kb_ldraw::Finish;
    match d.finish {
        Finish::Material(_) | Finish::Rubber => return ColourGroup::Special,
        Finish::Chrome | Finish::Pearlescent | Finish::MatteMetallic | Finish::Metal => return ColourGroup::Metallic,
        Finish::Plain => {}
    }
    if d.alpha < 255 {
        return ColourGroup::Transparent;
    }
    hue_group(d.value)
}

fn hue_group([r, g, b]: [u8; 3]) -> ColourGroup {
    let [r, g, b] = [r, g, b].map(|c| f32::from(c) / 255.0);
    let max = r.max(g).max(b);
    let span = max - r.min(g).min(b);
    let (v, s) = (max, if max > 0.0 { span / max } else { 0.0 });
    if s < 0.16 || v < 0.13 {
        return ColourGroup::Neutral;
    }
    let h = if max == r {
        60.0 * ((g - b) / span).rem_euclid(6.0)
    } else if max == g {
        60.0 * ((b - r) / span + 2.0)
    } else {
        60.0 * ((r - g) / span + 4.0)
    };
    match h {
        h if (270.0..345.0).contains(&h) => ColourGroup::Purple,
        h if !(12.0..345.0).contains(&h) => {
            if s < 0.5 && v > 0.8 {
                ColourGroup::Purple
            } else {
                ColourGroup::Red
            }
        }
        h if h < 45.0 => {
            if v < 0.62 || s < 0.55 {
                ColourGroup::Brown
            } else {
                ColourGroup::Orange
            }
        }
        h if h < 70.0 => {
            if v < 0.6 || s < 0.4 {
                ColourGroup::Brown
            } else {
                ColourGroup::Yellow
            }
        }
        h if h < 170.0 => ColourGroup::Green,
        _ => ColourGroup::Blue,
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn a_part_is_shown_in_its_deepest_category() {
        use super::{Node, PartName, category_of};
        let p = |n: &str| PartName::new(n);
        let leaf = |name: &str, parts: &[&str]| Node { name: name.into(), parts: parts.iter().map(|n| p(n)).collect(), children: vec![] };
        let tree = vec![
            leaf("Bricks", &["3001.dat"]),
            Node {
                name: "Beams".into(),
                parts: vec![p("32524.dat"), p("40490.dat"), p("6629.dat")],
                children: vec![leaf("Straight", &["32524.dat", "40490.dat"]), leaf("Bent", &[])],
            },
        ];
        assert_eq!(category_of(&tree, &p("40490.dat")), Some(vec!["Beams".to_string(), "Straight".to_string()]));
        assert_eq!(category_of(&tree, &p("6629.dat")), Some(vec!["Beams".to_string()]), "in no child: the parent");
        assert_eq!(category_of(&tree, &p("3001.dat")), Some(vec!["Bricks".to_string()]));
        assert_eq!(category_of(&tree, &p("99999.dat")), None);
    }

    #[test]
    fn a_gear_ring_quarter_starts_turned_and_a_set_angle_beats_that() {
        use super::{PaletteSettings, PartName};
        let ring = PartName::new("24121.dat");
        let mut s = PaletteSettings::default();
        assert_eq!(s.angle(&ring), [-90, 0, 0]);
        assert_eq!(s.angle(&PartName::new("3001.dat")), [0; 3]);
        s.set_angle(&ring, [0; 3]);
        assert_eq!(s.angle(&ring), [0; 3], "the usual view is a choice here");
        s.set_angle(&ring, [-90, 0, 0]);
        assert!(s.angles.is_empty(), "the default isn't saved");
    }

    #[test]
    fn colours_group_by_hue() {
        use super::{ColourGroup as G, hue_group};
        for (rgb, want) in [
            ([5, 19, 29], G::Neutral),     // Black
            ([160, 165, 169], G::Neutral), // Light bluish grey
            ([255, 255, 255], G::Neutral), // White
            ([201, 26, 9], G::Red),        // Red
            ([252, 151, 172], G::Purple),  // Pink
            ([254, 138, 24], G::Orange),   // Orange
            ([88, 42, 18], G::Brown),      // Reddish brown
            ([228, 205, 158], G::Brown),   // Tan
            ([242, 205, 55], G::Yellow),   // Yellow
            ([35, 120, 65], G::Green),     // Green
            ([187, 233, 11], G::Green),    // Lime
            ([0, 85, 191], G::Blue),       // Blue
            ([10, 52, 99], G::Blue),       // Dark blue
            ([129, 0, 123], G::Purple),    // Magenta
        ] {
            assert_eq!(hue_group(rgb), want, "{rgb:?}");
        }
    }
}
