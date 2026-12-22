//! Resolving a parts bin's missing parts: a window that shows the part numbers the library lacks,
//! suggests parts to use instead and lets the user type one. Each answer is remembered in
//! [`PaletteSettings`], for every bin: the bin itself keeps the numbers it came with.
//!
//! Suggestions come from Rebrickable's free CSV dumps (no API key, as `common_colours`), fetched at
//! most weekly into the cache: `part_relationships` says 88738 is an alternate of 18938, and `parts`
//! names numbers the library can't. Without them, the only suggestions are the same number with
//! another mould letter.

use crate::common_colours::{csv_fields, download, is_fresh};
use crate::palette_ui::{Actions, PaletteSettings, PaletteUi, library_name};
use kb_editor::palette::{base_number, is_placeable, search};
use kb_editor::partbin::PartBin;
use kb_ldraw::{ColorCode, Library, PartName};
use std::collections::HashMap;
use std::io::{BufRead, BufReader};
use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, channel};

/// Suggestions shown for one part at most.
const SUGGESTIONS: usize = 6;
/// Search results shown under the box at most.
const MATCHES: usize = 5;
/// A row's thumbnail.
const THUMB: f32 = 40.0;

/// How a suggestion relates to the missing part, nearest first.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Link {
    /// BrickLink Studio's own file name for the part: the LDraw number with `-bl` after it.
    Studio,
    /// BrickLink's number for the part, which the LDraw file lists among its keywords.
    Keyword,
    Mould,
    Alternate,
    /// The same number with another mould letter (found in the library).
    Letter,
    /// The plain part a printed or patterned one is made from.
    Plain,
    /// The user's earlier answer, reopened.
    Chosen,
}

impl Link {
    fn label(self) -> &'static str {
        match self {
            Self::Studio => "Studio's name for it",
            Self::Keyword => "BrickLink's number for it",
            Self::Mould => "another mould",
            Self::Alternate => "alternate",
            Self::Letter => "same number",
            Self::Plain => "plain version",
            Self::Chosen => "your choice",
        }
    }

    /// Good enough to be picked before the user looks. A plain part looks different.
    fn clear(self) -> bool {
        matches!(self, Self::Studio | Self::Keyword | Self::Mould | Self::Alternate | Self::Letter)
    }
}

/// What Rebrickable knows of part numbers: how they relate, and their names. All lowercase.
#[derive(Debug, Default)]
pub struct PartLinks {
    links: HashMap<String, Vec<(Link, String)>>,
    names: HashMap<String, String>,
}

impl PartLinks {
    /// From `part_relationships.csv` (`rel_type,child_part_num,parent_part_num`) and `parts.csv`
    /// (`part_num,name,…`). Moulds and alternates work both ways; a print only leads to its plain
    /// part, not the other way. Pairs and sub-parts aren't the same part at all.
    fn parse(relationships: &[String], parts: &[String]) -> Self {
        let mut links: HashMap<String, Vec<(Link, String)>> = HashMap::new();
        for line in relationships.iter().skip(1) {
            let f = csv_fields(line);
            let [kind, child, parent, ..] = &f[..] else { continue };
            let (child, parent) = (child.to_ascii_lowercase(), parent.to_ascii_lowercase());
            match kind.as_str() {
                "M" | "A" => {
                    let link = if kind == "M" { Link::Mould } else { Link::Alternate };
                    links.entry(parent.clone()).or_default().push((link, child.clone()));
                    links.entry(child).or_default().push((link, parent));
                }
                "P" | "T" => links.entry(child).or_default().push((Link::Plain, parent)),
                _ => {}
            }
        }
        let names = parts
            .iter()
            .skip(1)
            .filter_map(|l| {
                let mut f = csv_fields(l).into_iter();
                Some((f.next()?.to_ascii_lowercase(), f.next()?))
            })
            .collect();
        Self { links, names }
    }
}

/// Loads (or refreshes, then loads) on a worker thread.
pub fn spawn(cache: PathBuf) -> Receiver<Result<PartLinks, String>> {
    let (tx, rx) = channel();
    std::thread::spawn(move || {
        let dir = cache.join("rebrickable");
        let _ = tx.send(dump(&dir, "part_relationships").and_then(|r| Ok(PartLinks::parse(&r, &dump(&dir, "parts")?))));
    });
    rx
}

/// A dump's lines: the cached file, refreshed weekly; offline, the last one.
fn dump(dir: &Path, name: &str) -> Result<Vec<String>, String> {
    let file = dir.join(format!("{name}.csv.gz"));
    if !is_fresh(&file)
        && let Err(e) = fetch(dir, name, &file)
    {
        if !file.exists() {
            return Err(e);
        }
        eprintln!("parts bins: {e}; using the last download");
    }
    let gz = std::fs::read(&file).map_err(|e| format!("{}: {e}", file.display()))?;
    BufReader::new(flate2::read::GzDecoder::new(&gz[..])).lines().collect::<Result<_, _>>().map_err(|e| format!("{name}: {e}"))
}

fn fetch(dir: &Path, name: &str, file: &Path) -> Result<(), String> {
    std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    // Whole or not at all, as with the part counts.
    let part = file.with_extension("gz.part");
    std::fs::write(&part, download(name)?).map_err(|e| format!("{}: {e}", part.display()))?;
    std::fs::rename(&part, file).map_err(|e| format!("{}: {e}", file.display()))
}

/// A part to use instead, and why.
#[derive(Debug, Clone, PartialEq)]
pub struct Suggestion {
    pub part: PartName,
    pub link: Link,
}

/// The ending of an assembly's number (`c01` of `22169c01`), or nothing.
fn assembly_ending(stem: &str) -> &str {
    match stem.rfind('c') {
        Some(i) if i > 0 && stem.len() - i == 3 && stem[i + 1..].bytes().all(|b| b.is_ascii_digit()) => &stem[i..],
        _ => "",
    }
}

/// Library parts for a name another program gave the part: BrickLink Studio writes some as the
/// LDraw number with `-bl` after it (`68488c01-bl`), others as BrickLink's own number
/// (`bb0959c01`), which the LDraw file names among its keywords (`BrickLink bb0959c01`).
fn other_names(stem: &str, lib: &Library) -> Vec<Suggestion> {
    let plain = stem.strip_suffix("-bl");
    let studio = plain
        .and_then(|s| library_name(lib, &PartName::new(&format!("{s}.dat"))))
        .filter(|p| lib.entry(p).is_some_and(is_placeable))
        .map(|part| Suggestion { part, link: Link::Studio });
    let number = plain.unwrap_or(stem);
    let named = |k: &str| {
        let mut words = k.split_whitespace();
        words.next().is_some_and(|w| w.eq_ignore_ascii_case("bricklink")) && words.next().is_some_and(|w| w.eq_ignore_ascii_case(number))
    };
    let mut keyword: Vec<Suggestion> = lib
        .entries()
        .iter()
        .filter(|e| is_placeable(e) && e.name.stem() != stem && e.keywords.iter().any(|k| named(k)))
        .map(|e| Suggestion { part: e.name.clone(), link: Link::Keyword })
        .collect();
    // The part and the part with its cable both name the number: the one that ends alike first.
    let ending = assembly_ending(number);
    keyword.sort_by_key(|s| assembly_ending(s.part.stem()) != ending);
    studio.into_iter().chain(keyword).collect()
}

/// Library parts for the missing `part`, nearest first.
pub fn suggest(part: &PartName, links: Option<&PartLinks>, lib: &Library) -> Vec<Suggestion> {
    let stem = part.stem();
    let linked = links.and_then(|l| l.links.get(stem)).into_iter().flatten().filter_map(|(link, other)| {
        let part = library_name(lib, &PartName::new(&format!("{other}.dat")))?;
        Some(Suggestion { part, link: *link })
    });
    let base = base_number(stem);
    let letters = lib
        .entries()
        .iter()
        .filter(|e| is_placeable(e) && e.name.stem() != stem && base_number(e.name.stem()) == base)
        .map(|e| Suggestion { part: e.name.clone(), link: Link::Letter });
    let mut found: Vec<Suggestion> = other_names(stem, lib).into_iter().chain(linked).chain(letters).collect();
    // Stable: the dump's order within a kind. The nearest link of a part is the one that stays.
    found.sort_by_key(|s| s.link);
    let mut seen = Vec::new();
    found.retain(|s| {
        let new = !seen.contains(&s.part);
        seen.push(s.part.clone());
        new
    });
    found.truncate(SUGGESTIONS);
    found
}

/// What a row will do when applied.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Pick {
    Leave,
    Suggested(usize),
    Typed,
}

/// One missing part in the window.
#[derive(Debug)]
struct Row {
    part: PartName,
    /// Rebrickable's name for it.
    title: Option<String>,
    colour: Option<u32>,
    count: u32,
    options: Vec<Suggestion>,
    /// The user's earlier answer, which a new lookup must not undo.
    earlier: Option<PartName>,
    pick: Pick,
    /// The user chose: a lookup arriving now leaves the pick alone.
    decided: bool,
    query: String,
    /// The library part the query names exactly.
    typed: Option<PartName>,
    matches: Vec<PartName>,
}

impl Row {
    /// Fills in the suggestions, picking the first clear one unless the user has decided.
    fn look_up(&mut self, links: Option<&PartLinks>, lib: &Library) {
        self.title = links.and_then(|l| l.names.get(self.part.stem())).cloned();
        self.options = suggest(&self.part, links, lib);
        if let Some(e) = self.earlier.clone()
            && !self.options.iter().any(|s| s.part == e)
        {
            self.options.insert(0, Suggestion { part: e, link: Link::Chosen });
        }
        if let Some(i) = self.earlier.as_ref().and_then(|e| self.options.iter().position(|s| s.part == *e)) {
            self.pick = Pick::Suggested(i);
        } else if !self.decided {
            self.pick = match self.options.first() {
                Some(s) if s.link.clear() => Pick::Suggested(0),
                _ => Pick::Leave,
            };
        }
    }

    /// The box changed: an exact number is picked; anything else searches.
    fn query_changed(&mut self, lib: &Library) {
        let q = self.query.trim().to_ascii_lowercase();
        self.typed = None;
        self.matches.clear();
        if !q.is_empty() {
            let file = if q.ends_with(".dat") { q.clone() } else { format!("{q}.dat") };
            self.typed = library_name(lib, &PartName::new(&file)).filter(|p| lib.entry(p).is_some_and(is_placeable));
            self.matches = search(lib, &q, MATCHES + 1);
            self.matches.retain(|p| Some(p) != self.typed.as_ref());
            self.matches.truncate(MATCHES);
        }
        if self.typed.is_some() {
            self.pick = Pick::Typed;
            self.decided = true;
        } else if self.pick == Pick::Typed {
            self.pick = Pick::Leave;
        }
    }

    fn chosen(&self) -> Option<&PartName> {
        match self.pick {
            Pick::Leave => None,
            Pick::Suggested(i) => self.options.get(i).map(|s| &s.part),
            Pick::Typed => self.typed.as_ref(),
        }
    }
}

/// The window's state for one bin, or for the open model's missing parts.
#[derive(Debug)]
pub struct Resolver {
    /// The bin's name (the model's file name for a model).
    bin: String,
    /// The open model's parts: Apply swaps them in the model instead of remembering the answers.
    model: bool,
    rows: Vec<Row>,
    /// The Rebrickable data has been used.
    linked: bool,
}

impl Resolver {
    /// The parts of `bin` to ask about. `all`: also the ones answered before, to change them; else
    /// only the new ones. None when there is nothing to ask.
    pub fn new(bin: &PartBin, settings: &PaletteSettings, lib: &Library, all: bool) -> Option<Self> {
        let mut rows = Vec::new();
        for (part, colour, count) in bin.parts() {
            let part = PartName::new(&part);
            if library_name(lib, &part).is_some() {
                continue;
            }
            let earlier = settings.part_override(&part, lib);
            let left = settings.left_missing.contains(&part.to_string());
            if !all && (earlier.is_some() || left) {
                continue;
            }
            rows.push(Row {
                part,
                title: None,
                colour,
                count,
                options: Vec::new(),
                decided: earlier.is_some() || left,
                earlier,
                pick: Pick::Leave,
                query: String::new(),
                typed: None,
                matches: Vec::new(),
            });
        }
        let mut r = (all || !rows.is_empty()).then(|| Self { bin: bin.name.clone(), model: false, rows, linked: false })?;
        r.look_up(None, lib);
        Some(r)
    }

    /// The open model's missing parts (`name`: its file name). An answer given for a parts bin
    /// is picked to start with. None when nothing is missing.
    pub fn for_model(name: &str, missing: &crate::missing_parts::Info, settings: &PaletteSettings, lib: &Library) -> Option<Self> {
        let rows: Vec<Row> = missing
            .parts
            .iter()
            .map(|p| Row {
                part: p.name.clone(),
                title: None,
                colour: Some(p.colour),
                count: p.lines.len() as u32,
                options: Vec::new(),
                earlier: settings.part_override(&p.name, lib),
                pick: Pick::Leave,
                decided: false,
                query: String::new(),
                typed: None,
                matches: Vec::new(),
            })
            .collect();
        let mut r = (!rows.is_empty()).then(|| Self { bin: name.to_string(), model: true, rows, linked: false })?;
        r.look_up(None, lib);
        Some(r)
    }

    /// Whether this is the open model's window.
    pub fn of_model(&self) -> bool {
        self.model
    }

    fn look_up(&mut self, links: Option<&PartLinks>, lib: &Library) {
        self.linked = links.is_some();
        for row in &mut self.rows {
            row.look_up(links, lib);
        }
    }

    /// What Apply settles: each part, with what to use instead (none: leave it missing). A row the
    /// user hasn't touched says nothing until the lookup has had its say: it is asked about again.
    pub fn answers(&self) -> Vec<(PartName, Option<PartName>)> {
        self.rows.iter().filter(|r| self.linked || r.decided).map(|r| (r.part.clone(), r.chosen().cloned())).collect()
    }
}

/// A part's thumbnail, asked for if it isn't there yet.
fn thumb(ui: &mut egui::Ui, pal: &PaletteUi, settings: &PaletteSettings, part: &PartName, colour: ColorCode, act: &mut Actions) {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(THUMB, THUMB), egui::Sense::hover());
    ui.painter().rect_filled(rect, 3.0, ui.visuals().extreme_bg_color);
    let key = (part.clone(), colour, settings.angle(part));
    match pal.textures.get(&key) {
        Some(t) => {
            let uv = egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0));
            ui.painter().image(t.id(), rect.shrink(2.0), uv, egui::Color32::WHITE);
        }
        None => act.wanted.push(key),
    }
}

/// A choice with its thumbnail: the part's number and description.
#[allow(clippy::too_many_arguments)]
fn part_choice(
    ui: &mut egui::Ui,
    pal: &PaletteUi,
    settings: &PaletteSettings,
    lib: &Library,
    (part, colour): (&PartName, ColorCode),
    selected: bool,
    why: &str,
    act: &mut Actions,
) -> bool {
    ui.horizontal(|ui| {
        thumb(ui, pal, settings, part, colour, act);
        let text = lib.entry(part).map_or_else(|| part.stem().to_string(), |e| format!("{}  {}", part.stem(), e.description));
        let clicked = ui.radio(selected, text).clicked();
        ui.weak(why);
        clicked
    })
    .inner
}

/// One row: what is missing, what can stand in, and the box.
fn row_ui(ui: &mut egui::Ui, row: &mut Row, pal: &PaletteUi, settings: &PaletteSettings, lib: &Library, act: &mut Actions) {
    let colour = ColorCode(row.colour.unwrap_or(settings.colour));
    ui.horizontal(|ui| {
        ui.strong(row.part.stem());
        ui.label(row.title.as_deref().unwrap_or("not in Rebrickable's list"));
        ui.weak(format!("×{}", row.count));
        ui.hyperlink_to("Rebrickable", format!("https://rebrickable.com/parts/{}/", row.part.stem()))
            .on_hover_text("Open this number on rebrickable.com");
    });
    ui.indent(row.part.clone(), |ui| {
        for i in 0..row.options.len() {
            let s = row.options[i].clone();
            if part_choice(ui, pal, settings, lib, (&s.part, colour), row.pick == Pick::Suggested(i), s.link.label(), act) {
                row.pick = Pick::Suggested(i);
                row.decided = true;
            }
        }
        if let Some(part) = row.typed.clone()
            && part_choice(ui, pal, settings, lib, (&part, colour), row.pick == Pick::Typed, "typed", act)
        {
            row.pick = Pick::Typed;
        }
        if ui.radio(row.pick == Pick::Leave, "Leave missing").clicked() {
            row.pick = Pick::Leave;
            row.decided = true;
        }
        let edit = egui::TextEdit::singleline(&mut row.query).hint_text("Another part: a number, or words to search").desired_width(300.0);
        if ui.add(edit).changed() {
            row.query_changed(lib);
        }
        for m in row.matches.clone() {
            let text = lib.entry(&m).map_or_else(|| m.stem().to_string(), |e| format!("{}  {}", m.stem(), e.description));
            if ui.selectable_label(false, text).clicked() {
                row.query = m.stem().to_string();
                row.query_changed(lib);
            }
        }
        if !row.query.trim().is_empty() && row.typed.is_none() && row.matches.is_empty() {
            ui.colored_label(crate::theme::P.warn, "No part in the library matches this.");
        }
    });
}

/// The window, while one is open.
pub fn window(ui: &egui::Ui, pal: &mut PaletteUi, settings: &PaletteSettings, lib: &Library, act: &mut Actions) {
    let Some(mut r) = pal.resolver.take() else { return };
    if let Some(links) = pal.links.as_deref().filter(|_| !r.linked) {
        r.look_up(Some(links), lib);
    }
    let (mut apply, mut cancel) = (false, false);
    egui::Modal::new(egui::Id::unique("bin_resolve")).frame(crate::kit::dialog_frame()).show(ui.ctx(), |ui| {
        ui.set_width(600.0);
        crate::kit::dialog_title(ui, "Resolve missing parts");
        crate::kit::text(ui, r.bin.clone(), crate::theme::P.text_weak);
        ui.add_space(4.0);
        if pal.links_loading() {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.weak("Looking the parts up on Rebrickable…");
            });
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(200));
        } else if pal.links.is_none() {
            ui.colored_label(crate::theme::P.warn, "Couldn't reach Rebrickable: only other mould letters are suggested. You can still type a part.");
        }
        if r.rows.is_empty() {
            ui.label(if r.model { "Every part of this model is in the library." } else { "Every part of this bin is in the library." });
        }
        egui::ScrollArea::vertical().max_height(ui.ctx().content_rect().height() * 0.65).show(ui, |ui| {
            for (i, row) in r.rows.iter_mut().enumerate() {
                if i > 0 {
                    ui.separator();
                }
                row_ui(ui, row, pal, settings, lib, act);
            }
        });
        ui.add_space(6.0);
        ui.weak(if r.model {
            "Apply swaps each part where it is, turned as it is, in its colour (one Undo puts them all back). A part drawn by another program can sit a little differently: look where each ended up. Matches from Rebrickable (rebrickable.com)."
        } else {
            "Each choice is remembered for all bins. The tile keeps the bin's colour and count. Matches from Rebrickable (rebrickable.com)."
        });
        ui.add_space(4.0);
        // Enter belongs to the part fields.
        let a = crate::kit::DialogButtons::new(crate::kit::Btn::primary("Apply")).enabled(!r.rows.is_empty()).no_enter().show(ui);
        use crate::help::HelpExt;
        a.primary.help(if r.model { "missing-parts" } else { "parts-bins" });
        (apply, cancel) = (a.confirm, a.cancel);
    });
    if apply && r.model {
        act.resolved_model = Some(r.answers());
    } else if apply {
        act.resolved = Some(r.answers());
    } else if !cancel {
        pal.resolver = Some(r);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::palette_ui::BinView;
    use kb_ldraw::{LibraryConfig, LibraryRoot, RootKind, RootSource};

    fn lib(parts: &[(&str, &str)]) -> (tempfile::TempDir, Library) {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("parts");
        std::fs::create_dir_all(&p).unwrap();
        for (name, desc) in parts {
            std::fs::write(
                p.join(name),
                format!("0 {desc}\r\n0 Name: {name}\r\n0 !LDRAW_ORG Part UPDATE 2004-01\r\n3 16 0 0 0 1 0 0 0 1 0\r\n"),
            )
            .unwrap();
        }
        let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Dir(dir.path().into()), kind: RootKind::Official }] };
        let l = Library::open(cfg, None).unwrap();
        (dir, l)
    }

    fn turntables() -> (tempfile::TempDir, Library) {
        lib(&[
            ("18938.dat", "Technic Turntable 60 Tooth Top"),
            ("18939.dat", "Technic Turntable 60 Tooth Bottom"),
            ("3648a.dat", "Technic Gear 24 Tooth"),
            ("3648b.dat", "Technic Gear 24 Tooth with Axle Hole"),
            ("3626c.dat", "Minifig Head"),
        ])
    }

    /// The real rows for the turntable, with a pair that must not count as the same part.
    fn links() -> PartLinks {
        let rel = [
            "rel_type,child_part_num,parent_part_num",
            "R,18939,18938",
            "A,88738,18938",
            "R,88738,18939",
            "M,3192a,3192",
            "P,3626cpr3662,3626c",
            "B,43464,6282c01",
        ];
        let parts = ["part_num,name,part_cat_id", "88738,\"Technic Turntable Large Type 4 Top, 60 Tooth\",52"];
        PartLinks::parse(&rel.map(String::from), &parts.map(String::from))
    }

    fn bin() -> PartBin {
        PartBin::parse_pbg(
            "<items>\n3648a.dat:[color=0] [count=2]\n88738.dat:[color=71] [count=3]\n18938.dat:[color=71] [count=1]\n88738.dat:[color=0] [count=1]\n10105335.dat:[count=1]\n",
            "turn",
        )
    }

    fn name(s: &str) -> PartName {
        PartName::new(s)
    }

    #[test]
    fn studios_names_lead_to_the_ldraw_part() {
        let (_d, l) = lib(&[
            ("68488c01.dat", "Electric Powered Up Small Angular Motor with Coiled Cable"),
            (
                "22169.dat",
                "Electric Control+ L Motor
0 !KEYWORDS BrickLink bb0959c01",
            ),
            (
                "22169c01.dat",
                "Electric Control+ L Motor with Coiled Cable
0 !KEYWORDS BrickLink bb0959c01, Rebrickable 22169",
            ),
            (
                "3648b.dat",
                "Technic Gear 24 Tooth
0 !KEYWORDS Rebrickable bb0959c01",
            ),
        ]);
        let found = suggest(&name("68488c01-bl.dat"), None, &l);
        assert_eq!(found, [Suggestion { part: name("68488c01.dat"), link: Link::Studio }]);
        // The part with its cable ends as the missing one does: it comes first.
        let found = suggest(&name("bb0959c01.dat"), None, &l);
        assert_eq!(
            found,
            [Suggestion { part: name("22169c01.dat"), link: Link::Keyword }, Suggestion { part: name("22169.dat"), link: Link::Keyword }]
        );
        assert!(found[0].link.clear());
        assert!(suggest(&name("bb1142c01.dat"), None, &l).is_empty());
        assert_eq!((assembly_ending("22169c01"), assembly_ending("22169"), assembly_ending("c01")), ("c01", "", ""));
    }

    #[test]
    fn an_alternate_is_found_and_a_pair_is_not() {
        let (_d, l) = turntables();
        let found = suggest(&name("88738.dat"), Some(&links()), &l);
        assert_eq!(found, [Suggestion { part: name("18938.dat"), link: Link::Alternate }]);
        assert_eq!(links().names["88738"], "Technic Turntable Large Type 4 Top, 60 Tooth");
    }

    #[test]
    fn alternates_work_both_ways_and_prints_only_towards_the_plain_part() {
        let l = links();
        assert_eq!(l.links["18938"], [(Link::Alternate, "88738".to_string())]);
        assert_eq!(l.links["3626cpr3662"], [(Link::Plain, "3626c".to_string())]);
        assert!(!l.links.contains_key("3626c"));
        assert!(!l.links.contains_key("43464"), "sub-parts aren't links");
    }

    #[test]
    fn another_mould_letter_needs_no_rebrickable() {
        let (_d, l) = turntables();
        let found: Vec<PartName> = suggest(&name("3648c.dat"), None, &l).into_iter().map(|s| s.part).collect();
        assert_eq!(found, [name("3648a.dat"), name("3648b.dat")]);
        assert!(suggest(&name("10105335.dat"), None, &l).is_empty());
    }

    #[test]
    fn a_print_is_listed_but_not_picked() {
        let (_d, l) = turntables();
        let links = links();
        let mut s = PaletteSettings::default();
        s.add_bin(PartBin::parse_pbg("<items>\n3626cpr3662.dat\n", "heads"));
        let mut r = Resolver::new(&s.bins[0], &s, &l, false).unwrap();
        r.look_up(Some(&links), &l);
        assert_eq!(r.rows[0].options, [Suggestion { part: name("3626c.dat"), link: Link::Plain }]);
        assert_eq!(r.answers(), [(name("3626cpr3662.dat"), None)]);
    }

    #[test]
    fn an_override_keeps_counts_and_colours_and_the_rest_stays_missing() {
        let (_d, l) = turntables();
        let mut s = PaletteSettings::default();
        s.resolve_part(&name("88738.dat"), Some(&name("18938.dat")));
        let v = BinView::of(&bin(), &l, &s.overrides);
        assert_eq!(v.count[&name("18938.dat")], 5, "its own one and the four of 88738");
        assert_eq!(v.colour[&name("18938.dat")], ColorCode(71), "the colour there is most of, over both numbers");
        assert_eq!(v.parts, [name("3648a.dat"), name("18938.dat")]);
        assert_eq!(v.missing, ["10105335.dat"]);
        assert_eq!(v.stand_ins[&name("18938.dat")], ["88738"]);
    }

    #[test]
    fn without_an_override_nothing_is_dropped() {
        let (_d, l) = turntables();
        let v = BinView::of(&bin(), &l, &Default::default());
        assert_eq!(v.count[&name("18938.dat")], 1);
        assert_eq!(v.missing, ["88738.dat", "10105335.dat"]);
    }

    #[test]
    fn the_window_prefills_the_clear_match_and_applying_it_persists_over_a_reimport() {
        let (_d, l) = turntables();
        let links = links();
        let mut s = PaletteSettings::default();
        s.add_bin(bin());
        let mut r = Resolver::new(&s.bins[0], &s, &l, false).unwrap();
        assert!(r.answers().is_empty(), "Apply before the lookup comes remembers nothing");
        r.look_up(Some(&links), &l);
        assert_eq!(r.answers(), [(name("88738.dat"), Some(name("18938.dat"))), (name("10105335.dat"), None)]);
        for (part, to) in r.answers() {
            s.resolve_part(&part, to.as_ref());
        }
        // Saved and read back, as the settings file does.
        let text = ron::to_string(&s).unwrap();
        let mut s: PaletteSettings = ron::from_str(&text).unwrap();
        s.add_bin(bin());
        assert_eq!(s.bins.len(), 1);
        assert!(Resolver::new(&s.bins[0], &s, &l, false).is_none(), "a re-import asks nothing");
        let v = BinView::of(&s.bins[0], &l, &s.overrides);
        assert_eq!(v.count[&name("18938.dat")], 5);
        assert_eq!(v.missing, ["10105335.dat"], "left missing, still listed");
    }

    #[test]
    fn resolving_again_shows_the_answers_and_can_undo_them() {
        let (_d, l) = turntables();
        let mut s = PaletteSettings::default();
        s.add_bin(bin());
        s.resolve_part(&name("88738.dat"), Some(&name("18938.dat")));
        s.resolve_part(&name("10105335.dat"), None);
        let mut r = Resolver::new(&s.bins[0], &s, &l, true).unwrap();
        assert_eq!(r.answers(), [(name("88738.dat"), Some(name("18938.dat"))), (name("10105335.dat"), None)]);
        assert_eq!(r.rows[0].options[0].link, Link::Chosen);
        r.rows[0].pick = Pick::Leave;
        for (part, to) in r.answers() {
            s.resolve_part(&part, to.as_ref());
        }
        assert!(s.overrides.is_empty());
        assert_eq!(BinView::of(&s.bins[0], &l, &s.overrides).missing, ["88738.dat", "10105335.dat"]);
    }

    #[test]
    fn a_late_lookup_leaves_a_decided_row_alone() {
        let (_d, l) = turntables();
        let links = links();
        let mut s = PaletteSettings::default();
        s.add_bin(bin());
        let mut r = Resolver::new(&s.bins[0], &s, &l, false).unwrap();
        r.rows[0].query = "3648a".into();
        r.rows[0].query_changed(&l);
        assert_eq!(r.answers(), [(name("88738.dat"), Some(name("3648a.dat")))], "only what the user chose, before the lookup");
        r.look_up(Some(&links), &l);
        assert_eq!(r.answers()[0].1, Some(name("3648a.dat")));
    }

    #[test]
    fn a_typed_number_has_to_exist() {
        let (_d, l) = turntables();
        let mut s = PaletteSettings::default();
        s.add_bin(bin());
        let mut r = Resolver::new(&s.bins[0], &s, &l, false).unwrap();
        let row = &mut r.rows[0];
        row.query = " 18938 ".into();
        row.query_changed(&l);
        assert_eq!(row.chosen(), Some(&name("18938.dat")));
        row.query = "18938999".into();
        row.query_changed(&l);
        assert_eq!(row.chosen(), None, "changing it to no part takes the pick back");
        assert!(row.matches.is_empty());
        row.query = "turntable".into();
        row.query_changed(&l);
        assert_eq!(row.chosen(), None, "words search");
        assert_eq!(row.matches.len(), 2);
    }

    #[test]
    fn the_part_itself_beats_an_override_once_the_library_has_it() {
        let (_d, l) = lib(&[("88738.dat", "Turntable Type 4"), ("18938.dat", "Turntable Type 3")]);
        let mut s = PaletteSettings::default();
        s.resolve_part(&name("88738.dat"), Some(&name("18938.dat")));
        let v = BinView::of(&bin(), &l, &s.overrides);
        assert_eq!(v.count[&name("88738.dat")], 4);
        assert_eq!(v.count[&name("18938.dat")], 1);
    }

    #[test]
    fn an_override_to_a_part_that_went_away_is_missing_again_and_asked_about() {
        let (_d, l) = lib(&[("3001.dat", "Brick 2 x 4")]);
        let mut s = PaletteSettings::default();
        s.resolve_part(&name("88738.dat"), Some(&name("18938.dat")));
        s.add_bin(PartBin::parse_pbg("<items>\n88738.dat\n", "t"));
        assert_eq!(BinView::of(&s.bins[0], &l, &s.overrides).missing, ["88738.dat"]);
        assert!(Resolver::new(&s.bins[0], &s, &l, false).is_some());
    }
}
