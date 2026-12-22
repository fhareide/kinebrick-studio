//! How common each part is and the colour it most often comes in, from Rebrickable's free daily
//! CSV dumps (no API key, as tex2ldraw reads them): how many of each part every set inventory
//! holds in each colour, spares left out. The dumps download at most weekly into the cache; what
//! is kept is a small summary (`part_colours.tsv`: part, most common Rebrickable colour, pieces in
//! it, pieces in all colours, every colour it comes in). Offline, the last summary is used (an
//! older `part_counts.tsv`, without the colour lists, when that is all there is).
//!
//! Rebrickable's colour ids follow LDraw's codes for nearly every colour; each is checked against
//! the LDraw colour table's RGB, and one that differs goes to the LDraw colour nearest in RGB.

use kb_ldraw::{ColorCode, Library, PartName};
use std::collections::HashMap;
use std::io::{BufRead, BufReader, Read};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::mpsc::{Receiver, channel};
use std::time::{Duration, SystemTime};

const DOWNLOADS: &str = "https://cdn.rebrickable.com/media/downloads";
/// How old the summary may get before the dumps are fetched again.
const MAX_AGE: Duration = Duration::from_secs(7 * 24 * 3600);

/// Pieces in all sets from which a part counts as common, and as occasional (see
/// [`CommonColours::tier`]).
const COMMON: u64 = 300;
const OCCASIONAL: u64 = 30;

/// Each part's most common colour (an LDraw code, when one matches), how many pieces of it all
/// sets hold, and every colour it comes in, by part number.
#[derive(Debug, Default)]
pub struct CommonColours {
    by_part: HashMap<String, Entry>,
}

#[derive(Debug, Default)]
struct Entry {
    best: Option<ColorCode>,
    total: u64,
    /// The LDraw colours sets hold it in (sorted); empty when the summary has no colour lists.
    colours: Vec<ColorCode>,
}

impl CommonColours {
    /// `name`'s entry. LDraw splits some moulds into lettered variants (3648a, 3648b) that
    /// Rebrickable may file under the plain number, and the other way round.
    fn entry(&self, name: &PartName) -> Option<&Entry> {
        let stem = name.stem().to_ascii_lowercase();
        if let Some(e) = self.by_part.get(&stem) {
            return Some(e);
        }
        let plain = stem.trim_end_matches(|c: char| c.is_ascii_lowercase());
        if plain.len() < stem.len()
            && !plain.is_empty()
            && let Some(e) = self.by_part.get(plain)
        {
            return Some(e);
        }
        "abcd".chars().find_map(|s| self.by_part.get(&format!("{stem}{s}")))
    }

    /// The colour `name` most often comes in.
    pub fn get(&self, name: &PartName) -> Option<ColorCode> {
        self.entry(name).and_then(|e| e.best)
    }

    /// How common `name` is: 0 common (300 pieces or more over all sets), 1 occasional (30 or
    /// more), 2 rare or unknown. Lists put lower tiers first and keep their order within a tier.
    pub fn tier(&self, name: &PartName) -> u8 {
        match self.entry(name).map_or(0, |e| e.total) {
            n if n >= COMMON => 0,
            n if n >= OCCASIONAL => 1,
            _ => 2,
        }
    }

    /// The colours `name` comes in, as sets on Rebrickable hold it (sorted); `None` for a part
    /// Rebrickable doesn't know, or while only an old summary without colour lists is cached.
    pub fn colours(&self, name: &PartName) -> Option<&[ColorCode]> {
        self.entry(name).map(|e| &e.colours[..]).filter(|c| !c.is_empty())
    }

    /// `name` is known not to come in `colour` (never for 16 and 24, which take another part's
    /// colour, nor for a part Rebrickable doesn't know).
    pub fn not_made_in(&self, name: &PartName, colour: ColorCode) -> bool {
        colour.0 != 16 && colour.0 != 24 && self.colours(name).is_some_and(|c| c.binary_search(&colour).is_err())
    }

    pub fn len(&self) -> usize {
        self.by_part.len()
    }

    /// Loads (or refreshes, then loads) on a worker thread.
    pub fn spawn(lib: Arc<Library>, cache: PathBuf) -> Receiver<Result<CommonColours, String>> {
        let (tx, rx) = channel();
        std::thread::spawn(move || {
            let _ = tx.send(load(&lib, &cache.join("rebrickable")));
        });
        rx
    }
}

fn load(lib: &Library, dir: &Path) -> Result<CommonColours, String> {
    let mut summary = dir.join("part_colours.tsv");
    let colours = dir.join("colors.csv.gz");
    if !(is_fresh(&summary) && colours.exists())
        && let Err(e) = refresh(dir, &summary, &colours)
    {
        // The summary from before the colour lists, if that is all there is.
        let old = dir.join("part_counts.tsv");
        if !summary.exists() && old.exists() {
            summary = old;
        }
        if !(summary.exists() && colours.exists()) {
            return Err(e);
        }
        eprintln!("common colours: {e}; using the last download");
    }
    let to_ldraw = colour_map(lib, &gunzip(&std::fs::read(&colours).map_err(|e| e.to_string())?)?);
    let text = std::fs::read_to_string(&summary).map_err(|e| format!("{}: {e}", summary.display()))?;
    let mut by_part = HashMap::new();
    for line in text.lines() {
        let f: Vec<&str> = line.split('\t').collect();
        let (part, colour, total, all) = match f[..] {
            [part, colour, _, total] => (part, colour, total, ""),
            [part, colour, _, total, all] => (part, colour, total, all),
            _ => continue,
        };
        let (Ok(colour), Ok(total)) = (colour.parse::<i64>(), total.parse::<u64>()) else { continue };
        let mut colours: Vec<ColorCode> = all.split(',').filter_map(|c| to_ldraw.get(&c.parse::<i64>().ok()?).copied()).collect();
        colours.sort();
        colours.dedup();
        by_part.insert(part.to_string(), Entry { best: to_ldraw.get(&colour).copied(), total, colours });
    }
    Ok(CommonColours { by_part })
}

/// A cached summary young enough to use without fetching the dumps again.
pub fn is_fresh(p: &Path) -> bool {
    std::fs::metadata(p).and_then(|m| m.modified()).is_ok_and(|t| SystemTime::now().duration_since(t).unwrap_or_default() < MAX_AGE)
}

/// Downloads the dumps and writes the summary.
fn refresh(dir: &Path, summary: &Path, colours: &Path) -> Result<(), String> {
    std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let colours_gz = download("colors")?;
    let inventory = download("inventory_parts")?;
    // Count each (part, colour); the inventory is ~1.5 million rows, read as it inflates.
    let mut counts: HashMap<(String, i64), u64> = HashMap::new();
    let reader = BufReader::new(flate2::read::GzDecoder::new(&inventory[..]));
    for line in reader.lines().skip(1) {
        let line = line.map_err(|e| format!("inventory_parts: {e}"))?;
        // inventory_id,part_num,color_id,quantity,is_spare,img_url
        let f: Vec<&str> = line.splitn(6, ',').collect();
        let [_, part, colour, qty, spare, ..] = f[..] else { continue };
        if spare.eq_ignore_ascii_case("true") {
            continue;
        }
        let (Ok(colour), Ok(qty)) = (colour.parse::<i64>(), qty.parse::<u64>()) else { continue };
        // -1 "[Unknown]", 9999 "[No Color/Any Color]".
        if !(0..9999).contains(&colour) {
            continue;
        }
        *counts.entry((part.to_ascii_lowercase(), colour)).or_default() += qty;
    }
    // Per part: the most common colour, its pieces, the pieces in all colours, and every colour.
    let mut best: HashMap<String, (i64, u64, u64, Vec<i64>)> = HashMap::new();
    for ((part, colour), n) in counts {
        let e = best.entry(part).or_insert((colour, 0, 0, Vec::new()));
        e.2 += n;
        e.3.push(colour);
        // Ties go to the lower colour id (stable from week to week).
        if n > e.1 || (n == e.1 && colour < e.0) {
            (e.0, e.1) = (colour, n);
        }
    }
    let mut rows: Vec<_> = best.into_iter().collect();
    rows.sort();
    let text: String = rows
        .iter_mut()
        .map(|(p, (c, n, total, all))| {
            all.sort();
            let all: Vec<String> = all.iter().map(|c| c.to_string()).collect();
            format!("{p}\t{c}\t{n}\t{total}\t{}\n", all.join(","))
        })
        .collect();
    // The colours first: a summary is only used with its colour list beside it.
    std::fs::write(colours, colours_gz).map_err(|e| format!("{}: {e}", colours.display()))?;
    // Whole or not at all: a summary cut short by closing the app would pass as fresh for a week.
    let part = summary.with_extension("tsv.part");
    std::fs::write(&part, text).map_err(|e| format!("{}: {e}", part.display()))?;
    std::fs::rename(&part, summary).map_err(|e| format!("{}: {e}", summary.display()))
}

pub fn download(name: &str) -> Result<Vec<u8>, String> {
    let url = format!("{DOWNLOADS}/{name}.csv.gz");
    let mut body = ureq::get(&url).header("User-Agent", "kinebrick-studio").call().map_err(|e| format!("{url}: {e}"))?.into_body();
    body.with_config().limit(256 * 1024 * 1024).read_to_vec().map_err(|e| format!("{url}: {e}"))
}

fn gunzip(bytes: &[u8]) -> Result<String, String> {
    let mut s = String::new();
    flate2::read::GzDecoder::new(bytes).read_to_string(&mut s).map_err(|e| format!("colors.csv.gz: {e}"))?;
    Ok(s)
}

/// Splits one CSV line (quoted fields may hold commas).
pub fn csv_fields(line: &str) -> Vec<String> {
    let (mut out, mut cur, mut quoted) = (Vec::new(), String::new(), false);
    let mut chars = line.chars().peekable();
    while let Some(c) = chars.next() {
        match c {
            '"' if quoted && chars.peek() == Some(&'"') => {
                cur.push('"');
                chars.next();
            }
            '"' => quoted = !quoted,
            ',' if !quoted => out.push(std::mem::take(&mut cur)),
            c => cur.push(c),
        }
    }
    out.push(cur);
    out
}

/// Rebrickable colour id → LDraw code: the same code when its RGB is close, else the nearest
/// LDraw colour of the same transparency (none when nothing is close).
fn colour_map(lib: &Library, colors_csv: &str) -> HashMap<i64, ColorCode> {
    let table: Vec<_> = lib.colours().iter().filter(|d| d.code < 10_000 && d.code != 16 && d.code != 24).collect();
    let dist = |a: [u8; 3], b: [u8; 3]| a.iter().zip(b).map(|(x, y)| (i32::from(*x) - i32::from(y)).abs()).sum::<i32>();
    let mut out = HashMap::new();
    // id,name,rgb,is_trans,...
    for line in colors_csv.lines().skip(1) {
        let f = csv_fields(line);
        let (Some(Ok(id)), Some(rgb), Some(trans)) = (f.first().map(|s| s.parse::<i64>()), f.get(2), f.get(3)) else { continue };
        let Ok(v) = u32::from_str_radix(rgb, 16) else { continue };
        let rgb = [(v >> 16) as u8, (v >> 8) as u8, v as u8];
        let trans = trans.eq_ignore_ascii_case("true");
        let same = table.iter().find(|d| i64::from(d.code) == id).filter(|d| dist(d.value, rgb) <= 120);
        let near =
            || table.iter().filter(|d| (d.alpha < 255) == trans).min_by_key(|d| dist(d.value, rgb)).filter(|d| dist(d.value, rgb) <= 30);
        if let Some(d) = same.or_else(near) {
            out.insert(id, ColorCode(d.code));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Downloads the dumps (into a temporary folder, or `KB_COMMON_DIR`) and prints some parts'
    /// colours:
    /// `cargo test -p kb_app common_colours_live -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn common_colours_live() {
        let lib = crate::open_library(None).expect("library");
        // KB_COMMON_DIR: fill that cache folder instead (the app's is `<cache>/rebrickable`).
        let tmp = tempfile::tempdir().unwrap();
        let dir = std::env::var_os("KB_COMMON_DIR").map_or_else(|| tmp.path().to_path_buf(), PathBuf::from);
        let t = std::time::Instant::now();
        let cc = load(&lib, &dir).unwrap();
        println!("{} parts in {:.1} s", cc.len(), t.elapsed().as_secs_f64());
        let csv = gunzip(&std::fs::read(dir.join("colors.csv.gz")).unwrap()).unwrap();
        let mut moved: Vec<_> = colour_map(&lib, &csv).into_iter().filter(|(id, c)| *id != i64::from(c.0)).collect();
        moved.sort();
        println!("Rebrickable ids given another LDraw code: {moved:?}");
        for p in ["2780", "6558", "43093", "4274", "3673", "32054", "3749", "32062", "3705", "32073", "3648b", "32524", "3001", "64179"] {
            let name = PartName::new(&format!("{p}.dat"));
            let c = cc.get(&name);
            let label = c.and_then(|c| lib.colours().get(c)).map_or("?".to_string(), |d| d.name.to_string());
            println!("{p:>6}: {c:?} {label}, tier {}", cc.tier(&name));
        }
    }

    #[test]
    fn csv_fields_keep_quoted_commas() {
        assert_eq!(csv_fields(r#"1,"Blue, Medium",0055BF,False"#), vec!["1", "Blue, Medium", "0055BF", "False"]);
        assert_eq!(csv_fields(r#"2,"Say ""hi""",x"#), vec!["2", r#"Say "hi""#, "x"]);
    }

    #[test]
    fn lettered_variants_find_the_plain_number_and_back() {
        let entry = |best: u32, total: u64| Entry { best: Some(ColorCode(best)), total, colours: Vec::new() };
        let cc = CommonColours { by_part: [("3648".to_string(), entry(71, 900)), ("6558b".to_string(), entry(1, 40))].into() };
        assert_eq!(cc.get(&PartName::new("3648b.dat")), Some(ColorCode(71)));
        assert_eq!(cc.get(&PartName::new("3648.dat")), Some(ColorCode(71)));
        assert_eq!(cc.get(&PartName::new("6558.dat")), Some(ColorCode(1)));
        assert_eq!(cc.get(&PartName::new("2780.dat")), None);
        assert_eq!(
            [cc.tier(&PartName::new("3648b.dat")), cc.tier(&PartName::new("6558.dat")), cc.tier(&PartName::new("2780.dat"))],
            [0, 1, 2]
        );
    }

    #[test]
    fn a_part_is_not_made_in_a_colour_its_list_leaves_out() {
        let e = Entry { best: Some(ColorCode(0)), total: 500, colours: vec![ColorCode(0), ColorCode(71)] };
        let cc = CommonColours { by_part: [("2780".to_string(), e), ("3001".to_string(), Entry::default())].into() };
        let pin = PartName::new("2780.dat");
        assert!(!cc.not_made_in(&pin, ColorCode(71)));
        assert!(cc.not_made_in(&pin, ColorCode(4)));
        assert!(!cc.not_made_in(&pin, ColorCode(16)), "16 takes another part's colour");
        assert!(!cc.not_made_in(&PartName::new("3001.dat"), ColorCode(4)), "no colour list: nothing known");
        assert!(!cc.not_made_in(&PartName::new("9999.dat"), ColorCode(4)), "a part Rebrickable doesn't know");
    }
}
