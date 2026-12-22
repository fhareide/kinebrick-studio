//! The palette's sortings from outside data (plan `docs/plans/palette-sortings.md`), made on a
//! worker so the palette opens without them; each joins the Sort by list when it is ready.
//!
//! - **Rebrickable**: its free CSV dumps, fetched at most weekly into the cache like the part counts
//!   (`common_colours`). Only a small `part_categories.tsv` is kept.
//! - **Studio** and **BrickLink**: read at start from the user's own BrickLink Studio install. Nothing
//!   of Studio's is copied, cached or shipped: its licence forbids that.
//! - **BrickArchitect** (the `brickarchitect` feature): a data file of theirs, not in the repository
//!   until they agree.

use crate::common_colours::{csv_fields, download, is_fresh};
use kb_editor::palette::{Sorting, from_assignments};
use kb_ldraw::Library;
use std::collections::HashMap;
use std::io::{BufRead, BufReader};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::mpsc::{Receiver, channel};

pub const REBRICKABLE: &str = "Rebrickable";
pub const STUDIO: &str = "Studio";
pub const BRICKLINK: &str = "BrickLink";
#[cfg(feature = "brickarchitect")]
pub const BRICKARCHITECT: &str = "BrickArchitect";

/// A part's category path, by lowercase part number.
type Assigned = HashMap<String, Vec<String>>;

/// What a source came to.
#[derive(Debug)]
pub enum Found {
    Sorting(Sorting),
    /// This source (by name) is not available, and why.
    Missing(&'static str, String),
}

/// The sortings the Sort by list waits for, and what it says meanwhile.
pub fn expected() -> Vec<(String, String)> {
    #[allow(unused_mut)]
    let mut v = vec![(REBRICKABLE, "Loading…"), (STUDIO, "Looking for BrickLink Studio…"), (BRICKLINK, "Looking for BrickLink Studio…")];
    #[cfg(feature = "brickarchitect")]
    v.push((BRICKARCHITECT, "Loading…"));
    v.into_iter().map(|(n, w)| (n.to_string(), w.to_string())).collect()
}

/// Starts the sources on a worker; `hide` works as in the rules.
pub fn spawn(lib: Arc<Library>, hide: Vec<String>, cache: PathBuf, _data: PathBuf) -> Receiver<Found> {
    let (tx, rx) = channel();
    std::thread::spawn(move || {
        let sorting = |id: &str, name: &'static str, credit: &str, assigned: &Assigned| {
            let nodes = from_assignments(&lib, &hide, assigned);
            Found::Sorting(Sorting { id: id.to_string(), name: name.to_string(), credit: credit.to_string(), nodes })
        };
        let from = "Read from your BrickLink Studio install.";
        match studio_dir().ok_or_else(|| "Needs BrickLink Studio installed.".to_string()).and_then(|d| read_studio(&d)) {
            Ok((bricklink, studio)) => {
                let _ = tx.send(sorting("studio", STUDIO, from, &studio));
                let _ = tx.send(sorting("bricklink", BRICKLINK, from, &bricklink));
            }
            Err(e) => {
                eprintln!("palette: Studio's categories: {e}");
                let _ = tx.send(Found::Missing(STUDIO, e.clone()));
                let _ = tx.send(Found::Missing(BRICKLINK, e));
            }
        }
        #[cfg(feature = "brickarchitect")]
        let _ = tx.send(match std::fs::read_to_string(_data.join("palette-brickarchitect.tsv")) {
            Ok(text) => {
                sorting("brickarchitect", BRICKARCHITECT, "Categories from BrickArchitect (brickarchitect.com).", &parse_paths(&text))
            }
            Err(_) => Found::Missing(BRICKARCHITECT, "Its category data is not here yet.".to_string()),
        });
        let _ = tx.send(match load_rebrickable(&cache.join("rebrickable")) {
            Ok(assigned) => sorting("rebrickable", REBRICKABLE, "Categories from Rebrickable (rebrickable.com).", &assigned),
            Err(e) => {
                eprintln!("palette: Rebrickable's categories: {e}");
                Found::Missing(REBRICKABLE, "Needs one download from rebrickable.com.".to_string())
            }
        });
    });
    rx
}

/// The Rebrickable assignments: the cached summary, refreshed weekly; offline, the last one.
fn load_rebrickable(dir: &Path) -> Result<Assigned, String> {
    let summary = dir.join("part_categories.tsv");
    if !is_fresh(&summary)
        && let Err(e) = refresh_rebrickable(dir, &summary)
    {
        if !summary.exists() {
            return Err(e);
        }
        eprintln!("palette: Rebrickable's categories: {e}; using the last download");
    }
    let text = std::fs::read_to_string(&summary).map_err(|e| format!("{}: {e}", summary.display()))?;
    Ok(parse_flat(&text))
}

fn refresh_rebrickable(dir: &Path, summary: &Path) -> Result<(), String> {
    std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let lines = |gz: Vec<u8>| -> Result<Vec<String>, String> {
        BufReader::new(flate2::read::GzDecoder::new(&gz[..])).lines().collect::<Result<_, _>>().map_err(|e| e.to_string())
    };
    let categories = lines(download("part_categories")?)?;
    let parts = lines(download("parts")?)?;
    let text = rebrickable_summary(&categories, &parts);
    if text.is_empty() {
        return Err("the dumps have no parts".to_string());
    }
    // Whole or not at all, as with the part counts.
    let part = summary.with_extension("tsv.part");
    std::fs::write(&part, text).map_err(|e| format!("{}: {e}", part.display()))?;
    std::fs::rename(&part, summary).map_err(|e| format!("{}: {e}", summary.display()))
}

/// One `part<TAB>category` line per part, from `part_categories.csv` (`id,name`) and `parts.csv`
/// (`part_num,name,part_cat_id,…`).
fn rebrickable_summary(categories: &[String], parts: &[String]) -> String {
    let names: HashMap<String, String> = categories
        .iter()
        .skip(1)
        .filter_map(|l| {
            let mut f = csv_fields(l).into_iter();
            Some((f.next()?, f.next()?))
        })
        .collect();
    let mut rows: Vec<String> = parts
        .iter()
        .skip(1)
        .filter_map(|l| {
            let f = csv_fields(l);
            Some(format!("{}\t{}\n", f.first()?.to_ascii_lowercase(), names.get(f.get(2)?)?))
        })
        .collect();
    rows.sort();
    rows.concat()
}

/// `part<TAB>category` lines.
fn parse_flat(text: &str) -> Assigned {
    text.lines().filter_map(|l| l.split_once('\t')).map(|(p, c)| (p.to_string(), vec![c.to_string()])).collect()
}

/// `part<TAB>Category/Subcategory` lines.
#[cfg(any(feature = "brickarchitect", test))]
fn parse_paths(text: &str) -> Assigned {
    text.lines()
        .filter_map(|l| l.split_once('\t'))
        .map(|(p, c)| (p.trim().to_ascii_lowercase(), c.split('/').map(|s| s.trim().to_string()).collect()))
        .collect()
}

/// BrickLink Studio's `data` folder (`KB_STUDIO`: the install folder to read instead).
fn studio_dir() -> Option<PathBuf> {
    let env = std::env::var_os("KB_STUDIO").map(PathBuf::from);
    env.into_iter()
        .chain(["C:/Program Files/Studio 2.0", "/Applications/Studio 2.0"].map(PathBuf::from))
        .map(|d| d.join("data"))
        .find(|d| d.join("StudioPartDefinition2.txt").is_file())
}

/// BrickLink Studio's install folder, when it is installed.
pub fn studio_install() -> Option<PathBuf> {
    // (Through its components: the path shows in Settings, with the platform's separators.)
    studio_dir()?.parent().map(|p| p.components().collect())
}

/// The BrickLink and Studio assignments from an install's `data` folder.
fn read_studio(data: &Path) -> Result<(Assigned, Assigned), String> {
    let read =
        |name: &str| std::fs::read(data.join(name)).map(|b| String::from_utf8_lossy(&b).into_owned()).map_err(|e| format!("{name}: {e}"));
    parse_studio(&read("StudioCategoryDefinition.txt")?, &read("StudioPartDefinition2.txt")?)
}

/// A tab-separated table with a header: each row by column name.
struct Table<'a> {
    columns: HashMap<&'a str, usize>,
    rows: Vec<Vec<&'a str>>,
}

impl<'a> Table<'a> {
    fn parse(text: &'a str) -> Self {
        let mut lines = text.trim_start_matches('\u{feff}').lines();
        let columns = lines.next().unwrap_or("").split('\t').enumerate().map(|(i, c)| (c.trim(), i)).collect();
        Self { columns, rows: lines.map(|l| l.split('\t').collect()).collect() }
    }

    /// The column's index. Studio's format isn't public: a change shows here.
    fn column(&self, name: &str) -> Result<usize, String> {
        self.columns.get(name).copied().ok_or_else(|| format!("no column {name}"))
    }
}

/// The two trees from Studio's category and part tables: (BrickLink, Studio). BrickLink names read
/// `Brick, Modified`: the comma is a level of the tree.
fn parse_studio(definitions: &str, parts: &str) -> Result<(Assigned, Assigned), String> {
    let cell = |row: &[&str], i: usize| row.get(i).map_or("", |c| c.trim()).to_string();
    let defs = Table::parse(definitions);
    let (bl_name, bl_index, bl_sub) = (defs.column("BL CatalogName")?, defs.column("BL Index")?, defs.column("subIndex")?);
    let (xp_main, xp_sub_name, xp_index, xp_sub) = (
        defs.column("XP Main Category Name")?,
        defs.column("XP Sub Category Name")?,
        defs.column("XP Index")?,
        defs.column("XP Sub Index")?,
    );
    let mut bl: HashMap<(String, String), Vec<String>> = HashMap::new();
    let mut xp: HashMap<(String, String), Vec<String>> = HashMap::new();
    for r in &defs.rows {
        let name = cell(r, bl_name);
        if !name.is_empty() {
            bl.entry((cell(r, bl_index), cell(r, bl_sub))).or_insert_with(|| name.split(", ").map(str::to_string).collect());
        }
        let main = cell(r, xp_main);
        if !main.is_empty() && !cell(r, xp_index).is_empty() {
            let path = [main, cell(r, xp_sub_name)].into_iter().filter(|s| !s.is_empty()).collect();
            xp.entry((cell(r, xp_index), cell(r, xp_sub))).or_insert(path);
        }
    }
    let table = Table::parse(parts);
    let ldraw = table.column("LDraw ItemNo")?;
    let (bl_part, bl_part_sub) = (table.column("BLCatalogIndex")?, table.column("BLCatalogSubIndex")?);
    let (xp_part, xp_part_sub) = (table.column("XPCatalogIndex")?, table.column("XPCatalogSubIndex")?);
    let (mut bricklink, mut studio) = (Assigned::new(), Assigned::new());
    for r in &table.rows {
        let name = cell(r, ldraw).to_ascii_lowercase();
        let stem = name.strip_suffix(".dat").unwrap_or(&name);
        if stem.is_empty() {
            continue;
        }
        if let Some(p) = bl.get(&(cell(r, bl_part), cell(r, bl_part_sub))) {
            bricklink.entry(stem.to_string()).or_insert_with(|| p.clone());
        }
        if let Some(p) = xp.get(&(cell(r, xp_part), cell(r, xp_part_sub))) {
            studio.entry(stem.to_string()).or_insert_with(|| p.clone());
        }
    }
    if bricklink.is_empty() || studio.is_empty() {
        return Err("no parts with categories".to_string());
    }
    Ok((bricklink, studio))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rebrickable_dumps_become_a_summary() {
        let cats = ["id,name", "1,Baseplates", "3,\"Bricks, Sloped\""].map(String::from);
        let parts = [
            "part_num,name,part_cat_id,part_material",
            "3039,\"Slope 45, 2 x 2\",3,Plastic",
            "3811,Baseplate,1,Plastic",
            "x,No such,9,Plastic",
        ]
        .map(String::from);
        let text = rebrickable_summary(&cats, &parts);
        assert_eq!(text, "3039\tBricks, Sloped\n3811\tBaseplates\n");
        assert_eq!(parse_flat(&text)["3039"], ["Bricks, Sloped"]);
    }

    #[test]
    fn paths_split_on_slashes() {
        assert_eq!(parse_paths("3001\tBasic / Brick\n")["3001"], ["Basic", "Brick"]);
    }

    /// A made-up table in Studio's layout.
    const DEFS: &str = "\u{feff}BL CatalogName\tShape Name\tXP Main Category Name\tXP Sub Category Name\tBL Index\tsubIndex\tXP Index\tXP Sub Index\n\
        Brick \tBrick\tBasic\tBrick\t10\t-1\t500\t501\n\
        Brick, Modified \tBrick\tBasic\tModified\t10\t2\t500\t502\n\
        Odd\t\t\t\t11\t-1\t\t\n";
    const PARTS: &str = "Studio ItemNo\tLDraw ItemNo\tBLCatalogIndex\tBLCatalogSubIndex\tXPCatalogIndex\tXPCatalogSubIndex\n\
        1\t3001.dat\t10\t-1\t500\t501\n\
        2\t3005B.dat\t10\t2\t500\t502\n\
        3\t\t10\t2\t500\t502\n\
        4\t9999.dat\t11\t-1\t\t\n\
        5\t3001.dat\t11\t-1\t\t\n";

    #[test]
    fn studio_tables_give_both_trees() {
        let (bl, xp) = parse_studio(DEFS, PARTS).unwrap();
        assert_eq!(bl["3001"], ["Brick"], "the first row of a part wins");
        assert_eq!(bl["3005b"], ["Brick", "Modified"]);
        assert_eq!(bl["9999"], ["Odd"]);
        assert_eq!(xp["3005b"], ["Basic", "Modified"]);
        assert!(!xp.contains_key("9999"));
    }

    #[test]
    fn a_changed_studio_format_is_an_error() {
        assert!(parse_studio("Name\tOther\n", PARTS).is_err());
        assert!(parse_studio(DEFS, "Studio ItemNo\n1\n").is_err());
    }
}
