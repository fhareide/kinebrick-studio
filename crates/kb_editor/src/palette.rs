//! The part palette's index: its sortings, each a category tree over the same parts (the
//! Technic-first tree from rule filters in `data/palette.ron`, the raw LDraw categories, and trees
//! from outside data), and search.
//!
//! A rule matches a library part by its header category, the start of its description and words
//! in its description and keywords. Text is compared in the search's normal form (lowercase, sizes
//! joined: `Technic Beam 5 x 0.5` reads `technic beam 5x0.5`), padded with a space at each end, so
//! `" pin "` matches the word and `"pin"` any text containing it.

use kb_ldraw::{FileKind, IndexEntry, Library, PartName, Query, normalize};
use serde::Deserialize;
use std::collections::{BTreeMap, HashMap};
use std::path::Path;

/// `data/palette.ron`.
#[derive(Debug, Clone, Default, Deserialize)]
pub struct PaletteRules {
    /// Parts whose description contains any of these are left out of the tree (patterned and
    /// sticker variants); search still finds them.
    #[serde(default)]
    pub hide: Vec<String>,
    /// Parts no category takes go in a last [`OTHER`] category.
    #[serde(default)]
    pub other: bool,
    pub categories: Vec<CategoryRule>,
}

#[derive(Debug, Clone, Default, Deserialize)]
pub struct CategoryRule {
    pub name: String,
    /// Parts in this category itself (a category with children also holds theirs).
    #[serde(default)]
    pub rule: Option<Rule>,
    #[serde(default)]
    pub children: Vec<CategoryRule>,
}

/// Every non-empty field must match.
#[derive(Debug, Clone, Default, Deserialize)]
pub struct Rule {
    /// The header category is one of these.
    #[serde(default)]
    pub category: Vec<String>,
    /// The description starts with one of these.
    #[serde(default)]
    pub prefix: Vec<String>,
    /// The text contains every one of these.
    #[serde(default)]
    pub all: Vec<String>,
    /// The text contains at least one of these.
    #[serde(default)]
    pub any: Vec<String>,
    /// The text contains none of these.
    #[serde(default)]
    pub not: Vec<String>,
    /// These parts (file names) match whatever the fields above say.
    #[serde(default)]
    pub parts: Vec<String>,
}

impl PaletteRules {
    pub fn load(path: &Path) -> Result<Self, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        ron::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))
    }
}

/// A part's LDraw category: its header's, or the first word of its description.
fn category_of(e: &IndexEntry) -> String {
    let word = || e.description.split_whitespace().next();
    e.category.as_deref().or_else(word).unwrap_or_default().trim_end_matches(',').to_string()
}

/// What a rule looks at in one library part.
struct Text {
    category: String,
    desc: String,
    /// Description and keywords, padded.
    all: String,
}

impl Text {
    fn of(e: &IndexEntry) -> Self {
        let desc = normalize(&e.description);
        let mut all = format!(" {desc} ");
        for k in &e.keywords {
            all.push_str(&normalize(k));
            all.push(' ');
        }
        Self { category: category_of(e).trim_start_matches('_').to_lowercase(), desc, all }
    }
}

impl Rule {
    fn matches(&self, e: &IndexEntry, t: &Text) -> bool {
        if self.parts.iter().any(|p| PartName::new(p) == e.name) {
            return true;
        }
        let has = |w: &String| t.all.contains(&w.to_lowercase());
        let fields = !self.category.is_empty() || !self.prefix.is_empty() || !self.all.is_empty() || !self.any.is_empty();
        fields
            && (self.category.is_empty() || self.category.iter().any(|c| c.eq_ignore_ascii_case(&t.category)))
            && (self.prefix.is_empty() || self.prefix.iter().any(|p| t.desc.starts_with(&normalize(p))))
            && self.all.iter().all(has)
            && (self.any.is_empty() || self.any.iter().any(has))
            && !self.not.iter().any(has)
    }
}

/// A category of the tree with its parts (its own and its children's), in reading order.
#[derive(Debug, Clone, Default)]
pub struct Node {
    pub name: String,
    pub parts: Vec<PartName>,
    pub children: Vec<Node>,
}

/// One way of sorting the parts: a whole category tree.
#[derive(Debug, Clone, Default)]
pub struct Sorting {
    /// What the settings save.
    pub id: String,
    pub name: String,
    /// Whose data it is, shown with it (empty for our own trees).
    pub credit: String,
    pub nodes: Vec<Node>,
}

/// The palette's index for one library.
#[derive(Debug, Clone, Default)]
pub struct PaletteIndex {
    /// In [`ORDER`]. The Technic-first tree is first: it stands in for a saved id that is not here.
    pub sortings: Vec<Sorting>,
    /// Sortings that aren't here (yet), by name, and why.
    pub missing: Vec<(String, String)>,
}

/// The Sort by list's order.
const ORDER: [&str; 7] = [KINEBRICK, SHAPE, "studio", "bricklink", "rebrickable", "brickarchitect", LDRAW];

/// The sorting from the rules.
pub const KINEBRICK: &str = "kinebrick";
/// Every raw category (the header's, or the description's first word).
pub const LDRAW: &str = "ldraw";
/// Our own tree of what parts are (`data/palette-shape.ron`).
pub const SHAPE: &str = "shape";
/// Where a tree files the parts none of its categories take.
pub const OTHER: &str = "Other";

/// True for a part a user places: not a subpart, primitive, moved stub or alias.
pub fn is_placeable(e: &IndexEntry) -> bool {
    matches!(e.kind, FileKind::Part) && e.moved_to.is_none() && !e.description.starts_with('~') && !e.description.starts_with('=')
}

/// A sort key that reads numbers as numbers (`Beam 3` before `Beam 15`).
fn natural(s: &str) -> Vec<(u8, u64, String)> {
    let mut out = Vec::new();
    let mut num = String::new();
    let mut word = String::new();
    for c in s.chars().chain(std::iter::once(' ')) {
        if c.is_ascii_digit() {
            if !word.is_empty() {
                out.push((1, 0, std::mem::take(&mut word)));
            }
            num.push(c);
        } else {
            if !num.is_empty() {
                out.push((0, num.parse().unwrap_or(u64::MAX), String::new()));
                num.clear();
            }
            if !c.is_whitespace() {
                word.extend(c.to_lowercase());
            } else if !word.is_empty() {
                out.push((1, 0, std::mem::take(&mut word)));
            }
        }
    }
    out
}

/// The parts in reading order, without repeats.
fn sorted(mut v: Vec<&IndexEntry>) -> Vec<PartName> {
    v.sort_by_cached_key(|e| (natural(&e.description), e.name.clone()));
    v.dedup_by(|a, b| a.name == b.name);
    v.into_iter().map(|e| e.name.clone()).collect()
}

/// The parts a tree shows, with what a rule looks at: placeable, and not hidden.
fn shown_parts<'a>(lib: &'a Library, hide: &[String]) -> Vec<(&'a IndexEntry, Text)> {
    let hide: Vec<String> = hide.iter().map(|h| h.to_lowercase()).collect();
    lib.entries()
        .iter()
        .filter(|e| is_placeable(e))
        .map(|e| (e, Text::of(e)))
        .filter(|(_, t)| !hide.iter().any(|h| t.all.contains(h)))
        .collect()
}

/// True for a printed or stickered part: LDraw calls them "… Pattern", "… Sticker(s)" or
/// "… Print". Multi-colour assemblies coded like prints (`10509p02`, a horse with a bridle) are not.
pub fn is_decorated(e: &IndexEntry) -> bool {
    e.description
        .split(|c: char| !c.is_ascii_alphanumeric())
        .any(|w| ["pattern", "patterned", "sticker", "stickers", "print", "printed"].iter().any(|d| w.eq_ignore_ascii_case(d)))
}

/// A part number without its mould letter: `3648b` is `3648`.
pub fn base_number(stem: &str) -> &str {
    if stem.starts_with(|c: char| c.is_ascii_digit()) { stem.trim_end_matches(|c: char| c.is_ascii_alphabetic()) } else { stem }
}

/// A category being filled: its own parts and its children.
#[derive(Default)]
struct Branch<'a> {
    parts: Vec<&'a IndexEntry>,
    children: BTreeMap<String, Branch<'a>>,
}

impl<'a> Branch<'a> {
    /// The node, and every part under it (a parent also lists its children's parts).
    fn into_node(self, name: String) -> (Node, Vec<&'a IndexEntry>) {
        let mut all = self.parts;
        let mut children = Vec::new();
        for (n, b) in self.children {
            let (node, parts) = b.into_node(n);
            all.extend(parts);
            children.push(node);
        }
        (Node { name, parts: sorted(all.clone()), children }, all)
    }
}

/// A tree from outside data: `assigned` gives a part's category path, by lowercase part number. A
/// part is found by its number, then without its mould letter; parts `assigned` doesn't know go in
/// [`OTHER`], last, so every part the tree shows has a place. `hide` works as in the rules.
pub fn from_assignments(lib: &Library, hide: &[String], assigned: &HashMap<String, Vec<String>>) -> Vec<Node> {
    let mut top: BTreeMap<String, Branch> = BTreeMap::new();
    let mut other = Vec::new();
    for (e, _) in shown_parts(lib, hide) {
        let stem = e.name.stem().to_ascii_lowercase();
        let path = assigned.get(&stem).or_else(|| assigned.get(base_number(&stem))).filter(|p| !p.is_empty());
        let Some((first, rest)) = path.and_then(|p| p.split_first()) else {
            other.push(e);
            continue;
        };
        let mut at = top.entry(first.clone()).or_default();
        for name in rest {
            at = at.children.entry(name.clone()).or_default();
        }
        at.parts.push(e);
    }
    let mut nodes: Vec<Node> = top.into_iter().map(|(n, b)| b.into_node(n).0).collect();
    if !other.is_empty() {
        nodes.push(Node { name: OTHER.to_string(), parts: sorted(other), children: Vec::new() });
    }
    nodes
}

impl PaletteIndex {
    /// The index with its Kinebrick sorting from `rules`, and the raw LDraw categories.
    pub fn build(lib: &Library, rules: &PaletteRules) -> Self {
        let tree = Self::tree(lib, rules);
        let mut by_cat: BTreeMap<String, Vec<&IndexEntry>> = BTreeMap::new();
        for (e, _) in shown_parts(lib, &rules.hide) {
            by_cat.entry(category_of(e)).or_default().push(e);
        }
        let raw = by_cat.into_iter().map(|(name, v)| Node { name, parts: sorted(v), children: Vec::new() }).collect();
        let sorting = |id: &str, name: &str, nodes| Sorting { id: id.to_string(), name: name.to_string(), credit: String::new(), nodes };
        Self { sortings: vec![sorting(KINEBRICK, "Kinebrick", tree), sorting(LDRAW, "LDraw", raw)], missing: Vec::new() }
    }

    /// Adds a sorting in its place in the list.
    pub fn add(&mut self, sorting: Sorting) {
        self.missing.retain(|(n, _)| *n != sorting.name);
        self.sortings.push(sorting);
        self.sortings.sort_by_key(|s| ORDER.iter().position(|o| *o == s.id).unwrap_or(ORDER.len()));
    }

    /// Adds a sorting made from `rules`.
    pub fn add_rules(&mut self, lib: &Library, id: &str, name: &str, rules: &PaletteRules) {
        self.add(Sorting { id: id.to_string(), name: name.to_string(), credit: String::new(), nodes: Self::tree(lib, rules) });
    }

    /// The category tree of `rules`.
    fn tree(lib: &Library, rules: &PaletteRules) -> Vec<Node> {
        let parts = shown_parts(lib, &rules.hide);
        let shown: Vec<&(&IndexEntry, Text)> = parts.iter().collect();
        let by_name: std::collections::HashMap<&PartName, &IndexEntry> = shown.iter().map(|(e, _)| (&e.name, *e)).collect();
        fn node(c: &CategoryRule, shown: &[&(&IndexEntry, Text)], by_name: &HashMap<&PartName, &IndexEntry>) -> Node {
            let children: Vec<Node> = c.children.iter().map(|k| node(k, shown, by_name)).collect();
            let mut own: Vec<&IndexEntry> = match &c.rule {
                Some(r) => shown.iter().filter(|(e, t)| r.matches(e, t)).map(|(e, _)| *e).collect(),
                None => Vec::new(),
            };
            // A parent also lists its children's parts.
            let mut names: std::collections::HashSet<PartName> = own.iter().map(|e| e.name.clone()).collect();
            for k in &children {
                for n in &k.parts {
                    if names.insert(n.clone())
                        && let Some(e) = by_name.get(n)
                    {
                        own.push(e);
                    }
                }
            }
            Node { name: c.name.clone(), parts: sorted(own), children }
        }
        let mut tree: Vec<Node> = rules.categories.iter().map(|c| node(c, &shown, &by_name)).collect();
        if rules.other {
            let filed: std::collections::HashSet<&PartName> = tree.iter().flat_map(|n| &n.parts).collect();
            let rest: Vec<&IndexEntry> = shown.iter().map(|(e, _)| *e).filter(|e| !filed.contains(&e.name)).collect();
            if !rest.is_empty() {
                tree.push(Node { name: OTHER.to_string(), parts: sorted(rest), children: Vec::new() });
            }
        }
        tree
    }

    /// The sorting with this id, or the first for an id that is not here (a source gone).
    pub fn sorting(&self, id: &str) -> Option<&Sorting> {
        self.sortings.iter().find(|s| s.id == id).or(self.sortings.first())
    }

    /// The node at `path` (names from the top) of a sorting.
    pub fn node(&self, sorting: &str, path: &[String]) -> Option<&Node> {
        let (first, rest) = path.split_first()?;
        let mut nodes = &self.sorting(sorting)?.nodes;
        let mut found = nodes.iter().find(|n| &n.name == first)?;
        for name in rest {
            nodes = &found.children;
            found = nodes.iter().find(|n| &n.name == name)?;
        }
        Some(found)
    }
}

/// Search results for the palette: placeable parts, best first.
pub fn search(lib: &Library, text: &str, limit: usize) -> Vec<PartName> {
    let q = Query { limit, ..Query::new(text) };
    lib.search(&q).into_iter().filter(|e| is_placeable(e)).map(|e| e.name.clone()).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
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

    fn rules() -> PaletteRules {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/palette.ron");
        PaletteRules::load(&path).unwrap()
    }

    const PARTS: &[(&str, &str)] = &[
        ("32524.dat", "Technic Beam  7"),
        ("32278.dat", "Technic Beam 15"),
        ("32316.dat", "Technic Beam  5"),
        ("32523.dat", "Technic Beam  3"),
        ("32523p02.dat", "Technic Beam  3 with Grille Pattern"),
        ("32449.dat", "Technic Beam  4 x  0.5 Liftarm"),
        ("32526.dat", "Technic Beam  3 x  5 Bent 90"),
        ("2780.dat", "Technic Pin with Friction and Slots"),
        ("3673.dat", "Technic Pin"),
        ("6558.dat", "Technic Pin Long with Friction and Slot"),
        ("11214.dat", "Technic Axle Pin Long with Friction with  2L Pin"),
        ("3705.dat", "Technic Axle  4"),
        ("3706.dat", "Technic Axle  6"),
        ("32199.dat", "Technic Axle Flexible 11"),
        ("26287.dat", "Technic Axle Joiner  3L"),
        ("3648b.dat", "Technic Gear 24 Tooth with Single Axle Hole"),
        ("32270.dat", "Technic Gear 12 Tooth Bevel"),
        ("4716.dat", "Technic Worm Gear"),
        ("3743.dat", "Technic Gear Rack  1 x  4"),
        ("3001.dat", "Brick  2 x  4"),
        ("43702.dat", "Minifig Basketball"),
        ("3002.dat", "~Moved to 3001"),
    ];

    #[test]
    fn printed_and_stickered_parts_are_decorated() {
        let (_d, l) = lib(&[
            ("32523p02.dat", "Technic Beam  3 with Grille Pattern"),
            ("3069bd01.dat", "Tile  1 x  2 with Police Sticker"),
            ("13252ds0.dat", "Windscreen  6 x 13 x  2 with SW X-wing Starfighter Cockpit Stickers"),
            ("973pr1234.dat", "Minifig Torso with Printed Shirt"),
            ("32523.dat", "Technic Beam  3"),
            ("10509p02.dat", "Animal Horse Poseable with Dark Brown Bridle"),
            ("89953p01.dat", "Technic Shock Absorber  6.5L Soft with Tight Coil Spring (Complete)"),
        ]);
        let decorated = |n: &str| is_decorated(l.entry(&PartName::new(n)).unwrap());
        for n in ["32523p02.dat", "3069bd01.dat", "13252ds0.dat", "973pr1234.dat"] {
            assert!(decorated(n), "{n}");
        }
        // Plain parts and multi-colour assemblies coded like prints are not.
        for n in ["32523.dat", "10509p02.dat", "89953p01.dat"] {
            assert!(!decorated(n), "{n}");
        }
    }

    #[test]
    fn technic_parts_land_in_their_categories() {
        let (_d, l) = lib(PARTS);
        let ix = PaletteIndex::build(&l, &rules());
        let names = |path: &[&str]| -> Vec<String> {
            let p: Vec<String> = path.iter().map(|s| s.to_string()).collect();
            ix.node(KINEBRICK, &p).unwrap_or_else(|| panic!("no {path:?}")).parts.iter().map(|n| n.stem().to_string()).collect()
        };
        // Every Technic beam is in Beams, straight ones in reading order; patterns are hidden.
        assert_eq!(names(&["Beams", "Straight"]), ["32523", "32316", "32524", "32278"]);
        let beams = names(&["Beams"]);
        for b in ["32524", "32278", "32316", "32523", "32449", "32526"] {
            assert!(beams.contains(&b.to_string()), "{b} in Beams: {beams:?}");
        }
        assert!(!beams.contains(&"32523p02".to_string()));
        assert_eq!(names(&["Beams", "Thin"]), ["32449"]);
        // Pins aren't axles; axle pins are pins.
        let axles = names(&["Axles"]);
        assert!(axles.contains(&"3705".to_string()) && axles.contains(&"32199".to_string()));
        for p in ["2780", "3673", "11214", "26287"] {
            assert!(!axles.contains(&p.to_string()), "{p} is not an axle: {axles:?}");
        }
        let pins = names(&["Pins"]);
        assert!(pins.contains(&"2780".to_string()) && pins.contains(&"11214".to_string()) && !pins.contains(&"3705".to_string()));
        assert!(names(&["Connectors"]).contains(&"26287".to_string()));
        assert_eq!(names(&["Gears", "Bevel"]), ["32270"]);
        assert!(names(&["Gears", "Spur"]).contains(&"3648b".to_string()));
        assert!(!names(&["Gears", "Spur"]).contains(&"3743".to_string()));
        assert_eq!(names(&["Gears", "Worm"]), ["4716"]);
        assert_eq!(names(&["Gears", "Racks"]), ["3743"]);
        assert_eq!(names(&["GBC", "Balls"]), ["43702"]);
        // The LDraw sorting has every placeable part by its category.
        let all =
            |c: &str| -> Vec<String> { ix.node(LDRAW, &[c.to_string()]).unwrap().parts.iter().map(|n| n.stem().to_string()).collect() };
        assert_eq!(all("Brick"), ["3001"]);
        assert!(all("Technic").len() > 10);
    }

    fn shape() -> PaletteRules {
        PaletteRules::load(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/palette-shape.ron")).unwrap()
    }

    #[test]
    fn by_shape_files_parts_by_their_ldraw_category() {
        let mut parts = PARTS.to_vec();
        parts.extend([("3020.dat", "Plate  2 x  4"), ("3039.dat", "Slope Brick 45  2 x  2"), ("9999.dat", "Mystery Thing")]);
        let (_d, l) = lib(&parts);
        let mut ix = PaletteIndex::build(&l, &rules());
        ix.add_rules(&l, "shape", "By shape", &shape());
        let stems = |path: &[&str]| -> Vec<String> {
            let p: Vec<String> = path.iter().map(|s| s.to_string()).collect();
            ix.node("shape", &p).unwrap_or_else(|| panic!("no {path:?}")).parts.iter().map(|n| n.stem().to_string()).collect()
        };
        assert_eq!(stems(&["Bricks"]), ["3001"]);
        assert_eq!(stems(&["Plates and tiles", "Plates"]), ["3020"]);
        assert_eq!(stems(&["Slopes and wedges", "Slopes"]), ["3039"]);
        assert!(stems(&["Technic", "Beams"]).contains(&"32524".to_string()));
        assert_eq!(stems(&["Technic", "Gears"]).len(), 4);
        // No category takes it: it is last, in Other, not gone.
        assert_eq!(ix.sorting("shape").unwrap().nodes.last().unwrap().name, OTHER);
        assert_eq!(stems(&[OTHER]), ["9999"]);
    }

    /// `KB_LDRAW=<library> cargo test -p kb_editor --release -- --ignored --nocapture shape_on`
    #[test]
    #[ignore = "needs an LDraw library"]
    fn shape_on_the_real_library() {
        let dir = std::env::var("KB_LDRAW").unwrap();
        let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Dir(dir.into()), kind: RootKind::Official }] };
        let l = Library::open(cfg, None).unwrap();
        let rules = shape();
        let nodes = PaletteIndex::tree(&l, &rules);
        let total: usize = nodes.iter().map(|n| n.parts.len()).sum();
        for n in &nodes {
            println!("{:30} {:6}", n.name, n.parts.len());
        }
        println!("{total} parts");
        if let Some(o) = nodes.iter().find(|n| n.name == OTHER) {
            let mut left: BTreeMap<String, usize> = BTreeMap::new();
            for name in &o.parts {
                if let Some(e) = l.entries().iter().find(|e| e.name == *name) {
                    *left.entry(category_of(e)).or_default() += 1;
                }
            }
            println!("in Other: {left:?}");
        }
    }

    #[test]
    fn an_unknown_sorting_stands_for_the_first() {
        let (_d, l) = lib(PARTS);
        let ix = PaletteIndex::build(&l, &rules());
        assert_eq!(ix.sorting("gone").unwrap().id, KINEBRICK);
        assert_eq!(ix.sorting(LDRAW).unwrap().name, "LDraw");
        // A sorting that arrives takes its place in the list and leaves the missing ones.
        let mut ix = ix;
        ix.missing.push(("Studio".to_string(), "Loading".to_string()));
        ix.add(Sorting { id: "studio".to_string(), name: "Studio".to_string(), ..Default::default() });
        let ids: Vec<&str> = ix.sortings.iter().map(|s| s.id.as_str()).collect();
        assert_eq!(ids, [KINEBRICK, "studio", LDRAW]);
        assert!(ix.missing.is_empty());
        assert!(ix.node("gone", &["Beams".to_string()]).is_some());
    }

    #[test]
    fn a_tree_from_assignments_has_a_place_for_every_part() {
        let (_d, l) = lib(PARTS);
        let path = |p: &[&str]| p.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        let assigned: HashMap<String, Vec<String>> = [
            ("32524".to_string(), path(&["Beams", "Long"])),
            ("32316".to_string(), path(&["Beams", "Long"])),
            ("32523".to_string(), path(&["Beams"])),
            // By the number without its mould letter: 3648b.
            ("3648".to_string(), path(&["Gears"])),
        ]
        .into();
        let nodes = from_assignments(&l, &rules().hide, &assigned);
        let names: Vec<&str> = nodes.iter().map(|n| n.name.as_str()).collect();
        assert_eq!(names, ["Beams", "Gears", OTHER]);
        let stems = |n: &Node| n.parts.iter().map(|p| p.stem().to_string()).collect::<Vec<_>>();
        // A parent lists its children's parts, in reading order; hidden patterns stay out.
        assert_eq!(stems(&nodes[0]), ["32523", "32316", "32524"]);
        assert_eq!(stems(&nodes[0].children[0]), ["32316", "32524"]);
        assert_eq!(stems(&nodes[1]), ["3648b"]);
        let other = stems(&nodes[2]);
        assert!(other.contains(&"3001".to_string()) && other.contains(&"32278".to_string()));
        assert!(!other.contains(&"32523p02".to_string()) && !other.contains(&"3002".to_string()));
    }

    #[test]
    fn mould_letters_come_off_part_numbers_only() {
        assert_eq!(base_number("3648b"), "3648");
        assert_eq!(base_number("3001"), "3001");
        assert_eq!(base_number("u9218"), "u9218");
    }

    #[test]
    fn search_finds_placeable_parts_only() {
        let (_d, l) = lib(PARTS);
        let hits = search(&l, "beam 7", 20);
        assert_eq!(hits.first().map(|n| n.stem().to_string()).as_deref(), Some("32524"));
        assert!(search(&l, "3001", 20).iter().all(|n| n.stem() == "3001"));
        assert!(search(&l, "3002", 20).is_empty(), "a moved stub is not offered");
    }

    #[test]
    fn numbers_sort_as_numbers() {
        assert!(natural("Technic Beam  3") < natural("Technic Beam 15"));
        assert!(natural("Technic Axle  2") < natural("Technic Axle 10"));
    }
}
