//! Reading a model file from disk: plain LDraw (`.ldr`, `.mpd`, `.dat`, `.l3b`) as is, and Studio
//! `.io` archives, which are zip files encrypted with Studio's public password and hold the model as
//! LDraw text in `model.ldr` (older saves keep earlier versions beside it as `model2.ldr` and
//! similar; `model.ldr` is the current one). Parts whose origin Studio puts elsewhere than LDraw
//! are moved to where LDraw has them ([`STUDIO_ORIGINS`]).
//!
//! An archive can carry the parts its model was built with in `CustomParts/`: parts at the top,
//! subparts in `s/` (some saves `s/s/`), primitives in `p/`, each file one `0 FILE … 0 NOFILE`
//! block. `connectivity/` and `collider/` beside them are Studio's own binary data, not read. The
//! files a model needs are appended to its text as MPD files, so they belong to that document
//! alone: the shared [`crate::Library`] and its palette never see them, they resolve ahead of the
//! library ([`crate::Library::resolve`]), and a save keeps them as part of the model.
//!
//! Which files: a part the model places that the library lacks, with what it references. When the
//! library has a part of that name the two are compared ([`Shape`]), because a name says little: a
//! part bundled before it became official can have another origin (`78442`, 50 LDU aside) or be
//! another shape. The same shape uses the library's, with its part data, and placed by another
//! origin its lines move as for [`STUDIO_ORIGINS`]; another shape stays the model's own, and the
//! library's stays what every other model sees. Inside a bundled file only primitives come from
//! the library, where they do: a bundled part's own subparts change between library releases.
//! Nothing here touches the file system: entry names only become names of files in the text.

use crate::ast::{Document, LdFile, Line, Meta};
use crate::library::{FileKind, classify};
use crate::name::PartName;
use crate::parse::parse_document;
use glam::{DAffine3, DVec3};
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::io::Read;
use std::path::Path;
use std::sync::Arc;

/// Studio's archive password, the same for every `.io` file (widely documented).
const STUDIO_PASSWORD: &[u8] = b"soho0909";
/// The model inside a Studio archive.
const STUDIO_MODEL: &str = "model.ldr";
/// Where a Studio archive keeps bundled parts (lower case).
const CUSTOM_PARTS: &str = "customparts/";
/// Limits on what a stranger's archive can make the app read: bytes of one file and of all of
/// them, a texture included (a label's PNG sits in the file as text).
const MAX_FILE_BYTES: u64 = 64 << 20;
const MAX_TOTAL_BYTES: u64 = 256 << 20;
const MAX_FILES: usize = 20_000;
/// How many lines the bundled files may draw once their references are followed: nested
/// references multiply, so a few small files could otherwise stop the app baking them.
const MAX_DRAWN_LINES: u64 = 40_000_000;
/// How deep bundled files may reference each other (baking goes no deeper either).
const MAX_DEPTH: u32 = 32;
const BOM: &[u8] = b"\xef\xbb\xbf";
/// The `!KINEBRICK` word on a bundled file. Helpers generate embedded parts too; only bundled ones
/// stand in for real parts, with connectors to work out.
const BUNDLED_MARK: &str = "BUNDLED";

/// How many lines a part may have for comparing it with the library's.
const MAX_COMPARED_LINES: u32 = 4_000_000;
/// How far two parts' sizes may differ and still be one part (LDU): a bundled copy is often older.
const SAME_SIZE: f64 = 0.6;
/// How far their centres of area may differ then: what tells a part from itself turned around.
const SAME_CENTRE: f64 = 1.5;

/// A library lookup: the parsed file, `None` for a name the library lacks.
pub type LibraryFiles<'a> = &'a dyn Fn(&PartName) -> Option<Arc<Document>>;

/// True for a file that came bundled with a Studio model, also after a save as `.mpd`.
pub fn is_bundled(file: &LdFile) -> bool {
    file.lines.iter().any(|e| matches!(&e.line, Line::Meta(Meta::Kinebrick(t)) if t.trim().eq_ignore_ascii_case(BUNDLED_MARK)))
}

/// A model's text and what its archive bundled.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ModelText {
    pub bytes: Vec<u8>,
    pub bundled: Bundled,
    /// What became of its `!GBCW` lines.
    pub legacy: crate::Legacy,
}

/// What became of the parts bundled in a Studio archive (all empty for other files).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Bundled {
    /// Files added to the model's text.
    pub loaded: Vec<PartName>,
    /// Parts the model uses that were bundled but are in the library too: the library's are used.
    pub from_library: Vec<PartName>,
    /// Bundled parts that differ from the library's part of that name: this model keeps its own.
    pub differ: Vec<PartName>,
    /// Bundled files refused: their archive entry or part name, and why.
    pub left_out: Vec<(String, &'static str)>,
}

/// Parts Studio places by another origin than LDraw's: the offset (part coordinates) that takes
/// Studio's placement to LDraw's. Measured on the author's `.io` files against the axles through
/// the parts: the sliding worm sits 12.5 LDU below its axle in all 18 placements (the 2L worm
/// 4716 sits on its axle in all 15).
const STUDIO_ORIGINS: &[(&str, [f64; 3])] = &[("32905.dat", [0.0, -12.5, 0.0])];

/// True for a Studio archive (by extension).
pub fn is_studio(path: &Path) -> bool {
    path.extension().is_some_and(|e| e.eq_ignore_ascii_case("io"))
}

/// The model's LDraw text, with the parts its archive bundled that it needs from them (`library`
/// gives what the library has), its `!GBCW` lines made `!KINEBRICK` lines. Local subfiles of an
/// `.io` model resolve next to the archive.
pub fn read_model(path: &Path, library: LibraryFiles) -> Result<ModelText, String> {
    let (bytes, bundled) = if is_studio(path) {
        read_studio(path, library)?
    } else {
        (std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?, Bundled::default())
    };
    let (bytes, legacy) = crate::legacy::upgrade(bytes);
    Ok(ModelText { bytes, bundled, legacy })
}

/// A Studio archive's model text and what it bundled.
fn read_studio(path: &Path, library: LibraryFiles) -> Result<(Vec<u8>, Bundled), String> {
    let file = std::fs::File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut zip =
        zip::ZipArchive::new(std::io::BufReader::new(file)).map_err(|e| format!("{}: not a Studio archive ({e})", path.display()))?;
    let encrypted = zip.by_name(STUDIO_MODEL).map(|f| f.encrypted()).unwrap_or(true);
    let mut entry = if encrypted { zip.by_name_decrypt(STUDIO_MODEL, STUDIO_PASSWORD) } else { zip.by_name(STUDIO_MODEL) }
        .map_err(|e| format!("{}: no readable {STUDIO_MODEL} inside ({e})", path.display()))?;
    let mut out = Vec::new();
    entry.read_to_end(&mut out).map_err(|e| format!("{}: {STUDIO_MODEL}: {e}", path.display()))?;
    drop(entry);
    let model = studio_origins(out);
    let mut bundled = Bundled::default();
    let files = bundled_files(&mut zip, &mut bundled);
    Ok((with_bundled(model, &files, library, &mut bundled), bundled))
}

/// A bundled file: what kind the archive files it as, and its text, parsed.
type BundledFile = (FileKind, Arc<Document>);

/// The reference name and kind of an archive entry, for a `.dat` under `CustomParts/` with a
/// plain path; `None` for anything else (Studio's other data, a path that climbs out).
fn bundled_name(entry: &str) -> Option<(PartName, FileKind)> {
    let entry = entry.replace('\\', "/").to_lowercase();
    let rest = entry.strip_prefix(CUSTOM_PARTS)?;
    let plain = |w: &str| !matches!(w, "" | "." | "..") && !w.contains(|c: char| c == ':' || c.is_control());
    if !rest.split('/').all(plain) {
        return None;
    }
    // As a library has them: `p/` is `p/` already, parts and subparts are under `parts/`.
    let rel = match rest.strip_prefix("s/") {
        Some(sub) => format!("parts/s/{}", sub.strip_prefix("s/").unwrap_or(sub)),
        None if rest.starts_with("p/") => rest.to_string(),
        None => format!("parts/{rest}"),
    };
    classify(&rel).filter(|(_, kind)| *kind != FileKind::Model && rel.ends_with(".dat"))
}

/// Reads the bundled parts of an archive, within the limits above.
fn bundled_files<R: Read + std::io::Seek>(zip: &mut zip::ZipArchive<R>, report: &mut Bundled) -> HashMap<PartName, BundledFile> {
    let mut files = HashMap::new();
    let mut total = 0;
    for i in 0..zip.len() {
        let Some((entry, encrypted)) = zip.by_index_raw(i).ok().and_then(|f| Some((f.name().ok()?.to_string(), f.encrypted()))) else {
            continue;
        };
        let lower = entry.replace('\\', "/").to_lowercase();
        if !lower.starts_with(CUSTOM_PARTS) || lower.ends_with('/') || !lower.ends_with(".dat") {
            continue;
        }
        let Some((name, kind)) = bundled_name(&entry) else {
            report.left_out.push((entry, "a path that isn't a part's"));
            continue;
        };
        if files.contains_key(&name) {
            continue; // `s/x.dat` and `s/s/x.dat`
        }
        if files.len() >= MAX_FILES {
            report.left_out.push((entry, "too many bundled files"));
            continue;
        }
        let read = if encrypted { zip.by_index_decrypt(i, STUDIO_PASSWORD) } else { zip.by_index(i) };
        let mut bytes = Vec::new();
        let Ok(n) = read.and_then(|f| f.take(MAX_FILE_BYTES + 1).read_to_end(&mut bytes).map_err(Into::into)) else {
            report.left_out.push((entry, "unreadable"));
            continue;
        };
        total += n as u64;
        if n as u64 > MAX_FILE_BYTES || total > MAX_TOTAL_BYTES {
            report.left_out.push((entry, "too large"));
            continue;
        }
        files.insert(name, (kind, Arc::new(parse_document(&bytes).0)));
    }
    files
}

/// Every line of a document, in file order.
fn all_lines(doc: &Document) -> impl Iterator<Item = &crate::ast::LineEntry> {
    doc.preamble.iter().chain(doc.files.iter().flat_map(|f| &f.lines))
}

fn references(doc: &Document) -> impl Iterator<Item = &PartName> {
    all_lines(doc).filter_map(|e| match &e.line {
        Line::Ref { file, .. } => Some(file),
        _ => None,
    })
}

/// What a part draws: its extent and its centre of area, in its own frame.
#[derive(Debug, Clone, Copy)]
struct Shape {
    lo: DVec3,
    hi: DVec3,
    area: f64,
    moment: DVec3,
    lines: u32,
}

impl Shape {
    /// `root` and what it references, resolved by `find`. `None` if it draws no face, or too much
    /// to compare.
    fn of(root: &Document, find: LibraryFiles) -> Option<Self> {
        let mut s = Self { lo: DVec3::INFINITY, hi: DVec3::NEG_INFINITY, area: 0.0, moment: DVec3::ZERO, lines: 0 };
        s.walk(root, DAffine3::IDENTITY, find, 0);
        (s.area > 0.0 && s.lines <= MAX_COMPARED_LINES).then_some(s)
    }

    fn walk(&mut self, doc: &Document, x: DAffine3, find: LibraryFiles, depth: u32) {
        for e in all_lines(doc) {
            self.lines += 1;
            if self.lines > MAX_COMPARED_LINES {
                return;
            }
            match &e.line {
                Line::Tri { v, .. } => self.face(x, v[0], v[1], v[2]),
                Line::Quad { v, .. } => {
                    self.face(x, v[0], v[1], v[2]);
                    self.face(x, v[0], v[2], v[3]);
                }
                Line::Ref { xform, file, .. } if depth < MAX_DEPTH => {
                    if let Some(sub) = find(file) {
                        self.walk(&sub, x * *xform, find, depth + 1);
                    }
                }
                _ => {}
            }
        }
    }

    fn face(&mut self, x: DAffine3, a: DVec3, b: DVec3, c: DVec3) {
        let [a, b, c] = [a, b, c].map(|p| x.transform_point3(p));
        let area = (b - a).cross(c - a).length() / 2.0;
        self.area += area;
        self.moment += area * (a + b + c) / 3.0;
        self.lo = self.lo.min(a).min(b).min(c);
        self.hi = self.hi.max(a).max(b).max(c);
    }

    /// How far `other`'s origin is from this one's if it is the same part, seen from this one.
    fn offset_to(&self, other: &Self) -> Option<DVec3> {
        let off = other.lo - self.lo;
        let sized = ((other.hi - other.lo) - (self.hi - self.lo)).abs().max_element() < SAME_SIZE;
        let centred = (other.moment / other.area - self.moment / self.area - off).length() < SAME_CENTRE;
        (sized && centred).then_some(off)
    }
}

/// How the library's part of a bundled part's name compares: the offset from the library's origin
/// to the bundled part's when it is the same part, `None` when they differ.
fn library_offset(name: &PartName, file: &BundledFile, files: &HashMap<PartName, BundledFile>, library: LibraryFiles) -> Option<DVec3> {
    if STUDIO_ORIGINS.iter().any(|(n, _)| name.as_str().eq_ignore_ascii_case(n)) {
        return Some(DVec3::ZERO); // moved already
    }
    let own = |n: &PartName| files.get(n).map(|f| f.1.clone()).or_else(|| library(n));
    let Some(bundled) = Shape::of(&file.1, &own) else { return Some(DVec3::ZERO) }; // nothing of its own to show
    let theirs = Shape::of(&*library(name)?, library)?;
    theirs.offset_to(&bundled)
}

/// What the model needs from the bundle: the files to add, and how far to move the lines of parts
/// whose library part sits on another origin. Files missing from the bundle stay plain references,
/// so the library gives them or they show as missing.
fn needed<'a>(
    model: &Document,
    files: &'a HashMap<PartName, BundledFile>,
    library: LibraryFiles,
    report: &mut Bundled,
) -> (BTreeMap<PartName, &'a BundledFile>, Vec<(PartName, DVec3)>) {
    let mut take = BTreeMap::new();
    let mut moves = BTreeMap::new();
    let (mut from_library, mut differ) = (BTreeSet::new(), BTreeSet::new());
    // The model's parts first: what it places decides, then what those files use.
    let mut todo: Vec<&PartName> = Vec::new();
    for name in references(model).collect::<BTreeSet<_>>() {
        // The model's own file of that name is the one it means.
        let Some(file) = files.get(name).filter(|_| model.embedded(name).is_none()) else { continue };
        if library(name).is_some() {
            if file.0 != FileKind::Part {
                continue;
            }
            match library_offset(name, file, files, library) {
                Some(off) => {
                    from_library.insert(name.clone());
                    if off.length() > 0.05 {
                        moves.insert(name.clone(), off);
                    }
                    continue;
                }
                None => {
                    differ.insert(name.clone());
                }
            }
        }
        take.insert(name.clone(), file);
        todo.extend(references(&file.1));
    }
    while let Some(name) = todo.pop() {
        let Some(file) = files.get(name).filter(|_| model.embedded(name).is_none()) else { continue };
        if file.0.is_primitive() && library(name).is_some() {
            continue;
        }
        if take.insert(name.clone(), file).is_none() {
            todo.extend(references(&file.1));
        }
    }
    report.from_library.extend(from_library);
    report.differ.extend(differ);
    (take, moves.into_iter().collect())
}

/// How many lines `name` draws with its references followed. `None` for a file that references
/// itself, nests too deep or draws too much, and for any file that uses one.
fn drawn_lines(
    name: &PartName,
    take: &BTreeMap<PartName, &BundledFile>,
    seen: &mut HashMap<PartName, Option<u64>>,
    depth: u32,
) -> Option<u64> {
    if let Some(known) = seen.get(name) {
        return *known; // `None` while it is being worked out: it references itself
    }
    seen.insert(name.clone(), None);
    if depth > MAX_DEPTH {
        return None;
    }
    let (_, doc) = take.get(name)?;
    let mut sum = all_lines(doc).count() as u64;
    for r in references(doc) {
        if take.contains_key(r) {
            sum = sum.saturating_add(drawn_lines(r, take, seen, depth + 1)?);
        }
    }
    let lines = (sum <= MAX_DRAWN_LINES).then_some(sum);
    seen.insert(name.clone(), lines);
    lines
}

/// `model` with the bundled files it needs appended as MPD files; as it is when it needs none.
fn with_bundled(model: Vec<u8>, files: &HashMap<PartName, BundledFile>, library: LibraryFiles, report: &mut Bundled) -> Vec<u8> {
    let (doc, _) = parse_document(&model);
    let (mut take, moves) = needed(&doc, files, library, report);
    let model = if moves.is_empty() { model } else { move_parts(model, &moves) };
    let mut seen = HashMap::new();
    let names: Vec<PartName> = take.keys().cloned().collect();
    let drawable: Vec<bool> = names.iter().map(|n| drawn_lines(n, &take, &mut seen, 0).is_some()).collect();
    for (name, ok) in names.iter().zip(drawable) {
        if !ok {
            take.remove(name);
            report.left_out.push((name.to_string(), "references itself or draws too much"));
        }
    }
    if take.is_empty() {
        return model;
    }
    let text = model.strip_prefix(BOM).unwrap_or(&model);
    let mut out = Vec::with_capacity(text.len());
    if !doc.is_mpd {
        out.extend_from_slice(format!("0 FILE {STUDIO_MODEL}\r\n").as_bytes());
    }
    out.extend_from_slice(text);
    if !text.ends_with(b"\n") {
        out.extend_from_slice(b"\r\n");
    }
    if !doc.is_mpd {
        out.extend_from_slice(b"0 NOFILE\r\n");
    }
    for (name, (kind, file)) in &take {
        append_file(&mut out, name, *kind, file);
        report.loaded.push(name.clone());
    }
    out
}

/// Appends a bundled file as one MPD file under the name its archive entry gives. Its own `0 FILE`
/// lines are dropped, so it can't add other files, and so are `!KINEBRICK` lines, so it can't add
/// joints or helpers to the model. It is marked a part, since one made of references alone would
/// otherwise count as a submodel, and a bundled one ([`is_bundled`]).
fn append_file(out: &mut Vec<u8>, name: &PartName, kind: FileKind, doc: &Document) {
    let org = match kind {
        FileKind::Part | FileKind::Model => "Unofficial_Part",
        FileKind::Subpart => "Unofficial_Subpart",
        _ => "Unofficial_Primitive",
    };
    let mut lines = all_lines(doc)
        .filter(|e| !matches!(e.line, Line::Meta(Meta::File(_) | Meta::NoFile | Meta::LdrawOrg(_) | Meta::Kinebrick(_)) | Line::Empty))
        .peekable();
    let title = lines.next_if(|e| matches!(e.line, Line::Comment(_)));
    out.extend_from_slice(format!("0 FILE {name}\r\n").as_bytes());
    let write = |e: &crate::ast::LineEntry, out: &mut Vec<u8>| {
        if let Some((start, end)) = e.span {
            let line = &doc.source[start as usize..end as usize];
            out.extend_from_slice(line.strip_prefix(BOM).unwrap_or(line));
            out.extend_from_slice(b"\r\n");
        }
    };
    if let Some(t) = title {
        write(t, out);
    }
    out.extend_from_slice(format!("0 !LDRAW_ORG {org}\r\n0 !KINEBRICK {BUNDLED_MARK}\r\n").as_bytes());
    for e in lines {
        write(e, out);
    }
    out.extend_from_slice(b"0 NOFILE\r\n");
}

/// Moves the parts in [`STUDIO_ORIGINS`] from Studio's origin to LDraw's.
fn studio_origins(text: Vec<u8>) -> Vec<u8> {
    let table: Vec<_> = STUDIO_ORIGINS.iter().map(|(name, off)| (PartName::new(name), DVec3::from_array(*off))).collect();
    move_parts(text, &table)
}

/// Moves the type-1 lines of these parts by their offsets, in part coordinates (other lines stay
/// byte for byte).
fn move_parts(text: Vec<u8>, table: &[(PartName, DVec3)]) -> Vec<u8> {
    let mut out = Vec::with_capacity(text.len());
    for line in text.split_inclusive(|&b| b == b'\n') {
        match moved(line, table) {
            Some(m) => out.extend_from_slice(&m),
            None => out.extend_from_slice(line),
        }
    }
    out
}

/// A type-1 line of a part in `table`, moved; `None` for any other line.
fn moved(line: &[u8], table: &[(PartName, DVec3)]) -> Option<Vec<u8>> {
    let text = std::str::from_utf8(line).ok()?;
    let body = text.trim_end_matches(['\r', '\n']);
    let t: Vec<&str> = body.split_whitespace().collect();
    if t.len() != 15 || t[0] != "1" {
        return None;
    }
    let name = PartName::new(t[14]);
    let (_, off) = table.iter().find(|(n, _)| *n == name)?;
    let v: Vec<f64> = t[2..14].iter().map(|x| x.parse().ok()).collect::<Option<_>>()?;
    // x y z, then the matrix by rows: world = M · local + position.
    let pos: Vec<String> =
        (0..3).map(|i| format!("{:.6}", v[i] + v[3 + 3 * i] * off[0] + v[4 + 3 * i] * off[1] + v[5 + 3 * i] * off[2])).collect();
    let mut out = format!("1 {} {} {}", t[1], pos.join(" "), t[5..].join(" "));
    out.push_str(&text[body.len()..]);
    Some(out.into_bytes())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    #[test]
    fn plain_files_are_read_as_they_are() {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("a.ldr");
        std::fs::write(&p, b"0 A\r\n").unwrap();
        assert_eq!(read_model(&p, &|_| None).unwrap().bytes, b"0 A\r\n");
    }

    /// A Studio archive with these entries (plain: see below), read with `known` as the library
    /// (name, text).
    fn read_with(entries: &[(&str, &str)], known: &[(&str, &str)]) -> ModelText {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("m.io");
        let mut z = zip::ZipWriter::new(std::fs::File::create(&p).unwrap());
        for (name, text) in entries {
            z.start_file(*name, zip::write::SimpleFileOptions::default()).unwrap();
            z.write_all(text.as_bytes()).unwrap();
        }
        z.finish().unwrap();
        let lib: HashMap<PartName, Arc<Document>> =
            known.iter().map(|(n, t)| (PartName::new(n), Arc::new(parse_document(t.as_bytes()).0))).collect();
        read_model(&p, &|n| lib.get(n).cloned()).unwrap()
    }

    /// The same with these names in the library, drawing nothing.
    fn read(entries: &[(&str, &str)], known: &[&str]) -> ModelText {
        let known: Vec<(&str, &str)> = known.iter().map(|n| (*n, "0 Library part\r\n")).collect();
        read_with(entries, &known)
    }

    fn file_names(text: &ModelText) -> Vec<String> {
        let (doc, _) = parse_document(&text.bytes);
        doc.files.iter().map(|f| f.name.as_ref().map_or_else(String::new, |n| n.to_string())).collect()
    }

    const MODEL: &str = "0 Model\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 Custom.dat\r\n";
    const CUSTOM: &str = "0 FILE custom.dat\r\n0 Custom\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 s\\custs01.dat\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 stud.dat\r\n0 NOFILE\r\n";

    #[test]
    fn a_model_gets_the_bundled_files_it_needs() {
        let t = read(
            &[
                ("model.ldr", MODEL),
                ("CustomParts\\custom.dat", CUSTOM),
                ("CustomParts\\s\\s\\custs01.dat", "\u{feff}0 FILE s/custs01.dat\r\n0 Sub\r\n3 16 0 0 0 1 0 0 0 1 0\r\n0 NOFILE\r\n"),
                ("CustomParts/p/stud.dat", "0 FILE stud.dat\r\n0 Stud\r\n0 NOFILE\r\n"),
                ("CustomParts\\unused.dat", "0 FILE unused.dat\r\n0 Unused\r\n0 NOFILE\r\n"),
                ("CustomParts\\connectivity\\custom.conn", "binary"),
            ],
            &[],
        );
        assert_eq!(file_names(&t), ["model.ldr", "custom.dat", "s/custs01.dat", "stud.dat"]);
        assert_eq!(t.bundled.loaded, ["custom.dat".into(), "s/custs01.dat".into(), "stud.dat".into()] as [PartName; 3]);
        let (doc, _) = parse_document(&t.bytes);
        assert_eq!(doc.main().unwrap().header.description, "Model", "the model comes first, its title intact");
        let part = doc.embedded(&"custom.dat".into()).unwrap();
        assert_eq!(part.header.description, "Custom");
        assert_eq!(part.header.org_type(), Some("Part"), "parts made of references alone stay parts");
        assert!(is_bundled(part));
        assert_eq!(doc.embedded(&"s/custs01.dat".into()).unwrap().header.org_type(), Some("Subpart"));
        assert_eq!(doc.embedded(&"stud.dat".into()).unwrap().header.org_type(), Some("Primitive"));
    }

    #[test]
    fn inside_a_bundled_part_only_primitives_come_from_the_library() {
        let t = read(
            &[
                ("model.ldr", MODEL),
                ("CustomParts/custom.dat", CUSTOM),
                ("CustomParts/s/custs01.dat", "0 FILE s/custs01.dat\r\n0 Sub\r\n0 NOFILE\r\n"),
                ("CustomParts/p/stud.dat", "0 FILE stud.dat\r\n0 Stud\r\n0 NOFILE\r\n"),
            ],
            &["stud.dat", "s/custs01.dat"],
        );
        assert_eq!(file_names(&t), ["model.ldr", "custom.dat", "s/custs01.dat"], "the subpart stays with its part");
    }

    const USES_BRICK: &str = "0 Model\r\n1 16 1 2 3 1 0 0 0 1 0 0 0 1 3001.dat\r\n";
    /// Off-centre, so a part turned around is not itself.
    const BRICK: &str = "0 Brick\r\n4 16 0 0 0 40 0 0 40 0 20 0 0 20\r\n3 16 0 0 0 10 0 0 0 0 20\r\n3 16 0 0 0 10 0 0 0 -24 0\r\n";

    fn bundled_3001(body: &str) -> String {
        format!("0 FILE 3001.dat\r\n0 Brick\r\n{body}0 NOFILE\r\n")
    }

    #[test]
    fn the_same_part_comes_from_the_library() {
        let bundled = bundled_3001("4 16 0 0 0 40 0 0 40 0 20 0 0 20\r\n3 16 0 0 0 10 0 0 0 0 20\r\n3 16 0 0 0 10 0 0 0 -24 0\r\n");
        let t = read_with(&[("model.ldr", USES_BRICK), ("CustomParts/3001.dat", &bundled)], &[("3001.dat", BRICK)]);
        assert_eq!(t.bundled.from_library, ["3001.dat".into()] as [PartName; 1]);
        assert_eq!(t.bytes, USES_BRICK.as_bytes());
    }

    #[test]
    fn the_same_part_on_another_origin_moves_onto_the_library_part() {
        // The bundled brick is drawn 50 along x and 10 up of the library's: a model line placing
        // it at 1 2 3 places the library's at 51 -8 3.
        let bundled = bundled_3001("1 16 50 -10 0 1 0 0 0 1 0 0 0 1 s/brick.dat\r\n");
        let sub = format!("0 FILE s/brick.dat\r\n{BRICK}0 NOFILE\r\n");
        let t = read_with(
            &[("model.ldr", USES_BRICK), ("CustomParts/3001.dat", &bundled), ("CustomParts/s/brick.dat", &sub)],
            &[("3001.dat", BRICK)],
        );
        assert_eq!(t.bundled.from_library, ["3001.dat".into()] as [PartName; 1]);
        assert!(t.bundled.loaded.is_empty());
        let text = String::from_utf8(t.bytes).unwrap();
        assert!(text.contains("1 16 51.000000 -8.000000 3.000000 1 0 0 0 1 0 0 0 1 3001.dat"), "{text}");
    }

    #[test]
    fn another_shape_stays_the_models_own() {
        // Bigger, and the same size turned around: neither is the library's brick.
        for body in ["4 16 0 0 0 80 0 0 80 0 20 0 0 20\r\n", "1 16 40 0 20 -1 0 0 0 1 0 0 0 -1 s/brick.dat\r\n"] {
            let sub = format!("0 FILE s/brick.dat\r\n{BRICK}0 NOFILE\r\n");
            let bundled = bundled_3001(body);
            let t = read_with(
                &[("model.ldr", USES_BRICK), ("CustomParts/3001.dat", &bundled), ("CustomParts/s/brick.dat", &sub)],
                &[("3001.dat", BRICK)],
            );
            assert_eq!(t.bundled.differ, ["3001.dat".into()] as [PartName; 1], "{body}");
            assert!(t.bundled.from_library.is_empty());
            let (doc, _) = parse_document(&t.bytes);
            assert!(doc.embedded(&"3001.dat".into()).is_some(), "{body}");
        }
    }

    #[test]
    fn a_model_with_nothing_to_add_stays_byte_for_byte() {
        let plain = "\u{feff}0 Model\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat";
        let t = read(&[("model.ldr", plain), ("CustomParts/other.dat", "0 Other\r\n")], &["3001.dat"]);
        assert_eq!(t.bytes, plain.as_bytes());
        assert_eq!(t.bundled, Bundled::default());
    }

    #[test]
    fn the_models_own_file_of_that_name_stays() {
        let model = "0 FILE main.ldr\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 custom.dat\r\n0 NOFILE\r\n0 FILE custom.dat\r\n0 Mine\r\n0 NOFILE\r\n";
        let t = read(&[("model.ldr", model), ("CustomParts/custom.dat", CUSTOM)], &[]);
        assert_eq!(t.bytes, model.as_bytes());
    }

    #[test]
    fn a_missing_dependency_stays_a_reference() {
        let t = read(&[("model.ldr", MODEL), ("CustomParts/custom.dat", CUSTOM)], &[]);
        assert_eq!(file_names(&t), ["model.ldr", "custom.dat"]);
        let (doc, _) = parse_document(&t.bytes);
        let refs: Vec<&PartName> = references(&doc).collect();
        assert!(refs.contains(&&PartName::new("s/custs01.dat")));
    }

    #[test]
    fn entry_paths_cannot_climb_out_or_name_anything_but_parts() {
        for bad in ["CustomParts/../../evil.dat", "CustomParts\\..\\evil.dat", "CustomParts/C:/evil.dat", "CustomParts//evil.dat"] {
            assert_eq!(bundled_name(bad), None, "{bad}");
        }
        for other in
            ["evil.dat", "../CustomParts/evil.dat", "CustomParts/connectivity/a.dat", "CustomParts/collider/a.dat", "CustomParts/x.png"]
        {
            assert_eq!(bundled_name(other), None, "{other}");
        }
        assert_eq!(bundled_name("CustomParts\\P\\48\\1-4CYLI.dat"), Some(("48/1-4cyli.dat".into(), FileKind::Primitive48)));
        let t =
            read(&[("model.ldr", "1 16 0 0 0 1 0 0 0 1 0 0 0 1 ../../evil.dat\r\n"), ("CustomParts/../../evil.dat", "0 Evil\r\n")], &[]);
        assert!(t.bundled.loaded.is_empty());
        assert_eq!(t.bundled.left_out.len(), 1);
    }

    #[test]
    fn a_bundled_file_cannot_add_files_or_model_settings() {
        let evil = "0 Evil\r\n0 !KINEBRICK GROUND p1\r\n0 FILE 3001.dat\r\n0 Stranger\r\n0 NOFILE\r\n";
        let t = read(&[("model.ldr", MODEL), ("CustomParts/custom.dat", evil)], &[]);
        assert_eq!(file_names(&t), ["model.ldr", "custom.dat"]);
        let text = String::from_utf8_lossy(&t.bytes);
        assert!(!text.contains("GROUND"));
    }

    #[test]
    fn files_that_reference_themselves_or_multiply_are_left_out() {
        let looped = "0 Loop\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 custom.dat\r\n";
        let t = read(&[("model.ldr", MODEL), ("CustomParts/custom.dat", looped)], &[]);
        assert!(t.bundled.loaded.is_empty());
        assert_eq!(t.bundled.left_out.len(), 1);

        // Each level ten of the next: ten levels would draw 10^10 lines from a few small files.
        let level = |n: u32| {
            let line = format!("1 16 0 0 0 1 0 0 0 1 0 0 0 1 l{}.dat\r\n", n + 1);
            format!("0 Level\r\n{}", line.repeat(10))
        };
        let texts: Vec<(String, String)> = (0..10).map(|n| (format!("CustomParts/l{n}.dat"), level(n))).collect();
        let mut entries = vec![("model.ldr", "1 16 0 0 0 1 0 0 0 1 0 0 0 1 l0.dat\r\n")];
        entries.extend(texts.iter().map(|(a, b)| (a.as_str(), b.as_str())));
        let t = read(&entries, &[]);
        assert!(!t.bundled.left_out.is_empty());
        assert!(!t.bundled.loaded.contains(&"l0.dat".into()));
    }

    #[test]
    fn a_studio_archive_yields_its_model() {
        // Real `.io` files are encrypted; this checks the archive path with a plain entry (the
        // encrypted read is the zip crate's ZipCrypto, checked against the author's files).
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("m.io");
        let mut z = zip::ZipWriter::new(std::fs::File::create(&p).unwrap());
        let opt = zip::write::SimpleFileOptions::default();
        z.start_file("model2.ldr", opt).unwrap();
        z.write_all(b"0 Old\r\n").unwrap();
        z.start_file("model.ldr", opt).unwrap();
        z.write_all(b"0 FILE m\r\n0 Model\r\n").unwrap();
        z.finish().unwrap();
        assert_eq!(read_model(&p, &|_| None).unwrap().bytes, b"0 FILE m\r\n0 Model\r\n");
        assert!(read_model(&dir.path().join("missing.io"), &|_| None).is_err());
    }

    #[test]
    fn studio_worms_move_onto_their_axles() {
        // Flipswitch: the worm on its axle at y = −102 is placed at −89.5 by Studio (upright, so
        // its own −y is the world's).
        let text = "0 FILE m\r\n1 71 90.001960 -89.499980 0.349140 -1.000000 0.000000 0.000000 0.000000 1.000000 0.000000 0.000000 0.000000 -1.000000 32905.dat\r\n1 71 0 0 0 1 0 0 0 1 0 0 0 1 4716.dat\n";
        let out = String::from_utf8(studio_origins(text.as_bytes().to_vec())).unwrap();
        let lines: Vec<&str> = out.split_inclusive('\n').collect();
        assert_eq!(lines[0], "0 FILE m\r\n");
        assert_eq!(
            lines[1],
            "1 71 90.001960 -101.999980 0.349140 -1.000000 0.000000 0.000000 0.000000 1.000000 0.000000 0.000000 0.000000 -1.000000 32905.dat\r\n"
        );
        assert_eq!(lines[2], "1 71 0 0 0 1 0 0 0 1 0 0 0 1 4716.dat\n", "other parts stay as they are");
        // Turned on its side the offset turns with it: its own −y is the world's +x here.
        let side = "1 71 0 0 0 0 -1 0 1 0 0 0 0 1 32905.DAT";
        assert_eq!(
            String::from_utf8(studio_origins(side.as_bytes().to_vec())).unwrap(),
            "1 71 12.500000 0.000000 0.000000 0 -1 0 1 0 0 0 0 1 32905.DAT"
        );
    }
}
