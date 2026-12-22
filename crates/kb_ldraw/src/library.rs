//! LDraw library roots (folders or zip archives), discovery, the cached part index and file loading.

use crate::ast::{Document, Header};
use crate::colour::ColourTable;
use crate::diag::Diagnostic;
use crate::name::PartName;
use crate::parse::parse_document;
use serde::{Deserialize, Serialize};
use smol_str::SmolStr;
use std::collections::HashMap;
use std::fs::File;
use std::io::{BufReader, Read};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, RwLock};
use std::time::{Instant, UNIX_EPOCH};

/// Bumped whenever [`IndexEntry`] or the cache layout changes.
const INDEX_SCHEMA: u32 = 3;
/// How much of each file is read to extract its header.
const HEADER_BYTES: u64 = 4096;

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum RootSource {
    /// A folder containing `parts/`, `p/` (and optionally `models/`, `LDConfig.ldr`).
    Dir(PathBuf),
    /// A zip such as ldraw.org's `complete.zip` or `ldrawunf.zip`, read without extracting.
    Zip(PathBuf),
    /// A folder of parts with no `parts` or `p` in it: its files are parts, `s/` its subparts.
    Flat(PathBuf),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RootKind {
    Official,
    Unofficial,
    /// Extra parts from the Settings: searched last, and passed over when they can't be read.
    User,
    /// BrickLink Studio's bundled `ldraw` folder (read-only).
    Studio,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct LibraryRoot {
    pub source: RootSource,
    pub kind: RootKind,
}

/// Library roots in priority order: the first root containing a name wins.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct LibraryConfig {
    pub roots: Vec<LibraryRoot>,
}

/// The folder or zip chosen for each half of the library; `None` leaves it to [`discover`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct LibraryChoice {
    pub official: Option<PathBuf>,
    pub unofficial: Option<PathBuf>,
    /// More folders or zips of parts, searched after everything else, in this order.
    pub extra: Vec<PathBuf>,
}

impl LibraryChoice {
    /// The roots this choice names, in search order: the official library, the chosen unofficial
    /// parts, then the ones the library holds itself (a chosen folder or zip replaces an
    /// `ldrawunf.zip` lying next to the library), then the extra parts, which never hide any of
    /// those. Empty without an official library.
    pub fn config(&self) -> LibraryConfig {
        let mut cfg = match &self.official {
            Some(p) => {
                let root = LibraryRoot { source: official_source(p), kind: RootKind::Official };
                let beside = unofficial_beside(&root.source);
                LibraryConfig { roots: std::iter::once(root).chain(beside).collect() }
            }
            None => discover(),
        };
        if let Some(p) = &self.unofficial {
            cfg.roots.retain(|r| r.kind != RootKind::Unofficial || matches!(r.source, RootSource::Dir(_)));
            let at = cfg.roots.iter().position(|r| r.kind == RootKind::Unofficial).unwrap_or(cfg.roots.len());
            cfg.roots.insert(at, LibraryRoot { source: chosen_source(p), kind: RootKind::Unofficial });
        }
        if cfg.roots.iter().all(|r| r.kind == RootKind::Unofficial) {
            cfg.roots.clear();
        } else {
            cfg.roots.extend(self.extra.iter().map(|p| LibraryRoot { source: extra_source(p), kind: RootKind::User }));
        }
        cfg
    }

    /// The extra folders and zips that are gone or hold nothing now, such as an unplugged drive.
    /// They stay in the list, and are read again once they are back.
    pub fn unusable_extras(&self) -> Vec<&Path> {
        self.extra.iter().map(|p| p.as_path()).filter(|p| !contents(&extra_source(p)).is_ok_and(|c| c.is_unofficial())).collect()
    }
}

/// A file (or a name ending in `.zip`) is a zip root, anything else a folder.
fn chosen_source(p: &Path) -> RootSource {
    if p.is_file() || p.extension().is_some_and(|e| e.eq_ignore_ascii_case("zip")) {
        RootSource::Zip(p.into())
    } else {
        RootSource::Dir(p.into())
    }
}

/// [`chosen_source`] for the official library: a folder holding no library but `complete.zip`
/// (say `Documents`) uses the zip.
fn official_source(p: &Path) -> RootSource {
    let zip = p.join("complete.zip");
    if p.is_dir() && !p.join("parts").is_dir() && !p.join("p").is_dir() && zip.is_file() {
        return RootSource::Zip(zip);
    }
    chosen_source(p)
}

/// [`chosen_source`] for extra parts: a folder without the library layout is a flat one.
pub fn extra_source(p: &Path) -> RootSource {
    if p.is_dir() && !p.join("parts").is_dir() && !p.join("p").is_dir() {
        return RootSource::Flat(p.into());
    }
    chosen_source(p)
}

/// The unofficial parts that go with an official library: its `Unofficial` folder (which case
/// matters off Windows), or `ldrawunf.zip` in it or next to its zip.
fn unofficial_beside(official: &RootSource) -> Option<LibraryRoot> {
    let folder = match official {
        RootSource::Dir(d) => {
            let inside = ["Unofficial", "unofficial"].map(|n| d.join(n)).into_iter().find(|u| u.join("parts").is_dir());
            if let Some(u) = inside {
                return Some(LibraryRoot { source: RootSource::Dir(u), kind: RootKind::Unofficial });
            }
            d.as_path()
        }
        RootSource::Zip(z) => z.parent()?,
        RootSource::Flat(_) => return None,
    };
    let zip = folder.join("ldrawunf.zip");
    zip.is_file().then_some(LibraryRoot { source: RootSource::Zip(zip), kind: RootKind::Unofficial })
}

/// What a root holds, from its file names alone (reading no part).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Contents {
    pub ldconfig: bool,
    pub parts: usize,
    pub primitives: usize,
}

impl Contents {
    /// Holds what an official library must: `LDConfig.ldr` and parts.
    pub fn is_official(&self) -> bool {
        self.ldconfig && self.parts > 0
    }

    /// Holds what unofficial parts must: parts or primitives.
    pub fn is_unofficial(&self) -> bool {
        self.parts > 0 || self.primitives > 0
    }
}

/// Looks through a root without opening it as a library.
pub fn contents(source: &RootSource) -> Result<Contents, LibraryError> {
    let (found, ldconfig) = scan(source)?;
    let count = |pick: fn(FileKind) -> bool| found.iter().filter(|f| pick(f.kind)).count();
    Ok(Contents { ldconfig: ldconfig.is_some(), parts: count(|k| k == FileKind::Part), primitives: count(|k| k.order() == 0) })
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum FileKind {
    Part,
    Subpart,
    Primitive,
    /// `p/48/`: high-resolution primitives.
    Primitive48,
    /// `p/8/`: low-resolution primitives.
    Primitive8,
    /// `p/4/` (shipped by some distributions, e.g. Studio).
    Primitive4,
    Model,
}

impl FileKind {
    pub(crate) fn is_primitive(self) -> bool {
        self.order() == 0
    }

    /// Search-folder order from the LDraw spec: `p/` before `parts/` before `models/`.
    fn order(self) -> u8 {
        match self {
            FileKind::Primitive | FileKind::Primitive48 | FileKind::Primitive8 | FileKind::Primitive4 => 0,
            FileKind::Part | FileKind::Subpart => 1,
            FileKind::Model => 2,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct IndexEntry {
    pub name: PartName,
    pub root: u16,
    /// Path relative to the root (zip roots: the full entry name).
    pub path: SmolStr,
    /// Entry number inside a zip root (unused for folders).
    pub zip_index: u32,
    pub kind: FileKind,
    pub description: SmolStr,
    pub category: Option<SmolStr>,
    pub keywords: Vec<SmolStr>,
    /// The `!LDRAW_ORG` value, e.g. `Part UPDATE 2004-01` or `Shortcut`.
    pub org: Option<SmolStr>,
    pub moved_to: Option<PartName>,
    pub size: u64,
}

impl IndexEntry {
    fn from_header(name: PartName, root: u16, path: SmolStr, zip_index: u32, kind: FileKind, size: u64, h: Header) -> Self {
        let moved_to = h.moved_to().map(|m| PartName::new(&format!("{m}.dat")));
        Self {
            name,
            root,
            path,
            zip_index,
            kind,
            description: h.description,
            category: h.category,
            keywords: h.keywords,
            org: h.org,
            moved_to,
            size,
        }
    }
}

#[derive(Debug, Serialize, Deserialize)]
struct IndexFile {
    schema: u32,
    key: u64,
    entries: Vec<IndexEntry>,
    /// `LDConfig.ldr` contents from the first root that has one (empty if none).
    ldconfig_bytes: Vec<u8>,
}

/// Statistics from opening a library, for logs and benchmarks.
#[derive(Debug, Clone, Default)]
pub struct OpenStats {
    pub from_cache: bool,
    pub entries: usize,
    pub millis: f64,
    pub unreadable: usize,
}

#[derive(Debug, thiserror::Error)]
pub enum LibraryError {
    #[error("no LDraw library roots configured or found")]
    NoRoots,
    #[error("{0}: {1}")]
    Io(PathBuf, std::io::Error),
    #[error("{0}: invalid zip: {1}")]
    Zip(PathBuf, zip::result::ZipError),
    #[error("part not found: {0}")]
    NotFound(PartName),
}

/// An opened LDraw library: index, colour table and a cache of parsed files.
pub struct Library {
    config: LibraryConfig,
    entries: Vec<IndexEntry>,
    by_name: HashMap<PartName, u32>,
    search_text: std::sync::OnceLock<Vec<String>>,
    colours: ColourTable,
    zips: Vec<Option<ZipPool>>,
    parsed: RwLock<HashMap<PartName, Arc<Document>>>,
    stats: OpenStats,
    key: u64,
}

impl std::fmt::Debug for Library {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Library").field("roots", &self.config.roots).field("entries", &self.entries.len()).finish()
    }
}

impl Library {
    /// Opens the library, using (or creating) an index cache in `cache_dir` when given.
    pub fn open(config: LibraryConfig, cache_dir: Option<&Path>) -> Result<Self, LibraryError> {
        let t0 = Instant::now();
        if config.roots.is_empty() {
            return Err(LibraryError::NoRoots);
        }
        let key = cache_key(&config);
        let cache_path = cache_dir.map(|d| d.join(format!("index-v{INDEX_SCHEMA}-{key:016x}.bin")));
        let cached = cache_path.as_deref().and_then(|p| std::fs::read(p).ok()).and_then(|b| postcard::from_bytes::<IndexFile>(&b).ok());
        let (index, from_cache, unreadable) = match cached {
            Some(ix) if ix.schema == INDEX_SCHEMA && ix.key == key => (ix, true, 0),
            _ => {
                let (ix, unreadable) = build_index(&config, key)?;
                if let Some(p) = &cache_path {
                    if let Some(dir) = p.parent() {
                        let _ = std::fs::create_dir_all(dir);
                    }
                    if let Ok(bytes) = postcard::to_stdvec(&ix) {
                        let _ = std::fs::write(p, bytes);
                    }
                }
                (ix, false, unreadable)
            }
        };
        let zips = config
            .roots
            .iter()
            .map(|r| match &r.source {
                RootSource::Zip(p) => Some(ZipPool::new(p.clone())),
                RootSource::Dir(_) | RootSource::Flat(_) => None,
            })
            .collect();
        let by_name = index.entries.iter().enumerate().map(|(i, e)| (e.name.clone(), i as u32)).collect();
        let lib = Library {
            config,
            entries: index.entries,
            by_name,
            search_text: std::sync::OnceLock::new(),
            colours: ColourTable::from_ldconfig(&index.ldconfig_bytes),
            zips,
            parsed: RwLock::new(HashMap::new()),
            stats: OpenStats::default(),
            key,
        };
        let mut lib = lib;
        lib.stats = OpenStats { from_cache, entries: lib.entries.len(), millis: t0.elapsed().as_secs_f64() * 1e3, unreadable };
        Ok(lib)
    }

    pub fn config(&self) -> &LibraryConfig {
        &self.config
    }

    /// Stable key of the library state (roots + modification times), for keying derived caches.
    pub fn key(&self) -> u64 {
        self.key
    }

    pub fn stats(&self) -> &OpenStats {
        &self.stats
    }

    pub fn colours(&self) -> &ColourTable {
        &self.colours
    }

    pub fn entries(&self) -> &[IndexEntry] {
        &self.entries
    }

    pub fn entry(&self, name: &PartName) -> Option<&IndexEntry> {
        self.by_name.get(name).map(|&i| &self.entries[i as usize])
    }

    /// The official library's release: the newest `UPDATE yyyy-rr` in its parts' `!LDRAW_ORG`
    /// lines (`2025-03`). `None` without official parts that say one.
    pub fn update(&self) -> Option<SmolStr> {
        let official = |e: &&IndexEntry| self.config.roots.get(e.root as usize).is_some_and(|r| r.kind == RootKind::Official);
        self.entries
            .iter()
            .filter(official)
            .filter_map(|e| {
                let org = e.org.as_deref()?;
                let i = org.find("UPDATE ")?;
                org[i + 7..].split_whitespace().next()
            })
            .max()
            .map(SmolStr::new)
    }

    pub(crate) fn search_text(&self) -> &[String] {
        // Built on first search so opening the library stays fast.
        self.search_text.get_or_init(|| self.entries.iter().map(crate::search::haystack).collect())
    }

    /// Reads a library file's bytes.
    pub fn read(&self, name: &PartName) -> Result<Vec<u8>, LibraryError> {
        let e = self.entry(name).ok_or_else(|| LibraryError::NotFound(name.clone()))?;
        self.read_raw(e.root, &e.path, e.zip_index)
    }

    /// Loads and parses a library file, cached and shared across threads.
    pub fn load(&self, name: &PartName) -> Result<Arc<Document>, LibraryError> {
        if let Some(d) = self.parsed.read().expect("parsed cache poisoned").get(name) {
            return Ok(d.clone());
        }
        let bytes = self.read(name)?;
        let (doc, _diags) = parse_document(&bytes);
        let doc = Arc::new(doc);
        self.parsed.write().expect("parsed cache poisoned").insert(name.clone(), doc.clone());
        Ok(doc)
    }

    /// Drops all cached parsed files (they are reloaded on demand).
    pub fn clear_parsed(&self) {
        self.parsed.write().expect("parsed cache poisoned").clear();
    }

    /// Loads and parses a library file, also returning its parse diagnostics (not cached).
    pub fn load_with_diagnostics(&self, name: &PartName) -> Result<(Document, Vec<Diagnostic>), LibraryError> {
        Ok(parse_document(&self.read(name)?))
    }

    /// Resolves a type-1 reference made from `doc` (located in `doc_dir`), using the LDraw search
    /// order: embedded MPD files, the referencing file's folder, then the library.
    pub fn resolve(&self, doc: Option<&Document>, doc_dir: Option<&Path>, name: &PartName) -> Resolved {
        if let Some(i) = doc.and_then(|d| d.files.iter().position(|f| f.name.as_ref() == Some(name))) {
            return Resolved::Embedded(i);
        }
        if let Some(dir) = doc_dir {
            let p = dir.join(name.as_str());
            if p.is_file() {
                return Resolved::Local(p);
            }
        }
        match self.by_name.get(name) {
            Some(&i) => Resolved::Library(i),
            None => Resolved::Missing,
        }
    }

    fn read_raw(&self, root: u16, path: &str, zip_index: u32) -> Result<Vec<u8>, LibraryError> {
        match &self.config.roots[root as usize].source {
            RootSource::Dir(base) | RootSource::Flat(base) => {
                let p = base.join(path);
                std::fs::read(&p).map_err(|e| LibraryError::Io(p, e))
            }
            RootSource::Zip(_) => self.zips[root as usize].as_ref().expect("zip pool for zip root").read(zip_index),
        }
    }
}

/// Where a type-1 reference points.
#[derive(Debug, Clone, PartialEq)]
pub enum Resolved {
    /// Index into `Document::files`.
    Embedded(usize),
    Local(PathBuf),
    /// Index into [`Library::entries`].
    Library(u32),
    Missing,
}

/// Zip archives are not `Sync`; keep a small pool of open handles per zip root.
struct ZipPool {
    path: PathBuf,
    free: Mutex<Vec<zip::ZipArchive<BufReader<File>>>>,
}

impl ZipPool {
    fn new(path: PathBuf) -> Self {
        Self { path, free: Mutex::new(Vec::new()) }
    }

    fn read(&self, index: u32) -> Result<Vec<u8>, LibraryError> {
        let pooled = self.free.lock().expect("zip pool poisoned").pop();
        let mut ar = match pooled {
            Some(a) => a,
            None => open_zip(&self.path)?,
        };
        let mut buf = Vec::new();
        let res = ar
            .by_index(index as usize)
            .map_err(|e| LibraryError::Zip(self.path.clone(), e))
            .and_then(|mut f| f.read_to_end(&mut buf).map_err(|e| LibraryError::Io(self.path.clone(), e)));
        self.free.lock().expect("zip pool poisoned").push(ar);
        res.map(|_| buf)
    }
}

fn open_zip(path: &Path) -> Result<zip::ZipArchive<BufReader<File>>, LibraryError> {
    let f = File::open(path).map_err(|e| LibraryError::Io(path.to_path_buf(), e))?;
    zip::ZipArchive::new(BufReader::new(f)).map_err(|e| LibraryError::Zip(path.to_path_buf(), e))
}

/// Classifies a path relative to a library base (lowercase, `/`-separated).
/// Returns the reference key and kind, or `None` for files that are not LDraw sources.
pub(crate) fn classify(rel: &str) -> Option<(PartName, FileKind)> {
    if !(rel.ends_with(".dat") || rel.ends_with(".ldr") || rel.ends_with(".mpd")) {
        return None;
    }
    let (key, kind) = if let Some(r) = rel.strip_prefix("parts/s/") {
        (format!("s/{r}"), FileKind::Subpart)
    } else if let Some(r) = rel.strip_prefix("parts/") {
        if r.contains('/') {
            return None; // textures and other sub-folders
        }
        (r.to_string(), FileKind::Part)
    } else if let Some(r) = rel.strip_prefix("p/48/") {
        (format!("48/{r}"), FileKind::Primitive48)
    } else if let Some(r) = rel.strip_prefix("p/8/") {
        (format!("8/{r}"), FileKind::Primitive8)
    } else if let Some(r) = rel.strip_prefix("p/4/") {
        (format!("4/{r}"), FileKind::Primitive4)
    } else if let Some(r) = rel.strip_prefix("p/") {
        if r.contains('/') {
            return None;
        }
        (r.to_string(), FileKind::Primitive)
    } else {
        let r = rel.strip_prefix("models/")?;
        (r.to_string(), FileKind::Model)
    };
    Some((PartName::new(&key), kind))
}

/// A file found while scanning a root, before its header is read.
struct Found {
    name: PartName,
    kind: FileKind,
    path: SmolStr,
    zip_index: u32,
    size: u64,
}

fn build_index(config: &LibraryConfig, key: u64) -> Result<(IndexFile, usize), LibraryError> {
    let mut entries: Vec<IndexEntry> = Vec::new();
    let mut by_name: HashMap<PartName, usize> = HashMap::new();
    let mut ldconfig_bytes = Vec::new();
    let mut unreadable = 0;
    for (ri, root) in config.roots.iter().enumerate() {
        let ri = ri as u16;
        let (mut found, cfg) = match scan(&root.source) {
            Err(_) if root.kind == RootKind::User => continue,
            scanned => scanned?,
        };
        if ldconfig_bytes.is_empty()
            && let Some((p, zi)) = cfg
        {
            ldconfig_bytes = read_root_file(root, &p, zi).unwrap_or_default();
        }
        found.sort_by(|a, b| (a.kind.order(), &a.name).cmp(&(b.kind.order(), &b.name)));
        found.dedup_by(|b, a| a.name == b.name); // keep the first in search-folder order
        found.retain(|f| !by_name.contains_key(&f.name));
        let headers = read_headers(root, &found);
        for (f, h) in found.into_iter().zip(headers) {
            let h = h.unwrap_or_else(|| {
                unreadable += 1;
                Header::default()
            });
            by_name.insert(f.name.clone(), entries.len());
            entries.push(IndexEntry::from_header(f.name, ri, f.path, f.zip_index, f.kind, f.size, h));
        }
    }
    Ok((IndexFile { schema: INDEX_SCHEMA, key, entries, ldconfig_bytes }, unreadable))
}

fn read_root_file(root: &LibraryRoot, path: &str, zip_index: u32) -> Result<Vec<u8>, LibraryError> {
    match &root.source {
        RootSource::Dir(base) | RootSource::Flat(base) => std::fs::read(base.join(path)).map_err(|e| LibraryError::Io(base.join(path), e)),
        RootSource::Zip(zpath) => {
            let mut ar = open_zip(zpath)?;
            let mut f = ar.by_index(zip_index as usize).map_err(|e| LibraryError::Zip(zpath.clone(), e))?;
            let mut buf = Vec::new();
            f.read_to_end(&mut buf).map_err(|e| LibraryError::Io(zpath.clone(), e))?;
            Ok(buf)
        }
    }
}

type Scan = (Vec<Found>, Option<(SmolStr, u32)>);

fn scan(source: &RootSource) -> Result<Scan, LibraryError> {
    match source {
        RootSource::Dir(base) => scan_dir(base),
        RootSource::Zip(path) => scan_zip(path),
        RootSource::Flat(base) => scan_flat(base),
    }
}

/// Adds the LDraw files in `base`'s folder `sub`, which count as if in the library's `library`.
fn scan_folder(base: &Path, sub: &str, library: &str, found: &mut Vec<Found>) {
    let Ok(rd) = std::fs::read_dir(base.join(sub)) else { return };
    for de in rd.flatten() {
        let Ok(md) = de.metadata() else { continue };
        if !md.is_file() {
            continue;
        }
        let fname = de.file_name().to_string_lossy().into_owned();
        let path = if sub.is_empty() { fname.clone() } else { format!("{sub}/{fname}") };
        if let Some((name, kind)) = classify(&format!("{library}/{fname}").to_lowercase()) {
            found.push(Found { name, kind, path: SmolStr::new(&path), zip_index: 0, size: md.len() });
        }
    }
}

fn nothing_found(base: &Path) -> LibraryError {
    LibraryError::Io(base.join("parts"), std::io::Error::new(std::io::ErrorKind::NotFound, "no LDraw files found"))
}

fn scan_dir(base: &Path) -> Result<Scan, LibraryError> {
    let mut found = Vec::new();
    let mut ldconfig = None;
    for sub in ["parts", "parts/s", "p", "p/48", "p/8", "p/4", "models"] {
        scan_folder(base, sub, sub, &mut found);
    }
    for cand in ["LDConfig.ldr", "ldconfig.ldr"] {
        if base.join(cand).is_file() {
            ldconfig = Some((SmolStr::new(cand), 0));
            break;
        }
    }
    if found.is_empty() {
        return Err(nothing_found(base));
    }
    Ok((found, ldconfig))
}

fn scan_flat(base: &Path) -> Result<Scan, LibraryError> {
    let mut found = Vec::new();
    scan_folder(base, "", "parts", &mut found);
    scan_folder(base, "s", "parts/s", &mut found);
    if found.is_empty() {
        return Err(nothing_found(base));
    }
    Ok((found, None))
}

fn scan_zip(path: &Path) -> Result<Scan, LibraryError> {
    let mut ar = open_zip(path)?;
    let names: Vec<(usize, String, u64)> = (0..ar.len())
        .filter_map(|i| {
            let f = ar.by_index_raw(i).ok()?;
            let name = f.name().ok()?.to_string();
            (!f.is_dir()).then(|| (i, name, f.size()))
        })
        .collect();
    // The library base is whatever precedes the first `parts/` folder (`ldraw/` in complete.zip, empty in ldrawunf.zip).
    let base = names
        .iter()
        .find_map(|(_, n, _)| {
            let l = n.to_lowercase();
            if l.starts_with("parts/") { Some(String::new()) } else { l.find("/parts/").map(|p| l[..=p].to_string()) }
        })
        .unwrap_or_default();
    let mut found = Vec::new();
    let mut ldconfig = None;
    for (i, n, size) in names {
        let l = n.to_lowercase();
        let Some(rel) = l.strip_prefix(&base) else { continue };
        if rel == "ldconfig.ldr" {
            ldconfig = Some((SmolStr::new(&n), i as u32));
        } else if let Some((name, kind)) = classify(rel) {
            found.push(Found { name, kind, path: SmolStr::new(&n), zip_index: i as u32, size });
        }
    }
    Ok((found, ldconfig))
}

fn header_from_prefix(mut bytes: Vec<u8>, complete: bool) -> Header {
    if !complete {
        // Drop a possibly cut-off last line.
        if let Some(p) = bytes.iter().rposition(|&b| b == b'\n' || b == b'\r') {
            bytes.truncate(p + 1);
        }
    }
    let (doc, _) = parse_document(&bytes);
    doc.files.into_iter().next().map(|f| f.header).unwrap_or_default()
}

fn read_headers(root: &LibraryRoot, found: &[Found]) -> Vec<Option<Header>> {
    match &root.source {
        RootSource::Dir(base) | RootSource::Flat(base) => par_map(found, |f| {
            let mut file = File::open(base.join(f.path.as_str())).ok()?;
            let mut buf = Vec::with_capacity(HEADER_BYTES as usize);
            (&mut file).take(HEADER_BYTES).read_to_end(&mut buf).ok()?;
            Some(header_from_prefix(buf, f.size <= HEADER_BYTES))
        }),
        RootSource::Zip(path) => {
            // Each worker opens its own handle; `ZipArchive` is not `Sync`.
            let chunks: Vec<&[Found]> = found.chunks(found.len().div_ceil(64).max(1)).collect();
            par_map(&chunks, |chunk| {
                let mut ar = open_zip(path).ok();
                chunk
                    .iter()
                    .map(|f| {
                        let ar = ar.as_mut()?;
                        let zf = ar.by_index(f.zip_index as usize).ok()?;
                        let mut buf = Vec::with_capacity(HEADER_BYTES as usize);
                        zf.take(HEADER_BYTES).read_to_end(&mut buf).ok()?;
                        Some(header_from_prefix(buf, f.size <= HEADER_BYTES))
                    })
                    .collect::<Vec<_>>()
            })
            .into_iter()
            .flatten()
            .collect()
        }
    }
}

#[cfg(feature = "parallel")]
fn par_map<T: Sync, R: Send>(items: &[T], f: impl Fn(&T) -> R + Sync + Send) -> Vec<R> {
    use rayon::prelude::*;
    items.par_iter().map(f).collect()
}

#[cfg(not(feature = "parallel"))]
fn par_map<T: Sync, R: Send>(items: &[T], f: impl Fn(&T) -> R + Sync + Send) -> Vec<R> {
    items.iter().map(f).collect()
}

/// FNV-1a: a stable hash for cache keys (std's hasher may change between Rust releases).
struct Fnv(u64);

impl Fnv {
    fn new() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }
    fn bytes(&mut self, b: &[u8]) {
        for &x in b {
            self.0 ^= u64::from(x);
            self.0 = self.0.wrapping_mul(0x0100_0000_01b3);
        }
    }
    fn u64(&mut self, v: u64) {
        self.bytes(&v.to_le_bytes());
    }
}

fn mtime(p: &Path) -> (u64, u64) {
    std::fs::metadata(p)
        .map(|m| {
            let t = m.modified().ok().and_then(|t| t.duration_since(UNIX_EPOCH).ok()).map_or(0, |d| d.as_nanos() as u64);
            (t, m.len())
        })
        .unwrap_or((0, 0))
}

/// Cache key over roots and their modification state. Folder roots use folder mtimes, which
/// change when files are added or removed (an LDraw update); `--rebuild` covers in-place edits.
fn cache_key(config: &LibraryConfig) -> u64 {
    let mut h = Fnv::new();
    h.u64(u64::from(INDEX_SCHEMA));
    for r in &config.roots {
        h.u64(r.kind as u64);
        match &r.source {
            RootSource::Zip(p) => {
                h.bytes(p.to_string_lossy().as_bytes());
                let (t, l) = mtime(p);
                h.u64(t);
                h.u64(l);
            }
            RootSource::Dir(p) | RootSource::Flat(p) => {
                h.bytes(p.to_string_lossy().as_bytes());
                for sub in ["", "s", "parts", "parts/s", "p", "p/48", "p/8", "p/4", "models", "LDConfig.ldr"] {
                    let (t, l) = mtime(&p.join(sub));
                    h.u64(t);
                    h.u64(l);
                }
            }
        }
    }
    h.0
}

/// Probes the usual install locations and returns roots for the libraries found, best first.
///
/// Order: `LDRAWDIR`, standard folder installs, ldraw.org zips in `Documents/LDraw` (as LDCad
/// uses them), then BrickLink Studio's bundled library. An unofficial zip next to an official one
/// is added after it.
pub fn discover() -> LibraryConfig {
    let mut roots = Vec::new();
    let home = std::env::var_os("USERPROFILE").or_else(|| std::env::var_os("HOME")).map(PathBuf::from);
    let mut dirs: Vec<PathBuf> = Vec::new();
    if let Some(d) = std::env::var_os("LDRAWDIR") {
        let d = PathBuf::from(d);
        // LDRAWDIR may also point straight at an ldraw.org zip.
        if d.extension().is_some_and(|e| e.eq_ignore_ascii_case("zip")) && d.is_file() {
            return LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Zip(d), kind: RootKind::Official }] };
        }
        dirs.push(d);
    }
    dirs.extend(
        ["C:/Program Files (x86)/LDraw", "C:/Program Files/LDraw", "C:/LDraw", "/usr/share/ldraw", "/usr/local/share/ldraw"]
            .map(PathBuf::from),
    );
    if let Some(h) = &home {
        dirs.extend([h.join("ldraw"), h.join("LDraw"), h.join("Documents/LDraw"), h.join("Library/LDraw")]);
    }
    for d in &dirs {
        if d.join("parts").is_dir() && d.join("p").is_dir() {
            roots.push(LibraryRoot { source: RootSource::Dir(d.clone()), kind: RootKind::Official });
            roots.extend(unofficial_beside(&roots[0].source));
            return LibraryConfig { roots };
        }
    }
    for d in dirs.iter().chain(home.iter()) {
        let complete = d.join("complete.zip");
        if complete.is_file() {
            roots.push(LibraryRoot { source: RootSource::Zip(complete), kind: RootKind::Official });
            roots.extend(unofficial_beside(&roots[0].source));
            return LibraryConfig { roots };
        }
    }
    for d in ["C:/Program Files/Studio 2.0/ldraw", "/Applications/Studio 2.0/ldraw"] {
        let d = PathBuf::from(d);
        if d.join("parts").is_dir() {
            roots.push(LibraryRoot { source: RootSource::Dir(d.clone()), kind: RootKind::Studio });
            if d.join("UnOfficial/parts").is_dir() {
                roots.push(LibraryRoot { source: RootSource::Dir(d.join("UnOfficial")), kind: RootKind::Studio });
            }
            break;
        }
    }
    LibraryConfig { roots }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    #[test]
    fn classifies_library_paths() {
        assert_eq!(classify("parts/3001.dat"), Some(("3001.dat".into(), FileKind::Part)));
        assert_eq!(classify("parts/s/3001s01.dat"), Some(("s/3001s01.dat".into(), FileKind::Subpart)));
        assert_eq!(classify("p/48/1-4cyli.dat"), Some(("48/1-4cyli.dat".into(), FileKind::Primitive48)));
        assert_eq!(classify("p/stud.dat"), Some(("stud.dat".into(), FileKind::Primitive)));
        assert_eq!(classify("parts/textures/x.png"), None);
        assert_eq!(classify("parts/textures/x.dat"), None);
        assert_eq!(classify("readme.txt"), None);
    }

    fn fake_library(dir: &Path) {
        let w = |rel: &str, text: &str| {
            let p = dir.join(rel);
            std::fs::create_dir_all(p.parent().unwrap()).unwrap();
            std::fs::write(p, text).unwrap();
        };
        w(
            "parts/3648b.dat",
            "0 Technic Gear 24 Tooth\r\n0 Name: 3648b.dat\r\n0 !LDRAW_ORG Part UPDATE 2004-01\r\n0 !KEYWORDS gear\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 s\\3648bs01.dat\r\n",
        );
        w("parts/s/3648bs01.dat", "0 ~Technic Gear 24 Tooth Body\r\n0 !LDRAW_ORG Subpart\r\n3 16 0 0 0 1 0 0 0 0 1\r\n");
        w("parts/3648.dat", "0 ~Moved to 3648b\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 3648b.dat\r\n");
        w("p/stud.dat", "0 Stud\r\n0 !LDRAW_ORG Primitive\r\n");
        w("LDConfig.ldr", "0 LDraw.org Configuration File\r\n0 !COLOUR Black CODE 0 VALUE #1B2A34 EDGE #808080\r\n");
    }

    #[test]
    fn indexes_folder_root_and_uses_cache() {
        let lib_dir = tempfile::tempdir().unwrap();
        let cache = tempfile::tempdir().unwrap();
        fake_library(lib_dir.path());
        let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Dir(lib_dir.path().into()), kind: RootKind::Official }] };
        let lib = Library::open(cfg.clone(), Some(cache.path())).unwrap();
        assert!(!lib.stats().from_cache);
        assert_eq!(lib.entries().len(), 4);
        let g = lib.entry(&"3648b.dat".into()).unwrap();
        assert_eq!(g.description, "Technic Gear 24 Tooth");
        assert_eq!(g.category.as_deref(), Some("Technic"));
        assert_eq!(lib.entry(&"3648.dat".into()).unwrap().moved_to, Some("3648b.dat".into()));
        assert_eq!(lib.colours().len(), 1);
        assert_eq!(lib.update().as_deref(), Some("2004-01"));
        let doc = lib.load(&"3648b.dat".into()).unwrap();
        let (_, _, sub) = doc.main().unwrap().refs().next().unwrap();
        assert_eq!(lib.resolve(Some(&doc), None, sub), Resolved::Library(lib.by_name[sub]));

        let names = |q: &str| lib.search(&crate::Query::new(q)).iter().map(|e| e.name.to_string()).collect::<Vec<_>>();
        assert_eq!(names("gear 24"), ["3648b.dat"]); // subparts and moved stubs are hidden
        assert_eq!(names("3648"), ["3648b.dat"]);
        assert!(names("gear !technic").is_empty());

        let again = Library::open(cfg, Some(cache.path())).unwrap();
        assert!(again.stats().from_cache);
        assert_eq!(again.entries(), lib.entries());
    }

    #[test]
    fn indexes_zip_root_with_prefix() {
        let dir = tempfile::tempdir().unwrap();
        let zpath = dir.path().join("complete.zip");
        {
            let mut z = zip::ZipWriter::new(File::create(&zpath).unwrap());
            let opt = zip::write::SimpleFileOptions::default();
            for (n, t) in [
                ("ldraw/parts/3001.dat", "0 Brick  2 x  4\r\n0 !LDRAW_ORG Part\r\n"),
                ("ldraw/p/stud.dat", "0 Stud\r\n"),
                ("ldraw/LDConfig.ldr", "0 !COLOUR Red CODE 4 VALUE #C91A09 EDGE #333333\r\n"),
            ] {
                z.start_file(n, opt).unwrap();
                z.write_all(t.as_bytes()).unwrap();
            }
            z.finish().unwrap();
        }
        let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Zip(zpath), kind: RootKind::Official }] };
        let lib = Library::open(cfg, None).unwrap();
        assert_eq!(lib.entries().len(), 2);
        assert_eq!(lib.colours().rgba(crate::ColorCode(4)), Some([0xC9, 0x1A, 0x09, 255]));
        assert_eq!(lib.load(&"3001.dat".into()).unwrap().main().unwrap().header.description, "Brick  2 x  4");
    }

    fn write_zip(path: &Path, names: &[&str]) {
        let mut z = zip::ZipWriter::new(File::create(path).unwrap());
        for n in names {
            z.start_file(*n, zip::write::SimpleFileOptions::default()).unwrap();
            z.write_all(b"0 Title\r\n").unwrap();
        }
        z.finish().unwrap();
    }

    fn sources(c: &LibraryChoice) -> Vec<(RootKind, RootSource)> {
        c.config().roots.into_iter().map(|r| (r.kind, r.source)).collect()
    }

    #[test]
    fn a_chosen_folder_brings_the_unofficial_parts_it_holds() {
        let dir = tempfile::tempdir().unwrap();
        fake_library(dir.path());
        std::fs::create_dir_all(dir.path().join("Unofficial/parts")).unwrap();
        let c = LibraryChoice { official: Some(dir.path().into()), unofficial: None, ..Default::default() };
        assert_eq!(
            sources(&c),
            [
                (RootKind::Official, RootSource::Dir(dir.path().into())),
                (RootKind::Unofficial, RootSource::Dir(dir.path().join("Unofficial")))
            ]
        );
    }

    #[test]
    fn a_folder_holding_only_complete_zip_uses_the_zip() {
        let dir = tempfile::tempdir().unwrap();
        let (complete, unf) = (dir.path().join("complete.zip"), dir.path().join("ldrawunf.zip"));
        write_zip(&complete, &["ldraw/LDConfig.ldr", "ldraw/parts/3001.dat"]);
        write_zip(&unf, &["parts/99.dat"]);
        let c = LibraryChoice { official: Some(dir.path().into()), unofficial: None, ..Default::default() };
        assert_eq!(sources(&c), [(RootKind::Official, RootSource::Zip(complete)), (RootKind::Unofficial, RootSource::Zip(unf))]);
    }

    #[test]
    fn the_chosen_unofficial_parts_replace_the_zip_beside_the_library() {
        let dir = tempfile::tempdir().unwrap();
        let (complete, chosen) = (dir.path().join("complete.zip"), dir.path().join("mine.zip"));
        write_zip(&complete, &["ldraw/LDConfig.ldr", "ldraw/parts/3001.dat"]);
        write_zip(&dir.path().join("ldrawunf.zip"), &["parts/99.dat"]);
        write_zip(&chosen, &["parts/98.dat"]);
        let c = LibraryChoice { official: Some(complete.clone()), unofficial: Some(chosen.clone()), ..Default::default() };
        assert_eq!(sources(&c), [(RootKind::Official, RootSource::Zip(complete)), (RootKind::Unofficial, RootSource::Zip(chosen))]);
    }

    #[test]
    fn contents_tell_a_library_from_unofficial_parts_and_from_neither() {
        let dir = tempfile::tempdir().unwrap();
        let (complete, unf, other) = (dir.path().join("a.zip"), dir.path().join("b.zip"), dir.path().join("c.zip"));
        write_zip(&complete, &["ldraw/LDConfig.ldr", "ldraw/parts/3001.dat", "ldraw/p/stud.dat"]);
        write_zip(&unf, &["parts/99.dat", "p/x.dat"]);
        write_zip(&other, &["readme.txt"]);
        let got = |p: &Path| contents(&RootSource::Zip(p.into())).unwrap();
        assert_eq!(got(&complete), Contents { ldconfig: true, parts: 1, primitives: 1 });
        assert!(got(&complete).is_official());
        assert!(!got(&unf).is_official() && got(&unf).is_unofficial());
        assert!(!got(&other).is_official() && !got(&other).is_unofficial());
    }

    fn write(dir: &Path, rel: &str, title: &str) {
        let p = dir.join(rel);
        std::fs::create_dir_all(p.parent().unwrap()).unwrap();
        std::fs::write(p, format!("0 {title}\r\n")).unwrap();
    }

    fn with_extra(official: &Path, extra: &[&Path]) -> LibraryChoice {
        LibraryChoice { official: Some(official.into()), extra: extra.iter().map(|p| p.to_path_buf()).collect(), ..Default::default() }
    }

    fn title(lib: &Library, name: &str) -> String {
        lib.load(&name.into()).unwrap().main().unwrap().header.description.to_string()
    }

    #[test]
    fn extra_parts_come_last_and_the_first_folder_wins() {
        let dirs: Vec<_> = (0..4).map(|_| tempfile::tempdir().unwrap()).collect();
        let [library, unofficial, a, b] = [0, 1, 2, 3].map(|i| dirs[i].path());
        fake_library(library);
        write(unofficial, "parts/90.dat", "Unofficial 90");
        write(a, "parts/3648b.dat", "Not the official gear");
        write(a, "parts/90.dat", "Not the unofficial 90");
        write(a, "parts/91.dat", "From a");
        write(b, "parts/91.dat", "From b");
        write(b, "parts/92.dat", "From b");
        let c = LibraryChoice { unofficial: Some(unofficial.into()), ..with_extra(library, &[a, b]) };
        let kinds: Vec<RootKind> = c.config().roots.iter().map(|r| r.kind).collect();
        assert_eq!(kinds, [RootKind::Official, RootKind::Unofficial, RootKind::User, RootKind::User]);
        let lib = Library::open(c.config(), None).unwrap();
        assert_eq!(title(&lib, "3648b.dat"), "Technic Gear 24 Tooth");
        assert_eq!(title(&lib, "90.dat"), "Unofficial 90");
        assert_eq!(title(&lib, "91.dat"), "From a");
        assert_eq!(title(&lib, "92.dat"), "From b");
    }

    #[test]
    fn a_flat_folder_of_dat_files_holds_parts() {
        let (library, flat) = (tempfile::tempdir().unwrap(), tempfile::tempdir().unwrap());
        fake_library(library.path());
        write(flat.path(), "Custom.DAT", "Technic Custom Beam");
        write(flat.path(), "s/customs01.dat", "~Custom Beam Body");
        write(flat.path(), "notes.txt", "Not a part");
        assert_eq!(extra_source(flat.path()), RootSource::Flat(flat.path().into()));
        assert_eq!(contents(&RootSource::Flat(flat.path().into())).unwrap(), Contents { ldconfig: false, parts: 1, primitives: 0 });
        let lib = Library::open(with_extra(library.path(), &[flat.path()]).config(), None).unwrap();
        assert_eq!(lib.entry(&"custom.dat".into()).unwrap().kind, FileKind::Part);
        assert_eq!(lib.entry(&"s/customs01.dat".into()).unwrap().kind, FileKind::Subpart);
        assert_eq!(title(&lib, "custom.dat"), "Technic Custom Beam");
        assert_eq!(title(&lib, "s/customs01.dat"), "~Custom Beam Body");
    }

    #[test]
    fn an_extra_folder_with_the_library_layout_is_read_as_one_and_a_zip_as_a_zip() {
        let dir = tempfile::tempdir().unwrap();
        let (folder, zip) = (dir.path().join("pack"), dir.path().join("pack.zip"));
        write(&folder, "p/x.dat", "Primitive");
        write(&folder, "ignored.dat", "Beside the layout");
        write_zip(&zip, &["parts/99.dat"]);
        assert_eq!(extra_source(&folder), RootSource::Dir(folder.clone()));
        assert_eq!(extra_source(&zip), RootSource::Zip(zip.clone()));
        assert_eq!(contents(&extra_source(&folder)).unwrap(), Contents { ldconfig: false, parts: 0, primitives: 1 });
    }

    #[test]
    fn extra_parts_alone_are_no_library() {
        let extra = tempfile::tempdir().unwrap();
        write(extra.path(), "parts/99.dat", "Extra");
        let c = LibraryChoice { extra: vec![extra.path().into()], ..Default::default() };
        assert_eq!(c.config().roots.is_empty(), discover().roots.is_empty());
    }

    #[test]
    fn an_extra_folder_gone_or_empty_is_passed_over_and_comes_back() {
        let (library, cache, holder) = (tempfile::tempdir().unwrap(), tempfile::tempdir().unwrap(), tempfile::tempdir().unwrap());
        fake_library(library.path());
        let (drive, empty, broken) = (holder.path().join("drive"), holder.path().join("empty"), holder.path().join("broken.zip"));
        std::fs::create_dir(&empty).unwrap();
        std::fs::write(&broken, b"not a zip").unwrap();
        let c = with_extra(library.path(), &[&drive, &empty, &broken]);
        assert_eq!(c.unusable_extras(), [drive.as_path(), empty.as_path(), broken.as_path()]);
        let lib = Library::open(c.config(), Some(cache.path())).unwrap();
        assert!(lib.entry(&"3648b.dat".into()).is_some());
        assert!(lib.entry(&"99.dat".into()).is_none());
        assert!(Library::open(c.config(), Some(cache.path())).unwrap().stats().from_cache);

        write(&drive, "parts/99.dat", "Back again");
        assert_eq!(c.unusable_extras(), [empty.as_path(), broken.as_path()]);
        let lib = Library::open(c.config(), Some(cache.path())).unwrap();
        assert!(!lib.stats().from_cache);
        assert_eq!(title(&lib, "99.dat"), "Back again");
    }

    #[test]
    fn the_index_cache_notices_extra_folders_added_and_removed() {
        let (library, cache, a) = (tempfile::tempdir().unwrap(), tempfile::tempdir().unwrap(), tempfile::tempdir().unwrap());
        fake_library(library.path());
        write(a.path(), "99.dat", "Extra");
        let open = |c: LibraryChoice| Library::open(c.config(), Some(cache.path())).unwrap();
        let without = open(with_extra(library.path(), &[]));
        let with = open(with_extra(library.path(), &[a.path()]));
        assert!(!with.stats().from_cache);
        assert_ne!(with.key(), without.key());
        assert!(with.entry(&"99.dat".into()).is_some());
        let again = open(with_extra(library.path(), &[]));
        assert!(again.stats().from_cache);
        assert!(again.entry(&"99.dat".into()).is_none());
    }

    #[test]
    fn hundreds_of_extra_folders_all_count() {
        let (library, holder) = (tempfile::tempdir().unwrap(), tempfile::tempdir().unwrap());
        fake_library(library.path());
        let folders: Vec<PathBuf> = (0..300).map(|i| holder.path().join(i.to_string())).collect();
        for (i, f) in folders.iter().enumerate() {
            write(f, &format!("x{i}.dat"), &format!("Part {i}"));
        }
        let c = LibraryChoice { official: Some(library.path().into()), extra: folders, ..Default::default() };
        let lib = Library::open(c.config(), None).unwrap();
        assert_eq!(title(&lib, "x299.dat"), "Part 299");
    }
}
