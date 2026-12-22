# S01 — LDraw library and parser (`kb_ldraw`)

## Purpose

Find, index and parse the LDraw library and model files quickly and leniently, and without losing
anything on round-trip. This is the base every other crate builds on.

## Scope

- LDraw file format spec 1.0.x: line types 0–5, `0 FILE`/`0 NOFILE` (MPD), `0 !DATA` (embedded
  textures, kept but not interpreted in v1), `0 BFC ...`, `0 !LDRAW_ORG`, `0 !CATEGORY`,
  `0 !KEYWORDS`, `0 !COLOUR`, `0 !HISTORY`, `0 STEP`, `0 ROTSTEP` (passthrough).
- `!TEXMAP` and `!:` lines are parsed into the AST but ignored by the renderer in v1.
- Library roots, in priority order: official (`parts/`, `p/`, `parts/s/`, `p/48/`, `p/8/`),
  `Unofficial/` and user dirs. Each root is **either a folder or an ldraw.org zip**
  (`complete.zip`, `ldrawunf.zip`), which is read in place without extracting. LDCad works this
  way too. *(As built in P0.)*
- Colours from `LDConfig.ldr`, including `MATERIAL` (CHROME, PEARLESCENT, RUBBER, METAL, GLITTER,
  SPECKLE).

Non-goals: writing library parts, or the LDraw.org part-review workflow.

## Ideas borrowed

- LDCad: a cached part inventory validated by timestamps, so start-up does not rescan
  ([research/ldcad.md](../research/ldcad.md) §5 #32).
- Lenient parsing: keep unknown metas verbatim (needed to round-trip LDCad/LSynth/Studio metas).

## Design

### Types

```rust
pub struct LibraryConfig { pub roots: Vec<LibraryRoot> }          // ordered, first match wins
pub struct LibraryRoot   { pub path: PathBuf, pub kind: RootKind } // Official | Unofficial | User | Studio
pub struct PartName(SmolStr);   // normalized: lowercase, '/' separators, e.g. "s/3648s01.dat"

pub struct PartIndex {           // rkyv-cached
    entries: HashMap<PartName, IndexEntry>,
}
pub struct IndexEntry {
    pub path: PathBuf, pub root: u8,
    pub kind: FileKind,                        // Part | Subpart | Primitive | Primitive48 | Primitive8 | Shortcut | Model
    pub description: SmolStr,                  // first line minus "0 "
    pub category: Option<SmolStr>, pub keywords: SmallVec<[SmolStr; 4]>,
    pub org: Option<OrgHeader>,                // !LDRAW_ORG type + qualifiers (Alias, Physical_Colour, Flexible_Section)
    pub moved_to: Option<PartName>,            // "~Moved to xxx"
    pub mtime: u64, pub size: u64,
}

pub struct LdFile { pub name: PartName, pub header: Header, pub lines: Vec<Line> }
pub enum Line {
    Comment(SmolStr),                          // 0 <text> not recognised
    Meta(Meta),                                // 0 <KEYWORD> ... recognised
    Ref   { color: ColorCode, xform: DMat4Affine, file: PartName, span: Span },  // type 1
    Line  { color: ColorCode, v: [DVec3; 2] },                                    // type 2
    Tri   { color: ColorCode, v: [DVec3; 3] },                                    // type 3
    Quad  { color: ColorCode, v: [DVec3; 4] },                                    // type 4
    CondLine { color: ColorCode, v: [DVec3; 2], ctrl: [DVec3; 2] },               // type 5
    Raw(SmolStr),                              // unparsable line, kept verbatim
}
pub enum Meta {
    Bfc(BfcCmd), Step, RotStep(..), Category(..), Keywords(..), Colour(ColourDef),
    Kinebrick(KinebrickMeta),                            // our own: parsed in kb_model (S13); here: tokens only
    Foreign { tool: SmolStr, tokens: SmolStr },// !LDCAD, !LPUB, !LSYNTH, Studio's, ... verbatim
}
```

- Every `Line` keeps its **original text span** in the file, so unchanged lines are written back
  byte-identical (S13 round-trip guarantee).
- Colours: `ColorCode(u32)`. Codes 16 (main) and 24 (edge) are resolved at bake/instance time.
  Direct colours `0x2RRGGBB` are supported.

### Library discovery

1. Use the config if set. Otherwise probe, in order: env `LDRAWDIR`, then
   `C:\Program Files (x86)\LDraw`, `C:\Program Files\LDraw`, `~/ldraw`, `/usr/share/ldraw`,
   `~/Library/LDraw`. Then Studio's bundled `ldraw` folder, read-only and marked `RootKind::Studio`.
2. If nothing is found, the first-run dialog offers to download `complete.zip` (plus optionally
   `ldrawunf.zip`) from ldraw.org into the app data dir, after asking the user (S14).
3. Library version: parse `models/` or the `LDCfgalt`/`!LDRAW_ORG ... UPDATE yyyy-nn` headers, and
   hash (root path, top-level dir mtimes, file count) to form the **library hash** used by caches.

### Index build

- Walk the roots in parallel (rayon, `jwalk`). Read only the first ~25 lines of each file for
  header fields. Normalize names: lowercase, `\` → `/`, and strip the `parts/` or `p/` prefix to
  match LDraw reference semantics.
- Store as `rkyv`. Warm load: memory-map, validate the root hash, done.
  - **As built (P0):** the index is stored with `postcard` instead
    (`cache/index-v<schema>-<key>.bin`), together with the `LDConfig.ldr` bytes. A warm open of
    37k entries takes about 30 ms, so rkyv isn't needed yet.
  - The cache key is an FNV-1a hash of each root's path plus folder mtimes, or the zip's size and
    mtime. In-place edits to a file that don't change a folder's mtime need `--rebuild`.
  - The search text is built lazily on the first search, which takes about 100 ms for 37k entries.

### Parsing

- A hand-written, zero-copy tokenizer over `&[u8]` (LDraw is ASCII/UTF-8), with no regex.
  Numbers are parsed with `lexical-core` or `fast-float`.
- Tolerant: extra whitespace, tabs, CRLF/LF/CR, trailing garbage, and missing tokens (→ `Raw` +
  diagnostic).
- Reference resolution order (LDraw spec): the current MPD's embedded files, then the model's
  directory, then the library roots (`parts/`, `p/`, `models/`). Missing references become a
  `Missing` placeholder and a diagnostic, never an error.
- `ParsedPartCache`: an LRU of `Arc<LdFile>` keyed by `PartName`, shared across threads.

### API

```rust
impl Library {
    pub fn open(cfg: LibraryConfig, cache_dir: &Path) -> Result<Self>;
    pub fn index(&self) -> &PartIndex;
    pub fn load(&self, name: &PartName) -> Result<Arc<LdFile>, LoadError>;    // cached
    pub fn resolve(&self, from: &LdFile, r: &PartName) -> Resolved;            // embedded/local/library
    pub fn colours(&self) -> &ColourTable;
    pub fn search(&self, q: &Query) -> Vec<&IndexEntry>;                       // used by part bin (S12 §6)
}
pub fn parse_model(bytes: &[u8], origin: &Path) -> (MpdDocument, Vec<Diagnostic>);
pub fn write_model(doc: &MpdDocument) -> String;                               // span-preserving
```

### Search (for the part bin)

- Tokenized, case-insensitive matching over description, number, keywords and category.
- Dimension-agnostic: `1x4`, `1 x 4` and `1 X  4` all match (idea from LDCad).
- `!term` negation.
- Ranking: exact number > number prefix > description token > keyword. The Technic categories get
  a boost from a user "Technic focus" setting, on by default.

## Performance budget

| Op | Budget |
|---|---|
| Index cold (≈ 20k files, SSD) | < 3 s |
| Index warm | < 100 ms |
| Parse a 5k-line model | < 10 ms |
| Resolve + parse all subfiles of a 5k-part Technic model cold | < 1.5 s (parallel) |

## Tests

- Parse the entire official library: 0 panics, and diagnostics counted and snapshotted.
- Byte-identical round-trip (`parse → write`) for every file in the library and in `tests/models`.
- Fuzz the tokenizer (`cargo fuzz`) on random lines.
- Golden test: the colour table matches the `LDConfig.ldr` entries count and values.

## Open questions

- Should unofficial parts be on by default? Proposal: yes, but marked in the UI.
