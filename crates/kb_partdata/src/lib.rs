//! Part metadata for Kinebrick Studio (spec: `docs/specs/S03-part-metadata.md`).
//!
//! Our own data files (RON, in `data/`) describe connectors and mechanical features of LDraw
//! files. Most connectors sit on Technic primitives (`peghole.dat`, `axlehole.dat`, pin halves,
//! `stud.dat`, ...) and reach parts through the normal reference tree; [`PartDataStore::resolve`]
//! walks that tree, transforms inherited entries and merges the pieces of each pin/hole/axle.

pub mod detect;
pub mod flex;
pub mod giveback;
pub mod ldcad;
pub mod motors;
pub mod play;
pub mod power;
mod prints;
mod resolve;
pub mod schema;
pub mod torque;
pub mod underside;
mod validate;

pub use resolve::{Conn, ConnKind, FeatureR, ResolvedPart, air as resolve_air};
pub use schema::*;
pub use underside::{Socket, Surface, Underside};
pub use validate::{Issue, Severity, validate};

use kb_ldraw::{BfcCmd, Document, LdFile, Library, Line, Meta, PartName};
use resolve::{Raw, apply_clear, distinct_sockets, finish, mark_spins, own_entries, transform_conn, transform_feature};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, RwLock};

/// All data files, plus memoized resolutions.
#[derive(Debug, Default)]
pub struct PartDataStore {
    files: HashMap<PartName, PartData>,
    /// The flex families (`flex.ron`), if the data folder has them.
    flex: Option<flex::FlexCatalogue>,
    /// Files that failed to load: (path, message).
    pub errors: Vec<(PathBuf, String)>,
    raw: RwLock<HashMap<PartName, Arc<Raw>>>,
    resolved: RwLock<HashMap<PartName, Arc<ResolvedPart>>>,
    /// Parts whose own file in `data/parts` sets their connectors ([`PartData::fixes_connectors`]):
    /// our hand fixes, which always win over LDCad's data. (A file with only features, like a
    /// motor's output or a gear's teeth, keeps those over LDCad's connectors.)
    hand: std::collections::HashSet<PartName>,
    /// The formed variants a telescope's data names ([`schema::Telescope::formed`]): each one's
    /// part with that data, the telescope's id, and how far end B is slid in it.
    formed: HashMap<PartName, (PartName, smol_str::SmolStr, f64)>,
    /// LDCad's shadow library ([`ldcad`]): see [`PartDataStore::resolve`] for when it is used.
    ldcad: Option<Box<PartDataStore>>,
    /// The folder it was read from (its `parts/` files are the starting point of a give-back).
    ldcad_dir: Option<PathBuf>,
    /// Parts whose connectors came from LDCad's data.
    from_ldcad: RwLock<std::collections::HashSet<PartName>>,
    /// Parts LDCad has no connectors for, with connectors we worked out from their geometry.
    automatic: RwLock<std::collections::HashSet<PartName>>,
    /// Parts with no connectors from anyone, and no anti-studs of LDCad's (a tile: at most
    /// anti-studs from its bounds).
    bare: RwLock<std::collections::HashSet<PartName>>,
    /// Hand-fixed parts that took connectors of LDCad's beside ours, with how many.
    mixed: RwLock<HashMap<PartName, usize>>,
    /// The boxes of plain parts that prints were compared with ([`prints`]).
    plain_boxes: RwLock<HashMap<PartName, Option<(glam::DVec3, glam::DVec3)>>>,
    /// No part's surface is wanted from this store (LDCad's own, asked only for its data).
    no_geometry: bool,
    /// What the LDCad data had that our schema has no place for, by kind.
    pub ldcad_skipped: std::collections::BTreeMap<String, usize>,
}

const MAX_DEPTH: u32 = 32;

/// Parts LDraw renamed recently (the old name now a `~Moved to` alias): our data is under the new
/// name, so a library from before the rename, where the old name is still the full part (an older
/// BrickLink Studio install), takes the data of the part it became.
const RENAMED: &[(&str, &str)] = &[
    ("32198.dat", "32198a.dat"), // Official Update 2026-07
    ("32556.dat", "32556a.dat"), // Official Update 2026-01
];

impl PartDataStore {
    /// Loads every `*.ron` under `dir/p` and `dir/parts`, and `dir/flex.ron` if it exists; and
    /// LDCad's shadow library from `dir/ldcad-shadow` (or the folder `KB_LDCAD_SHADOW` names).
    pub fn load(dir: &Path) -> Self {
        let mut s = Self::default();
        if dir.join("flex.ron").exists() {
            match flex::FlexCatalogue::load(dir) {
                Ok(cat) => s.flex = Some(cat),
                Err(e) => s.errors.push((dir.join("flex.ron"), e)),
            }
        }
        s.read_parts(dir);
        let shadow = std::env::var_os("KB_LDCAD_SHADOW").map_or_else(|| dir.join("ldcad-shadow"), PathBuf::from);
        if shadow.join("parts").is_dir() {
            s = s.with_ldcad(ldcad::load_dir(&shadow));
            s.ldcad_dir = Some(shadow);
        }
        s
    }

    /// Reads every `*.ron` under `dir/p` and `dir/parts` over what the store has (a file replaces
    /// the part's entry).
    fn read_parts(&mut self, dir: &Path) {
        for sub in ["p", "parts"] {
            let root = dir.join(sub);
            let mut stack = vec![root.clone()];
            while let Some(d) = stack.pop() {
                let Ok(rd) = std::fs::read_dir(&d) else { continue };
                for e in rd.flatten() {
                    let p = e.path();
                    if p.is_dir() {
                        stack.push(p);
                    } else if p.extension().is_some_and(|x| x == "ron") {
                        let rel = p.strip_prefix(&root).unwrap_or(&p).with_extension("dat");
                        let key = PartName::new(&rel.to_string_lossy());
                        match std::fs::read_to_string(&p)
                            .map_err(|e| e.to_string())
                            .and_then(|t| ron::from_str::<PartData>(&t).map_err(|e| e.to_string()))
                        {
                            Ok(d) => {
                                if sub == "parts" && d.fixes_connectors() {
                                    self.hand.insert(key.clone());
                                } else {
                                    self.hand.remove(&key);
                                }
                                self.files.insert(key, d);
                            }
                            Err(e) => self.errors.push((p, e)),
                        }
                    }
                }
            }
        }
        self.index_formed();
    }

    /// Indexes the formed variants the telescopes name ([`PartDataStore::formed`]).
    fn index_formed(&mut self) {
        self.formed = self
            .files
            .iter()
            .flat_map(|(name, d)| {
                d.features
                    .iter()
                    .filter_map(|f| match f {
                        Feature::Telescope(t) => Some(t),
                        _ => None,
                    })
                    .flat_map(move |t| {
                        t.formed.iter().map(move |f| (PartName::new(&format!("{}.dat", f.part)), (name.clone(), t.id.clone(), f.slide)))
                    })
            })
            .collect();
    }

    /// Part `name`'s own data, or for a formed variant of a telescope (a cylinder drawn pushed in)
    /// the data of the part it is a variant of.
    pub fn data_for(&self, name: &PartName) -> Option<&PartData> {
        self.get(name).or_else(|| self.formed.get(name).and_then(|(base, _, _)| self.get(base)))
    }

    /// The telescope part `name` is a formed variant of, drawn as `name` draws it.
    fn formed_telescope(&self, name: &PartName) -> Option<FeatureR> {
        let (base, id, slid) = self.formed.get(name)?;
        self.files.get(base)?.features.iter().find_map(|f| match f {
            Feature::Telescope(t) if t.id == *id => Some(resolve::telescope(t, *slid)),
            _ => None,
        })
    }

    /// The same store with the user's own files from `dir/p` and `dir/parts` (the app's AppData
    /// overlay) over the shipped ones: a part with a file there takes it instead.
    pub fn with_overlay(mut self, dir: &Path) -> Self {
        self.read_parts(dir);
        self.resolved.write().expect("poisoned").clear();
        self.raw.write().expect("poisoned").clear();
        self
    }

    /// A store from in-memory entries (tests, tools).
    pub fn from_entries(entries: impl IntoIterator<Item = (PartName, PartData)>) -> Self {
        let mut s = Self { files: entries.into_iter().collect(), ..Default::default() };
        s.index_formed();
        s
    }

    /// The same store with LDCad's shadow library: see [`PartDataStore::resolve`] for when a part
    /// takes LDCad's connectors (resolved among LDCad's own files, so its includes and clears hold).
    pub fn with_ldcad(mut self, shadow: ldcad::Shadow) -> Self {
        self.ldcad_skipped = shadow.skipped;
        self.errors.extend(shadow.errors);
        let mut inner = Self::from_entries(shadow.files);
        inner.no_geometry = true;
        self.ldcad = Some(Box::new(inner));
        self.resolved.write().expect("poisoned").clear();
        self
    }

    /// The same store without LDCad's data (the app's setting is off).
    pub fn without_ldcad(mut self) -> Self {
        self.ldcad = None;
        self.ldcad_dir = None;
        self.ldcad_skipped.clear();
        self.resolved.write().expect("poisoned").clear();
        self.from_ldcad.write().expect("poisoned").clear();
        self.automatic.write().expect("poisoned").clear();
        self.bare.write().expect("poisoned").clear();
        self.mixed.write().expect("poisoned").clear();
        self
    }

    /// The same store with these parts counted as hand fixes (tests, tools).
    pub fn with_hand(mut self, names: impl IntoIterator<Item = PartName>) -> Self {
        self.hand.extend(names);
        self.resolved.write().expect("poisoned").clear();
        self
    }

    /// LDCad's data, when loaded.
    pub fn ldcad(&self) -> Option<&PartDataStore> {
        self.ldcad.as_deref()
    }

    /// The folder LDCad's data was read from.
    pub fn ldcad_dir(&self) -> Option<&Path> {
        self.ldcad_dir.as_deref()
    }

    /// Our hand fixes: the parts whose file in `data/parts` sets their connectors, sorted.
    pub fn hand_fixes(&self) -> Vec<PartName> {
        let mut v: Vec<_> = self.hand.iter().cloned().collect();
        v.sort_by(|a, b| a.as_str().cmp(b.as_str()));
        v
    }

    /// The name `name`'s data file is under: its own, or for a part LDraw renamed whose old file
    /// in this library is still the whole part (see [`RENAMED`]), the new name's.
    fn record_name(&self, lib: &Library, name: &PartName) -> PartName {
        if self.files.contains_key(name) {
            return name.clone();
        }
        let renamed = RENAMED.iter().find(|(old, _)| name.as_str().eq_ignore_ascii_case(old));
        match renamed {
            Some((_, new)) if lib.entry(name).is_some_and(|e| e.moved_to.is_none()) => PartName::new(new),
            _ => name.clone(),
        }
    }

    /// Whether `name` (or the part a `~Moved to` alias points to) has a hand fix.
    fn hand_fixed(&self, lib: &Library, name: &PartName, depth: u32) -> bool {
        if self.hand.contains(&self.record_name(lib, name)) {
            return true;
        }
        let Some(target) = lib.entry(name).and_then(|e| e.moved_to.clone()) else { return false };
        depth < MAX_DEPTH && self.hand_fixed(lib, &target, depth + 1)
    }

    /// Whether this store has a file for `name` itself (or the part a `~Moved to` alias points to).
    fn has_own_file(&self, lib: &Library, name: &PartName, depth: u32) -> bool {
        if self.files.contains_key(&self.record_name(lib, name)) {
            return true;
        }
        let Some(target) = lib.entry(name).and_then(|e| e.moved_to.clone()) else { return false };
        depth < MAX_DEPTH && self.has_own_file(lib, &target, depth + 1)
    }

    /// LDCad's resolution of `name`, when it is the one to use: whenever it has connectors,
    /// from a file for the part or through what the part references, except for a part with a
    /// hand fix (in `data/parts`, or `draft`: one being written in the connector editor), and
    /// for a chain or tread link without a file of its own: `data/flex.ron` joins it to its
    /// neighbours, and LDCad's pins and holders would hinge each link to the next as well.
    pub fn ldcad_for(&self, lib: &Library, name: &PartName, draft: bool) -> Option<Arc<ResolvedPart>> {
        let l = self.ldcad.as_deref()?;
        if draft || self.hand_fixed(lib, name, 0) || (self.link(lib, name, 0).is_some() && !l.has_own_file(lib, name, 0)) {
            return None;
        }
        let alt = l.resolve(lib, name);
        (!alt.conns.is_empty()).then_some(alt)
    }

    /// Whether LDCad's data says anything about `name`: connectors or anti-studs, from a shadow
    /// of the part or of anything it references.
    pub fn ldcad_covers(&self, lib: &Library, name: &PartName) -> bool {
        self.ldcad_anti_studs(lib, name) || self.ldcad.as_deref().is_some_and(|l| !l.resolve(lib, name).conns.is_empty())
    }

    fn ldcad_anti_studs(&self, lib: &Library, name: &PartName) -> bool {
        self.ldcad.as_deref().is_some_and(|l| l.raw(lib, name, 0).anti_studs)
    }

    /// The hand fix's file for `name` (or for the part a `~Moved to` alias points to).
    fn hand_file(&self, lib: &Library, name: &PartName, depth: u32) -> Option<&PartData> {
        let own = self.record_name(lib, name);
        if self.hand.contains(&own) {
            return self.files.get(&own);
        }
        let target = lib.entry(name)?.moved_to.clone()?;
        (depth < MAX_DEPTH).then(|| self.hand_file(lib, &target, depth + 1)).flatten()
    }

    /// For a hand-fixed part, LDCad's connectors to add beside ours (`ours`): the ones ours
    /// neither covers nor overlaps on the same line (see [`giveback`] for the matching). None
    /// when the hand fix clears everything it inherits or splits the part into its pieces: then
    /// its connectors are all there is.
    pub fn ldcad_extras(&self, lib: &Library, name: &PartName, own: Option<&PartData>, ours: &[Conn]) -> Vec<Conn> {
        let Some(l) = self.ldcad.as_deref() else { return Vec::new() };
        let Some(d) = own.or_else(|| self.hand_file(lib, name, 0)) else { return Vec::new() };
        if d.clear == Clear::All || d.assembly {
            return Vec::new();
        }
        let bar = |c: &Conn| matches!(&c.kind, ConnKind::Cyl { sections, .. } if sections.iter().all(|s| s.radius <= 5.0));
        // Wider than a Technic counterbore: LDCad's snapping aids (a bevel gear's hub, a round
        // plate's body), not connections we model.
        let wide = |c: &Conn| matches!(&c.kind, ConnKind::Cyl { sections, .. } if sections.iter().any(|s| s.radius > 8.5));
        l.resolve(lib, name)
            .conns
            .iter()
            .filter(|t| !wide(t))
            .filter(|t| !giveback::covered(t, ours))
            .filter(|t| !ours.iter().any(|o| bar(o) == bar(t) && (giveback::overlaps(o, t) || giveback::overlaps(t, o))))
            .cloned()
            .collect()
    }

    /// How many of LDCad's connectors a hand-fixed part took beside ours (after
    /// [`PartDataStore::resolve`]).
    pub fn mixed_from_ldcad(&self, name: &PartName) -> usize {
        self.mixed.read().expect("poisoned").get(name).copied().unwrap_or(0)
    }

    /// Whether `name`'s connectors are worked out from its geometry, LDCad having none for it
    /// and no hand fix (after [`PartDataStore::resolve`]): they may be wrong, so the app warns.
    pub fn is_automatic(&self, name: &PartName) -> bool {
        self.automatic.read().expect("poisoned").contains(name)
    }

    /// Whether `name` has no connectors from LDCad, a hand fix or our inference, and no anti-studs
    /// of LDCad's (after [`PartDataStore::resolve`]).
    pub fn is_bare(&self, name: &PartName) -> bool {
        self.bare.read().expect("poisoned").contains(name)
    }

    /// Whether `name`'s connectors come from LDCad's data (after [`PartDataStore::resolve`]).
    pub fn is_from_ldcad(&self, name: &PartName) -> bool {
        self.from_ldcad.read().expect("poisoned").contains(name)
    }

    /// The same store with these flex families (tests, tools).
    pub fn with_flex(mut self, cat: flex::FlexCatalogue) -> Self {
        self.flex = Some(cat);
        self
    }

    pub fn flex(&self) -> Option<&flex::FlexCatalogue> {
        self.flex.as_ref()
    }

    pub fn get(&self, name: &PartName) -> Option<&PartData> {
        self.files.get(name)
    }

    /// True if `name`'s own data marks it as an assembly to split into its pieces.
    pub fn is_assembly(&self, name: &PartName) -> bool {
        self.files.get(name).is_some_and(|d| d.assembly)
    }

    /// The ball data of `name`, if it is a ball part.
    pub fn ball(&self, name: &PartName) -> Option<BallData> {
        self.files.get(name).and_then(|d| d.ball)
    }

    /// Every ball part with data, by name.
    pub fn balls(&self) -> Vec<(PartName, BallData)> {
        let mut v: Vec<_> = self.files.iter().filter_map(|(n, d)| d.ball.map(|b| (n.clone(), b))).collect();
        v.sort_by(|a, b| a.0.as_str().cmp(b.0.as_str()));
        v
    }

    pub fn files(&self) -> impl Iterator<Item = (&PartName, &PartData)> {
        self.files.iter()
    }

    pub fn len(&self) -> usize {
        self.files.len()
    }

    pub fn is_empty(&self) -> bool {
        self.files.is_empty()
    }

    /// Resolved connectors and features of a library part, in its own frame.
    pub fn resolve(&self, lib: &Library, name: &PartName) -> Arc<ResolvedPart> {
        if let Some(r) = self.resolved.read().expect("poisoned").get(name) {
            return r.clone();
        }
        if let Some(plain) = self.plain_of(lib, name) {
            let r = self.resolve(lib, &plain);
            for set in [&self.from_ldcad, &self.automatic, &self.bare] {
                let mut set = set.write().expect("poisoned");
                if set.contains(&plain) {
                    set.insert(name.clone());
                }
            }
            self.resolved.write().expect("poisoned").insert(name.clone(), r.clone());
            return r;
        }
        let mut r = finish(&self.raw(lib, name, 0));
        r.takes_studs = self.takes_studs(lib, name, 0);
        r.link = self.link(lib, name, 0);
        let ours_empty = r.conns.is_empty();
        if let Some(alt) = self.ldcad_for(lib, name, false) {
            let ours = std::mem::replace(&mut r.conns, alt.conns.clone());
            carry_friction(&ours, &mut r.conns);
            // Train track ends and rail wheels come from our data only (on shared subparts, like
            // `data/parts/s/2867as05.ron` and `s/2879s01.ron`; LDCad's track snaps are
            // `SNAP_GEN`s we leave out): they stay.
            r.conns.extend(ours.into_iter().filter(|c| c.group.as_deref().is_some_and(ldcad::is_ours_only_group)));
            r.dropped += alt.dropped;
            mark_spins(&mut r.conns, &r.features);
            if ours_empty {
                // Without connectors of its own the part took studs (the default for a part
                // without Technic connectors); LDCad's clips and bars must not take that away.
                r.takes_studs.get_or_insert(true);
            }
            self.from_ldcad.write().expect("poisoned").insert(name.clone());
        } else if self.hand_fixed(lib, name, 0) {
            let extras = self.ldcad_extras(lib, name, None, &r.conns);
            if !extras.is_empty() {
                self.mixed.write().expect("poisoned").insert(name.clone(), extras.len());
                r.conns.extend(extras);
                mark_spins(&mut r.conns, &r.features);
            }
        } else if self.ldcad.is_some() && r.link.is_none() {
            if !ours_empty {
                self.automatic.write().expect("poisoned").insert(name.clone());
            } else if !self.ldcad_anti_studs(lib, name) {
                self.bare.write().expect("poisoned").insert(name.clone());
            }
        }
        self.underside(lib, name, &mut r);
        let r = Arc::new(r);
        self.resolved.write().expect("poisoned").insert(name.clone(), r.clone());
        r
    }

    /// Where studs go into `name`: the sockets its data declares (ours, else LDCad's, which a
    /// hand fix or a chain or tread link keeps out, as for its connectors) and, for a part that
    /// takes studs, its surface, for what the data does not say.
    fn underside(&self, lib: &Library, name: &PartName, r: &mut ResolvedPart) {
        let fixed = self.hand_fixed(lib, name, 0) || r.link.is_some();
        if r.under.sockets.is_empty()
            && !fixed
            && let Some(l) = self.ldcad.as_deref()
        {
            r.under.sockets = distinct_sockets(&l.raw(lib, name, 0));
        }
        if self.no_geometry || !r.takes_studs() {
            return;
        }
        r.under.surface = Surface::of_part(lib, name).map(Arc::new);
        // Duplo's studs are twice the size: nothing is learnt from where these would go.
        let duplo = lib.entry(name).is_some_and(|e| e.description.trim_start_matches(['~', '_', '=']).starts_with("Duplo"));
        r.under.check = !fixed && !duplo;
    }

    /// The part's own `takes_studs`, or for a `~Moved to` alias without data the setting of the
    /// part it points to.
    fn takes_studs(&self, lib: &Library, name: &PartName, depth: u32) -> Option<bool> {
        if let Some(d) = self.files.get(&self.record_name(lib, name)) {
            return d.takes_studs;
        }
        let target = lib.entry(name)?.moved_to.clone()?;
        (depth < MAX_DEPTH).then(|| self.takes_studs(lib, &target, depth + 1)).flatten()
    }

    /// The link entry of `name` (or of the part a `~Moved to` alias points to).
    fn link(&self, lib: &Library, name: &PartName, depth: u32) -> Option<flex::LinkR> {
        let cat = self.flex.as_ref()?;
        if let Some((f, l)) = cat.link(name) {
            return Some(flex::LinkR::new(f, l));
        }
        let target = lib.entry(name)?.moved_to.clone()?;
        (depth < MAX_DEPTH).then(|| self.link(lib, &target, depth + 1)).flatten()
    }

    /// `name` resolved with `own` in place of its data file (`None`: as if it had none), not
    /// remembered: what the connector editor shows while a file is being changed.
    pub fn resolve_with(&self, lib: &Library, name: &PartName, own: Option<&PartData>) -> ResolvedPart {
        let mut r = finish(&self.raw_with(lib, name, 0, own));
        r.takes_studs = own.and_then(|d| d.takes_studs);
        r.link = self.link(lib, name, 0);
        self.underside(lib, name, &mut r);
        r
    }

    /// Resolved connectors and features of a file inside a model (a part bundled with it), worked
    /// out from what it references like a library part with no data of its own. Not remembered:
    /// the name of such a file means something else in another model. References resolve as
    /// baking does: the document's own files first, then the library.
    pub fn resolve_file(&self, lib: &Library, doc: &Document, file: &LdFile) -> ResolvedPart {
        let mut r = finish(&self.raw_file(lib, doc, file, 0, &mut HashMap::new()));
        if !self.no_geometry && r.takes_studs() {
            r.under.surface = Some(Arc::new(Surface::of_file(lib, doc, file)));
            r.under.check = true;
        }
        r
    }

    fn raw_file(&self, lib: &Library, doc: &Document, file: &LdFile, depth: u32, seen: &mut HashMap<PartName, Arc<Raw>>) -> Raw {
        let mut raw = Raw::default();
        inherit(&mut raw, file, |child| {
            if let Some(known) = seen.get(child) {
                return known.clone();
            }
            let Some(sub) = doc.embedded(child).filter(|_| depth < MAX_DEPTH) else { return self.raw(lib, child, depth + 1) };
            seen.insert(child.clone(), Arc::default()); // a file referencing itself adds nothing
            let r = Arc::new(self.raw_file(lib, doc, sub, depth + 1, seen));
            seen.insert(child.clone(), r.clone());
            r
        });
        raw
    }

    fn raw(&self, lib: &Library, name: &PartName, depth: u32) -> Arc<Raw> {
        if let Some(r) = self.raw.read().expect("poisoned").get(name) {
            return r.clone();
        }
        let mut raw = self.raw_with(lib, name, depth, self.files.get(&self.record_name(lib, name)));
        if !raw.features.iter().any(|f| matches!(f, FeatureR::Telescope { .. }))
            && let Some(t) = self.formed_telescope(name)
        {
            raw.features.push(t);
        }
        let raw = Arc::new(raw);
        self.raw.write().expect("poisoned").insert(name.clone(), raw.clone());
        raw
    }

    /// What `name` gives: what the files it references give, then its own `data`.
    fn raw_with(&self, lib: &Library, name: &PartName, depth: u32, data: Option<&PartData>) -> Raw {
        let mut raw = Raw::default();
        let clear_all = data.is_some_and(|d| d.clear == Clear::All);
        if !clear_all
            && depth < MAX_DEPTH
            && let Ok(doc) = lib.load(name)
            && let Some(file) = doc.main()
        {
            inherit(&mut raw, file, |child| self.raw(lib, child, depth + 1));
        }
        if let Some(d) = data {
            apply_clear(&mut raw, &d.clear);
            raw.anti_studs |= d.anti_studs;
            let own = own_entries(d);
            raw.sockets.extend(own.sockets);
            raw.conns.extend(own.conns);
            raw.features.extend(own.features);
        }
        raw
    }
}

/// LDCad's data has no friction: a cylinder of LDCad's takes it from one of ours of the same
/// gender on the same line that overlaps it (friction pins and axles).
fn inherit(raw: &mut Raw, file: &LdFile, mut sub: impl FnMut(&PartName) -> Arc<Raw>) {
    let mut invert_next = false;
    for e in &file.lines {
        match &e.line {
            Line::Meta(Meta::Bfc(BfcCmd::InvertNext)) => invert_next = true,
            Line::Ref { xform, file: child, .. } => {
                let inv = std::mem::take(&mut invert_next);
                let sub = sub(child);
                for rc in &sub.conns {
                    match transform_conn(rc, xform, inv) {
                        Some(t) => raw.conns.push(t),
                        None => raw.dropped += 1,
                    }
                }
                raw.features.extend(sub.features.iter().map(|f| transform_feature(f, xform)));
                raw.dropped += sub.dropped;
                raw.anti_studs |= sub.anti_studs;
                raw.sockets.extend(sub.sockets.iter().map(|(id, s)| (id.clone(), s.placed(xform))));
            }
            _ => {}
        }
    }
}

fn carry_friction(ours: &[Conn], theirs: &mut [Conn]) {
    for t in theirs.iter_mut() {
        let (t_origin, t_axis, t_len) = (t.origin, t.axis, t.length());
        let ConnKind::Cyl { gender, friction, .. } = &mut t.kind else { continue };
        *friction |= ours.iter().any(|o| {
            let ConnKind::Cyl { gender: g, friction: true, .. } = &o.kind else { return false };
            if g != gender || o.axis.dot(t_axis).abs() < 0.999 || (o.origin - t_origin).reject_from(t_axis).length() > 0.5 {
                return false;
            }
            let u0 = (o.origin - t_origin).dot(t_axis);
            let u1 = u0 + o.axis.dot(t_axis) * o.length();
            u0.max(u1) > 0.5 && u0.min(u1) < t_len - 0.5
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DVec3;
    use kb_ldraw::{LibraryConfig, LibraryRoot, RootKind, RootSource};

    fn lib(files: &[(&str, &str)]) -> (tempfile::TempDir, Library) {
        let dir = tempfile::tempdir().unwrap();
        for (rel, text) in files {
            let p = dir.path().join(rel);
            std::fs::create_dir_all(p.parent().unwrap()).unwrap();
            std::fs::write(p, text).unwrap();
        }
        let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Dir(dir.path().into()), kind: RootKind::Official }] };
        let l = Library::open(cfg, None).unwrap();
        (dir, l)
    }

    fn data(text: &str) -> PartData {
        ron::from_str(text).unwrap()
    }

    #[test]
    fn a_renamed_part_in_an_older_library_takes_the_new_names_data() {
        let gear = "(schema: 1, features: [Gear((id: \"gear\", teeth: 20, kind: Bevel, center: (0, 0, 0), axis: (0, 0, 1), pitch_radius: 23.7, face_width: 5))])";
        let store = || PartDataStore::from_entries([(PartName::new("32198a.dat"), data(gear))]);
        let gears = |l: &Library, s: &PartDataStore| {
            s.resolve(l, &PartName::new("32198.dat")).features.iter().filter(|f| matches!(f, FeatureR::Gear { .. })).count()
        };
        // Before Official Update 2026-07: 32198 is the gear itself.
        let (_d, old) = lib(&[("parts/32198.dat", "0 Technic Gear 20 Tooth Bevel\n")]);
        assert_eq!(gears(&old, &store()), 1);
        // Since: an alias of 32198a, which it inherits once.
        let (_d, new) = lib(&[
            ("parts/32198.dat", "0 ~Moved to 32198a\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 32198a.dat\n"),
            ("parts/32198a.dat", "0 Technic Gear 20 Tooth Bevel with Two Axlehole Slots\n"),
        ]);
        assert_eq!(gears(&new, &store()), 1);
    }

    #[test]
    fn plugs_fit_the_ways_the_real_ones_do() {
        let socket = |text: &str| {
            let d = data(text);
            let Some(Feature::Electric(e)) = d.features.into_iter().find(|f| matches!(f, Feature::Electric(_))) else {
                panic!("no socket")
            };
            e.sockets.into_iter().next().unwrap()
        };
        // The speed regulator: three ways of four, not with the wire towards the dial (way 0).
        for text in [include_str!("../../../data/parts/2869c01.ron"), include_str!("../../../data/parts/2869c02.ron")] {
            let s = socket(text);
            assert_eq!((s.turns, s.blocked.as_slice()), (4, &[0][..]));
        }
        // A PF plug stacks on a PF plug one way only.
        for text in [include_str!("../../../data/parts/58124c01.ron"), include_str!("../../../data/parts/58124c02.ron")] {
            assert_eq!(socket(text).turns, 1);
        }
    }

    #[test]
    fn an_overlay_file_replaces_the_shipped_one() {
        let write = |dir: &Path, rel: &str, text: &str| {
            let p = dir.join(rel);
            std::fs::create_dir_all(p.parent().unwrap()).unwrap();
            std::fs::write(p, text).unwrap();
        };
        let (shipped, user) = (tempfile::tempdir().unwrap(), tempfile::tempdir().unwrap());
        write(shipped.path(), "parts/a.ron", "(schema: 1, takes_studs: Some(false))");
        write(shipped.path(), "parts/b.ron", "(schema: 1, takes_studs: Some(false))");
        write(user.path(), "parts/a.ron", "(schema: 1, takes_studs: Some(true))");
        let s = PartDataStore::load(shipped.path()).with_overlay(user.path());
        assert_eq!(s.get(&PartName::new("a.dat")).unwrap().takes_studs, Some(true));
        assert_eq!(s.get(&PartName::new("b.dat")).unwrap().takes_studs, Some(false));
    }

    #[test]
    fn inherits_merges_scales_and_flips_gender_by_winding() {
        let (_d, l) = lib(&[
            ("p/peghole.dat", "0 Peg Hole End\n"),
            ("p/axlehol8.dat", "0 Technic Axle Perimeter\n"),
            // A 1-stud beam: two peg hole ends facing inward along Y.
            ("parts/beam1.dat", "0 Beam\n1 16 0 -10 0 1 0 0 0 1 0 0 0 1 peghole.dat\n1 16 0 10 0 1 0 0 0 -1 0 0 0 1 peghole.dat\n"),
            // A 3L axle along X: perimeter scaled by 60 (outward = shaft).
            ("parts/axle3.dat", "0 Axle 3\n1 16 30 0 0 0 -60 0 1 0 0 0 0 1 axlehol8.dat\n"),
            // The same perimeter drawn inverted is an axle hole.
            ("parts/hole.dat", "0 Hole\n0 BFC INVERTNEXT\n1 16 0 0 0 1 0 0 0 20 0 0 0 1 axlehol8.dat\n"),
            // Mirrored (negative determinant, like 32209): BFC compensates, still a shaft.
            ("parts/mirrored.dat", "0 Mirrored\n1 16 -27 0 0 0 77.5 0 1 0 0 0 0 1 axlehol8.dat\n"),
        ]);
        let store = PartDataStore::from_entries([
            (
                PartName::new("peghole.dat"),
                data(
                    "(schema: 1, connectors: [(id: \"peg\", shape: Cyl(gender: Female, sections: [(kind: Round, radius: 8, length: 2), (kind: Round, radius: 6, length: 8)]))])",
                ),
            ),
            (
                PartName::new("axlehol8.dat"),
                data(
                    "(schema: 1, connectors: [(id: \"axle\", shape: Cyl(gender: Male, sections: [(kind: Axle, radius: 6, length: 1)]), scale: AxisOnly, gender_by_winding: true)])",
                ),
            ),
        ]);
        let beam = store.resolve(&l, &"beam1.dat".into());
        assert_eq!(beam.conns.len(), 1);
        assert_eq!(beam.conns[0].length(), 20.0);
        assert_eq!(beam.conns[0].gender(), Gender::Female);

        let axle = store.resolve(&l, &"axle3.dat".into());
        assert_eq!(axle.conns.len(), 1);
        assert!((axle.conns[0].length() - 60.0).abs() < 1e-9);
        assert_eq!(axle.conns[0].gender(), Gender::Male);
        assert!(axle.conns[0].axis.dot(DVec3::X).abs() > 0.999);

        let hole = store.resolve(&l, &"hole.dat".into());
        assert_eq!(hole.conns[0].gender(), Gender::Female);

        let mirrored = store.resolve(&l, &"mirrored.dat".into());
        assert_eq!(mirrored.conns[0].gender(), Gender::Male, "a mirrored axle surface still faces outward");
    }

    #[test]
    fn a_formed_variant_takes_its_telescope_slid() {
        let (_d, l) = lib(&[
            (
                "parts/shock-f1.dat",
                "0 Shock (Extended)
1 16 0 0 0 1 0 0 0 1 0 0 0 1 cyl.dat
1 16 0 100 0 1 0 0 0 1 0 0 0 1 rod.dat
",
            ),
            (
                "parts/shock-f2.dat",
                "0 Shock (Compressed)
1 16 0 0 0 1 0 0 0 1 0 0 0 1 cyl.dat
1 16 0 80 0 1 0 0 0 1 0 0 0 1 rod.dat
",
            ),
            (
                "parts/cyl.dat",
                "0 Cylinder
",
            ),
            (
                "parts/rod.dat",
                "0 Rod
",
            ),
        ]);
        let store = PartDataStore::from_entries([(
            PartName::new("shock-f1.dat"),
            data(
                "(schema: 1, features: [Telescope((id: \"shock\", a: (0, 0, 0), b: (0, 100, 0), pin: (0, 0, 1), min: 80, max: 100, rest: 100, pieces: [(part: \"cyl\", colour: 16, at: (0, 0, 0), follows: A), (part: \"rod\", colour: 16, at: (0, 100, 0), follows: B)], formed: [(part: \"shock-f2\", slide: -20)]))])",
            ),
        )]);
        let slid = |name: &str| {
            store.resolve(&l, &name.into()).features.iter().find_map(|f| match f {
                FeatureR::Telescope { slid, springs, b, .. } => Some((*slid, *springs, *b)),
                _ => None,
            })
        };
        // The same ends at rest; the compressed one is drawn 20 in, and neither has a spring.
        assert_eq!(slid("shock-f1.dat"), Some((0.0, false, DVec3::new(0.0, 100.0, 0.0))));
        assert_eq!(slid("shock-f2.dat"), Some((-20.0, false, DVec3::new(0.0, 100.0, 0.0))));
        assert_eq!(slid("cyl.dat"), None);
        // validate-data checks the variant's own lines too: there the rod is 20 in.
        let d = store.get(&"shock-f1.dat".into()).unwrap().clone();
        let errors = |d: &PartData| {
            crate::validate(&"shock-f1.dat".into(), d, Some(&l))
                .into_iter()
                .filter(|i| i.severity == Severity::Error)
                .map(|i| i.message)
                .collect::<Vec<_>>()
        };
        assert_eq!(errors(&d), Vec::<String>::new());
        let mut wrong = d.clone();
        let Feature::Telescope(t) = &mut wrong.features[0] else { unreachable!() };
        t.formed[0].slide = -30.0;
        let e = errors(&wrong);
        assert!(e.len() == 2 && e[0].contains("70 apart, out of the stroke") && e[1].contains("(as shock-f2): no line rod"), "{e:?}");
    }

    #[test]
    fn hand_fixes_then_ldcad_then_inference() {
        let (_d, l) = lib(&[
            ("p/peghole.dat", "0 Peg Hole End\n"),
            // Three parts drawn the same way: one hole.
            ("parts/plain.dat", "0 A\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 peghole.dat\n"),
            ("parts/inldcad.dat", "0 B\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 peghole.dat\n"),
            ("parts/fixed.dat", "0 C\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 peghole.dat\n"),
            ("parts/alias.dat", "0 ~Moved to inldcad\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 inldcad.dat\n"),
            ("parts/s/sub.dat", "0 ~Sub\n"),
            ("parts/tile.dat", "0 E\n"),
            ("parts/s/under.dat", "0 ~Under\n"),
            ("parts/covered.dat", "0 F\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 s\\under.dat\n"),
            ("parts/viasub.dat", "0 D\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 peghole.dat\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 s\\sub.dat\n"),
        ]);
        let hole = "(schema: 1, connectors: [(id: \"peg\", shape: Cyl(gender: Female, sections: [(kind: Round, radius: 6, length: 20)]))])";
        let stud = "(schema: 1, connectors: [(id: \"own\", shape: Stud(height: 4))])";
        let ball = "0 !LDCAD SNAP_SPH [gender=M] [radius=8]\n";
        // On the line of our hole (a different length): left out of the mix.
        let hole_too = "0 !LDCAD SNAP_CYL [gender=F] [caps=none] [secs=R 6 12] [pos=0 0 0] [ori=1 0 0 0 -1 0 0 0 1]\n";
        let store = PartDataStore::from_entries([(PartName::new("peghole.dat"), data(hole)), (PartName::new("fixed.dat"), data(stud))])
            .with_hand([PartName::new("fixed.dat")])
            .with_ldcad(ldcad::convert([
                (PartName::new("inldcad.dat"), ball.to_string()),
                (PartName::new("s\\sub.dat"), ball.to_string()),
                (PartName::new("s\\under.dat"), "0 !LDCAD SNAP_CYL [gender=F] [secs=R 6 4]\n".to_string()),
                (PartName::new("fixed.dat"), format!("{ball}{hole_too}")),
            ]));
        let kinds = |n: &str| store.resolve(&l, &n.into()).conns.iter().map(|c| c.kind.clone()).collect::<Vec<_>>();
        // Nothing of LDCad's: our inference, marked as such.
        assert!(matches!(kinds("plain.dat")[..], [ConnKind::Cyl { .. }]));
        assert!(store.is_automatic(&"plain.dat".into()));
        // No connectors from anyone: bare, not automatic.
        assert!(kinds("tile.dat").is_empty());
        assert!(store.is_bare(&"tile.dat".into()) && !store.is_automatic(&"tile.dat".into()));
        assert!(!store.is_bare(&"plain.dat".into()));
        assert!(!store.ldcad_covers(&l, &"tile.dat".into()));
        // Anti-studs on a subpart's shadow: LDCad covers the part, though it has no connectors.
        assert!(kinds("covered.dat").is_empty());
        assert!(store.ldcad_covers(&l, &"covered.dat".into()) && !store.is_bare(&"covered.dat".into()));
        // LDCad has a file for the part: LDCad's, over our inference (also through an alias).
        assert!(matches!(kinds("inldcad.dat")[..], [ConnKind::Ball { .. }]));
        assert!(matches!(kinds("alias.dat")[..], [ConnKind::Ball { .. }]));
        assert!(store.is_from_ldcad(&"inldcad.dat".into()));
        assert!(!store.is_automatic(&"inldcad.dat".into()));
        // LDCad has a file for a subpart only: LDCad's too, not our inference beside it.
        assert!(matches!(kinds("viasub.dat")[..], [ConnKind::Ball { .. }]));
        assert!(store.is_from_ldcad(&"viasub.dat".into()));
        // A hand fix wins over LDCad's file, and takes LDCad's connectors it neither covers nor
        // overlaps: the ball, not the second hole on our hole's line.
        assert!(matches!(kinds("fixed.dat")[..], [ConnKind::Cyl { .. }, ConnKind::Stud { .. }, ConnKind::Ball { .. }]));
        assert_eq!(store.mixed_from_ldcad(&"fixed.dat".into()), 1);
        assert!(!store.is_automatic(&"fixed.dat".into()));
        // Without LDCad's data, our inference again.
        let store = store.without_ldcad();
        assert!(matches!(store.resolve(&l, &"inldcad.dat".into()).conns[0].kind, ConnKind::Cyl { .. }));
        assert!(!store.is_automatic(&"inldcad.dat".into()), "the user turned LDCad's data off: nothing to warn about");
    }

    #[test]
    fn track_ends_stay_beside_ldcad_data() {
        // A track whose studs come from LDCad, with our ends on its end subpart (both ends). The
        // peg is off the middle, as in our data: the two ends' pegs are on lines of their own.
        let (_d, l) = lib(&[
            ("parts/s/end.dat", "0 ~End\n"),
            ("parts/track.dat", "0 Track\n1 16 -160 0 0 1 0 0 0 1 0 0 0 1 s\\end.dat\n1 16 160 0 0 -1 0 0 0 1 0 0 0 -1 s\\end.dat\n"),
        ]);
        let end = "(schema: 1, connectors: [(id: \"peg\", pos: (0, 0, -20), axis: (-1, 0, 0), group: Some(\"traintrk\"), shape: Cyl(gender: Male, sections: [(kind: Axle, radius: 30, length: 4)]))])";
        let store = PartDataStore::from_entries([(PartName::new("s\\end.dat"), data(end))])
            .with_ldcad(ldcad::convert([(PartName::new("track.dat"), "0 !LDCAD SNAP_SPH [gender=M] [radius=8]\n".to_string())]));
        let r = store.resolve(&l, &"track.dat".into());
        assert!(store.is_from_ldcad(&"track.dat".into()));
        assert!(matches!(r.conns[0].kind, ConnKind::Ball { .. }), "LDCad's");
        let ends: Vec<_> = r.conns.iter().filter(|c| c.group.as_deref() == Some("traintrk")).collect();
        assert_eq!(ends.len(), 2, "both ends, ours");
        assert!(ends.iter().all(|c| c.origin.x.abs() == 160.0 && c.axis.x * c.origin.x > 0.0), "each pointing out of its end");
    }

    #[test]
    fn unscalable_connectors_are_dropped_and_clear_all_works() {
        let (_d, l) = lib(&[
            ("p/peghole.dat", "0 Peg Hole End\n"),
            ("parts/stretched.dat", "0 X\n1 16 0 0 0 2 0 0 0 1 0 0 0 2 peghole.dat\n"),
            ("parts/cleared.dat", "0 Y\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 peghole.dat\n"),
        ]);
        let store = PartDataStore::from_entries([
            (
                PartName::new("peghole.dat"),
                data(
                    "(schema: 1, connectors: [(id: \"peg\", shape: Cyl(gender: Female, sections: [(kind: Round, radius: 6, length: 10)]))])",
                ),
            ),
            (PartName::new("cleared.dat"), data("(schema: 1, clear: All, connectors: [(id: \"own\", shape: Stud(height: 4))])")),
        ]);
        let s = store.resolve(&l, &"stretched.dat".into());
        assert!(s.conns.is_empty());
        assert_eq!(s.dropped, 1);
        let c = store.resolve(&l, &"cleared.dat".into());
        assert_eq!(c.conns.len(), 1);
        assert_eq!(c.conns[0].id, "own");
    }
}
