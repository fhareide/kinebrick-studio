//! Flattening a model into part instances: submodels are expanded, parts become instances.

use glam::DAffine3;
use kb_ldraw::{ColorCode, Document, FileKind, LdFile, Library, Line, Meta, PartName, Resolved, parse_document};
use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// Colour used for top-level parts drawn in colour 16 (Light Bluish Grey).
pub const DEFAULT_MAIN_COLOUR: ColorCode = ColorCode(71);

/// What mesh an instance uses.
#[derive(Debug, Clone, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum MeshKey {
    /// A library part (baked through [`crate::MeshCache`]).
    Library(PartName),
    /// A part-like file inside one of the scene's documents (an MPD-embedded or local part).
    Doc { doc: u32, file: u32 },
}

#[derive(Debug, Clone)]
pub struct SceneInstance {
    pub mesh: MeshKey,
    pub color: ColorCode,
    /// Model-space transform (LDU). May mirror or scale.
    pub xform: DAffine3,
    /// Which line placed it: (document, file, line index).
    pub origin: (u32, u32, u32),
    /// Build step (0-based) in the top-level model.
    pub step: u32,
    /// For a piece of a split assembly part (see [`flatten_scene_with`]): the assembly's name. All
    /// pieces share the assembly's `origin`.
    pub assembly: Option<PartName>,
    /// The submodel placement this instance's line sits in (index into [`Scene::placements`]);
    /// `None` for a line of the top-level model.
    pub parent: Option<u32>,
}

/// One placed submodel: the line that placed it, the placement it sits in, and its transform.
#[derive(Debug, Clone)]
pub struct Placement {
    /// The placing line: (document, file, line index).
    pub origin: (u32, u32, u32),
    /// The placed file: (document, file).
    pub file: (u32, u32),
    pub parent: Option<u32>,
    /// Model-space transform of the submodel.
    pub xform: DAffine3,
}

#[derive(Debug, Clone, Default)]
pub struct Scene {
    /// Document 0 is the opened model; further entries are local files it references.
    pub docs: Vec<Arc<Document>>,
    /// Where each document was read from (`None` for library models and in-memory documents).
    pub paths: Vec<Option<PathBuf>>,
    pub instances: Vec<SceneInstance>,
    /// Every placed submodel (each use of a submodel is its own placement).
    pub placements: Vec<Placement>,
    /// References that could not be resolved.
    pub missing: Vec<String>,
    /// What became of the `!GBCW` lines of the local files read for it (document 0 is read by
    /// [`kb_ldraw::read_model`], which reports its own).
    pub legacy: kb_ldraw::Legacy,
}

impl Scene {
    pub fn doc_file(&self, doc: u32, file: u32) -> Option<(&Arc<Document>, &LdFile)> {
        let d = self.docs.get(doc as usize)?;
        Some((d, d.files.get(file as usize)?))
    }
}

const MAX_DEPTH: u32 = 32;

/// Flattens `doc` (loaded from `path`, if any) into part instances.
pub fn flatten_scene(lib: &Library, doc: Arc<Document>, path: Option<&Path>) -> Scene {
    flatten_scene_with(lib, doc, path, &|_| false)
}

/// Like [`flatten_scene`], but library parts for which `split` is true are replaced by the parts
/// they reference (one instance per piece), so a one-piece mechanism can move apart. A part is
/// only split if its file consists of part references alone; anything else keeps it whole.
pub fn flatten_scene_with(lib: &Library, doc: Arc<Document>, path: Option<&Path>, split: &dyn Fn(&PartName) -> bool) -> Scene {
    reflatten_scene(lib, vec![doc], vec![path.map(Path::to_path_buf)], split)
}

/// Flattens documents already read, such as an edited scene's: `docs[0]` is the model, and each
/// further document stands in for the local file at the same index of `paths` instead of being
/// read from disk. Documents keep their indices, so line origins stay comparable.
pub fn reflatten_scene(lib: &Library, docs: Vec<Arc<Document>>, paths: Vec<Option<PathBuf>>, split: &dyn Fn(&PartName) -> bool) -> Scene {
    let dir = paths.first().cloned().flatten().and_then(|p| p.parent().map(Path::to_path_buf));
    let local = paths.iter().enumerate().skip(1).filter_map(|(i, p)| Some((p.clone()?, i as u32))).collect();
    let mut s = Scene { docs, paths, ..Default::default() };
    let mut f = Flattener { lib, dir, scene: &mut s, local, resolved: HashMap::new(), checked: HashSet::new(), split };
    f.walk(0, 0, DAffine3::IDENTITY, DEFAULT_MAIN_COLOUR, 0, true, None);
    s.missing.sort();
    s.missing.dedup();
    s
}

struct Flattener<'a> {
    lib: &'a Library,
    dir: Option<PathBuf>,
    scene: &'a mut Scene,
    /// Local files already loaded: path → document index.
    local: Vec<(PathBuf, u32)>,
    /// Reference resolution memo per (document, name): resolving checks the filesystem for
    /// local files, which is far too slow to repeat for every one of thousands of references.
    resolved: HashMap<(u32, PartName), Resolved>,
    /// Part-like files whose references were checked: (document, file).
    checked: HashSet<(u32, u32)>,
    split: &'a dyn Fn(&PartName) -> bool,
}

/// A file is "part-like" if it draws geometry itself or declares itself a part.
fn is_part_like(f: &LdFile) -> bool {
    let org_part = f.header.org_type().is_some_and(|t| matches!(t, "Part" | "Subpart" | "Shortcut" | "Primitive"));
    org_part || f.lines.iter().any(|e| matches!(e.line, Line::Tri { .. } | Line::Quad { .. } | Line::Line { .. } | Line::CondLine { .. }))
}

impl Flattener<'_> {
    #[allow(clippy::too_many_arguments)]
    fn walk(&mut self, doc: u32, file: u32, xf: DAffine3, ctx: ColorCode, depth: u32, top: bool, parent: Option<u32>) {
        if depth > MAX_DEPTH {
            return;
        }
        let d = self.scene.docs[doc as usize].clone();
        let Some(f) = d.files.get(file as usize) else { return };
        let mut step = 0;
        for (li, e) in f.lines.iter().enumerate() {
            let (color, xform, name) = match &e.line {
                Line::Meta(Meta::Step) => {
                    step += 1;
                    continue;
                }
                Line::Ref { color, xform, file } => (*color, *xform, file),
                _ => continue,
            };
            let color = match color {
                ColorCode::MAIN => ctx,
                ColorCode::EDGE => ColorCode(0),
                c => c,
            };
            let child = xf * xform;
            let origin = (doc, file, li as u32);
            let step = if top { step } else { 0 };
            let key = (doc, name.clone());
            let resolved = match self.resolved.get(&key) {
                Some(r) => r.clone(),
                None => {
                    let r = self.lib.resolve(Some(&d), self.dir.as_deref(), name);
                    self.resolved.insert(key, r.clone());
                    r
                }
            };
            match resolved {
                Resolved::Embedded(i) => self.place_doc_file(doc, i as u32, child, color, depth, origin, step, parent),
                Resolved::Local(p) => match self.load_local(&p) {
                    Some(ld) => self.place_doc_file(ld, 0, child, color, depth, origin, step, parent),
                    None => self.scene.missing.push(name.to_string()),
                },
                Resolved::Library(i) => {
                    let entry = &self.lib.entries()[i as usize];
                    if entry.kind == FileKind::Model {
                        // Library models (rare) are expanded like submodels.
                        match self.lib.load(name) {
                            Ok(md) => {
                                let ld = self.scene.docs.len() as u32;
                                self.scene.docs.push(md);
                                self.scene.paths.push(None);
                                let pl = self.place(origin, (ld, 0), parent, child);
                                self.walk(ld, 0, child, color, depth + 1, false, Some(pl));
                            }
                            Err(_) => self.scene.missing.push(name.to_string()),
                        }
                    } else if !(entry.kind == FileKind::Part
                        && (self.split)(name)
                        && self.split_part(name, child, color, origin, step, depth, parent))
                    {
                        let mesh = MeshKey::Library(name.clone());
                        self.scene.instances.push(SceneInstance { mesh, color, xform: child, origin, step, assembly: None, parent });
                    }
                }
                Resolved::Missing => self.scene.missing.push(name.to_string()),
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn place_doc_file(
        &mut self,
        doc: u32,
        file: u32,
        xf: DAffine3,
        color: ColorCode,
        depth: u32,
        origin: (u32, u32, u32),
        step: u32,
        parent: Option<u32>,
    ) {
        let part_like = self.scene.docs[doc as usize].files.get(file as usize).is_some_and(is_part_like);
        if part_like {
            self.note_missing(doc, file, 0);
            let mesh = MeshKey::Doc { doc, file };
            self.scene.instances.push(SceneInstance { mesh, color, xform: xf, origin, step, assembly: None, parent });
        } else {
            let before = self.scene.instances.len();
            let pl = self.place(origin, (doc, file), parent, xf);
            self.walk(doc, file, xf, color, depth + 1, false, Some(pl));
            for inst in &mut self.scene.instances[before..] {
                inst.step = step;
            }
        }
    }

    /// Reports what a part-like file references that neither its document nor the library has
    /// (each file once): baking leaves those out of the part.
    fn note_missing(&mut self, doc: u32, file: u32, depth: u32) {
        if depth > MAX_DEPTH || !self.checked.insert((doc, file)) {
            return;
        }
        let d = self.scene.docs[doc as usize].clone();
        let Some(f) = d.files.get(file as usize) else { return };
        for e in &f.lines {
            let Line::Ref { file: name, .. } = &e.line else { continue };
            match d.files.iter().position(|f| f.name.as_ref() == Some(name)) {
                Some(i) => self.note_missing(doc, i as u32, depth + 1),
                None if self.lib.entry(name).is_none() => self.scene.missing.push(name.to_string()),
                None => {}
            }
        }
    }

    /// Places the pieces of assembly part `name` (see [`flatten_scene_with`]). Returns false, and
    /// places nothing, if the part is not made of part references alone.
    #[allow(clippy::too_many_arguments)]
    fn split_part(
        &mut self,
        name: &PartName,
        xf: DAffine3,
        color: ColorCode,
        origin: (u32, u32, u32),
        step: u32,
        depth: u32,
        parent: Option<u32>,
    ) -> bool {
        if depth > MAX_DEPTH {
            return false;
        }
        let Ok(doc) = self.lib.load(name) else { return false };
        let Some(f) = doc.files.first() else { return false };
        let mut pieces = Vec::new();
        for e in &f.lines {
            match &e.line {
                Line::Ref { color: c, xform, file } => {
                    let is_part = self.lib.entry(file).is_some_and(|en| en.kind == FileKind::Part);
                    if !is_part {
                        return false;
                    }
                    let c = match *c {
                        ColorCode::MAIN => color,
                        ColorCode::EDGE => ColorCode(0),
                        c => c,
                    };
                    pieces.push((file.clone(), c, xf * *xform));
                }
                Line::Tri { .. } | Line::Quad { .. } | Line::Line { .. } | Line::CondLine { .. } => return false,
                _ => {}
            }
        }
        if pieces.is_empty() {
            return false;
        }
        for (piece, c, x) in pieces {
            // Nested assemblies (an actuator's body assembly) split further.
            if (self.split)(&piece) && self.split_part(&piece, x, c, origin, step, depth + 1, parent) {
                continue;
            }
            self.scene.instances.push(SceneInstance {
                mesh: MeshKey::Library(piece),
                color: c,
                xform: x,
                origin,
                step,
                assembly: Some(name.clone()),
                parent,
            });
        }
        true
    }

    fn place(&mut self, origin: (u32, u32, u32), file: (u32, u32), parent: Option<u32>, xform: DAffine3) -> u32 {
        self.scene.placements.push(Placement { origin, file, parent, xform });
        self.scene.placements.len() as u32 - 1
    }

    fn load_local(&mut self, p: &Path) -> Option<u32> {
        if let Some((_, i)) = self.local.iter().find(|(q, _)| q == p) {
            return Some(*i);
        }
        let (bytes, legacy) = kb_ldraw::upgrade_legacy(std::fs::read(p).ok()?);
        self.scene.legacy.add(legacy);
        let (doc, _) = parse_document(&bytes);
        let i = self.scene.docs.len() as u32;
        self.scene.docs.push(Arc::new(doc));
        self.scene.paths.push(Some(p.to_path_buf()));
        self.local.push((p.to_path_buf(), i));
        Some(i)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kb_ldraw::{LibraryConfig, LibraryRoot, RootKind, RootSource};

    #[test]
    fn expands_submodels_and_inherits_colour() {
        let dir = tempfile::tempdir().unwrap();
        let w = |rel: &str, t: &str| {
            let p = dir.path().join(rel);
            std::fs::create_dir_all(p.parent().unwrap()).unwrap();
            std::fs::write(p, t).unwrap();
        };
        w("parts/3001.dat", "0 Brick 2 x 4\n0 !LDRAW_ORG Part\n3 16 0 0 0 1 0 0 0 0 1\n");
        let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Dir(dir.path().into()), kind: RootKind::Official }] };
        let lib = Library::open(cfg, None).unwrap();
        let mpd = b"0 FILE main.ldr\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 sub.ldr\n0 STEP\n1 16 0 -24 0 1 0 0 0 1 0 0 0 1 3001.dat\n1 1 0 0 0 1 0 0 0 1 0 0 0 1 missing.dat\n0 NOFILE\n0 FILE sub.ldr\n1 16 10 0 0 1 0 0 0 1 0 0 0 1 3001.dat\n1 2 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 emb.dat\n0 NOFILE\n0 FILE emb.dat\n0 !LDRAW_ORG Unofficial_Part\n3 16 0 0 0 1 0 0 0 0 1\n0 NOFILE\n";
        let (doc, _) = parse_document(mpd);
        let s = flatten_scene(&lib, Arc::new(doc), None);
        let got: Vec<_> = s.instances.iter().map(|i| (i.mesh.clone(), i.color.0, i.xform.translation.x, i.step)).collect();
        assert_eq!(
            got,
            [
                (MeshKey::Library("3001.dat".into()), 4, 10.0, 0),
                (MeshKey::Library("3001.dat".into()), 2, 0.0, 0),
                (MeshKey::Doc { doc: 0, file: 2 }, 4, 0.0, 0),
                (MeshKey::Library("3001.dat".into()), 71, 0.0, 1),
            ]
        );
        assert_eq!(s.missing, ["missing.dat"]);
    }

    #[test]
    fn splits_assembly_parts_into_pieces() {
        let dir = tempfile::tempdir().unwrap();
        let w = |rel: &str, t: &str| {
            let p = dir.path().join(rel);
            std::fs::create_dir_all(p.parent().unwrap()).unwrap();
            std::fs::write(p, t).unwrap();
        };
        w("parts/end.dat", "0 End\n0 !LDRAW_ORG Part\n3 16 0 0 0 1 0 0 0 0 1\n");
        w(
            "parts/joint.dat",
            "0 Joint (Complete)\n0 !LDRAW_ORG Part\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 end.dat\n1 4 0 0 30 1 0 0 0 1 0 0 0 1 end.dat\n",
        );
        // Draws its own geometry too: kept whole.
        w("parts/mixed.dat", "0 Mixed\n0 !LDRAW_ORG Part\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 end.dat\n3 16 0 0 0 1 0 0 0 0 1\n");
        let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Dir(dir.path().into()), kind: RootKind::Official }] };
        let lib = Library::open(cfg, None).unwrap();
        let (doc, _) = parse_document(b"0 Model\n1 2 10 0 0 1 0 0 0 1 0 0 0 1 joint.dat\n1 2 0 0 0 1 0 0 0 1 0 0 0 1 mixed.dat\n");
        let s = flatten_scene_with(&lib, Arc::new(doc), None, &|n| n.as_str() != "end.dat");
        let got: Vec<_> = s.instances.iter().map(|i| (i.mesh.clone(), i.color.0, i.xform.translation.z, i.assembly.clone())).collect();
        assert_eq!(
            got,
            [
                (MeshKey::Library("end.dat".into()), 2, 0.0, Some("joint.dat".into())),
                (MeshKey::Library("end.dat".into()), 4, 30.0, Some("joint.dat".into())),
                (MeshKey::Library("mixed.dat".into()), 2, 0.0, None),
            ]
        );
        assert_eq!(s.instances[0].origin, s.instances[1].origin, "pieces share the assembly's line");
    }
}
