//! Background loading: parse + flatten a model, then bake its meshes LOD by LOD.

use crate::conn_view::ConnView;
use kb_ldraw::{Library, parse_document};
use kb_mesh::{BakeSettings, Lod, MeshCache, MeshKey, PartMesh, Scene, bake_file, flatten_scene_with};
use kb_partdata::PartDataStore;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::time::Instant;

/// A flattened model plus its unique meshes.
#[derive(Debug)]
pub struct LoadedScene {
    pub path: PathBuf,
    pub scene: Scene,
    /// Unique meshes, in the order slots are created.
    pub keys: Vec<MeshKey>,
    /// For each scene instance, the index into `keys`.
    pub instance_key: Vec<u32>,
    pub parse_ms: f64,
    /// What became of the parts the file bundled (a Studio archive's).
    pub bundled: kb_ldraw::Bundled,
    /// What became of its `!GBCW` lines (its local files' included).
    pub legacy: kb_ldraw::Legacy,
}

impl std::fmt::Debug for LoadMsg {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("LoadMsg").finish_non_exhaustive()
    }
}

pub enum LoadMsg {
    Scene(Box<LoadedScene>),
    /// Connectivity graph, built once the normal-LOD meshes (and their bounds) exist.
    Connectivity(Box<ConnView>, f64),
    Mesh {
        key: u32,
        lod: Lod,
        mesh: Arc<PartMesh>,
    },
    LodDone {
        lod: Lod,
        millis: f64,
    },
    Error(String),
}

/// The order LODs are baked in: the default first so something useful appears quickly.
pub const BAKE_ORDER: [Lod; 3] = [Lod::Normal, Lod::Low, Lod::High];

pub fn load_scene(lib: &Library, store: &PartDataStore, path: &Path) -> Result<LoadedScene, String> {
    let model = kb_ldraw::read_model(path, &|n| lib.load(n).ok())?;
    let mut loaded = scene_from_bytes(lib, store, Some(path), &model.bytes);
    loaded.bundled = model.bundled;
    loaded.legacy = model.legacy;
    loaded.legacy.add(std::mem::take(&mut loaded.scene.legacy));
    Ok(loaded)
}

/// A model from its text. `path`: where it lives (its local files resolve next to it); `None` for
/// an untitled model.
pub fn scene_from_bytes(lib: &Library, store: &PartDataStore, path: Option<&Path>, bytes: &[u8]) -> LoadedScene {
    let t0 = Instant::now();
    let (doc, _diags) = parse_document(bytes);
    // One-piece mechanisms (complete U-joints, shock absorbers, actuators) split into pieces.
    let scene = flatten_scene_with(lib, Arc::new(doc), path, &|n| store.is_assembly(n));
    LoadedScene::new(path.unwrap_or(Path::new(UNTITLED)), scene, t0.elapsed().as_secs_f64() * 1e3)
}

/// The file name an untitled model goes by until its first save.
pub const UNTITLED: &str = "untitled.ldr";

/// The text of a new, empty model.
pub fn new_model_text() -> Vec<u8> {
    b"0 Untitled\r\n0 Name: untitled.ldr\r\n0 Author: \r\n".to_vec()
}

impl LoadedScene {
    /// A flattened scene with its unique meshes listed.
    pub fn new(path: &Path, scene: Scene, parse_ms: f64) -> Self {
        let mut index: BTreeMap<MeshKey, u32> = BTreeMap::new();
        let mut keys = Vec::new();
        let instance_key = scene
            .instances
            .iter()
            .map(|i| {
                *index.entry(i.mesh.clone()).or_insert_with(|| {
                    keys.push(i.mesh.clone());
                    keys.len() as u32 - 1
                })
            })
            .collect();
        Self { path: path.to_path_buf(), scene, keys, instance_key, parse_ms, bundled: Default::default(), legacy: Default::default() }
    }
}

/// Bakes every key at `lod` in parallel, calling `sink` as each mesh completes.
pub fn bake_all(
    lib: &Library,
    cache: &MeshCache,
    scene: &Scene,
    keys: &[MeshKey],
    lod: Lod,
    cancel: &AtomicBool,
    sink: &(dyn Fn(u32, Arc<PartMesh>) + Sync),
) {
    use rayon::prelude::*;
    let settings = BakeSettings { lod, ..Default::default() };
    keys.par_iter().enumerate().for_each(|(i, key)| {
        if cancel.load(Ordering::Relaxed) {
            return;
        }
        let mesh = match key {
            MeshKey::Library(name) => cache.get(lib, name, &settings),
            MeshKey::Doc { doc, file } => scene.doc_file(*doc, *file).map(|(d, f)| Arc::new(bake_file(lib, d, f, &settings))),
        };
        if let Some(m) = mesh {
            sink(i as u32, m);
        }
    });
}

impl std::fmt::Debug for Loader {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Loader").finish_non_exhaustive()
    }
}

/// A running background load. Dropping it cancels outstanding baking.
pub struct Loader {
    pub rx: Receiver<LoadMsg>,
    cancel: Arc<AtomicBool>,
}

impl Drop for Loader {
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
}

impl Loader {
    pub fn start(lib: Arc<Library>, cache: Arc<MeshCache>, store: Arc<PartDataStore>, path: PathBuf) -> Self {
        let (tx, rx) = channel();
        let cancel = Arc::new(AtomicBool::new(false));
        let c = cancel.clone();
        std::thread::Builder::new()
            .name("loader".into())
            .spawn(move || run(&lib, &cache, &store, &path, &tx, &c))
            .expect("spawn loader thread");
        Self { rx, cancel }
    }
}

fn run(lib: &Library, cache: &MeshCache, store: &PartDataStore, path: &Path, tx: &Sender<LoadMsg>, cancel: &AtomicBool) {
    let loaded = match load_scene(lib, store, path) {
        Ok(l) => l,
        Err(e) => {
            let _ = tx.send(LoadMsg::Error(e));
            return;
        }
    };
    let keys = loaded.keys.clone();
    let docs = Scene { docs: loaded.scene.docs.clone(), ..Default::default() };
    // Kept for the connectivity build (the scene itself moves to the UI thread).
    let scene_for_conn = conn_scene(&loaded.scene);
    if tx.send(LoadMsg::Scene(Box::new(loaded))).is_err() {
        return;
    }
    let tx = std::sync::Mutex::new(tx.clone());
    for lod in BAKE_ORDER {
        let t0 = Instant::now();
        bake_all(lib, cache, &docs, &keys, lod, cancel, &|key, mesh| {
            let _ = tx.lock().expect("sender poisoned").send(LoadMsg::Mesh { key, lod, mesh });
        });
        if cancel.load(Ordering::Relaxed) {
            return;
        }
        let _ = tx.lock().expect("sender poisoned").send(LoadMsg::LodDone { lod, millis: t0.elapsed().as_secs_f64() * 1e3 });
        if lod == Lod::Normal {
            let t = Instant::now();
            let conn = build_connectivity(lib, cache, store, &scene_for_conn);
            let _ = tx.lock().expect("sender poisoned").send(LoadMsg::Connectivity(Box::new(conn), t.elapsed().as_secs_f64() * 1e3));
        }
    }
}

/// What a connectivity build on a worker needs of `scene`: its documents, instances and
/// placements (a submodel's helpers, its bands and chains, are found in each placed copy).
pub fn conn_scene(scene: &Scene) -> Scene {
    Scene { docs: scene.docs.clone(), instances: scene.instances.clone(), placements: scene.placements.clone(), ..Default::default() }
}

/// Builds the connectivity graph, using normal-LOD mesh bounds for stud probing.
pub fn build_connectivity(lib: &Library, cache: &MeshCache, store: &PartDataStore, scene: &Scene) -> ConnView {
    let settings = BakeSettings::default();
    let box_of = |m: &PartMesh| (glam::DVec3::from(m.bounds_min.map(f64::from)), glam::DVec3::from(m.bounds_max.map(f64::from)));
    let bounds = |k: &MeshKey| match k {
        MeshKey::Library(n) => cache.get(lib, n, &settings).map(|m| box_of(&m)),
        MeshKey::Doc { doc, file } => scene.doc_file(*doc, *file).map(|(d, f)| box_of(&bake_file(lib, d, f, &settings))),
    };
    let mut conn = ConnView::build(lib, store, scene, &bounds);
    // Gravity and real springs need the masses they move. (A model on a floor stands on it by
    // its weight, and so does a group that rests.)
    let gravity = crate::overrides::gravity(scene).0 != glam::DVec3::ZERO || conn.overrides.floor || !conn.overrides.rest.is_empty();
    let band_springs = conn.bands.iter().any(|b| crate::overrides::band_mode(&conn.graph, b) == kb_editor::band::BandMode::Spring);
    if gravity || band_springs || !conn.air.is_empty() || !crate::overrides::placed_helpers(scene, kb_editor::shock::WORD).is_empty() {
        conn.masses = crate::real_motors::part_masses(lib, cache, scene, &conn);
    }
    conn
}

#[cfg(test)]
mod tests {
    use super::*;
    use kb_ldraw::{LibraryConfig, LibraryRoot, RootKind, RootSource};
    use std::io::Write;

    /// A library with a pin hole primitive and one brick; part data from the app's own `data/`.
    fn library(dir: &Path) -> (Library, PartDataStore) {
        std::fs::create_dir_all(dir.join("parts")).unwrap();
        std::fs::create_dir_all(dir.join("p")).unwrap();
        std::fs::write(dir.join("p/peghole.dat"), "0 Peg Hole\r\n0 !LDRAW_ORG Primitive\r\n4 16 0 0 0 1 0 0 1 0 1 0 0 1\r\n").unwrap();
        std::fs::write(dir.join("parts/3001.dat"), "0 Brick\r\n0 !LDRAW_ORG Part\r\n3 16 0 0 0 1 0 0 0 0 1\r\n").unwrap();
        let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Dir(dir.into()), kind: RootKind::Official }] };
        let lib = Library::open(cfg, None).unwrap();
        (lib, PartDataStore::load(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")))
    }

    fn archive(path: &Path, entries: &[(&str, &str)]) {
        let mut z = zip::ZipWriter::new(std::fs::File::create(path).unwrap());
        for (name, text) in entries {
            z.start_file(*name, zip::write::SimpleFileOptions::default()).unwrap();
            z.write_all(text.as_bytes()).unwrap();
        }
        z.finish().unwrap();
    }

    const MODEL: &str = "0 Model\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 custom.dat\r\n";

    fn custom(title: &str, width: u32) -> String {
        format!(
            "0 FILE custom.dat\r\n0 {title}\r\n3 16 0 0 0 {width} 0 0 0 0 1\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 peghole.dat\r\n0 NOFILE\r\n"
        )
    }

    /// The width of a model's one part, baked.
    fn width(lib: &Library, l: &LoadedScene) -> f32 {
        let MeshKey::Doc { doc, file } = l.scene.instances[0].mesh else { panic!("not a bundled part") };
        let (d, f) = l.scene.doc_file(doc, file).unwrap();
        bake_file(lib, d, f, &BakeSettings::default()).bounds_max[0]
    }

    #[test]
    fn a_bundled_part_shows_with_its_model_and_connects_on_the_automatic_path() {
        let dir = tempfile::tempdir().unwrap();
        let (lib, store) = library(&dir.path().join("lib"));
        let io = dir.path().join("m.io");
        archive(&io, &[("model.ldr", MODEL), ("CustomParts\\custom.dat", &custom("Custom", 20))]);
        let l = load_scene(&lib, &store, &io).unwrap();
        assert!(l.scene.missing.is_empty(), "{:?}", l.scene.missing);
        assert_eq!(l.bundled.loaded, [kb_ldraw::PartName::new("custom.dat")]);
        assert_eq!(width(&lib, &l), 20.0);
        // Worked out from the peg hole it is drawn with, as for any part without data.
        let conn = build_connectivity(&lib, &MeshCache::new(None), &store, &l.scene);
        let p = conn.part_of[0].expect("a bundled part is in the graph");
        assert!(!conn.parts[p as usize].data.conns.is_empty());
        assert!(conn.parts[p as usize].bounds.is_some());
        assert_eq!(conn.coverage, (1, 1));
    }

    #[test]
    fn the_worker_connectivity_build_sees_a_submodels_band_in_each_copy() {
        // A band in a submodel placed twice: the app builds connectivity on a worker from a copy
        // of the scene, which must keep the placements, or the band turns nothing (8094's arm).
        let dir = tempfile::tempdir().unwrap();
        let (lib, store) = library(&dir.path().join("lib"));
        let model = dir.path().join("m.mpd");
        let band = "0 !KINEBRICK BAND BEGIN id=b1\r\n0 !KINEBRICK BAND part=85545 colour=1 length=200 thickness=2 stretch=1.5 file=kb-b1.dat\r\n0 !KINEBRICK BAND END\r\n";
        std::fs::write(
            &model,
            format!(
                "0 FILE main.ldr\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 sub.ldr\r\n1 16 100 0 0 1 0 0 0 1 0 0 0 1 sub.ldr\r\n0 FILE sub.ldr\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\r\n{band}"
            ),
        )
        .unwrap();
        let l = load_scene(&lib, &store, &model).unwrap();
        let copies = |s: &Scene| crate::overrides::placed_helpers(s, kb_editor::band::WORD).len();
        assert_eq!(copies(&l.scene), 2);
        assert_eq!(copies(&conn_scene(&l.scene)), 2);
    }

    #[test]
    fn a_bundled_part_belongs_to_its_model_alone() {
        let dir = tempfile::tempdir().unwrap();
        let (lib, store) = library(&dir.path().join("lib"));
        let (a, b) = (dir.path().join("a.io"), dir.path().join("b.io"));
        archive(&a, &[("model.ldr", MODEL), ("CustomParts/custom.dat", &custom("Wide", 20))]);
        archive(&b, &[("model.ldr", MODEL), ("CustomParts/custom.dat", &custom("Narrow", 5))]);
        let first = load_scene(&lib, &store, &a).unwrap();
        let second = load_scene(&lib, &store, &b).unwrap();
        assert_eq!((width(&lib, &first), width(&lib, &second)), (20.0, 5.0));
        assert!(lib.entry(&"custom.dat".into()).is_none(), "the library, and so the palette, never hears of it");
        // A plain model using the name finds nothing.
        let plain = scene_from_bytes(&lib, &store, None, MODEL.as_bytes());
        assert_eq!(plain.scene.missing, ["custom.dat"]);
    }

    #[test]
    fn a_model_saved_with_the_old_prefix_keeps_its_ids_and_joints() {
        let dir = tempfile::tempdir().unwrap();
        let (lib, store) = library(&dir.path().join("lib"));
        let path = dir.path().join("old.ldr");
        let brick = |x: u32| format!("1 4 {x} 0 0 1 0 0 0 1 0 0 0 1 3001.dat\r\n");
        let text = [
            "0 Old\r\n0 !GBCW ID p1\r\n".to_string(),
            brick(0),
            "0 !GBCW ID p2\r\n".to_string(),
            brick(100),
            "0 !GBCW JOINT a=p1 b=p2 kind=rigid\r\n".to_string(),
            // Added after the rename, with an id the old lines use already.
            "0 !KINEBRICK ID p1\r\n".to_string(),
            brick(200),
            "0 !KINEBRICK GROUND p1\r\n".to_string(),
        ]
        .concat();
        std::fs::write(&path, text).unwrap();
        let l = load_scene(&lib, &store, &path).unwrap();
        assert_eq!(l.legacy, kb_ldraw::Legacy { lines: 3, renamed: vec![("p1".into(), "p1-2".into())], ..Default::default() });
        let saved = String::from_utf8(kb_ldraw::write_document(&l.scene.docs[0])).unwrap();
        assert!(!saved.contains("GBCW"), "{saved}");
        assert!(saved.contains("0 !KINEBRICK ID p1-2\r\n") && saved.contains("0 !KINEBRICK JOINT a=p1-2 b=p2 kind=rigid\r\n"), "{saved}");
        let conn = build_connectivity(&lib, &MeshCache::new(None), &store, &l.scene);
        assert!(conn.override_warnings.is_empty(), "{:?}", conn.override_warnings);
        let part = |i: usize| conn.part_of[i].expect("in the graph");
        let j = &conn.overrides.joints;
        assert!(j.len() == 1 && (j[0].a, j[0].b) == (part(0), part(1)) && j[0].kind == kb_connect::ForcedJoint::Rigid, "{j:?}");
        assert_eq!(conn.overrides.ground, [part(2)]);
    }

    #[test]
    fn a_library_part_of_that_name_is_used_when_it_is_the_same_part() {
        let dir = tempfile::tempdir().unwrap();
        let (lib, store) = library(&dir.path().join("lib"));
        let io = dir.path().join("m.io");
        let model = "0 Model\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\r\n";
        archive(
            &io,
            &[("model.ldr", model), ("CustomParts/3001.dat", "0 FILE 3001.dat\r\n0 Same\r\n3 16 0 0 0 1 0 0 0 0 1\r\n0 NOFILE\r\n")],
        );
        let l = load_scene(&lib, &store, &io).unwrap();
        assert!(matches!(&l.scene.instances[0].mesh, MeshKey::Library(n) if n.as_str() == "3001.dat"));
        assert_eq!(l.bundled.from_library, [kb_ldraw::PartName::new("3001.dat")]);
    }

    #[test]
    fn another_shape_of_that_name_changes_only_its_own_model() {
        let dir = tempfile::tempdir().unwrap();
        let (lib, store) = library(&dir.path().join("lib"));
        let io = dir.path().join("m.io");
        let model = "0 Model\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\r\n";
        archive(&io, &[("model.ldr", model), ("CustomParts/3001.dat", "0 Mine\r\n3 16 0 0 0 90 0 0 0 0 90\r\n")]);
        let l = load_scene(&lib, &store, &io).unwrap();
        assert_eq!(width(&lib, &l), 90.0);
        assert_eq!(l.bundled.differ, [kb_ldraw::PartName::new("3001.dat")]);
        assert_eq!(lib.load(&"3001.dat".into()).unwrap().main().unwrap().header.description, "Brick");
        let plain = scene_from_bytes(&lib, &store, None, model.as_bytes());
        assert!(matches!(&plain.scene.instances[0].mesh, MeshKey::Library(_)));
    }

    #[test]
    fn what_a_bundled_part_lacks_shows_as_missing() {
        let dir = tempfile::tempdir().unwrap();
        let (lib, store) = library(&dir.path().join("lib"));
        let io = dir.path().join("m.io");
        let part = "0 Custom\r\n3 16 0 0 0 1 0 0 0 0 1\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 gone.dat\r\n";
        archive(&io, &[("model.ldr", MODEL), ("CustomParts/custom.dat", part)]);
        let l = load_scene(&lib, &store, &io).unwrap();
        assert_eq!(l.scene.missing, ["gone.dat"]);
    }

    #[test]
    fn saving_as_mpd_keeps_the_parts_and_leaves_the_archive_alone() {
        let dir = tempfile::tempdir().unwrap();
        let (lib, store) = library(&dir.path().join("lib"));
        let io = dir.path().join("m.io");
        archive(&io, &[("model.ldr", MODEL), ("CustomParts/custom.dat", &custom("Custom", 20))]);
        let before = std::fs::read(&io).unwrap();
        let mut model = crate::model::Model::new(load_scene(&lib, &store, &io).unwrap());
        let to = dir.path().join("saved.mpd");
        let job = model.begin_save(&to, false, None).unwrap();
        kb_mesh::edit::write_files(&job.files).unwrap();
        assert_eq!(std::fs::read(&io).unwrap(), before);
        let again = load_scene(&lib, &store, &to).unwrap();
        assert!(again.scene.missing.is_empty(), "{:?}", again.scene.missing);
        assert_eq!(width(&lib, &again), 20.0);
        let conn = build_connectivity(&lib, &MeshCache::new(None), &store, &again.scene);
        assert!(conn.part_of[0].is_some(), "still a bundled part after the save");
    }

    #[test]
    fn a_helpers_embedded_part_stays_out_of_the_graph() {
        let dir = tempfile::tempdir().unwrap();
        let (lib, store) = library(&dir.path().join("lib"));
        let text = format!("0 FILE main.ldr\r\n{MODEL}0 NOFILE\r\n{}", custom("Hose", 20));
        let l = scene_from_bytes(&lib, &store, None, text.as_bytes());
        let conn = build_connectivity(&lib, &MeshCache::new(None), &store, &l.scene);
        assert_eq!(conn.part_of, [None]);
    }
}
