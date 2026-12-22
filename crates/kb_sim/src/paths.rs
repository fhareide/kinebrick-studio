//! Where the engine's files live on this machine: the config folder (settings, the user's data
//! overlay), the cache (library index, baked meshes), the part data and the LDraw library.

use kb_ldraw::{Library, LibraryChoice, LibraryConfig, LibraryRoot, RootKind, RootSource, discover};
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// The app's folder in `base` (`Kinebrick Studio`, or `kinebrick-studio` on Linux).
pub fn app_folder(base: &Path) -> PathBuf {
    base.join(if cfg!(any(windows, target_os = "macos")) { "Kinebrick Studio" } else { "kinebrick-studio" })
}

/// The config folder: `%APPDATA%\Kinebrick Studio`, `~/Library/Application Support/Kinebrick Studio`
/// or `$XDG_CONFIG_HOME/kinebrick-studio`.
pub fn config_dir() -> PathBuf {
    let env = |k: &str| std::env::var_os(k).map(PathBuf::from);
    let base = if cfg!(windows) {
        env("APPDATA").unwrap_or_else(std::env::temp_dir)
    } else if cfg!(target_os = "macos") {
        env("HOME").map_or_else(std::env::temp_dir, |h| h.join("Library/Application Support"))
    } else {
        env("XDG_CONFIG_HOME").or_else(|| env("HOME").map(|h| h.join(".config"))).unwrap_or_else(std::env::temp_dir)
    };
    app_folder(&base)
}

/// Platform cache directory for library indexes and baked meshes.
pub fn cache_dir() -> PathBuf {
    let env = |k: &str| std::env::var_os(k).map(PathBuf::from);
    if cfg!(windows) {
        app_folder(&env("LOCALAPPDATA").unwrap_or_else(std::env::temp_dir)).join("cache")
    } else if cfg!(target_os = "macos") {
        app_folder(&env("HOME").map_or_else(std::env::temp_dir, |h| h.join("Library/Caches")))
    } else {
        app_folder(&env("XDG_CACHE_HOME").or_else(|| env("HOME").map(|h| h.join(".cache"))).unwrap_or_else(std::env::temp_dir))
    }
}

/// Where downloaded LDraw libraries are kept: `%LOCALAPPDATA%\Kinebrick Studio\library`,
/// `~/Library/Application Support/Kinebrick Studio/library` or
/// `$XDG_DATA_HOME/kinebrick-studio/library`. Not the cache: they aren't made again by themselves.
pub fn library_dir() -> PathBuf {
    let env = |k: &str| std::env::var_os(k).map(PathBuf::from);
    let base = if cfg!(windows) {
        env("LOCALAPPDATA").unwrap_or_else(std::env::temp_dir)
    } else if cfg!(target_os = "macos") {
        env("HOME").map_or_else(std::env::temp_dir, |h| h.join("Library/Application Support"))
    } else {
        env("XDG_DATA_HOME").or_else(|| env("HOME").map(|h| h.join(".local/share"))).unwrap_or_else(std::env::temp_dir)
    };
    app_folder(&base).join("library")
}

/// Loads part metadata from the data folder (empty store if none is found).
pub fn load_store() -> kb_partdata::PartDataStore {
    let Some(dir) = crate::conn_view::find_data_dir() else { return Default::default() };
    let mut store = kb_partdata::PartDataStore::load(&dir);
    if let Some(overlay) = crate::conn_view::overlay_dir() {
        store = store.with_overlay(&overlay);
    }
    for (p, e) in &store.errors {
        eprintln!("part data error: {}: {e}", p.display());
    }
    store
}

/// The LDraw library: `explicit` (a folder or `complete.zip`), else the one found on this machine.
pub fn open_library(explicit: Option<&Path>) -> Result<Arc<Library>, String> {
    open_library_in(explicit, &cache_dir())
}

/// [`open_library`] with its index cached in `cache` (an app that has its own folder for it).
pub fn open_library_in(explicit: Option<&Path>, cache: &Path) -> Result<Arc<Library>, String> {
    let cfg = match explicit {
        Some(p) => {
            let source = if p.extension().is_some_and(|e| e.eq_ignore_ascii_case("zip")) {
                RootSource::Zip(p.into())
            } else {
                RootSource::Dir(p.into())
            };
            LibraryConfig { roots: vec![LibraryRoot { source, kind: RootKind::Official }] }
        }
        None => discover(),
    };
    open_config(cfg, cache)
}

/// The LDraw library the Settings name; what they leave open is found on this machine. Extra
/// parts that can't be read are left out with a warning.
pub fn open_chosen(choice: &LibraryChoice) -> Result<Arc<Library>, String> {
    for p in choice.unusable_extras() {
        eprintln!("warning: extra parts {}: nothing to read there; going on without them", p.display());
    }
    open_config(choice.config(), &cache_dir())
}

fn open_config(cfg: LibraryConfig, cache: &Path) -> Result<Arc<Library>, String> {
    if cfg.roots.is_empty() {
        return Err(
            "No LDraw library found. Choose or download one in Edit › Settings, or start with --library <folder|complete.zip>.".into()
        );
    }
    Library::open(cfg, Some(cache)).map(Arc::new).map_err(|e| e.to_string())
}
