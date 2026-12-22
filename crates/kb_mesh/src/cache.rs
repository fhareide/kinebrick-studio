//! Disk + memory cache of baked meshes (S02 §4).

use crate::{BakeSettings, PartMesh, bake};
use kb_ldraw::{Library, PartName};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

/// Caches baked library parts in memory and under `<dir>/mesh/<library key>/<settings>/`.
#[derive(Debug)]
pub struct MeshCache {
    dir: Option<PathBuf>,
    mem: Mutex<HashMap<(PartName, String), Arc<PartMesh>>>,
}

impl MeshCache {
    /// `dir = None` keeps the cache in memory only.
    pub fn new(dir: Option<&Path>) -> Self {
        Self { dir: dir.map(|d| d.join("mesh")), mem: Mutex::new(HashMap::new()) }
    }

    fn path(&self, lib: &Library, part: &PartName, s: &BakeSettings) -> Option<PathBuf> {
        let file = part.as_str().replace('/', "__") + ".bin";
        Some(self.dir.as_ref()?.join(format!("{:016x}", lib.key())).join(s.cache_tag()).join(file))
    }

    /// Returns the baked mesh, from memory, from disk, or by baking (and storing) it.
    /// `None` if the part is not in the library.
    pub fn get(&self, lib: &Library, part: &PartName, s: &BakeSettings) -> Option<Arc<PartMesh>> {
        let key = (part.clone(), s.cache_tag());
        if let Some(m) = self.mem.lock().expect("mesh cache poisoned").get(&key) {
            return Some(m.clone());
        }
        let path = self.path(lib, part, s);
        let from_disk = path.as_deref().and_then(|p| std::fs::read(p).ok()).and_then(|b| postcard::from_bytes::<PartMesh>(&b).ok());
        let mesh = match from_disk {
            Some(m) => m,
            None => {
                let m = bake(lib, part, s)?;
                if let Some(p) = &path {
                    store(p, &m);
                }
                m
            }
        };
        let mesh = Arc::new(mesh);
        self.mem.lock().expect("mesh cache poisoned").insert(key, mesh.clone());
        Some(mesh)
    }

    /// Like [`Self::get`], but keeps nothing: from memory or disk when there, else baked and
    /// dropped. For a one-off use of many parts (the palette's thumbnails, made in the background),
    /// so they neither fill memory nor the disk cache.
    pub fn get_transient(&self, lib: &Library, part: &PartName, s: &BakeSettings) -> Option<Arc<PartMesh>> {
        let key = (part.clone(), s.cache_tag());
        if let Some(m) = self.mem.lock().expect("mesh cache poisoned").get(&key) {
            return Some(m.clone());
        }
        let path = self.path(lib, part, s);
        let from_disk = path.as_deref().and_then(|p| std::fs::read(p).ok()).and_then(|b| postcard::from_bytes::<PartMesh>(&b).ok());
        from_disk.or_else(|| bake(lib, part, s)).map(Arc::new)
    }

    /// Drops the in-memory copies (the disk cache stays).
    pub fn clear_memory(&self) {
        self.mem.lock().expect("mesh cache poisoned").clear();
    }
}

fn store(path: &Path, m: &PartMesh) {
    let Ok(bytes) = postcard::to_stdvec(m) else { return };
    if let Some(dir) = path.parent() {
        let _ = std::fs::create_dir_all(dir);
    }
    // Write-then-rename so concurrent readers never see a partial file.
    let tmp = path.with_extension(format!("tmp{}", std::process::id()));
    if std::fs::write(&tmp, bytes).is_ok() && std::fs::rename(&tmp, path).is_err() {
        let _ = std::fs::remove_file(&tmp);
    }
}
