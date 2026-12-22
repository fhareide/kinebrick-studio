//! Autosave (editor plan, decision 14): while a model has unsaved changes, a recovery copy is
//! written every 60 s to `cache_dir()/autosave/<model>/`. It never touches the user's file. A
//! copy left behind (the app closed without saving) is offered on the next start.

use serde::{Deserialize, Serialize};
use std::hash::{Hash, Hasher};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

/// How often a recovery copy is written.
pub const EVERY: Duration = Duration::from_secs(60);

/// What a recovery copy holds, saved beside it as `autosave.ron`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Entry {
    /// The model's file (`None`: an untitled model).
    pub original: Option<PathBuf>,
    /// The main model's text, a file in the same folder.
    pub main: String,
    /// Edited referenced files: (their file, the copy in the same folder). Recovery reports them;
    /// it restores only the main model.
    #[serde(default)]
    pub others: Vec<(PathBuf, String)>,
    /// When it was written (seconds since 1970).
    pub written: u64,
}

pub fn root() -> PathBuf {
    crate::cache_dir().join("autosave")
}

fn now_secs() -> u64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_secs())
}

/// The folder for a model's recovery copy: its name and a hash of its path, or `untitled-<time>`.
pub fn dir_for(original: Option<&Path>) -> PathBuf {
    let name = match original {
        Some(p) => {
            let mut h = std::collections::hash_map::DefaultHasher::new();
            p.hash(&mut h);
            let stem: String = p.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
            let stem: String = stem.chars().map(|c| if c.is_alphanumeric() || c == '-' || c == '_' { c } else { '_' }).take(40).collect();
            format!("{stem}-{:016x}", h.finish())
        }
        None => format!("untitled-{}", SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_millis())),
    };
    root().join(name)
}

/// The recovery state of the open model.
#[derive(Debug)]
pub struct Autosave {
    dir: PathBuf,
    /// A hash of what was last written (nothing new: nothing written).
    written: Option<u64>,
    last: Instant,
    /// Nothing is on the disk (cleared, and nothing written since): clearing again (every frame
    /// without changes) touches no files.
    clear: bool,
}

impl Autosave {
    pub fn new(dir: PathBuf) -> Self {
        Self { dir, written: None, last: Instant::now(), clear: false }
    }

    #[cfg(test)]
    pub fn dir(&self) -> &Path {
        &self.dir
    }

    /// Writes a recovery copy when one is due and the files changed since the last.
    /// `files`: the main model first, then edited referenced files (their path, their text).
    pub fn tick(
        &mut self,
        original: Option<&Path>,
        main_name: &str,
        files: impl FnOnce() -> Vec<(Option<PathBuf>, Vec<u8>)>,
    ) -> Result<bool, String> {
        if self.last.elapsed() < EVERY {
            return Ok(false);
        }
        self.last = Instant::now();
        self.write(original, main_name, files())
    }

    /// Writes a recovery copy now (unless it would be the same as the last).
    pub fn write(&mut self, original: Option<&Path>, main_name: &str, files: Vec<(Option<PathBuf>, Vec<u8>)>) -> Result<bool, String> {
        let mut h = std::collections::hash_map::DefaultHasher::new();
        files.hash(&mut h);
        let sig = h.finish();
        if self.written == Some(sig) {
            return Ok(false);
        }
        let err = |e: std::io::Error| format!("{}: {e}", self.dir.display());
        self.clear = false;
        std::fs::create_dir_all(&self.dir).map_err(err)?;
        let mut entry =
            Entry { original: original.map(Path::to_path_buf), main: main_name.to_string(), others: Vec::new(), written: now_secs() };
        for (k, (path, bytes)) in files.iter().enumerate() {
            let name = match (k, path) {
                (0, _) => main_name.to_string(),
                (_, Some(p)) => format!("{k}-{}", p.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default()),
                (_, None) => continue,
            };
            std::fs::write(self.dir.join(&name), bytes).map_err(err)?;
            if let (true, Some(p)) = (k > 0, path) {
                entry.others.push((p.clone(), name));
            }
        }
        let ron = ron::ser::to_string_pretty(&entry, ron::ser::PrettyConfig::default()).map_err(|e| e.to_string())?;
        std::fs::write(self.dir.join("autosave.ron"), ron).map_err(err)?;
        self.written = Some(sig);
        Ok(true)
    }

    /// Removes the recovery copy (the model was saved, or its changes dropped).
    pub fn clear(&mut self) {
        if !self.clear && (self.written.take().is_some() || self.dir.exists()) {
            let _ = std::fs::remove_dir_all(&self.dir);
        }
        self.clear = true;
        self.last = Instant::now();
    }
}

/// Recovery copies left behind, newest first.
pub fn list() -> Vec<(PathBuf, Entry)> {
    list_in(&root())
}

fn list_in(root: &Path) -> Vec<(PathBuf, Entry)> {
    let Ok(rd) = std::fs::read_dir(root) else { return Vec::new() };
    let mut out: Vec<(PathBuf, Entry)> = rd
        .flatten()
        .filter_map(|d| {
            let dir = d.path();
            let text = std::fs::read_to_string(dir.join("autosave.ron")).ok()?;
            let e: Entry = ron::from_str(&text).ok()?;
            dir.join(&e.main).exists().then_some((dir, e))
        })
        .collect();
    out.sort_by_key(|(_, e)| std::cmp::Reverse(e.written));
    out
}

/// "3 minutes ago" for an entry's time.
pub fn age(e: &Entry) -> String {
    let s = now_secs().saturating_sub(e.written);
    match s {
        0..60 => "just now".into(),
        60..3600 => format!("{} min ago", s / 60),
        3600..86400 => format!("{} h ago", s / 3600),
        _ => format!("{} days ago", s / 86400),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn writes_once_per_change_and_clears() {
        let tmp = tempfile::tempdir().unwrap();
        let mut a = Autosave::new(tmp.path().join("m-1"));
        let files = || vec![(None, b"0 M\r\n".to_vec())];
        assert!(a.write(None, "untitled.ldr", files()).unwrap());
        assert!(!a.write(None, "untitled.ldr", files()).unwrap(), "same text: not written again");
        let e: Entry = ron::from_str(&std::fs::read_to_string(a.dir().join("autosave.ron")).unwrap()).unwrap();
        assert_eq!((e.original, e.main.as_str()), (None, "untitled.ldr"));
        assert_eq!(std::fs::read(a.dir().join("untitled.ldr")).unwrap(), b"0 M\r\n");
        assert_eq!(list_in(tmp.path()).len(), 1, "a copy left behind is offered");
        a.clear();
        assert!(!a.dir().exists());
        assert!(list_in(tmp.path()).is_empty());
    }
}
