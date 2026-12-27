//! *File > Examples*: every `.ldr` in `data/examples` is an item, so adding one is dropping a file
//! there. The folder is read again when a file comes or goes, so a new one shows up without a
//! restart, and `data/` ships with the app, so it reaches users too.
//!
//! `data/examples/dev` holds our own: the playgrounds, each a group of small demos on one grid,
//! made by `cargo xtask playgrounds` from `data/examples/sources` and the help clips' models. They
//! are listed in developer mode only.
//!
//! `data/examples/wip` holds models that are not ready to show: nothing in the app lists that
//! folder, ever. Tests and the help clips open its files by path. A model moves up into
//! `data/examples` (or `mechanisms`, the *Mechanisms* submenu) when it is ready.
//!
//! Each model's first line says what it shows and what to do; its first sentence (up to the
//! colon) is the menu item. An example opens as a working copy in the app's own folder, so saving it never changes
//! the shipped one.

use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::SystemTime;

/// One example model.
#[derive(Debug, Clone)]
pub struct Example {
    pub path: PathBuf,
    /// The first sentence of its description, and the whole of it.
    pub label: String,
    pub about: String,
}

/// A folder's models, and the folder's modified time when they were read.
type Listing = Option<(Option<SystemTime>, Arc<Vec<Example>>)>;

/// The models in `dir`, read again only when a file came or went since `slot` was filled.
fn listed(slot: &Mutex<Listing>, dir: &Path) -> Arc<Vec<Example>> {
    let changed = std::fs::metadata(dir).and_then(|m| m.modified()).ok();
    let mut slot = slot.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    match &*slot {
        Some((when, list)) if *when == changed => list.clone(),
        _ => {
            let list = Arc::new(models(dir));
            *slot = Some((changed, list.clone()));
            list
        }
    }
}

fn folder() -> Option<PathBuf> {
    crate::conn_view::find_data_dir().map(|d| d.join("examples"))
}

/// The examples, sorted.
pub fn list() -> Arc<Vec<Example>> {
    static LIST: Mutex<Listing> = Mutex::new(None);
    folder().map_or_else(Default::default, |d| listed(&LIST, &d))
}

/// One model per mechanism the app simulates (`data/examples/mechanisms`), sorted: a gallery
/// to open and drive.
pub fn mechanisms_list() -> Arc<Vec<Example>> {
    static LIST: Mutex<Listing> = Mutex::new(None);
    folder().map_or_else(Default::default, |d| listed(&LIST, &d.join("mechanisms")))
}

/// Our own examples, for developer mode, sorted.
pub fn developer_list() -> Arc<Vec<Example>> {
    static LIST: Mutex<Listing> = Mutex::new(None);
    folder().map_or_else(Default::default, |d| listed(&LIST, &d.join("dev")))
}

/// The example whose file is named `name` (`--ui-actions example:<name>`).
pub fn find(name: &str) -> Option<PathBuf> {
    let named = |e: &&Example| e.path.file_name().is_some_and(|n| n.eq_ignore_ascii_case(name));
    list().iter().chain(mechanisms_list().iter()).chain(developer_list().iter()).find(named).map(|e| e.path.clone())
}

/// The source checkout's examples folder (`data/examples`), when running from one: *Save as
/// example…* (developer mode) saves there. `None` for an installed copy, which can't write there.
pub fn source_folder() -> Option<PathBuf> {
    crate::conn_view::find_data_dir().filter(|d| crate::conn_view::is_checkout(d)).map(|d| d.join("examples"))
}

/// Where *Save as example…* starts for the model at `path`: the shipped example it is a working
/// copy of (`Band lever-2.ldr` is one of `mechanisms/Band lever.ldr`), its folder and file name,
/// so saving goes over it; for any other model, the examples folder and its own name.
pub fn save_target(path: &Path) -> Option<(PathBuf, String)> {
    Some(target_in(&source_folder()?, path))
}

/// [`save_target`] in examples folder `dir`.
fn target_in(dir: &Path, path: &Path) -> (PathBuf, String) {
    let stem = path.file_stem().unwrap_or_default().to_string_lossy().into_owned();
    // A numbered working copy (`-2`) is of the example without the number.
    let base = stem.rsplit_once('-').filter(|(_, n)| n.parse::<u32>().is_ok()).map(|(b, _)| b.to_string());
    for name in [Some(stem.clone()), base].into_iter().flatten() {
        for sub in [dir.to_path_buf(), dir.join("mechanisms"), dir.join("dev")] {
            if sub.join(format!("{name}.ldr")).is_file() {
                return (sub, format!("{name}.ldr"));
            }
        }
    }
    (dir.to_path_buf(), format!("{stem}.ldr"))
}

/// The `.ldr` models in `dir`, sorted by label.
fn models(dir: &Path) -> Vec<Example> {
    let mut out: Vec<Example> = std::fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x.eq_ignore_ascii_case("ldr")))
        .map(|path| {
            // A multi-part file starts with its main model's `0 FILE` line; the description is next.
            let first = std::fs::read_to_string(&path)
                .ok()
                .and_then(|t| t.lines().find(|l| !l.trim_start().starts_with("0 FILE ")).map(str::to_string))
                .unwrap_or_default();
            let about = first.strip_prefix("0 ").unwrap_or(&first).trim().to_string();
            let label = about.split([':', '.']).next().unwrap_or(&about).trim().to_string();
            let label = if label.is_empty() { path.file_stem().unwrap_or_default().to_string_lossy().into_owned() } else { label };
            Example { path, label, about }
        })
        .collect();
    out.sort_by(|a, b| a.label.cmp(&b.label));
    out
}

/// A working copy of example `src` to open: in the app's `examples` folder, under its own name,
/// or a numbered one when a copy there has been changed.
pub fn working_copy(src: &Path, taken: impl Fn(&Path) -> bool) -> std::io::Result<PathBuf> {
    let dir = crate::settings::path().parent().map_or_else(std::env::temp_dir, Path::to_path_buf).join("examples");
    std::fs::create_dir_all(&dir)?;
    let text = std::fs::read(src)?;
    let stem = src.file_stem().unwrap_or_default().to_string_lossy().into_owned();
    for n in 1.. {
        let name = if n == 1 { format!("{stem}.ldr") } else { format!("{stem}-{n}.ldr") };
        let dest = dir.join(name);
        match std::fs::read(&dest) {
            Ok(old) if old == text && !taken(&dest) => return Ok(dest),
            Ok(_) => continue,
            Err(_) => {
                std::fs::write(&dest, &text)?;
                return Ok(dest);
            }
        }
    }
    unreachable!("a free name")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_file_dropped_in_the_folder_is_listed_and_its_first_line_names_it() {
        let dir = std::env::temp_dir().join(format!("kb-examples-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("b.ldr"), "0 Second: what it does\n").unwrap();
        let slot = Mutex::new(None);
        assert_eq!(listed(&slot, &dir).len(), 1);
        std::thread::sleep(std::time::Duration::from_millis(30));
        std::fs::write(dir.join("a.ldr"), "0 First. Then more\n").unwrap();
        std::fs::write(dir.join("notes.txt"), "not a model").unwrap();
        // A multi-part file: its description is under the main model's `0 FILE` line.
        std::fs::write(dir.join("c.ldr"), "0 FILE c.ldr\r\n0 Third: with tubes\r\n0 NOFILE\r\n0 FILE kb-c1.dat\r\n").unwrap();
        let list = listed(&slot, &dir);
        let labels: Vec<&str> = list.iter().map(|e| e.label.as_str()).collect();
        assert_eq!(labels, ["First", "Second", "Third"]);
        assert_eq!(list[1].about, "Second: what it does");
        assert_eq!(list[2].about, "Third: with tubes");
        std::fs::remove_dir_all(&dir).unwrap();
    }
}

#[cfg(test)]
mod save_target_tests {
    use super::*;

    #[test]
    fn a_working_copy_saves_over_the_example_it_came_from() {
        let dir = tempfile::tempdir().unwrap();
        let ex = dir.path();
        std::fs::create_dir_all(ex.join("mechanisms")).unwrap();
        std::fs::write(ex.join("Seesaw.ldr"), "0 Seesaw").unwrap();
        std::fs::write(ex.join("mechanisms/Band lever.ldr"), "0 Band lever").unwrap();
        let copies = Path::new("C:/settings/examples");
        assert_eq!(target_in(ex, &copies.join("Seesaw.ldr")), (ex.to_path_buf(), "Seesaw.ldr".into()));
        assert_eq!(target_in(ex, &copies.join("Band lever-2.ldr")), (ex.join("mechanisms"), "Band lever.ldr".into()));
        // A model of its own goes in the examples folder under its own name.
        assert_eq!(target_in(ex, Path::new("D:/models/My winch-3.ldr")), (ex.to_path_buf(), "My winch-3.ldr".into()));
    }
}
