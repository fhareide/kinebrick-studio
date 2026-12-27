//! Opening and saving for agents (`open_model`, `save_model`): each only after the builder agreed,
//! as the tools' descriptions say. Opening never drops unsaved changes unless asked to, and saving
//! never writes over another file unless asked to; neither shows a dialog.

use crate::{App, SaveKind};
use serde_json::{Value, json};
use std::path::{Path, PathBuf};
use std::sync::mpsc::Sender;
use std::time::{Duration, Instant};

/// How long `open_model` waits for the model to load before answering that it is still loading.
const OPEN_WAIT: Duration = Duration::from_secs(120);

/// The file types the window opens.
const OPENS: &[&str] = &["ldr", "mpd", "dat", "l3b", "io"];

fn ext(p: &Path) -> String {
    p.extension().map(|e| e.to_string_lossy().to_ascii_lowercase()).unwrap_or_default()
}

/// `name` as a path: as given when absolute, else in the open model's folder.
fn resolve(name: &str, model: Option<&Path>) -> Result<PathBuf, String> {
    let name = name.trim();
    if name.is_empty() {
        return Err("give the file's path".into());
    }
    let p = PathBuf::from(name);
    if p.is_absolute() {
        return Ok(p);
    }
    match model.and_then(Path::parent).filter(|d| !d.as_os_str().is_empty()) {
        Some(dir) => Ok(dir.join(p)),
        None => Err(format!("{name} is not a full path, and the open model has no folder to look in: give the full path")),
    }
}

impl App {
    /// The model's folder: where a file name without a folder goes.
    fn model_path(&self) -> Option<&Path> {
        self.model.as_ref().filter(|m| !m.model.untitled).map(|m| m.model.loaded.path.as_path())
    }

    /// A dialog the builder has to answer first.
    fn dialog_up(&self) -> Option<&'static str> {
        if self.confirm_close || self.confirm_tab || self.confirm_save.is_some() {
            Some("a dialog in the window is waiting for the builder: ask them to answer it first")
        } else {
            None
        }
    }

    /// Opens `file` in a tab of its own, or goes to its tab. Changes in other tabs are left alone;
    /// `discard` drops those made to this very file. Returns whether it is in front now.
    pub(crate) fn live_open(&mut self, file: &str, discard: bool, reply: Sender<Result<Value, String>>) -> bool {
        let start = || -> Result<PathBuf, String> {
            if let Some(e) = self.dialog_up() {
                return Err(e.into());
            }
            let path = resolve(file, self.model_path())?;
            if !path.is_file() {
                return Err(format!("{} is not a file", path.display()));
            }
            if !OPENS.contains(&ext(&path).as_str()) {
                return Err(format!("{} is not a model file the window opens ({})", path.display(), OPENS.join(", ")));
            }
            if self.tab_unsaved(&path) && !discard && !self.in_other_tab(&path) {
                return Err(format!(
                    "{} is open already, with unsaved changes: go on with it as it is, or ask the builder whether to drop them and read the file again (open_model with discard: true)",
                    path.display()
                ));
            }
            if let Some(why) = self.tab_held() {
                return Err(format!("the builder is busy in the tab in front ({why}): try again in a moment"));
            }
            if self.lib.is_err() {
                return Err("the parts library is not open".into());
            }
            Ok(path)
        };
        match start() {
            Ok(path) => {
                if discard {
                    self.open_afresh(path.clone());
                } else {
                    self.open(path.clone());
                }
                self.live_waiting.push(crate::live_edit::Waiting::opening(reply, path));
                true
            }
            Err(e) => {
                let _ = reply.send(Err(e));
                false
            }
        }
    }

    /// `open_model`'s answer once the model has loaded, or `None` while it loads.
    pub(crate) fn opened(&self, path: &Path, since: Instant) -> Option<Result<Value, String>> {
        let late = since.elapsed() > OPEN_WAIT;
        match &self.model {
            Some(m) if m.all_ready() && !m.model.conn_busy() => Some(Ok(json!({
                "opened": m.model.loaded.path,
                "untitled": m.model.untitled,
                "files_with_unsaved_changes": m.model.edited().len(),
                "parts": m.model.loaded.scene.instances.len(),
                "note": "a new model: handles from before mean nothing now; start again with live_check",
            }))),
            None if self.loader.is_none() || self.message.is_some() => {
                Some(Err(self.message.clone().unwrap_or_else(|| format!("could not open {}", path.display()))))
            }
            _ => late.then(|| Ok(json!({"opening": path, "note": "still loading: call live_status until ready is true"}))),
        }
    }

    pub(crate) fn live_save(&mut self, file: Option<&str>, replace: bool) -> Result<Value, String> {
        if self.saving.is_some() {
            return Err("still saving: try again in a moment".into());
        }
        if let Some(e) = self.dialog_up() {
            return Err(e.into());
        }
        let Some(m) = &self.model else { return Err("no model is open".into()) };
        let path = m.model.loaded.path.clone();
        let untitled = m.model.untitled;
        let mpd = m.model.editor.docs().first().is_some_and(|d| d.is_mpd);
        let target = match file {
            None => {
                if untitled || kb_ldraw::is_studio(&path) {
                    return Err(format!(
                        "{} has no LDraw file of its own to write into: give `file` to save it as one (.ldr, or .mpd with submodels)",
                        if untitled { "this new model".to_string() } else { format!("{} (a Studio file)", path.display()) }
                    ));
                }
                if m.model.edited().is_empty() {
                    return Ok(json!({"saved": false, "note": "nothing to save: there are no unsaved changes"}));
                }
                path.clone()
            }
            Some(f) => resolve(f, self.model_path())?,
        };
        let e = ext(&target);
        if e != "ldr" && e != "mpd" {
            return Err(format!("{}: save as .ldr or .mpd", target.display()));
        }
        if mpd && e == "ldr" {
            return Err(format!("the model has submodels now: save it as .mpd ({})", target.with_extension("mpd").display()));
        }
        if target != path && target.exists() && !replace {
            return Err(format!(
                "{} is already there: ask the builder whether to write over it, then pass replace: true",
                target.display()
            ));
        }
        if self.in_other_tab(&target) {
            return Err(format!("{} is open in another tab: give another name", target.display()));
        }
        let behind = self.would_undo();
        if !behind.is_empty() && !replace {
            return Err(format!(
                "{} was saved from another tab since this model read it: ask the builder whether to replace what was changed there, then pass replace: true",
                behind.join(", ")
            ));
        }
        if !target.parent().is_some_and(Path::is_dir) {
            return Err(format!("{}: the folder is not there", target.display()));
        }
        let in_place = target == path && !untitled;
        let update = self.lib.as_ref().ok().and_then(|l| l.update());
        let Some(m) = &mut self.model else { return Err("no model is open".into()) };
        let job = m.model.begin_save(&target, in_place, update.as_deref()).map_err(|e| format!("could not save: {e}"))?;
        self.start_save(SaveKind::Model, job);
        self.poll_save(Duration::MAX);
        let said = self.message.clone().unwrap_or_default();
        if said.starts_with("Could not") {
            return Err(said);
        }
        let left = self.model.as_ref().map_or(0, |m| m.model.edited().len());
        Ok(json!({
            "saved": true,
            "file": target,
            "message": said,
            "files_with_unsaved_changes": left,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_bare_name_goes_in_the_models_folder() {
        let model = Path::new("/m/gbc/lift.ldr");
        assert_eq!(resolve("lift 2.ldr", Some(model)).unwrap(), Path::new("/m/gbc/lift 2.ldr"));
        assert!(resolve("lift 2.ldr", None).is_err());
        assert!(resolve("  ", Some(model)).is_err());
    }
}
