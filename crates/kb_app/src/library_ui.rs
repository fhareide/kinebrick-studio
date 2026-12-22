//! The Settings dialog's Parts library section: a chooser each for the official library and the
//! unofficial parts, laid out as in tex2ldraw, with *Download latest* on both, and a list of extra
//! folders and zips. The library in use
//! changes all at once: a new one is opened on a worker while the old one carries on, and the app
//! only takes it once it has opened ([`crate::App`]'s `use_library`).

use crate::help::HelpExt;
use crate::library_download::{Download, Stage, Which, date};
use crate::theme::P;
use egui::{ProgressBar, TextEdit};
use kb_ldraw::{Library, LibraryChoice, RootKind, RootSource};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::mpsc::{Receiver, channel};
use std::time::UNIX_EPOCH;

const NOT_OFFICIAL: &str = "No LDConfig.ldr and parts folder here (a folder or complete.zip)";
const NOT_UNOFFICIAL: &str = "No parts or p folder here (a folder or ldrawunf.zip)";
const NOT_EXTRA: &str = "No parts here: it needs parts or p folders, or .dat files of its own";
const EXTRA_GONE: &str = "Not found: left out until it is back";

/// What the dialog asks of the app this frame.
#[derive(Debug, Default)]
pub struct Actions {
    /// Pick a folder (or a zip, with `true`) for one half of the library.
    pub browse: Option<(Which, bool)>,
    /// Pick a folder (or a zip, with `true`) to add to the extra parts.
    pub add_extra: Option<bool>,
    /// A folder or zip to add to the extra parts, with no dialog (`--ui-actions`).
    pub added_extra: Option<PathBuf>,
    pub remove_extra: Option<usize>,
    pub download: Option<Which>,
    pub cancel: bool,
}

/// A library being opened on a worker.
struct Opening {
    choice: LibraryChoice,
    /// The dialog's Save asked for it (else a download did).
    saving: bool,
    rx: Receiver<Result<Arc<Library>, String>>,
}

/// A line under a chooser: how it looks, and what it says.
#[derive(Debug, Clone, PartialEq)]
enum Status {
    Ok(String),
    Bad(String),
    Note(String),
}

/// The section's state between frames.
#[derive(Default)]
pub struct LibraryUi {
    pub download: Option<Download>,
    opening: Option<Opening>,
    /// A library that opened and waits for the open model's changes to be saved.
    pub ready: Option<Arc<Library>>,
    /// Why the last download or change didn't work (shown by Save: the section scrolls).
    pub error: Option<String>,
    /// `--library`, which goes over the Settings for this run.
    pinned: Option<PathBuf>,
    /// What the status lines were worked out for.
    checked: Option<(LibraryChoice, [Status; 2], Vec<Status>)>,
}

impl LibraryUi {
    pub fn new(pinned: Option<PathBuf>) -> Self {
        Self { pinned, ..Default::default() }
    }

    /// Whether a library is being opened.
    pub fn opening(&self) -> bool {
        self.opening.is_some()
    }

    /// Reads the status lines again (the dialog opened, or the files changed).
    pub fn forget_checks(&mut self) {
        self.checked = None;
    }

    pub fn start_download(&mut self, which: Which) {
        if self.download.is_none() {
            self.error = None;
            self.download = Some(Download::start(which, kb_sim::library_dir()));
        }
    }

    /// Opens `choice` on a worker; the library in use carries on meanwhile.
    pub fn open(&mut self, choice: LibraryChoice, saving: bool) {
        self.error = None;
        let (tx, rx) = channel();
        let c = choice.clone();
        std::thread::spawn(move || {
            let _ = tx.send(check(&c).and_then(|()| kb_sim::open_chosen(&c)));
        });
        self.opening = Some(Opening { choice, saving, rx });
    }

    /// A download that has just ended: its file when it worked. Waits while a library is opening.
    pub fn finished_download(&mut self) -> Option<(Which, PathBuf)> {
        if self.opening.is_some() {
            return None;
        }
        let d = self.download.as_ref()?;
        match d.stage() {
            Stage::Done(path) => {
                let which = d.which;
                self.download = None;
                Some((which, path))
            }
            Stage::Failed(e) => {
                self.error = Some(e);
                self.download = None;
                None
            }
            _ => None,
        }
    }

    /// A library that has just opened (or failed to): what was asked for, and whether Save asked.
    pub fn finished_opening(&mut self) -> Option<(LibraryChoice, bool, Result<Arc<Library>, String>)> {
        let o = self.opening.as_ref()?;
        let result = o.rx.try_recv().ok()?;
        let o = self.opening.take()?;
        Some((o.choice, o.saving, result))
    }

    /// The section. `ui` is the dialog; a library opening keeps the choosers still.
    pub fn section(&mut self, ui: &mut egui::Ui, s: &mut LibraryChoice, act: &mut Actions) {
        if self.checked.as_ref().is_none_or(|(c, ..)| c != s) {
            self.checked = Some((s.clone(), statuses(s), extra_statuses(s)));
        }
        let (lines, extras) = self.checked.as_ref().map(|(_, l, e)| (l.clone(), e.clone())).expect("just set");
        if let Some(p) = &self.pinned {
            ui.colored_label(P.warn, format!("This run uses --library {}; the choices below apply from the next start.", p.display()));
        }
        let idle = self.opening.is_none();
        let downloading = self.download.is_some();
        ui.add_enabled_ui(idle, |ui| {
            chooser(
                ui,
                s,
                Which::Official,
                "(folder with LDConfig.ldr, parts, p, or complete.zip)",
                "Found by itself when left empty",
                &lines[0],
                downloading,
                act,
            );
            ui.add_space(4.0);
            chooser(
                ui,
                s,
                Which::Unofficial,
                "(Parts Tracker folder with parts, p, or ldrawunf.zip; optional)",
                "Also found in the library's unofficial folder or next to it",
                &lines[1],
                downloading,
                act,
            );
            ui.add_space(4.0);
            extra_list(ui, s, &extras, act);
        });
        if let Some(d) = &self.download {
            ui.horizontal(|ui| {
                if ui.button("Cancel").on_hover_text("Stops the download and removes what came so far").clicked() {
                    act.cancel = true;
                }
                ui.add(progress(d));
            });
        }
        if !idle {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label("Reading the new parts…");
            });
        }
    }
}

fn progress(d: &Download) -> ProgressBar {
    let mb = |b: u64| b as f64 / 1e6;
    let file = d.which.file();
    match d.stage() {
        Stage::Downloading(done, Some(total)) if total > 0 => ProgressBar::new((done as f64 / total as f64) as f32).text(format!(
            "Downloading {file} from library.ldraw.org: {:.0} of {:.0} MB",
            mb(done),
            mb(total)
        )),
        Stage::Downloading(done, _) => ProgressBar::new(0.0).animate(true).text(format!("Downloading {file}: {:.0} MB", mb(done))),
        _ => ProgressBar::new(1.0).animate(true).text(format!("Checking {file}…")),
    }
}

/// One chooser, as in tex2ldraw: title and hint, the path with its buttons, the status line.
#[allow(clippy::too_many_arguments)]
fn chooser(
    ui: &mut egui::Ui,
    s: &mut LibraryChoice,
    which: Which,
    hint: &str,
    empty: &str,
    status: &Status,
    downloading: bool,
    act: &mut Actions,
) {
    ui.horizontal_wrapped(|ui| {
        ui.label(which.title());
        ui.weak(hint);
    });
    let row = egui::vec2(ui.available_width(), ui.spacing().interact_size.y);
    ui.allocate_ui_with_layout(row, egui::Layout::right_to_left(egui::Align::Center), |ui| {
        let tip = match which {
            Which::Official => {
                "Downloads the latest complete.zip from library.ldraw.org (about 150 MB) and uses it. The zip is read as it is, not unpacked."
            }
            Which::Unofficial => {
                "Downloads the Parts Tracker's ldrawunf.zip (about 90 MB, updated there every day) and uses it, so parts submitted since can be used"
            }
        };
        if ui.add_enabled(!downloading, egui::Button::new("Download latest")).on_hover_text(tip).clicked() {
            act.download = Some(which);
        }
        if ui.button("Zip…").on_hover_text("Choose a zip").clicked() {
            act.browse = Some((which, true));
        }
        if ui.button("Browse…").on_hover_text("Choose a folder").clicked() {
            act.browse = Some((which, false));
        }
        let path = which.get(s);
        let mut text = path.as_deref().map(|p| p.display().to_string()).unwrap_or_default();
        if ui.add(TextEdit::singleline(&mut text).hint_text(empty).desired_width(f32::INFINITY)).changed() {
            *path = (!text.is_empty()).then(|| PathBuf::from(text));
        }
    });
    status_line(ui, status);
}

/// The extra folders and zips, each with its status line and a way out, and the buttons to add more.
fn extra_list(ui: &mut egui::Ui, s: &mut LibraryChoice, statuses: &[Status], act: &mut Actions) {
    ui.horizontal_wrapped(|ui| {
        ui.label("Extra parts").help("parts-library");
        ui.weak("(any number of folders with parts and p, or of .dat files, or zips; optional)");
    });
    for (i, (path, status)) in s.extra.iter().zip(statuses).enumerate() {
        let row = egui::vec2(ui.available_width(), ui.spacing().interact_size.y);
        ui.allocate_ui_with_layout(row, egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if ui.button("Remove").on_hover_text("Takes these parts out of the library; the files stay").clicked() {
                act.remove_extra = Some(i);
            }
            // The name first: paths are long, and it is their end that says which folder it is.
            let name = path.file_name().map_or_else(|| path.display().to_string(), |n| n.to_string_lossy().into_owned());
            let parent = path.parent().map(|p| p.display().to_string()).unwrap_or_default();
            ui.add(egui::Label::new(format!("{name}  ({parent})")).truncate()).on_hover_text(path.display().to_string());
        });
        status_line(ui, status);
    }
    ui.horizontal(|ui| {
        if ui.button("Add folder…").help("parts-library").clicked() {
            act.add_extra = Some(false);
        }
        if ui.button("Add zip…").help("parts-library").clicked() {
            act.add_extra = Some(true);
        }
    });
}

fn status_line(ui: &mut egui::Ui, status: &Status) {
    match status {
        Status::Ok(t) => ui.colored_label(P.ok, t),
        Status::Bad(t) => ui.colored_label(ui.visuals().error_fg_color, t),
        Status::Note(t) => ui.weak(t),
    };
}

/// The name and date of a root, for the status lines: `complete.zip, 26 Oct 2026`.
fn label(source: &RootSource) -> String {
    const MONTHS: [&str; 12] = ["Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"];
    let name = |p: &Path| p.file_name().map_or_else(|| p.display().to_string(), |n| n.to_string_lossy().into_owned());
    match source {
        RootSource::Dir(p) | RootSource::Flat(p) => name(p),
        RootSource::Zip(p) => {
            let modified = std::fs::metadata(p).and_then(|m| m.modified()).ok();
            match modified.and_then(|t| t.duration_since(UNIX_EPOCH).ok()) {
                Some(t) => {
                    let (y, m, d) = date(t.as_secs());
                    format!("{}, {d} {} {y}", name(p), MONTHS[m as usize - 1])
                }
                None => name(p),
            }
        }
    }
}

/// 12345 as `12,345`.
fn thousands(n: usize) -> String {
    let digits = n.to_string();
    let mut out = String::new();
    for (i, c) in digits.chars().enumerate() {
        if i > 0 && (digits.len() - i).is_multiple_of(3) {
            out.push(',');
        }
        out.push(c);
    }
    out
}

/// `1 part`, `12,345 parts`.
fn count(n: usize, what: &str) -> String {
    format!("{} {what}{}", thousands(n), if n == 1 { "" } else { "s" })
}

/// Refuses a chosen folder or zip that isn't what it was chosen for. An extra one that is gone
/// is let through: a drive that isn't plugged in shouldn't stop the rest changing.
fn check(choice: &LibraryChoice) -> Result<(), String> {
    let roots = choice.config().roots;
    let root = |kind| roots.iter().find(|r| r.kind == kind).map(|r| &r.source);
    if choice.official.is_some() && !root(RootKind::Official).is_some_and(|r| kb_ldraw::contents(r).is_ok_and(|c| c.is_official())) {
        return Err(NOT_OFFICIAL.into());
    }
    if choice.unofficial.is_some() && !root(RootKind::Unofficial).is_some_and(|r| kb_ldraw::contents(r).is_ok_and(|c| c.is_unofficial())) {
        return Err(NOT_UNOFFICIAL.into());
    }
    if let Some(p) = choice.unusable_extras().iter().find(|p| p.exists()) {
        return Err(format!("{}: {NOT_EXTRA}", p.display()));
    }
    if roots.is_empty() {
        return Err("No LDraw library found: unofficial and extra parts go with one. Choose or download it above.".into());
    }
    Ok(())
}

fn statuses(choice: &LibraryChoice) -> [Status; 2] {
    let roots = choice.config().roots;
    let official = roots.iter().find(|r| r.kind != RootKind::Unofficial).map(|r| &r.source);
    let unofficial: Vec<&RootSource> = roots.iter().filter(|r| r.kind == RootKind::Unofficial).map(|r| &r.source).collect();
    let library = match (&choice.official, official) {
        (Some(_), Some(r)) if kb_ldraw::contents(r).is_ok_and(|c| c.is_official()) => {
            Status::Ok(format!("LDraw library found ({})", label(r)))
        }
        (Some(_), _) => Status::Bad(NOT_OFFICIAL.into()),
        (None, Some(RootSource::Dir(p) | RootSource::Zip(p) | RootSource::Flat(p))) => {
            Status::Ok(format!("LDraw library found by itself ({})", p.display()))
        }
        (None, None) => Status::Bad("None found: choose a folder or complete.zip, or download the latest".into()),
    };
    let found = |r: &RootSource| kb_ldraw::contents(r).map_or(0, |c| c.parts);
    let count: usize = unofficial.iter().map(|r| found(r)).sum();
    let parts =
        if choice.unofficial.is_some() && !unofficial.first().is_some_and(|r| kb_ldraw::contents(r).is_ok_and(|c| c.is_unofficial())) {
            Status::Bad(NOT_UNOFFICIAL.into())
        } else if count > 0 {
            let names: Vec<String> = unofficial.iter().map(|r| label(r)).collect();
            Status::Ok(format!("{} unofficial parts ({})", thousands(count), names.join("; ")))
        } else {
            Status::Note("Optional: the Parts Tracker's unofficial parts (a folder or ldrawunf.zip)".into())
        };
    [library, parts]
}

/// A line for each extra folder or zip: what it holds, or why it is no use.
fn extra_statuses(choice: &LibraryChoice) -> Vec<Status> {
    let line = |p: &PathBuf| match kb_ldraw::contents(&kb_ldraw::extra_source(p)) {
        _ if !p.exists() => Status::Bad(EXTRA_GONE.into()),
        Ok(c) if c.parts > 0 => Status::Ok(count(c.parts, "part")),
        Ok(c) if c.primitives > 0 => Status::Ok(count(c.primitives, "primitive")),
        _ => Status::Bad(NOT_EXTRA.into()),
    };
    choice.extra.iter().map(line).collect()
}

/// The warning at the start for extra parts that can't be read, if any.
pub fn extras_warning(choice: &LibraryChoice) -> Option<String> {
    let names: Vec<String> = choice.unusable_extras().iter().map(|p| p.display().to_string()).collect();
    (!names.is_empty()).then(|| format!("Left out these extra parts, as they can't be read: {}", names.join("; ")))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    fn write_zip(path: &Path, names: &[&str]) {
        let mut z = zip::ZipWriter::new(std::fs::File::create(path).expect("made"));
        for n in names {
            z.start_file(*n, zip::write::SimpleFileOptions::default()).expect("started");
            z.write_all(b"0 Title\r\n").expect("written");
        }
        z.finish().expect("finished");
    }

    #[test]
    fn the_status_lines_say_what_a_choice_holds() {
        let dir = tempfile::tempdir().expect("made");
        let (complete, unf, other) = (dir.path().join("complete.zip"), dir.path().join("ldrawunf.zip"), dir.path().join("x.zip"));
        write_zip(&complete, &["ldraw/LDConfig.ldr", "ldraw/parts/3001.dat"]);
        write_zip(&unf, &["parts/1.dat", "parts/2.dat"]);
        write_zip(&other, &["readme.txt"]);
        let c = LibraryChoice { official: Some(complete.clone()), ..Default::default() };
        let [lib, parts] = statuses(&c);
        assert!(matches!(lib, Status::Ok(t) if t.starts_with("LDraw library found (complete.zip, ")));
        assert!(matches!(parts, Status::Ok(t) if t.starts_with("2 unofficial parts (ldrawunf.zip, ")));
        assert_eq!(check(&c), Ok(()));

        let wrong = LibraryChoice { official: Some(other.clone()), ..Default::default() };
        assert_eq!(statuses(&wrong)[0], Status::Bad(NOT_OFFICIAL.into()));
        assert_eq!(check(&wrong), Err(NOT_OFFICIAL.into()));

        let wrong = LibraryChoice { official: Some(complete), unofficial: Some(other), ..Default::default() };
        assert_eq!(statuses(&wrong)[1], Status::Bad(NOT_UNOFFICIAL.into()));
        assert_eq!(check(&wrong), Err(NOT_UNOFFICIAL.into()));
    }

    #[test]
    fn extra_folders_say_what_they_hold_and_only_a_gone_one_is_let_through() {
        let dir = tempfile::tempdir().expect("made");
        let (complete, flat, pack, prims, empty, gone) = (
            dir.path().join("complete.zip"),
            dir.path().join("flat"),
            dir.path().join("pack.zip"),
            dir.path().join("prims"),
            dir.path().join("empty"),
            dir.path().join("gone"),
        );
        write_zip(&complete, &["ldraw/LDConfig.ldr", "ldraw/parts/3001.dat"]);
        write_zip(&pack, &["parts/1.dat", "parts/2.dat"]);
        for d in [&flat, &prims.join("p"), &empty] {
            std::fs::create_dir_all(d).expect("made");
        }
        std::fs::write(flat.join("custom.dat"), "0 Custom\r\n").expect("written");
        std::fs::write(prims.join("p/x.dat"), "0 Primitive\r\n").expect("written");
        let choice = |extra: &[&PathBuf]| LibraryChoice {
            official: Some(complete.clone()),
            extra: extra.iter().map(|p| p.to_path_buf()).collect(),
            ..Default::default()
        };
        let all = choice(&[&flat, &pack, &prims, &empty, &gone]);
        assert_eq!(
            extra_statuses(&all),
            [
                Status::Ok("1 part".into()),
                Status::Ok("2 parts".into()),
                Status::Ok("1 primitive".into()),
                Status::Bad(NOT_EXTRA.into()),
                Status::Bad(EXTRA_GONE.into()),
            ]
        );
        assert_eq!(check(&all), Err(format!("{}: {NOT_EXTRA}", empty.display())));
        assert_eq!(check(&choice(&[&flat, &gone])), Ok(()));
        let warned = extras_warning(&choice(&[&flat, &gone])).expect("warned");
        assert!(warned.contains(&gone.display().to_string()) && !warned.contains(&flat.display().to_string()));
        assert_eq!(extras_warning(&choice(&[&flat])), None);
    }

    #[test]
    fn a_failed_opening_keeps_the_library_in_use_and_reports_why() {
        let dir = tempfile::tempdir().expect("made");
        let mut ui = LibraryUi::default();
        let bad = LibraryChoice { official: Some(dir.path().join("gone")), ..Default::default() };
        ui.open(bad.clone(), true);
        for _ in 0..1000 {
            if let Some((choice, saving, result)) = ui.finished_opening() {
                assert_eq!((choice, saving), (bad, true));
                assert_eq!(result.err().as_deref(), Some(NOT_OFFICIAL));
                assert!(!ui.opening());
                return;
            }
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        panic!("the library never finished opening");
    }

    #[test]
    fn big_numbers_read_with_commas() {
        assert_eq!(thousands(7), "7");
        assert_eq!(thousands(1234), "1,234");
        assert_eq!(thousands(1_234_567), "1,234,567");
    }
}
