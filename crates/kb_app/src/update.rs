//! Updates: a check when the app opens (at most once a day, Settings › General turns it off) and
//! Help › Check for updates. The check is one plain request to GitHub for the latest release of
//! the public releases repository; nothing about the user or their models is sent. A newer
//! version is shown in a dialog with its release notes, and **Update** fetches this platform's
//! package, checks it against the SHA-256 GitHub publishes for it, and then:
//! - an installed Windows build closes, runs the installer silently and starts again;
//! - the portable zip, the macOS disk image and the Linux tarball land in the Downloads folder,
//!   for the user to put in place (none of them can be swapped safely under a running app).

use crate::kit::{self, Btn};
use crate::settings::Settings;
use crate::theme;
use sha2::{Digest, Sha256};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// The latest release that isn't a pre-release or a draft.
const LATEST: &str = "https://api.github.com/repos/fhareide/kinebrick-studio-releases/releases/latest";
/// Where a release's packages are, and nothing else is fetched from.
const DOWNLOADS: &str = "https://github.com/fhareide/kinebrick-studio-releases/releases/download/";
/// The page shown when a release has no package this app can take by itself.
const RELEASES: &str = "https://github.com/fhareide/kinebrick-studio-releases/releases/latest";
/// The check at start runs again once this long has passed since the last one that answered.
const EVERY: u64 = 20 * 3600;

/// How this copy of the app was put on the computer, which decides what an update is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Package {
    /// The Windows installer (its uninstaller is beside the program).
    Installer,
    /// The portable Windows zip.
    Zip,
    /// The macOS disk image.
    Dmg,
    /// The Linux tarball.
    Tarball,
}

impl Package {
    /// This copy's package, or `None` on a platform no release is built for.
    pub fn here() -> Option<Self> {
        if cfg!(all(windows, target_arch = "x86_64")) {
            let installed =
                std::env::current_exe().ok().and_then(|e| e.parent().map(|d| d.join("unins000.exe").is_file())).unwrap_or(false);
            Some(if installed { Package::Installer } else { Package::Zip })
        } else if cfg!(target_os = "macos") {
            Some(Package::Dmg)
        } else if cfg!(all(target_os = "linux", target_arch = "x86_64")) {
            Some(Package::Tarball)
        } else {
            None
        }
    }

    /// How its file's name ends in a release (after `kinebrick-studio-<version>`).
    fn suffix(self) -> &'static str {
        match self {
            Package::Installer => "-windows-x86_64-setup.exe",
            Package::Zip => "-windows-x86_64.zip",
            Package::Dmg => "-macos-universal.dmg",
            Package::Tarball => "-linux-x86_64.tar.gz",
        }
    }
}

/// A release's package for this computer.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Asset {
    pub name: String,
    url: String,
    pub size: u64,
    /// Lower-case hex, as GitHub publishes it.
    sha256: String,
}

/// The latest release.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Release {
    /// Without the tag's `v`.
    pub version: String,
    /// The release's page, with its notes.
    pub notes: String,
    /// `None`: the release has no package for this computer, or none with a checksum.
    pub asset: Option<Asset>,
}

/// Reads GitHub's answer for a release. `package` picks the file; a file without a checksum, or
/// from anywhere but the releases repository, is left out.
pub fn parse_release(json: &str, package: Option<Package>) -> Result<Release, String> {
    let v: serde_json::Value = serde_json::from_str(json).map_err(|e| format!("The answer wasn't understood: {e}"))?;
    let tag = v["tag_name"].as_str().ok_or("The answer names no version.")?;
    let version = tag.trim_start_matches('v').to_string();
    parts(&version).ok_or_else(|| format!("The answer's version, {tag}, wasn't understood."))?;
    let notes = v["html_url"].as_str().filter(|u| u.starts_with("https://github.com/")).unwrap_or(RELEASES).to_string();
    let asset = package.and_then(|p| {
        v["assets"].as_array()?.iter().find_map(|a| {
            let name = a["name"].as_str()?;
            let url = a["browser_download_url"].as_str()?;
            let sha256 = a["digest"].as_str()?.strip_prefix("sha256:")?;
            let plain = !name.contains(['/', '\\']) && name.starts_with("kinebrick-studio-") && name.ends_with(p.suffix());
            let checksum = sha256.len() == 64 && sha256.bytes().all(|b| b.is_ascii_hexdigit());
            (plain && checksum && url.starts_with(DOWNLOADS)).then(|| Asset {
                name: name.to_string(),
                url: url.to_string(),
                size: a["size"].as_u64().unwrap_or(0),
                sha256: sha256.to_ascii_lowercase(),
            })
        })
    });
    Ok(Release { version, notes, asset })
}

/// A version's numbers and what follows them (`0.2.0-beta.1`: 0, 2, 0 and `beta.1`).
fn parts(v: &str) -> Option<([u64; 3], &str)> {
    let (core, pre) = v.split_once('-').unwrap_or((v, ""));
    let mut n = core.split('.').map(|s| s.parse::<u64>().ok());
    let out = [n.next()??, n.next()??, n.next()??];
    n.next().is_none().then_some((out, pre))
}

/// Whether version `a` is newer than `b`. A pre-release is older than its release; two
/// pre-releases of one version go by their parts, numbers as numbers.
pub fn newer(a: &str, b: &str) -> bool {
    let (Some((an, ap)), Some((bn, bp))) = (parts(a), parts(b)) else { return false };
    if an != bn {
        return an > bn;
    }
    match (ap.is_empty(), bp.is_empty()) {
        (true, true) | (false, true) => false,
        (true, false) => true,
        (false, false) => {
            let key = |s: &str| s.split('.').map(|p| p.parse::<u64>().map_err(|_| p.to_string())).collect::<Vec<_>>();
            // A number sorts before a word, as in semver (`Ok` before `Err` here).
            let (x, y) = (key(ap), key(bp));
            let ord = x.iter().zip(&y).map(|(p, q)| match (p, q) {
                (Ok(p), Ok(q)) => p.cmp(q),
                (Err(p), Err(q)) => p.cmp(q),
                (Ok(_), Err(_)) => std::cmp::Ordering::Less,
                (Err(_), Ok(_)) => std::cmp::Ordering::Greater,
            });
            ord.into_iter().find(|o| o.is_ne()).unwrap_or(x.len().cmp(&y.len())).is_gt()
        }
    }
}

/// Asks GitHub for the latest release. The request carries the app's name and version and
/// nothing else.
fn fetch_latest() -> Result<Release, String> {
    let agent: ureq::Agent = ureq::Agent::config_builder().timeout_global(Some(Duration::from_secs(15))).build().into();
    let mut response = agent
        .get(LATEST)
        .header("User-Agent", concat!("kinebrick-studio/", env!("CARGO_PKG_VERSION")))
        .header("Accept", "application/vnd.github+json")
        .call()
        .map_err(|e| format!("GitHub didn't answer: {e}"))?;
    let text = response.body_mut().with_config().limit(4 << 20).read_to_string().map_err(|e| format!("GitHub's answer stopped: {e}"))?;
    parse_release(&text, Package::here())
}

fn now() -> u64 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs())
}

type Shared<T> = Arc<Mutex<T>>;
/// A check's answer, once its worker has it.
type Answer = Shared<Option<Result<Release, String>>>;

/// A download running on a worker. Dropping it stops it.
#[derive(Debug)]
struct Download {
    /// Bytes so far, then where the checked file is or why there is none.
    state: Shared<(u64, Option<Result<PathBuf, String>>)>,
    cancel: Arc<AtomicBool>,
}

impl Download {
    fn start(asset: Asset, dir: PathBuf) -> Self {
        let state = Arc::new(Mutex::new((0, None)));
        let cancel = Arc::new(AtomicBool::new(false));
        let (s, c) = (state.clone(), cancel.clone());
        std::thread::spawn(move || {
            let r = fetch(&asset, &dir, &s, &c);
            s.lock().expect("poisoned").1 = Some(r);
        });
        Self { state, cancel }
    }
}

impl Drop for Download {
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
}

fn sha256_of(path: &Path) -> Option<String> {
    let mut file = std::fs::File::open(path).ok()?;
    let mut hash = Sha256::new();
    let mut buf = vec![0; 1 << 20];
    loop {
        let n = file.read(&mut buf).ok()?;
        if n == 0 {
            break;
        }
        hash.update(&buf[..n]);
    }
    Some(hash.finalize().iter().map(|b| format!("{b:02x}")).collect())
}

/// Fetches `asset` into `dir` under its own name. It is written beside its place and moved there
/// only once its checksum matches, so a stopped or wrong download leaves nothing. A file already
/// there that matches is used as it is.
fn fetch(asset: &Asset, dir: &Path, state: &Mutex<(u64, Option<Result<PathBuf, String>>)>, cancel: &AtomicBool) -> Result<PathBuf, String> {
    std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let out = dir.join(&asset.name);
    if sha256_of(&out).is_some_and(|h| h == asset.sha256) {
        return Ok(out);
    }
    let part = dir.join(format!("{}.part", asset.name));
    let r =
        fetch_to(asset, &part, state, cancel).and_then(|()| std::fs::rename(&part, &out).map_err(|e| format!("{}: {e}", out.display())));
    if r.is_err() {
        let _ = std::fs::remove_file(&part);
    }
    r.map(|()| out)
}

fn fetch_to(asset: &Asset, part: &Path, state: &Mutex<(u64, Option<Result<PathBuf, String>>)>, cancel: &AtomicBool) -> Result<(), String> {
    let mut file = std::fs::File::create(part).map_err(|e| format!("{}: {e}", part.display()))?;
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .timeout_connect(Some(Duration::from_secs(30)))
        .timeout_recv_response(Some(Duration::from_secs(60)))
        .timeout_recv_body(Some(Duration::from_secs(4 * 3600)))
        .build()
        .into();
    let response = agent
        .get(&asset.url)
        .header("User-Agent", concat!("kinebrick-studio/", env!("CARGO_PKG_VERSION")))
        .call()
        .map_err(|e| format!("Could not reach the download: {e}"))?;
    let mut body = response.into_body();
    let mut reader = body.with_config().limit(asset.size.max(1 << 20) * 2).reader();
    let mut hash = Sha256::new();
    let mut buf = vec![0; 1 << 20];
    let mut done = 0;
    loop {
        if cancel.load(Ordering::Relaxed) {
            return Err("Cancelled".into());
        }
        let n = reader.read(&mut buf).map_err(|e| format!("The download stopped: {e}"))?;
        if n == 0 {
            break;
        }
        hash.update(&buf[..n]);
        file.write_all(&buf[..n]).map_err(|e| format!("{}: {e}", part.display()))?;
        done += n as u64;
        state.lock().expect("poisoned").0 = done;
    }
    drop(file);
    let got: String = hash.finalize().iter().map(|b| format!("{b:02x}")).collect();
    if got != asset.sha256 {
        return Err("The download didn't match its checksum, so it wasn't kept.".into());
    }
    Ok(())
}

/// Where an installer waits until it has run (it is of no use to the user afterwards).
fn installer_dir() -> PathBuf {
    kb_sim::paths::cache_dir().join("updates")
}

/// The user's Downloads folder, or the app's own folder for updates when there is none.
fn downloads_dir() -> PathBuf {
    let env = |k: &str| std::env::var_os(k).map(PathBuf::from);
    let dir = if cfg!(windows) {
        env("USERPROFILE").map(|h| h.join("Downloads"))
    } else {
        env("XDG_DOWNLOAD_DIR").or_else(|| env("HOME").map(|h| h.join("Downloads")))
    };
    dir.filter(|d| d.is_dir()).unwrap_or_else(installer_dir)
}

/// Installers of versions this app is already at (or past) go: they ran.
fn sweep_installers(this: &str) {
    let Ok(entries) = std::fs::read_dir(installer_dir()) else { return };
    for e in entries.flatten() {
        let name = e.file_name().to_string_lossy().into_owned();
        let version = name.strip_prefix("kinebrick-studio-").and_then(|n| n.strip_suffix(Package::Installer.suffix()));
        if version.is_none_or(|v| !newer(v, this)) {
            let _ = std::fs::remove_file(e.path());
        }
    }
}

/// Starts the installer so that it outlives this app: it waits a moment for the app to close,
/// installs without questions (its progress shows), and starts the app again if it went well.
/// The installer is told to update the copy that is running (its folder, and whether it is this
/// user's or everyone's): left to itself, with two copies on the computer it picks everyone's.
/// The caller closes the app right after.
#[cfg(windows)]
pub fn run_installer(setup: &Path) -> Result<(), String> {
    launch(setup, &std::env::current_exe().map_err(|e| e.to_string())?)
}

/// [`run_installer`], naming the program to start afterwards.
#[cfg(windows)]
fn launch(setup: &Path, app: &Path) -> Result<(), String> {
    use std::os::windows::process::CommandExt;
    const CREATE_NO_WINDOW: u32 = 0x0800_0000;
    let dir = app.parent().ok_or("The app has no folder.")?;
    // A folder this user can write to is their own install; any other is everyone's, and the
    // installer asks Windows for the rights.
    let probe = dir.join(format!("update-{}.tmp", std::process::id()));
    let own = std::fs::write(&probe, b"").is_ok();
    let _ = std::fs::remove_file(&probe);
    // The paths go in through the environment, so nothing in them is read as a command.
    std::process::Command::new("cmd")
        .raw_arg(
            r#"/d /c "ping -n 2 127.0.0.1 >nul & "%KB_UPDATE_SETUP%" /SILENT /NORESTART %KB_UPDATE_MODE% "/DIR=%KB_UPDATE_DIR%" && start "" "%KB_UPDATE_APP%"""#,
        )
        .env("KB_UPDATE_SETUP", setup)
        .env("KB_UPDATE_APP", app)
        .env("KB_UPDATE_DIR", dir)
        .env("KB_UPDATE_MODE", if own { "/CURRENTUSER" } else { "/ALLUSERS" })
        .creation_flags(CREATE_NO_WINDOW)
        .spawn()
        .map(|_| ())
        .map_err(|e| format!("Could not start the installer: {e}"))
}

#[cfg(not(windows))]
pub fn run_installer(_setup: &Path) -> Result<(), String> {
    Err("Only the Windows installer installs by itself.".into())
}

/// What the dialog shows.
#[derive(Debug)]
enum Dialog {
    /// Help › Check for updates is waiting for the answer.
    Checking,
    UpToDate,
    CheckFailed(String),
    Found(Release),
    Downloading(Release, Download),
    DownloadFailed(Release, String),
    /// A package in the Downloads folder, checked.
    Saved(Release, PathBuf),
}

/// What [`UpdateUi::show`] asks of the app.
#[derive(Debug, Default)]
pub struct Outcome {
    /// The settings changed (the time of the check, a version skipped): save them.
    pub save: bool,
    /// Close, and run this installer on the way out ([`run_installer`]).
    pub install: Option<PathBuf>,
}

/// The update check and its dialog.
#[derive(Debug)]
pub struct UpdateUi {
    /// This app's version (`--update-from` names another, to try an update).
    this: String,
    package: Option<Package>,
    /// A check running, and whether it was asked for (Help menu): one at start is quiet unless it
    /// finds a newer version.
    check: Option<(bool, Answer)>,
    dialog: Option<Dialog>,
    /// `--update-from`: a version skipped is offered all the same.
    pretend: bool,
}

impl UpdateUi {
    /// At start: checks if the setting is on and the last check is old enough. `allowed` is off
    /// for scripted and measured runs. `pretend` (`--update-from <version>`) checks regardless,
    /// as if this were that version.
    pub fn at_start(settings: &Settings, allowed: bool, pretend: Option<String>) -> Self {
        let mut ui = UpdateUi {
            this: pretend.clone().unwrap_or_else(|| env!("CARGO_PKG_VERSION").to_string()),
            package: Package::here(),
            check: None,
            dialog: None,
            pretend: pretend.is_some(),
        };
        let due = now().saturating_sub(settings.update_checked) >= EVERY;
        if pretend.is_some() || (allowed && settings.update_check && due) {
            ui.start_check(false);
        }
        ui
    }

    /// Help › Check for updates: asks now, and says what it found either way.
    pub fn check_now(&mut self) {
        if self.dialog.is_none() {
            self.dialog = Some(Dialog::Checking);
            self.start_check(true);
        }
    }

    fn start_check(&mut self, asked: bool) {
        let result = Arc::new(Mutex::new(None));
        let r = result.clone();
        let this = self.this.clone();
        std::thread::spawn(move || {
            sweep_installers(&this);
            let found = fetch_latest();
            *r.lock().expect("poisoned") = Some(found);
        });
        self.check = Some((asked, result));
    }

    /// Whether a worker is running, so the window keeps drawing to see it finish.
    pub fn busy(&self) -> bool {
        self.check.is_some() || matches!(self.dialog, Some(Dialog::Downloading(..)))
    }

    /// Takes a finished check: the dialog for a newer version, or for anything when asked.
    fn poll_check(&mut self, settings: &mut Settings, out: &mut Outcome) {
        let Some((asked, result)) = &self.check else { return };
        let Some(found) = result.lock().expect("poisoned").take() else { return };
        let asked = *asked;
        self.check = None;
        // A check at start that was cancelled (the Checking dialog closed) says nothing.
        let waiting = matches!(self.dialog, Some(Dialog::Checking));
        match found {
            Ok(release) => {
                settings.update_checked = now();
                out.save = true;
                let is_newer = newer(&release.version, &self.this);
                let skipped = !asked && !self.pretend && settings.update_skip == release.version;
                if is_newer && !skipped && (waiting || !asked) && (waiting || self.dialog.is_none()) {
                    self.dialog = Some(Dialog::Found(release));
                } else if waiting {
                    self.dialog = Some(Dialog::UpToDate);
                }
            }
            Err(e) if waiting => self.dialog = Some(Dialog::CheckFailed(e)),
            // Offline at start: quiet, and the next start tries again.
            Err(_) => {}
        }
    }

    /// Takes a finished download: an installer is run, any other package is shown.
    fn poll_download(&mut self, out: &mut Outcome) {
        let Some(Dialog::Downloading(_, d)) = &self.dialog else { return };
        let Some(done) = d.state.lock().expect("poisoned").1.take() else { return };
        let Some(Dialog::Downloading(release, _)) = self.dialog.take() else { return };
        match done {
            Ok(path) if self.package == Some(Package::Installer) => out.install = Some(path),
            Ok(path) => self.dialog = Some(Dialog::Saved(release, path)),
            Err(e) => self.dialog = Some(Dialog::DownloadFailed(release, e)),
        }
    }

    fn start_download(&mut self, release: Release) {
        let Some(asset) = release.asset.clone() else { return };
        let dir = if self.package == Some(Package::Installer) { installer_dir() } else { downloads_dir() };
        self.dialog = Some(Dialog::Downloading(release, Download::start(asset, dir)));
    }

    /// Draws the dialog, if there is one, and takes what the workers have finished.
    pub fn show(&mut self, ctx: &egui::Context, settings: &mut Settings) -> Outcome {
        let mut out = Outcome::default();
        self.poll_check(settings, &mut out);
        self.poll_download(&mut out);
        let Some(dialog) = &self.dialog else { return out };
        let mut next = Next::Stay;
        egui::Modal::new(egui::Id::unique("update dialog")).frame(kit::dialog_frame()).show(ctx, |ui| {
            ui.set_width(460.0);
            next = match dialog {
                Dialog::Checking => checking(ui),
                Dialog::UpToDate => {
                    kit::dialog_title(ui, "Kinebrick Studio is up to date");
                    kit::text(ui, format!("You have {}, the latest version.", self.this), theme::P.text);
                    close_only(ui)
                }
                Dialog::CheckFailed(e) => {
                    kit::dialog_title(ui, "Could not check for updates");
                    kit::text(ui, e.as_str(), theme::P.text);
                    ui.add_space(theme::space::S);
                    kit::text(ui, "Check that this computer is online, then try again.", theme::P.text_weak);
                    let a = kit::DialogButtons::new(Btn::primary("Try again")).cancel("Close").show(ui);
                    if a.confirm {
                        Next::CheckAgain
                    } else if a.cancel {
                        Next::Close
                    } else {
                        Next::Stay
                    }
                }
                Dialog::Found(release) => found(ui, release, &self.this, self.package),
                Dialog::Downloading(release, d) => downloading(ui, release, d),
                Dialog::DownloadFailed(release, e) => {
                    kit::dialog_title(ui, &format!("Could not download {}", release.version));
                    kit::text(ui, e.as_str(), theme::P.text);
                    ui.add_space(theme::space::S);
                    kit::text(ui, "Nothing was changed. You can try again, or get it from the download page.", theme::P.text_weak);
                    let a =
                        kit::DialogButtons::new(Btn::primary("Try again")).cancel("Close").left(Btn::ghost("Open download page")).show(ui);
                    if a.left {
                        ui.ctx().open_url(egui::OpenUrl::new_tab(&release.notes));
                    }
                    if a.confirm {
                        Next::Download
                    } else if a.cancel {
                        Next::Close
                    } else {
                        Next::Stay
                    }
                }
                Dialog::Saved(release, path) => saved(ui, release, path, self.package),
            };
        });
        match next {
            Next::Stay => {}
            Next::Close => {
                // Closing the wait for a check leaves the check to end quietly.
                self.dialog = None;
            }
            Next::CheckAgain => {
                self.dialog = Some(Dialog::Checking);
                self.start_check(true);
            }
            Next::Skip => {
                if let Some(Dialog::Found(r)) = self.dialog.take() {
                    settings.update_skip = r.version;
                    out.save = true;
                }
            }
            Next::Download => match self.dialog.take() {
                Some(Dialog::Found(r) | Dialog::DownloadFailed(r, _)) => self.start_download(r),
                other => self.dialog = other,
            },
        }
        out
    }
}

/// What a dialog's buttons ask for.
enum Next {
    Stay,
    Close,
    CheckAgain,
    Skip,
    Download,
}

fn close_only(ui: &mut egui::Ui) -> Next {
    ui.add_space(theme::space::XXL);
    let esc = ui.input(|i| i.key_pressed(egui::Key::Escape) || i.key_pressed(egui::Key::Enter));
    let mut clicked = false;
    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| clicked = ui.add(Btn::primary("Close")).clicked());
    if clicked || esc { Next::Close } else { Next::Stay }
}

fn checking(ui: &mut egui::Ui) -> Next {
    kit::dialog_title(ui, "Checking for updates…");
    ui.horizontal(|ui| {
        ui.spinner();
        kit::text(ui, "Asking GitHub for the latest release.", theme::P.text_weak);
    });
    ui.add_space(theme::space::XXL);
    let esc = ui.input(|i| i.key_pressed(egui::Key::Escape));
    let mut clicked = false;
    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| clicked = ui.add(Btn::ghost("Cancel")).clicked());
    if clicked || esc { Next::Close } else { Next::Stay }
}

fn mb(bytes: u64) -> String {
    format!("{:.0} MB", bytes as f64 / 1e6)
}

fn found(ui: &mut egui::Ui, release: &Release, this: &str, package: Option<Package>) -> Next {
    kit::dialog_title(ui, &format!("Kinebrick Studio {} is available", release.version));
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = theme::space::S;
        kit::text(ui, format!("You have {this}."), theme::P.text);
        if ui.link("Release notes").on_hover_text(&release.notes).clicked() {
            ui.ctx().open_url(egui::OpenUrl::new_tab(&release.notes));
        }
    });
    ui.add_space(theme::space::S);
    let (what, primary) = match (package, &release.asset) {
        (Some(Package::Installer), Some(a)) => (
            format!(
                "Update downloads the installer ({}), checks it and installs it. Kinebrick closes and starts again when it is done.",
                mb(a.size)
            ),
            "Update",
        ),
        (Some(Package::Zip), Some(a)) => (
            format!(
                "Download saves the portable zip ({}) in your Downloads folder and checks it. Unpack it in place of this folder.",
                mb(a.size)
            ),
            "Download",
        ),
        (Some(Package::Dmg), Some(a)) => (
            format!(
                "Download saves the disk image ({}) in your Downloads folder and checks it. Open it and drag Kinebrick Studio to Applications.",
                mb(a.size)
            ),
            "Download",
        ),
        (Some(Package::Tarball), Some(a)) => (
            format!(
                "Download saves the archive ({}) in your Downloads folder and checks it. Unpack it in place of this folder.",
                mb(a.size)
            ),
            "Download",
        ),
        _ => {
            ("Kinebrick can't fetch this release by itself: it has no checked package for this computer.".to_string(), "Open download page")
        }
    };
    kit::text(ui, what, theme::P.text_weak);
    let a = kit::DialogButtons::new(Btn::primary(primary)).cancel("Later").left(Btn::ghost("Skip this version")).show(ui);
    if a.left {
        Next::Skip
    } else if a.cancel {
        Next::Close
    } else if a.confirm && release.asset.is_some() && package.is_some() {
        Next::Download
    } else if a.confirm {
        ui.ctx().open_url(egui::OpenUrl::new_tab(&release.notes));
        Next::Close
    } else {
        Next::Stay
    }
}

fn downloading(ui: &mut egui::Ui, release: &Release, d: &Download) -> Next {
    kit::dialog_title(ui, &format!("Downloading Kinebrick Studio {}", release.version));
    let done = d.state.lock().expect("poisoned").0;
    let total = release.asset.as_ref().map_or(0, |a| a.size);
    let bar = if total > 0 && done < total {
        egui::ProgressBar::new((done as f64 / total as f64) as f32).text(format!("{} of {}", mb(done), mb(total)))
    } else {
        egui::ProgressBar::new(1.0).animate(true).text("Checking it…")
    };
    ui.add(bar.desired_width(ui.available_width()));
    ui.add_space(theme::space::XXL);
    let esc = ui.input(|i| i.key_pressed(egui::Key::Escape));
    let mut clicked = false;
    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| clicked = ui.add(Btn::ghost("Cancel")).clicked());
    // Dropping the download stops it; what it had fetched is removed.
    if clicked || esc { Next::Close } else { Next::Stay }
}

fn saved(ui: &mut egui::Ui, release: &Release, path: &Path, package: Option<Package>) -> Next {
    kit::dialog_title(ui, &format!("Kinebrick Studio {} is downloaded", release.version));
    let name = path.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
    let dir = path.parent().map(|d| d.display().to_string()).unwrap_or_default();
    kit::text(ui, format!("{name} matches its checksum. It is in {dir}."), theme::P.text);
    ui.add_space(theme::space::S);
    let dmg = package == Some(Package::Dmg);
    let then = if dmg {
        "Close Kinebrick, open the disk image and drag Kinebrick Studio to Applications, replacing the old one."
    } else {
        "Close Kinebrick, then unpack it in place of the folder Kinebrick is in. Your settings and your own part data are kept elsewhere."
    };
    kit::text(ui, then, theme::P.text_weak);
    let a = kit::DialogButtons::new(Btn::primary(if dmg { "Open" } else { "Show in folder" })).cancel("Close").show(ui);
    if a.confirm {
        crate::render::reveal(path, dmg);
        Next::Close
    } else if a.cancel {
        Next::Close
    } else {
        Next::Stay
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// GitHub's answer for 0.3.0, cut down to what is read.
    const ANSWER: &str = r#"{
      "tag_name": "v0.3.0", "prerelease": false,
      "html_url": "https://github.com/fhareide/kinebrick-studio-releases/releases/tag/v0.3.0",
      "assets": [
        {"name": "kinebrick-hub", "size": 592840, "digest": "sha256:91eb14c689ddbc1eff0dd9972a7847e67cd1710b26db4db4163d8984c8180fc2",
         "browser_download_url": "https://github.com/fhareide/kinebrick-studio-releases/releases/download/v0.3.0/kinebrick-hub"},
        {"name": "kinebrick-studio-0.3.0-macos-universal.dmg", "size": 209141389, "digest": null,
         "browser_download_url": "https://github.com/fhareide/kinebrick-studio-releases/releases/download/v0.3.0/kinebrick-studio-0.3.0-macos-universal.dmg"},
        {"name": "kinebrick-studio-0.3.0-linux-x86_64.tar.gz", "size": 188716745, "digest": "sha256:3cde10c347a907fd20e24d34b2d206de5cccd614250d47a96a81046c25eff28f",
         "browser_download_url": "https://example.com/kinebrick-studio-0.3.0-linux-x86_64.tar.gz"},
        {"name": "kinebrick-studio-0.3.0-windows-x86_64-setup.exe", "size": 64732306, "digest": "sha256:46CDD8DB3EB08A682B582FD8F374D88AE1EA353A2C0576407967127AD3A74007",
         "browser_download_url": "https://github.com/fhareide/kinebrick-studio-releases/releases/download/v0.3.0/kinebrick-studio-0.3.0-windows-x86_64-setup.exe"},
        {"name": "kinebrick-studio-0.3.0-windows-x86_64.zip", "size": 136487174, "digest": "sha256:67368d46be8ef96765c53579524255e879f24c7db92174b715b2d9cd36d16828",
         "browser_download_url": "https://github.com/fhareide/kinebrick-studio-releases/releases/download/v0.3.0/kinebrick-studio-0.3.0-windows-x86_64.zip"}
      ]}"#;

    #[test]
    fn versions_compare_as_numbers_and_a_pre_release_is_older() {
        assert!(newer("0.3.0", "0.2.9"));
        assert!(newer("0.10.0", "0.9.0"));
        assert!(newer("1.0.0", "0.99.99"));
        assert!(!newer("0.3.0", "0.3.0"));
        assert!(!newer("0.2.0", "0.3.0"));
        assert!(newer("0.3.0", "0.3.0-beta.1"));
        assert!(!newer("0.3.0-beta.1", "0.3.0"));
        assert!(newer("0.3.0-beta.2", "0.3.0-beta.1"));
        assert!(newer("0.3.0-beta.10", "0.3.0-beta.9"));
        assert!(newer("0.3.0-rc.1", "0.3.0-beta.9"));
        assert!(newer("0.3.0", "0.2.0-beta.1"));
        assert!(!newer("nonsense", "0.3.0") && !newer("0.3", "0.2.0") && !newer("0.3.0", "x"));
    }

    #[test]
    fn the_release_names_this_platforms_package_and_its_checksum() {
        let r = parse_release(ANSWER, Some(Package::Installer)).expect("read");
        assert_eq!(r.version, "0.3.0");
        assert!(r.notes.ends_with("/releases/tag/v0.3.0"));
        let a = r.asset.expect("the installer");
        assert_eq!(a.name, "kinebrick-studio-0.3.0-windows-x86_64-setup.exe");
        assert_eq!(a.size, 64_732_306);
        assert_eq!(a.sha256, "46cdd8db3eb08a682b582fd8f374d88ae1ea353a2c0576407967127ad3a74007");
        let zip = parse_release(ANSWER, Some(Package::Zip)).expect("read").asset.expect("the zip");
        assert!(zip.name.ends_with("-windows-x86_64.zip"));
    }

    #[test]
    fn a_package_without_a_checksum_or_from_elsewhere_is_not_taken() {
        assert_eq!(parse_release(ANSWER, Some(Package::Dmg)).expect("read").asset, None, "no checksum");
        assert_eq!(parse_release(ANSWER, Some(Package::Tarball)).expect("read").asset, None, "another host");
        assert_eq!(parse_release(ANSWER, None).expect("read").asset, None);
        assert!(parse_release("{}", Some(Package::Zip)).is_err());
        assert!(parse_release(r#"{"tag_name": "nightly"}"#, Some(Package::Zip)).is_err());
        assert!(parse_release("<html>", Some(Package::Zip)).is_err());
    }

    #[test]
    fn a_file_already_there_that_matches_is_used_and_no_request_is_made() {
        let dir = std::env::temp_dir().join(format!("kb-update-{}", std::process::id()));
        std::fs::create_dir_all(&dir).expect("made");
        std::fs::write(dir.join("kinebrick-studio-9.9.9-windows-x86_64.zip"), b"package").expect("written");
        let asset = Asset {
            name: "kinebrick-studio-9.9.9-windows-x86_64.zip".into(),
            // Nothing answers here: a request would fail the test.
            url: "https://127.0.0.1:9/none".into(),
            size: 7,
            sha256: Sha256::digest(b"package").iter().map(|b| format!("{b:02x}")).collect(),
        };
        let state = Mutex::new((0, None));
        let got = fetch(&asset, &dir, &state, &AtomicBool::new(false)).expect("used");
        assert_eq!(got, dir.join(&asset.name));
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn installers_that_have_run_are_swept_by_version() {
        // The sweep's rule, on names: only a newer version's installer stays.
        let keep = |name: &str, this: &str| {
            name.strip_prefix("kinebrick-studio-").and_then(|n| n.strip_suffix(Package::Installer.suffix())).is_some_and(|v| newer(v, this))
        };
        assert!(keep("kinebrick-studio-0.4.0-windows-x86_64-setup.exe", "0.3.0"));
        assert!(!keep("kinebrick-studio-0.3.0-windows-x86_64-setup.exe", "0.3.0"));
        assert!(!keep("kinebrick-studio-0.4.0-windows-x86_64-setup.exe.part", "0.3.0"));
    }

    /// `cargo test -p kb_app the_installer_runs -- --ignored`: stand-ins for the installer and the
    /// app, in a folder with spaces, each leaving a file. A console window may flash. (Batch files
    /// stand in, and `start` can't run one from a path with an `&`; a program it can.)
    #[cfg(windows)]
    #[test]
    #[ignore = "starts programs"]
    fn the_installer_runs_with_its_switches_and_then_the_app_starts() {
        let dir = std::env::temp_dir().join(format!("kb update launch {}", std::process::id()));
        std::fs::create_dir_all(&dir).expect("made");
        let wait = |p: &Path| {
            (0..100).any(|_| {
                p.exists() || {
                    std::thread::sleep(Duration::from_millis(100));
                    false
                }
            })
        };
        // A good install: the installer gets its switches, then the app starts.
        std::fs::write(
            dir.join("setup.cmd"),
            "@echo %* > \"%~dp0setup-ran.txt\"
@exit /b 0
",
        )
        .expect("written");
        std::fs::write(
            dir.join("app.cmd"),
            "@echo started > \"%~dp0app-ran.txt\"
@exit
",
        )
        .expect("written");
        launch(&dir.join("setup.cmd"), &dir.join("app.cmd")).expect("started");
        assert!(wait(&dir.join("app-ran.txt")), "the app starts after the installer");
        let switches = std::fs::read_to_string(dir.join("setup-ran.txt")).expect("ran");
        assert_eq!(switches.trim(), format!("/SILENT /NORESTART /CURRENTUSER \"/DIR={}\"", dir.display()));
        // A failed install: the app is not started.
        std::fs::remove_file(dir.join("app-ran.txt")).expect("removed");
        std::fs::remove_file(dir.join("setup-ran.txt")).expect("removed");
        std::fs::write(
            dir.join("setup.cmd"),
            "@echo %* > \"%~dp0setup-ran.txt\"
@exit /b 1
",
        )
        .expect("written");
        launch(&dir.join("setup.cmd"), &dir.join("app.cmd")).expect("started");
        assert!(wait(&dir.join("setup-ran.txt")));
        std::thread::sleep(Duration::from_secs(2));
        assert!(!dir.join("app-ran.txt").exists(), "a failed install doesn't start the app");
        std::fs::remove_dir_all(&dir).ok();
    }

    /// `cargo test -p kb_app asks_github -- --ignored`: the real request.
    #[test]
    #[ignore = "needs the network"]
    fn asks_github_for_the_latest_release() {
        let r = fetch_latest().expect("answered");
        assert!(parts(&r.version).is_some());
        if Package::here().is_some() {
            assert!(r.asset.is_some(), "the release has this platform's package, with a checksum");
        }
    }
}
