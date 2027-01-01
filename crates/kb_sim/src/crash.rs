//! Crash and hang reports, kept in the app's log folder ([`log_dir`]). A panic on any thread
//! writes `crash-….txt` (see [`install`]); the stall watchdog ([`crate::stall`]) writes
//! `hang-….txt` when the window stops answering. The next start finds a report the last run left
//! ([`pending`]) and the app offers to show, copy or file it. Nothing is sent anywhere.
//!
//! A report holds the app version, the OS, what went wrong and where, the last lines of the stall
//! log and the open model's path (never its contents).

use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::sync::{Mutex, OnceLock};
use std::time::{SystemTime, UNIX_EPOCH};

/// The app's version.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

/// A hang report the app got over (the window answered again) gets this line: it is no sign the
/// app was closed by force.
pub const RECOVERED: &str = "Recovered after";

/// How many reports are kept (the oldest go at start).
const KEEP: usize = 20;

/// How many lines of the stall log go into a report.
pub const LOG_LINES: usize = 20;

/// The log folder: `~/Library/Logs/Kinebrick Studio`, `%LOCALAPPDATA%\Kinebrick Studio\Logs` or
/// `$XDG_STATE_HOME/kinebrick-studio/logs` (`KB_LOG_DIR` sets another).
pub fn log_dir() -> PathBuf {
    let env = |k: &str| std::env::var_os(k).filter(|v| !v.is_empty()).map(PathBuf::from);
    if let Some(dir) = env("KB_LOG_DIR") {
        return dir;
    }
    if cfg!(windows) {
        crate::paths::app_folder(&env("LOCALAPPDATA").unwrap_or_else(std::env::temp_dir)).join("Logs")
    } else if cfg!(target_os = "macos") {
        crate::paths::app_folder(&env("HOME").map_or_else(std::env::temp_dir, |h| h.join("Library/Logs")))
    } else {
        let base = env("XDG_STATE_HOME").or_else(|| env("HOME").map(|h| h.join(".local/state"))).unwrap_or_else(std::env::temp_dir);
        crate::paths::app_folder(&base).join("logs")
    }
}

/// The stall log, in the log folder.
pub fn stall_log() -> PathBuf {
    log_dir().join("stall.log")
}

static MODEL: Mutex<Option<PathBuf>> = Mutex::new(None);

/// The model open now (its path goes into a report).
pub fn set_model(path: Option<&Path>) {
    if let Ok(mut m) = MODEL.lock()
        && m.as_deref() != path
    {
        *m = path.map(Path::to_path_buf);
    }
}

/// The model open now. Never waits: a thread stuck holding the lock gives `None`.
fn model() -> Option<PathBuf> {
    MODEL.try_lock().ok().and_then(|m| m.clone())
}

/// The OS, its version and the processor.
pub fn os() -> String {
    static OS: OnceLock<String> = OnceLock::new();
    OS.get_or_init(|| {
        let version = os_version().map(|v| format!(" {v}")).unwrap_or_default();
        format!("{}{version} ({})", std::env::consts::OS, std::env::consts::ARCH)
    })
    .clone()
}

fn os_version() -> Option<String> {
    if cfg!(target_os = "macos") {
        let out = std::process::Command::new("sw_vers").arg("-productVersion").output().ok()?;
        Some(String::from_utf8_lossy(&out.stdout).trim().to_string()).filter(|s| !s.is_empty())
    } else if cfg!(target_os = "linux") {
        let text = std::fs::read_to_string("/etc/os-release").ok()?;
        text.lines().find_map(|l| l.strip_prefix("PRETTY_NAME=")).map(|v| format!("({})", v.trim_matches('"')))
    } else {
        None
    }
}

static GRAPHICS: Mutex<Option<String>> = Mutex::new(None);

/// The graphics card in use (its name and driver go into a report).
pub fn set_graphics(card: &str) {
    if let Ok(mut g) = GRAPHICS.lock() {
        *g = Some(card.to_string());
    }
}

/// The lines every report and issue starts with: version, OS and, once the window has one, the
/// graphics card.
pub fn system_info() -> String {
    let card = GRAPHICS.try_lock().ok().and_then(|g| g.clone()).map(|g| format!("Graphics: {g}\n")).unwrap_or_default();
    format!("Version: {VERSION}\nOS: {}\n{card}", os())
}

/// What a report is about.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// A panic: the app stopped on an error in its code.
    Crash,
    /// The window stopped answering.
    Hang,
}

impl Kind {
    fn prefix(self) -> &'static str {
        match self {
            Kind::Crash => "crash-",
            Kind::Hang => "hang-",
        }
    }
}

/// Milliseconds since 1970 (UTC).
fn now_ms() -> u64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_millis() as u64)
}

/// The UTC date and time of `ms` (since 1970): `(year, month, day, hour, minute, second)`.
fn civil(ms: u64) -> (i64, u32, u32, u32, u32, u32) {
    let secs = ms / 1000;
    let days = (secs / 86_400) as i64;
    let rem = secs % 86_400;
    // Howard Hinnant's days-to-civil.
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let y = yoe + era * 400 + i64::from(m <= 2);
    (y, m, d, (rem / 3600) as u32, (rem % 3600 / 60) as u32, (rem % 60) as u32)
}

/// `2026-11-04 10:15:00 UTC`.
pub fn utc(ms: u64) -> String {
    let (y, mo, d, h, mi, s) = civil(ms);
    format!("{y:04}-{mo:02}-{d:02} {h:02}:{mi:02}:{s:02} UTC")
}

/// A report's file name: kind, UTC time to the millisecond and process, so names sort by time
/// within a kind (`crash-20261104-101500-123-4242.txt`).
pub fn file_name(kind: Kind, ms: u64, pid: u32) -> String {
    let (y, mo, d, h, mi, s) = civil(ms);
    format!("{}{y:04}{mo:02}{d:02}-{h:02}{mi:02}{s:02}-{:03}-{pid}.txt", kind.prefix(), ms % 1000)
}

/// The time part of a report's name (what orders reports of both kinds), or `None` for a file
/// that is no report.
fn stamp(name: &str) -> Option<&str> {
    let rest = name.strip_prefix(Kind::Crash.prefix()).or_else(|| name.strip_prefix(Kind::Hang.prefix()))?;
    rest.strip_suffix(".txt")
}

/// What went wrong, for [`format_report`].
#[derive(Debug)]
pub struct Report<'a> {
    pub kind: Kind,
    /// When (ms since 1970).
    pub at_ms: u64,
    /// The panic message, or what the watchdog saw.
    pub message: &'a str,
    /// Where the panic was (`file:line:column`).
    pub location: Option<&'a str>,
    /// The thread it happened on.
    pub thread: Option<&'a str>,
    pub model: Option<&'a Path>,
    /// A backtrace, or the UI thread's last steps.
    pub trace: Option<(&'a str, &'a str)>,
    /// The last lines of the stall log.
    pub log: &'a [String],
}

/// A report as text.
pub fn format_report(r: &Report) -> String {
    let mut s = String::new();
    let title = match r.kind {
        Kind::Crash => "Kinebrick Studio crash report",
        Kind::Hang => "Kinebrick Studio hang report",
    };
    let _ = writeln!(s, "{title}");
    let _ = writeln!(s, "Time: {}", utc(r.at_ms));
    s.push_str(&system_info());
    if let Some(t) = r.thread {
        let _ = writeln!(s, "Thread: {t}");
    }
    let _ = writeln!(s, "Model: {}", r.model.map_or_else(|| "none".to_string(), |p| p.display().to_string()));
    let _ = writeln!(s, "\n{}", r.message.trim_end());
    if let Some(l) = r.location {
        let _ = writeln!(s, "at {l}");
    }
    if let Some((heading, text)) = r.trace {
        let _ = writeln!(s, "\n{heading}:\n{}", text.trim_end());
    }
    if !r.log.is_empty() {
        let _ = writeln!(s, "\nStall log (last {} lines):", r.log.len());
        for l in r.log {
            let _ = writeln!(s, "{l}");
        }
    }
    s
}

/// The last `n` lines of a file (none if it can't be read).
pub fn tail(path: &Path, n: usize) -> Vec<String> {
    let Ok(text) = std::fs::read_to_string(path) else { return Vec::new() };
    let lines: Vec<&str> = text.lines().collect();
    lines[lines.len().saturating_sub(n)..].iter().map(|l| (*l).to_string()).collect()
}

/// Writes a report into `dir` (made if missing); its path.
pub fn write_report(dir: &Path, kind: Kind, at_ms: u64, text: &str) -> std::io::Result<PathBuf> {
    std::fs::create_dir_all(dir)?;
    let path = dir.join(file_name(kind, at_ms, std::process::id()));
    std::fs::write(&path, text)?;
    Ok(path)
}

/// Writes a hang report for the watchdog: what it saw, and the UI thread's last steps.
pub fn write_hang(message: &str, steps: &str) -> Option<PathBuf> {
    let at_ms = now_ms();
    let log = tail(&stall_log(), LOG_LINES);
    let model = model();
    let text = format_report(&Report {
        kind: Kind::Hang,
        at_ms,
        message,
        location: None,
        thread: Some("UI"),
        model: model.as_deref(),
        trace: Some(("The UI thread's last steps (seconds before the report)", steps)),
        log: &log,
    });
    write_report(&log_dir(), Kind::Hang, at_ms, &text).ok()
}

/// The text a panic was raised with.
fn panic_message(info: &std::panic::PanicHookInfo) -> String {
    let p = info.payload();
    p.downcast_ref::<&str>()
        .map(|s| (*s).to_string())
        .or_else(|| p.downcast_ref::<String>().cloned())
        .unwrap_or_else(|| "(no message)".into())
}

/// Installs the panic hook (on every thread): a panic writes a crash report, then the usual
/// message goes to the terminal. Also drops the oldest reports.
pub fn install() {
    // The OS version runs a program on macOS: found now, not in the panic.
    std::thread::spawn(os);
    std::thread::spawn(|| prune(&log_dir(), KEEP));
    // This run's report: a panic that follows the first (on macOS a panic in a window callback
    // aborts with "panic in a function that cannot unwind") goes at its end, so the first, the
    // cause, stays the report.
    static FIRST: Mutex<Option<PathBuf>> = Mutex::new(None);
    let default = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        let at_ms = now_ms();
        let message = format!("Panic: {}", panic_message(info));
        let location = info.location().map(|l| format!("{}:{}:{}", l.file(), l.line(), l.column()));
        let thread = std::thread::current();
        let thread = thread.name().unwrap_or("unnamed").to_string();
        let mut first = FIRST.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if let Some(path) = first.as_ref()
            && let Ok(mut f) = std::fs::OpenOptions::new().append(true).open(path)
        {
            use std::io::Write as _;
            let _ = writeln!(f, "\nThen, on thread {thread}:\n{message}\nat {}", location.as_deref().unwrap_or("?"));
            drop(first);
            default(info);
            return;
        }
        let backtrace = std::backtrace::Backtrace::force_capture().to_string();
        let log = tail(&stall_log(), LOG_LINES);
        let model = model();
        let text = format_report(&Report {
            kind: Kind::Crash,
            at_ms,
            message: &message,
            location: location.as_deref(),
            thread: Some(&thread),
            model: model.as_deref(),
            trace: Some(("Backtrace", &backtrace)),
            log: &log,
        });
        match write_report(&log_dir(), Kind::Crash, at_ms, &text) {
            Ok(p) => {
                eprintln!("Crash report written to {}", p.display());
                *first = Some(p);
            }
            Err(e) => eprintln!("Could not write a crash report: {e}"),
        }
        drop(first);
        default(info);
    }));
}

/// The reports in `dir`, oldest first.
pub fn reports(dir: &Path) -> Vec<PathBuf> {
    let Ok(entries) = std::fs::read_dir(dir) else { return Vec::new() };
    let mut out: Vec<(String, PathBuf)> = entries
        .flatten()
        .filter_map(|e| {
            let name = e.file_name().to_string_lossy().into_owned();
            stamp(&name).map(|s| (s.to_string(), e.path()))
        })
        .collect();
    out.sort();
    out.into_iter().map(|(_, p)| p).collect()
}

/// The newest report in `dir`.
pub fn latest(dir: &Path) -> Option<PathBuf> {
    reports(dir).pop()
}

/// The file that holds the last report already shown.
fn seen_file(dir: &Path) -> PathBuf {
    dir.join("last-seen")
}

/// The report the last run left that the user hasn't seen: a crash, or a hang it never got over
/// (it was closed while stuck). `None` after a clean run.
pub fn pending(dir: &Path) -> Option<PathBuf> {
    let seen = std::fs::read_to_string(seen_file(dir)).unwrap_or_default();
    let seen = seen.trim();
    reports(dir)
        .into_iter()
        .rev()
        .take_while(|p| p.file_name().and_then(|n| stamp(&n.to_string_lossy()).map(|s| s > seen)).unwrap_or(false))
        .find(|p| {
            let hang = p.file_name().is_some_and(|n| n.to_string_lossy().starts_with(Kind::Hang.prefix()));
            !hang || !std::fs::read_to_string(p).is_ok_and(|t| t.contains(RECOVERED))
        })
}

/// The report (and every one before it) has been seen: [`pending`] won't give it again.
pub fn mark_seen(dir: &Path, report: &Path) -> std::io::Result<()> {
    let Some(s) = report.file_name().and_then(|n| stamp(&n.to_string_lossy()).map(str::to_string)) else { return Ok(()) };
    std::fs::write(seen_file(dir), s)
}

/// Drops all but the newest `keep` reports.
fn prune(dir: &Path, keep: usize) {
    let all = reports(dir);
    for p in &all[..all.len().saturating_sub(keep)] {
        let _ = std::fs::remove_file(p);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dates_are_utc() {
        assert_eq!(utc(0), "1970-01-01 00:00:00 UTC");
        // 2026-11-04 10:15:00.123 UTC.
        let ms = 1_793_787_300_123;
        assert_eq!(utc(ms), "2026-11-04 10:15:00 UTC");
        assert_eq!(file_name(Kind::Crash, ms, 42), "crash-20261104-101500-123-42.txt");
        assert_eq!(file_name(Kind::Hang, ms, 42), "hang-20261104-101500-123-42.txt");
        assert_eq!(utc(951_782_400_000), "2000-02-29 00:00:00 UTC");
    }

    #[test]
    fn a_crash_report_has_what_it_needs() {
        let log = vec!["[7] Slow frame 400 ms".to_string()];
        let text = format_report(&Report {
            kind: Kind::Crash,
            at_ms: 1_793_787_300_123,
            message: "Panic: boom",
            location: Some("crates/kb_app/src/main.rs:10:5"),
            thread: Some("main"),
            model: Some(Path::new("/models/crane.mpd")),
            trace: Some(("Backtrace", "0: main\n")),
            log: &log,
        });
        assert!(text.starts_with("Kinebrick Studio crash report\nTime: 2026-11-04 10:15:00 UTC\n"), "{text}");
        for want in [
            &format!("Version: {VERSION}\n"),
            "OS: ",
            "Thread: main\n",
            "Model: /models/crane.mpd\n",
            "\nPanic: boom\nat crates/kb_app/src/main.rs:10:5\n",
            "\nBacktrace:\n0: main\n",
            "\nStall log (last 1 lines):\n[7] Slow frame 400 ms\n",
        ] {
            assert!(text.contains(want), "{want:?} missing from:\n{text}");
        }
    }

    #[test]
    fn a_report_without_a_model_says_so() {
        let text = format_report(&Report {
            kind: Kind::Hang,
            at_ms: 0,
            message: "stuck",
            location: None,
            thread: None,
            model: None,
            trace: None,
            log: &[],
        });
        assert!(text.starts_with("Kinebrick Studio hang report\n"));
        assert!(text.contains("Model: none\n"));
        assert!(!text.contains("Stall log"));
    }

    #[test]
    fn tail_keeps_the_last_lines() {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("log");
        std::fs::write(&p, "a\nb\nc\n").unwrap();
        assert_eq!(tail(&p, 2), ["b", "c"]);
        assert_eq!(tail(&p, 9), ["a", "b", "c"]);
        assert!(tail(&dir.path().join("none"), 3).is_empty());
    }

    #[test]
    fn crashed_last_time() {
        let dir = tempfile::tempdir().unwrap();
        let d = dir.path();
        // A clean folder, and one with other files only: nothing to show.
        assert_eq!(pending(d), None);
        std::fs::write(d.join("stall.log"), "[1] Slow frame\n").unwrap();
        assert_eq!(pending(d), None);
        // A crash: shown until seen.
        let crash = write_report(d, Kind::Crash, 1_000_000, "crash").unwrap();
        assert_eq!(pending(d), Some(crash.clone()));
        mark_seen(d, &crash).unwrap();
        assert_eq!(pending(d), None);
        // A hang the app got over is no sign of a forced close; one it never got over is.
        let over = write_report(d, Kind::Hang, 2_000_000, &format!("stuck\n{RECOVERED} 6.0 s\n")).unwrap();
        assert_eq!(pending(d), None);
        let stuck = write_report(d, Kind::Hang, 3_000_000, "stuck\n").unwrap();
        assert_eq!(pending(d), Some(stuck.clone()));
        // The newest unseen one, of either kind.
        let later = write_report(d, Kind::Crash, 4_000_000, "crash").unwrap();
        assert_eq!(pending(d), Some(later.clone()));
        assert_eq!(latest(d), Some(later.clone()));
        assert_eq!(reports(d), [crash, over, stuck, later.clone()]);
        mark_seen(d, &later).unwrap();
        assert_eq!(pending(d), None);
    }

    #[test]
    fn old_reports_go() {
        let dir = tempfile::tempdir().unwrap();
        for i in 0..5 {
            write_report(dir.path(), Kind::Crash, i * 1000, "x").unwrap();
        }
        prune(dir.path(), 2);
        let left = reports(dir.path());
        assert_eq!(left.len(), 2);
        assert!(left[1].ends_with(file_name(Kind::Crash, 4000, std::process::id())));
    }
}
