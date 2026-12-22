//! Settings' *Download latest*: fetches ldraw.org's `complete.zip` or `ldrawunf.zip` into the app's
//! library folder. "Latest" floats, so no checksum can pin it: the file comes over HTTPS and is
//! checked for what the library must hold. It goes into place only once it has passed, under a name
//! of its own: the zip in use stays open, and Windows won't replace an open file. Older downloads
//! go at the next start ([`sweep`]).

use kb_ldraw::{LibraryChoice, RootSource};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

/// Which half of the library.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Which {
    Official,
    Unofficial,
}

impl Which {
    fn url(self) -> &'static str {
        match self {
            Which::Official => "https://library.ldraw.org/library/updates/complete.zip",
            Which::Unofficial => "https://library.ldraw.org/library/unofficial/ldrawunf.zip",
        }
    }

    /// The start of a downloaded file's name.
    fn stem(self) -> &'static str {
        match self {
            Which::Official => "complete",
            Which::Unofficial => "ldrawunf",
        }
    }

    pub fn title(self) -> &'static str {
        match self {
            Which::Official => "LDraw library",
            Which::Unofficial => "Unofficial parts",
        }
    }

    pub fn file(self) -> String {
        format!("{}.zip", self.stem())
    }

    pub fn get(self, c: &mut LibraryChoice) -> &mut Option<PathBuf> {
        match self {
            Which::Official => &mut c.official,
            Which::Unofficial => &mut c.unofficial,
        }
    }

    /// The download holds what this half of the library must.
    fn check(self, c: &kb_ldraw::Contents) -> bool {
        match self {
            Which::Official => c.is_official(),
            Which::Unofficial => c.is_unofficial(),
        }
    }
}

/// Where a download has got to.
#[derive(Debug, Clone, PartialEq)]
pub enum Stage {
    /// Bytes so far, of how many if the server said.
    Downloading(u64, Option<u64>),
    Checking,
    Done(PathBuf),
    Failed(String),
}

/// A download running on a worker. Dropping it stops the download.
#[derive(Debug)]
pub struct Download {
    pub which: Which,
    stage: Arc<Mutex<Stage>>,
    cancel: Arc<AtomicBool>,
}

impl Download {
    /// Starts fetching the latest of `which` into `dir`.
    pub fn start(which: Which, dir: PathBuf) -> Self {
        Self::from_url(which, which.url().to_string(), dir)
    }

    fn from_url(which: Which, url: String, dir: PathBuf) -> Self {
        let stage = Arc::new(Mutex::new(Stage::Downloading(0, None)));
        let cancel = Arc::new(AtomicBool::new(false));
        let (s, c) = (stage.clone(), cancel.clone());
        std::thread::spawn(move || {
            let part = part_path(&dir, which);
            let result = run(which, &url, &dir, &part, &s, &c);
            // A partial file is never kept, cancelled or not.
            let _ = std::fs::remove_file(&part);
            *s.lock().expect("poisoned") = match result {
                Ok(path) => Stage::Done(path),
                Err(e) => Stage::Failed(e),
            };
        });
        Self { which, stage, cancel }
    }

    pub fn stage(&self) -> Stage {
        self.stage.lock().expect("poisoned").clone()
    }

    pub fn cancel(&self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
}

impl Drop for Download {
    fn drop(&mut self) {
        self.cancel();
    }
}

/// `complete-20261102-143005.zip.part`: the time keeps it apart from the zip in use.
fn part_path(dir: &Path, which: Which) -> PathBuf {
    let now = SystemTime::now().duration_since(UNIX_EPOCH).map_or(0, |d| d.as_secs());
    let (y, m, d) = date(now);
    let (hh, mm, ss) = (now / 3600 % 24, now / 60 % 60, now % 60);
    dir.join(format!("{}-{y}{m:02}{d:02}-{hh:02}{mm:02}{ss:02}.zip.part", which.stem()))
}

fn run(which: Which, url: &str, dir: &Path, part: &Path, stage: &Mutex<Stage>, cancel: &AtomicBool) -> Result<PathBuf, String> {
    /// Far above either zip (147 and 88 MB in November 2026): only stops a server gone wrong.
    const LIMIT: u64 = 4 << 30;
    std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let mut file = std::fs::OpenOptions::new().write(true).create_new(true).open(part).map_err(|e| format!("{}: {e}", part.display()))?;
    let agent: ureq::Agent = ureq::Agent::config_builder()
        .timeout_connect(Some(Duration::from_secs(30)))
        .timeout_recv_response(Some(Duration::from_secs(60)))
        .timeout_recv_body(Some(Duration::from_secs(4 * 3600)))
        .build()
        .into();
    let response =
        agent.get(url).header("User-Agent", "kinebrick-studio").call().map_err(|e| format!("Could not reach the download: {e}"))?;
    let mut body = response.into_body();
    let total = body.content_length();
    let mut reader = body.with_config().limit(LIMIT).reader();
    let mut buf = vec![0; 1 << 20];
    let mut done = 0;
    *stage.lock().expect("poisoned") = Stage::Downloading(0, total);
    loop {
        if cancel.load(Ordering::Relaxed) {
            return Err("Cancelled".into());
        }
        let n = reader.read(&mut buf).map_err(|e| format!("The download stopped: {e}"))?;
        if n == 0 {
            break;
        }
        file.write_all(&buf[..n]).map_err(|e| format!("{}: {e}", part.display()))?;
        done += n as u64;
        *stage.lock().expect("poisoned") = Stage::Downloading(done, total);
    }
    drop(file);
    if total.is_some_and(|t| t != done) {
        return Err("The download stopped before the end.".into());
    }
    *stage.lock().expect("poisoned") = Stage::Checking;
    let contents = kb_ldraw::contents(&RootSource::Zip(part.to_path_buf()));
    if !contents.is_ok_and(|c| which.check(&c)) {
        return Err(format!("The download isn't a usable {}, so it wasn't kept.", which.file()));
    }
    if cancel.load(Ordering::Relaxed) {
        return Err("Cancelled".into());
    }
    let path = part.with_extension("");
    std::fs::rename(part, &path).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(path)
}

/// A file of this folder a download made: its zips, and anything an ended run left half-way.
fn is_download(name: &str) -> bool {
    let stems = [Which::Official.stem(), Which::Unofficial.stem()];
    stems.iter().any(|s| name.starts_with(&format!("{s}-")) && (name.ends_with(".zip") || name.ends_with(".zip.part")))
}

/// Removes the downloads in `dir` nothing uses any more (at the start, when no library is open).
/// `keep` may be written any way that reaches the file: a typed path can differ in case or slashes.
pub fn sweep(dir: &Path, keep: &[&Path]) {
    let keep: Vec<PathBuf> = keep.iter().filter_map(|p| p.canonicalize().ok()).collect();
    let Ok(rd) = std::fs::read_dir(dir) else { return };
    for e in rd.flatten() {
        let path = e.path();
        if is_download(&e.file_name().to_string_lossy()) && path.canonicalize().is_ok_and(|p| !keep.contains(&p)) {
            let _ = std::fs::remove_file(path);
        }
    }
}

/// The calendar day of a Unix time, UTC (days to civil date, after Howard Hinnant).
pub fn date(secs: u64) -> (u64, u64, u64) {
    let z = secs / 86_400 + 719_468;
    let (era, doe) = (z / 146_097, z % 146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let (d, m) = (doy - (153 * mp + 2) / 5 + 1, if mp < 10 { mp + 3 } else { mp - 9 });
    (yoe + era * 400 + u64::from(m <= 2), m, d)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;
    use std::sync::mpsc::{Sender, channel};

    fn zip_of(names: &[&str]) -> Vec<u8> {
        let mut out = std::io::Cursor::new(Vec::new());
        let mut z = zip::ZipWriter::new(&mut out);
        for n in names {
            z.start_file(*n, zip::write::SimpleFileOptions::default()).expect("started");
            z.write_all(b"0 Title\r\n").expect("written");
        }
        z.finish().expect("finished");
        out.into_inner()
    }

    /// Serves one request: `head` then `body`, after `gate` opens half-way when there is one.
    fn serve(head: String, body: Vec<u8>, gate: Option<std::sync::mpsc::Receiver<()>>) -> String {
        let listener = TcpListener::bind("127.0.0.1:0").expect("bound");
        let url = format!("http://{}/x.zip", listener.local_addr().expect("address"));
        std::thread::spawn(move || {
            let (mut s, _) = listener.accept().expect("accepted");
            let mut req = [0; 4096];
            let _ = s.read(&mut req);
            let _ = s.write_all(head.as_bytes());
            let half = body.len() / 2;
            let _ = s.write_all(&body[..half]);
            let _ = s.flush();
            if let Some(g) = gate {
                let _ = g.recv();
            }
            let _ = s.write_all(&body[half..]);
        });
        url
    }

    fn ok_head(len: usize) -> String {
        format!("HTTP/1.1 200 OK\r\nContent-Type: application/zip\r\nContent-Length: {len}\r\nConnection: close\r\n\r\n")
    }

    fn wait(d: &Download) -> Stage {
        for _ in 0..1000 {
            match d.stage() {
                s @ (Stage::Done(_) | Stage::Failed(_)) => return s,
                _ => std::thread::sleep(Duration::from_millis(5)),
            }
        }
        panic!("the download never ended: {:?}", d.stage());
    }

    fn files(dir: &Path) -> Vec<String> {
        std::fs::read_dir(dir).map_or(Vec::new(), |rd| rd.flatten().map(|e| e.file_name().to_string_lossy().into_owned()).collect())
    }

    #[test]
    fn a_good_download_lands_whole_under_its_own_name() {
        let dir = tempfile::tempdir().expect("made");
        let body = zip_of(&["ldraw/LDConfig.ldr", "ldraw/parts/3001.dat"]);
        let url = serve(ok_head(body.len()), body.clone(), None);
        let d = Download::from_url(Which::Official, url, dir.path().join("library"));
        let Stage::Done(path) = wait(&d) else { panic!("{:?}", d.stage()) };
        assert_eq!(std::fs::read(&path).expect("there"), body);
        let names = files(&dir.path().join("library"));
        assert_eq!(names.len(), 1, "no part file stays: {names:?}");
        assert!(names[0].starts_with("complete-") && names[0].ends_with(".zip"), "{names:?}");
    }

    #[test]
    fn a_broken_connection_leaves_nothing() {
        let dir = tempfile::tempdir().expect("made");
        let body = zip_of(&["ldraw/LDConfig.ldr", "ldraw/parts/3001.dat"]);
        // The server promises more than it sends, then hangs up.
        let url = serve(ok_head(body.len() + 500), body, None);
        let d = Download::from_url(Which::Official, url, dir.path().into());
        assert!(matches!(wait(&d), Stage::Failed(_)), "{:?}", d.stage());
        assert_eq!(files(dir.path()), Vec::<String>::new());
    }

    #[test]
    fn a_server_error_leaves_nothing() {
        let dir = tempfile::tempdir().expect("made");
        let url = serve("HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n".into(), Vec::new(), None);
        let d = Download::from_url(Which::Unofficial, url, dir.path().into());
        assert!(matches!(wait(&d), Stage::Failed(_)), "{:?}", d.stage());
        assert_eq!(files(dir.path()), Vec::<String>::new());
    }

    #[test]
    fn a_file_that_is_no_library_is_not_kept() {
        for (which, names) in [(Which::Official, vec!["parts/99.dat"]), (Which::Unofficial, vec!["readme.txt"])] {
            let dir = tempfile::tempdir().expect("made");
            let body = zip_of(&names);
            let d = Download::from_url(which, serve(ok_head(body.len()), body, None), dir.path().into());
            assert!(matches!(wait(&d), Stage::Failed(e) if e.contains("usable")), "{:?}", d.stage());
            assert_eq!(files(dir.path()), Vec::<String>::new());
        }
        let dir = tempfile::tempdir().expect("made");
        let page = b"<html>Sorry</html>".to_vec();
        let d = Download::from_url(Which::Official, serve(ok_head(page.len()), page, None), dir.path().into());
        assert!(matches!(wait(&d), Stage::Failed(_)), "{:?}", d.stage());
        assert_eq!(files(dir.path()), Vec::<String>::new());
    }

    /// Cancels half-way through `body`, by `stop`, and lets the server finish.
    fn cancel_half_way(stop: impl FnOnce(Download, &Sender<()>) -> Option<Download>) {
        let dir = tempfile::tempdir().expect("made");
        let body = zip_of(&["ldraw/LDConfig.ldr", "ldraw/parts/3001.dat"]);
        let (open, gate) = channel();
        let url = serve(ok_head(body.len()), body, Some(gate));
        let d = Download::from_url(Which::Official, url, dir.path().into());
        for _ in 0..1000 {
            if matches!(d.stage(), Stage::Downloading(n, _) if n > 0) {
                break;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        assert!(matches!(d.stage(), Stage::Downloading(n, Some(_)) if n > 0), "{:?}", d.stage());
        assert_eq!(files(dir.path()).len(), 1, "the part file is there while it runs");
        if let Some(d) = stop(d, &open) {
            assert_eq!(wait(&d), Stage::Failed("Cancelled".into()));
        }
        for _ in 0..1000 {
            if files(dir.path()).is_empty() {
                return;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        panic!("left behind: {:?}", files(dir.path()));
    }

    #[test]
    fn cancelling_leaves_nothing() {
        cancel_half_way(|d, open| {
            d.cancel();
            open.send(()).expect("open");
            Some(d)
        });
    }

    #[test]
    fn dropping_the_download_cancels_it_and_leaves_nothing() {
        cancel_half_way(|d, open| {
            drop(d);
            open.send(()).expect("open");
            None
        });
    }

    #[test]
    fn sweeping_removes_only_unused_downloads() {
        let dir = tempfile::tempdir().expect("made");
        let touch = |n: &str| {
            let p = dir.path().join(n);
            std::fs::write(&p, b"x").expect("written");
            p
        };
        let kept = touch("complete-20261102-120000.zip");
        touch("complete-20261001-120000.zip");
        touch("ldrawunf-20261102-120000.zip.part");
        let own = touch("my-notes.zip");
        let other = touch("complete.zip");
        sweep(dir.path(), &[&kept]);
        let mut left = files(dir.path());
        left.sort();
        let want = |p: &Path| p.file_name().expect("named").to_string_lossy().into_owned();
        let mut expected = [want(&kept), want(&own), want(&other)];
        expected.sort();
        assert_eq!(left, expected);
    }

    #[test]
    fn sweeping_knows_a_kept_file_however_its_path_is_written() {
        let dir = tempfile::tempdir().expect("made");
        let name = "complete-20261102-120000.zip";
        std::fs::write(dir.path().join(name), b"x").expect("written");
        std::fs::create_dir(dir.path().join("sub")).expect("made");
        sweep(dir.path(), &[&dir.path().join("sub").join("..").join(name)]);
        assert!(dir.path().join(name).exists());
        if cfg!(windows) {
            sweep(dir.path(), &[&dir.path().join(name.to_uppercase())]);
            assert!(dir.path().join(name).exists());
        }
    }

    /// Fetches the real zips (about 240 MB) and opens them as one library.
    #[test]
    #[ignore = "downloads from library.ldraw.org"]
    fn the_real_downloads_open_as_a_library() {
        let dir = tempfile::tempdir().expect("made");
        let get = |which| {
            let d = Download::start(which, dir.path().into());
            loop {
                match d.stage() {
                    Stage::Done(path) => return path,
                    Stage::Failed(e) => panic!("{e}"),
                    _ => std::thread::sleep(Duration::from_millis(100)),
                }
            }
        };
        let choice = LibraryChoice { official: Some(get(Which::Official)), unofficial: Some(get(Which::Unofficial)), ..Default::default() };
        let roots = choice.config().roots;
        let lib = kb_ldraw::Library::open(kb_ldraw::LibraryConfig { roots }, None).expect("opened");
        println!("{} entries, update {:?}, {:?}", lib.entries().len(), lib.update(), lib.config().roots);
        assert!(lib.entries().len() > 20_000);
        assert!(lib.entry(&"3001.dat".into()).is_some());
        assert!(lib.colours().len() > 100);
        drop(lib);
        assert_eq!(files(dir.path()).iter().filter(|n| n.ends_with(".part")).count(), 0);
    }

    #[test]
    fn dates_read_right() {
        assert_eq!(date(0), (1970, 1, 1));
        assert_eq!(date(951_782_400), (2000, 2, 29));
        assert_eq!(date(1_793_620_800), (2026, 11, 2));
    }
}
