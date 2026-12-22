//! The Render window's *Install FFmpeg*: fetches one fixed LGPL build for the Fast engine's videos.
//! The build is pinned by checksum, and goes into place only once it has checked out and unpacked,
//! so a failed or cancelled download leaves nothing behind. The app ships no FFmpeg of its own.

use sha2::{Digest, Sha256};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

/// One platform's FFmpeg. These are the last builds of October 2026: the project keeps each month's
/// last build for two years. FFmpeg 8.1, as 9.0's NVENC needs Nvidia drivers from 610 on.
#[derive(Debug, Clone, Copy)]
pub struct Build {
    url: &'static str,
    sha256: &'static str,
    /// Bytes of the archive, for the button and the progress bar.
    pub size: u64,
    /// The program's name in the archive and in the cache.
    program: &'static str,
    unpack: fn(&Path, &str, &Path) -> Result<(), String>,
}

const WIN64: Build = Build {
    url: "https://github.com/BtbN/FFmpeg-Builds/releases/download/autobuild-2026-10-31-12-59/ffmpeg-n8.1.3-27-g8dca1586f4-win64-lgpl-8.1.zip",
    sha256: "d4c2a42673917b4a97104a3e9f082729a9730796b98664e37c0b7eba6c6c613d",
    size: 167_778_744,
    program: "ffmpeg.exe",
    unpack: unpack_zip,
};
const WINARM64: Build = Build {
    url: "https://github.com/BtbN/FFmpeg-Builds/releases/download/autobuild-2026-10-31-12-59/ffmpeg-n8.1.3-27-g8dca1586f4-winarm64-lgpl-8.1.zip",
    sha256: "c918142d3920f6b15282739dd523885be0586cbd8684f400acea9d4a8c97002f",
    size: 115_921_422,
    program: "ffmpeg.exe",
    unpack: unpack_zip,
};
const LINUX64: Build = Build {
    url: "https://github.com/BtbN/FFmpeg-Builds/releases/download/autobuild-2026-10-31-12-59/ffmpeg-n8.1.3-27-g8dca1586f4-linux64-lgpl-8.1.tar.xz",
    sha256: "a64f3171e6ad1f7d358d28890a907ee478c331d1177ec696a93418f79ac3f1f3",
    size: 135_188_284,
    program: "ffmpeg",
    unpack: unpack_tar_xz,
};
const LINUXARM64: Build = Build {
    url: "https://github.com/BtbN/FFmpeg-Builds/releases/download/autobuild-2026-10-31-12-59/ffmpeg-n8.1.3-27-g8dca1586f4-linuxarm64-lgpl-8.1.tar.xz",
    sha256: "2ea30086a637e3f0ad0f49a1b38db34121422b85e93cc82df2e01d9ee5200809",
    size: 115_803_692,
    program: "ffmpeg",
    unpack: unpack_tar_xz,
};

/// Our own build, as BtbN makes none for the Mac: universal like the app, made in
/// fhareide/kinebrick-ffmpeg by the workflow in `packaging/macos`, with its source on the same release.
const MACOS: Build = Build {
    url: "https://github.com/fhareide/kinebrick-ffmpeg/releases/download/ffmpeg-8.1.3-1/ffmpeg-8.1.3-1-macos-universal-lgpl.tar.xz",
    sha256: "3d1071653ad9d49f776abdd9b51d92e172b7bab82ba580d25bef0af2b68f6d6f",
    size: 15_711_664,
    program: "ffmpeg",
    unpack: unpack_tar_xz,
};

/// The build for this platform.
pub const BUILD: Option<Build> = if cfg!(all(windows, target_arch = "x86_64")) {
    Some(WIN64)
} else if cfg!(all(windows, target_arch = "aarch64")) {
    Some(WINARM64)
} else if cfg!(all(target_os = "linux", target_arch = "x86_64")) {
    Some(LINUX64)
} else if cfg!(all(target_os = "linux", target_arch = "aarch64")) {
    Some(LINUXARM64)
} else if cfg!(target_os = "macos") {
    Some(MACOS)
} else {
    None
};

/// Where an install has got to.
#[derive(Debug, Clone, PartialEq)]
pub enum Stage {
    Downloading(u64),
    Unpacking,
    Done,
    Failed(String),
}

/// An install running on a worker. Dropping it stops the download.
#[derive(Debug)]
pub struct Install {
    stage: Arc<Mutex<Stage>>,
    cancel: Arc<AtomicBool>,
}

impl Install {
    /// Starts fetching into `dir`, where [`crate::fast::find_ffmpeg`] looks.
    pub fn start(build: Build, dir: PathBuf) -> Self {
        let stage = Arc::new(Mutex::new(Stage::Downloading(0)));
        let cancel = Arc::new(AtomicBool::new(false));
        let (s, c) = (stage.clone(), cancel.clone());
        std::thread::spawn(move || {
            let result = run(build, &dir, &s, &c);
            // A cancelled install has nothing to report, and a partial file is never kept.
            let _ = std::fs::remove_file(dir.join("ffmpeg.download.part"));
            *s.lock().expect("poisoned") = match result {
                Ok(()) => Stage::Done,
                Err(e) => Stage::Failed(e),
            };
        });
        Self { stage, cancel }
    }

    pub fn stage(&self) -> Stage {
        self.stage.lock().expect("poisoned").clone()
    }

    pub fn running(&self) -> bool {
        matches!(self.stage(), Stage::Downloading(_) | Stage::Unpacking)
    }

    pub fn cancel(&self) {
        self.cancel.store(true, Ordering::Relaxed);
    }
}

impl Drop for Install {
    fn drop(&mut self) {
        self.cancel();
    }
}

fn run(build: Build, dir: &Path, stage: &Mutex<Stage>, cancel: &AtomicBool) -> Result<(), String> {
    std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let part = dir.join("ffmpeg.download.part");
    let mut file = std::fs::File::create(&part).map_err(|e| format!("{}: {e}", part.display()))?;
    let response =
        ureq::get(build.url).header("User-Agent", "kinebrick-studio").call().map_err(|e| format!("Could not reach the download: {e}"))?;
    let mut body = response.into_body();
    let mut reader = body.with_config().limit(build.size * 2).reader();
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
        *stage.lock().expect("poisoned") = Stage::Downloading(done);
    }
    drop(file);
    let got: String = hash.finalize().iter().map(|b| format!("{b:02x}")).collect();
    if got != build.sha256 {
        return Err("The download didn't match its checksum, so it wasn't installed.".into());
    }
    *stage.lock().expect("poisoned") = Stage::Unpacking;
    (build.unpack)(&part, build.program, &dir.join(build.program))
}

fn unpack_zip(archive: &Path, program: &str, exe: &Path) -> Result<(), String> {
    let file = std::fs::File::open(archive).map_err(|e| e.to_string())?;
    let mut zip = zip::ZipArchive::new(std::io::BufReader::new(file)).map_err(|e| format!("The download isn't a usable zip: {e}"))?;
    let wanted = format!("/bin/{program}");
    let name = zip
        .file_names()
        .filter_map(Result::ok)
        .find(|n| n.ends_with(&wanted))
        .map(|n| n.into_owned())
        .ok_or("There is no FFmpeg in the download.")?;
    let mut entry = zip.by_name(&name).map_err(|e| e.to_string())?;
    put_in_place(&mut entry, exe)
}

fn unpack_tar_xz(archive: &Path, program: &str, exe: &Path) -> Result<(), String> {
    let file = std::fs::File::open(archive).map_err(|e| e.to_string())?;
    let mut tar = tar::Archive::new(lzma_rust2::XzReader::new(std::io::BufReader::new(file), true));
    let wanted = Path::new("bin").join(program);
    for entry in tar.entries().map_err(|e| format!("The download isn't a usable archive: {e}"))? {
        let mut entry = entry.map_err(|e| format!("The download isn't a usable archive: {e}"))?;
        if entry.path().is_ok_and(|p| p.ends_with(&wanted)) {
            return put_in_place(&mut entry, exe);
        }
    }
    Err("There is no FFmpeg in the download.".into())
}

/// Written beside its place and renamed, so the program appears whole.
fn put_in_place(from: &mut impl Read, exe: &Path) -> Result<(), String> {
    let tmp = exe.with_extension("part");
    let mut out = std::fs::File::create(&tmp).map_err(|e| format!("{}: {e}", tmp.display()))?;
    if let Err(e) = std::io::copy(from, &mut out) {
        drop(out);
        let _ = std::fs::remove_file(&tmp);
        return Err(format!("Could not unpack FFmpeg: {e}"));
    }
    drop(out);
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&tmp, std::fs::Permissions::from_mode(0o755)).map_err(|e| format!("{}: {e}", tmp.display()))?;
    }
    std::fs::rename(&tmp, exe).map_err(|e| format!("{}: {e}", exe.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn zip_with(name: &str, bytes: &[u8]) -> Vec<u8> {
        let mut out = std::io::Cursor::new(Vec::new());
        {
            let mut z = zip::ZipWriter::new(&mut out);
            z.start_file(name, zip::write::SimpleFileOptions::default()).expect("started");
            z.write_all(bytes).expect("written");
            z.finish().expect("finished");
        }
        out.into_inner()
    }

    fn temp(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("kb-ffmpeg-{}-{name}", std::process::id()));
        std::fs::create_dir_all(&dir).expect("made");
        dir
    }

    fn tar_xz_with(name: &str, bytes: &[u8]) -> Vec<u8> {
        let mut tar = tar::Builder::new(Vec::new());
        let mut header = tar::Header::new_gnu();
        header.set_size(bytes.len() as u64);
        header.set_cksum();
        tar.append_data(&mut header, name, bytes).expect("added");
        let tar = tar.into_inner().expect("finished");
        let mut xz = lzma_rust2::XzWriter::new(Vec::new(), lzma_rust2::XzOptions::with_preset(1)).expect("started");
        xz.write_all(&tar).expect("written");
        xz.finish().expect("finished")
    }

    #[test]
    fn takes_only_the_program_out_of_the_zip() {
        let dir = temp("good");
        let zip_path = dir.join("f.zip");
        std::fs::write(&zip_path, zip_with("ffmpeg-n8.1/bin/ffmpeg.exe", b"program")).expect("written");
        unpack_zip(&zip_path, "ffmpeg.exe", &dir.join("ffmpeg.exe")).expect("unpacked");
        assert_eq!(std::fs::read(dir.join("ffmpeg.exe")).expect("there"), b"program");
        assert!(!dir.join("ffmpeg.part").exists(), "nothing half-written stays");
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn takes_only_the_program_out_of_the_tar() {
        let dir = temp("tar");
        let tar_path = dir.join("f.tar.xz");
        std::fs::write(&tar_path, tar_xz_with("ffmpeg-n8.1/bin/ffmpeg", b"program")).expect("written");
        unpack_tar_xz(&tar_path, "ffmpeg", &dir.join("ffmpeg")).expect("unpacked");
        assert_eq!(std::fs::read(dir.join("ffmpeg")).expect("there"), b"program");
        assert!(!dir.join("ffmpeg.part").exists(), "nothing half-written stays");
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn archives_without_it_install_nothing() {
        let dir = temp("bad");
        let zip_path = dir.join("f.zip");
        std::fs::write(&zip_path, zip_with("readme.txt", b"no program")).expect("written");
        assert!(unpack_zip(&zip_path, "ffmpeg.exe", &dir.join("ffmpeg.exe")).is_err());
        assert!(!dir.join("ffmpeg.exe").exists());
        let tar_path = dir.join("f.tar.xz");
        std::fs::write(&tar_path, tar_xz_with("ffmpeg-n8.1/bin/ffprobe", b"not it")).expect("written");
        assert!(unpack_tar_xz(&tar_path, "ffmpeg", &dir.join("ffmpeg")).is_err());
        assert!(!dir.join("ffmpeg").exists());
        std::fs::remove_dir_all(&dir).ok();
    }

    /// `FFMPEG_ARCHIVE=<a real .tar.xz> cargo test -p kb_app real_linux_archive -- --ignored`
    #[test]
    #[ignore = "needs the real archive"]
    fn real_linux_archive() {
        let archive = PathBuf::from(std::env::var_os("FFMPEG_ARCHIVE").expect("FFMPEG_ARCHIVE"));
        let out = PathBuf::from(std::env::var_os("FFMPEG_OUT").expect("FFMPEG_OUT"));
        unpack_tar_xz(&archive, "ffmpeg", &out).expect("unpacked");
    }

    #[test]
    fn the_pinned_builds_look_right() {
        for b in [WIN64, WINARM64, LINUX64, LINUXARM64, MACOS] {
            assert_eq!(b.sha256.len(), 64);
            assert!(b.url.contains("/releases/download/") && !b.url.contains("/latest/"), "a floating build would fail its checksum");
            assert!(b.url.ends_with(if b.program.ends_with(".exe") { ".zip" } else { ".tar.xz" }));
        }
    }
}
