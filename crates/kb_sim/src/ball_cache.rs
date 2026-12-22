//! A cached ball run on disk, so it outlives the app (an After Effects style cache). One file per
//! run, named by a key that hashes everything the run depends on: the model's files, its meshes,
//! the pose it starts from, the setup, the ball settings and the timeline. Frames are appended as
//! they are computed; a file cut short (the app closed while caching) reads up to its last whole
//! frame. Frames are stored in single precision, each pose and ball only when it moved since the
//! frame before; the meters' lists only by what was added. Reading one back is for showing it:
//! the run itself goes on from the simulation, never from a file.

use crate::ball_run::Frame;
use glam::{DAffine3, DMat3, DVec3};
use kb_physics::Meters;
use std::fs::{File, OpenOptions};
use std::io::{BufWriter, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};

const MAGIC: &[u8; 4] = b"KBBC";
const VERSION: u32 = 2;
const HEADER: u64 = 16;
/// What the cache folder may hold in all before the oldest runs go (bytes).
const FOLDER_LIMIT: u64 = 2 << 30;

/// A stable 64-bit hash (FNV-1a): the same key on every run and computer. Takes bytes and `Debug`
/// text (`write!(key, "{x:?}")`).
#[derive(Debug, Clone, Copy)]
pub struct Key(pub u64);

impl Default for Key {
    fn default() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }
}

impl Key {
    pub fn bytes(&mut self, b: &[u8]) {
        for &x in b {
            self.0 ^= u64::from(x);
            self.0 = self.0.wrapping_mul(0x0100_0000_01b3);
        }
    }

    pub fn f64s(&mut self, v: impl IntoIterator<Item = f64>) {
        for x in v {
            self.bytes(&x.to_bits().to_le_bytes());
        }
    }
}

impl std::fmt::Write for Key {
    fn write_str(&mut self, s: &str) -> std::fmt::Result {
        self.bytes(s.as_bytes());
        Ok(())
    }
}

/// The file for the run with `key` in `dir`.
pub fn path(dir: &Path, key: u64) -> PathBuf {
    dir.join(format!("{key:016x}.kbc"))
}

/// The frames saved for `key`, and where each ends in the file. Nothing if there is no file or it
/// is for another key or version.
pub fn load(dir: &Path, key: u64) -> (Vec<Frame>, Vec<u64>) {
    let none = (Vec::new(), Vec::new());
    let Ok(mut f) = File::open(path(dir, key)) else { return none };
    let mut buf = Vec::new();
    if f.read_to_end(&mut buf).is_err() || buf.len() < HEADER as usize || &buf[..4] != MAGIC {
        return none;
    }
    let mut r = Reader { b: &buf, at: 4 };
    if r.u32() != Some(VERSION) || r.u64() != Some(key) {
        return none;
    }
    let mut frames = Vec::new();
    let mut ends = Vec::new();
    let mut prev = Prev::default();
    while let Some(len) = r.u32() {
        let len = len as usize;
        let Some(rec) = buf.get(r.at..r.at + len) else { break };
        r.at += len;
        let Some(f) = decode(rec, &mut prev) else { break };
        frames.push(f);
        ends.push(r.at as u64);
    }
    (frames, ends)
}

/// Appends a run's frames to its file.
#[derive(Debug)]
pub struct Writer {
    out: BufWriter<File>,
    prev: Prev,
    unflushed: usize,
}

impl Writer {
    /// Opens the file for `key` to go on after `frames` (read with [`load`], `len` bytes of it):
    /// anything after them is cut. With no frames it starts the file afresh.
    pub fn open(dir: &Path, key: u64, frames: &[Frame], len: u64) -> std::io::Result<Self> {
        std::fs::create_dir_all(dir)?;
        let p = path(dir, key);
        let mut file = OpenOptions::new().create(true).truncate(false).read(true).write(true).open(&p)?;
        let mut prev = Prev::default();
        if frames.is_empty() || len < HEADER {
            file.set_len(0)?;
            file.write_all(MAGIC)?;
            file.write_all(&VERSION.to_le_bytes())?;
            file.write_all(&key.to_le_bytes())?;
        } else {
            file.set_len(len)?;
            file.seek(SeekFrom::End(0))?;
            // The state the next frame is stored against: the last one as read back.
            let mut scratch = Vec::new();
            for f in frames {
                scratch.clear();
                encode(f, &mut prev, &mut scratch);
            }
        }
        Ok(Self { out: BufWriter::new(file), prev, unflushed: 0 })
    }

    /// Adds a frame (written out a second's worth at a time, and when dropped).
    pub fn push(&mut self, f: &Frame) -> std::io::Result<()> {
        let mut rec = Vec::with_capacity(4096);
        encode(f, &mut self.prev, &mut rec);
        self.out.write_all(&(rec.len() as u32).to_le_bytes())?;
        self.out.write_all(&rec)?;
        self.unflushed += 1;
        if self.unflushed >= 60 {
            self.unflushed = 0;
            self.out.flush()?;
        }
        Ok(())
    }
}

impl Drop for Writer {
    fn drop(&mut self) {
        let _ = self.out.flush();
    }
}

/// Removes the oldest cached runs while the folder holds more than its limit, keeping `keep`.
pub fn prune(dir: &Path, keep: u64) {
    let Ok(rd) = std::fs::read_dir(dir) else { return };
    let mut files: Vec<(std::time::SystemTime, u64, PathBuf)> = rd
        .flatten()
        .filter(|e| e.path().extension().is_some_and(|x| x == "kbc"))
        .filter_map(|e| {
            let m = e.metadata().ok()?;
            Some((m.modified().ok()?, m.len(), e.path()))
        })
        .collect();
    let mut total: u64 = files.iter().map(|f| f.1).sum();
    files.sort_by_key(|f| f.0);
    let keep = path(dir, keep);
    for (_, len, p) in files {
        if total <= FOLDER_LIMIT {
            break;
        }
        if p != keep && std::fs::remove_file(&p).is_ok() {
            total -= len;
        }
    }
}

/// The last frame stored, in the precision it was stored in: what the next is compared with.
#[derive(Debug, Default)]
struct Prev {
    poses: Vec<[f32; 12]>,
    balls: Vec<[f32; 12]>,
    meters: Meters,
}

fn pose32(p: &DAffine3) -> [f32; 12] {
    let mut a = [0.0; 12];
    for (i, v) in p.matrix3.to_cols_array().iter().chain(p.translation.to_array().iter()).enumerate() {
        a[i] = *v as f32;
    }
    a
}

fn ball32(b: &([[f64; 3]; 3], [f64; 3])) -> [f32; 12] {
    let mut a = [0.0; 12];
    for (i, v) in b.0.iter().flatten().chain(b.1.iter()).enumerate() {
        a[i] = *v as f32;
    }
    a
}

/// Writes `items` as a count, a bit per item (changed since `prev`), and the changed ones.
fn put_changed(out: &mut Vec<u8>, items: Vec<[f32; 12]>, prev: &mut Vec<[f32; 12]>) {
    out.extend((items.len() as u32).to_le_bytes());
    let mut mask = vec![0u8; items.len().div_ceil(8)];
    let mut vals = Vec::new();
    for (i, a) in items.iter().enumerate() {
        if prev.get(i) != Some(a) {
            mask[i / 8] |= 1 << (i % 8);
            vals.extend(a.iter().flat_map(|v| v.to_le_bytes()));
        }
    }
    out.extend(mask);
    out.extend(vals);
    *prev = items;
}

fn get_changed(r: &mut Reader, prev: &mut Vec<[f32; 12]>) -> Option<()> {
    let n = r.u32()? as usize;
    let mask = r.take(n.div_ceil(8))?.to_vec();
    prev.resize(n, [0.0; 12]);
    for (i, slot) in prev.iter_mut().enumerate() {
        if mask[i / 8] & (1 << (i % 8)) != 0 {
            for v in slot.iter_mut() {
                *v = r.f32()?;
            }
        }
    }
    Some(())
}

/// A list that only grew since `prev` is written as what was added; otherwise whole.
fn put_list<T: PartialEq + Copy>(out: &mut Vec<u8>, now: &[T], prev: &[T], put: impl Fn(&mut Vec<u8>, &T)) {
    let grew = now.len() >= prev.len() && now[..prev.len()] == *prev;
    let from = if grew { prev.len() } else { 0 };
    out.push(u8::from(grew));
    out.extend(((now.len() - from) as u32).to_le_bytes());
    for x in &now[from..] {
        put(out, x);
    }
}

fn get_list<T: Copy>(r: &mut Reader, prev: &[T], get: impl Fn(&mut Reader) -> Option<T>) -> Option<Vec<T>> {
    let grew = r.u8()? != 0;
    let n = r.u32()? as usize;
    let mut v = if grew { prev.to_vec() } else { Vec::new() };
    for _ in 0..n {
        v.push(get(r)?);
    }
    Some(v)
}

fn put_place(out: &mut Vec<u8>, x: &(f64, [f64; 3])) {
    for v in [x.0, x.1[0], x.1[1], x.1[2]] {
        out.extend(v.to_le_bytes());
    }
}

fn get_place(r: &mut Reader) -> Option<(f64, [f64; 3])> {
    Some((r.f64()?, [r.f64()?, r.f64()?, r.f64()?]))
}

fn encode(f: &Frame, prev: &mut Prev, out: &mut Vec<u8>) {
    out.extend(f.t.to_le_bytes());
    out.extend(f.mech_t.to_le_bytes());
    out.extend((f.q.len() as u32).to_le_bytes());
    out.extend(f.q.iter().flat_map(|v| v.to_le_bytes()));
    put_changed(out, f.poses.iter().map(pose32).collect(), &mut prev.poses);
    put_changed(out, f.balls.iter().map(ball32).collect(), &mut prev.balls);
    let mut bits = vec![0u8; f.delivered.len().div_ceil(8)];
    for (i, &d) in f.delivered.iter().enumerate() {
        bits[i / 8] |= u8::from(d) << (i % 8);
    }
    out.extend((f.delivered.len() as u32).to_le_bytes());
    out.extend(bits);
    out.push(u8::from(f.level));
    out.extend((f.owed as u32).to_le_bytes());
    out.extend((f.ms_per_step as f32).to_le_bytes());
    out.extend((f.speed as f32).to_le_bytes());
    let m = &f.meters;
    out.extend((m.spawned as u32).to_le_bytes());
    out.extend((m.jammed_now as u32).to_le_bytes());
    for n in [f.kept.0, f.kept.1, f.kept.2] {
        out.extend((n as u32).to_le_bytes());
    }
    out.extend((m.delivered.len() as u32).to_le_bytes());
    for (k, sink) in m.delivered.iter().enumerate() {
        let before = prev.meters.delivered.get(k).map_or(&[][..], |v| &v[..]);
        put_list(out, sink, before, |o, t| o.extend(t.to_le_bytes()));
    }
    put_list(out, &m.escaped, &prev.meters.escaped, put_place);
    put_list(out, &m.jammed, &prev.meters.jammed, put_place);
    prev.meters = m.clone();
}

fn decode(rec: &[u8], prev: &mut Prev) -> Option<Frame> {
    let mut r = Reader { b: rec, at: 0 };
    let t = r.f64()?;
    let mech_t = r.f64()?;
    let nq = r.u32()? as usize;
    let q = (0..nq).map(|_| r.f64()).collect::<Option<Vec<_>>>()?;
    get_changed(&mut r, &mut prev.poses)?;
    get_changed(&mut r, &mut prev.balls)?;
    let nd = r.u32()? as usize;
    let bits = r.take(nd.div_ceil(8))?;
    let delivered = (0..nd).map(|i| bits[i / 8] & (1 << (i % 8)) != 0).collect();
    let level = r.u8()? != 0;
    let owed = r.u32()? as usize;
    let ms_per_step = f64::from(r.f32()?);
    let speed = f64::from(r.f32()?);
    let spawned = r.u32()? as usize;
    let jammed_now = r.u32()? as usize;
    let kept = (r.u32()? as usize, r.u32()? as usize, r.u32()? as usize);
    let sinks = r.u32()? as usize;
    let mut delivered_t = Vec::with_capacity(sinks);
    for k in 0..sinks {
        let before = prev.meters.delivered.get(k).map_or(&[][..], |v| &v[..]);
        delivered_t.push(get_list(&mut r, before, |r| r.f64())?);
    }
    let escaped = get_list(&mut r, &prev.meters.escaped, get_place)?;
    let jammed = get_list(&mut r, &prev.meters.jammed, get_place)?;
    let meters = Meters { spawned, delivered: delivered_t, escaped, jammed, jammed_now };
    prev.meters = meters.clone();
    let wide = |a: &[f32; 12]| a.map(f64::from);
    let poses = prev
        .poses
        .iter()
        .map(|a| {
            let a = wide(a);
            DAffine3 { matrix3: DMat3::from_cols_slice(&a[..9]), translation: DVec3::new(a[9], a[10], a[11]) }
        })
        .collect();
    let balls = prev
        .balls
        .iter()
        .map(|a| {
            let a = wide(a);
            ([[a[0], a[1], a[2]], [a[3], a[4], a[5]], [a[6], a[7], a[8]]], [a[9], a[10], a[11]])
        })
        .collect();
    Some(Frame {
        t,
        mech_t,
        q,
        poses,
        balls,
        delivered,
        level,
        meters,
        kept,
        owed,
        ms_per_step,
        speed,
        motors: Vec::new(),
        supplies: Vec::new(),
    })
}

struct Reader<'a> {
    b: &'a [u8],
    at: usize,
}

impl<'a> Reader<'a> {
    fn take(&mut self, n: usize) -> Option<&'a [u8]> {
        let s = self.b.get(self.at..self.at + n)?;
        self.at += n;
        Some(s)
    }
    fn u8(&mut self) -> Option<u8> {
        Some(self.take(1)?[0])
    }
    fn u32(&mut self) -> Option<u32> {
        Some(u32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }
    fn u64(&mut self) -> Option<u64> {
        Some(u64::from_le_bytes(self.take(8)?.try_into().ok()?))
    }
    fn f32(&mut self) -> Option<f32> {
        Some(f32::from_le_bytes(self.take(4)?.try_into().ok()?))
    }
    fn f64(&mut self) -> Option<f64> {
        Some(f64::from_le_bytes(self.take(8)?.try_into().ok()?))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(i: usize) -> Frame {
        let x = i as f64;
        Frame {
            t: x / 60.0,
            mech_t: x / 60.0,
            q: vec![x * 0.1, 2.0],
            poses: vec![DAffine3::IDENTITY, DAffine3::from_translation(DVec3::new(x, 0.0, 1.5))],
            balls: (0..i.min(3)).map(|k| ([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [k as f64, -x, 0.25])).collect(),
            delivered: (0..i.min(3)).map(|k| k == 0).collect(),
            level: false,
            meters: Meters {
                spawned: i.min(3),
                delivered: vec![(0..i / 2).map(|k| k as f64).collect()],
                escaped: if i > 4 { vec![(1.0, [1.0, 2.0, 3.0])] } else { Vec::new() },
                jammed: Vec::new(),
                jammed_now: 0,
            },
            kept: (i.min(2), i / 4, 0),
            owed: 1,
            ms_per_step: 0.25,
            speed: 3.0,
            motors: Vec::new(),
            supplies: Vec::new(),
        }
    }

    #[test]
    fn a_saved_run_reads_back_and_goes_on_after_a_cut() {
        let dir = tempfile::tempdir().unwrap();
        let frames: Vec<Frame> = (0..10).map(frame).collect();
        {
            let mut w = Writer::open(dir.path(), 7, &[], 0).unwrap();
            for f in &frames[..6] {
                w.push(f).unwrap();
            }
        }
        let (back, ends) = load(dir.path(), 7);
        assert_eq!(back.len(), 6);
        assert_eq!(ends.len(), 6);
        for (a, b) in back.iter().zip(&frames) {
            assert_eq!(a.q, b.q);
            assert_eq!(a.poses, b.poses);
            assert_eq!(a.balls, b.balls);
            assert_eq!(a.delivered, b.delivered);
            assert_eq!(a.meters.delivered, b.meters.delivered);
            assert_eq!(a.meters.escaped, b.meters.escaped);
        }
        // Another key's file is not this run's.
        assert!(load(dir.path(), 8).0.is_empty());
        // A torn last frame (the app closed while writing) is left out, and the run goes on.
        let p = path(dir.path(), 7);
        let full = std::fs::metadata(&p).unwrap().len();
        OpenOptions::new().write(true).open(&p).unwrap().set_len(full - 5).unwrap();
        let (back, ends2) = load(dir.path(), 7);
        assert_eq!(back.len(), 5);
        assert_eq!(ends2[..], ends[..5]);
        {
            let mut w = Writer::open(dir.path(), 7, &back, ends2[4]).unwrap();
            for f in &frames[5..] {
                w.push(f).unwrap();
            }
        }
        let (back, _) = load(dir.path(), 7);
        assert_eq!(back.len(), 10);
        assert_eq!(back[9].poses, frames[9].poses);
        assert_eq!(back[9].meters.delivered, frames[9].meters.delivered);
    }

    #[test]
    fn the_key_hashes_bytes_and_text_the_same_every_time() {
        use std::fmt::Write as _;
        let mut a = Key::default();
        write!(a, "{:?}", (1.5, "x")).unwrap();
        let mut b = Key::default();
        b.bytes(b"(1.5, \"x\")");
        assert_eq!(a.0, b.0);
        assert_eq!(Key::default().0, 0xcbf2_9ce4_8422_2325);
    }
}
