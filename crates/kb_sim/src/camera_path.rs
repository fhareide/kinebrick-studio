//! The timeline's camera track: views at times on the timeline, the camera travelling between
//! them. Playing (with the track's tick on), scrubbing, a recorded tutorial and a video follow it.
//!
//! In the model it is one `!KINEBRICK` line in the main file, beside the timeline's:
//!
//! ```text
//! 0 !KINEBRICK CAMERA keys=0:10;-24;0;0.75;0.55;400,4:10;-24;0;2.1;0.4;260,12:10;-24;0;8.38;0.4;260l
//! 0 !KINEBRICK CAMERA off keys=…
//! ```
//!
//! A key is `time:x;y;z;yaw;pitch;distance`: the point looked at (LDU), the turn about the
//! upright and the look down (radians), and how far away (LDU), as the view stood when the key
//! was set; absolute, so a key stays what was seen however the model changes. The camera eases
//! out of one key and into the next (it rests on each); `l` on a key makes the way to it one
//! steady speed instead (a turntable). The turn is not wrapped: a key a full turn on from the
//! one before goes round once. `off`: kept, but the view is not taken while playing in the app
//! (a recording and a video still follow it).

use glam::Vec3;
use kb_ldraw::fmt_num;
use kb_math::camera::OrbitCamera;

/// A view at a time on the timeline.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CamKey {
    pub t: f64,
    pub target: Vec3,
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
    /// The way here is one steady speed (else eased out of the key before and into this one).
    pub linear: bool,
}

impl CamKey {
    /// The key for `camera` at `t`.
    pub fn of(t: f64, camera: &OrbitCamera, linear: bool) -> Self {
        Self { t, target: camera.target, yaw: camera.yaw, pitch: camera.pitch, distance: camera.distance, linear }
    }

    /// `camera` looking as this key does (its field of view kept).
    pub fn view(&self, camera: &OrbitCamera) -> OrbitCamera {
        OrbitCamera { target: self.target, yaw: self.yaw, pitch: self.pitch, distance: self.distance, ..*camera }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct CameraPath {
    /// By time.
    pub keys: Vec<CamKey>,
    /// Playing in the app takes the view from the track (a recording and a video always do).
    pub on: bool,
}

impl Default for CameraPath {
    fn default() -> Self {
        Self { keys: Vec::new(), on: true }
    }
}

impl CameraPath {
    pub fn is_empty(&self) -> bool {
        self.keys.is_empty()
    }

    /// The view at `t` (a place on the timeline), from `camera` (its field of view kept);
    /// `None` with no keys. Before the first key it is the first, after the last the last.
    pub fn at(&self, t: f64, camera: &OrbitCamera) -> Option<OrbitCamera> {
        let i = self.keys.partition_point(|k| k.t <= t);
        let (a, b) = match (i.checked_sub(1).and_then(|j| self.keys.get(j)), self.keys.get(i)) {
            (Some(a), Some(b)) => (a, b),
            (Some(only), None) | (None, Some(only)) => return Some(only.view(camera)),
            (None, None) => return None,
        };
        let k = ((t - a.t) / (b.t - a.t).max(1e-9)).clamp(0.0, 1.0) as f32;
        let e = if b.linear { k } else { k * k * (3.0 - 2.0 * k) };
        let lerp = |x: f32, y: f32| x + (y - x) * e;
        Some(OrbitCamera {
            target: a.target.lerp(b.target, e),
            yaw: lerp(a.yaw, b.yaw),
            pitch: lerp(a.pitch, b.pitch),
            // Zooms evenly: the same share closer each moment, not the same distance.
            distance: a.distance * (b.distance / a.distance.max(1e-6)).powf(e),
            ..*camera
        })
    }

    /// Sets a key at `t` (snapped to the timeline's grid, within `length`) to `camera`'s view:
    /// a key already there takes it. Returns its index.
    pub fn set_key(&mut self, t: f64, length: f64, camera: &OrbitCamera) -> usize {
        let t = crate::timeline::snap(t).clamp(0.0, length);
        if let Some(i) = self.keys.iter().position(|k| (k.t - t).abs() < crate::timeline::SNAP / 2.0) {
            let linear = self.keys[i].linear;
            self.keys[i] = CamKey::of(t, camera, linear);
            return i;
        }
        let i = self.keys.partition_point(|k| k.t < t);
        self.keys.insert(i, CamKey::of(t, camera, false));
        i
    }

    /// Moves key `i` to `t` (snapped), between its neighbours. Returns where it went.
    pub fn move_key(&mut self, i: usize, t: f64, length: f64) -> usize {
        let snap = crate::timeline::SNAP;
        if i >= self.keys.len() {
            return i;
        }
        let lo = if i == 0 { 0.0 } else { self.keys[i - 1].t + snap };
        let hi = self.keys.get(i + 1).map_or(length, |k| k.t - snap);
        if lo <= hi {
            self.keys[i].t = crate::timeline::snap(t).clamp(lo, hi);
        }
        i
    }

    pub fn remove_key(&mut self, i: usize) {
        if i < self.keys.len() {
            self.keys.remove(i);
        }
    }

    /// The line for the main file (the text after `0 !KINEBRICK `); `None` with no keys.
    pub fn line(&self) -> Option<String> {
        if self.keys.is_empty() {
            return None;
        }
        let n = |v: f64| fmt_num((v * 1000.0).round() / 1000.0);
        let keys: Vec<String> = self
            .keys
            .iter()
            .map(|k| {
                format!(
                    "{}:{};{};{};{};{};{}{}",
                    fmt_num(k.t),
                    n(f64::from(k.target.x)),
                    n(f64::from(k.target.y)),
                    n(f64::from(k.target.z)),
                    n(f64::from(k.yaw)),
                    n(f64::from(k.pitch)),
                    n(f64::from(k.distance)),
                    if k.linear { "l" } else { "" }
                )
            })
            .collect();
        Some(format!("CAMERA{} keys={}", if self.on { "" } else { " off" }, keys.join(",")))
    }

    /// The track from a `CAMERA` line's words after `CAMERA`; `None` when a key does not read.
    pub fn parse(words: &[&str]) -> Option<Self> {
        let mut path = Self { on: !words.iter().any(|w| w.eq_ignore_ascii_case("off")), keys: Vec::new() };
        let keys = words.iter().find_map(|w| w.split_once('=').filter(|(k, _)| k.eq_ignore_ascii_case("keys")).map(|(_, v)| v))?;
        for k in keys.split(',').filter(|k| !k.is_empty()) {
            let (t, view) = k.split_once(':')?;
            let (view, linear) = match view.strip_suffix(['l', 'L']) {
                Some(v) => (v, true),
                None => (view, false),
            };
            let v: Vec<f32> = view.split(';').map(|x| x.trim().parse::<f32>()).collect::<Result<_, _>>().ok()?;
            let [x, y, z, yaw, pitch, distance] = v[..] else { return None };
            let t: f64 = t.parse().ok()?;
            if !t.is_finite() || !v.iter().all(|x| x.is_finite()) || distance <= 0.0 {
                return None;
            }
            path.keys.push(CamKey { t, target: Vec3::new(x, y, z), yaw, pitch, distance, linear });
        }
        path.keys.sort_by(|a, b| a.t.total_cmp(&b.t));
        Some(path)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cam(yaw: f32, distance: f32) -> OrbitCamera {
        OrbitCamera { yaw, distance, ..OrbitCamera::default() }
    }

    #[test]
    fn the_view_travels_between_keys() {
        let mut p = CameraPath::default();
        assert!(p.at(1.0, &cam(0.0, 100.0)).is_none());
        p.set_key(0.0, 10.0, &cam(0.0, 100.0));
        p.set_key(4.0, 10.0, &cam(2.0, 400.0));
        let c = OrbitCamera::default();
        // Before, at and after the keys.
        assert_eq!(p.at(0.0, &c).unwrap().yaw, 0.0);
        assert_eq!(p.at(9.0, &c).unwrap().yaw, 2.0);
        // Eased: halfway in time is halfway there, slower at the ends.
        let mid = p.at(2.0, &c).unwrap();
        assert!((mid.yaw - 1.0).abs() < 1e-5);
        assert!((mid.distance - 200.0).abs() < 1e-3, "zoom is even: {}", mid.distance);
        assert!(p.at(0.4, &c).unwrap().yaw < 0.2);
        // Linear: a steady speed.
        p.keys[1].linear = true;
        assert!((p.at(0.4, &c).unwrap().yaw - 0.2).abs() < 1e-5);
        // The field of view is the camera's own.
        assert_eq!(p.at(1.0, &OrbitCamera { fov_y: 0.3, ..c }).unwrap().fov_y, 0.3);
    }

    #[test]
    fn a_key_set_again_takes_the_view() {
        let mut p = CameraPath::default();
        p.set_key(1.0, 10.0, &cam(0.0, 100.0));
        let i = p.set_key(1.04, 10.0, &cam(1.0, 100.0));
        assert_eq!((i, p.keys.len(), p.keys[0].yaw), (0, 1, 1.0));
        assert_eq!(p.set_key(0.5, 10.0, &cam(0.0, 100.0)), 0);
        assert_eq!(p.move_key(0, 3.0, 10.0), 0);
        assert!((p.keys[0].t - 0.9).abs() < 1e-9, "a key stops short of the next");
    }

    #[test]
    fn the_line_reads_back() {
        let mut p = CameraPath::default();
        p.set_key(0.0, 10.0, &OrbitCamera { target: Vec3::new(10.0, -24.0, 0.5), ..cam(0.75, 400.0) });
        p.set_key(12.0, 20.0, &cam(7.03, 260.0));
        p.keys[1].linear = true;
        p.on = false;
        let line = p.line().unwrap();
        assert!(line.starts_with("CAMERA off keys=0:10;-24;0.5;0.75;"), "{line}");
        assert!(line.ends_with('l'), "{line}");
        let words: Vec<&str> = line.split_whitespace().skip(1).collect();
        let back = CameraPath::parse(&words).unwrap();
        assert_eq!(back.keys.len(), 2);
        assert!(!back.on && back.keys[1].linear && !back.keys[0].linear);
        assert!((back.keys[1].yaw - 7.03).abs() < 1e-4);
        assert!(CameraPath::parse(&["keys=0:1;2;3"]).is_none());
        assert!(CameraPath::default().line().is_none());
    }
}
