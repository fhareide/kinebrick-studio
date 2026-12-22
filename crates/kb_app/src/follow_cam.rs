//! The follow camera (View › Follow selected part, `Shift+F`): while the model plays, the view
//! goes along with one part, so a car driving off keeps to the middle of the view. The camera
//! moves by what the part moved since the last frame: orbit, pan and zoom still work and are
//! kept, they are offsets from the part. With **Turn with it** it also turns as the part turns
//! about the vertical, so the view stays behind a car going round a bend; tilts (a car pitching
//! on a bump) are left out, so the horizon stays level.

use glam::{DAffine3, DMat3, DVec3};
use kb_render::OrbitCamera;
use std::time::Instant;

/// What the UI asks of the follow camera.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Act {
    /// Follow the selected part, or stop if it is the one followed (`Shift+F`).
    Toggle,
    /// Follow this scene instance (scripted runs).
    Part(usize),
    Off,
    /// Turn with it on or off.
    Turn(bool),
}

/// What the camera follows, and where the part was last frame.
#[derive(Debug, Clone)]
pub struct Follow {
    /// The scene instance followed.
    pub inst: usize,
    /// The view turns as the part turns about the vertical.
    pub turn: bool,
    /// The model it belongs to (`ModelView::started`): another model ends the follow.
    pub model: Instant,
    last: Option<DAffine3>,
}

impl Follow {
    pub fn new(inst: usize, turn: bool, model: Instant) -> Self {
        Self { inst, turn, model, last: None }
    }

    /// Takes the part where it is now as the start, without moving the camera (after an edit,
    /// so a part moved by hand in Build does not carry the view).
    pub fn rebase(&mut self) {
        self.last = None;
    }

    /// Moves `camera` with the part, now at `now`.
    pub fn step(&mut self, camera: &mut OrbitCamera, now: DAffine3) {
        if let Some(last) = self.last.replace(now) {
            carry(camera, last, now, self.turn);
        }
    }
}

/// `camera` carried from the part at `from` to `to`: its target keeps its offset from the part,
/// turned with the part's turn about the vertical when `turn`.
pub fn carry(camera: &mut OrbitCamera, from: DAffine3, to: DAffine3, turn: bool) {
    let mut off = camera.target.as_dvec3() - from.translation;
    if turn {
        let d = heading_change(from.matrix3, to.matrix3);
        if d != 0.0 {
            off = DMat3::from_rotation_y(d) * off;
            camera.yaw += d as f32;
        }
    }
    let target = to.translation + off;
    if target.is_finite() {
        camera.target = target.as_vec3();
    }
}

/// How far the part turned about the vertical going from `from` to `to` (radians, the way the
/// camera's yaw counts). Tilts about level axes give none.
pub fn heading_change(from: DMat3, to: DMat3) -> f64 {
    let r = to * from.transpose();
    // A level direction, turned: its heading is the turn. Should it point near straight up
    // (a part tipped right over), the other one gives it.
    for e in [DVec3::X, DVec3::Z] {
        let v = r * e;
        if v.x.hypot(v.z) > 0.3 {
            return wrap(v.x.atan2(v.z) - e.x.atan2(e.z));
        }
    }
    0.0
}

fn wrap(a: f64) -> f64 {
    let t = std::f64::consts::TAU;
    (a + std::f64::consts::PI).rem_euclid(t) - std::f64::consts::PI
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;

    fn cam() -> OrbitCamera {
        OrbitCamera { target: Vec3::new(10.0, -20.0, 30.0), ..Default::default() }
    }

    #[test]
    fn moving_part_carries_the_target_and_keeps_the_view() {
        let mut c = cam();
        let before = c;
        let mut f = Follow::new(0, false, Instant::now());
        f.step(&mut c, DAffine3::from_translation(DVec3::new(5.0, 0.0, 0.0)));
        assert_eq!(c, before, "the first frame only takes the start");
        f.step(&mut c, DAffine3::from_translation(DVec3::new(105.0, 0.0, -40.0)));
        assert!((c.target - Vec3::new(110.0, -20.0, -10.0)).length() < 1e-4);
        assert_eq!((c.yaw, c.pitch, c.distance), (before.yaw, before.pitch, before.distance));
    }

    #[test]
    fn turning_part_turns_the_view_with_it() {
        let mut c = cam();
        let yaw0 = c.yaw;
        let eye_off0 = c.eye() - c.target;
        let from = DAffine3::IDENTITY;
        // Turned a quarter about the vertical, around the origin.
        let to = DAffine3::from_rotation_y(std::f64::consts::FRAC_PI_2);
        carry(&mut c, from, to, true);
        assert!((c.yaw - yaw0 - std::f32::consts::FRAC_PI_2).abs() < 1e-5);
        // The target went round the part the same way the part turned.
        let want = (to.matrix3 * cam().target.as_dvec3()).as_vec3();
        assert!((c.target - want).length() < 1e-3, "{:?} vs {want:?}", c.target);
        // And the eye sits where the part's turn takes it.
        let eye_off = c.eye() - c.target;
        let want_off = (to.matrix3 * eye_off0.as_dvec3()).as_vec3();
        assert!((eye_off - want_off).length() < 1e-2, "{eye_off:?} vs {want_off:?}");
    }

    #[test]
    fn tilts_do_not_turn_the_view() {
        assert!(heading_change(DMat3::IDENTITY, DMat3::from_rotation_x(0.4)).abs() < 1e-9);
        assert!(heading_change(DMat3::IDENTITY, DMat3::from_rotation_z(0.4)).abs() < 1e-9);
        let base = DMat3::from_rotation_y(2.0);
        assert!((heading_change(base, DMat3::from_rotation_y(2.3)) - 0.3).abs() < 1e-9);
        // Across the half turn.
        assert!((heading_change(DMat3::from_rotation_y(3.1), DMat3::from_rotation_y(-3.1)) - (std::f64::consts::TAU - 6.2)).abs() < 1e-9);
    }

    #[test]
    fn without_turn_a_turning_part_only_moves_the_target() {
        let mut c = cam();
        let yaw0 = c.yaw;
        carry(&mut c, DAffine3::IDENTITY, DAffine3::from_rotation_y(1.0), false);
        assert_eq!(c.yaw, yaw0);
        assert_eq!(c.target, cam().target);
    }
}
