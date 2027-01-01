use glam::{Mat4, Vec3, Vec4};

/// Orbit camera in LDraw model space (LDU, −Y up).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OrbitCamera {
    pub target: Vec3,
    /// Rotation around the vertical axis (radians).
    pub yaw: f32,
    /// Elevation above the horizon (radians, positive = looking down).
    pub pitch: f32,
    pub distance: f32,
    pub fov_y: f32,
}

impl Default for OrbitCamera {
    fn default() -> Self {
        Self { target: Vec3::ZERO, yaw: 0.75, pitch: 0.55, distance: 400.0, fov_y: 40f32.to_radians() }
    }
}

/// How near the target zooming in brings the camera before both go forwards (LDU: a stud's spacing),
/// and how far a step takes them then.
const CLOSE: f32 = 20.0;
const STEP: f32 = 6.0;
/// As far as numbers stay exact enough to draw with (LDU, some 400 m).
const FARTHEST: f32 = 1.0e6;

pub const UP: Vec3 = Vec3::new(0.0, -1.0, 0.0);

impl OrbitCamera {
    pub fn eye(&self) -> Vec3 {
        let (sy, cy) = self.yaw.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();
        // Horizontal plane is XZ; "up" is −Y.
        let dir = Vec3::new(cp * sy, -sp, cp * cy);
        self.target + dir * self.distance
    }

    pub fn view(&self) -> Mat4 {
        glam::camera::rh::view::look_at_mat4(self.eye(), self.target, UP)
    }

    /// Reverse-Z infinite perspective (depth 1 at the near plane, 0 at infinity).
    pub fn proj(&self, aspect: f32) -> Mat4 {
        let near = (self.distance * 0.002).clamp(0.05, 10.0);
        glam::camera::rh::proj::directx::perspective_infinite_reverse(self.fov_y, aspect.max(1e-3), near)
    }

    pub fn view_proj(&self, aspect: f32) -> Mat4 {
        self.proj(aspect) * self.view()
    }

    /// The ray through a point of the view (normalized device coordinates, −1..1, +Y up on
    /// screen): from the eye, unit direction, model space.
    pub fn ray(&self, ndc_x: f32, ndc_y: f32, aspect: f32) -> (Vec3, Vec3) {
        let inv = self.view_proj(aspect).inverse();
        let p = inv * Vec4::new(ndc_x, ndc_y, 0.5, 1.0);
        let eye = self.eye();
        (eye, (p.truncate() / p.w - eye).normalize())
    }

    pub fn orbit(&mut self, dx: f32, dy: f32) {
        self.yaw += dx * 0.008;
        self.pitch = (self.pitch + dy * 0.008).clamp(-1.55, 1.55);
    }

    /// Pans by a screen-space delta in pixels for a viewport of `height` pixels.
    pub fn pan(&mut self, dx: f32, dy: f32, height: f32) {
        let units_per_px = 2.0 * self.distance * (self.fov_y * 0.5).tan() / height.max(1.0);
        let view = self.view();
        let right = Vec3::new(view.x_axis.x, view.y_axis.x, view.z_axis.x);
        let up = Vec3::new(view.x_axis.y, view.y_axis.y, view.z_axis.y);
        self.target += (-right * dx + up * dy) * units_per_px;
    }

    /// Zooms in (or out, `steps` < 0), a tenth of the way to the target a step. There is no end to it:
    /// from close to the target ([`CLOSE`]) the camera goes on forwards and takes the target along.
    pub fn zoom(&mut self, steps: f32) {
        let want = self.distance * 0.9f32.powf(steps);
        // A small part may be framed from nearer than that.
        let close = CLOSE.min(self.distance);
        if steps <= 0.0 || want >= close {
            self.distance = want.min(FARTHEST);
            return;
        }
        let used = (close / self.distance).ln() / 0.9f32.ln();
        let ahead = (self.target - self.eye()).normalize_or_zero();
        self.target += ahead * ((steps - used) * STEP);
        self.distance = close;
    }

    /// Frames a bounding sphere.
    pub fn frame(&mut self, center: Vec3, radius: f32) {
        self.target = center;
        self.distance = (radius.max(1.0) / (self.fov_y * 0.5).sin()) * 1.05;
    }
}

/// View-frustum side and near planes (reverse-Z, no far plane), each as `n·p + d >= 0` inside.
#[derive(Debug, Clone, Copy)]
pub struct Frustum {
    planes: [Vec4; 5],
}

impl Frustum {
    pub fn from_view_proj(m: &Mat4) -> Self {
        let r = |i: usize| Vec4::new(m.x_axis[i], m.y_axis[i], m.z_axis[i], m.w_axis[i]);
        let (r0, r1, r2, r3) = (r(0), r(1), r(2), r(3));
        let norm = |p: Vec4| p / p.truncate().length().max(1e-12);
        Self { planes: [norm(r3 + r0), norm(r3 - r0), norm(r3 + r1), norm(r3 - r1), norm(r3 - r2)] }
    }

    pub fn sphere_visible(&self, c: Vec3, r: f32) -> bool {
        self.planes.iter().all(|p| p.truncate().dot(c) + p.w >= -r)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zooming_in_goes_on_past_the_target() {
        let start = OrbitCamera { target: Vec3::new(10.0, -20.0, 5.0), ..Default::default() };
        let ahead = (start.target - start.eye()).normalize();
        let mut cam = start;
        cam.zoom(10.0);
        assert_eq!(cam.target, start.target, "far off it only comes nearer");
        let mut at = (cam.eye() - start.eye()).dot(ahead);
        for _ in 0..100 {
            cam.zoom(1.0);
            let now = (cam.eye() - start.eye()).dot(ahead);
            assert!(now > at + 1.0, "every step moves on: {at} then {now}");
            at = now;
        }
        assert!(at > start.distance + 300.0, "well past where it looked: {at}");
        assert!((cam.eye() - start.eye()).reject_from(ahead).length() < 0.1, "straight on");
        // One long scroll goes as far as many short ones.
        let mut once = start;
        once.zoom(110.0);
        assert!((once.eye() - cam.eye()).length() < 0.5, "{} {}", once.eye(), cam.eye());
        // A part framed from nearer keeps its distance.
        let mut small = OrbitCamera { distance: 3.0, ..start };
        small.zoom(1.0);
        assert_eq!(small.distance, 3.0);
        small.zoom(-5.0);
        assert!(small.distance > 5.0);
    }

    #[test]
    fn camera_looks_at_target_and_frustum_culls() {
        let cam = OrbitCamera { target: Vec3::new(10.0, -20.0, 5.0), ..Default::default() };
        let vp = cam.view_proj(1.5);
        let t = vp * cam.target.extend(1.0);
        assert!((t.x / t.w).abs() < 1e-4 && (t.y / t.w).abs() < 1e-4, "target projects to the centre");
        assert!(t.z / t.w > 0.0 && t.z / t.w < 1.0);
        // Pitch > 0 looks down: the eye is above the target (smaller Y in LDraw).
        assert!(cam.eye().y < cam.target.y);
        let f = Frustum::from_view_proj(&vp);
        assert!(f.sphere_visible(cam.target, 1.0));
        assert!(!f.sphere_visible(cam.eye() + (cam.eye() - cam.target), 1.0), "behind the camera");
        // The centre of the view looks at the target.
        let (o, d) = cam.ray(0.0, 0.0, 1.5);
        assert!((o + d * cam.distance - cam.target).length() < 1e-2);
    }
}
