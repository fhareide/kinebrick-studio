//! Units, fixed-point LDU and pose types shared by every Kinebrick Studio crate.
//!
//! Conventions (see `docs/01-architecture.md` §Units):
//! - Model space is LDraw: LDU, right-handed, **−Y up**.
//! - Connector matching uses [`Fx100`] (integer 1/100 LDU) so snapping never drifts.
//! - Solvers work in SI (metres, kg, s) with +Y up; [`ldraw_to_si`] / [`si_to_ldraw`] convert.

pub mod camera;
pub mod det;

use glam::{DAffine3, DMat3, DQuat, DVec3};
use serde::{Deserialize, Serialize};

/// LDU per stud (1 stud = 20 LDU = 8 mm).
pub const LDU_PER_STUD: f64 = 20.0;
/// Millimetres per LDU.
pub const MM_PER_LDU: f64 = 0.4;
/// Metres per LDU.
pub const M_PER_LDU: f64 = MM_PER_LDU / 1000.0;
/// Plate height in LDU.
pub const PLATE_LDU: f64 = 8.0;
/// Brick height in LDU.
pub const BRICK_LDU: f64 = 24.0;

/// A length in LDraw units.
#[derive(Debug, Clone, Copy, PartialEq, PartialOrd, Default, Serialize, Deserialize)]
pub struct Ldu(pub f64);

impl Ldu {
    pub fn from_studs(studs: f64) -> Self {
        Self(studs * LDU_PER_STUD)
    }
    pub fn from_mm(mm: f64) -> Self {
        Self(mm / MM_PER_LDU)
    }
    pub fn studs(self) -> f64 {
        self.0 / LDU_PER_STUD
    }
    pub fn mm(self) -> f64 {
        self.0 * MM_PER_LDU
    }
    pub fn metres(self) -> f64 {
        self.0 * M_PER_LDU
    }
}

/// Fixed-point length: integer hundredths of an LDU. Used for exact connector matching and hashing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default, Serialize, Deserialize)]
pub struct Fx100(pub i64);

impl Fx100 {
    pub const SCALE: f64 = 100.0;

    /// Rounds to the nearest 1/100 LDU (ties away from zero).
    pub fn from_ldu(v: f64) -> Self {
        Self((v * Self::SCALE).round() as i64)
    }
    pub fn to_ldu(self) -> f64 {
        self.0 as f64 / Self::SCALE
    }
}

/// A position quantized to [`Fx100`] on each axis.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Default, Serialize, Deserialize)]
pub struct FxVec3 {
    pub x: Fx100,
    pub y: Fx100,
    pub z: Fx100,
}

impl FxVec3 {
    pub fn from_ldu(v: DVec3) -> Self {
        Self { x: Fx100::from_ldu(v.x), y: Fx100::from_ldu(v.y), z: Fx100::from_ldu(v.z) }
    }
    pub fn to_ldu(self) -> DVec3 {
        DVec3::new(self.x.to_ldu(), self.y.to_ldu(), self.z.to_ldu())
    }
}

/// A rigid transform (rotation + translation). Positions in LDU unless stated otherwise.
///
/// LDraw type-1 matrices may scale or mirror; those are kept as [`DAffine3`]. A `Pose` is always
/// proper-rigid and is what parts, bodies and connectors use once placed.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Pose {
    pub rot: DQuat,
    pub pos: DVec3,
}

impl Default for Pose {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Pose {
    pub const IDENTITY: Self = Self { rot: DQuat::IDENTITY, pos: DVec3::ZERO };

    pub fn new(rot: DQuat, pos: DVec3) -> Self {
        Self { rot, pos }
    }

    /// `self ∘ other`: apply `other` first, then `self`.
    pub fn mul(&self, other: &Pose) -> Pose {
        Pose { rot: (self.rot * other.rot).normalize(), pos: self.pos + self.rot * other.pos }
    }

    pub fn inverse(&self) -> Pose {
        let inv = self.rot.inverse();
        Pose { rot: inv, pos: -(inv * self.pos) }
    }

    pub fn transform_point(&self, p: DVec3) -> DVec3 {
        self.pos + self.rot * p
    }

    pub fn transform_vector(&self, v: DVec3) -> DVec3 {
        self.rot * v
    }

    pub fn to_affine(&self) -> DAffine3 {
        DAffine3::from_rotation_translation(self.rot, self.pos)
    }

    /// Extracts a rigid pose from an affine transform if it is a proper rotation within `tol`
    /// (orthonormal columns, determinant +1). Returns `None` for scaled or mirrored matrices.
    pub fn try_from_affine(a: &DAffine3, tol: f64) -> Option<Pose> {
        let m = a.matrix3;
        if !is_rotation(&m, tol) {
            return None;
        }
        Some(Pose { rot: DQuat::from_mat3(&m).normalize(), pos: a.translation })
    }
}

/// True if `m` is orthonormal with determinant +1 (within `tol`).
pub fn is_rotation(m: &DMat3, tol: f64) -> bool {
    let mtm = m.transpose() * *m;
    let id = DMat3::IDENTITY;
    let close = (0..3).all(|c| (mtm.col(c) - id.col(c)).abs().max_element() <= tol);
    close && (m.determinant() - 1.0).abs() <= tol
}

/// True if the matrix flips handedness (negative determinant), as mirrored LDraw references do.
pub fn is_mirrored(m: &DMat3) -> bool {
    m.determinant() < 0.0
}

/// Builds an affine transform from the 12 numbers of an LDraw type-1 line, in file order:
/// `x y z a b c d e f g h i`, where `(a b c / d e f / g h i)` is the row-major 3×3 matrix.
pub fn affine_from_ldraw(n: &[f64; 12]) -> DAffine3 {
    let [x, y, z, a, b, c, d, e, f, g, h, i] = *n;
    DAffine3 { matrix3: DMat3::from_cols(DVec3::new(a, d, g), DVec3::new(b, e, h), DVec3::new(c, f, i)), translation: DVec3::new(x, y, z) }
}

/// Inverse of [`affine_from_ldraw`].
pub fn affine_to_ldraw(t: &DAffine3) -> [f64; 12] {
    let m = t.matrix3;
    let p = t.translation;
    [p.x, p.y, p.z, m.x_axis.x, m.y_axis.x, m.z_axis.x, m.x_axis.y, m.y_axis.y, m.z_axis.y, m.x_axis.z, m.y_axis.z, m.z_axis.z]
}

/// Converts an LDraw-space point (LDU, −Y up) to solver space (metres, +Y up).
///
/// The change of basis is a 180° rotation about X (flip Y and Z), which keeps the frame
/// right-handed, followed by the LDU→metre scale.
pub fn ldraw_to_si(p: DVec3) -> DVec3 {
    DVec3::new(p.x, -p.y, -p.z) * M_PER_LDU
}

/// Inverse of [`ldraw_to_si`].
pub fn si_to_ldraw(p: DVec3) -> DVec3 {
    DVec3::new(p.x, -p.y, -p.z) / M_PER_LDU
}

/// The basis change rotation used by [`ldraw_to_si`], for converting orientations.
pub const LDRAW_TO_SI_ROT: DQuat = DQuat::from_xyzw(1.0, 0.0, 0.0, 0.0);

/// Converts a rigid pose from LDraw space to solver space.
pub fn pose_ldraw_to_si(p: &Pose) -> Pose {
    Pose { rot: (LDRAW_TO_SI_ROT * p.rot * LDRAW_TO_SI_ROT.inverse()).normalize(), pos: ldraw_to_si(p.pos) }
}

/// Converts a rigid pose from solver space to LDraw space.
pub fn pose_si_to_ldraw(p: &Pose) -> Pose {
    let inv = LDRAW_TO_SI_ROT.inverse();
    Pose { rot: (inv * p.rot * LDRAW_TO_SI_ROT).normalize(), pos: si_to_ldraw(p.pos) }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn approx(a: DVec3, b: DVec3) -> bool {
        (a - b).abs().max_element() < 1e-9
    }

    #[test]
    fn unit_conversions() {
        assert_eq!(Ldu::from_studs(1.0).0, 20.0);
        assert!((Ldu(20.0).mm() - 8.0).abs() < 1e-12);
        assert!((Ldu(2500.0).metres() - 1.0).abs() < 1e-12);
        assert_eq!(Fx100::from_ldu(1.234_9), Fx100(123));
        assert_eq!(Fx100::from_ldu(-0.005), Fx100(-1));
    }

    #[test]
    fn ldraw_matrix_roundtrip() {
        let n = [1.0, -24.0, 40.0, 0.0, 0.0, 1.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0];
        let a = affine_from_ldraw(&n);
        assert_eq!(affine_to_ldraw(&a), n);
        // Row-major in the file: x' = a*x + b*y + c*z + x0.
        let p = a.transform_point3(DVec3::new(1.0, 2.0, 3.0));
        assert!(approx(p, DVec3::new(1.0 + 3.0, -24.0 + 2.0, 40.0 - 1.0)));
        assert!(Pose::try_from_affine(&a, 1e-9).is_some());
    }

    #[test]
    fn mirrored_and_scaled_are_not_poses() {
        let mirror = affine_from_ldraw(&[0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
        assert!(is_mirrored(&mirror.matrix3));
        assert!(Pose::try_from_affine(&mirror, 1e-9).is_none());
        let scaled = affine_from_ldraw(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 4.0, 0.0, 0.0, 0.0, 1.0]);
        assert!(Pose::try_from_affine(&scaled, 1e-9).is_none());
    }

    #[test]
    fn si_frame_is_y_up() {
        // LDraw "up" is −Y; in SI it must be +Y.
        let up_ldraw = DVec3::new(0.0, -2500.0, 0.0);
        assert!(approx(ldraw_to_si(up_ldraw), DVec3::new(0.0, 1.0, 0.0)));
    }

    proptest! {
        #[test]
        fn pose_inverse_and_si_roundtrip(
            ax in -1.0f64..1.0, ay in -1.0f64..1.0, az in -1.0f64..1.0, ang in -6.3f64..6.3,
            x in -1000.0f64..1000.0, y in -1000.0f64..1000.0, z in -1000.0f64..1000.0,
        ) {
            let axis = DVec3::new(ax, ay, az);
            prop_assume!(axis.length() > 1e-3);
            let p = Pose::new(DQuat::from_axis_angle(axis.normalize(), ang), DVec3::new(x, y, z));
            let id = p.mul(&p.inverse());
            prop_assert!(approx(id.pos, DVec3::ZERO));
            let back = pose_si_to_ldraw(&pose_ldraw_to_si(&p));
            prop_assert!(approx(back.pos, p.pos));
            let q = DVec3::new(3.0, -7.0, 11.0);
            prop_assert!(approx(back.transform_point(q), p.transform_point(q)));
            // Transforming then converting equals converting then transforming.
            let lhs = ldraw_to_si(p.transform_point(q));
            let rhs = pose_ldraw_to_si(&p).transform_point(ldraw_to_si(q));
            prop_assert!((lhs - rhs).abs().max_element() < 1e-9);
        }
    }
}
