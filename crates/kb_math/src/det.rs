//! Transcendental functions the engine computes with: the platform's by default, and `libm`'s with
//! the `deterministic` feature, which gives the same bits on every platform (plan engine-split E3).
//! `sqrt` and the arithmetic operators are exact in IEEE 754 everywhere and need no wrapper.
//!
//! Engine crates call these (`x.dsin()`) instead of `f64::sin` and friends. The feature also makes
//! glam use `libm`.

/// Whether this build computes the same bits on every platform.
pub const ON: bool = cfg!(feature = "deterministic");

/// FNV-1a over the bits of a simulation's state, to compare runs (a replay, another platform).
#[derive(Debug, Clone)]
pub struct StateHash(u64);

impl Default for StateHash {
    fn default() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }
}

impl StateHash {
    pub fn u64(&mut self, x: u64) {
        for b in x.to_le_bytes() {
            self.0 = (self.0 ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
        }
    }

    /// Hashes the bits, so -0.0 and 0.0 (and NaNs) differ.
    pub fn f64(&mut self, x: f64) {
        self.u64(x.to_bits());
    }

    pub fn f64s(&mut self, xs: &[f64]) {
        self.u64(xs.len() as u64);
        for &x in xs {
            self.f64(x);
        }
    }

    pub fn affine(&mut self, a: &glam::DAffine3) {
        self.f64s(&a.to_cols_array());
    }

    pub fn finish(&self) -> u64 {
        self.0
    }
}

/// `sin`, `cos`, … that follow the `deterministic` feature.
pub trait Det: Sized {
    fn dsin(self) -> Self;
    fn dcos(self) -> Self;
    fn dsin_cos(self) -> (Self, Self);
    fn dtan(self) -> Self;
    fn dasin(self) -> Self;
    fn dacos(self) -> Self;
    fn datan(self) -> Self;
    fn datan2(self, x: Self) -> Self;
    fn dexp(self) -> Self;
    fn dln(self) -> Self;
    fn dpowf(self, n: Self) -> Self;
    fn dhypot(self, o: Self) -> Self;
}

#[cfg(feature = "deterministic")]
macro_rules! imp {
    ($t:ty, $sin:ident, $cos:ident, $tan:ident, $asin:ident, $acos:ident, $atan:ident, $atan2:ident, $exp:ident, $ln:ident, $pow:ident, $hypot:ident) => {
        impl Det for $t {
            fn dsin(self) -> Self {
                libm::$sin(self)
            }
            fn dcos(self) -> Self {
                libm::$cos(self)
            }
            fn dsin_cos(self) -> (Self, Self) {
                (libm::$sin(self), libm::$cos(self))
            }
            fn dtan(self) -> Self {
                libm::$tan(self)
            }
            fn dasin(self) -> Self {
                libm::$asin(self)
            }
            fn dacos(self) -> Self {
                libm::$acos(self)
            }
            fn datan(self) -> Self {
                libm::$atan(self)
            }
            fn datan2(self, x: Self) -> Self {
                libm::$atan2(self, x)
            }
            fn dexp(self) -> Self {
                libm::$exp(self)
            }
            fn dln(self) -> Self {
                libm::$ln(self)
            }
            fn dpowf(self, n: Self) -> Self {
                libm::$pow(self, n)
            }
            fn dhypot(self, o: Self) -> Self {
                libm::$hypot(self, o)
            }
        }
    };
}

#[cfg(feature = "deterministic")]
imp!(f64, sin, cos, tan, asin, acos, atan, atan2, exp, log, pow, hypot);
#[cfg(feature = "deterministic")]
imp!(f32, sinf, cosf, tanf, asinf, acosf, atanf, atan2f, expf, logf, powf, hypotf);

#[cfg(not(feature = "deterministic"))]
macro_rules! imp {
    ($t:ty) => {
        impl Det for $t {
            fn dsin(self) -> Self {
                self.sin()
            }
            fn dcos(self) -> Self {
                self.cos()
            }
            fn dsin_cos(self) -> (Self, Self) {
                self.sin_cos()
            }
            fn dtan(self) -> Self {
                self.tan()
            }
            fn dasin(self) -> Self {
                self.asin()
            }
            fn dacos(self) -> Self {
                self.acos()
            }
            fn datan(self) -> Self {
                self.atan()
            }
            fn datan2(self, x: Self) -> Self {
                self.atan2(x)
            }
            fn dexp(self) -> Self {
                self.exp()
            }
            fn dln(self) -> Self {
                self.ln()
            }
            fn dpowf(self, n: Self) -> Self {
                self.powf(n)
            }
            fn dhypot(self, o: Self) -> Self {
                self.hypot(o)
            }
        }
    };
}

#[cfg(not(feature = "deterministic"))]
imp!(f64);
#[cfg(not(feature = "deterministic"))]
imp!(f32);

#[cfg(test)]
mod tests {
    use super::Det;

    #[test]
    fn agrees_with_the_platform_to_an_ulp_or_two() {
        for i in -100..=100 {
            let x = f64::from(i) * 0.137;
            assert!((x.dsin() - x.sin()).abs() <= 4.0 * f64::EPSILON);
            assert!((x.dcos() - x.cos()).abs() <= 4.0 * f64::EPSILON);
            assert!((x.datan2(1.3) - x.atan2(1.3)).abs() <= 4.0 * f64::EPSILON);
            assert_eq!(x.dsin_cos(), (x.dsin(), x.dcos()));
        }
    }
}
