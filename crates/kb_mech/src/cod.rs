//! Complete orthogonal decomposition: one rank-revealing QR per matrix gives the rank, the
//! minimum-norm least-squares solution and an orthonormal basis of the null space together (plan
//! `sim-engine.md`, SE3c). It replaces an SVD for the solution plus an eigen decomposition of
//! `AᵀA` for the null space.
//!
//! `A·P = Q·[R₁; 0]` by Householder reflections with column pivoting (the column of largest
//! remaining norm first, Businger and Golub), cut where that norm falls to the tolerance: the rank
//! `r`. Then `R₁ᵀ = Z·[T; 0]` without pivoting, so `A = Q·[Tᵀ 0; 0 0]·Zᵀ·Pᵀ`: the last `n − r`
//! columns of `P·Z` span the null space and the first `r` carry the solution.
//!
//! Written out here rather than taken from nalgebra, whose pivoted QR picks the column with the
//! largest single entry (not norm) and is not meant to reveal rank. Plain loops, the same on every
//! processor.

use crate::timing::{self, Stage};
use nalgebra::{DMatrix, DVector};

/// A matrix's complete orthogonal decomposition.
pub(crate) struct Cod {
    rows: usize,
    cols: usize,
    /// How many directions the matrix sees: pivots above the tolerance.
    pub rank: usize,
    /// The first QR, column-major: the reflectors below the diagonal (with their heads) and `R`
    /// above it.
    qr: Vec<f64>,
    /// `2 / |v|²` of each reflector of `qr`.
    beta: Vec<f64>,
    /// The column of the matrix at each pivoted position.
    perm: Vec<usize>,
    /// The second QR, of `R₁ᵀ` (`cols × rank`), stored like the first.
    zt: Vec<f64>,
    zbeta: Vec<f64>,
    /// `T`'s diagonal.
    tdiag: Vec<f64>,
}

/// Makes column `i` of the column-major `a` (`m` rows) zero below row `i` by a reflector, stored
/// in its place. Returns the new diagonal entry and the reflector's `2 / |v|²` (0: nothing to do).
fn reflect(a: &mut [f64], m: usize, i: usize) -> (f64, f64) {
    let col = &mut a[i * m + i..(i + 1) * m];
    let norm = col.iter().map(|v| v * v).sum::<f64>().sqrt();
    if norm == 0.0 {
        return (0.0, 0.0);
    }
    let alpha = if col[0] >= 0.0 { -norm } else { norm };
    let beta = 1.0 / (norm * (norm + col[0].abs()));
    col[0] -= alpha;
    (alpha, beta)
}

/// Applies the reflector in column `i` of `a` (`m` rows) to `x` (rows `i..m` of a column).
#[inline]
fn apply(a: &[f64], m: usize, i: usize, beta: f64, x: &mut [f64]) {
    if beta == 0.0 {
        return;
    }
    let v = &a[i * m + i..(i + 1) * m];
    let w = beta * v.iter().zip(x.iter()).map(|(v, x)| v * x).sum::<f64>();
    for (x, v) in x.iter_mut().zip(v) {
        *x -= w * v;
    }
}

impl Cod {
    /// Decomposes `a`. A direction counts as seen while its pivot is above `tol(largest pivot)`.
    pub fn new(a: &DMatrix<f64>, tol: impl Fn(f64) -> f64) -> Self {
        let _t = timing::scope(Stage::Decompose);
        let (m, n) = a.shape();
        let mut qr = a.as_slice().to_vec();
        let mut perm: Vec<usize> = (0..n).collect();
        let mut beta = Vec::new();
        let mut rdiag = Vec::new();
        let mut cut = 0.0;
        for i in 0..m.min(n) {
            // The column with most left below row i.
            let (mut best, mut most) = (i, -1.0);
            for j in i..n {
                let left: f64 = qr[j * m + i..(j + 1) * m].iter().map(|v| v * v).sum();
                if left > most {
                    (best, most) = (j, left);
                }
            }
            let most = most.sqrt();
            if i == 0 {
                cut = tol(most);
            }
            if most <= cut {
                break;
            }
            if best != i {
                perm.swap(i, best);
                for r in 0..m {
                    qr.swap(i * m + r, best * m + r);
                }
            }
            let (alpha, b) = reflect(&mut qr, m, i);
            let (head, tail) = qr.split_at_mut((i + 1) * m);
            for j in 0..n - i - 1 {
                apply(head, m, i, b, &mut tail[j * m + i..(j + 1) * m]);
            }
            rdiag.push(alpha);
            beta.push(b);
        }
        let rank = rdiag.len();
        // R₁ᵀ, n × rank: column i is row i of R₁.
        let mut zt = vec![0.0; n * rank];
        for i in 0..rank {
            zt[i * n + i] = rdiag[i];
            for j in i + 1..n {
                zt[i * n + j] = qr[j * m + i];
            }
        }
        let mut zbeta = Vec::with_capacity(rank);
        let mut tdiag = Vec::with_capacity(rank);
        for i in 0..rank {
            let (alpha, b) = reflect(&mut zt, n, i);
            let (head, tail) = zt.split_at_mut((i + 1) * n);
            for j in 0..rank - i - 1 {
                apply(head, n, i, b, &mut tail[j * n + i..(j + 1) * n]);
            }
            tdiag.push(alpha);
            zbeta.push(b);
        }
        Self { rows: m, cols: n, rank, qr, beta, perm, zt, zbeta, tdiag }
    }

    /// `P·Z·y` for a `y` in the second QR's frame, in place and then put back in column order.
    fn back(&self, mut y: Vec<f64>) -> Vec<f64> {
        let n = self.cols;
        for i in (0..self.rank).rev() {
            apply(&self.zt, n, i, self.zbeta[i], &mut y[i..]);
        }
        let mut x = vec![0.0; n];
        for (i, &p) in self.perm.iter().enumerate() {
            x[p] = y[i];
        }
        x
    }

    /// The shortest `x` minimising `|a·x − b|` over the directions the matrix sees.
    pub fn solve(&self, b: &DVector<f64>) -> DVector<f64> {
        let (m, n, r) = (self.rows, self.cols, self.rank);
        let mut c = b.as_slice().to_vec();
        for i in 0..r {
            apply(&self.qr, m, i, self.beta[i], &mut c[i..]);
        }
        // Tᵀ·u = c: T is upper, stored above the diagonal of `zt`.
        let mut y = vec![0.0; n];
        for i in 0..r {
            let sum: f64 = (0..i).map(|k| self.zt[i * n + k] * y[k]).sum();
            y[i] = (c[i] - sum) / self.tdiag[i];
        }
        DVector::from_vec(self.back(y))
    }

    /// An orthonormal basis (columns) of the directions the matrix does not see.
    pub fn null(&self) -> DMatrix<f64> {
        let (n, r) = (self.cols, self.rank);
        let mut out = DMatrix::zeros(n, n - r);
        for j in r..n {
            let mut y = vec![0.0; n];
            y[j] = 1.0;
            out.column_mut(j - r).copy_from_slice(&self.back(y));
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn random(m: usize, n: usize, seed: &mut u64) -> DMatrix<f64> {
        DMatrix::from_fn(m, n, |_, _| {
            *seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((*seed >> 33) as f64 / (1u64 << 31) as f64) - 1.0
        })
    }

    /// The minimum-norm solution by SVD (well-conditioned test matrices only).
    fn by_svd(a: &DMatrix<f64>, b: &DVector<f64>, tol: f64) -> DVector<f64> {
        a.clone().svd(true, true).solve(b, tol).unwrap()
    }

    fn check(a: &DMatrix<f64>, rank: usize, seed: &mut u64) {
        let (m, n) = a.shape();
        let cod = Cod::new(a, |_| 1e-3);
        assert_eq!(cod.rank, rank, "{m}x{n}");
        let null = cod.null();
        assert_eq!(null.ncols(), n - rank);
        assert!((a * &null).amax() < 1e-12, "the null space is not seen: {}", (a * &null).amax());
        let eye = DMatrix::identity(n - rank, n - rank);
        assert!((null.transpose() * &null - eye).amax() < 1e-12, "and is orthonormal");
        let b = random(m, 1, seed).column(0).into_owned();
        let x = cod.solve(&b);
        let want = by_svd(a, &b, 1e-3);
        assert!((&x - &want).amax() < 1e-9 * want.amax().max(1.0), "{m}x{n} rank {rank}: {x} against {want}");
    }

    #[test]
    fn full_rank_wide_tall_and_square() {
        let mut seed = 7;
        for (m, n) in [(5, 5), (3, 8), (8, 3), (1, 4), (4, 1), (36, 80), (78, 80)] {
            let a = random(m, n, &mut seed);
            check(&a, m.min(n), &mut seed);
        }
    }

    #[test]
    fn rank_deficient_matrices_and_repeated_columns() {
        let mut seed = 11;
        // A product of thin factors has their rank.
        for (m, n, r) in [(6, 6, 3), (4, 9, 2), (9, 4, 2), (40, 44, 17)] {
            let a = random(m, r, &mut seed) * random(r, n, &mut seed);
            check(&a, r, &mut seed);
        }
        // Free pins repeat a column (what nalgebra's SVD got wrong).
        let mut a = random(6, 5, &mut seed);
        let c = a.column(1).into_owned();
        a.set_column(3, &c);
        a.set_column(4, &c);
        check(&a, 3, &mut seed);
    }

    #[test]
    fn nothing_to_see() {
        let cod = Cod::new(&DMatrix::zeros(3, 4), |_| 1e-3);
        assert_eq!(cod.rank, 0);
        assert_eq!(cod.null(), DMatrix::identity(4, 4));
        assert_eq!(cod.solve(&DVector::from_element(3, 1.0)), DVector::zeros(4));
        for (m, n) in [(0, 4), (3, 0), (0, 0)] {
            let cod = Cod::new(&DMatrix::zeros(m, n), |_| 1e-3);
            assert_eq!((cod.rank, cod.null().shape(), cod.solve(&DVector::zeros(m)).len()), (0, (n, n), n));
        }
    }

    #[test]
    fn a_direction_under_the_tolerance_is_left_out() {
        // Two rows a hair out of parallel: one direction seen, the other not, and no huge answer.
        let a = DMatrix::from_row_slice(2, 3, &[1.0, 1.0, 0.0, 1.0, 1.0, 1e-5]);
        let cod = Cod::new(&a, |_| 1e-3);
        assert_eq!(cod.rank, 1);
        let x = cod.solve(&DVector::from_vec(vec![1.0, 1.0 + 1e-4]));
        assert!(x.amax() < 1.0, "{x}");
    }
}
