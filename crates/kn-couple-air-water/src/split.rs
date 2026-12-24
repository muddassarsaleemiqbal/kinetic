//! The aerodynamic velocity Jacobian's split (§6.1): only its symmetric positive semidefinite part may go to the
//! physics implicitly (`kn_physics::BodyDamping`); the rest stays explicit, so galloping (Den Hartog's
//! `dC_L/dα + C_D < 0`), stall flutter and a stalled wing's autorotation, which live in the skew and negative parts,
//! survive.
//!
//! `C = −∂F/∂(v, ω)` is first put in one unit, `(v, L ω)` with the body's length `L`, since the nearest positive
//! semidefinite matrix depends on the units of its rows. Its symmetric part `(C + Cᵀ)/2` is diagonalised by cyclic
//! Jacobi rotations (Golub & Van Loan, *Matrix Computations*, 4th ed., 2013, §8.5), its negative eigenvalues set to
//! zero (Higham, "Computing a nearest symmetric positive semidefinite matrix", *Linear Algebra Appl.* 103, 1988:
//! the nearest in the Frobenius norm), and the result scaled back. Deterministic: fixed sweep order, fixed count limit.

use kn_math::{DMat3, DVec3, det};

/// The most Jacobi sweeps; six-by-six converges in well under ten.
const SWEEPS: u32 = 30;

/// A 6 × 6 matrix on `(v, ω)`, row-major, force rows then moment rows.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Split {
    cells: [f64; 36],
}

impl Default for Split {
    fn default() -> Self {
        Self { cells: [0.0; 36] }
    }
}

impl Split {
    /// The matrix with `cells` (row-major).
    #[must_use]
    pub fn new(cells: [f64; 36]) -> Self {
        Self { cells }
    }

    /// The matrix with `rows`.
    #[must_use]
    pub fn from_rows(rows: [[f64; 6]; 6]) -> Self {
        let mut out = Self::default();
        out.cells.iter_mut().zip(rows.as_flattened()).for_each(|(c, x)| *c = *x);
        out
    }

    /// Its rows.
    #[must_use]
    pub fn rows(&self) -> [[f64; 6]; 6] {
        core::array::from_fn(|i| core::array::from_fn(|j| self.at(i, j)))
    }

    /// Entry `(i, j)`.
    #[must_use]
    pub fn at(&self, i: usize, j: usize) -> f64 {
        self.cells.get(i * 6 + j).copied().unwrap_or(0.0)
    }

    /// Sets entry `(i, j)`.
    pub fn set(&mut self, i: usize, j: usize, value: f64) {
        if let Some(c) = self.cells.get_mut(i * 6 + j) {
            *c = value;
        }
    }

    /// Adds `k` times the outer product of a wrench (force, moment) and a motion (velocity, spin): a force along the one for a rate along the other.
    pub fn add(&mut self, k: f64, wrench: (DVec3, DVec3), motion: (DVec3, DVec3)) {
        let six = |(a, b): (DVec3, DVec3)| [a.x, a.y, a.z, b.x, b.y, b.z];
        for (i, f) in six(wrench).into_iter().enumerate() {
            for (j, r) in six(motion).into_iter().enumerate() {
                self.set(i, j, self.at(i, j) + k * f * r);
            }
        }
    }

    /// `self · x` for `x = (v, ω)`: the force and the moment.
    #[must_use]
    pub fn apply(&self, v: DVec3, w: DVec3) -> (DVec3, DVec3) {
        let x = [v.x, v.y, v.z, w.x, w.y, w.z];
        let row = |i: usize| (0..6).map(|j| self.at(i, j) * x.get(j).copied().unwrap_or(0.0)).sum::<f64>();
        (DVec3::new(row(0), row(1), row(2)), DVec3::new(row(3), row(4), row(5)))
    }

    /// The 3 × 3 block whose rows start at `r` and columns at `c`, as a `DMat3`.
    #[must_use]
    pub fn block(&self, r: usize, c: usize) -> DMat3 {
        DMat3::from_cols(
            DVec3::new(self.at(r, c), self.at(r + 1, c), self.at(r + 2, c)),
            DVec3::new(self.at(r, c + 1), self.at(r + 1, c + 1), self.at(r + 2, c + 1)),
            DVec3::new(self.at(r, c + 2), self.at(r + 1, c + 2), self.at(r + 2, c + 2)),
        )
    }

    /// The nearest symmetric positive semidefinite matrix to this one's symmetric part, in the units `(v, length ω)`.
    #[must_use]
    pub fn positive_part(&self, length: f64) -> Self {
        let l = det::max(length, 1e-6);
        let scale = |i: usize| if i < 3 { 1.0 } else { l };
        let mut a = Self::default();
        for i in 0..6 {
            for j in 0..6 {
                let s = 0.5 * (self.at(i, j) + self.at(j, i));
                a.set(i, j, s / (scale(i) * scale(j)));
            }
        }
        let (values, vectors) = a.eigen();
        let mut out = Self::default();
        for i in 0..6 {
            for j in i..6 {
                let mut sum = 0.0;
                for k in 0..6 {
                    sum += vectors.at(i, k) * det::max(values.get(k).copied().unwrap_or(0.0), 0.0) * vectors.at(j, k);
                }
                let v = sum * scale(i) * scale(j);
                out.set(i, j, v);
                out.set(j, i, v);
            }
        }
        out
    }

    /// The eigenvalues and eigenvectors (columns) of this symmetric matrix, by cyclic Jacobi rotations.
    fn eigen(&self) -> ([f64; 6], Self) {
        let mut a = *self;
        let mut v = Self::default();
        for i in 0..6 {
            v.set(i, i, 1.0);
        }
        let norm = a.cells.iter().map(|x| x * x).sum::<f64>();
        for _ in 0..SWEEPS {
            let off: f64 = (0..6)
                .flat_map(|i| (0..6).filter(move |&j| j != i).map(move |j| (i, j)))
                .map(|(i, j)| {
                    let x = a.at(i, j);
                    x * x
                })
                .sum();
            if off <= 1e-30 * norm {
                break;
            }
            for p in 0..5 {
                for q in (p + 1)..6 {
                    a.rotate(&mut v, p, q);
                }
            }
        }
        let mut values = [0.0; 6];
        for (k, slot) in values.iter_mut().enumerate() {
            *slot = a.at(k, k);
        }
        (values, v)
    }

    /// One Jacobi rotation zeroing `(p, q)` (Golub & Van Loan, algorithm 8.5.1), accumulated into `v`.
    fn rotate(&mut self, v: &mut Self, p: usize, q: usize) {
        let apq = self.at(p, q);
        if apq == 0.0 {
            return;
        }
        let tau = (self.at(q, q) - self.at(p, p)) / (2.0 * apq);
        let t = if tau >= 0.0 {
            1.0 / (tau + det::sqrt(1.0 + tau * tau))
        } else {
            -1.0 / (-tau + det::sqrt(1.0 + tau * tau))
        };
        let c = 1.0 / det::sqrt(1.0 + t * t);
        let s = t * c;
        for k in 0..6 {
            let (akp, akq) = (self.at(k, p), self.at(k, q));
            self.set(k, p, c * akp - s * akq);
            self.set(k, q, s * akp + c * akq);
        }
        for k in 0..6 {
            let (apk, aqk) = (self.at(p, k), self.at(q, k));
            self.set(p, k, c * apk - s * aqk);
            self.set(q, k, s * apk + c * aqk);
        }
        for k in 0..6 {
            let (vkp, vkq) = (v.at(k, p), v.at(k, q));
            v.set(k, p, c * vkp - s * vkq);
            v.set(k, q, s * vkp + c * vkq);
        }
    }
}

#[cfg(test)]
mod tests;
