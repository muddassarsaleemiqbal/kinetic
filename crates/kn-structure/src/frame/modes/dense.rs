//! The small symmetric eigenproblem `K z = λ M z` of a subspace iteration's projection: `M = L Lᵀ` by Cholesky, then
//! `L⁻¹ K L⁻ᵀ` diagonalised by the cyclic Jacobi method (Golub & Van Loan, *Matrix Computations*, 4th ed., 2013, §4.2.5
//! and §8.5.2; the reduction to standard form is their §8.7.2).

/// A square matrix of `n` rows, row-major.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Square {
    n: usize,
    v: Vec<f64>,
}

/// Jacobi sweeps at most: a few suffice for the eight rows the subspace has.
const SWEEPS: usize = 50;

impl Square {
    /// The `n × n` zero matrix.
    pub(super) fn zero(n: usize) -> Self {
        Self { n, v: vec![0.0; n * n] }
    }

    /// Entry `(r, c)`, or zero outside it.
    pub(super) fn at(&self, r: usize, c: usize) -> f64 {
        if r < self.n && c < self.n { self.v.get(r * self.n + c).copied().unwrap_or(0.0) } else { 0.0 }
    }

    /// Sets entry `(r, c)`; nothing outside it.
    pub(super) fn set(&mut self, r: usize, c: usize, x: f64) {
        if r < self.n
            && c < self.n
            && let Some(e) = self.v.get_mut(r * self.n + c)
        {
            *e = x;
        }
    }

    /// Its lower Cholesky factor, `None` unless it is positive definite.
    fn cholesky(&self) -> Option<Self> {
        let mut l = Self::zero(self.n);
        for j in 0..self.n {
            let d = self.at(j, j) - (0..j).map(|k| l.at(j, k) * l.at(j, k)).sum::<f64>();
            if d <= 0.0 || !d.is_finite() {
                return None;
            }
            let ljj = d.sqrt();
            l.set(j, j, ljj);
            for i in j + 1..self.n {
                let s = self.at(i, j) - (0..j).map(|k| l.at(i, k) * l.at(j, k)).sum::<f64>();
                l.set(i, j, s / ljj);
            }
        }
        Some(l)
    }

    /// `L⁻¹ A L⁻ᵀ` for this lower triangular `L`.
    fn reduce(&self, a: &Self) -> Self {
        // `W = L⁻¹ A` column by column, then `L⁻¹ Wᵀ`, which is `(L⁻¹ A L⁻ᵀ)ᵀ`, the same matrix as `A` is symmetric.
        let w = self.forward_columns(a);
        let mut wt = Self::zero(self.n);
        for r in 0..self.n {
            for c in 0..self.n {
                wt.set(r, c, w.at(c, r));
            }
        }
        self.forward_columns(&wt)
    }

    /// `L⁻¹ B` for this lower triangular `L`, by forward substitution on each column of `B`.
    fn forward_columns(&self, b: &Self) -> Self {
        let mut x = Self::zero(self.n);
        for c in 0..self.n {
            for r in 0..self.n {
                let s = b.at(r, c) - (0..r).map(|k| self.at(r, k) * x.at(k, c)).sum::<f64>();
                x.set(r, c, s / self.at(r, r));
            }
        }
        x
    }

    /// `L⁻ᵀ B` for this lower triangular `L`, by back substitution on each column of `B`.
    fn back_columns(&self, b: &Self) -> Self {
        let mut x = Self::zero(self.n);
        for c in 0..self.n {
            for r in (0..self.n).rev() {
                let s = b.at(r, c) - (r + 1..self.n).map(|k| self.at(k, r) * x.at(k, c)).sum::<f64>();
                x.set(r, c, s / self.at(r, r));
            }
        }
        x
    }

    /// This symmetric matrix's eigenvalues and eigenvectors (the columns of the second), by cyclic Jacobi rotations.
    fn jacobi(mut self) -> (Vec<f64>, Self) {
        let n = self.n;
        let mut v = Self::zero(n);
        (0..n).for_each(|i| v.set(i, i, 1.0));
        for _ in 0..SWEEPS {
            let off: f64 = (0..n)
                .flat_map(|r| (0..n).map(move |c| (r, c)))
                .filter(|(r, c)| r != c)
                .map(|(r, c)| {
                    let x = self.at(r, c);
                    x * x
                })
                .sum();
            let scale: f64 = (0..n).map(|i| self.at(i, i) * self.at(i, i)).sum();
            if off <= 1e-30 * scale {
                break;
            }
            for p in 0..n {
                for q in p + 1..n {
                    self.rotate(&mut v, p, q);
                }
            }
        }
        ((0..n).map(|i| self.at(i, i)).collect(), v)
    }

    /// One Jacobi rotation zeroing `(p, q)` (Golub & Van Loan, Algorithm 8.5.1), applied to the vectors `v` too.
    fn rotate(&mut self, v: &mut Self, p: usize, q: usize) {
        let apq = self.at(p, q);
        if apq == 0.0 {
            return;
        }
        let tau = (self.at(q, q) - self.at(p, p)) / (2.0 * apq);
        let t =
            if tau >= 0.0 { 1.0 / (tau + (1.0 + tau * tau).sqrt()) } else { -1.0 / (-tau + (1.0 + tau * tau).sqrt()) };
        let c = 1.0 / (1.0 + t * t).sqrt();
        let s = t * c;
        for k in 0..self.n {
            let (akp, akq) = (self.at(k, p), self.at(k, q));
            self.set(k, p, c * akp - s * akq);
            self.set(k, q, s * akp + c * akq);
        }
        for k in 0..self.n {
            let (apk, aqk) = (self.at(p, k), self.at(q, k));
            self.set(p, k, c * apk - s * aqk);
            self.set(q, k, s * apk + c * aqk);
        }
        for k in 0..self.n {
            let (vkp, vkq) = (v.at(k, p), v.at(k, q));
            v.set(k, p, c * vkp - s * vkq);
            v.set(k, q, s * vkp + c * vkq);
        }
    }
}

/// `K z = λ M z` for symmetric `K` and positive definite `M`: the eigenvalues ascending, and the eigenvectors as the
/// columns of the second, each `M`-normal (`zᵀ M z = 1`). `None` unless `M` is positive definite.
pub(super) fn general(k: &Square, m: &Square) -> Option<(Vec<f64>, Square)> {
    let l = m.cholesky()?;
    let (values, vectors) = l.reduce(k).jacobi();
    let z = l.back_columns(&vectors);
    let mut order: Vec<usize> = (0..values.len()).collect();
    order.sort_by(|&a, &b| {
        let (x, y) = (values.get(a).copied().unwrap_or(0.0), values.get(b).copied().unwrap_or(0.0));
        x.total_cmp(&y)
    });
    let mut sorted = Square::zero(z.n);
    for (c, &from) in order.iter().enumerate() {
        (0..z.n).for_each(|r| sorted.set(r, c, z.at(r, from)));
    }
    Some((order.iter().map(|&i| values.get(i).copied().unwrap_or(0.0)).collect(), sorted))
}
