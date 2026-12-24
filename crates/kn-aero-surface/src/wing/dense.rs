//! A small dense linear solve by LU factorisation with partial pivoting (Golub & Van Loan, *Matrix Computations*,
//! 4th ed., 2013, algorithm 3.4.1), for the lifting line's Newton steps. Row-major, `n × n`; the pivots are chosen by
//! the first largest magnitude, so the result is the same on every machine.

/// Solves `a x = b` in place (`b` becomes `x`); `a` is overwritten. False if the matrix is singular.
pub(super) fn solve(a: &mut [f64], b: &mut [f64], n: usize) -> bool {
    if a.len() != n * n || b.len() != n {
        return false;
    }
    for k in 0..n {
        let mut pivot = k;
        let mut best = 0.0;
        for i in k..n {
            let v = get(a, i * n + k).abs();
            if v > best {
                best = v;
                pivot = i;
            }
        }
        if best == 0.0 {
            return false;
        }
        if pivot != k {
            for j in 0..n {
                a.swap(k * n + j, pivot * n + j);
            }
            b.swap(k, pivot);
        }
        let diagonal = get(a, k * n + k);
        for i in k + 1..n {
            let factor = get(a, i * n + k) / diagonal;
            for j in k..n {
                let v = get(a, k * n + j);
                sub(a, i * n + j, factor * v);
            }
            let v = get(b, k);
            sub(b, i, factor * v);
        }
    }
    for k in (0..n).rev() {
        let mut sum = get(b, k);
        for j in k + 1..n {
            sum -= get(a, k * n + j) * get(b, j);
        }
        if let Some(x) = b.get_mut(k) {
            *x = sum / get(a, k * n + k);
        }
    }
    true
}

/// A matrix's factors, for more right-hand sides than one: `P A = L U`, the rows' order beside them.
#[derive(Clone, Debug, Default)]
pub struct Factors {
    n: usize,
    cells: Vec<f64>,
    order: Vec<usize>,
}

impl Factors {
    /// The factors of the `n × n` matrix `cells`, row-major; `None` if it is singular.
    #[must_use]
    pub fn of(mut cells: Vec<f64>, n: usize) -> Option<Self> {
        if cells.len() != n * n {
            return None;
        }
        let mut order: Vec<usize> = (0..n).collect();
        for k in 0..n {
            let size = |i: usize| get(&cells, i * n + k).abs();
            let pivot = (k..n).fold(k, |best, i| if size(i) > size(best) { i } else { best });
            if size(pivot) <= 0.0 || !size(pivot).is_finite() {
                return None;
            }
            if pivot != k {
                (0..n).for_each(|j| cells.swap(k * n + j, pivot * n + j));
                order.swap(k, pivot);
            }
            let (above, below) = cells.split_at_mut((k + 1) * n);
            let top = above.get(k * n + k..)?;
            let (diagonal, top) = top.split_first()?;
            for row in below.chunks_exact_mut(n) {
                let (factor, rest) = row.get_mut(k..)?.split_first_mut()?;
                *factor /= diagonal;
                rest.iter_mut().zip(top).for_each(|(x, t)| *x -= *factor * t);
            }
        }
        Some(Self { n, cells, order })
    }

    /// `x` in `A x = b`; nothing if `b` is of another size.
    #[must_use]
    pub fn solve(&self, b: &[f64]) -> Vec<f64> {
        let mut x: Vec<f64> = self.order.iter().map(|&i| get(b, i)).collect();
        let row = |i: usize| self.cells.get(i * self.n..(i + 1) * self.n).unwrap_or(&[]);
        for i in 0..self.n {
            let (done, rest) = x.split_at_mut(i);
            let sum: f64 = row(i).iter().zip(done.iter()).map(|(a, x)| a * x).sum();
            rest.iter_mut().take(1).for_each(|x| *x -= sum);
        }
        for i in (0..self.n).rev() {
            let (rest, done) = x.split_at_mut(i + 1);
            let sum: f64 = row(i).iter().skip(i + 1).zip(done.iter()).map(|(a, x)| a * x).sum();
            rest.iter_mut().last().into_iter().for_each(|x| *x = (*x - sum) / get(&self.cells, i * self.n + i));
        }
        x
    }
}

/// `v[i]`, or zero past the end.
fn get(v: &[f64], i: usize) -> f64 {
    v.get(i).copied().unwrap_or(0.0)
}

/// `v[i] -= x`.
fn sub(v: &mut [f64], i: usize, x: f64) {
    if let Some(y) = v.get_mut(i) {
        *y -= x;
    }
}
