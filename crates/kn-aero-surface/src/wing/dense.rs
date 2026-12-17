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
