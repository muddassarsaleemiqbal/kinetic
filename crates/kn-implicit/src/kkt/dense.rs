//! Dense kernels on blocks of at most six by six, stored row-major with a stride of six.
#![expect(
    clippy::indexing_slicing,
    reason = "spike kernels: every index is below the block's size, at most 6, fixed by the pattern built once"
)]

/// A block: row-major, stride 6.
pub(crate) type Block = [f64; 36];

/// Stride of a block's rows.
pub(crate) const S: usize = 6;

/// The lower Cholesky factor of `sign · a` (`a` is `d × d`, symmetric), with any pivot under `floor` raised to it;
/// returns the factor and whether a pivot was raised.
pub(crate) fn cholesky(a: &Block, d: usize, sign: f64, floor: f64) -> (Block, bool) {
    let mut l = [0.0; 36];
    let mut raised = false;
    for j in 0..d {
        let mut s = sign * a[j * S + j];
        for k in 0..j {
            s -= l[j * S + k] * l[j * S + k];
        }
        if s.is_nan() || s <= floor {
            s = floor;
            raised = true;
        }
        let r = s.sqrt();
        l[j * S + j] = r;
        for i in j + 1..d {
            let mut t = sign * a[i * S + j];
            for k in 0..j {
                t -= l[i * S + k] * l[j * S + k];
            }
            l[i * S + j] = t / r;
        }
    }
    (l, raised)
}

/// Solves `sign · L Lᵀ x = b` in place (`x` holds `b`, length `d`).
pub(crate) fn solve(l: &Block, d: usize, sign: f64, x: &mut [f64]) {
    for i in 0..d {
        let mut s = x[i];
        for k in 0..i {
            s -= l[i * S + k] * x[k];
        }
        x[i] = s / l[i * S + i];
    }
    for i in (0..d).rev() {
        let mut s = x[i];
        for k in i + 1..d {
            s -= l[k * S + i] * x[k];
        }
        x[i] = s / l[i * S + i];
    }
    if sign < 0.0 {
        for v in &mut x[..d] {
            *v = -*v;
        }
    }
}

/// Each of `w`'s `rows` rows (length `d`) times the inverse of `sign · L Lᵀ`, into `out` (`D` is symmetric).
pub(crate) fn right_inverse(w: &Block, rows: usize, l: &Block, d: usize, sign: f64, out: &mut Block) {
    for r in 0..rows {
        let row = &mut out[r * S..r * S + S];
        row[..d].copy_from_slice(&w[r * S..r * S + d]);
        solve(l, d, sign, row);
    }
}

/// `t −= a bᵀ`: `a` is `ra × d`, `b` is `rb × d`, `t` is `ra × rb`.
pub(crate) fn sub_abt(t: &mut Block, a: &Block, ra: usize, b: &Block, rb: usize, d: usize) {
    for i in 0..ra {
        for j in 0..rb {
            let mut s = 0.0;
            for k in 0..d {
                s += a[i * S + k] * b[j * S + k];
            }
            t[i * S + j] -= s;
        }
    }
}

/// `y −= a x` (`a` is `r × c`).
pub(crate) fn sub_ax(y: &mut [f64], a: &Block, r: usize, c: usize, x: &[f64]) {
    for i in 0..r {
        let mut s = 0.0;
        for k in 0..c {
            s += a[i * S + k] * x[k];
        }
        y[i] -= s;
    }
}

/// `y −= aᵀ x` (`a` is `r × c`, `x` length `r`, `y` length `c`).
pub(crate) fn sub_atx(y: &mut [f64], a: &Block, r: usize, c: usize, x: &[f64]) {
    for k in 0..c {
        let mut s = 0.0;
        for i in 0..r {
            s += a[i * S + k] * x[i];
        }
        y[k] -= s;
    }
}
