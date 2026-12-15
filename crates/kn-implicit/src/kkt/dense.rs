//! Dense kernels on blocks of at most six by six, stored row-major with a stride of six.
#![expect(
    clippy::indexing_slicing,
    reason = "spike kernels: every index is below the block's size, at most 6, fixed by the pattern built once"
)]

/// A block: row-major, stride 6.
pub(crate) type Block = [f64; 36];

/// Stride of a block's rows.
pub(crate) const S: usize = 6;

/// The lower Cholesky factor of `sign · a` (`a` is `d × d`, symmetric) into the lower triangle of `l` (its upper
/// triangle is left as it was: nothing reads it), with any pivot under `floor` raised to it; whether a pivot was
/// raised.
pub(crate) fn cholesky(a: &Block, d: usize, sign: f64, floor: f64, l: &mut Block) -> bool {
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
        l[inv_at(d, j)] = 1.0 / r;
        for i in j + 1..d {
            let mut t = sign * a[i * S + j];
            for k in 0..j {
                t -= l[i * S + k] * l[j * S + k];
            }
            l[i * S + j] = t / r;
        }
    }
    raised
}

/// Where a `d × d` factor keeps the reciprocal of its `i`th pivot: in a slot nothing else reads, the unused last
/// row when `d < 6`, otherwise the superdiagonal (and the top right corner for the last), so the solves multiply where
/// they would divide, a division's latency off each step of a triangular solve's chain.
#[inline(always)]
const fn inv_at(d: usize, i: usize) -> usize {
    if d < S {
        (S - 1) * S + i
    } else if i + 1 < S {
        i * S + i + 1
    } else {
        S - 1
    }
}

/// Solves `sign · L Lᵀ x = b` in place (`x` holds `b`, length `d`): sized for a body's 6 and the common row
/// groups' 3 and 1, with the same arithmetic in the same order.
pub(crate) fn solve(l: &Block, d: usize, sign: f64, x: &mut [f64]) {
    match d {
        6 => solve_n::<6>(l, sign, x),
        3 => solve_n::<3>(l, sign, x),
        1 => solve_n::<1>(l, sign, x),
        _ => solve_gen(l, d, sign, x),
    }
}

fn solve_gen(l: &Block, d: usize, sign: f64, x: &mut [f64]) {
    for i in 0..d {
        let mut s = x[i];
        for k in 0..i {
            s -= l[i * S + k] * x[k];
        }
        x[i] = s * l[inv_at(d, i)];
    }
    for i in (0..d).rev() {
        let mut s = x[i];
        for k in i + 1..d {
            s -= l[k * S + i] * x[k];
        }
        x[i] = s * l[inv_at(d, i)];
    }
    if sign < 0.0 {
        for v in &mut x[..d] {
            *v = -*v;
        }
    }
}

#[inline(always)]
fn solve_n<const D: usize>(l: &Block, sign: f64, x: &mut [f64]) {
    for i in 0..D {
        let mut s = x[i];
        for k in 0..i {
            s -= l[i * S + k] * x[k];
        }
        x[i] = s * l[inv_at(D, i)];
    }
    for i in (0..D).rev() {
        let mut s = x[i];
        for k in i + 1..D {
            s -= l[k * S + i] * x[k];
        }
        x[i] = s * l[inv_at(D, i)];
    }
    if sign < 0.0 {
        for v in &mut x[..D] {
            *v = -*v;
        }
    }
}

#[inline(always)]
fn right_inverse_n<const D: usize>(w: &Block, rows: usize, l: &Block, sign: f64, out: &mut Block) {
    for r in 0..rows {
        let row = &mut out[r * S..r * S + S];
        row[..D].copy_from_slice(&w[r * S..r * S + D]);
        solve_n::<D>(l, sign, row);
    }
}

/// Each of `w`'s `rows` rows (length `d`) times the inverse of `sign · L Lᵀ`, into `out` (`D` is symmetric).
pub(crate) fn right_inverse(w: &Block, rows: usize, l: &Block, d: usize, sign: f64, out: &mut Block) {
    match d {
        6 => right_inverse_n::<6>(w, rows, l, sign, out),
        3 => right_inverse_n::<3>(w, rows, l, sign, out),
        1 => right_inverse_n::<1>(w, rows, l, sign, out),
        _ => {
            for r in 0..rows {
                let row = &mut out[r * S..r * S + S];
                row[..d].copy_from_slice(&w[r * S..r * S + d]);
                solve(l, d, sign, row);
            }
        }
    }
}

/// `t −= a bᵀ` with sizes fixed at compile time.
#[inline(always)]
fn sub_abt_n<const RA: usize, const RB: usize, const D: usize>(t: &mut Block, a: &Block, b: &Block) {
    for i in 0..RA {
        for j in 0..RB {
            let mut s = 0.0;
            for k in 0..D {
                s += a[i * S + k] * b[j * S + k];
            }
            t[i * S + j] -= s;
        }
    }
}

macro_rules! dispatch_abt {
    ($t:expr, $a:expr, $b:expr, $ra:expr, $rb:expr, $d:expr; $($x:literal $y:literal $z:literal),*) => {
        match ($ra, $rb, $d) {
            $(($x, $y, $z) => sub_abt_n::<$x, $y, $z>($t, $a, $b),)*
            _ => sub_abt_gen($t, $a, $ra, $b, $rb, $d),
        }
    };
}

/// `t −= a bᵀ`: `a` is `ra × d`, `b` is `rb × d`, `t` is `ra × rb`.
pub(crate) fn sub_abt(t: &mut Block, a: &Block, ra: usize, b: &Block, rb: usize, d: usize) {
    dispatch_abt!(t, a, b, ra, rb, d;
        6 6 6, 6 6 3, 6 3 6, 3 6 6, 3 3 6, 6 3 3, 3 6 3, 3 3 3, 6 6 1, 6 1 6, 1 6 6, 1 1 6, 6 1 1, 1 6 1, 1 1 1,
        3 1 6, 1 3 6, 3 1 3, 1 3 3, 3 3 1, 3 1 1, 1 3 1, 1 1 3, 6 3 1, 3 6 1, 6 1 3, 1 6 3)
}

/// `t −= a bᵀ` on and below the diagonal alone, `t` square, with sizes fixed at compile time; each entry summed as
/// `sub_abt_n` sums it.
#[inline(always)]
fn sub_abt_lower_n<const R: usize, const D: usize>(t: &mut Block, a: &Block, b: &Block) {
    for i in 0..R {
        for j in 0..=i {
            let mut s = 0.0;
            for k in 0..D {
                s += a[i * S + k] * b[j * S + k];
            }
            t[i * S + j] -= s;
        }
    }
}

/// `t −= a bᵀ` (`a` and `b` both `r × d`) on and below the diagonal alone, for an update into a diagonal block,
/// whose upper triangle nothing reads (`cholesky` takes the lower); every entry it writes is `sub_abt`'s bit for bit.
pub(crate) fn sub_abt_lower(t: &mut Block, a: &Block, b: &Block, r: usize, d: usize) {
    match (r, d) {
        (6, 6) => sub_abt_lower_n::<6, 6>(t, a, b),
        (6, 3) => sub_abt_lower_n::<6, 3>(t, a, b),
        (6, 1) => sub_abt_lower_n::<6, 1>(t, a, b),
        (3, 6) => sub_abt_lower_n::<3, 6>(t, a, b),
        (3, 3) => sub_abt_lower_n::<3, 3>(t, a, b),
        (3, 1) => sub_abt_lower_n::<3, 1>(t, a, b),
        (1, 6) => sub_abt_lower_n::<1, 6>(t, a, b),
        (1, 3) => sub_abt_lower_n::<1, 3>(t, a, b),
        (1, 1) => sub_abt_lower_n::<1, 1>(t, a, b),
        _ => {
            for i in 0..r {
                for j in 0..=i {
                    let mut s = 0.0;
                    for k in 0..d {
                        s += a[i * S + k] * b[j * S + k];
                    }
                    t[i * S + j] -= s;
                }
            }
        }
    }
}

/// `out = a bᵀ` with sizes fixed at compile time, each entry summed as `sub_abt_n` sums it.
fn abt_n<const RA: usize, const RB: usize, const D: usize>(out: &mut Block, a: &Block, b: &Block) {
    for i in 0..RA {
        for j in 0..RB {
            let mut s = 0.0;
            for k in 0..D {
                s += a[i * S + k] * b[j * S + k];
            }
            out[i * S + j] = s;
        }
    }
}

fn abt_gen(out: &mut Block, a: &Block, ra: usize, b: &Block, rb: usize, d: usize) {
    for i in 0..ra {
        for j in 0..rb {
            let mut s = 0.0;
            for k in 0..d {
                s += a[i * S + k] * b[j * S + k];
            }
            out[i * S + j] = s;
        }
    }
}

macro_rules! dispatch_into {
    ($t:expr, $a:expr, $b:expr, $ra:expr, $rb:expr, $d:expr; $($x:literal $y:literal $z:literal),*) => {
        match ($ra, $rb, $d) {
            $(($x, $y, $z) => abt_n::<$x, $y, $z>($t, $a, $b),)*
            _ => abt_gen($t, $a, $ra, $b, $rb, $d),
        }
    };
}

/// `out = a bᵀ`, each entry summed exactly as `sub_abt` sums it, so that `sub` of it after is `sub_abt` bit for bit.
pub(crate) fn abt(out: &mut Block, a: &Block, ra: usize, b: &Block, rb: usize, d: usize) {
    dispatch_into!(out, a, b, ra, rb, d;
        6 6 6, 6 6 3, 6 3 6, 3 6 6, 3 3 6, 6 3 3, 3 6 3, 3 3 3, 6 6 1, 6 1 6, 1 6 6, 1 1 6, 6 1 1, 1 6 1, 1 1 1,
        3 1 6, 1 3 6, 3 1 3, 1 3 3, 3 3 1, 3 1 1, 1 3 1, 1 1 3, 6 3 1, 3 6 1, 6 1 3, 1 6 3)
}

/// `t −= p` over the leading `ra × rb`.
pub(crate) fn sub(t: &mut Block, p: &Block, ra: usize, rb: usize) {
    for i in 0..ra {
        for j in 0..rb {
            t[i * S + j] -= p[i * S + j];
        }
    }
}

fn sub_abt_gen(t: &mut Block, a: &Block, ra: usize, b: &Block, rb: usize, d: usize) {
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

/// `y −= a x` with sizes fixed at compile time.
#[inline(always)]
fn sub_ax_n<const R: usize, const C: usize>(y: &mut [f64], a: &Block, x: &[f64]) {
    for i in 0..R {
        let mut s = 0.0;
        for k in 0..C {
            s += a[i * S + k] * x[k];
        }
        y[i] -= s;
    }
}

/// `y −= aᵀ x` with sizes fixed at compile time.
#[inline(always)]
fn sub_atx_n<const R: usize, const C: usize>(y: &mut [f64], a: &Block, x: &[f64]) {
    for k in 0..C {
        let mut s = 0.0;
        for i in 0..R {
            s += a[i * S + k] * x[i];
        }
        y[k] -= s;
    }
}

macro_rules! dispatch_rc {
    ($f:ident, $g:ident, $y:expr, $a:expr, $x:expr, $r:expr, $c:expr; $($p:literal $q:literal),*) => {
        match ($r, $c) {
            $(($p, $q) => $f::<$p, $q>($y, $a, $x),)*
            _ => $g($y, $a, $r, $c, $x),
        }
    };
}

/// `y −= a x` (`a` is `r × c`), sized for the pattern's blocks of 6, 3 and 1 (the same sums in the same order).
pub(crate) fn sub_ax(y: &mut [f64], a: &Block, r: usize, c: usize, x: &[f64]) {
    dispatch_rc!(sub_ax_n, sub_ax_gen, y, a, x, r, c; 6 6, 6 3, 3 6, 3 3, 6 1, 1 6, 3 1, 1 3, 1 1)
}

fn sub_ax_gen(y: &mut [f64], a: &Block, r: usize, c: usize, x: &[f64]) {
    for i in 0..r {
        let mut s = 0.0;
        for k in 0..c {
            s += a[i * S + k] * x[k];
        }
        y[i] -= s;
    }
}

/// `y −= aᵀ x` (`a` is `r × c`, `x` length `r`, `y` length `c`), sized as `sub_ax`.
pub(crate) fn sub_atx(y: &mut [f64], a: &Block, r: usize, c: usize, x: &[f64]) {
    dispatch_rc!(sub_atx_n, sub_atx_gen, y, a, x, r, c; 6 6, 6 3, 3 6, 3 3, 6 1, 1 6, 3 1, 1 3, 1 1)
}

fn sub_atx_gen(y: &mut [f64], a: &Block, r: usize, c: usize, x: &[f64]) {
    for k in 0..c {
        let mut s = 0.0;
        for i in 0..r {
            s += a[i * S + k] * x[i];
        }
        y[k] -= s;
    }
}
