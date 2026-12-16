//! Dense kernels on blocks of at most six by six, stored row-major with a stride of six.
#![expect(
    clippy::indexing_slicing,
    reason = "spike kernels: every index is below the block's size, at most 6, fixed by the pattern built once"
)]

use wide::f64x4;

/// A block: row-major, stride 6.
pub(crate) type Block = [f64; 36];

/// Stride of a block's rows.
pub(crate) const S: usize = 6;

/// The lower Cholesky factor of `sign · a` (`a` is `d × d`, symmetric), in place: `l` holds `a` on entry and its lower
/// triangle holds `L` on return (the upper triangle is left as it was: nothing reads it), with any pivot under `floor`
/// raised to it; whether a pivot was raised. Column `j` reads `a`'s column `j` on and below the diagonal before
/// writing `L`'s there, and the earlier columns' `L` (Golub and Van Loan, *Matrix Computations*, 4th ed., 2013,
/// §4.2.5); the pivots' reciprocals go where nothing of `a` is read ([`inv_at`]).
pub(crate) fn cholesky_in_place(l: &mut Block, d: usize, sign: f64, floor: f64) -> bool {
    let mut raised = false;
    for j in 0..d {
        let mut s = sign * l[j * S + j];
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
            let mut t = sign * l[i * S + j];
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

/// `x ← L⁻¹ x` in place (`x` length `d`, `L` lower with its pivots' reciprocals kept as [`inv_at`] says): sized
/// for a body's 6 and the common row groups' 3 and 1, with the same arithmetic in the same order.
pub(crate) fn forward(l: &Block, d: usize, x: &mut [f64]) {
    match d {
        6 => forward_n::<6>(l, x),
        3 => forward_n::<3>(l, x),
        1 => forward_n::<1>(l, x),
        _ => {
            for i in 0..d {
                let mut s = x[i];
                for k in 0..i {
                    s -= l[i * S + k] * x[k];
                }
                x[i] = s * l[inv_at(d, i)];
            }
        }
    }
}

#[inline(always)]
fn forward_n<const D: usize>(l: &Block, x: &mut [f64]) {
    for i in 0..D {
        let mut s = x[i];
        for k in 0..i {
            s -= l[i * S + k] * x[k];
        }
        x[i] = s * l[inv_at(D, i)];
    }
}

/// `x ← L⁻ᵀ x` in place, sized as [`forward`].
pub(crate) fn backward(l: &Block, d: usize, x: &mut [f64]) {
    match d {
        6 => backward_n::<6>(l, x),
        3 => backward_n::<3>(l, x),
        1 => backward_n::<1>(l, x),
        _ => {
            for i in (0..d).rev() {
                let mut s = x[i];
                for k in i + 1..d {
                    s -= l[k * S + i] * x[k];
                }
                x[i] = s * l[inv_at(d, i)];
            }
        }
    }
}

#[inline(always)]
fn backward_n<const D: usize>(l: &Block, x: &mut [f64]) {
    for i in (0..D).rev() {
        let mut s = x[i];
        for k in i + 1..D {
            s -= l[k * S + i] * x[k];
        }
        x[i] = s * l[inv_at(D, i)];
    }
}

/// `w ← w L⁻ᵀ` in place: each of `w`'s `rows` rows (length `d`) through one forward solve with the diagonal's
/// Cholesky factor `L` (the column blocks of a block Cholesky factorisation, `L_jk = W_jk L_kk⁻ᵀ`: George and Liu,
/// *Computer Solution of Large Sparse Positive Definite Systems*, 1981, §5.2; Golub and Van Loan, §4.2.9).
pub(crate) fn right_solve_in_place(w: &mut Block, rows: usize, l: &Block, d: usize) {
    for r in 0..rows {
        let row = &mut w[r * S..r * S + S];
        match d {
            6 => forward_n::<6>(l, row),
            3 => forward_n::<3>(l, row),
            1 => forward_n::<1>(l, row),
            _ => forward(l, d, row),
        }
    }
}

/// `t −= sign · a bᵀ` with sizes fixed at compile time. Each entry is the dot product of a row of `a` and a row of `b`,
/// summed over `k` in order from zero, one rounded product and one rounded sum at a time; for three or more columns
/// the entries of a row of `t` are summed side by side, `b`'s rows read as columns into two `f64x4` registers
/// ([`columns`]), every lane's sum the scalar loop's to the bit (no fused multiply-add: IEEE 754-2019, §5.4.1, each
/// operation rounded once). The same register-blocked shape as a GEMM micro-kernel (Goto and van de Geijn,
/// "Anatomy of high-performance matrix multiplication", ACM TOMS 34(3), 2008, §4), without its reassociation.
#[inline(always)]
fn sub_abt_n<const RA: usize, const RB: usize, const D: usize>(t: &mut Block, a: &Block, b: &Block, sign: f64) {
    if RB < 3 {
        for i in 0..RA {
            for j in 0..RB {
                let mut s = 0.0;
                for k in 0..D {
                    s += a[i * S + k] * b[j * S + k];
                }
                t[i * S + j] -= sign * s;
            }
        }
        return;
    }
    let bt = columns::<RB, D>(b);
    for i in 0..RA {
        let row = dots::<RB, D>(a, i, &bt);
        for j in 0..RB {
            t[i * S + j] -= sign * row[j];
        }
    }
}

/// `b`'s first `rb` rows as columns: `out[k]` holds entry `k` of rows 0–3 and of rows 4–7, zero past `rb`.
#[inline(always)]
fn columns<const RB: usize, const D: usize>(b: &Block) -> [[f64x4; 2]; D] {
    let mut out = [[f64x4::ZERO; 2]; D];
    for (k, col) in out.iter_mut().enumerate() {
        let mut lanes = [0.0; 8];
        for (j, lane) in lanes.iter_mut().enumerate().take(RB) {
            *lane = b[j * S + k];
        }
        *col = [
            f64x4::from([lanes[0], lanes[1], lanes[2], lanes[3]]),
            f64x4::from([lanes[4], lanes[5], lanes[6], lanes[7]]),
        ];
    }
    out
}

/// Row `i` of `a` dotted with each column of `bt` ([`columns`]), summed over `k` in order from zero.
#[inline(always)]
fn dots<const RB: usize, const D: usize>(a: &Block, i: usize, bt: &[[f64x4; 2]; D]) -> [f64; 8] {
    let (mut lo, mut hi) = (f64x4::ZERO, f64x4::ZERO);
    for (k, col) in bt.iter().enumerate() {
        let x = f64x4::splat(a[i * S + k]);
        lo += x * col[0];
        if RB > 4 {
            hi += x * col[1];
        }
    }
    let (lo, hi) = (lo.to_array(), hi.to_array());
    [lo[0], lo[1], lo[2], lo[3], hi[0], hi[1], hi[2], hi[3]]
}

macro_rules! dispatch_abt {
    ($t:expr, $a:expr, $b:expr, $ra:expr, $rb:expr, $d:expr, $sign:expr; $($x:literal $y:literal $z:literal),*) => {
        match ($ra, $rb, $d) {
            $(($x, $y, $z) => sub_abt_n::<$x, $y, $z>($t, $a, $b, $sign),)*
            _ => sub_abt_gen($t, $a, $ra, $b, $rb, $d, $sign),
        }
    };
}

/// `t −= sign · a bᵀ`: `a` is `ra × d`, `b` is `rb × d`, `t` is `ra × rb`, `sign` ±1.
pub(crate) fn sub_abt(t: &mut Block, a: &Block, ra: usize, b: &Block, rb: usize, d: usize, sign: f64) {
    dispatch_abt!(t, a, b, ra, rb, d, sign;
        6 6 6, 6 6 3, 6 3 6, 3 6 6, 3 3 6, 6 3 3, 3 6 3, 3 3 3, 6 6 1, 6 1 6, 1 6 6, 1 1 6, 6 1 1, 1 6 1, 1 1 1,
        3 1 6, 1 3 6, 3 1 3, 1 3 3, 3 3 1, 3 1 1, 1 3 1, 1 1 3, 6 3 1, 3 6 1, 6 1 3, 1 6 3)
}

/// `t −= sign · a bᵀ` on and below the diagonal alone, `t` square, with sizes fixed at compile time; each entry summed as
/// `sub_abt_n` sums it.
#[inline(always)]
fn sub_abt_lower_n<const R: usize, const D: usize>(t: &mut Block, a: &Block, b: &Block, sign: f64) {
    if R < 3 {
        for i in 0..R {
            for j in 0..=i {
                let mut s = 0.0;
                for k in 0..D {
                    s += a[i * S + k] * b[j * S + k];
                }
                t[i * S + j] -= sign * s;
            }
        }
        return;
    }
    let bt = columns::<R, D>(b);
    for i in 0..R {
        let row = dots::<R, D>(a, i, &bt);
        for j in 0..=i {
            t[i * S + j] -= sign * row[j];
        }
    }
}

/// `t −= sign · a bᵀ` (`a` and `b` both `r × d`) on and below the diagonal alone, for an update into a diagonal block,
/// whose upper triangle nothing reads (`cholesky` takes the lower); every entry it writes is `sub_abt`'s bit for bit.
pub(crate) fn sub_abt_lower(t: &mut Block, a: &Block, b: &Block, r: usize, d: usize, sign: f64) {
    match (r, d) {
        (6, 6) => sub_abt_lower_n::<6, 6>(t, a, b, sign),
        (6, 3) => sub_abt_lower_n::<6, 3>(t, a, b, sign),
        (6, 1) => sub_abt_lower_n::<6, 1>(t, a, b, sign),
        (3, 6) => sub_abt_lower_n::<3, 6>(t, a, b, sign),
        (3, 3) => sub_abt_lower_n::<3, 3>(t, a, b, sign),
        (3, 1) => sub_abt_lower_n::<3, 1>(t, a, b, sign),
        (1, 6) => sub_abt_lower_n::<1, 6>(t, a, b, sign),
        (1, 3) => sub_abt_lower_n::<1, 3>(t, a, b, sign),
        (1, 1) => sub_abt_lower_n::<1, 1>(t, a, b, sign),
        _ => {
            for i in 0..r {
                for j in 0..=i {
                    let mut s = 0.0;
                    for k in 0..d {
                        s += a[i * S + k] * b[j * S + k];
                    }
                    t[i * S + j] -= sign * s;
                }
            }
        }
    }
}

/// `out = a bᵀ` with sizes fixed at compile time, each entry summed as `sub_abt_n` sums it (side by side likewise).
fn abt_n<const RA: usize, const RB: usize, const D: usize>(out: &mut Block, a: &Block, b: &Block, sign: f64) {
    if RB < 3 {
        for i in 0..RA {
            for j in 0..RB {
                let mut s = 0.0;
                for k in 0..D {
                    s += a[i * S + k] * b[j * S + k];
                }
                out[i * S + j] = sign * s;
            }
        }
        return;
    }
    let bt = columns::<RB, D>(b);
    for i in 0..RA {
        let row = dots::<RB, D>(a, i, &bt);
        for j in 0..RB {
            out[i * S + j] = sign * row[j];
        }
    }
}

fn abt_gen(out: &mut Block, a: &Block, ra: usize, b: &Block, rb: usize, d: usize, sign: f64) {
    for i in 0..ra {
        for j in 0..rb {
            let mut s = 0.0;
            for k in 0..d {
                s += a[i * S + k] * b[j * S + k];
            }
            out[i * S + j] = sign * s;
        }
    }
}

macro_rules! dispatch_into {
    ($t:expr, $a:expr, $b:expr, $ra:expr, $rb:expr, $d:expr, $sign:expr; $($x:literal $y:literal $z:literal),*) => {
        match ($ra, $rb, $d) {
            $(($x, $y, $z) => abt_n::<$x, $y, $z>($t, $a, $b, $sign),)*
            _ => abt_gen($t, $a, $ra, $b, $rb, $d, $sign),
        }
    };
}

/// `out = sign · a bᵀ`, each entry summed exactly as `sub_abt` sums it, so that `sub` of it after is `sub_abt` bit
/// for bit (`sign` is ±1, so the product with it is exact).
pub(crate) fn abt(out: &mut Block, a: &Block, ra: usize, b: &Block, rb: usize, d: usize, sign: f64) {
    dispatch_into!(out, a, b, ra, rb, d, sign;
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

fn sub_abt_gen(t: &mut Block, a: &Block, ra: usize, b: &Block, rb: usize, d: usize, sign: f64) {
    for i in 0..ra {
        for j in 0..rb {
            let mut s = 0.0;
            for k in 0..d {
                s += a[i * S + k] * b[j * S + k];
            }
            t[i * S + j] -= sign * s;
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

/// `y −= aᵀ x` with sizes fixed at compile time: each `y[k]` less its column's sum over `i` in order from zero; for three
/// or more columns the sums run side by side, a row of `a` at a time in two `f64x4` registers, every lane the
/// scalar sum to the bit (as [`sub_abt_n`]).
#[inline(always)]
fn sub_atx_n<const R: usize, const C: usize>(y: &mut [f64], a: &Block, x: &[f64]) {
    if C < 3 {
        for k in 0..C {
            let mut s = 0.0;
            for i in 0..R {
                s += a[i * S + k] * x[i];
            }
            y[k] -= s;
        }
        return;
    }
    let (mut lo, mut hi) = (f64x4::ZERO, f64x4::ZERO);
    for (i, &xv) in x.iter().enumerate().take(R) {
        let (r, xi) = (i * S, f64x4::splat(xv));
        lo += f64x4::from([a[r], a[r + 1], a[r + 2], a[r + 3]]) * xi;
        if C > 4 {
            hi += f64x4::from([a[r + 4], a[r + 5], 0.0, 0.0]) * xi;
        }
    }
    let (lo, hi) = (lo.to_array(), hi.to_array());
    let sums = [lo[0], lo[1], lo[2], lo[3], hi[0], hi[1]];
    for k in 0..C {
        y[k] -= sums[k];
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

#[cfg(test)]
mod tests {
    use super::{Block, S, abt, sub_abt, sub_abt_lower, sub_atx};

    /// The scalar sum every kernel must match bit for bit: `Σ_k a[i][k] b[j][k]` from zero, `k` in order.
    fn dot(a: &Block, i: usize, b: &Block, j: usize, d: usize) -> f64 {
        let mut s = 0.0;
        for k in 0..d {
            s += a[i * S + k] * b[j * S + k];
        }
        s
    }

    /// The kernels that sum side by side (§83) give the scalar loops' results to the bit, for every block size the
    /// pattern uses, on 200 random blocks: the factor, and so every scene's result, is unchanged.
    #[test]
    fn side_by_side_kernels_match_the_scalar_sums_bit_for_bit() {
        let mut seed = 1_u64;
        let mut rnd = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (f64::from(u32::try_from(seed >> 32).unwrap()) / 4_294_967_296.0 - 0.5) * 3.0
        };
        let bits = |b: &Block| b.map(f64::to_bits);
        for _ in 0..200 {
            let (a, b, t0): (Block, Block, Block) =
                (core::array::from_fn(|_| rnd()), core::array::from_fn(|_| rnd()), core::array::from_fn(|_| rnd()));
            let x: [f64; 6] = core::array::from_fn(|_| rnd());
            for ra in [1, 3, 6] {
                for rb in [1, 3, 6] {
                    for d in [1, 3, 6] {
                        let (mut want, mut got) = (t0, t0);
                        let (mut into, mut got_into) = (t0, t0);
                        for i in 0..ra {
                            for j in 0..rb {
                                want[i * S + j] -= -dot(&a, i, &b, j, d);
                                into[i * S + j] = -dot(&a, i, &b, j, d);
                            }
                        }
                        sub_abt(&mut got, &a, ra, &b, rb, d, -1.0);
                        abt(&mut got_into, &a, ra, &b, rb, d, -1.0);
                        assert_eq!(bits(&want), bits(&got), "sub_abt {ra} {rb} {d}");
                        assert_eq!(bits(&into), bits(&got_into), "abt {ra} {rb} {d}");
                    }
                }
                for d in [1, 3, 6] {
                    let (mut want, mut got) = (t0, t0);
                    for i in 0..ra {
                        for j in 0..=i {
                            want[i * S + j] -= dot(&a, i, &b, j, d);
                        }
                    }
                    sub_abt_lower(&mut got, &a, &b, ra, d, 1.0);
                    assert_eq!(bits(&want), bits(&got), "sub_abt_lower {ra} {d}");
                    let (mut want, mut got) = (t0, t0);
                    for k in 0..d {
                        let mut s = 0.0;
                        for i in 0..ra {
                            s += a[i * S + k] * x[i];
                        }
                        want[k] -= s;
                    }
                    sub_atx(&mut got[..6], &a, ra, d, &x);
                    assert_eq!(bits(&want), bits(&got), "sub_atx {ra} {d}");
                }
            }
        }
    }
}
