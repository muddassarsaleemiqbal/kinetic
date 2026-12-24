//! Dense kernels on blocks of at most six by six, stored with a stride of six: a diagonal block row by row, a column's
//! block below it column by column, so that every kernel but the back solve's runs along six numbers that lie together
//! (a scaling's six rows, a line of an update's target, a forward solve's product), two to a register. Each number is
//! summed in the order a scalar loop over the block would sum it, one rounded operation at a time (no fused
//! multiply-add: IEEE 754-2019, §5.4.1), so neither the layout nor the registers change a result.
#![expect(
    clippy::indexing_slicing,
    reason = "spike kernels: every index is below the block's size, at most 6, fixed by the pattern built once"
)]

use wide::f64x2;

/// A block, stride 6.
pub(crate) type Block = [f64; 36];

/// The two numbers of `b` from `at`.
#[inline(always)]
fn two(b: &Block, at: usize) -> f64x2 {
    f64x2::from([b[at], b[at + 1]])
}

/// Two numbers of `b` from `at` set.
#[inline(always)]
fn put(b: &mut Block, at: usize, x: f64x2) {
    b[at..at + 2].copy_from_slice(&x.to_array());
}

/// `Σ_k` (line `k` of `a`) `· x(k)`, the line's first `2 N` numbers side by side, over `k` below `D` in order from zero.
#[inline(always)]
fn sum<const N: usize, const D: usize>(a: &Block, x: impl Fn(usize) -> f64) -> [f64x2; N] {
    let mut acc = [f64x2::ZERO; N];
    for k in 0..D {
        let x = f64x2::splat(x(k));
        for (n, acc) in acc.iter_mut().enumerate() {
            *acc += two(a, k * S + 2 * n) * x;
        }
    }
    acc
}

/// Stride of a block's rows.
pub(crate) const S: usize = 6;

/// The lower Cholesky factor of `sign · a` (`a` is `d × d`, symmetric), in place: `l` holds `a` on entry and its lower
/// triangle holds `L` on return (the upper triangle is left as it was: nothing reads it), with any pivot under `floor`
/// raised to it; whether a pivot was raised. Column `j` reads `a`'s column `j` on and below the diagonal before
/// writing `L`'s there, and the earlier columns' `L` (Golub and Van Loan, *Matrix Computations*, 4th ed., 2013,
/// §4.2.5); the pivots' reciprocals go where nothing of `a` is read ([`inv_at`]).
///
/// Where the block of the last three rows and first three columns is zero (a free body's mass and inertia, §1366), the
/// two halves are factorised apart: the sums leave out only products with those zeros.
pub(crate) fn cholesky_in_place(l: &mut Block, d: usize, sign: f64, floor: f64) -> bool {
    match d {
        6 if halves_apart(l) => cholesky_n::<0, HALF, S>(l, sign, floor) | cholesky_n::<HALF, S, S>(l, sign, floor),
        6 => cholesky_n::<0, 6, 6>(l, sign, floor),
        3 => cholesky_n::<0, 3, 3>(l, sign, floor),
        1 => cholesky_n::<0, 1, 1>(l, sign, floor),
        2 => cholesky_n::<0, 2, 2>(l, sign, floor),
        4 => cholesky_n::<0, 4, 4>(l, sign, floor),
        _ => cholesky_n::<0, 5, 5>(l, sign, floor),
    }
}

/// The part of [`cholesky_in_place`] on rows and columns `FROM..TO` of a `D × D` block, nothing before them reaching in.
#[inline(always)]
fn cholesky_n<const FROM: usize, const TO: usize, const D: usize>(l: &mut Block, sign: f64, floor: f64) -> bool {
    let mut raised = false;
    for j in FROM..TO {
        let mut s = sign * l[j * S + j];
        for k in FROM..j {
            s -= l[j * S + k] * l[j * S + k];
        }
        if s.is_nan() || s <= floor {
            s = floor;
            raised = true;
        }
        let r = s.sqrt();
        l[j * S + j] = r;
        l[inv_at(D, j)] = 1.0 / r;
        for i in j + 1..TO {
            let mut t = sign * l[i * S + j];
            for k in FROM..j {
                t -= l[i * S + k] * l[j * S + k];
            }
            l[i * S + j] = t / r;
        }
    }
    raised
}

/// Half a body's unknowns: its velocity's three, before its spin's.
const HALF: usize = 3;

/// Whether the last three rows of a six by six lower triangle are zero in the first three columns.
#[inline(always)]
fn halves_apart(l: &Block) -> bool {
    (HALF..S).flat_map(|i| (0..HALF).map(move |k| i * S + k)).fold(0, |any, at| any | l[at].to_bits()) << 1 == 0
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

/// Calls a kernel sized for a column's width at compile time.
macro_rules! sized {
    ($d:expr, $f:ident($($x:expr),*)) => {
        match $d {
            6 => $f::<6>($($x),*),
            1 => $f::<1>($($x),*),
            2 => $f::<2>($($x),*),
            3 => $f::<3>($($x),*),
            4 => $f::<4>($($x),*),
            _ => $f::<5>($($x),*),
        }
    };
}

/// `w ← w L⁻ᵀ` in place, `w` a column's block `d` wide: each of its rows through one forward solve with the diagonal's
/// Cholesky factor `L` (the column blocks of a block Cholesky factorisation, `L_jk = W_jk L_kk⁻ᵀ`: George and Liu,
/// *Computer Solution of Large Sparse Positive Definite Systems*, 1981, §5.2; Golub and Van Loan, §4.2.9), the six rows
/// side by side. A diagonal whose halves are apart ([`cholesky_in_place`]) is solved half by half.
pub(crate) fn right_solve_in_place(w: &mut Block, l: &Block, d: usize) {
    if d == S && halves_apart(l) {
        right_solve_n::<S, true>(w, l);
    } else {
        right_solve_whole(w, l, d);
    }
}

fn right_solve_whole(w: &mut Block, l: &Block, d: usize) {
    match d {
        6 => right_solve_n::<6, false>(w, l),
        1 => right_solve_n::<1, false>(w, l),
        2 => right_solve_n::<2, false>(w, l),
        3 => right_solve_n::<3, false>(w, l),
        4 => right_solve_n::<4, false>(w, l),
        _ => right_solve_n::<5, false>(w, l),
    }
}

#[inline(always)]
fn right_solve_n<const D: usize, const APART: bool>(w: &mut Block, l: &Block) {
    for i in 0..D {
        let r = f64x2::splat(l[inv_at(D, i)]);
        let from = if APART && i >= HALF { HALF } else { 0 };
        for n in [0, 2, 4] {
            let mut s = two(w, i * S + n);
            for k in from..i {
                s -= f64x2::splat(l[i * S + k]) * two(w, k * S + n);
            }
            put(w, i * S + n, s * r);
        }
    }
}

/// `t −= sign · a bᵀ`, all three column blocks, `b` of `rb` rows, `a` and `b` of `d` columns, `sign` ±1. The same
/// register-blocked shape as a GEMM micro-kernel (Goto and van de Geijn, "Anatomy of high-performance matrix
/// multiplication", ACM TOMS 34(3), 2008, §4), without its reassociation.
pub(crate) fn sub_abt(t: &mut Block, a: &Block, b: &Block, rb: usize, d: usize, sign: f64) {
    sized!(d, sub_abt_n(t, a, b, rb, sign));
}

#[inline(always)]
fn sub_abt_n<const D: usize>(t: &mut Block, a: &Block, b: &Block, rb: usize, sign: f64) {
    for j in 0..rb {
        let s = sum::<3, D>(a, |k| b[k * S + j]);
        for (n, s) in s.into_iter().enumerate() {
            let at = j * S + 2 * n;
            put(t, at, two(t, at) - f64x2::splat(sign) * s);
        }
    }
}

/// `t −= sign · a aᵀ` for a diagonal block `t` of `r` rows and a column block `a` of `d` columns, on and below the
/// diagonal: past it a number may be written that nothing reads before a pivot's reciprocal is put there.
pub(crate) fn sub_aat(t: &mut Block, a: &Block, r: usize, d: usize, sign: f64) {
    sized!(d, sub_aat_n(t, a, r, sign));
}

#[inline(always)]
fn sub_aat_n<const D: usize>(t: &mut Block, a: &Block, r: usize, sign: f64) {
    for i in 0..r {
        match i {
            0 | 1 => sub_line::<1, D>(t, a, i, sign),
            2 | 3 => sub_line::<2, D>(t, a, i, sign),
            _ => sub_line::<3, D>(t, a, i, sign),
        }
    }
}

/// Row `i` of [`sub_aat`], its first `2 N` numbers.
#[inline(always)]
fn sub_line<const N: usize, const D: usize>(t: &mut Block, a: &Block, i: usize, sign: f64) {
    for (n, s) in sum::<N, D>(a, |k| a[k * S + i]).into_iter().enumerate() {
        let at = i * S + 2 * n;
        put(t, at, two(t, at) - f64x2::splat(sign) * s);
    }
}

/// `out = sign · a bᵀ`, laid as [`sub_abt`]'s target, or with `b` as `a` as [`sub_aat`]'s; each entry summed exactly as they
/// sum it, so that [`sub`] of it after is the update itself bit for bit (`sign` is ±1, so the product with it is exact).
pub(crate) fn abt(out: &mut Block, a: &Block, b: &Block, rb: usize, d: usize, sign: f64) {
    out.fill(0.0);
    sub_abt(out, a, b, rb, d, -sign);
}

/// `t −= p` over `lines` lines.
pub(crate) fn sub(t: &mut Block, p: &Block, lines: usize) {
    for (t, p) in t.iter_mut().zip(p).take(lines * S) {
        *t -= p;
    }
}

/// `y −= a x`, `a` a column block of `d` columns and `y`'s length in rows: its columns times `x`'s numbers, summed over
/// `k` in order from zero.
pub(crate) fn sub_ax(y: &mut [f64], a: &Block, d: usize, x: &[f64; S]) {
    sized!(d, sub_ax_n(y, a, x));
}

#[inline(always)]
fn sub_ax_n<const D: usize>(y: &mut [f64], a: &Block, x: &[f64; S]) {
    let [p, q, r] = sum::<3, D>(a, |k| x[k]).map(f64x2::to_array);
    for (y, s) in y.iter_mut().zip([p[0], p[1], q[0], q[1], r[0], r[1]]) {
        *y -= s;
    }
}

/// `y −= aᵀ x`, `a` a column block of `d` columns and `x`'s length in rows: each `y[k]` less its column's sum over `i` in
/// order from zero.
pub(crate) fn sub_atx(y: &mut [f64; S], a: &Block, d: usize, x: &[f64]) {
    if let Ok(x) = <&[f64; S]>::try_from(x) {
        for k in 0..d {
            let mut s = 0.0;
            for i in 0..S {
                s += a[k * S + i] * x[i];
            }
            y[k] -= s;
        }
        return;
    }
    for k in 0..d {
        let mut s = 0.0;
        for (a, x) in a[k * S..].iter().zip(x) {
            s += a * x;
        }
        y[k] -= s;
    }
}

#[cfg(test)]
mod tests {
    use super::{
        Block, S, abt, cholesky_in_place, inv_at, right_solve_in_place, sub, sub_aat, sub_abt, sub_atx, sub_ax,
    };

    /// A body's block whose velocity and spin halves are apart gives the factor and the scaled column that the whole
    /// scalar sums give, to the bit.
    #[test]
    fn halves_apart_match_the_whole_sums_bit_for_bit() {
        let at = |i: usize, k: usize| i * S + k;
        // 40 kg, and an inertia with every product in it.
        let inertia = [[7.0, -1.3, 0.4], [-1.3, 5.0, 0.9], [0.4, 0.9, 3.0]];
        let mut a: Block = [0.0; 36];
        for (i, row) in inertia.iter().enumerate() {
            a[at(i, i)] = 40.0;
            for (k, &x) in row.iter().enumerate() {
                a[at(3 + i, 3 + k)] = x;
            }
        }
        let mut l = a;
        assert!(!cholesky_in_place(&mut l, 6, 1.0, 1e-14));
        for i in 0..6 {
            for j in 0..=i {
                let s = (0..j).fold(a[at(i, j)], |s, k| s - l[at(i, k)] * l[at(j, k)]);
                let want = if i == j { s.sqrt() } else { s / l[at(j, j)] };
                assert_eq!(l[at(i, j)].to_bits(), want.to_bits(), "L {i} {j}");
            }
        }
        let w: Block = core::array::from_fn(|i| f64::from(u32::try_from(i * i % 17).unwrap()) - 7.5);
        let mut got = w;
        right_solve_in_place(&mut got, &l, 6);
        let mut want = w;
        for (i, k) in (0..6).flat_map(|i| (0..6).map(move |k| (i, k))) {
            let s = (0..k).fold(want[at(k, i)], |s, m| s - l[at(k, m)] * want[at(m, i)]);
            want[at(k, i)] = s * l[inv_at(6, k)];
        }
        assert_eq!(got.map(f64::to_bits), want.map(f64::to_bits));
    }

    /// The kernels that sum side by side give the scalar loops' results to the bit, for every block size, on 200 random
    /// blocks: `a[k][i]` is row `i`, column `k` of a column block.
    #[test]
    fn side_by_side_kernels_match_the_scalar_sums_bit_for_bit() {
        let mut seed = 1_u64;
        let mut rnd = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (f64::from(u32::try_from(seed >> 32).unwrap()) / 4_294_967_296.0 - 0.5) * 3.0
        };
        let mut block = move || -> Block { core::array::from_fn(|_| rnd()) };
        let sum = |n: usize, f: &dyn Fn(usize) -> f64| (0..n).fold(0.0, |s, k| s + f(k));
        for _ in 0..200 {
            let (a, b, t) = (block(), block(), block());
            for d in 1..=6 {
                for r in 1..=6 {
                    let (mut got, mut made, mut after) = (t, t, t);
                    sub_abt(&mut got, &a, &b, r, d, -1.0);
                    abt(&mut made, &a, &b, r, d, -1.0);
                    sub(&mut after, &made, r);
                    let (mut diag, mut made, mut later) = (t, t, t);
                    sub_aat(&mut diag, &a, r, d, 1.0);
                    abt(&mut made, &a, &a, r, d, 1.0);
                    sub(&mut later, &made, r);
                    for (j, i) in (0..r).flat_map(|j| (0..6).map(move |i| (j, i))) {
                        let at = j * S + i;
                        let want = t[at] + sum(d, &|k| a[k * S + i] * b[k * S + j]);
                        assert_eq!([want.to_bits(); 2], [got[at], after[at]].map(f64::to_bits), "abt {r} {d}");
                        if i <= j {
                            let want = t[at] - sum(d, &|k| a[k * S + i] * a[k * S + j]);
                            assert_eq!([want.to_bits(); 2], [diag[at], later[at]].map(f64::to_bits), "aat {r} {d}");
                        }
                    }
                    let x: [f64; 6] = core::array::from_fn(|i| b[i]);
                    let mut y: [f64; 6] = core::array::from_fn(|i| t[i]);
                    sub_ax(&mut y[..r], &a, d, &x);
                    for (i, y) in y[..r].iter().enumerate() {
                        assert_eq!(y.to_bits(), (t[i] - sum(d, &|k| a[k * S + i] * x[k])).to_bits(), "ax {r} {d}");
                    }
                    let mut y: [f64; 6] = core::array::from_fn(|i| t[i]);
                    sub_atx(&mut y, &a, d, &x[..r]);
                    for (k, y) in y[..d].iter().enumerate() {
                        assert_eq!(y.to_bits(), (t[k] - sum(r, &|i| a[k * S + i] * x[i])).to_bits(), "atx {r} {d}");
                    }
                }
                let mut got = a;
                right_solve_in_place(&mut got, &b, d);
                let mut want = a;
                for (i, k) in (0..6).flat_map(|i| (0..d).map(move |k| (i, k))) {
                    let s = (0..k).fold(want[k * S + i], |s, m| s - b[k * S + m] * want[m * S + i]);
                    want[k * S + i] = s * b[inv_at(d, k)];
                }
                assert_eq!(got.map(f64::to_bits), want.map(f64::to_bits), "right solve {d}");
            }
        }
    }
}
