//! Four cells' numbers at a time: those one cell on or back, which of them count, whole numbers in doubles, and the cube
//! root.

use wide::f64x4;

/// Cells to a block.
pub(super) const LANES: usize = 4;
/// Two to the fifty-second: a double at least that large has no part.
const TWO52: f64 = 4_503_599_627_370_496.0;
/// The most a cell's count holds.
const MOST: f64 = 4_294_967_295.0;

/// All of a lane's bits.
const YES: f64 = f64::from_bits(u64::MAX);
/// Every choice of four lanes, by its bits, the lowest the first lane's.
const CHOICES: [[f64; LANES]; 16] = {
    const N: f64 = 0.0;
    const Y: f64 = YES;
    [
        [N, N, N, N],
        [Y, N, N, N],
        [N, Y, N, N],
        [Y, Y, N, N],
        [N, N, Y, N],
        [Y, N, Y, N],
        [N, Y, Y, N],
        [Y, Y, Y, N],
        [N, N, N, Y],
        [Y, N, N, Y],
        [N, Y, N, Y],
        [Y, Y, N, Y],
        [N, N, Y, Y],
        [Y, N, Y, Y],
        [N, Y, Y, Y],
        [Y, Y, Y, Y],
    ]
};

/// The four numbers each one on from `k`'s, `next` standing after them.
#[inline]
pub(super) fn onward(k: f64x4, next: f64x4) -> f64x4 {
    let ([_, b, c, d], [e, ..]) = (k.to_array(), next.to_array());
    f64x4::new([b, c, d, e])
}

/// The four numbers each one back from `k`'s, `before` standing before them.
#[inline]
pub(super) fn back(before: f64x4, k: f64x4) -> f64x4 {
    let ([.., z], [a, b, c, _]) = (before.to_array(), k.to_array());
    f64x4::new([z, a, b, c])
}

/// The lanes whose bits are set in the low four of `bits`.
#[inline]
pub(super) fn chosen(bits: u64) -> f64x4 {
    let four = usize::try_from(bits & 15).ok().and_then(|i| CHOICES.get(i));
    four.map_or(f64x4::ZERO, |lanes| f64x4::new(*lanes))
}

/// `x` rounded towards none, where that is within a cell's count.
#[inline]
pub(super) fn trunc(x: f64x4) -> f64x4 {
    let size = x.abs().fast_min(f64x4::splat(MOST));
    let near = (size + f64x4::splat(TWO52)) - f64x4::splat(TWO52);
    let down = near - (near.simd_gt(size) & f64x4::ONE);
    // The sign it had, on a none too, which no sum of these shows.
    down | (x & f64x4::splat(-0.0))
}

/// The whole number `x` is, from none to two to the fifty-second.
#[inline]
pub(super) fn whole(x: f64) -> u64 {
    (x + TWO52).to_bits().saturating_sub(TWO52.to_bits())
}

/// The count that `x`, a whole number from none to a cell's most, holds.
#[inline]
pub(super) fn count(x: f64) -> u32 {
    u32::try_from(whole(x)).unwrap_or(u32::MAX)
}

/// The cube roots of four numbers from 2⁻⁹⁰⁰ to 2⁹⁰⁰, each the double nearest to it, which is what [`libm::cbrt`] gives.
///
/// Three steps of the third order (`y (1 − h (1/3 − 2/9 h))` with `h = y³/x − 1`), the last with its `y³` carried in two
/// doubles by Dekker's products (*Numerische Mathematik* 18, 1971), leave the root as a double and what it is short of, to
/// 2⁻⁷⁵ of it. Where so small a part more would round it the other way (Ziv's test, *ACM Transactions on Mathematical
/// Software* 17, 1991), the exact routine is asked instead.
#[inline]
pub(super) fn cbrt(x: f64x4) -> f64x4 {
    // A third of the exponent with a third of the fraction: within a twentieth.
    let mut y = f64x4::new(x.to_array().map(|x| f64::from_bits(x.to_bits() / 3 + 0x2A9F_7893_0000_0000)));
    let per = f64x4::ONE / x;
    let (third, ninths) = (f64x4::splat(1.0 / 3.0), f64x4::splat(2.0 / 9.0));
    for _ in 0..2 {
        let h = y * y * (y * per) - f64x4::ONE;
        y -= (h * y) * (third - ninths * h);
    }
    let (square, square_low) = product(y, y);
    let (cube, cube_low) = product(square, y);
    let over = ((cube - x) + (cube_low + square_low * y)) * per;
    let step = over * (y * (third - ninths * over));
    let root = y - step;
    let short = (y - root) - step;
    let same = root + short * f64x4::splat(1.0 + 1e-5);
    if same.simd_ne(root).any() {
        return f64x4::new(x.to_array().map(libm::cbrt));
    }
    root
}

/// `a` times `b`, and what the double nearest to it leaves out.
#[inline]
fn product(a: f64x4, b: f64x4) -> (f64x4, f64x4) {
    let halves = |x: f64x4| {
        let c = x * f64x4::splat(134_217_729.0);
        let high = c - (c - x);
        (high, x - high)
    };
    let p = a * b;
    let ((ah, al), (bh, bl)) = (halves(a), halves(b));
    (p, ((ah * bh - p) + ah * bl + al * bh) + al * bl)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The four roots are the exact routine's to the last bit, over the depths water stands at and far past them.
    #[test]
    fn cube_roots_are_exact() {
        let mut state = 0x9E37_79B9_7F4A_7C15_u64;
        for i in 0..200_000_u32 {
            let x: [f64; 4] = core::array::from_fn(|_| {
                state = state.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
                let one = f64::from_bits((state >> 12) | 1.0_f64.to_bits());
                if i % 2 == 0 { one * 4.0 - 3.999 } else { one * libm::exp2(f64::from(i % 600) - 300.0) }
            });
            let whole: [f64; 4] = core::array::from_fn(|k| f64::from(i) + [1.0, 0.125, 8.0, 1e-9][k]);
            for x in [x, whole] {
                assert_eq!(cbrt(f64x4::new(x)).to_array(), x.map(libm::cbrt), "{x:?}");
            }
        }
    }

    /// Whole parts and their counts, at the ends of what a cell holds.
    #[test]
    fn whole_parts() {
        let of = [2.999_999_999, -2.5, 5e9, -0.3];
        assert_eq!(trunc(f64x4::new(of)).to_array(), [2.0, -2.0, 4_294_967_295.0, 0.0]);
        assert_eq!([0.0, 1.0, 4_294_967_295.0].map(count), [0, 1, u32::MAX]);
    }
}
