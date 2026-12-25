//! Whole numbers from floats without a cast, read off the float's own bits: exact, and the same everywhere (`docs/decisions.md` §1271).

/// The bits of a float's fraction, and its exponent's offset.
const FRACTION: u64 = 52;
const OFFSET: u64 = 1023;
/// 2⁶⁴, past which nothing fits a `u64`.
const PAST: f64 = 18_446_744_073_709_551_616.0;

/// 2⁵² and half as much again: added to a number from −[`NEAR`] up to [`LAST`], it leaves the nearest whole number in the last bits of the sum's fraction, past
/// the first, which stands for 2⁵¹ (Warren, *Hacker's Delight*, 2nd ed., 2013, §17-3).
const HALFWAY: f64 = 6_755_399_441_055_744.0;
const NEAR: f64 = 2_251_799_813_685_248.0;
/// The top of that range, 2⁵¹ − 1: the sum has to stay under 2⁵³, where a float still holds every whole number, and the last half unit below 2⁵¹ rounds the
/// sum up to 2⁵³ itself, whose own bits then read as −2⁵¹ (the ground's own test, `whole_numbers_are_read_off_a_floats_bits`).
const LAST: f64 = 2_251_799_813_685_247.0;

/// The whole number at or under `x`, which lies from −[`NEAR`] up to [`LAST`]: most do, and this takes a fifth of the work of reading its bits.
#[inline]
fn near(x: f64) -> i64 {
    let sum = x + HALFWAY;
    let nearest = (sum.to_bits() & ((1 << FRACTION) - 1)).cast_signed() - (1 << (FRACTION - 1));
    nearest - i64::from(sum - HALFWAY > x)
}

/// `x` rounded down to a whole number, in a few steps for any under [`NEAR`].
#[inline]
#[must_use]
pub fn floor(x: f64) -> f64 {
    if x.abs() < NEAR {
        let nearest = (x + HALFWAY) - HALFWAY;
        return if nearest > x { nearest - 1.0 } else { nearest };
    }
    x.floor()
}

/// The whole number at or under `x`, and whether anything is left over it; `None` for one that no `u64` holds, or none at all.
#[inline]
fn split(x: f64) -> Option<(u64, bool)> {
    if !(0.0..PAST).contains(&x) {
        return None;
    }
    let bits = x.to_bits();
    let Some(e) = ((bits >> FRACTION) & 0x7FF).checked_sub(OFFSET) else { return Some((0, x > 0.0)) };
    let digits = (bits & ((1 << FRACTION) - 1)) | (1 << FRACTION);
    if e >= FRACTION {
        return Some((digits << (e - FRACTION), false));
    }
    let under = FRACTION - e;
    Some((digits >> under, digits & ((1 << under) - 1) != 0))
}

/// The whole number at or under `x`; `None` where `x` is less than nought, 2⁶⁴ or more, or no number.
#[inline]
#[must_use]
pub fn floor_u64(x: f64) -> Option<u64> {
    if (0.0..LAST).contains(&x) {
        return Some(near(x).cast_unsigned());
    }
    split(x).map(|(n, _)| n)
}

/// The whole number at or under `x`; `None` past what an `i64` holds, and where `x` is no number.
#[inline]
#[must_use]
pub fn floor_i64(x: f64) -> Option<i64> {
    if (-NEAR..LAST).contains(&x) {
        return Some(near(x));
    }
    if x >= 0.0 {
        return i64::try_from(floor_u64(x)?).ok();
    }
    let (n, over) = split(-x)?;
    i64::try_from(n).ok()?.checked_neg()?.checked_sub(i64::from(over))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn whole_numbers_are_read_off_a_floats_bits() {
        for (x, n) in [(0.0, 0), (-0.0, 0), (5e-324, 0), (0.999_999, 0), (1.0, 1), (4_294_967_295.75, 4_294_967_295)] {
            assert_eq!((floor_u64(x), floor_i64(x)), (Some(n), i64::try_from(n).ok()), "{x}");
        }
        // Every power of two, a half over it, and the float just under it.
        for (k, n) in (0..64_u32).map(|k| (k, 1_u64 << k)) {
            let x = f64::from(2.0_f32).powi(i32::try_from(k).unwrap());
            assert_eq!(floor_u64(x), Some(n));
            assert_eq!(floor_u64(x + 0.5), Some(n));
            let under = n - if k > 53 { 1 << (k - 53) } else { 1 };
            assert_eq!(floor_u64(f64::from_bits(x.to_bits() - 1)), Some(under), "{k}");
        }
        // Either side of the fast path's own ends, where the sum it adds is about to lose its last bit.
        // `below` is the whole number under `-x`, one further down where `x` carries a half.
        let ends = [
            (LAST - 0.5, 2_251_799_813_685_246_i64, -2_251_799_813_685_247_i64),
            (LAST, 2_251_799_813_685_247, -2_251_799_813_685_247),
            (NEAR, 2_251_799_813_685_248, -2_251_799_813_685_248),
        ];
        for (x, n, below) in ends {
            let next = f64::from_bits(x.to_bits() + 1);
            assert_eq!((floor_u64(x), floor_i64(x)), (Some(n.cast_unsigned()), Some(n)), "{x}");
            assert_eq!(floor_i64(-x), Some(below), "{x}");
            assert_eq!((floor_u64(next), floor_i64(next)), (Some(n.cast_unsigned()), Some(n)), "over {x}");
        }
        for (x, n) in [(-0.25, -1), (-1.0, -1), (-1.5, -2), (-3e9, -3_000_000_000), (-5e-324, -1)] {
            assert_eq!((floor_u64(x), floor_i64(x)), (None, Some(n)), "{x}");
        }
        for (x, n) in [
            (0.0, 0.0),
            (0.999, 0.0),
            (-0.25, -1.0),
            (-2.0, -2.0),
            (7.5, 7.0),
            (4_503_599_627_370_495.5, 4_503_599_627_370_495.0),
        ] {
            assert_eq!(floor(x), n, "{x}");
        }
        for x in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 2e19, -1e19] {
            assert_eq!((floor_u64(x), floor_i64(x)), (None, None), "{x}");
        }
    }
}
