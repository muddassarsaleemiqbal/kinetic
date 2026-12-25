//! `ln`, `exp` and `pow` of ordinary numbers in a few dozen plain operations, the same bits on every machine.
//!
//! `libm`'s are of the first kind, long polynomials and divisions: a `pow` takes some 270 instructions, and gas through valves, soil
//! under tyres and heat ask for hundreds of thousands a frame. These look up instead (Tang, "Table-driven implementation of the
//! exponential function in IEEE floating-point arithmetic", *ACM Trans. Math. Softw.* 15(2), 1989, and of the logarithm, 16(4), 1990;
//! Muller, *Elementary Functions*, 3rd ed., 2016, ch. 6). A number is `2ᵏ z`, and a table holds a short `c` for each 128th of a doubling,
//! `r = z c − 1` no more than a 190th, so `ln x = k ln 2 − ln c + ln(1 + r)` takes a short series. The logarithm is kept as a
//! short number and a small one, for `y` times its error is the error of `xʸ`; `e` to it is `2^(j / 128)` from a table and a shorter
//! series yet.
//!
//! Only sums and products, in a fixed order and none fused, so the bits are the same everywhere. What is not ordinary, a negative
//! base, nought, the infinite, what is not a number, a result past the ends of the range or a power steeper than any law of nature's,
//! is `libm`'s to answer.
#![expect(clippy::indexing_slicing, reason = "every place is a number's seven bits in a table of 128")]

mod table;

use table::{EXP, LN_2, LOG, STEP};

/// The bits of the least number of a doubling as the table divides it: about 0.7, so that 1 is well inside.
const LEAST: u64 = 0x3fe6_9555_0000_0000;
/// The exponent's bits.
const EXPONENT: u64 = 0xfff0_0000_0000_0000;
/// The bits of `2⁵²`, by which a small whole number's bits are read as a number.
const WHOLE: u64 = 0x4330_0000_0000_0000;
/// Added and taken off again, it leaves a number rounded to a whole one, which its last bits then hold: `1.5 · 2⁵²`.
const ROUND: f64 = 6_755_399_441_055_744.0;
/// The largest whole power of `e` taken here: all but the range's ends.
const MOST: f64 = 700.0;

/// The steepest power taken here: an exponent multiplies what the logarithm is out by, some `2⁻⁶¹`, and past this the answer would be more than an
/// eighth of the last place further off for it. `libm` keeps the logarithm of a steeper one to more digits.
const STEEP: f64 = 64.0;

/// The place in a table that the last seven bits of `i` say.
fn place(i: u64) -> usize {
    usize::try_from(i & 127).unwrap_or(0)
}

/// Whether `x` is above nought, finite and written with a whole mantissa.
fn ordinary(x: f64) -> bool {
    (f64::MIN_POSITIVE..=f64::MAX).contains(&x)
}

/// `ln x` in whole 65,536ths, so no more than 26 bits long, and the rest, a hundredth at the most, `x` ordinary.
#[inline(always)]
fn log(x: f64) -> [f64; 2] {
    let bits = x.to_bits();
    let from = bits.wrapping_sub(LEAST);
    let [c, head, tail] = LOG[place(from >> 45)];
    let z = f64::from_bits(bits.wrapping_sub(from & EXPONENT));
    // `from`'s top twelve bits are `k`, negative ones wrapped round.
    let k = f64::from_bits(WHOLE | ((from >> 52) ^ 0x800)) - 4_503_599_627_372_544.0;
    // `z c − 1` in two parts, each exact: the first of `z` is short enough for its product to be.
    let first = f64::from_bits((z.to_bits() + (1 << 31)) & (u64::MAX << 32));
    let (over, under) = (first * c - 1.0, (z - first) * c);
    let r = over + under;
    // `ln(1 + r) − r`.
    let square = r * r;
    let series = square * (r * (1.0 / 3.0) - 0.5 + square * (r * 0.2 - 0.25 + square * (r * (1.0 / 7.0) - 1.0 / 6.0)));
    [k * LN_2[0] + head, k * LN_2[1] + tail + (over - r + under + series) + r]
}

/// `e` to a number that is near `x`, its rest beyond `j` 128ths of `ln 2` given by `rest`.
#[inline(always)]
fn power_of_e(x: f64, rest: impl Fn(f64) -> f64) -> f64 {
    let turns = x * (128.0 * core::f64::consts::LOG2_E) + ROUND;
    let bits = turns.to_bits();
    let r = rest(turns - ROUND);
    let [from, left] = EXP[place(bits)];
    // The whole doublings go on the exponent.
    let scale = f64::from_bits(from.to_bits().wrapping_add((bits & !127) << 45));
    let square = r * r;
    let series = left + r + square * (0.5 + r * (1.0 / 6.0) + square * (1.0 / 24.0 + r * (1.0 / 120.0)));
    scale + scale * series
}

/// `e` to `x`.
#[must_use]
pub fn exp(x: f64) -> f64 {
    if x.abs() <= MOST { power_of_e(x, |j| x - j * STEP[0] - j * STEP[1]) } else { libm::exp(x) }
}

/// `ln x`.
#[must_use]
pub fn ln(x: f64) -> f64 {
    if !ordinary(x) {
        return libm::log(x);
    }
    let [whole, rest] = log(x);
    whole + rest
}

/// `base` to `exponent`.
#[must_use]
pub fn pow(base: f64, exponent: f64) -> f64 {
    if !ordinary(base) {
        return libm::pow(base, exponent);
    }
    let [whole, rest] = log(base);
    let small = exponent * rest;
    let near = exponent * whole + small;
    // What is not a number is not less than anything.
    if near.abs() <= MOST && exponent.abs() <= STEEP {
        // The exponent in two halves, each short enough for its product with the logarithm's whole part to be exact.
        let short = f64::from_bits(exponent.to_bits() & (u64::MAX << 26));
        let long = exponent - short;
        power_of_e(near, |j| short * whole - j * STEP[0] + long * whole + (small - j * STEP[1]))
    } else {
        libm::pow(base, exponent)
    }
}

#[cfg(test)]
mod tests;
