//! Whole-number shares: floats floored to integers without casts, and a total split among weights exactly.

/// The whole part of `x`, for a finite `x` in `0..2⁶⁴`; `None` otherwise.
pub(crate) fn floor_u64(x: f64) -> Option<u64> {
    if !x.is_finite() || x < 0.0 || x >= 18_446_744_073_709_551_616.0 {
        return None;
    }
    let w = libm::floor(x);
    let hi = libm::floor(w / 4_294_967_296.0);
    let lo = w - hi * 4_294_967_296.0;
    Some((u64::from(whole_u32(hi)?) << 32) | u64::from(whole_u32(lo)?))
}

/// A whole number in `0..2³²` as a `u32`, by bisection on its bits.
fn whole_u32(x: f64) -> Option<u32> {
    if !(0.0..4_294_967_296.0).contains(&x) {
        return None;
    }
    let mut out = 0u32;
    let mut left = libm::floor(x);
    for bit in (0..32).rev() {
        let w = f64::from(1u32 << bit);
        if left >= w {
            left -= w;
            out |= 1 << bit;
        }
    }
    Some(out)
}

/// A `u64` as an `f64` (exact below 2⁵³).
pub(crate) fn real(n: u64) -> f64 {
    let hi = u32::try_from(n >> 32).unwrap_or(u32::MAX);
    let lo = u32::try_from(n & 0xFFFF_FFFF).unwrap_or(u32::MAX);
    f64::from(hi) * 4_294_967_296.0 + f64::from(lo)
}

/// Splits `total` among `weights` in proportion, exactly: each gets the floor of its share, and the ones the floors
/// leave go one each to the largest remainders, the earlier weight first on a tie (Hamilton's method). All zero
/// weights give nothing.
pub(crate) fn apportion<const N: usize>(total: u64, weights: [u64; N]) -> [u64; N] {
    let sum: u128 = weights.iter().map(|&w| u128::from(w)).sum();
    let mut out = [0u64; N];
    if sum == 0 || total == 0 {
        return out;
    }
    let mut rems = [(0u128, 0usize); N];
    let mut given = 0u64;
    for (i, (&w, (o, r))) in weights.iter().zip(out.iter_mut().zip(rems.iter_mut())).enumerate() {
        let share = u128::from(w) * u128::from(total);
        *o = u64::try_from(share / sum).unwrap_or(0);
        *r = (share % sum, i);
        given = given.saturating_add(*o);
    }
    rems.sort_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));
    let mut left = total.saturating_sub(given);
    for &(rem, i) in &rems {
        if left == 0 {
            break;
        }
        if let Some(o) = out.get_mut(i)
            && (rem > 0 || weights.get(i).is_some_and(|&w| w > 0))
        {
            *o += 1;
            left -= 1;
        }
    }
    out
}
