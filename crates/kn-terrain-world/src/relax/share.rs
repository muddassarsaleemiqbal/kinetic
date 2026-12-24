//! Whole-number shares: floats floored to integers without casts, and a total split among weights exactly.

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
    // In 64 bits where the products surely fit, at a tenth of the cost.
    let small = u64::try_from(sum).ok().filter(|&s| s.max(total) <= u64::from(u32::MAX));
    let split = |w: u64| {
        if let Some(sum) = small {
            let share = w * total;
            return (share / sum, u128::from(share % sum));
        }
        let share = u128::from(w) * u128::from(total);
        (u64::try_from(share / sum).unwrap_or(0), share % sum)
    };
    let mut rems = [(0u128, 0usize); N];
    let mut given = 0u64;
    for (i, (&w, (o, r))) in weights.iter().zip(out.iter_mut().zip(rems.iter_mut())).enumerate() {
        let (floor, rem) = split(w);
        *o = floor;
        *r = (rem, i);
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
