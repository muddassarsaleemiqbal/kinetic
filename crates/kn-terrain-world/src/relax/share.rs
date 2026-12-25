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
    let mut rems = [None::<u128>; N];
    let mut left = total;
    for (&w, (o, r)) in weights.iter().zip(out.iter_mut().zip(rems.iter_mut())) {
        if w > 0 {
            let (floor, rem) = split(w);
            (*o, *r) = (floor, Some(rem));
            left = left.saturating_sub(floor);
        }
    }
    // The floors leave less than one each: the largest remainder is looked for that often, and seldom more than once or twice.
    while left > 0 {
        let mut most: Option<(u128, usize)> = None;
        for (i, rem) in rems.iter().enumerate() {
            if let Some(rem) = *rem
                && most.is_none_or(|(was, _)| rem > was)
            {
                most = Some((rem, i));
            }
        }
        let Some((o, r)) = most.and_then(|(_, i)| out.get_mut(i).zip(rems.get_mut(i))) else { break };
        *o += 1;
        *r = None;
        left -= 1;
    }
    out
}

/// Two to the 52nd: whole numbers up to it add and take away exactly as `f64`s, and any number from nought up to it is rounded to a whole one by adding it.
const WHOLE: f64 = 4_503_599_627_370_496.0;

/// Whether [`split`] is exact for `total` among parts that come to `sum`.
pub(crate) const fn splits(total: f64, sum: f64) -> bool {
    total * sum < WHOLE && sum < WHOLE
}

/// [`apportion`] in floats that hold whole numbers, all the parts at a time and so in a quarter of the work, for a `total` and parts that [`splits`]: every
/// product is exact, and no quotient of whole numbers whose product with the divisor is under 2⁵² is rounded up onto a whole one.
#[inline]
pub(crate) fn split<const N: usize>(total: f64, parts: &[f64; N], sum: f64) -> [f64; N] {
    let (mut out, mut rems) = ([0.0; N], [0.0; N]);
    if sum <= 0.0 || total <= 0.0 {
        return out;
    }
    for ((o, r), part) in out.iter_mut().zip(&mut rems).zip(parts) {
        let share = part * total;
        let quotient = share / sum;
        *o = floored(quotient);
        *r = share - *o * sum;
    }
    // The floors leave less than one each, and more parts than that have a remainder: what is left is the remainders' own sum.
    let mut left = total - out.iter().sum::<f64>();
    while left > 0.0 {
        let largest = rems.iter().enumerate().fold((0.0, N), |most, (i, &r)| if r > most.0 { (r, i) } else { most }).1;
        let (Some(o), Some(r)) = (out.get_mut(largest), rems.get_mut(largest)) else { break };
        *o += 1.0;
        *r = 0.0;
        left -= 1.0;
    }
    out
}

/// The whole number at or under `x`, which lies from nought up to 2⁵²: without a branch, so that several go at a time.
#[inline]
pub(crate) fn floored(x: f64) -> f64 {
    let nearest = (x + WHOLE) - WHOLE;
    nearest - if nearest > x { 1.0 } else { 0.0 }
}

/// A whole number from nought up to 2³² less one, as the integer it is.
#[inline]
pub(crate) fn whole(x: f64) -> u32 {
    u32::try_from((x + WHOLE).to_bits() & 0xFFFF_FFFF).unwrap_or(u32::MAX)
}
