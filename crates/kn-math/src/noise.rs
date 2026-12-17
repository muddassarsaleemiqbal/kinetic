//! Stateless counter noise for the simulation's turbulence and waves: SplitMix64 (Steele, Lea and Flood, "Fast
//! splittable pseudorandom number generators", OOPSLA 2014) over the key `(seed, object, step, channel)`, and a unit
//! Gaussian by Box–Muller (Box and Muller, "A note on the generation of random normal deviates", Ann. Math. Stat. 29,
//! 1958) with [`det`](crate::det)'s functions, so the same key gives the same bits everywhere.

/// SplitMix64's golden-ratio increment.
const GOLDEN: u64 = 0x9E37_79B9_7F4A_7C15;

/// SplitMix64's finaliser of `x + golden`.
fn mix(x: u64) -> u64 {
    let mut z = x.wrapping_add(GOLDEN);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// A uniform number in (0, 1] from the key, 53 bits of it.
#[must_use]
pub fn uniform(seed: u64, body: u64, step: u64, channel: u64) -> f64 {
    let bits = mix(seed ^ mix(body ^ mix(step ^ mix(channel)))) >> 11;
    let high = f64::from(u32::try_from(bits >> 32).unwrap_or(0));
    let low = f64::from(u32::try_from(bits & 0xFFFF_FFFF).unwrap_or(0));
    (high * 4_294_967_296.0 + low + 1.0) / 9_007_199_254_740_992.0
}

/// A unit Gaussian from the key: Box–Muller on channels `2c` and `2c + 1`.
#[must_use]
pub fn gaussian(seed: u64, body: u64, step: u64, channel: u64) -> f64 {
    let a = uniform(seed, body, step, channel.wrapping_mul(2));
    let b = uniform(seed, body, step, channel.wrapping_mul(2).wrapping_add(1));
    crate::det::sqrt(-2.0 * crate::det::ln(a)) * crate::det::cos(2.0 * core::f64::consts::PI * b)
}

#[cfg(test)]
mod tests;
