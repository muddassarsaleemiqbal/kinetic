//! Snow the wind carries along the ground (`weather-precip.md` §2.2).
//!
//! Dry snow moves once the wind 10 m up passes u₁₀ₜ = 9.43 + 0.18 T + 0.0033 T² m/s, T in °C (Li & Pomeroy 1997, *J.
//! Applied Meteorology* 36(3):205–213). The friction velocity is the log law's over the roughness the hopping snow itself
//! makes, z₀ = 0.12 u*² / (2 g) (Tabler 1980). Hopping snow (saltation) then carries at most
//! Q = 0.68 (ρ / g) (u*ₜ / u*) (u*² − u*ₜ²) (Pomeroy & Gray 1990, *Water Resources Research* 26(7):1583–1594), and takes
//! it up over a fetch: dQ/dx = (3 / f) (Q_max − Q), f = 500 m, dropping at once what a weaker wind cannot carry (Liston &
//! Sturm 1998, *J. Glaciology* 44(148):498–516). What the wind lifts higher, as suspended snow, is not counted: it passes
//! over a lane or a ditch a few metres wide, and carries more than the hopping snow in a gale.

use kn_math::det;
use kn_units::{Kelvin, KilogramsPerCubicMeter, KilogramsPerMeter, Meters, MetersPerSecond, Seconds};

use crate::ice::FREEZING;

/// Von Kármán's constant, standard gravity, m/s², and the height of the wind read, m.
const KARMAN: f64 = 0.4;
const GRAVITY: f64 = 9.806_65;
const TEN: f64 = 10.0;
/// Liston and Sturm's fetch, m, and their scaling of it.
const FETCH: f64 = 500.0;
const SCALING: f64 = 3.0;
/// Passes of the friction velocity's fixed point: each cuts its error about fivefold, so this is past a double's end.
const PASSES: u32 = 30;

/// The densest snow the wind moves (`weather-precip.md` §2.2): packed snow stays where it lies.
pub const LOOSE: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(220.0);

/// The wind 10 m up over which dry snow drifts in air at `air` (Li & Pomeroy 1997).
#[must_use]
pub fn threshold(air: Kelvin) -> MetersPerSecond {
    let t = (air.value() - FREEZING).min(0.0);
    MetersPerSecond::new(9.43 + 0.18 * t + 0.0033 * t * t)
}

/// The friction velocity of a `wind` 10 m up over snow it keeps hopping: u* = κ u₁₀ / ln(10 / z₀(u*)).
#[must_use]
pub fn friction(wind: MetersPerSecond) -> MetersPerSecond {
    let u = wind.value();
    if u.is_nan() || u <= 0.0 {
        return MetersPerSecond::new(0.0);
    }
    let mut star = 0.04 * u;
    for _ in 0..PASSES {
        let rough = 0.12 * star * star / (2.0 * GRAVITY);
        star = KARMAN * u / det::ln(TEN / rough);
    }
    MetersPerSecond::new(star)
}

/// The most snow a `wind` 10 m up carries hopping past each metre across it in `dt`, in air of `density` at `air`.
#[must_use]
pub fn carried(wind: MetersPerSecond, air: Kelvin, density: KilogramsPerCubicMeter, dt: Seconds) -> KilogramsPerMeter {
    let least = threshold(air);
    if wind.value().is_nan() || wind.value() <= least.value() {
        return KilogramsPerMeter::new(0.0);
    }
    let (star, start) = (friction(wind).value(), friction(least).value());
    let rate = 0.68 * density.value() / GRAVITY * (start / star) * (star * star - start * start);
    KilogramsPerMeter::new(rate * dt.value())
}

/// The share of what the wind could still carry that it takes up over `length` of loose snow.
#[must_use]
pub fn taken_up(length: Meters) -> f64 {
    1.0 - det::exp(-SCALING * length.value().max(0.0) / FETCH)
}

#[cfg(test)]
mod tests;
