//! How often a storm cell strikes, and how hard (`weather-precip.md` §3.1 and §3.2). The total flash rate follows the
//! cloud top, f = 3.44 × 10⁻⁵ H^4.9 flashes a minute (Price & Rind 1992, H in km), and the share reaching the ground
//! falls with the depth Δ of cloud colder than 0 °C, f_CG = f / (1 + Z), with Z = 0.021 Δ⁴ − 0.648 Δ³ + 7.493 Δ² −
//! 36.54 Δ + 63.09 for Δ from 5.5 to 14 km (Price & Rind 1993). Each stroke's first peak current is log-normal,
//! median 31.1 kA and σ_ln 0.484, kept to 5 to 200 kA, and one flash in ten is positive (CIGRE TB 549; IEC 62305-1
//! annex A). Every draw is counter noise keyed by the world's seed, the step, the cell and the flash, so replays strike
//! alike.

use kn_math::{det, noise};
use kn_units::{Amps, AmpsSquaredSeconds, Coulombs, Hertz, Meters, Seconds};

/// The cloud tops that make lightning: below this no flash.
const TOP_FLOOR: f64 = 6.0;

/// The noise channels of a flash's draws.
const COUNT: u64 = 0;
const CURRENT: u64 = 1;
const SIGN: u64 = 2;
const SPOT_EAST: u64 = 3;
const SPOT_NORTH: u64 = 4;

/// The tail of a negative first stroke to half its peak, s: the 1.2/50 µs impulse the arrester rating uses
/// (IEC 60060-1).
const NEGATIVE_TAIL: f64 = 50.0e-6;

/// The tail of a positive stroke to half its peak, s (CIGRE TB 549, median T₅₀ of positive first strokes).
const POSITIVE_TAIL: f64 = 230.0e-6;

/// The steepest rise of a median first negative stroke, A/s (CIGRE TB 549, median S_m 12 kA/µs at 31.1 kA).
const STEEPNESS_PER_AMP: f64 = 12.0e9 / 31.1e3;

/// A normal draw's 95th percentile, in standard deviations.
const NINETY_FIFTH: f64 = 1.644_854;

/// A thunderstorm cell, as the cloud gives it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cell {
    /// The convective cloud's top above the ground.
    pub top: Meters,
    /// The depth of cloud colder than 0 °C.
    pub cold_depth: Meters,
}

impl Cell {
    /// All flashes, in cloud and to the ground (Price & Rind 1992); none below a 6 km top.
    #[must_use]
    pub fn flash_rate(&self) -> Hertz {
        let top = self.top.value() / 1000.0;
        if top < TOP_FLOOR {
            return Hertz::new(0.0);
        }
        Hertz::new(3.44e-5 * det::pow(top, 4.9) / 60.0)
    }

    /// The share of flashes that reach the ground (Price & Rind 1993).
    #[must_use]
    pub fn ground_share(&self) -> f64 {
        let depth = (self.cold_depth.value() / 1000.0).clamp(5.5, 14.0);
        let ratio = (((0.021 * depth - 0.648) * depth + 7.493) * depth - 36.54) * depth + 63.09;
        1.0 / (1.0 + ratio.max(0.0))
    }

    /// Flashes to the ground.
    #[must_use]
    pub fn ground_rate(&self) -> Hertz {
        Hertz::new(self.flash_rate().value() * self.ground_share())
    }

    /// How many ground flashes the cell makes in `dt` at `step`: a Poisson draw keyed by `seed`, `step` and `cell`.
    #[must_use]
    pub fn ground_flashes(&self, dt: Seconds, (seed, step, cell): (u64, u64, u64)) -> u32 {
        let mean = self.ground_rate().value() * dt.value().max(0.0);
        let draw = noise::uniform(seed, cell, step, COUNT);
        let mut count = 0_u32;
        let mut term = det::exp(-mean);
        let mut below = term;
        while draw > below && count < 64 {
            count += 1;
            term *= mean / f64::from(count);
            below += term;
        }
        count
    }
}

/// One flash's first return stroke.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stroke {
    /// Its peak current, always positive here.
    pub peak: Amps,
    /// Whether it lowers positive charge.
    pub positive: bool,
}

impl Stroke {
    /// The stroke of flash `flash` keyed by `seed`, `step` and `cell`, with where under the cell's `radius` it falls
    /// (east and north from the cell's centre).
    #[must_use]
    pub fn draw(key: (u64, u64, u64), flash: u64, radius: Meters) -> (Self, Meters, Meters) {
        let (seed, step, cell) = key;
        let body = cell.wrapping_mul(1 << 16).wrapping_add(flash);
        let current = (31.1e3 * det::exp(0.484 * noise::gaussian(seed, body, step, CURRENT))).clamp(5.0e3, 200.0e3);
        let positive = noise::uniform(seed, body, step, SIGN) <= 0.1;
        let spot = |channel| (2.0 * noise::uniform(seed, body, step, channel) - 1.0) * radius.value();
        (Self { peak: Amps::new(current), positive }, Meters::new(spot(SPOT_EAST)), Meters::new(spot(SPOT_NORTH)))
    }

    /// The striking distance, r_s = 10 I^0.65 m with I in kA (IEC 62305-1:2010 annex A; IEEE Std 1243).
    #[must_use]
    pub fn striking_distance(&self) -> Meters {
        Meters::new(10.0 * det::pow(self.peak.value().abs() / 1000.0, 0.65))
    }

    /// Its time to half its peak.
    #[must_use]
    pub fn tail(&self) -> Seconds {
        Seconds::new(if self.positive { POSITIVE_TAIL } else { NEGATIVE_TAIL })
    }

    /// The charge it lowers, I T₂ / ln 2: the integral of an exponential tail that halves in T₂.
    #[must_use]
    pub fn charge(&self) -> Coulombs {
        Coulombs::new(self.peak.value().abs() * self.tail().value() / core::f64::consts::LN_2)
    }

    /// The charge of the whole flash it opens, its later strokes and its continuing current with it: log-normal, `n` standard
    /// deviations off the median, 7.5 C with 40 C at 95 % for a negative flash and 80 C with 350 C for a positive one
    /// (Berger, Anderson & Kröninger 1975, *Electra* 41), and never less than the stroke's own.
    #[must_use]
    pub fn flash_charge(&self, n: f64) -> Coulombs {
        let (median, most): (f64, f64) = if self.positive { (80.0, 350.0) } else { (7.5, 40.0) };
        let spread = det::ln(most / median) / NINETY_FIFTH;
        Coulombs::new((median * det::exp(spread * n)).max(self.charge().value()))
    }

    /// Its specific energy, the integral of I², I² T₂ / (2 ln 2) = 0.72 I² T₂.
    #[must_use]
    pub fn specific_energy(&self) -> AmpsSquaredSeconds {
        let peak = self.peak.value();
        AmpsSquaredSeconds::new(peak * peak * self.tail().value() / (2.0 * core::f64::consts::LN_2))
    }

    /// The steepest rise of its current, A/s, in proportion to the CIGRE median.
    #[must_use]
    pub fn steepness(&self) -> f64 {
        self.peak.value().abs() * STEEPNESS_PER_AMP
    }
}

#[cfg(test)]
mod tests;
