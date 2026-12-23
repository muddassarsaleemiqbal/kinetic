//! Where and how systems are born (`weather-synoptic.md` §2.2): a seeded Poisson process far enough west of the map
//! that each system is born at zero depth and is deepest as it crosses the map, lows more often in autumn and winter,
//! highs in summer (Wallace & Hobbs 2006, §8.1). Every draw is
//! counter noise keyed by the world's seed and the sub-step, so the same seed gives the same weather whatever the
//! order or the threads that ask.

use kn_math::{det, noise};
use kn_units::{Meters, MetersPerSecond, Pascals, Radians, Seconds};

use super::system::PressureSystem;
use crate::climate::DAY;

/// The noise body for each kind's draws.
const LOWS: u64 = 0x10;
const HIGHS: u64 = 0x11;

/// Births a day in mid-winter and mid-summer: lows, then highs.
const LOW_RATE: (f64, f64) = (1.5, 0.5);
const HIGH_RATE: (f64, f64) = (0.1, 0.3);

/// The deepest low under the mild-weather cap, Pa.
const MILD_DEPTH: f64 = 2_200.0;

/// The steepest pressure gradient a system may hold at its scale radius, where Δp e^(−1/2) / R is steepest, Pa/m:
/// 5 hPa per 100 km round a low (a severe storm, about 37 m/s geostrophic), 2.5 under the mild cap, and 1.5 round a
/// high, where the gradient wind stays real only for weak gradients (Holton & Hakim 2013, §3.2.5).
const STEEPEST_LOW: f64 = 0.005;
const STEEPEST_MILD: f64 = 0.0025;
const STEEPEST_HIGH: f64 = 0.0015;

/// How many radii west of the map lows and highs are born; they die as far east of it.
const LOW_REACH: f64 = 3.0;
const HIGH_REACH: f64 = 2.0;

/// e^(−1/2).
const AT_RADIUS: f64 = 0.606_530_659_712_633_4;

/// What a birth needs from the driver.
#[derive(Clone, Copy, Debug)]
pub struct Birthplace {
    /// The world's seed.
    pub seed: u64,
    /// The sub-step's number.
    pub step: u64,
    /// When the sub-step starts.
    pub time: Seconds,
    /// The season then, −1 to +1.
    pub season: f64,
    /// The playable map's width, m.
    pub world: f64,
    /// Whether the mild-weather cap holds.
    pub mild: bool,
    /// The sub-step's length, s.
    pub length: f64,
}

/// The rate between its winter and summer values for `season`.
fn seasonal(rate: (f64, f64), season: f64) -> f64 {
    let summer = 0.5 * (1.0 + season.clamp(-1.0, 1.0));
    rate.0 + (rate.1 - rate.0) * summer
}

/// The systems born in the sub-step at `place`: a low, a high, both or neither.
#[must_use]
pub fn born(place: &Birthplace) -> Vec<PressureSystem> {
    let mut systems = Vec::new();
    for (body, rate, low) in [(LOWS, LOW_RATE, true), (HIGHS, HIGH_RATE, false)] {
        let chance = 1.0 - det::exp(-seasonal(rate, place.season) * place.length / DAY);
        let draw = |channel: u64| noise::uniform(place.seed, body, place.step, channel);
        if draw(0) > chance {
            continue;
        }
        let (depth, radius, speed, reach) = if low {
            let depth = 800.0 + 4_700.0 * draw(1) * draw(1);
            let (depth, steepest) =
                if place.mild { (depth.min(MILD_DEPTH), STEEPEST_MILD) } else { (depth, STEEPEST_LOW) };
            let radius = (300_000.0 + 400_000.0 * draw(2)).max(depth * AT_RADIUS / steepest);
            (-depth, radius, 8.0 + 10.0 * draw(3), LOW_REACH * radius)
        } else {
            let depth = 600.0 + 2_600.0 * draw(1);
            let radius = (800_000.0 + 600_000.0 * draw(2)).max(depth * AT_RADIUS / STEEPEST_HIGH);
            (depth, radius, 3.0 + 5.0 * draw(3), HIGH_REACH * radius)
        };
        let drift = (2.0 * noise::gaussian(place.seed, body, place.step, 4)).clamp(-4.0, 4.0);
        systems.push(PressureSystem {
            east: Meters::new(-reach),
            north: Meters::new(0.5 * place.world + (draw(5) - 0.5) * (place.world + reach)),
            born: place.time,
            life: Seconds::new((place.world + 2.0 * reach) / speed),
            peak: Pascals::new(depth),
            radius: Meters::new(radius),
            speed_east: MetersPerSecond::new(speed),
            speed_north: MetersPerSecond::new(drift),
            sways: (MetersPerSecond::new(4.0 * draw(6)), Radians::new(core::f64::consts::TAU * draw(7))),
        });
    }
    systems
}
