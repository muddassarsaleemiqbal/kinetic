//! The driver against hand values: one system's pressure, the seasons' birth rates, the climate's seasons and
//! WTH-06's exact time skip.

use kn_units::{Meters, MetersPerSecond, Pascals, Seconds};

use super::births::{Birthplace, born};
use super::{PressureSystem, Settings, SynopticDriver};
use crate::climate::{Calendar, Climate, DAY};

fn low(peak: f64) -> PressureSystem {
    PressureSystem {
        east: Meters::new(0.0),
        north: Meters::new(0.0),
        born: Seconds::new(0.0),
        life: Seconds::new(40_000.0),
        peak: Pascals::new(peak),
        radius: Meters::new(100_000.0),
        speed_east: MetersPerSecond::new(10.0),
        speed_north: MetersPerSecond::new(0.0),
    }
}

/// A −20 hPa low of R = 100 km at half its life has moved 200 km east and is at full depth; R north of its centre it
/// lowers the pressure by 2000 e^(−1/2) = 1213.06 Pa with a gradient of 1213.06 / R = 0.0121306 Pa/m pointing north.
#[test]
fn one_low_at_half_life() {
    let system = low(-2_000.0);
    let half = Seconds::new(20_000.0);
    let placed = system.at(half);
    assert!((placed.east - 200_000.0).abs() < 1e-6 && (placed.depth + 2_000.0).abs() < 1e-9, "{placed:?}");
    let (share, gradient) = system.pressure(half, 200_000.0, 100_000.0);
    assert!((share.value() + 1_213.06).abs() < 0.01, "{share:?}");
    assert!((gradient.north.value() - 0.012_130_6).abs() < 1e-7 && gradient.east.value().abs() < 1e-12);
}

/// Lows are born with chance 1 − exp(−λ Δt) a sub-step, λ = 1.5 a day in mid-winter and 0.5 in mid-summer: 1.0363 %
/// and 0.3466 % of 600 s sub-steps. Over 200,000 sub-steps each count falls within four standard deviations; the
/// mild cap keeps every low at 22 hPa or shallower.
#[test]
fn lows_are_born_more_in_winter() {
    for (season, rate) in [(-1.0, 1.5), (1.0, 0.5)] {
        let chance = 1.0 - (-rate * 600.0 / DAY).exp();
        let trials = 200_000_u32;
        let mut lows = 0_u32;
        for step in 0..trials {
            let place = Birthplace {
                seed: 7,
                step: u64::from(step),
                time: Seconds::new(0.0),
                season,
                world: 128_000.0,
                mild: true,
                length: 600.0,
            };
            let born = born(&place);
            assert!(born.iter().all(|s| !s.is_low() || s.peak.value() >= -2_200.0));
            lows += u32::try_from(born.iter().filter(|s| s.is_low()).count()).unwrap();
        }
        let expected = chance * f64::from(trials);
        let sigma = (expected * (1.0 - chance)).sqrt();
        assert!((f64::from(lows) - expected).abs() < 4.0 * sigma, "season {season}: {lows} against {expected}");
    }
}

/// The 28-day seasons make a 112-day year, so day 56 maps onto day 182.625 of the real one; the coast's mean air is
/// 10.5 − 6.5 = 4.0 °C in mid-winter and 17.0 °C in mid-summer, and well inland −1.0 °C and 22.0 °C.
#[test]
fn short_year_and_seasons() {
    let calendar = Calendar::default();
    assert!((calendar.year().value() - 112.0 * DAY).abs() < 1e-6);
    assert!((calendar.day_of_year(Seconds::new(56.0 * DAY)) - 182.625).abs() < 1e-9);
    let midsummer = (28.0 + 365.25 / 2.0) / 365.25 * 112.0 * DAY;
    assert!((calendar.season(Seconds::new(midsummer)) - 1.0).abs() < 1e-12);
    let climate = Climate::default();
    for (season, inland, expected) in [(-1.0, 0.0, 4.0), (1.0, 0.0, 17.0), (-1.0, 1.0, -1.0), (1.0, 1.0, 22.0)] {
        let air = climate.temperature(season, inland).to_celsius();
        assert!((air - expected).abs() < 1e-9, "{season} {inland}: {air}");
    }
}

/// WTH-06, the driver: 24 h of one-second ticks and one 24 h skip take the same 600 s sub-steps and leave the very
/// same state, bit for bit, for several seeds.
#[test]
fn wth_06_time_skip_matches_ticks() {
    for seed in [1, 42, 9_001] {
        let settings = Settings { seed, ..Settings::default() };
        let mut ticked = SynopticDriver::new(settings);
        let mut skipped = ticked.clone();
        for second in 1..=86_400_u32 {
            ticked.advance_to(Seconds::new(f64::from(second)));
        }
        skipped.advance_to(Seconds::new(86_400.0));
        assert_eq!(ticked.digest(), skipped.digest(), "seed {seed}");
        assert!((ticked.time().value() - 86_400.0).abs() < 1e-9);
    }
}
