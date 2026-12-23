//! A storm's swell far off.

use core::f64::consts::TAU;

use kn_units::MetersPerSecond;

use super::*;
use crate::Ocean;

/// A gale of 25 m/s over 600 km for a day, 3,000 km off, 400 km across, running north (+z), `days` after it began.
fn storm(days: f64) -> Swell {
    let storm = SeaState {
        wind: MetersPerSecond::new(25.0),
        fetch: Meters::new(6.0e5),
        peakedness: 3.3,
        spreading: 10.0,
        heading: Radians::new(core::f64::consts::FRAC_PI_2),
    };
    let day = 86_400.0;
    Swell {
        storm,
        away: Meters::new(3.0e6),
        breadth: Meters::new(4.0e5),
        since: Seconds::new(days * day),
        lasted: Seconds::new(day),
    }
}

/// Barber and Ursell's rule: what comes at a time `t` after a short storm has the period `4π R / (g t)`, so that its frequency grows evenly
/// and its line on a chart of frequency against time points back to the storm. By hand 3,000 km off: the 14.6 s waves of the peak take 3.05 days.
#[test]
fn long_waves_come_first_and_the_frequency_grows_evenly() {
    let brief = |days: f64| Swell { lasted: Seconds::new(600.0), ..storm(days) };
    let [a, b, c] = [2.5, 3.5, 4.5].map(|days| brief(days).peak().value());
    for (days, w) in [(2.5, a), (3.5, b), (4.5, c)] {
        let hand = 4.0 * core::f64::consts::PI * 3.0e6 / (GRAVITY * days * 86_400.0);
        assert!((TAU / w / hand - 1.0).abs() < 0.005, "day {days}: {} s for {hand}", TAU / w);
    }
    assert!((c - 2.0 * b + a).abs() < 0.01 * a);
    assert!(storm(1.0).height().value() < 0.01 && storm(30.0).height().value() < 0.1);
    let peak = storm(3.0);
    println!(
        "{:.2} m at {:.1} s, storm's {:.1} s",
        peak.height().value(),
        TAU / peak.peak().value(),
        TAU / peak.storm.peak().value()
    );
}

/// The ocean's bins carry the wind sea's variance and the swell's together, and a shallow sea's limit still holds.
#[test]
fn the_ocean_carries_both_seas() {
    let wind = SeaState {
        wind: MetersPerSecond::new(8.0),
        fetch: Meters::new(4.0e4),
        heading: Radians::ZERO,
        ..storm(3.0).storm
    };
    let swell = storm(3.3);
    let [alone, both] = [None, Some(&swell)].map(|s| Ocean::crossed(7, &wind, s, None).significant_height().value());
    let hand = (alone * alone + swell.height().value().powi(2)).sqrt();
    println!("{alone:.3} m of wind sea, {:.3} of swell, {both:.3} together", swell.height().value());
    assert!((both / hand - 1.0).abs() < 0.01, "{both} for {hand}");
    // Five days on it is short enough to fit the patch as it is.
    let late = Ocean::crossed(7, &wind, Some(&storm(5.0)), None).significant_height().value();
    let hand = (alone * alone + storm(5.0).height().value().powi(2)).sqrt();
    assert!((late / hand - 1.0).abs() < 0.01, "{late} for {hand}");
    let shallow = Ocean::crossed(7, &wind, Some(&swell), Some(Meters::new(1.0))).significant_height().value();
    assert!(shallow <= 0.78 + 1e-9);
}
