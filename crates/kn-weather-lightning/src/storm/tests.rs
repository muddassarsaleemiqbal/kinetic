//! Price & Rind by hand: a 10 km top makes 3.44 × 10⁻⁵ × 10^4.9 = 2.7325 flashes a minute; 8 km of cold cloud gives
//! Z = 4.562 and a ground share of 1 / 5.562 = 0.17979. CIGRE's peak currents: the median of many draws is 31.1 kA
//! and one in ten is positive, each within its sampling error over 4000 flashes.

use kn_units::{Amps, Meters, Seconds};

use super::{Cell, Stroke};

#[test]
fn price_and_rind_rates() {
    let cell = Cell { top: Meters::new(10_000.0), cold_depth: Meters::new(8_000.0) };
    let per_minute = cell.flash_rate().value() * 60.0;
    assert!((per_minute - 2.732_5).abs() < 1e-4, "{per_minute}");
    assert!((cell.ground_share() - 0.179_79).abs() < 1e-5, "{}", cell.ground_share());
    let shallow = Cell { top: Meters::new(5_000.0), cold_depth: Meters::new(3_000.0) };
    assert!(shallow.flash_rate().value() == 0.0);
}

#[test]
fn cigre_currents_from_counter_noise() {
    let mut peaks: Vec<f64> = Vec::new();
    let mut positive = 0_u32;
    for flash in 0..4000_u64 {
        let (stroke, east, north) = Stroke::draw((7, 99, 3), flash, Meters::new(2000.0));
        assert!(east.value().abs() <= 2000.0 && north.value().abs() <= 2000.0);
        assert!(stroke.peak.value() >= 5.0e3 && stroke.peak.value() <= 200.0e3);
        positive += u32::from(stroke.positive);
        peaks.push(stroke.peak.value());
    }
    peaks.sort_by(f64::total_cmp);
    let median = peaks[2000];
    // The median's standard error over 4000 log-normal draws is 1.2533 × 0.484 / √4000 = 0.96 % in ln I.
    assert!((median / 31.1e3).ln().abs() < 4.0 * 0.0096, "{median}");
    // Positive share: 0.1 ± 4 × √(0.09 / 4000) = 0.1 ± 0.019.
    let share = f64::from(positive) / 4000.0;
    assert!((share - 0.1).abs() < 0.019, "{share}");
    assert_eq!(Stroke::draw((7, 99, 3), 17, Meters::new(1.0)), Stroke::draw((7, 99, 3), 17, Meters::new(1.0)));
}

/// A storm making 0.5 ground flashes a minute averages 30 in an hour of one-minute draws, within 4σ = 4 √30.
#[test]
fn ground_flashes_follow_their_rate() {
    let cell = Cell { top: Meters::new(10_000.0), cold_depth: Meters::new(8_000.0) };
    let rate = cell.ground_rate().value() * 60.0;
    let mut total = 0_u32;
    for step in 0..600_u64 {
        total += cell.ground_flashes(Seconds::new(60.0), (1, step, 5));
    }
    let expected = rate * 600.0;
    assert!((f64::from(total) - expected).abs() < 4.0 * expected.sqrt(), "{total} vs {expected}");
}

/// The 31 kA stroke of WTH-15 lowers 31 000 × 50 µs / ln 2 = 2.2362 C, and puts 0.72 I² T₂ = 34 661 A²·s into each
/// ohm.
#[test]
fn a_median_strokes_charge_and_energy() {
    let stroke = Stroke { peak: Amps::new(31.0e3), positive: false };
    assert!((stroke.charge().value() - 2.236_2).abs() < 1e-4);
    assert!((stroke.specific_energy().value() - 34_660.7).abs() < 0.1);
}
