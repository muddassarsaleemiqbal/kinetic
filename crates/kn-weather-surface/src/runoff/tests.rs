//! A linear reservoir filled at a constant rate from empty gives Q(t) = I (1 − e^(−t/τ)) (Chow, Maidment & Mays 1988,
//! §7.3): 0.63212 I at t = τ, whatever the step.

use kn_units::{KilogramsPerSquareMeterSecond, Seconds, SquareMeters};

use super::{Basin, Reservoir, smooths};

#[test]
fn a_reservoir_fills_along_its_exponential() {
    let input = KilogramsPerSquareMeterSecond::new(1.0e-3);
    let mut one = Reservoir::new(Seconds::new(3600.0));
    one.step(input, Seconds::new(3600.0));
    let mut many = Reservoir::new(Seconds::new(3600.0));
    for _ in 0..60 {
        many.step(input, Seconds::new(60.0));
    }
    for reservoir in [one, many] {
        let share = reservoir.outflow().value() / input.value();
        assert!((share - 0.632_12).abs() < 1e-5, "{share}");
    }
}

/// 10 mm/h for a long time over 1 km² gives back 10 mm/h: 1e6 × 0.01 / 3600 = 2.7778 m³/s.
#[test]
fn a_basin_in_long_rain_gives_back_the_rain() {
    let mut basin = Basin::new(SquareMeters::new(1.0e6));
    basin.step(KilogramsPerSquareMeterSecond::new(10.0 / 3600.0), Seconds::new(60.0 * 86_400.0));
    assert!((basin.discharge().value() - 2.777_8).abs() < 1e-3, "{}", basin.discharge().value());
}

/// Ten minutes of 3 mm/h beat the ground as half a millimetre; drizzle does nothing, and neither does a freeze; a thaw does.
#[test]
fn heavy_rain_and_thaw_smooth_the_ground() {
    let ten = Seconds::new(600.0);
    let rate = |mm: f64| KilogramsPerSquareMeterSecond::new(mm / 3600.0);
    assert!((smooths(rate(3.0), (false, false), ten) - 0.5).abs() < 1e-12);
    assert!(smooths(rate(1.0), (false, false), ten) == 0.0 && smooths(rate(0.0), (false, true), ten) == 0.0);
    assert!(smooths(rate(0.0), (true, false), ten) > 0.0);
}
