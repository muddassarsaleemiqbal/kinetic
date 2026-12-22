//! Hand figures at −10 °C: snow drifts over 9.43 − 1.8 + 0.33 = 7.96 m/s. There u*ₜ solves 0.4 × 7.96 / ln(163,440 /
//! u*²) = 0.3314 m/s, and at 15 m/s u* = 0.7532 m/s, so in air of 1.34 kg/m³ the hopping snow is 0.68 × 1.34 / 9.80665 ×
//! (0.3314 / 0.7532) × (0.5673 − 0.1098) = 18.70 g/(m·s). Liston and Sturm's fetch takes up 95 % of it in 500 m.

use super::*;

#[test]
fn hopping_snow_at_fifteen_metres_a_second() {
    let (air, density) = (Kelvin::new(263.15).unwrap(), KilogramsPerCubicMeter::new(1.34));
    let rate = |wind: f64| carried(MetersPerSecond::new(wind), air, density, Seconds::new(1.0)).value();
    assert!((threshold(air).value() - 7.96).abs() < 1e-9);
    assert!((friction(MetersPerSecond::new(15.0)).value() - 0.7532).abs() < 1e-4);
    assert!((rate(15.0) / 18.70e-3 - 1.0).abs() < 1e-3, "{}", rate(15.0));
    assert!(rate(7.9).abs() < f64::EPSILON && rate(8.0) > 0.0);
    assert!((taken_up(Meters::new(500.0)) - 0.9502).abs() < 1e-4);
}

/// At a person's eyes, 1.8 m up, in that 15 m/s: `z_r` is 0.0424 m, `z_r^−0.544` 5.584 and `1.8^−0.544` 0.726, so 0.8 exp(−1.546 × 4.858) = 4.39e-4 kg/m³
/// hangs in the air; its grains are 41 µm and hide 3 × 2 × 0.833 × 4.39e-4 / (4 × 917 × 4.11e-5) = 0.0145 of the light a metre: one sees 206 m. In 20 m/s it is 39 m,
/// and under the wind that drifts snow nothing hangs.
#[test]
fn a_blizzard_blinds() {
    let air = Kelvin::new(263.15).unwrap();
    let eyes = Meters::new(1.8);
    let sees = |wind: f64| 2.995_7 / veil(suspended(MetersPerSecond::new(wind), air, eyes), eyes).value();
    assert!((sees(15.0) - 206.0).abs() < 1.0 && (sees(20.0) - 39.4).abs() < 0.3, "{} and {} m", sees(15.0), sees(20.0));
    assert!(suspended(MetersPerSecond::new(7.9), air, eyes).value().abs() < f64::EPSILON);
}
