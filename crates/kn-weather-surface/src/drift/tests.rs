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
