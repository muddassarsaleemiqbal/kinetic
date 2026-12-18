//! WTH-12b: Penman at 20 °C, 50 % humidity, a 3 m/s wind and 300 W/m² of net radiation at 101.325 kPa. By hand:
//! e_s = 2.3383 kPa, Δ = 0.14474 kPa/K, γ = 0.067273 kPa/K, the energy term 25.920 / 2.453 = 10.567 mm/day and the
//! aerodynamic term 6.43 × 2.608 × 1.1691 / 2.453 = 7.993 mm/day, so E = (Δ × 10.567 + γ × 7.993) / (Δ + γ)
//! = 9.750 mm/day, the design's figure (`weather-precip.md` WTH-12), held to its 0.5 %.

use kn_units::{Kelvin, MetersPerSecond, Pascals, WattsPerSquareMeter};

use super::{Drying, penman};

#[test]
fn wth_12b_penman_after_the_storm() {
    let air = Drying {
        temperature: Kelvin::new(293.15).unwrap(),
        humidity: 0.5,
        wind: MetersPerSecond::new(3.0),
        net: WattsPerSquareMeter::new(300.0),
        pressure: Pascals::new(101_325.0),
    };
    let per_day = penman(&air).value() * 86_400.0;
    assert!((per_day - 9.750).abs() / 9.750 < 0.005, "{per_day}");
    assert!((per_day / 24.0 - 0.4062).abs() / 0.4062 < 0.005);
}
