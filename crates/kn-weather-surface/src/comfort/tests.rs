//! WTH-16a: −10 °C in a 10 m/s (36 km/h) wind. By hand 36^0.16 = 1.77422, so T_wc = 13.12 − 6.215 − 20.173 − 7.035
//! = −20.30 °C (`weather-precip.md` §6.1, ±0.05 °C).

use kn_units::{Kelvin, MetersPerSecond};

use super::wind_chill;

#[test]
fn wth_16a_wind_chill() {
    let felt = wind_chill(Kelvin::new(263.15).unwrap(), MetersPerSecond::new(10.0)).value() - 273.15;
    assert!((felt + 20.30).abs() < 0.05, "{felt}");
    let calm = wind_chill(Kelvin::new(263.15).unwrap(), MetersPerSecond::new(1.0));
    assert!((calm.value() - 263.15).abs() < 1e-12);
}
