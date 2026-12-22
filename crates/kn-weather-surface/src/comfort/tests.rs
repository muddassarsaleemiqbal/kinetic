//! WTH-16a: −10 °C in a 10 m/s (36 km/h) wind. By hand 36^0.16 = 1.77422, so T_wc = 13.12 − 6.215 − 20.173 − 7.035
//! = −20.30 °C (`weather-precip.md` §6.1, ±0.05 °C).

use kn_units::{Kelvin, MetersPerSecond};

use super::{frostbite, wind_chill};

#[test]
fn wth_16a_wind_chill() {
    let felt = wind_chill(Kelvin::new(263.15).unwrap(), MetersPerSecond::new(10.0)).value() - 273.15;
    assert!((felt + 20.30).abs() < 0.05, "{felt}");
    let calm = wind_chill(Kelvin::new(263.15).unwrap(), MetersPerSecond::new(1.0));
    assert!((calm.value() - 263.15).abs() < 1e-12);
}

/// At −25 °C a 10 m/s wind feels like 13.12 − 15.54 − 20.17 − 17.59 = −40.2 °C: bare skin freezes within ten minutes, and in still air not in
/// half an hour.
#[test]
fn skin_freezes_in_the_wind() {
    let air = Kelvin::new(248.15).unwrap();
    let minutes = |wind| frostbite(wind_chill(air, MetersPerSecond::new(wind))).map(|t| t.value() / 60.0);
    assert_eq!((minutes(10.0), minutes(0.0)), (Some(10.0), None));
}
