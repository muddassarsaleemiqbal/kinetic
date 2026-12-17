//! ATMO-02 (Alduchov and Eskridge 1996; ASHRAE Fundamentals ch. 1) and the moist air's identities.

use kn_units::{Kelvin, Pascals};

use super::{dew_point, moist_air, saturation_pressure};

/// ATMO-02: at 30 °C, 101 325 Pa and 80 % relative humidity, `e_s` = 4 236 Pa, `e` = 3 389 Pa, the moist density
/// 1.1497 kg/m³ against the dry 1.1644 (−1.27 %), within 0.1 %, and the dew point 26.17 °C within 0.2 °C.
#[test]
fn atmo_02_moist_air_at_thirty_degrees_and_eighty_percent() {
    let t = Kelvin::from_celsius(30.0).unwrap();
    let air = moist_air(t, Pascals::new(101_325.0), 0.8);
    let rel = |got: f64, want: f64| ((got - want) / want).abs();
    assert!(rel(air.saturation_pressure.value(), 4_236.0) < 1e-3, "{:?}", air.saturation_pressure);
    assert!(rel(air.vapour_pressure.value(), 3_389.0) < 1e-3, "{:?}", air.vapour_pressure);
    assert!(rel(air.density.value(), 1.1497) < 1e-3, "{:?}", air.density);
    let dry = moist_air(t, Pascals::new(101_325.0), 0.0).density.value();
    assert!(rel(dry, 1.1644) < 1e-3, "{dry}");
    let drop = air.density.value() / dry - 1.0;
    assert!((drop + 0.0127).abs() < 2e-4, "{drop}");
    assert!((air.dew_point.to_celsius() - 26.17).abs() < 0.2, "{:?}", air.dew_point);
}

/// The dew point inverts the saturation pressure exactly, over water and over ice (to 1e-9 K); the gas constant reads
/// the ideal mixture back, `p = ρ R T`; and dry air's specific humidity and mixing ratio are zero.
#[test]
fn the_dew_point_inverts_the_saturation_pressure_and_the_mixture_is_ideal() {
    for c in [-30.0, -5.0, 0.0, 12.5, 40.0] {
        let t = Kelvin::from_celsius(c).unwrap();
        let back = dew_point(saturation_pressure(t)).to_celsius();
        assert!((back - c).abs() < 1e-9, "{c} °C came back {back}");
    }
    let t = Kelvin::from_celsius(20.0).unwrap();
    let air = moist_air(t, Pascals::new(90_000.0), 0.5);
    let p = air.density.value() * air.gas_constant * t.value();
    assert!((p - 90_000.0).abs() < 1e-6, "{p}");
    let q = air.specific_humidity;
    assert!((air.mixing_ratio - q / (1.0 - q)).abs() < 1e-15, "{q} {}", air.mixing_ratio);
    let dry = moist_air(t, Pascals::new(90_000.0), 0.0);
    assert!(dry.specific_humidity == 0.0 && dry.mixing_ratio == 0.0);
}
